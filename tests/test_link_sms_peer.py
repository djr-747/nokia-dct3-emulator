#!/usr/bin/env python3
"""Production TLS/worker/journal integration with a labelled scripted BTS."""
import argparse
import json
import os
from pathlib import Path
import re
import secrets
import socket
import subprocess
import sys
import tempfile
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from link_sms_acceptance_support import (
    Child, ROOT, clean_environment, private_text, rows, wait_listening,
)
from link_sms_fixtures import assert_deliver_preserved, vectors, write_vectors


class PeerTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="dct3-sms-peer-")
        self.directory = Path(self.temporary.name)
        self.children = []
        self.env = clean_environment()
        subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes",
                        "-days", "1", "-subj", "/CN=localhost", "-addext",
                        "subjectAltName=DNS:localhost,IP:127.0.0.1", "-keyout",
                        str(self.directory / "key.pem"), "-out", str(self.directory / "cert.pem")],
                       check=True, env=self.env, timeout=20,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        (self.directory / "key.pem").chmod(0o600)
        creds = []
        for extension, device in (("700001", "sender"), ("12345", "recipient")):
            secret = secrets.token_hex(32)
            private_text(self.directory / (device + ".hex"), secret + "\n")
            creds.append(f"{extension} test-{device} {device} {secret}\n")
        private_text(self.directory / "creds.txt", "".join(creds))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(("127.0.0.1", 0))
            self.port = sock.getsockname()[1]
        self.server = self.directory / "server.sqlite"

    def tearDown(self):
        for child in reversed(self.children):
            child.close()
        self.temporary.cleanup()

    def relay(self, name="relay"):
        log = self.directory / (name + ".log")
        self.status = self.directory / (name + "-status.json")
        child = Child([RELAY, "--bind", "127.0.0.1", "--port", str(self.port),
                       "--cert", self.directory / "cert.pem", "--key", self.directory / "key.pem",
                       "--creds", self.directory / "creds.txt", "--sms-database", self.server,
                       "--managed-status", self.status,
                       "--sms-worker", RELAY_WORKER],
                      log, self.env)
        self.children.append(child)
        wait_listening(child, log)
        return child

    def peer(self, device, files=(), receive=0, *, name=None, **settings):
        name = name or device
        capture = self.directory / (name + "-capture")
        capture.mkdir(mode=0o700)
        env = {**self.env, "LINK_PEER_HOST": "127.0.0.1", "LINK_PEER_PORT": str(self.port),
               "LINK_PEER_SNI": "localhost", "LINK_PEER_CA": str(self.directory / "cert.pem"),
               "LINK_PEER_DEVICE_ID": device, "LINK_PEER_CRED_ID": "test-" + device,
               "LINK_PEER_SECRET_FILE": str(self.directory / (device + ".hex")),
               "LINK_PEER_SMS_DB": str(self.directory / (name + ".sqlite")),
               "LINK_PEER_REPORT": str(self.directory / (name + ".json")),
               "LINK_PEER_WAIT_SECS": "20", "LINK_PEER_SMS_RECEIVE_COUNT": str(receive),
               "LINK_PEER_SMS_CAPTURE_DIR": str(capture), **settings}
        child = Child([PEER, *files], self.directory / (name + ".log"), env)
        self.children.append(child)
        return child

    def wait_for(self, condition, children, timeout=40):
        deadline = time.monotonic() + timeout
        while not condition():
            self.assertTrue(all(child.process.poll() is None for child in children),
                            "process exited before the expected protocol milestone")
            self.assertLess(time.monotonic(), deadline, "protocol milestone timed out")
            time.sleep(0.05)

    def voice_peer(self, device, **settings):
        env = {**self.env, "LINK_PEER_HOST": "127.0.0.1", "LINK_PEER_PORT": str(self.port),
               "LINK_PEER_SNI": "localhost", "LINK_PEER_CA": str(self.directory / "cert.pem"),
               "LINK_PEER_DEVICE_ID": device, "LINK_PEER_CRED_ID": "test-" + device,
               "LINK_PEER_SECRET_FILE": str(self.directory / (device + ".hex")),
               "LINK_PEER_REPORT": str(self.directory / (device + "-voice.json")),
               "LINK_PEER_WAIT_SECS": "90", "LINK_PEER_HOLD_SECS": "1",
               "LINK_PEER_MT_HOLD_SECS": "1", "LINK_PEER_MEDIA": "1",
               "LINK_PEER_MEDIA_FR": str(ROOT / "tests/fixtures/gsm-fr-audio/accept_dl.fr"),
               **settings}
        child = Child([VOICE_PEER], self.directory / (device + "-voice.log"), env)
        self.children.append(child)
        return child

    def registered(self, device):
        if not self.status.is_file():
            return False
        self.assertLess(self.status.stat().st_size, 65536)
        status = json.loads(self.status.read_text())
        return any(row["id"] == device and row["online"] and row["registered"]
                   for row in status["devices"])

    def test_authentication_rejections_and_valid_control_over_real_tls(self):
        relay = self.relay()
        files = write_vectors(self.directory)[:1]
        private_text(self.directory / "wrong.hex", secrets.token_hex(32) + "\n")
        cases = (("unknown-credential", {"LINK_PEER_CRED_ID": "unknown-test-credential"}),
                 ("wrong-proof", {"LINK_PEER_SECRET_FILE": str(self.directory / "wrong.hex")}))
        for name, settings in cases:
            with self.subTest(name=name):
                child = self.peer("sender", files, name=name, LINK_PEER_WAIT_SECS="3", **settings)
                self.assertEqual(child.wait(10), 1)
                report = json.loads((self.directory / (name + ".json")).read_text())
                self.assertFalse(report["passed"])
                self.assertEqual(report["accepted"], 0)
                self.assertEqual(report["received"], 0)
        sender = self.peer("sender", files)
        self.assertEqual(sender.wait(15), 0)
        self.assertEqual(rows(self.server, "SELECT state FROM messages"), [["waiting"]])
        # Require the daemon's authentication census as well as client failure;
        # an unrelated connection timeout cannot satisfy the rejection check.
        def rejected():
            path = self.directory / "relay.log"
            self.assertLess(path.stat().st_size, 65536)
            log = path.read_text()
            return any(int(ok) >= 1 and int(failed) >= 2
                       for ok, failed in re.findall(r"auth_ok=(\d+) auth_fail=(\d+)", log))
        self.wait_for(rejected, [relay], timeout=35)

    def test_live_client_reauthenticates_after_relay_restart_and_carries_media(self):
        if VOICE_PEER is None:
            self.skipTest("supply --voice-peer for the separate relay restart/media acceptance")
        relay = self.relay()
        callee = self.voice_peer("sender")
        self.wait_for(lambda: self.registered("sender"), [relay, callee])
        relay.close()
        relay = self.relay("restarted-relay")
        self.wait_for(lambda: self.registered("sender"), [relay, callee], timeout=50)
        caller = self.voice_peer("recipient", LINK_PEER_ORIGINATE="700001",
                                 LINK_PEER_WAIT_SECS="8")
        self.assertEqual(caller.wait(15), 0)
        callee.close()
        for device in ("sender", "recipient"):
            report = json.loads((self.directory / (device + "-voice.json")).read_text())
            self.assertEqual(report["connects"], 1)
            self.assertGreater(report["ul_sent"], 0)
            self.assertGreater(report["dl_recv"], 0)
        callee_report = json.loads((self.directory / "sender-voice.json").read_text())
        self.assertGreaterEqual(callee_report["reconnects"], 1)

    def test_unicode_concat_and_gsm7_extensions_preserved_across_real_tls(self):
        self.relay()
        recipient = self.peer("recipient", receive=4)
        sender = self.peer("sender", write_vectors(self.directory))
        self.assertEqual(sender.wait(30), 0)
        self.assertEqual(recipient.wait(30), 0)
        for device in ("sender", "recipient"):
            report = json.loads((self.directory / (device + ".json")).read_text())
            self.assertTrue(report["passed"])
            self.assertEqual(report["counterpart"], "scripted-test-fixture")
            self.assertFalse(report["real_handset_receipt_proof"])
        records = rows(self.server,
                       "SELECT state,attempts,tpdu IS NULL,expires_utc_ms-submitted_utc_ms "
                       "FROM messages ORDER BY seq")
        self.assertEqual(records, [["handset-acked", 1, 1, 259200000]] * 4)
        for index, submit in enumerate(vectors()):
            received = (self.directory / "recipient-capture" / f"received-{index}.tpdu").read_bytes()
            assert_deliver_preserved(submit, received)
            altered = received[:-1] + bytes([received[-1] ^ 1])
            with self.assertRaises(ValueError):
                assert_deliver_preserved(submit, altered)

    def test_scripted_deferral_never_marks_delivery(self):
        self.relay()
        recipient = self.peer("recipient", receive=1, LINK_PEER_SMS_OUTCOME="defer")
        sender = self.peer("sender", write_vectors(self.directory)[:1])
        self.assertEqual(sender.wait(30), 0)
        self.assertEqual(recipient.wait(30), 0)
        self.assertEqual(rows(self.server, "SELECT state,attempts,attempt_outcome,tpdu IS NULL FROM messages"),
                         [["waiting", 1, "deferred", 0]])

    def test_empty_or_malformed_actions_fail_before_connection(self):
        empty = self.peer("sender")
        self.assertEqual(empty.wait(5), 2)
        bad = self.directory / "bad.tpdu"
        bad.write_bytes(b"bad")
        # A different per-process name avoids reusing report/capture paths.
        env = {**self.env, "LINK_PEER_DEVICE_ID": "sender", "LINK_PEER_CRED_ID": "test-sender",
               "LINK_PEER_SECRET_FILE": str(self.directory / "sender.hex"),
               "LINK_PEER_SMS_DB": str(self.directory / "bad.sqlite")}
        child = Child([PEER, bad], self.directory / "bad.log", env)
        self.children.append(child)
        self.assertEqual(child.wait(5), 2)
        self.assertFalse((self.directory / "bad.sqlite").exists())


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--peer", type=Path, default=ROOT / "build/dct3_link_sms_peer")
    parser.add_argument("--relay", type=Path, default=ROOT / "build/dct3_link_relayd")
    parser.add_argument("--voice-peer", type=Path,
                        help="also run live-client relay restart and bidirectional media acceptance")
    parser.add_argument("--relay-worker", type=Path,
                        help="storage worker belonging to the separate relay checkout")
    args, unittest_args = parser.parse_known_args()
    PEER, RELAY = args.peer.absolute(), args.relay.absolute()
    VOICE_PEER = args.voice_peer.absolute() if args.voice_peer else None
    RELAY_WORKER = (args.relay_worker or RELAY.parent.parent / "tools/gsm_link_storage_worker.py").absolute()
    unittest.main(argv=[sys.argv[0], *unittest_args])
