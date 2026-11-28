#!/usr/bin/env python3
"""Exercise real process durability and bounded private IPC, not a fake DB."""
import base64
from pathlib import Path
import select
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from gsm_link_storage_worker import MAX_RECORD, dispatch, read_record, write_record
from gsm_link_sms_store import SmsStore


class StorageWorkerTests(unittest.TestCase):
    def setUp(self):
        self.work = tempfile.TemporaryDirectory()
        self.path = Path(self.work.name) / "sms.sqlite"
        self.children = []

    def tearDown(self):
        for child in self.children:
            if child.poll() is None:
                child.kill()
            child.communicate(timeout=5)
        self.work.cleanup()

    def receive(self, child):
        self.assertTrue(select.select([child.stdout], [], [], 5)[0], "storage reply timed out")
        return read_record(child.stdout)

    def start(self, mode="relay"):
        args = [sys.executable, ROOT / "tools/gsm_link_storage_worker.py", "--database", self.path]
        if mode == "client":
            args.extend(["--mode", "client", "--device-id", "device-a"])
        child = subprocess.Popen(args,
                                 stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                 bufsize=0)
        self.children.append(child)
        self.assertEqual(self.receive(child), dict(v=1, id="0", ok=True, schema=1, mode=mode))
        return child

    def request(self, child, token, method, **args):
        write_record(child.stdin, dict(v=1, id=str(token), method=method, args=args))
        reply = self.receive(child)
        self.assertEqual(reply["id"], str(token))
        return reply

    @staticmethod
    def submission():
        return dict(sender="device-a", recipient="device-b", sender_extension="700001",
                    recipient_extension="700002", op_id="c" * 32,
                    tpdu_base64=base64.b64encode(b"opaque validated TPDU fixture").decode())

    def test_worker_crash_reopen_and_explicit_durable_outcome_confirmation(self):
        child = self.start()
        accepted = self.request(child, 1, "submit", **self.submission())
        self.assertTrue(accepted["ok"])
        mid = accepted["result"]["message_id"]
        child.kill(); child.communicate(timeout=5)
        child = self.start()
        replay = self.request(child, 2, "submit", **self.submission())
        self.assertEqual(replay["result"]["message_id"], mid)
        delivered = self.request(child, 3, "fetch", recipient="device-b", lease_owner="a" * 32)
        claim = delivered["result"]
        result = self.request(child, 4, "result", recipient="device-b", message_id=mid,
                              attempt_id=claim["attempt_id"], outcome="handset-acked")
        self.assertTrue(result["ok"])
        self.assertEqual(result["result"]["state"], "handset-acked")
        child.kill(); child.communicate(timeout=5)
        child = self.start()
        query = self.request(child, 5, "query", sender="device-a", op_id="c" * 32)
        self.assertEqual(query["result"]["state"], "handset-acked")
        child.stdin.close(); child.stdin = None
        stdout, stderr = child.communicate(timeout=5)
        self.assertEqual((child.returncode, stdout, stderr), (0, b"", b""))

    def test_consecutive_requests_keep_correlation_and_unknown_fields_cannot_mutate(self):
        child = self.start()
        for token in range(1, 9):
            write_record(child.stdin, dict(v=1, id=str(token), method="maintain", args={}))
        for token in range(1, 9):
            self.assertEqual(self.receive(child), dict(v=1, id=str(token), ok=True, result={"pending": 0}))
        args = self.submission(); args["private_handset_verdict"] = True
        error = self.request(child, 9, "submit", **args)
        self.assertEqual((error["ok"], error["code"]), (False, "protocol-error"))
        self.assertIsNone(self.request(child, 10, "query", sender="device-a", op_id="c" * 32)["result"])

    def test_memory_notice_survives_worker_loss_and_cannot_reopen_a_later_failure(self):
        child = self.start()
        self.assertTrue(self.request(child, 1, "submit", **self.submission())["ok"])
        recipient = dict(recipient="device-b", lease_owner="a" * 32)
        first = self.request(child, 2, "fetch", **recipient)["result"]
        failure = dict(recipient="device-b", message_id=first["message_id"],
                       attempt_id=first["attempt_id"], outcome="failed", rp_cause=22)
        self.assertEqual(self.request(child, 3, "result", **failure)["result"]["state"], "waiting")
        self.assertIsNone(self.request(child, 4, "fetch", **recipient)["result"])
        notice = dict(recipient="device-b", op_id="e" * 32)
        response = self.request(child, 5, "memory_available", **notice)
        self.assertEqual(response["result"], dict(notice, state="accepted"))
        child.kill(); child.communicate(timeout=5)
        child = self.start()
        second = self.request(child, 6, "fetch", **recipient)["result"]
        self.assertNotEqual(second["attempt_id"], first["attempt_id"])
        self.assertEqual((second["tpdu_base64"], second["expires_utc_ms"]),
                         (first["tpdu_base64"], first["expires_utc_ms"]))
        failure["attempt_id"] = second["attempt_id"]
        self.assertEqual(self.request(child, 7, "result", **failure)["result"]["state"], "waiting")
        child.kill(); child.communicate(timeout=5)
        child = self.start()
        self.assertTrue(self.request(child, 8, "memory_available", **notice)["ok"])
        self.assertIsNone(self.request(child, 9, "fetch", **recipient)["result"])
        notice["op_id"] = "f" * 32
        self.assertTrue(self.request(child, 10, "memory_available", **notice)["ok"])
        third = self.request(child, 11, "fetch", **recipient)["result"]
        self.assertEqual((third["message_id"], third["attempts"]), (first["message_id"], 3))
        # A notice only permits another attempt. Delivery still needs RP-ACK.
        state = self.request(child, 12, "query", sender="device-a", op_id="c" * 32)["result"]
        self.assertEqual(state["state"], "delivering")

    def test_memory_notice_ipc_rejects_private_verdicts_payloads_and_invalid_identity(self):
        child = self.start()
        base = dict(recipient="device-b", op_id="e" * 32)
        for token, changed in enumerate((dict(base, handset_inbox_empty=True),
                                         dict(base, tpdu_base64="AQ=="),
                                         dict(base, recipient="../device-b"),
                                         dict(base, op_id="e" * 31),
                                         dict(base, daily_max=True)), 1):
            error = self.request(child, token, "memory_available", **changed)
            self.assertEqual((error["ok"], error["code"]), (False, "protocol-error"))

    def test_requested_report_survives_hard_worker_loss_and_has_its_own_receipt(self):
        child = self.start()
        request = self.submission()
        request["tpdu_base64"] = base64.b64encode(bytes.fromhex("21 5a 06 81 07 00 20 00 00 01 41")).decode()
        self.assertTrue(self.request(child, 1, "submit", **request)["ok"])
        delivery = self.request(child, 2, "fetch", recipient="device-b", lease_owner="a" * 32)["result"]
        reply = self.request(child, 3, "result", recipient="device-b", message_id=delivery["message_id"],
                             attempt_id=delivery["attempt_id"], outcome="handset-acked")
        self.assertEqual(reply["result"]["state"], "handset-acked")
        child.kill(); child.communicate(timeout=5)
        child = self.start()
        report = self.request(child, 4, "fetch", recipient="device-a", lease_owner="b" * 32)["result"]
        self.assertEqual((report["kind"], report["report_status"], report["report_ref"]), ("status-report", 0, 0x5a))
        self.assertEqual(base64.b64decode(report["report_address_base64"]), bytes.fromhex("06 81 07 00 20"))
        child.kill(); child.communicate(timeout=5)
        child = self.start()
        again = self.request(child, 5, "fetch", recipient="device-a", lease_owner="b" * 32)["result"]
        self.assertEqual((again["message_id"], again["attempt_id"], again["report_discharge_ms"]),
                         (report["message_id"], report["attempt_id"], report["report_discharge_ms"]))
        confirmed = self.request(child, 6, "result", recipient="device-a", message_id=report["message_id"],
                                 attempt_id=report["attempt_id"], outcome="handset-acked")
        self.assertEqual(confirmed["result"]["state"], "handset-acked")
        child.kill(); child.communicate(timeout=5)
        child = self.start()
        self.assertIsNone(self.request(child, 7, "fetch", recipient="device-a", lease_owner="c" * 32)["result"])
        self.assertEqual(self.request(child, 8, "query", sender="device-a", op_id=request["op_id"])["result"]["state"],
                         "handset-acked")

    def test_bad_framing_exits_without_payload_in_diagnostics(self):
        for packet in (struct.pack("!I", MAX_RECORD + 1), b"\0\0", b"\0\0\0\0",
                       struct.pack("!I", 3) + b"{]}",
                       struct.pack("!I", 13) + b'{"v":1,"v":1}',
                       struct.pack("!I", 12) + b"secret-value"):
            with self.subTest(packet=packet[:4]):
                child = self.start()
                child.stdin.write(packet); child.stdin.flush()
                child.stdin.close(); child.stdin = None
                stdout, stderr = child.communicate(timeout=5)
                self.assertEqual((child.returncode, stdout), (2, b""))
                self.assertNotIn(b"secret-value", stderr)
                self.assertNotIn(str(self.path).encode(), stderr)
                self.assertFalse(stderr.startswith(b"Traceback"))

    def test_noncanonical_base64_and_invalid_envelope_fail_closed(self):
        store = SmsStore(self.path)
        self.addCleanup(store.close)
        for data in ("%%%%", "YQ", "YR==", "", 1, "A" * 429):
            args = self.submission(); args["tpdu_base64"] = data
            reply = dispatch(store, dict(v=1, id="1", method="submit", args=args))
            self.assertEqual((reply["ok"], reply["code"]), (False, "protocol-error"))
        for token in ("0", "01", "-1", str(2**64), 1):
            with self.assertRaises(ValueError):
                dispatch(store, dict(v=1, id=token, method="maintain", args={}))
        self.assertEqual(store.maintain()["pending"], 0)

    def test_client_mode_persists_radio_facts_and_refuses_relay_methods(self):
        child = self.start("client")
        blocked = self.request(child, 1, "submit", **self.submission())
        self.assertEqual((blocked["ok"], blocked["code"]), (False, "protocol-error"))
        payload = base64.b64encode(b"validated DELIVER").decode()
        args = dict(message_id="1" * 32, attempt_id="a" * 32)
        prepared = self.request(child, 2, "mt_prepare", **args, tpdu_base64=payload)
        self.assertEqual(prepared["result"]["phase"], "received")
        early = self.request(child, 3, "mt_result", **args, outcome="handset-acked")
        self.assertFalse(early["ok"])
        self.assertTrue(self.request(child, 4, "mt_air_start", **args)["ok"])
        self.assertTrue(self.request(child, 5, "mt_result", **args, outcome="handset-acked")["ok"])
        child.kill(); child.communicate(timeout=5)
        child = self.start("client")
        pending = self.request(child, 6, "mt_pending")["result"]
        self.assertEqual(len(pending), 1)
        self.assertEqual(pending[0]["radio_outcome"], "handset-acked")
        self.assertEqual(pending[0]["phase"], "outcome-pending")

    def test_client_process_loss_during_radio_exchange_never_invents_an_ack(self):
        child = self.start("client")
        args = dict(message_id="1" * 32, attempt_id="a" * 32)
        self.request(child, 1, "mt_prepare", **args,
                     tpdu_base64=base64.b64encode(b"validated DELIVER").decode())
        self.request(child, 2, "mt_air_start", **args)
        child.kill(); child.communicate(timeout=5)
        child = self.start("client")
        row = self.request(child, 3, "mt_pending")["result"][0]
        self.assertEqual((row["radio_outcome"], row["uncertain_count"]), ("uncertain", 1))


if __name__ == "__main__":
    unittest.main()
