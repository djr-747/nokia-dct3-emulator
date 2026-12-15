#!/usr/bin/env python3
"""Public coordination and final-runtime/accounting oracles, no emulator."""
import json
from pathlib import Path
import sqlite3
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/perf"))
from networked_gui import Coordinator, Tail, accounted_cpu, native_facts, relay_inputs, sms_database, speech_span


class NetworkedGuiTest(unittest.TestCase):
    def test_independent_relay_uses_its_own_worker_and_missing_server_fails_closed(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            client, relay = root/'client', root/'relay'
            binary = relay/'build/dct3_link_relayd'
            worker = relay/'tools/gsm_link_storage_worker.py'
            for path in (binary, worker):
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text('fixture')
            binary.chmod(0o755)
            self.assertEqual(relay_inputs(client, {'DCT3_PGO_RELAY_BIN': str(binary)}), (binary, worker))
            with self.assertRaises(ValueError): relay_inputs(client, {})
            worker.unlink()
            (client/'tools').mkdir(parents=True)
            (client/'tools/gsm_link_storage_worker.py').write_text('client worker must not substitute')
            with self.assertRaises(ValueError):
                relay_inputs(client, {'DCT3_PGO_RELAY_BIN': str(binary)})

    def test_training_speech_is_separate_from_realtime_qualification(self):
        rows = [dict(cycles=0, decoded=0), dict(cycles=5*13_000_000, decoded=100)]
        slow = lambda *_: 0.1
        self.assertEqual(speech_span(rows, slow, profile_training=True)["guest_s"], 5)
        with self.assertRaises(ValueError):
            speech_span(rows, slow)
        for tail in (dict(cycles=5*13_000_000-1, decoded=100),
                     dict(cycles=5*13_000_000, decoded=99)):
            with self.assertRaises(ValueError):
                speech_span([rows[0], tail], slow, profile_training=True)
        qualified_rows = [rows[0], dict(cycles=15*13_000_000, decoded=200)]
        with self.assertRaises(ValueError):
            speech_span(qualified_rows, slow)
        self.assertEqual(speech_span(qualified_rows, lambda *_: 1.0)["decoded_frames"], 200)

    def test_diagnostic_measurement_keeps_full_speech_duration_and_frame_bars(self):
        rows = [dict(cycles=0, decoded=0), dict(cycles=15*13_000_000, decoded=200)]
        self.assertEqual(speech_span(rows, lambda *_: 0.6, diagnostic=True)["rate"], 0.6)
        with self.assertRaises(ValueError):
            speech_span(rows, lambda *_: 0.6)
        for tail in (dict(cycles=15*13_000_000-1, decoded=200),
                     dict(cycles=15*13_000_000, decoded=199)):
            with self.assertRaises(ValueError):
                speech_span([rows[0], tail], lambda *_: 0.6, diagnostic=True)

    def test_native_runtime_proof_rejects_hle_disabled_sms_reset_and_missing_cipher(self):
        text = ("[dspb] DSP backend = C54x; bound\n[gsm-link] enabled to local as fixture sms=1\n"
                "[gsm-cipher] A5/1 registration enabled\n"
                "[rf] AUTH-TRACE DROP reason=CIPHER-COMPLETE-DECODED\n"
                "[rf] AUTH-TRACE DROP reason=SERVICE-DOWNLINK-CIPHER-ENABLED\n"
                "[gsm-link] leg connected\nREG-RESULT final reset_count=0 reset_reason=0\n")
        self.assertEqual(native_facts(text)["cipher"], "A5/1")
        self.assertEqual(native_facts(text.replace("REG-RESULT final", "##..#...REG-RESULT final"))["backend"], "C54x")
        with self.assertRaises(ValueError):
            native_facts(text + "##..REG-RESULT final reset_count=0 reset_reason=0\n")
        for old, new in (("C54x", "HLE"), ("sms=1", "sms=0"), ("reset_count=0", "reset_count=1"),
                         ("reset_reason=0", "reset_reason=16"), ("[gsm-link] leg connected", ""),
                         ("A5/1 registration enabled", "A5/0"), ("CIPHER-COMPLETE-DECODED", ""),
                         ("SERVICE-DOWNLINK-CIPHER-ENABLED", "")):
            with self.assertRaises(ValueError):
                native_facts(text.replace(old, new))

    def test_mo_dial_waits_for_bts_registration_and_authenticated_remote_registration(self):
        actions = []
        c = Coordinator("mo", lambda: actions.append("start"), actions.append)
        c.native(["MMI serving", "DSP private sampled", "[gsm-link] enabled"])
        self.assertEqual(actions, [])
        c.native(["[gsm-link] registration ready (BTS-observed)"] * 2)
        self.assertEqual(actions, ["start"])
        c.remote(["link-peer: calling localhost"])
        self.assertEqual(actions, ["start"])
        c.remote(["link-peer: registered"] * 2)
        c.native(["[gsm-link] registration ready (BTS-observed)"])
        c.remote(["link-peer: registered"])
        self.assertEqual(actions, ["start", b"D"])

    def test_mt_answer_requires_public_ringing_and_is_not_repeated(self):
        actions = []
        c = Coordinator("mt", lambda: actions.append("start"), actions.append)
        with self.assertRaises(ValueError):
            c.remote(["link-peer: MO leg alerting"])
        self.assertEqual(actions, [])
        c.native(["[gsm-link] registration ready (BTS-observed)"])
        c.remote(["link-peer: registered", "link-peer: MO leg connected", "handset-private alerting"])
        self.assertEqual(actions, ["start"])
        c.remote(["link-peer: MO leg alerting"] * 2)
        c.remote(["link-peer: MO leg alerting"])
        self.assertEqual(actions, ["start", b"A"])

    def test_mt_training_waits_until_the_registration_channel_retires(self):
        actions = []
        c = Coordinator("mt", lambda: actions.append("start"), actions.append, wait_for_idle=True)
        c.native(["[gsm-link] registration ready (BTS-observed)"])
        c.bts([json.dumps(dict(phase="idle", phase_source="bts_protocol",
                               facts=dict(assignment=dict(valid=1))))])
        self.assertEqual(actions, [])
        idle = json.dumps(dict(phase="idle", phase_source="bts_protocol",
                               facts=dict(assignment=dict(valid=0))))
        c.bts([idle, idle])
        c.remote(["link-peer: MO leg alerting"])
        self.assertEqual(actions, ["start", b"A"])

    def test_tail_waits_for_complete_lines_and_rejects_unbounded_records(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "owned.log"
            tail = Tail(path)
            self.assertEqual(tail.lines(), [])
            path.write_text("registration rea")
            self.assertEqual(tail.lines(), [])
            with path.open("a") as stream:
                stream.write("dy\n")
            self.assertEqual(tail.lines(), ["registration ready"])
            self.assertEqual(tail.lines(), [])
            with path.open("a") as stream:
                stream.write("x" * 65537)
            self.assertEqual(tail.lines(), [])
            with self.assertRaises(ValueError):
                tail.lines()

    def test_cpu_proof_rejects_failed_or_partial_accounting(self):
        record = dict(schema=1, scope="wrapper-and-waited-descendants", returncode=0,
                      cpu_s=0.3, self_cpu_s=0.1, waited_cpu_s=0.2, wall_s=30)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "cpu.json"
            path.write_text(json.dumps(record))
            self.assertEqual(accounted_cpu(path), 0.3)
            for change in (dict(returncode=7), dict(returncode=False), dict(schema=True),
                           dict(scope="parent-only"), dict(waited_cpu_s=0), dict(cpu_s=True),
                           dict(cpu_s=float("nan")), dict(wall_s=0)):
                path.write_text(json.dumps(dict(record, **change)))
                with self.assertRaises(ValueError):
                    accounted_cpu(path)

    def test_final_runtime_requires_actual_client_and_server_tables(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "journal.sqlite"
            with self.assertRaises(ValueError):
                sms_database(path, ("mo", "mt"))
            with sqlite3.connect(path) as db:
                db.execute("CREATE TABLE mo(id INTEGER)")
            with self.assertRaises(ValueError):
                sms_database(path, ("mo", "mt"))
            with sqlite3.connect(path) as db:
                db.execute("CREATE TABLE mt(id INTEGER)")
            sms_database(path, ("mo", "mt"))
            with self.assertRaises(ValueError):
                sms_database(path, ("messages",))


if __name__ == "__main__":
    unittest.main()
