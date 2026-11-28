#!/usr/bin/env python3
"""Fail-closed oracles for native call -> SMS recovery acceptance."""
from pathlib import Path
import sqlite3
import sys
import tempfile
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from link_sms_voice_recovery import VoiceCase, validate_call
from link_sms_acceptance_support import Failure
from link_sms_voice_coexistence import CoexistCase, Tail, require_queued, require_delivered, validate_pcm_input


class VoiceRecoveryTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.directory = Path(self.temporary.name)
        self.log = self.directory / "sender.log"
        self.events = ["[gsm-link] registration ready (BTS-observed)",
                       "[gsm-link] leg connected", "[gsm-link] leg disconnected"]

    def tearDown(self):
        self.temporary.cleanup()

    def peer(self, direction, origin="handset"):
        terminal = "clear" if origin == "handset" else "mt-hangup" if direction == "mo" else "mo-hangup"
        events = ["page", "alerting", "mt-connected", terminal] if direction == "mo" else [
            "originate", "mo-alerting", "mo-connected", terminal]
        return dict(connects=1, clears=1 if origin == "handset" else 0,
                    milestones=[dict(event=e) for e in events])

    def test_each_direction_requires_both_real_legs_and_ordered_release(self):
        self.log.write_text("\n".join(self.events) + "\n")
        for direction in ("mo", "mt"):
            report = self.peer(direction)
            validate_call(self.log, report, direction)
            for field in ("connects", "clears"):
                for count in (0, 2):
                    with self.assertRaises(Failure):
                        validate_call(self.log, dict(report, **{field: count}), direction)
            with self.assertRaises(Failure):
                validate_call(self.log, self.peer("mo" if direction == "mt" else "mt"), direction)
        for events in (self.events[:1], self.events[:2], list(reversed(self.events)),
                       self.events + self.events[1:], self.events[1:]):
            self.log.write_text("\n".join(events) + "\n")
            with self.assertRaises(Failure):
                validate_call(self.log, self.peer("mo"), "mo")

    def test_network_clear_cannot_be_substituted_for_handset_hangup_or_omitted(self):
        self.log.write_text("\n".join(self.events) + "\n")
        for direction in ("mo", "mt"):
            report = self.peer(direction, "peer")
            validate_call(self.log, report, direction, "peer")
            with self.assertRaises(Failure):
                validate_call(self.log, report, direction, "handset")
            with self.assertRaises(Failure):
                validate_call(self.log, self.peer(direction), direction, "peer")
            report["milestones"].pop()
            with self.assertRaises(Failure):
                validate_call(self.log, report, direction, "peer")

    def test_incoming_call_requires_the_current_peer_alerting_event_in_order(self):
        self.log.write_text("\n".join(self.events) + "\n")
        for events in (("originate", "mo-connected", "clear"),
                       ("originate", "mo-connected", "mo-alerting", "clear")):
            report = self.peer("mt")
            report["milestones"] = [dict(event=event) for event in events]
            with self.subTest(events=events), self.assertRaises(Failure):
                validate_call(self.log, report, "mt")

    def test_release_monitor_rejects_sms_admission_before_release(self):
        case = VoiceCase("voice_then_sms_mo", self.directory / "case", SimpleNamespace(), {})
        case.voice, case.log_offset, case.partial = None, 0, b""
        case.saw_release_before_sms = False
        case.monitor()  # Capture startup is asynchronous; no log exists yet.
        self.assertFalse(case.saw_release_before_sms)
        with sqlite3.connect(case.out / "sender.sqlite") as db:
            db.execute("CREATE TABLE mo(id INTEGER)")
        (case.out / "sender.log").write_text(self.events[-1])
        case.monitor()  # Incomplete line must not be acted on.
        self.assertFalse(case.saw_release_before_sms)
        with (case.out / "sender.log").open("a") as stream:
            stream.write("\n")
        case.monitor()
        self.assertTrue(case.saw_release_before_sms)
        with sqlite3.connect(case.out / "sender.sqlite") as db:
            db.execute("INSERT INTO mo VALUES(1)")
        with (case.out / "sender.log").open("a") as stream:
            stream.write(self.events[-1] + "\n")
        with self.assertRaises(Failure):
            case.monitor()


class VoiceCoexistenceTest(unittest.TestCase):
    def test_silent_missing_short_or_dropped_pcm_cannot_qualify_input(self):
        fields = dict(input="5760000", source_rate="48000", target_rate="8000", output="100000",
                      nonzero="80000", underflow="0", overflow_drop="0", latency_drop="0", gate_denials="0")
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "capture.log"
            def write(values):
                path.write_text("[pcmin-file] " + " ".join(k+"="+v for k,v in values.items())+"\n")
            write(fields)
            validate_pcm_input(path)
            for key, bad in (("nonzero", "0"), ("output", "100"), ("source_rate", "8000"),
                             ("underflow", "1"), ("overflow_drop", "1"), ("latency_drop", "1")):
                write(dict(fields, **{key: bad}))
                with self.subTest(key=key), self.assertRaises(Failure):
                    validate_pcm_input(path)
            path.write_text("")
            with self.assertRaises(Failure):
                validate_pcm_input(path)

    def test_no_air_attempt_or_payload_purge_can_pass_as_queued(self):
        queued = [["waiting", 0, "", 0]]
        require_queued(queued, [[0]])
        for server in ([], [["delivering", 1, "", 0]], [["waiting", 0, "", 1]],
                       [["handset-acked", 1, "handset-acked", 1]], queued + queued):
            with self.subTest(server=server), self.assertRaises(Failure):
                require_queued(server, [[0]])
        with self.assertRaises(Failure):
            require_queued(queued, [[1]])

    def test_cp_ack_uncertainty_retry_or_unconfirmed_result_cannot_pass_delivery(self):
        server = [["handset-acked", 1, "handset-acked", 1]]
        recipient = [["server-confirmed", "handset-acked", "handset-acked", 1]]
        require_delivered(server, recipient)
        for wrong in ([["delivering", 1, "", 0]], [["handset-acked", 2, "handset-acked", 1]],
                      [["handset-acked", 1, "handset-acked", 0]]):
            with self.assertRaises(Failure):
                require_delivered(wrong, recipient)
        for wrong in ([["air-started", "", "", 0]],
                      [["server-confirmed", "cp-acked", "handset-acked", 1]],
                      [["radio-result", "handset-acked", "", 0]],
                      [["server-confirmed", "uncertain", "handset-acked", 1]]):
            with self.assertRaises(Failure):
                require_delivered(server, wrong)

    def test_log_tail_requires_complete_bounded_records(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "capture.log"
            tail = Tail(path)
            self.assertEqual(tail.lines(), [])
            path.write_bytes(b"registered\nconnec")
            self.assertEqual(tail.lines(), [b"registered"])
            self.assertEqual(tail.lines(), [])
            with path.open("ab") as stream:
                stream.write(b"ted\n")
            self.assertEqual(tail.lines(), [b"connected"])
            with path.open("ab") as stream:
                stream.write(b"x"*65537)
            tail.lines()
            with self.assertRaises(Failure):
                tail.lines()

    def test_cleanup_failure_still_retires_other_children_and_writes_failed_report(self):
        with tempfile.TemporaryDirectory() as temporary:
            case = CoexistCase("voice_sms_coexistence", Path(temporary) / "case", SimpleNamespace(), {})
            actions = []
            class Broken:
                def close(self):
                    actions.append("voice")
                    raise OSError("injected")
            def prepare():
                case.voice = Broken()
                case.counterpart = SimpleNamespace(close=lambda: actions.append("sms"))
                raise Failure("injected setup failure")
            case.prepare = prepare
            case.stop_relay = lambda: actions.append("relay")
            result = case.run()
            self.assertFalse(result["passed"])
            self.assertEqual(actions, ["voice", "sms", "relay"])
            self.assertTrue((case.out / "report.json").is_file())


if __name__ == "__main__":
    unittest.main()
