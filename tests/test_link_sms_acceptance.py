#!/usr/bin/env python3
"""Acceptance-oracle negatives and real child-process cleanup regressions."""
import json
import os
from pathlib import Path
import resource
import sqlite3
import socket
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from copy import deepcopy

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import link_sms_acceptance as acceptance
from link_sms_crash_recovery import CrashCase, require_crash_boundary, require_recovery
from link_sms_acceptance_support import (
    Child, Failure, capture_megabytes, clean_environment, require,
    validate_handset, validate_sms_tail, write_json,
    relay_worker_inputs, provenance,
)


class CrashRecoveryOracleTest(unittest.TestCase):
    def test_uncommitted_preview_retains_hash_provenance_without_fake_head(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            subprocess.run(['git', 'init', '-q', str(root)], check=True)
            source = root/'Makefile'
            source.write_text('all:\n')
            subprocess.run(['git', '-C', str(root), 'add', 'Makefile'], check=True)
            support = sys.modules[provenance.__module__]
            with patch.object(support, 'ROOT', root):
                record = provenance([source])
            self.assertIsNone(record['head'])
            self.assertEqual(record['source_state'], 'uncommitted-preview')
            self.assertEqual(record['source_files'], 1)
            self.assertIn(str(source), record['inputs'])
            self.assertTrue(record['dirty_paths'])

    def test_external_relay_uses_its_own_storage_sources(self):
        with tempfile.TemporaryDirectory() as temporary:
            relay = Path(temporary)/'relay/build/relayd'
            worker = relay.parent.parent/'tools/gsm_link_storage_worker.py'
            sources = relay_worker_inputs(relay)
            self.assertEqual(sources[0], worker)
            self.assertEqual(len(sources), 4)
            self.assertTrue(all(p.parent == worker.parent for p in sources))
            explicit = Path(temporary)/'custom/gsm_link_storage_worker.py'
            self.assertEqual(relay_worker_inputs(relay, explicit)[0], explicit)
            case = acceptance.Case('fixture', Path(temporary)/'case',
                                  SimpleNamespace(relay=relay), {})
            with patch.object(acceptance, 'Child') as child, \
                    patch.object(acceptance, 'wait_listening'), \
                    patch.object(case, 'record_command'):
                case.start_relay()
            argv = child.call_args.args[0]
            self.assertEqual(argv[argv.index('--sms-worker')+1], str(worker))

    def setUp(self):
        self.before = {"journal": dict(message_id="message", attempt_id="first", phase="air-started",
            radio_outcome="", server_state="", uncertain_count=0, purged=0),
            "server": dict(message_id="message", attempt_id="first", state="delivering", attempts=1,
            uncertain_count=0, attempt_outcome="", purged=0, submitted_ms=1000, expires_ms=259201000)}
        self.after = {"journal": dict(message_id="message", attempt_id="second", phase="server-confirmed",
            radio_outcome="handset-acked", server_state="handset-acked", uncertain_count=1, purged=1),
            "server": dict(message_id="message", attempt_id="second", state="handset-acked", attempts=2,
            uncertain_count=1, attempt_outcome="handset-acked", purged=1,
            submitted_ms=1000, expires_ms=259201000)}

    def test_crash_cannot_be_claimed_before_air_start_or_after_a_known_receipt(self):
        require_crash_boundary(self.before)
        for section, field, value in (("journal", "phase", "received"),
                ("journal", "radio_outcome", "handset-acked"), ("journal", "attempt_id", "another"),
                ("server", "purged", 1), ("server", "attempts", 2),
                ("server", "state", "handset-acked")):
            facts = deepcopy(self.before); facts[section][field] = value
            with self.subTest(section=section, field=field), self.assertRaises(Failure):
                require_crash_boundary(facts)

    def test_recovery_needs_preserved_identity_validity_uncertainty_and_genuine_rp_fact(self):
        require_recovery(self.before, self.after)
        for section, field, value in (("server", "message_id", "another"),
                ("server", "expires_ms", 259202000), ("server", "submitted_ms", 2000),
                ("journal", "uncertain_count", 0), ("server", "uncertain_count", 0),
                ("journal", "radio_outcome", "deferred"), ("server", "attempts", 3),
                ("journal", "attempt_id", "first"), ("server", "purged", 0)):
            facts = deepcopy(self.after); facts[section][field] = value
            with self.subTest(section=section, field=field), self.assertRaises(Failure):
                require_recovery(self.before, facts)

    def test_capture_factory_rejects_path_escape_and_closes_child_on_manifest_failure(self):
        with tempfile.TemporaryDirectory() as temporary:
            args = SimpleNamespace(binary="unused", dsp_exec="threaded", p1_trace=False,
                sim_trace=False, rf_trace=False, mdi_trace=False, counter_trace_after=None)
            case = acceptance.Case("fixture", Path(temporary)/"case", args, {})
            with self.assertRaises(Failure):
                case._start_handset("recipient", 100, capture_name="../escape")
            with patch.object(acceptance, "Child") as child, \
                    patch.object(case, "record_command", side_effect=OSError("manifest failed")):
                with self.assertRaises(OSError):
                    case._start_handset("recipient", 100)
                child.return_value.close.assert_called_once_with()

    def test_crash_runner_cleanup_failure_still_stops_relay_and_writes_a_failed_report(self):
        with tempfile.TemporaryDirectory() as temporary:
            case = CrashCase("fixture", Path(temporary)/"case", SimpleNamespace(), {})
            with patch.object(case,"prepare",side_effect=Failure("deliberate startup failure")), \
                    patch.object(case,"counterpart") as counterpart, patch.object(case,"stop_relay") as stop:
                counterpart.close.side_effect=OSError("deliberate cleanup failure")
                result=case.run()
            self.assertFalse(result["passed"])
            self.assertEqual(result["cleanup_failures"],["OSError"])
            stop.assert_called_once_with()
            self.assertFalse(json.loads((case.out/"report.json").read_text())["passed"])


class AcceptanceTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.directory = Path(self.temporary.name)

    def tearDown(self):
        self.temporary.cleanup()

    def test_nested_capture_honors_parent_limit(self):
        unlimited = resource.RLIM_INFINITY
        self.assertEqual(capture_megabytes((unlimited, unlimited)), 96)
        self.assertEqual(capture_megabytes((30 * 1024**2, 40 * 1024**2)), 30)
        self.assertEqual(capture_megabytes((unlimited, 40 * 1024**2)), 40)
        with self.assertRaises(Failure):
            capture_megabytes((512, 1024))

    def test_repeated_readonly_samples_close_connections_under_a_small_fd_limit(self):
        database = self.directory / "observations.sqlite"
        db = sqlite3.connect(database)
        db.execute("CREATE TABLE facts(value INTEGER)")
        db.execute("INSERT INTO facts VALUES(1)")
        db.commit(); db.close()
        code = """import gc,resource,sys
sys.path.insert(0,'tools')
from link_sms_acceptance_support import rows
gc.disable()
_,hard=resource.getrlimit(resource.RLIMIT_NOFILE)
resource.setrlimit(resource.RLIMIT_NOFILE,(64,hard))
for _ in range(512):
    assert rows(__import__('pathlib').Path(sys.argv[1]),'SELECT value FROM facts')==[[1]]
"""
        result = subprocess.run([sys.executable, "-c", code, str(database)],
                                cwd=acceptance.ROOT, env=clean_environment(),
                                timeout=10, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_external_diagnostics_are_not_inherited(self):
        with patch.dict(os.environ, {"DSP54_PRIVATE_OBS": "1", "POKE": "unsafe",
                                     "GSM_LINK_SECRET": "do-not-copy", "GUI": "1"}):
            env = clean_environment()
        self.assertEqual(set(env), {"HOME", "PATH", "LC_ALL"})

    def test_smaller_sim_changes_only_blank_sms_capacity(self):
        record = {"type": "hex", "contents": "00" + "FF" * 175}
        image = {"identity": "keep", "contents": [{"type": "file_ef_linear-fixed",
                 "id": "6F3C", "rcrd_size": 176, "contents": [record] * 3}]}
        original = json.dumps(image, sort_keys=True)
        result = acceptance.sms_sim_with_capacity(image, 2)
        self.assertEqual(json.dumps(image, sort_keys=True), original)
        self.assertEqual(result["identity"], image["identity"])
        self.assertEqual(result["contents"][0]["contents"], [record] * 2)
        for capacity in (0, 4, True):
            with self.assertRaises(ValueError):
                acceptance.sms_sim_with_capacity(image, capacity)
        for malformed in ({}, {"contents": image["contents"] * 2}):
            with self.assertRaises(ValueError):
                acceptance.sms_sim_with_capacity(malformed, 2)
        image["contents"][0]["contents"] = [{"type": "hex", "contents": "01" + "FF" * 175}] * 2
        with self.assertRaises(ValueError):
            acceptance.sms_sim_with_capacity(image, 2)

    def test_real_capture_runs_under_smaller_inherited_hard_limit(self):
        log = self.directory / "nested.log"
        code = """import resource, sys
sys.path.insert(0, 'tools')
from link_sms_acceptance_support import Child, clean_environment
_, hard = resource.getrlimit(resource.RLIMIT_FSIZE)
limit = 30 * 1024**2 if hard == resource.RLIM_INFINITY else min(30 * 1024**2, hard // 2)
resource.setrlimit(resource.RLIMIT_FSIZE, (limit, limit))
child = Child([sys.executable, '-c', 'print(\"bounded\")'],
              sys.argv[1], clean_environment())
try:
    status = child.wait(5)
finally:
    child.close()
sys.exit(status)
"""
        result = subprocess.run([sys.executable, "-c", code, str(log)],
                                cwd=acceptance.ROOT, env=clean_environment(), timeout=10)
        self.assertEqual(result.returncode, 0)
        self.assertEqual(log.read_text(), "bounded\n")

    def test_radio_reset_proof_fails_closed(self):
        log = self.directory / "handset.log"
        ready = "[gsm-link] registration ready (BTS-observed)\n"
        backend = ("[dspb] DSP backend = C54x; typed binding\n"
                   "[gsm-link] enabled to 127.0.0.1:12345 as test sms=1\n")
        for text in (ready, "reset_count=0 reset_reason=0\n",
                     ready + "reset_count=1 reset_reason=16\n",
                     ready + "reset_count=0 reset_reason=0\nreset_count=1 reset_reason=16\n"):
            log.write_text(text)
            with self.assertRaises(Failure):
                validate_handset(log)
        log.write_text(ready + "reset_count=0 reset_reason=0\n")
        with self.assertRaises(Failure):
            validate_handset(log)
        log.write_text(backend + ready + "reset_count=0 reset_reason=0\n")
        validate_handset(log)

    def test_physical_receipt_and_single_attempt_are_required(self):
        for actual in ([], [["waiting", 0, 0, 0]], [["delivering", 1, 0, 0]],
                       [["handset-acked", 2, 0, 1]], [["handset-acked", 1, 0, 0]],
                       acceptance.DELIVERED * 2):
            with self.assertRaises(Failure):
                require(actual, acceptance.DELIVERED, "receipt missing")
        for actual in ([["accepted", 0, 0, 1]], [["accepted", 1, 1, 1]],
                       [["accepted", 1, 0, 0]]):
            with self.assertRaises(Failure):
                require(actual, acceptance.MO_COMPLETE, "sender incomplete")
        for actual in ([["radio-done", "handset-acked", "", 0, 0]],
                       [["server-confirmed", "uncertain", "uncertain", 0, 1]]):
            with self.assertRaises(Failure):
                require(actual, acceptance.MT_COMPLETE, "recipient incomplete")

    def test_final_physical_release_requires_joined_bts_census(self):
        log = self.directory / "tail.log"
        complete = "[gsm-link-sms] BTS census peer=0 active=0 adapter=26 pure=9 abort=0/0 protocol=1 physical=1 pending=0/0\n"
        log.write_text(complete)
        self.assertEqual(validate_sms_tail(log)['physical'], '1')
        for text in ('', complete * 2, complete.replace('physical=1', 'physical=0'),
                     complete.replace('active=0', 'active=1'),
                     complete.replace('protocol=1', 'protocol=0'),
                     complete.replace('pending=0/0', 'pending=1/4')):
            log.write_text(text)
            with self.assertRaises(Failure):
                validate_sms_tail(log)

    def test_inbox_recovery_cannot_pass_without_ordered_real_errors_and_complete_smma(self):
        full = acceptance.DELIVERED * 2 + [["waiting", 1, 22, 0], ["waiting", 0, 0, 0]]
        second_full = acceptance.DELIVERED * 2 + [["handset-acked", 2, 0, 1], ["waiting", 1, 22, 0]]
        correct_history = [[row + [count] for row in snapshot]
                           for count, snapshot in enumerate((full, second_full))]
        complete = {"recipient": acceptance.MT_COMPLETE * 4,
                    "notices": [["memory-available", "accepted", 1, 0]] * 2,
                    "server": acceptance.DELIVERED * 2 + [["handset-acked", 2, 0, 1]] * 2,
                    "server_notices": [[2]]}
        def verify(history, actual):
            case = acceptance.Case("inbox_recovery", self.directory / str(len(list(self.directory.iterdir()))),
                                   SimpleNamespace(), {"test": True})
            case.report["facts"]["recovery_history"] = history
            case.observe = lambda name, path, query, expected, failure: require(actual[name], expected, failure)
            case.verify_recovery()
        verify(correct_history, complete)
        for history in ([], correct_history[:1], list(reversed(correct_history)),
                        [[["waiting", 1, 0, 0, 0]] * 4, correct_history[1]]):
            with self.assertRaises(Failure):
                verify(history, complete)
        for name, value in (("recipient", acceptance.MT_COMPLETE * 3),
                            ("notices", [["memory-available", "accepted", 0, 0]] * 2),
                            ("notices", [["submit", "accepted", 1, 0]] * 2),
                            ("server", acceptance.DELIVERED * 4),
                            ("server_notices", [[1]])):
            with self.assertRaises(Failure):
                verify(correct_history, dict(complete, **{name: value}))

    def test_failure_emits_report_and_closes_relay(self):
        case = acceptance.Case("loopback", self.directory / "case",
                               SimpleNamespace(), {"test": True})
        case.prepare = lambda: None
        case.start_relay = lambda: None
        stopped = []
        case.stop_relay = lambda: stopped.append(True)

        def fail(*args, **kwargs):
            raise Failure("native receipt absent")

        case.handset = fail
        report = case.run()
        self.assertFalse(report["passed"])
        self.assertEqual(report["failure"], "native receipt absent")
        self.assertEqual(stopped, [True])
        self.assertEqual(json.loads((case.out / "report.json").read_text()), report)

    def test_counterpart_cleanup_failure_does_not_skip_relay_cleanup(self):
        case = acceptance.Case("loopback", self.directory / "case",
                               SimpleNamespace(), {"test": True})
        case.prepare = lambda: None
        case.start_relay = lambda: None
        stopped = []
        case.stop_relay = lambda: stopped.append(True)

        def fail(*args, **kwargs):
            raise subprocess.TimeoutExpired("owned test child", 10)

        case.counterpart = SimpleNamespace(close=fail)
        case.handset = lambda *args, **kwargs: (_ for _ in ()).throw(Failure("no receipt"))
        report = case.run()
        self.assertFalse(report["passed"])
        self.assertEqual(stopped, [True])
        self.assertEqual(report["failure"], "owned child cleanup failed")

    def test_timeout_closes_descendant_even_when_leader_has_exited(self):
        # The descendant ignores TERM and retains a bound UDP socket. Closing
        # just the exited leader would leak it and poison a following scenario.
        script = self.directory / "child.py"
        ready = self.directory / "ready.json"
        script.write_text("""import json, os, signal, socket, sys, time
child = os.fork()
if child:
    sys.exit(0)
signal.signal(signal.SIGTERM, signal.SIG_IGN)
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(('127.0.0.1', 0))
with open(sys.argv[1], 'w') as stream:
    json.dump({'port': sock.getsockname()[1]}, stream)
while True:
    time.sleep(1)
""")
        child = Child([sys.executable, script, ready], self.directory / "child.log",
                      clean_environment())
        try:
            self.assertEqual(child.wait(5), 0)
            import time
            deadline = time.monotonic() + 5
            while not ready.exists() and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertTrue(ready.exists())
            port = json.loads(ready.read_text())["port"]
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                with self.assertRaises(OSError):
                    probe.bind(("127.0.0.1", port))
            child.close()
            while True:
                try:
                    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                        probe.bind(("127.0.0.1", port))
                    break
                except OSError:
                    if time.monotonic() >= deadline:
                        self.fail("descendant retained its socket after cleanup")
                    time.sleep(0.02)
        finally:
            child.close()

    def test_wait_timeout_is_failure_and_cleanup_reaps_leader(self):
        child = Child([sys.executable, "-c", "import time; time.sleep(60)"],
                      self.directory / "timeout.log", clean_environment())
        try:
            with self.assertRaises(Failure):
                child.wait(0.05)
        finally:
            child.close()
        self.assertIsNotNone(child.process.returncode)

    def test_json_is_private_and_replaced_as_a_complete_document(self):
        path = self.directory / "report.json"
        write_json(path, {"passed": False})
        write_json(path, {"passed": True})
        self.assertEqual(json.loads(path.read_text()), {"passed": True})
        self.assertEqual(path.stat().st_mode & 0o777, 0o600)
        self.assertFalse(path.with_name("report.json.new").exists())

    def test_bad_scenario_and_existing_output_never_start_processes(self):
        for args in (["--only", "unknown"], ["--only", "loopback,loopback"]):
            with patch.object(acceptance, "Case") as case:
                with self.assertRaises((SystemExit, FileExistsError)):
                    acceptance.main(args)
                case.assert_not_called()
        executable = Path(sys.executable)
        with patch.object(acceptance, "FIRMWARE", executable), \
                patch.object(acceptance, "IMAGE", executable), \
                patch.object(acceptance, "DROM", executable), \
                patch.object(acceptance, "REPLAY", executable), \
                patch.object(acceptance, "relay_worker_inputs", return_value=[executable]), \
                patch.object(acceptance, "Case") as case:
            with self.assertRaises(FileExistsError):
                acceptance.main(["--out", str(self.directory), "--binary", str(executable),
                                 "--relay", str(executable), "--peer", str(executable)])
            case.assert_not_called()


if __name__ == "__main__":
    unittest.main()
