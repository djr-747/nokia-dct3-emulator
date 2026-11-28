#!/usr/bin/env python3
"""Native recipient hard-crash recovery from a journaled, unfinished air exchange.

Only durable SMS protocol facts select the crash and quit boundaries. No private
handset state is observed. Run through safe_run; an automated sender supplies one
synthetic message, followed by two sequential native recipient processes.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import sqlite3
import sys
import time

from link_sms_acceptance import Case, DROM, FIRMWARE, IMAGE, MO_COMPLETE, MO_QUERY, REPLAY
from link_sms_acceptance_support import Failure, ROOT, private_text, provenance, require, rows, write_json, relay_worker_inputs
from link_sms_fixtures import inbox_vectors, write_vectors

JOURNAL_COLUMNS = ("message_id", "attempt_id", "phase", "radio_outcome", "server_state",
                   "uncertain_count", "purged")
SERVER_COLUMNS = ("message_id", "attempt_id", "state", "attempts", "uncertain_count",
                  "attempt_outcome", "purged", "submitted_ms", "expires_ms")
JOURNAL_QUERY = ("SELECT message_id,attempt_id,phase,radio_outcome,server_state,"
                 "uncertain_count,tpdu IS NULL FROM mt")
SERVER_QUERY = ("SELECT message_id,attempt_id,state,attempts,uncertain_count,"
                "attempt_outcome,tpdu IS NULL,submitted_utc_ms,expires_utc_ms FROM messages")
MODELS = {
    "3310": (FIRMWARE, IMAGE, DROM),
    "5110": (ROOT / "firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls",
             ROOT / "firmware/dsp/rom4/program.be16", ROOT / "firmware/dsp/rom4/drom.txt"),
}


def snapshot(journal, server):
    j, s = rows(journal, JOURNAL_QUERY), rows(server, SERVER_QUERY)
    require(len(j), 1, "expected one recipient journal record")
    require(len(s), 1, "expected one accepted server message")
    return {"journal": dict(zip(JOURNAL_COLUMNS, j[0])),
            "server": dict(zip(SERVER_COLUMNS, s[0]))}


def require_crash_boundary(facts):
    j, s = facts["journal"], facts["server"]
    require((j["phase"], j["radio_outcome"], j["server_state"], j["uncertain_count"], j["purged"]),
            ("air-started", "", "", 0, 0), "crash missed the unfinished durable radio boundary")
    require((s["state"], s["attempts"], s["uncertain_count"], s["attempt_outcome"], s["purged"]),
            ("delivering", 1, 0, "", 0), "server already settled or retried before the crash")
    require((j["message_id"], j["attempt_id"]), (s["message_id"], s["attempt_id"]),
            "journal and server identify different crash attempts")


def require_recovery(before, after):
    require_crash_boundary(before)
    old, j, s = before["server"], after["journal"], after["server"]
    require((j["message_id"], s["message_id"], s["submitted_ms"], s["expires_ms"]),
            (old["message_id"], old["message_id"], old["submitted_ms"], old["expires_ms"]),
            "restart changed message identity or extended validity")
    require((j["phase"], j["radio_outcome"], j["server_state"], j["uncertain_count"], j["purged"]),
            ("server-confirmed", "handset-acked", "handset-acked", 1, 1),
            "restart lacks retained uncertainty and a later genuine RP acknowledgement")
    require((s["state"], s["attempts"], s["uncertain_count"], s["attempt_outcome"], s["purged"]),
            ("handset-acked", 2, 1, "handset-acked", 1),
            "server lacks the single bounded retry and genuine receipt")
    require(j["attempt_id"], s["attempt_id"], "server confirmed another delivery attempt")
    if j["attempt_id"] == old["attempt_id"]:
        raise Failure("restart reused the crashed radio attempt")


class CrashCase(Case):
    def facts(self):
        return snapshot(self.out / "recipient.sqlite", self.database)

    def crash_first_recipient(self):
        self.env["GSM_LINK_EPOCH"] = "1"
        child, log, _ = self._start_handset("recipient", 500_000_000,
                                          isolate_work=True, capture_name="recipient-before-crash")
        deadline = time.monotonic() + 240
        try:
            while child.process.poll() is None:
                if time.monotonic() >= deadline:
                    raise Failure("recipient did not reach the crash boundary in time")
                journal = self.out / "recipient.sqlite"
                if not journal.is_file():
                    time.sleep(0.01)
                    continue
                try:
                    present = rows(journal, JOURNAL_QUERY)
                except sqlite3.OperationalError as error:
                    if "no such table" not in str(error):
                        raise
                    time.sleep(0.01)
                    continue
                if not present:
                    time.sleep(0.01)
                    continue
                facts = self.facts()
                if facts["journal"]["phase"] != "air-started":
                    time.sleep(0.01)
                    continue
                # Freeze only our process group so the witness cannot race a
                # later RP acknowledgement while it is recorded. Never patch
                # handset state, suppress its acknowledgement, or edit a DB.
                os.killpg(child.process.pid, signal.SIGSTOP)
                facts = self.facts()
                require_crash_boundary(facts)
                self.report["facts"]["crash_boundary"] = facts
                os.killpg(child.process.pid, signal.SIGKILL)
                status = child.wait(20)
                require(status, -signal.SIGKILL, "recipient was not hard-crashed")
                self.report["facts"]["crash_exit_code"] = status
                require(self.facts(), facts, "a radio result appeared after the hard crash")
                if not log.is_file() or log.stat().st_size > 4 * 1024**2:
                    raise Failure("invalid crash capture")
                text = log.read_text(errors="replace")
                if ("[gsm-link] registration ready (BTS-observed)" not in text or
                        "[dspb] DSP backend = C54x;" not in text):
                    raise Failure("crashed recipient lacks genuine BTS registration or native DSP")
                return
            raise Failure("recipient exited before the deliberate crash")
        finally:
            child.close()

    def completion_monitor(self):
        facts = self.facts()
        history = self.report["facts"].setdefault("recovery_history", [])
        if not history or history[-1] != facts:
            if len(history) >= 64:
                raise Failure("unbounded recovery transitions")
            history.append(facts)
        j, s = facts["journal"], facts["server"]
        if j["phase"] == "server-confirmed" and s["state"] == "handset-acked":
            require_recovery(self.report["facts"]["crash_boundary"], facts)
            if self.completed_at is None:
                self.completed_at = time.monotonic()
            if not self.quit_sent and time.monotonic() - self.completed_at >= 3:
                os.write(self.input_fd, b"Q")
                self.quit_sent = True

    def run(self):
        try:
            self.prepare()
            self.start_relay()
            self.start_counterpart(write_vectors(self.out, inbox_vectors()[:1]))
            require(self.counterpart.wait(130), 0, "scripted sender did not commit its submission")
            self.counterpart.close()
            self.counterpart = None
            self.observe("sender", self.out / "sender.sqlite", MO_QUERY, MO_COMPLETE,
                         "scripted sender lacks durable acceptance")
            self.crash_first_recipient()
            self.env["GSM_LINK_EPOCH"] = "2"
            fifo = self.out / "input.fifo"
            os.mkfifo(fifo, 0o600)
            self.input_fd = os.open(fifo, os.O_RDWR | os.O_NONBLOCK | os.O_CLOEXEC)
            self.completed_at, self.quit_sent = None, False
            self.handset("recipient", 4_000_000_000, gui=True, isolate_work=True,
                         input_library=self.args.input_library, input_fifo=fifo,
                         capture_name="recipient-after-crash", monitor=self.completion_monitor)
            require(self.quit_sent, True, "restarted recipient never completed genuine delivery")
            after = self.facts()
            require_recovery(self.report["facts"]["crash_boundary"], after)
            self.report["facts"]["final"] = after
            self.report.update(passed=True, qualified_scope=(
                self.args.model + " native MT crash at durable unfinished air exchange; same journal after cold boot, "
                "retained uncertainty, one server-authorized retry and genuine RP receipt; "
                "no exactly-once physical-delivery claim"))
        except (Failure, OSError, ValueError, sqlite3.Error) as error:
            self.report["failure"] = str(error) if isinstance(error, Failure) else type(error).__name__
        finally:
            closers = []
            if hasattr(self, "input_fd"):
                closers.append(lambda: os.close(self.input_fd))
            if self.counterpart is not None:
                closers.append(self.counterpart.close)
            closers.append(self.stop_relay)
            cleanup_failures = []
            for close in closers:
                try:
                    close()
                except Exception as error:
                    cleanup_failures.append(type(error).__name__)
            if cleanup_failures:
                self.report.update(passed=False, cleanup_failures=cleanup_failures)
            write_json(self.out / "report.json", self.report)
        return self.report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--binary", type=Path, default=ROOT / "build/dct3_boot_trace_gui")
    parser.add_argument("--relay", type=Path, default=ROOT / "build/dct3_link_relayd")
    parser.add_argument("--relay-worker", type=Path, help="storage worker from the relay checkout")
    parser.add_argument("--peer", type=Path, default=ROOT / "build/dct3_link_sms_peer")
    parser.add_argument("--input-library", type=Path, required=True)
    parser.add_argument("--model", choices=MODELS, default="3310")
    args = parser.parse_args()
    args.firmware, args.image, drom = MODELS[args.model]
    args.drom = drom
    for name in ("out", "binary", "relay", "peer", "input_library"):
        setattr(args, name, getattr(args, name).absolute())
    if args.out.exists():
        parser.error("use a fresh output directory")
    storage_inputs = relay_worker_inputs(args.relay, args.relay_worker)
    args.relay_worker = storage_inputs[0]
    for path in (args.binary, args.relay, args.peer, args.input_library,
                 args.firmware, args.image, drom, REPLAY, *storage_inputs):
        if not path.is_file():
            parser.error("missing input: " + str(path))
    args.dsp_exec = "threaded"
    args.p1_trace = args.sim_trace = args.rf_trace = args.mdi_trace = False
    args.counter_trace_after = None
    os.umask(0o077)
    inputs = provenance([args.binary, args.relay, args.peer, args.input_library,
                         args.firmware, args.image, drom, REPLAY, Path(__file__), *storage_inputs],
                        executables=(args.binary, args.relay, args.peer))
    case = CrashCase("mt_crash", args.out, args, inputs)
    case.report["model"] = args.model
    case.report["qualified_scope"] = args.model + " native recipient crash recovery (not yet passed)"
    sources = case.out / "source"
    sources.mkdir(mode=0o700)
    for name in ("link_sms_crash_recovery.py", "link_sms_acceptance.py",
                 "link_sms_acceptance_support.py", "link_sms_fixtures.py"):
        private_text(sources / name, (ROOT / "tools" / name).read_text())
    result = case.run()
    print(json.dumps(result, indent=2), flush=True)
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
