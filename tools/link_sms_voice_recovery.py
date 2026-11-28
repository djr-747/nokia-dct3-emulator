#!/usr/bin/env python3
"""Reproduce call -> hangup -> SMS without restarting the native sender.

One real 3310/ROM6 threaded W64 handset and an automated voice peer run first.
The same handset then submits SMS through its UI; the voice-only peer cannot
claim an SMS receipt. A later native recipient must provide the genuine RP ACK.
This narrows the outgoing-SMS-after-call failure; it does not qualify two native
handsets concurrently, GUI warm reset, ROM4, background sleep or performance.
Run through tools/safe_run.sh. No private handset observation/mutation is used.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sqlite3
import subprocess
import sys

from link_sms_acceptance import (
    Case, DELIVERED, DROM, FIRMWARE, IMAGE, MO_COMPLETE, MO_QUERY, MT_COMPLETE,
    MT_QUERY, OFFLINE, REPLAY, SERVER_QUERY,
)
from link_sms_acceptance_support import (
    Child, Failure, ROOT, provenance, require, rows, sha256, write_json, relay_worker_inputs,
)

REGISTRATION = b"[gsm-link] registration ready (BTS-observed)"
CONNECTED = b"[gsm-link] leg connected"
DISCONNECTED = b"[gsm-link] leg disconnected"
SCENARIOS = tuple(f"voice_then_sms_{direction}_{origin}"
                  for direction in ("mo", "mt") for origin in ("handset", "peer"))


def validate_call(log: Path, report: dict, direction: str, clear_origin="handset"):
    """Require the real local BTS leg and independently observed remote leg."""
    events = []
    with log.open("rb") as stream:
        for line in stream:
            if REGISTRATION in line:
                events.append("registered")
            elif CONNECTED in line:
                events.append("connected")
            elif DISCONNECTED in line:
                events.append("disconnected")
    require(events, ["registered", "connected", "disconnected"],
            "missing, repeated or out-of-order BTS call lifecycle")
    milestones = [item["event"] for item in report.get("milestones", [])]
    if direction not in ("mo", "mt") or clear_origin not in ("handset", "peer"):
        raise Failure("unknown call direction or clear origin")
    terminal = "clear" if clear_origin == "handset" else "mt-hangup" if direction == "mo" else "mo-hangup"
    needed = ["page", "alerting", "mt-connected", terminal] if direction == "mo" else [
        "originate", "mo-alerting", "mo-connected", terminal]
    require(milestones, needed, "automated peer did not observe the expected call lifecycle")
    require(report.get("connects"), 1, "automated peer did not connect exactly once")
    require(report.get("clears"), 1 if clear_origin == "handset" else 0,
            "automated peer observed the wrong clear origin")
    return {"bts_events": events, "peer_events": milestones, "clear_origin": clear_origin}


class VoiceCase(Case):
    def prepare(self):
        super().prepare()
        self.direction, self.clear_origin = self.name.split("_")[3:]
        # Ordinary keypad input, scheduled in MCU RTC cycles. No RAM/UI verdict
        # selects timing. Missing the real call makes validate_call fail closed.
        if self.direction == "mo":
            call = [dict(key=digit, cycle=230_000_000 + i * 8_000_000, hold=1_000_000)
                    for i, digit in enumerate("12345")]
            call.append(dict(key="soft1", cycle=280_000_000, hold=1_000_000))
        else:
            call = [dict(key="soft1", cycle=340_000_000, hold=1_000_000)]
        if self.clear_origin == "handset":
            # The 3310 Navi key selects End. C changes the in-call soft-key label.
            call.append(dict(key="soft1", cycle=545_000_000, hold=1_000_000))
        sms = json.loads((self.out / "keys.json").read_text())
        write_json(self.out / "keys.json", call + [dict(e, cycle=e["cycle"] + self.args.sms_offset_cycles) for e in sms])
        self.manifest["replay_fixture"]["sha256"] = sha256(self.out / "keys.json")
        self.voice = None
        self.log_offset = 0
        self.partial = b""
        self.saw_release_before_sms = False

    def start_voice(self):
        env = {**self.env, "LINK_PEER_HOST": "127.0.0.1", "LINK_PEER_PORT": str(self.port),
               "LINK_PEER_SNI": "localhost", "LINK_PEER_CA": str(self.out / "cert.pem"),
               "LINK_PEER_DEVICE_ID": "recipient", "LINK_PEER_CRED_ID": "test-recipient",
               "LINK_PEER_SECRET_FILE": str(self.out / "recipient.hex"),
               "LINK_PEER_REPORT": str(self.out / "voice.json"),
               "LINK_PEER_RING_DELAY_MS": "500", "LINK_PEER_ANSWER_DELAY_MS": "1000",
               "LINK_PEER_HOLD_SECS": "0", "LINK_PEER_MT_HOLD_SECS": "0",
               "LINK_PEER_WAIT_SECS": "600"}
        if self.clear_origin == "peer":
            env["LINK_PEER_MT_HOLD_SECS" if self.direction == "mo" else "LINK_PEER_HOLD_SECS"] = "10"
        if self.direction == "mt":
            # Start only after genuine local BTS registration. The peer is the
            # remote caller, not a handset-state oracle or an automatic answer.
            env.update(LINK_PEER_ORIGINATE="700001", LINK_PEER_ORIGINATE_DELAY_MS="3000")
        self.voice = Child([self.args.voice_peer], self.out / "voice.log", env)
        self.record_command(self.voice, env)

    def monitor(self):
        log = self.out / "sender.log"
        if not log.exists():
            return  # cap.sh may not have opened its redirect after Popen yet.
        with log.open("rb") as stream:
            stream.seek(self.log_offset)
            chunk = stream.read(65536)
            self.log_offset = stream.tell()
        lines = (self.partial + chunk).split(b"\n")
        self.partial = lines.pop()
        if len(self.partial) > 65536:
            raise Failure("unterminated native log record exceeds the bounded reader")
        for line in lines:
            if REGISTRATION in line and self.voice is None:
                self.start_voice()
            if DISCONNECTED in line:
                # Journal observations are network-owned protocol facts. They
                # cannot drive the handset; SMS keys are already scheduled.
                require(rows(self.out / "sender.sqlite", "SELECT count(*) FROM mo"), [[0]],
                        "SMS admission preceded the observed call release")
                self.saw_release_before_sms = True
        if self.voice is not None and self.voice.process.poll() is not None:
            raise Failure("automated voice peer exited before the handset completed")

    def stop_voice(self):
        voice, self.voice = getattr(self, "voice", None), None
        if voice is not None:
            # SIGTERM is handled by the scripted peer, which writes its census
            # before returning. Child.close also retires the storage/process group.
            voice.close()

    def run(self):
        try:
            self.prepare()
            self.start_relay()
            self.handset("sender", self.args.sender_steps, send=True,
                         monitor=self.monitor, isolate_work=True, gui=self.args.gui)
            if not self.saw_release_before_sms:
                raise Failure("no call release observed before SMS in this handset process")
            self.stop_voice()
            voice_report = json.loads((self.out / "voice.json").read_text())
            self.observe("sender", self.out / "sender.sqlite", MO_QUERY, MO_COMPLETE,
                         "post-call sender lacks durable acceptance and actual air completion")
            self.observe("offline", self.database,
                         "SELECT state,attempts,expires_utc_ms-submitted_utc_ms,tpdu IS NULL "
                         "FROM messages ORDER BY seq", OFFLINE,
                         "voice-only peer falsely received SMS or accepted content was lost")
            self.report["facts"]["call"] = validate_call(
                self.out / "sender.log", voice_report, self.direction, self.clear_origin)
            self.handset("recipient", self.args.recipient_steps, isolate_work=True, gui=self.args.gui)
            self.observe("recipient", self.out / "recipient.sqlite", MT_QUERY, MT_COMPLETE,
                         "recipient lacks a genuine RP receipt and server confirmation")
            self.observe("server", self.database, SERVER_QUERY, DELIVERED,
                         "post-call SMS lacks one genuine delivery and content purge")
            self.report.update(passed=True, qualified_scope=(
                f"3310 native {self.direction.upper()} call, {self.clear_origin} hangup, UI SMS in one sender "
                "process; durable offline acceptance and later genuine native RP receipt"))
        except (Failure, OSError, ValueError, sqlite3.Error, subprocess.SubprocessError) as error:
            self.report["failure"] = str(error) if isinstance(error, Failure) else type(error).__name__
        finally:
            for action in (self.stop_voice, self.stop_relay):
                try:
                    action()
                except (OSError, subprocess.SubprocessError):
                    self.report.update(passed=False, failure="owned child cleanup failed")
            write_json(self.out / "report.json", self.report)
        return self.report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--binary", type=Path, default=ROOT / "build/dct3_boot_trace_gui")
    parser.add_argument("--relay", type=Path, default=ROOT / "build/dct3_link_relayd")
    parser.add_argument("--relay-worker", type=Path, help="storage worker from the relay checkout")
    parser.add_argument("--voice-peer", type=Path, default=ROOT / "build/dct3_link_peer")
    parser.add_argument("--sender-steps", type=int, default=700_000_000)
    parser.add_argument("--recipient-steps", type=int, default=180_000_000)
    parser.add_argument("--sms-offset-cycles", type=int, default=400_000_000,
                        help="explicit RTC offset for the pinned SMS keypad replay")
    parser.add_argument("--only", choices=SCENARIOS)
    parser.add_argument("--gui", action="store_true", help="exercise the real SDL frontend with dummy devices")
    args = parser.parse_args(argv)
    if any(not 1 <= n <= 2_000_000_000 for n in (args.sender_steps, args.recipient_steps)):
        parser.error("native instruction budgets must be in 1..2000000000")
    if not 0 <= args.sms_offset_cycles <= 1_000_000_000:
        parser.error("--sms-offset-cycles must be in 0..1000000000")
    for name in ("out", "binary", "relay", "voice_peer"):
        setattr(args, name, getattr(args, name).absolute())
    args.dsp_exec, args.p1_trace, args.sim_trace = "threaded", False, False
    args.rf_trace, args.mdi_trace, args.counter_trace_after = False, False, None
    storage_inputs = relay_worker_inputs(args.relay, args.relay_worker)
    args.relay_worker = storage_inputs[0]
    artifacts = [args.binary, args.relay, args.voice_peer, FIRMWARE, IMAGE, DROM, REPLAY,
                 ROOT / "third_party/swsim/gsm.json", *storage_inputs]
    for path in artifacts:
        if not path.is_file():
            parser.error("missing input: " + str(path))
    args.out.mkdir(parents=True, mode=0o700)  # Refuse evidence overwrite.
    os.umask(0o077)
    inputs = provenance(artifacts, executables=(args.binary, args.relay, args.voice_peer))
    results = []
    for name in ([args.only] if args.only else SCENARIOS):
        result = VoiceCase(name, args.out / name, args, inputs).run()
        results.append(result)
        print(f"{name}: {'PASS' if result['passed'] else 'FAIL'}", flush=True)
        if not result["passed"]:
            break
    passed = all(r["passed"] for r in results) and (args.only is not None or len(results) == len(SCENARIOS))
    write_json(args.out / "report.json", dict(passed=passed, scenarios=results, provenance=inputs))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
