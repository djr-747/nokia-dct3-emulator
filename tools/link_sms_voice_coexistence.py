#!/usr/bin/env python3
"""Native MT call with a durably queued SMS, followed by genuine radio delivery.

One handset, an ordinary voice peer and an ordinary SMS sender use the production
relay. Normal SDL keys answer; the remote peer hangs up after a fixed interval.
BTS/network facts select test actions. Private handset observation is disabled.
This qualifies coexistence ordering, not performance or complete audio quality.
Run through tools/safe_run.sh with the exclusive emulator slot.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import secrets
import sqlite3
import subprocess
import sys
import time

from link_sms_acceptance import Case, DROM, FIRMWARE, IMAGE, MO_COMPLETE, MO_QUERY, REPLAY
from link_sms_acceptance_support import (
    Child, Failure, ROOT, private_text, provenance, require, rows, sha256, validate_sms_tail, write_json,
    relay_worker_inputs,
)
from link_sms_fixtures import inbox_vectors, write_vectors
from link_sms_voice_recovery import CONNECTED, DISCONNECTED, REGISTRATION, validate_call


def require_queued(server, recipient):
    require(server, [["waiting", 0, "", 0]],
            "accepted SMS attempted radio delivery or lost content during the call")
    require(recipient, [[0]], "recipient admitted SMS during the connected call")


def require_delivered(server, recipient):
    require(server, [["handset-acked", 1, "handset-acked", 1]],
            "queued SMS lacks one genuine receipt and payload purge")
    require(recipient, [["server-confirmed", "handset-acked", "handset-acked", 1]],
            "native recipient lacks a server-confirmed genuine RP acknowledgement")


def validate_pcm_input(path):
    records = []
    with path.open(errors="replace") as stream:
        for line in stream:
            if line.startswith("[pcmin-file] input="):
                records.append(dict(item.split("=", 1) for item in line.split()[1:]))
    require(len(records), 1, "missing or repeated PCM input census")
    value = records[0]
    expected = dict(input="5760000", source_rate="48000", target_rate="8000",
                    underflow="0", overflow_drop="0", latency_drop="0", gate_denials="0")
    if (any(value.get(k) != v for k, v in expected.items()) or
            int(value.get("output", "0")) < 16000 or int(value.get("nonzero", "0")) <= 0):
        raise Failure("native call did not consume clean non-silent deterministic PCM")
    return {k: value[k] for k in (*expected, "output", "nonzero")}


class Tail:
    def __init__(self, path):
        self.path, self.offset, self.partial = path, 0, b""

    def lines(self):
        if not self.path.is_file():
            return []
        with self.path.open("rb") as stream:
            stream.seek(self.offset)
            raw = stream.read(65536)
            self.offset = stream.tell()
        lines = (self.partial + raw).split(b"\n")
        self.partial = lines.pop()
        if len(self.partial) > 65536:
            raise Failure("unterminated coexistence log record exceeds its bound")
        return lines


class CoexistCase(Case):
    SERVER = "SELECT state,attempts,attempt_outcome,tpdu IS NULL FROM messages ORDER BY seq"
    RECIPIENT = "SELECT phase,radio_outcome,server_state,tpdu IS NULL FROM mt"

    def prepare(self):
        super().prepare()
        secret = secrets.token_hex(32)
        private_text(self.out / "voice.hex", secret + "\n")
        with (self.out / "creds.txt").open("a") as stream:
            stream.write(f"700002 test-voice voice {secret}\n")
        pcm = self.out / "input.s16"
        period = b"".join(((min(i, 240-i)-60)*400).to_bytes(2, "little", signed=True)
                          for i in range(240))
        with pcm.open("xb") as stream:
            stream.write(period * 24000)
        self.env.update(DSP54_PCMIN_FILE=str(pcm), DSP54_PCMIN_RATE="48000")
        self.manifest["pcm_fixture"] = dict(path=str(pcm), samples=5_760_000,
                                           sha256=sha256(pcm))
        self.fifo = self.out / "input.fifo"
        os.mkfifo(self.fifo, 0o600)
        self.input_fd = os.open(self.fifo, os.O_RDWR | os.O_NONBLOCK | os.O_CLOEXEC)
        self.native_tail, self.voice_tail = Tail(self.out / "recipient.log"), Tail(self.out / "voice.log")
        self.events = []
        self.answered = self.submitted = self.sender_finished = self.quit_sent = False
        self.queued_at = self.receipt_at = None
        self.queued_samples = 0

    def start_voice(self):
        env = {**self.env, "LINK_PEER_HOST": "127.0.0.1", "LINK_PEER_PORT": str(self.port),
               "LINK_PEER_SNI": "localhost", "LINK_PEER_CA": str(self.out / "cert.pem"),
               "LINK_PEER_DEVICE_ID": "voice", "LINK_PEER_CRED_ID": "test-voice",
               "LINK_PEER_SECRET_FILE": str(self.out / "voice.hex"),
               "LINK_PEER_REPORT": str(self.out / "voice.json"),
               "LINK_PEER_ORIGINATE": "12345", "LINK_PEER_ORIGINATE_DELAY_MS": "1000",
               "LINK_PEER_HOLD_SECS": "18", "LINK_PEER_WAIT_SECS": "600",
               "LINK_PEER_MEDIA": "1", "LINK_PEER_MEDIA_PERIOD_MS": "20",
               "LINK_PEER_MEDIA_FR": str(ROOT / "tests/fixtures/gsm-fr-audio/accept_dl.fr")}
        self.voice = Child([self.args.voice_peer], self.out / "voice.log", env)
        self.record_command(self.voice, env)

    def key(self, value):
        require(os.write(self.input_fd, value), 1, "normal SDL input was not queued")

    def monitor(self):
        now = time.monotonic()
        for line in self.native_tail.lines():
            if REGISTRATION in line:
                self.events.append("registered")
                if self.voice is None:
                    self.start_voice()
            elif CONNECTED in line:
                self.events.append("connected")
                require(self.answered, True, "call connected without normal answer-key input")
                if self.submitted:
                    raise Failure("repeated native call connection")
                self.start_counterpart(write_vectors(self.out, inbox_vectors()[:1]))
                self.submitted = True
            elif DISCONNECTED in line:
                self.events.append("disconnected")
                if self.queued_at is None or now - self.queued_at < 5 or self.queued_samples < 10:
                    raise Failure("call ended without a sustained durably queued SMS witness")
                self.report["facts"]["queued_while_connected"] = dict(
                    samples=self.queued_samples, wall_s=now-self.queued_at,
                    server_state="waiting", attempts=0, recipient_air_records=0)
        for line in self.voice_tail.lines():
            if b"link-peer: MO leg alerting" in line and not self.answered:
                self.key(b"A")
                self.answered = True
        if self.voice is not None and self.voice.process.poll() is not None:
            raise Failure("voice counterpart exited before normal test completion")
        if not self.submitted:
            return
        if self.counterpart.process.poll() is not None and not self.sender_finished:
            require(self.counterpart.wait(1), 0, "SMS sender failed")
            require(rows(self.out / "sender.sqlite", MO_QUERY), MO_COMPLETE,
                    "scripted sender lacks durable acceptance")
            self.sender_finished = True
        server = rows(self.database, self.SERVER)
        if not server:
            return
        if "disconnected" not in self.events:
            require_queued(server, rows(self.out / "recipient.sqlite", "SELECT count(*) FROM mt"))
            self.queued_samples += 1
            if self.queued_at is None:
                self.queued_at = now
        elif server == [["handset-acked", 1, "handset-acked", 1]]:
            recipient = rows(self.out / "recipient.sqlite", self.RECIPIENT)
            if recipient != [["server-confirmed", "handset-acked", "handset-acked", 1]]:
                return  # Server commit may precede the client's confirmation commit.
            require_delivered(server, recipient)
            if self.receipt_at is None:
                self.receipt_at = now
            if now-self.receipt_at >= 3 and not self.quit_sent:
                self.key(b"Q")
                self.quit_sent = True

    def run(self):
        self.voice = None
        try:
            self.prepare()
            self.start_relay()
            self.handset("recipient", 4_000_000_000, gui=True, isolate_work=True,
                         input_library=self.args.input_library, input_fifo=self.fifo,
                         monitor=self.monitor)
            require(self.quit_sent, True, "queued SMS never completed after call release")
            require(self.sender_finished, True, "scripted submit did not finish")
            require(self.events, ["registered", "connected", "disconnected"], "unexpected native call lifecycle")
            self.voice.close()
            self.voice = None
            report = json.loads((self.out / "voice.json").read_text())
            call = validate_call(self.out / "recipient.log", report, "mt", "peer")
            if report.get("tx_datagrams", 0) < 200 or report.get("rx_datagrams", 0) < 200:
                raise Failure("connected call lacks sustained speech in both directions")
            require_delivered(rows(self.database, self.SERVER), rows(self.out / "recipient.sqlite", self.RECIPIENT))
            self.report["facts"]["bts_final"] = validate_sms_tail(self.out / "recipient.log")
            self.report["facts"]["pcm_input"] = validate_pcm_input(self.out / "recipient.log")
            self.report["facts"]["voice"] = dict(
                events=self.events, peer_events=call["peer_events"],
                tx_datagrams=report["tx_datagrams"], rx_datagrams=report["rx_datagrams"])
            self.report.update(passed=True, qualified_scope=(
                "3310 native MT call with bidirectional speech; accepted SMS waits without an air attempt, "
                "then one genuine RP acknowledgement and physical release after remote hangup; no performance claim"))
        except (Failure, OSError, ValueError, sqlite3.Error, subprocess.SubprocessError) as error:
            self.report["failure"] = str(error) if isinstance(error, Failure) else type(error).__name__
        finally:
            actions = []
            if hasattr(self, "input_fd"):
                actions.append(lambda: os.close(self.input_fd))
            for child in (self.voice, self.counterpart):
                if child is not None:
                    actions.append(child.close)
            actions.append(self.stop_relay)
            for action in actions:
                try:
                    action()
                except (OSError, subprocess.SubprocessError):
                    self.report.update(passed=False, failure="owned child cleanup failed")
            write_json(self.out / "report.json", self.report)
        return self.report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--input-library", required=True, type=Path)
    parser.add_argument("--binary", type=Path, default=ROOT / "build/dct3_boot_trace_gui")
    parser.add_argument("--relay", type=Path, default=ROOT / "build/dct3_link_relayd")
    parser.add_argument("--relay-worker", type=Path, help="storage worker from the relay checkout")
    parser.add_argument("--peer", type=Path, default=ROOT / "build/dct3_link_sms_peer")
    parser.add_argument("--voice-peer", type=Path, default=ROOT / "build/dct3_link_peer")
    args = parser.parse_args()
    for name in ("out", "input_library", "binary", "relay", "peer", "voice_peer"):
        setattr(args, name, getattr(args, name).absolute())
    args.dsp_exec, args.p1_trace, args.sim_trace = "threaded", True, False
    args.rf_trace, args.mdi_trace, args.counter_trace_after = False, False, None
    storage_inputs = relay_worker_inputs(args.relay, args.relay_worker)
    args.relay_worker = storage_inputs[0]
    artifacts = [args.binary, args.relay, args.peer, args.voice_peer, args.input_library, Path(__file__),
                 FIRMWARE, IMAGE, DROM, REPLAY, ROOT / "third_party/swsim/gsm.json", *storage_inputs]
    for path in artifacts:
        if not path.is_file():
            parser.error("missing input: " + str(path))
    args.out.mkdir(parents=True, mode=0o700)
    os.umask(0o077)
    inputs = provenance(artifacts, executables=(args.binary, args.relay, args.peer, args.voice_peer))
    result = CoexistCase("voice_sms_coexistence", args.out / "case", args, inputs).run()
    write_json(args.out / "report.json", dict(passed=result["passed"], scenario=result, provenance=inputs))
    print("native voice/SMS coexistence: " + ("PASS" if result["passed"] else "FAIL"), flush=True)
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
