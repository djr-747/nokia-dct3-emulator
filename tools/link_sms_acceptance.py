#!/usr/bin/env python3
"""Native UI/TLS SMS acceptance, with real BTS-observed RP acknowledgements.

Cases: self-loopback, sequential handsets separated by an actual relay restart,
and real handset Unicode/concat, GSM7-extension and full-inbox receipts.
Recovery uses genuine UI deletion and RP-SMMA; requested status reports use
the normal MT procedure. These do not qualify all crash windows, ROM4, sleep
or performance. No private handset observation or
mutation is enabled. Run through tools/safe_run.sh; see docs/internet-link-sms-testing.md.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import secrets
import socket
import sqlite3
import subprocess
import sys
import time

from link_sms_acceptance_support import (
    Child, Failure, ROOT, clean_environment, private_text, provenance, require,
    rows, sha256, validate_handset, validate_sms_tail, wait_listening, write_json,
    relay_worker_inputs,
)
from link_sms_fixtures import delivery_report_keys, inbox_readback_keys, inbox_recovery_keys, inbox_vectors, sms_sim_with_capacity, write_vectors

SCENARIOS = ("loopback", "offline_restart", "unicode_mt", "full_inbox", "inbox_recovery", "status_report", "unicode_readback")
FIRMWARE = ROOT / "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"
IMAGE = ROOT / "build/rom6_full_stitched.bin"
DROM = ROOT / "firmware/dsp/rom6/drom.txt"
REPLAY = ROOT / "tests/fixtures/mixed-chain-4leg-replay-3310.json"
MO_QUERY = "SELECT state,air_complete,route_closed,tpdu IS NULL FROM mo"
MT_QUERY = ("SELECT phase,radio_outcome,server_state,rp_cause,tpdu IS NULL "
            "FROM mt ORDER BY created_ms,message_id")
SERVER_QUERY = "SELECT state,attempts,rp_cause,tpdu IS NULL FROM messages ORDER BY seq"
MO_COMPLETE = [["accepted", 1, 0, 1]]
MT_COMPLETE = [["server-confirmed", "handset-acked", "handset-acked", 0, 1]]
DELIVERED = [["handset-acked", 1, 0, 1]]
OFFLINE = [["waiting", 0, 86400000, 0]]


class Case:
    def __init__(self, name, out, args, inputs):
        self.name, self.out, self.args = name, out, args
        out.mkdir(mode=0o700)
        self.env = clean_environment()
        self.server = None
        self.counterpart = None
        self.server_index = 0
        self.database = out / "server.sqlite"
        self.sim = ROOT / "third_party/swsim/gsm.json"
        self.manifest = {"scenario": name, "provenance": inputs, "commands": [], "legs": [],
                         "fixture_order": getattr(args, "fixture_order", "natural")}
        self.report = {"scenario": name, "passed": False, "facts": {},
                       "dsp_execution": getattr(args, "dsp_exec", "threaded"),
                       "qualified_scope": "3310 native UI/TLS SMS with genuine BTS RP receipt"}
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(("127.0.0.1", 0))
            self.port = sock.getsockname()[1]

    def prepare(self):
        subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes",
                        "-days", "1", "-subj", "/CN=localhost", "-addext",
                        "subjectAltName=DNS:localhost,IP:127.0.0.1", "-keyout",
                        str(self.out / "key.pem"), "-out", str(self.out / "cert.pem")],
                       env=self.env, cwd=ROOT, check=True, timeout=20,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        (self.out / "key.pem").chmod(0o600)
        devices = [("12345", "loopback")] if self.name in ("loopback", "status_report") else [
            ("700001", "sender"), ("12345", "recipient")]
        credentials = []
        for extension, device in devices:
            secret = secrets.token_hex(32)
            private_text(self.out / (device + ".hex"), secret + "\n")
            credentials.append(f"{extension} test-{device} {device} {secret}\n")
        private_text(self.out / "creds.txt", "".join(credentials))
        events = json.loads(getattr(self.args, 'replay', REPLAY).read_text())
        events = [dict(key=e["key"], cycle=160000000 + e["after"], hold=e["hold"])
                  for e in events if e["leg"] == "mo-sms-1"]
        if not events:
            raise Failure("native SMS UI replay is empty")
        if self.name == "inbox_recovery":
            events = inbox_recovery_keys()
        if self.name == "status_report":
            events = delivery_report_keys() + [dict(e, cycle=e["cycle"] + 400_000_000) for e in events]
        if self.name == "unicode_readback":
            events = inbox_readback_keys()
        write_json(self.out / "keys.json", events)
        self.manifest["replay_fixture"] = {
            "path": str(self.out / "keys.json"), "sha256": sha256(self.out / "keys.json")}
        if self.name in ("full_inbox", "inbox_recovery"):
            card = sms_sim_with_capacity(json.loads(self.sim.read_text()), 2)
            self.sim = self.out / "two-record-sim.json"
            write_json(self.sim, card)
            self.manifest["sim_fixture"] = {
                "path": str(self.sim), "sha256": sha256(self.sim), "sms_records": 2}

    def start_relay(self):
        self.server_index += 1
        log = self.out / f"relay-{self.server_index}.log"
        argv = [self.args.relay, "--bind", "127.0.0.1", "--port", str(self.port),
                "--cert", str(self.out / "cert.pem"), "--key", str(self.out / "key.pem"),
                "--creds", str(self.out / "creds.txt"), "--sms-database", str(self.database),
                "--sms-worker", str(relay_worker_inputs(
                    self.args.relay, getattr(self.args, 'relay_worker', None))[0])]
        self.server = Child(argv, log, self.env)
        self.record_command(self.server, self.env)
        wait_listening(self.server, log)

    def stop_relay(self):
        if self.server is not None:
            self.server.close()
            self.server = None

    def record_command(self, child, env):
        self.manifest["commands"].append({"argv": child.command, "environment": env})
        write_json(self.out / "manifest.json", self.manifest)

    def start_counterpart(self, files):
        env = {**self.env, "LINK_PEER_HOST": "127.0.0.1", "LINK_PEER_PORT": str(self.port),
               "LINK_PEER_SNI": "localhost", "LINK_PEER_CA": str(self.out / "cert.pem"),
               "LINK_PEER_DEVICE_ID": "sender", "LINK_PEER_CRED_ID": "test-sender",
               "LINK_PEER_SECRET_FILE": str(self.out / "sender.hex"),
               "LINK_PEER_SMS_DB": str(self.out / "sender.sqlite"),
               "LINK_PEER_REPORT": str(self.out / "counterpart.json"),
               "LINK_PEER_SMS_RECEIVE_COUNT": "0", "LINK_PEER_WAIT_SECS": "120"}
        self.counterpart = Child([self.args.peer, *files], self.out / "counterpart.log", env)
        self.record_command(self.counterpart, env)

    def _start_handset(self, device, steps, *, send=False, isolate_work=False, gui=False,
                       input_library=None, input_fifo=None, capture_name=None):
        if (input_library is None) != (input_fifo is None) or (input_library is not None and not gui):
            raise Failure("SDL fixture requires GUI plus both library and private FIFO")
        label = capture_name or device
        if not label or Path(label).name != label or label in (".", ".."):
            raise Failure("invalid handset capture name")
        env = {**self.env, "GUI": "0", "SDL_VIDEODRIVER": "dummy",
               "SDL_AUDIODRIVER": "dummy", "DSP54_COSIM": "1",
               "DSP54_IMAGE": str(getattr(self.args, "image", IMAGE)),
               "DSP54_RATIO_NUM": "7", "DSP54_RATIO_DEN": "2", "DSP54_EXEC": self.args.dsp_exec,
               "DSP54_THREAD_SCHED": "parallel", "DSP54_THREAD_WINDOW": "64",
               "DSP54_JIT": "0", "DSP54_C16_INTRINSIC": "1", "GSM_LIVE_PEER": "1",
               "GSM_LINK": "1", "GSM_LINK_HOST": "127.0.0.1", "GSM_LINK_PORT": str(self.port),
               "GSM_LINK_CA": str(self.out / "cert.pem"), "GSM_LINK_SNI": "localhost",
               "GSM_LINK_DEVICE_ID": device, "GSM_LINK_CRED_ID": "test-" + device,
               "GSM_LINK_SECRET_FILE": str(self.out / (device + ".hex")),
               "GSM_LINK_SMS_DB": str(self.out / (device + ".sqlite")),
               "SWSIM_FS": str(self.sim),
               "SWSIM_FS_OUT": str(self.out / (device + ".swiccfs")),
               "LCDOUT": str(self.out / (label + ".pgm"))}
        if getattr(self.args, 'drom', None) is not None:
            env['DSP54_DROM'] = str(self.args.drom)
        if gui:
            env.update(GUI="1", GUICOSIM="1", GUIQUITAT=str(steps), GUIVSYNC="0",
                       GUIREALTIME="0", GUI_RENDERER="software", GUI_RENDER_HZ="15")
        if input_library is not None:
            env.update(LD_PRELOAD=str(Path(input_library).resolve()),
                       DCT3_NETWORK_INPUT_FIFO=str(Path(input_fifo).resolve()))
        if self.args.p1_trace or self.name == "unicode_readback":
            env.update(DSP54_P1_STREAM_TRACE="1", DSP54_P1_STREAM_TRACE_MAX="100000")
        if self.args.sim_trace:
            env["SIMLOG"] = "1"
        if self.args.rf_trace:
            env.update(DSP54_RF_TX_TRACE="1", DSP54_RF_TX_TRACE_MAX="100000")
        if self.args.mdi_trace:
            env["MDILOG"] = "1"
        if self.args.counter_trace_after is not None:
            env.update(DSP54_CTSI_PORT0FTRACE="1", DSP54_CTSI_PORT0FTRACE_MAX="128",
                       DSP54_CTSI_PORT0FTRACE_AFTER=str(self.args.counter_trace_after))
        if send:
            env.update(REPLAY=str(self.out / "keys.json"), REPLAYSHOT="1")
        log = self.out / (label + ".log")
        work = ROOT
        if isolate_work or self.name in ("inbox_recovery", "status_report", "unicode_readback"):
            # Keep the UI filmstrip inside this case rather than shared build/.
            work = self.out / (label + "-work")
            work.mkdir(mode=0o700)
            (work / "build").mkdir(mode=0o700)
            for name in ("tools", "firmware"):
                (work / name).symlink_to(ROOT / name, target_is_directory=True)
            self.manifest["native_working_directory"] = str(work)
        command=[self.args.binary,getattr(self.args,"firmware",FIRMWARE),str(steps)]
        if input_library is None:
            command=["stdbuf","-oL",*command]
        child = Child(command, log, env, cwd=work)
        try:
            self.record_command(child, env)
        except BaseException:
            child.close()
            raise
        return child, log, work

    def handset(self, device, steps, *, send=False, monitor=None, isolate_work=False, gui=False,
                input_library=None, input_fifo=None, capture_name=None):
        child, log, work = self._start_handset(
            device, steps, send=send, isolate_work=isolate_work, gui=gui,
            input_library=input_library, input_fifo=input_fifo, capture_name=capture_name)
        start = time.monotonic()
        try:
            print(f"{self.name}: native {device}, {steps} steps", flush=True)
            if self.name == "inbox_recovery" or monitor is not None:
                while child.process.poll() is None:
                    if self.name == "inbox_recovery":
                        self.sample_recovery()
                    if monitor is not None:
                        monitor()
                    if time.monotonic() - start >= 480:
                        raise Failure("child exceeded its wall-clock budget")
                    time.sleep(0.25)
                if self.name == "inbox_recovery":
                    self.sample_recovery()
                if monitor is not None:
                    monitor()
            require(child.wait(480), 0, "native emulator exited unsuccessfully")
        finally:
            child.close()
        validate_handset(log)
        if self.name == "unicode_readback":
            self.report["facts"]["bts_final"] = validate_sms_tail(log)
            screenshots = list((work / "build").glob("lcd_ks*.pgm"))
            require(len(screenshots), len(inbox_readback_keys()), "incomplete keypad readback filmstrip")
        self.manifest["legs"].append({"device": device, "steps": steps,
                                     "wall_seconds": round(time.monotonic() - start, 3)})
        write_json(self.out / "manifest.json", self.manifest)

    def sample_recovery(self):
        # Read server-owned protocol facts only. This observation never selects
        # keypad timing or drives admission, and cannot inspect handset state.
        state = rows(self.database, "SELECT state,attempts,rp_cause,tpdu IS NULL,"
                     "(SELECT count(*) FROM memory_notices) FROM messages ORDER BY seq")
        history = self.report["facts"].setdefault("recovery_history", [])
        if not history or history[-1] != state:
            if len(history) >= 64:
                raise Failure("unexpected unbounded recovery transitions")
            history.append(state)

    def verify_recovery(self):
        history = self.report["facts"]["recovery_history"]
        after = 0
        for notices, delivered in ((0, 2), (1, 3)):
            expected = DELIVERED * 2 + ([["handset-acked", 2, 0, 1]] if delivered == 3 else [])
            expected += [["waiting", 1, 22, 0]]
            if delivered == 2:
                expected += [["waiting", 0, 0, 0]]
            try:
                after = history.index([row + [notices] for row in expected], after) + 1
            except ValueError:
                raise Failure("recovery lacks real RP22 before each memory-available notification")
        self.observe("recipient", self.out / "recipient.sqlite", MT_QUERY, MT_COMPLETE * 4,
                     "UI deletion did not recover all genuine handset RP receipts")
        self.observe("notices", self.out / "recipient.sqlite",
                     "SELECT operation_kind,state,air_complete,route_closed FROM mo ORDER BY created_ms,local_id",
                     [["memory-available", "accepted", 1, 0]] * 2,
                     "recipient lacks two durably accepted, air-complete RP-SMMA operations")
        self.observe("server", self.database, SERVER_QUERY,
                     DELIVERED * 2 + [["handset-acked", 2, 0, 1]] * 2,
                     "queued recovery changed delivery identity, attempts or genuine receipt")
        self.observe("server_notices", self.database, "SELECT count(*) FROM memory_notices", [[2]],
                     "server lacks two durable memory-available operations")
        self.report["qualified_scope"] = (
            "3310 two-record SIM: UI erasure and genuine RP-SMMA twice recover RP22 queues; "
            "four genuine RP receipts; no private handset admission inputs")

    def observe(self, name, path, query, expected, failure):
        actual = rows(path, query)
        self.report["facts"][name] = actual
        require(actual, expected, failure)

    def run(self):
        try:
            self.prepare()
            self.start_relay()
            if self.name in ("loopback", "status_report"):
                report = self.name == "status_report"
                self.handset("loopback", self.args.report_steps if report else 280000000, send=True)
                self.observe("sender", self.out / "loopback.sqlite", MO_QUERY, MO_COMPLETE,
                             "sender lacks durable acceptance and actual air completion")
                self.observe("recipient", self.out / "loopback.sqlite", MT_QUERY, MT_COMPLETE * (2 if report else 1),
                             "recipient lacks genuine RP receipt and server confirmation")
                self.observe("server", self.database, SERVER_QUERY, DELIVERED * (2 if report else 1),
                             "server lacks single-attempt receipt and content purge")
                self.observe("validity", self.database,
                             "SELECT expires_utc_ms-submitted_utc_ms FROM messages ORDER BY seq",
                             [[86400000], [259200000]] if report else [[86400000]],
                             "sender's shorter validity was not preserved")
                if report:
                    self.observe("report", self.database, """SELECT
                        r.report_ref=o.report_ref,r.report_address=o.report_address,
                        r.report_submitted_ms=o.submitted_utc_ms,r.report_discharge_ms>=o.submitted_utc_ms,
                        o.report_address IS NOT NULL,r.report_status
                        FROM messages o JOIN messages r ON r.report_origin=o.message_id
                        WHERE o.kind='submit' AND r.kind='status-report'""", [[1,1,1,1,1,0]],
                        "requested report lacks original MR/RA/time or genuine positive result")
                    self.observe("report_reservations", self.database,
                                 "SELECT count(*) FROM report_slots WHERE report_id=''", [[0]],
                                 "settled report left an outstanding reservation")
                    self.report["qualified_scope"] = (
                        "3310 UI enables reports and submits SRR; genuine original MT and subsequent "
                        "status-report RP receipts; no private handset admission inputs")
            elif self.name == "offline_restart":
                self.handset("sender", 260000000, send=True)
                self.observe("sender", self.out / "sender.sqlite", MO_QUERY, MO_COMPLETE,
                             "offline sender lacks durable acceptance and air completion")
                self.observe("offline", self.database,
                             "SELECT state,attempts,expires_utc_ms-submitted_utc_ms,tpdu IS NULL "
                             "FROM messages ORDER BY seq", OFFLINE,
                             "offline queue lost content, validity or attempted early delivery")
                self.stop_relay()
                self.observe("after_stop", self.database,
                             "SELECT state,attempts,tpdu IS NULL FROM messages", [["waiting", 0, 0]],
                             "accepted SMS did not survive relay stop")
                self.start_relay()
                self.handset("recipient", 180000000)
                self.observe("recipient", self.out / "recipient.sqlite", MT_QUERY, MT_COMPLETE,
                             "recipient lacks genuine RP receipt and server confirmation")
                self.observe("server", self.database, SERVER_QUERY, DELIVERED,
                             "server lacks single-attempt receipt after restart")
            else:
                files = write_vectors(self.out, inbox_vectors() if self.name in ("full_inbox", "inbox_recovery") else None)
                if self.name in ("unicode_mt", "unicode_readback") and self.args.fixture_order == "concat-first":
                    files = [files[1], files[2], files[0], files[3]]
                self.start_counterpart(files)
                steps = self.args.recovery_steps if self.name == "inbox_recovery" else self.args.unicode_steps
                self.handset("recipient", self.args.readback_steps if self.name == "unicode_readback" else steps,
                             send=self.name in ("inbox_recovery", "unicode_readback"))
                require(self.counterpart.wait(130), 0, "automated SMS sender did not complete")
                self.observe("sender", self.out / "sender.sqlite", MO_QUERY, MO_COMPLETE * 4,
                             "automated sender lacks four durable accepted submissions")
                if self.name == "inbox_recovery":
                    self.verify_recovery()
                elif self.name == "full_inbox":
                    pending = DELIVERED * 2 + [["waiting", 1, 22, 0], ["waiting", 0, 0, 0]]
                    self.observe("server", self.database, SERVER_QUERY, pending,
                                 "memory-full handset caused accepted SMS loss or premature retry")
                    self.observe("recipient", self.out / "recipient.sqlite", MT_QUERY,
                                 MT_COMPLETE * 2 + [["retry-permitted", "failed", "waiting", 22, 0]],
                                 "full inbox lacks genuine RP error and durable retry permission")
                    self.stop_relay()
                    self.start_relay()
                    self.observe("after_restart", self.database, SERVER_QUERY, pending,
                                 "memory-full queue did not survive actual relay restart")
                    self.report["qualified_scope"] = (
                        "3310 two-record SIM: two genuine RP receipts, genuine RP error 22, "
                        "retention across relay restart; memory-available recovery unqualified")
                else:
                    self.observe("recipient", self.out / "recipient.sqlite", MT_QUERY, MT_COMPLETE * 4,
                             "native handset lacks four genuine RP receipts and confirmations")
                    self.observe("server", self.database, SERVER_QUERY, DELIVERED * 4,
                             "Unicode/concat/extension messages lack single-attempt native delivery")
                self.observe("validity", self.database,
                             "SELECT expires_utc_ms-submitted_utc_ms FROM messages ORDER BY seq",
                             [[259200000]] * 4, "default 72-hour validity was not preserved")
                if self.name in ("unicode_mt", "unicode_readback"):
                    self.report["qualified_scope"] = (
                    "3310 native RP receipts: UCS2, two concatenated UCS2 segments, GSM7 extensions; "
                    "automated sender only, handset display/read state not inspected")
                    if self.name == "unicode_readback":
                        self.report["qualified_scope"] = (
                            "3310 four genuine RP receipts and final physical release; "
                            "keypad readback filmstrip requires separate visual inspection")
            self.report["passed"] = True
        except (Failure, OSError, ValueError, sqlite3.Error, subprocess.SubprocessError) as error:
            self.report["failure"] = str(error) if isinstance(error, Failure) else type(error).__name__
        finally:
            actions = [self.stop_relay]
            if self.counterpart is not None:
                actions.insert(0, self.counterpart.close)
            for action in actions:
                try:
                    action()
                except (OSError, subprocess.SubprocessError):
                    self.report.update(passed=False, failure="owned child cleanup failed")
            write_json(self.out / "report.json", self.report)
        return self.report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path,
                        default=ROOT / "build" / time.strftime("link-sms-acceptance-%Y%m%d-%H%M%S"))
    parser.add_argument("--binary", type=Path, default=ROOT / "build/dct3_boot_trace_gui")
    parser.add_argument("--relay", type=Path, default=ROOT / "build/dct3_link_relayd")
    parser.add_argument("--peer", type=Path, default=ROOT / "build/dct3_link_sms_peer")
    parser.add_argument("--firmware", type=Path, default=FIRMWARE, help="user-owned 3310 flash image")
    parser.add_argument("--image", type=Path, default=IMAGE, help="user-owned stitched ROM6 program")
    parser.add_argument("--drom", type=Path, default=DROM, help="user-owned ROM6 data ROM")
    parser.add_argument("--replay", type=Path, default=REPLAY, help="SMS UI replay fixture")
    parser.add_argument("--relay-worker", type=Path, help="storage worker from the relay checkout")
    parser.add_argument("--unicode-steps", type=int, default=320000000,
                        help="explicit native instruction budget for unicode_mt")
    parser.add_argument("--recovery-steps", type=int, default=900000000,
                        help="explicit native instruction budget for inbox_recovery")
    parser.add_argument("--report-steps", type=int, default=500000000,
                        help="explicit native instruction budget for status_report")
    parser.add_argument("--readback-steps", type=int, default=500000000,
                        help="explicit native instruction budget for unicode_readback")
    parser.add_argument("--dsp-exec", choices=("threaded", "inline"), default="threaded",
                        help="explicit reference-executor comparison; threaded retains parallel W64")
    parser.add_argument("--p1-trace", action="store_true", help="opt-in public BTS P1 diagnostic capture")
    parser.add_argument("--sim-trace", action="store_true", help="opt-in SIM APDU fixture diagnostics")
    parser.add_argument("--rf-trace", action="store_true", help="opt-in bounded RF uplink scheduler diagnostics")
    parser.add_argument("--mdi-trace", action="store_true", help="opt-in produced MDI records (level 1 only)")
    parser.add_argument("--counter-trace-after", type=int,
                        help="opt-in 128 RF-counter diagnostic events after this DSP tick")
    parser.add_argument("--fixture-order", choices=("natural", "concat-first"), default="natural",
                        help="controlled Unicode campaign order; receipt requirements are unchanged")
    parser.add_argument("--only", help="comma-separated scenario names")
    parser.add_argument("--list", action="store_true")
    args = parser.parse_args(argv)
    if args.list:
        print("\n".join(SCENARIOS))
        return 0
    selected = args.only.split(",") if args.only else list(SCENARIOS)
    if not selected or len(set(selected)) != len(selected) or any(n not in SCENARIOS for n in selected):
        parser.error("--only must contain unique supported scenario names")
    if not 1 <= args.unicode_steps <= 2000000000:
        parser.error("--unicode-steps must be in 1..2000000000")
    if not 1 <= args.recovery_steps <= 2000000000:
        parser.error("--recovery-steps must be in 1..2000000000")
    if not 1 <= args.report_steps <= 2000000000:
        parser.error("--report-steps must be in 1..2000000000")
    if not 1 <= args.readback_steps <= 2000000000:
        parser.error("--readback-steps must be in 1..2000000000")
    if args.counter_trace_after is not None and not 0 <= args.counter_trace_after <= 2**64 - 1:
        parser.error("--counter-trace-after must be in 0..UINT64_MAX")
    for name in ('out', 'binary', 'relay', 'peer', 'firmware', 'image', 'drom', 'replay'):
        setattr(args, name, getattr(args, name).absolute())
    storage_inputs = relay_worker_inputs(args.relay, args.relay_worker)
    args.relay_worker = storage_inputs[0]
    artifacts = [args.binary, args.relay, args.firmware, args.image, args.drom, args.replay,
                 ROOT / "third_party/swsim/gsm.json", Path(__file__), *storage_inputs]
    executables = [args.binary, args.relay]
    if set(selected) & {"unicode_mt", "full_inbox", "inbox_recovery", "unicode_readback"}:
        artifacts.append(args.peer)
        executables.append(args.peer)
    for path in artifacts:
        if not path.is_file():
            parser.error("missing input: " + str(path))
    # Refuse existing output even if empty: evidence must never be overwritten.
    args.out.mkdir(parents=True, mode=0o700)
    os.umask(0o077)
    inputs = provenance(artifacts, executables=executables)
    results = []
    for name in selected:
        result = Case(name, args.out / name, args, inputs).run()
        results.append(result)
        print(f"{name}: {'PASS' if result['passed'] else 'FAIL'}", flush=True)
        if not result["passed"]:
            break
    report = {"passed": len(results) == len(selected) and all(r["passed"] for r in results),
              "requested": selected, "scenarios": results, "provenance": inputs,
              "scope": "Native basic SMS only; broader matrix, sleep and PGO remain unqualified."}
    write_json(args.out / "report.json", report)
    print("SMS acceptance report: " + str(args.out / "report.json"), flush=True)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
