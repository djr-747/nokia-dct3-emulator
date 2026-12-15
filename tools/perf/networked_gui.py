"""Bounded native voice qualification with the final SMS-enabled runtime.

Coordination uses BTS registration, radio assignment and network peer
milestones. Normal SDL keypad events dial and answer.
Run under tools/safe_run.sh. Each child has bounded capture and an owned
process group. Co-located relay and peer CPU time includes joined storage.
"""
from __future__ import annotations

from contextlib import closing
import hashlib
import json
import math
import os
from pathlib import Path
import secrets
import shlex
import socket
import sqlite3
import subprocess
import sys
import time

from threaded_call import CLEAN_ENV, FW, OBSERVER, logged, one_row, require

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from link_sms_acceptance_support import Child, private_text, wait_listening


def relay_inputs(root, environment=None):
    """Select an independent relay build without inheriting client worker paths."""
    environment = os.environ if environment is None else environment
    binary = Path(environment.get('DCT3_PGO_RELAY_BIN', root/'build/dct3_link_relayd')).resolve()
    worker = Path(environment.get('DCT3_PGO_RELAY_WORKER',
                                  binary.parent.parent/'tools/gsm_link_storage_worker.py')).resolve()
    require(binary.is_file() and os.access(binary, os.X_OK) and worker.is_file(),
            'Build the relay separately and set DCT3_PGO_RELAY_BIN and DCT3_PGO_RELAY_WORKER')
    return binary, worker


class Tail:
    def __init__(self, path):
        self.path, self.offset, self.partial = path, 0, b""

    def lines(self):
        if not self.path.exists():
            return []
        with self.path.open("rb") as stream:
            stream.seek(self.offset)
            raw = stream.read(65536)
            self.offset = stream.tell()
        lines = (self.partial + raw).split(b"\n")
        self.partial = lines.pop()
        require(len(self.partial) <= 65536, "unbounded network qualifier log record")
        return [line.decode("utf-8", errors="replace") for line in lines]


class Coordinator:
    def __init__(self, kind, start_peer, send_key, *, wait_for_idle=False):
        require(kind in ("mo", "mt"), "unknown network call direction")
        self.kind, self.start_peer, self.send_key = kind, start_peer, send_key
        self.registered = False
        self.air_idle = not wait_for_idle
        self.peer_started = self.key_sent = False

    def native(self, lines):
        for line in lines:
            if "[gsm-link] registration ready (BTS-observed)" in line:
                self.registered = True
            elif "[gsm-link] registration lost (BTS-observed)" in line:
                self.registered = False
        self.maybe_start_peer()

    def bts(self, lines):
        for line in lines:
            row = json.loads(line)
            self.air_idle = (row.get("phase_source") == "bts_protocol" and
                             row["phase"] == "idle" and not row["facts"]["assignment"]["valid"])
        self.maybe_start_peer()

    def maybe_start_peer(self):
        if not self.peer_started and self.registered and self.air_idle:
            self.start_peer()
            self.peer_started = True

    def remote(self, lines):
        marker = "link-peer: registered" if self.kind == "mo" else "link-peer: MO leg alerting"
        if not self.key_sent and any(marker in line for line in lines):
            require(self.peer_started, "remote milestone preceded local BTS registration")
            self.send_key(b"D" if self.kind == "mo" else b"A")
            self.key_sent = True


def accounted_cpu(path):
    require(path.stat().st_size <= 65536, "unbounded process-accounting report")
    record = json.loads(path.read_text())
    require(isinstance(record, dict), "invalid process-accounting record")
    require(type(record.get("schema")) is int and record["schema"] == 1 and
            record.get("scope") == "wrapper-and-waited-descendants" and
            type(record.get("returncode")) is int and record["returncode"] == 0,
            "network actor exited unsuccessfully")
    values = [record.get(key) for key in ("cpu_s", "self_cpu_s", "waited_cpu_s", "wall_s")]
    require(all(not isinstance(v, bool) and isinstance(v, (int, float)) and
                math.isfinite(v) and v >= 0 for v in values), "invalid process accounting")
    require(math.isclose(values[0], values[1]+values[2], rel_tol=1e-9, abs_tol=1e-9)
            and values[3] > 0, "incomplete process accounting")
    return values[0]


def sms_database(path, tables):
    require(path.is_file(), "final SMS runtime did not create its durable journal")
    with closing(sqlite3.connect(path.as_uri()+"?mode=ro", uri=True, timeout=1)) as db:
        names = {row[0] for row in db.execute("SELECT name FROM sqlite_master WHERE type='table'")}
    require(set(tables) <= names, "final SMS runtime did not initialize its journal")


def native_facts(text):
    require("[dspb] DSP backend = C54x;" in text and "[gsm-link] leg connected" in text and
            any("[gsm-link] enabled" in line and " sms=1" in line for line in text.splitlines()),
            "real C54x, native voice or final SMS runtime was not enabled")
    require(all(marker in text for marker in (
        "[gsm-cipher] A5/1 registration enabled", "reason=CIPHER-COMPLETE-DECODED",
        "reason=SERVICE-DOWNLINK-CIPHER-ENABLED")), "native A5/1 was not established")
    reset = one_row(text, "REG-RESULT final")
    require(reset["reset_count"] == "0" and reset["reset_reason"] == "0",
            "native reset during qualification")
    return dict(backend="C54x", sms=True, cipher="A5/1", reset_count=0, reset_reason=0)


def check(work, candidate, pcm, steady_rows, rate, *, root, accept_current_speed=False):
    if accept_current_speed:
        from pgo_qualification import current_speed_acceptance
        current_speed_acceptance(hashlib.sha256(Path(candidate).read_bytes()).hexdigest())
    return _run(work, candidate, pcm, steady_rows, rate, root=root,
                mode="qualification", accept_current_speed=accept_current_speed)


def measure(work, candidate, pcm, steady_rows, rate, *, root):
    """Measure both directions without qualifying or granting a speed waiver."""
    return _run(work, candidate, pcm, steady_rows, rate, root=root,
                mode="diagnostic")


def check_early_answer(work, candidate, pcm, steady_rows, rate, *, root):
    """Functional zero-delay MO answer regression, separate from speed proof."""
    return _run(work, candidate, pcm, steady_rows, rate, root=root,
                mode="early-answer")["mo"]


def train(work, generator, pcm, steady_rows, rate, *, root):
    """Collect real Internet counts; this never qualifies an executable.

    Instrumentation is much slower than the use build. Keep the peer up for
    ten wall minutes and bound the native run to the existing 200M training
    budget. Admission still requires real BTS-active speech and both media
    directions, with the final SMS-enabled C54x runtime and no resets.
    """
    return _run(work, generator, pcm, steady_rows, rate, root=root,
                mode="training")


def speech_span(samples, rate, *, profile_training=False, accept_current_speed=False, diagnostic=False):
    start, end = samples[0]["cycles"], samples[-1]["cycles"]
    guest_s = (end-start)/13_000_000
    decoded = samples[-1]["decoded"]-samples[0]["decoded"]
    speed = rate(samples, start, end)
    require(guest_s >= (5 if profile_training else 15) and
            decoded >= (100 if profile_training else 200) and speed > 0 and
            (profile_training or diagnostic or accept_current_speed or speed >= 1.0),
            "network active speech below qualification/training bar")
    return dict(guest_s=guest_s, rate=speed, decoded_frames=decoded)


def _run(work, candidate, pcm, steady_rows, rate, *, root,
         mode, accept_current_speed=False):
    relay_binary, relay_worker = relay_inputs(root)
    relay_files = {'binary': relay_binary, 'worker': relay_worker}
    for module in ('gsm_link_sms_store.py', 'gsm_link_sms_reports.py', 'gsm_link_sms_journal.py'):
        path = relay_worker.parent/module
        require(path.is_file(), 'relay storage runtime module missing: '+module)
        relay_files[module] = path
    relay_hashes = {name: hashlib.sha256(path.read_bytes()).hexdigest()
                    for name, path in relay_files.items()}
    require(mode in ("qualification", "training", "diagnostic", "early-answer"),
            "unknown native network workload")
    profile_training = mode == "training"
    early_only = mode == "early-answer"
    diagnostic = mode in ("diagnostic", "early-answer")
    flags = shlex.split(subprocess.check_output(["sdl2-config", "--cflags"], text=True, env=CLEAN_ENV))
    input_so = work / "network-input.so"
    logged(work / "network-input-build.log", ["cc", "-O2", "-fPIC", "-shared", *flags,
           root / "tests/fixtures/gui_network_input.c", "-ldl", "-o", input_so], env=CLEAN_ENV)
    results = {}
    for kind in (("mo",) if early_only else ("mo", "mt")):
        directory = work / f"network-{kind}"
        directory.mkdir(mode=0o700)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        cert, key = directory / "cert.pem", directory / "key.pem"
        subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes",
                        "-days", "1", "-subj", "/CN=localhost", "-addext",
                        "subjectAltName=DNS:localhost,IP:127.0.0.1", "-keyout", key,
                        "-out", cert], env=CLEAN_ENV, check=True, timeout=20,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        key.chmod(0o600)
        credentials = []
        for extension, suffix in (("700001", "a"), ("700002", "b")):
            secret = secrets.token_hex(32)
            private_text(directory / f"secret-{suffix}.hex", secret+"\n")
            credentials.append(f"{extension} cred-{suffix} dev-{suffix} {secret}\n")
        private_text(directory / "creds.txt", "".join(credentials))
        fifo = directory / "input.fifo"
        os.mkfifo(fifo, 0o600)
        fd = os.open(fifo, os.O_RDWR | os.O_NONBLOCK | os.O_CLOEXEC)
        relay = peer = native = None
        actors = []
        try:
            wrapper = root / "tools/perf/accounted_process.py"

            def actor(name, argv, env):
                child = Child([sys.executable, wrapper, "--report", directory / f"{name}-cpu.json",
                               "--", *argv], directory / f"{name}.log", env, cwd=root)
                actors.append(child)
                return child

            relay = actor("relay", [relay_binary, "--bind", "127.0.0.1",
                          "--port", str(port), "--cert", cert, "--key", key,
                          "--creds", directory / "creds.txt", "--sms-database", directory / "server.sqlite",
                          "--sms-worker", relay_worker], CLEAN_ENV)
            wait_listening(relay, directory / "relay.log")

            # Five-second observer sampling can trim both call edges. Keep
            # enough wall time for >=15 stable guest seconds in normal builds.
            def start_peer():
                nonlocal peer
                env = dict(CLEAN_ENV, LINK_PEER_HOST="127.0.0.1", LINK_PEER_PORT=str(port),
                    LINK_PEER_CA=str(cert), LINK_PEER_DEVICE_ID="dev-b", LINK_PEER_CRED_ID="cred-b",
                    LINK_PEER_SECRET_FILE=str(directory / "secret-b.hex"),
                    LINK_PEER_REPORT=str(directory / "peer-report.json"), LINK_PEER_MEDIA="1",
                    LINK_PEER_MEDIA_FR=str(root / "tests/fixtures/gsm-fr-audio/accept_dl.fr"),
                    LINK_PEER_MEDIA_PERIOD_MS="20", LINK_PEER_WAIT_SECS="1200")
                if kind == "mo":
                    env.update(LINK_PEER_RING_DELAY_MS="0" if profile_training or early_only else "500",
                               LINK_PEER_ANSWER_DELAY_MS="0" if profile_training or early_only else "1000",
                               LINK_PEER_MT_HOLD_SECS="600" if profile_training or early_only else "40")
                else:
                    env.update(LINK_PEER_ORIGINATE="700001", LINK_PEER_ORIGINATE_DELAY_MS="1000",
                               LINK_PEER_HOLD_SECS="600" if profile_training else "40")
                peer = actor("peer", [root / "build/dct3_link_peer"], env)

            def send_key(command):
                require(os.write(fd, command) == 1, "normal keypad input was not queued")

            prefix = directory / "capture"
            # Instrumentation stretches the interval between LU accept and
            # SDCCH teardown. Start MT training from a registered idle radio
            # so the call does not depend on which clocks got there first.
            wait_for_idle = profile_training and kind == "mt"
            coordinator = Coordinator(kind, start_peer, send_key, wait_for_idle=wait_for_idle)
            phase_tail = Tail(directory / "capture.phase.jsonl")
            budget = 200_000_000 if profile_training else 250_000_000 if early_only else 500_000_000
            env = dict(CLEAN_ENV, GUI="1", GUICOSIM="1", DCT3_GUI_MCU_WORKER="1",
                DSP54_COSIM="1", DSP54_EXEC="inline",
                SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy",
                GUI_RENDERER="software", GUIVSYNC="0", GUIREALTIME="0",
                GUI_RENDER_HZ="15", GUIQUITAT=str(budget), LCDOUT=str(prefix.with_suffix(".pgm")),
                CAPTURE_PREFIX=str(prefix), DEBUGINFOD_URLS="", GSM_LINK="1", GSM_LINK_HOST="127.0.0.1",
                GSM_BTS_CIPHER="A5/1", GSM_LINK_PORT=str(port), GSM_LINK_CA=str(cert), GSM_LINK_DEVICE_ID="dev-a",
                GSM_LINK_CRED_ID="cred-a", GSM_LINK_SECRET_FILE=str(directory / "secret-a.hex"),
                GSM_LINK_SMS_DB=str(directory / "client.sqlite"),
                LD_PRELOAD=str(input_so),
                DCT3_NETWORK_INPUT_FIFO=str(fifo), DSP54_PCMIN_FILE=str(pcm), DSP54_PCMIN_RATE="48000")
            native = Child(["gdb", "-nx", "-q", "-batch",
                            "-return-child-result", "-x", OBSERVER, "--args", candidate, FW, str(budget)],
                           directory / "run.log", env, cwd=root)
            actors.append(native)
            native_tail, peer_tail = Tail(directory / "run.log"), Tail(directory / "peer.log")
            deadline = time.monotonic()+1200
            while native.process.poll() is None:
                coordinator.native(native_tail.lines())
                if wait_for_idle and not coordinator.peer_started:
                    coordinator.bts(phase_tail.lines())
                coordinator.remote(peer_tail.lines())
                require(relay.process.poll() is None and (peer is None or peer.process.poll() is None),
                        "network actor exited during native call")
                require(time.monotonic() < deadline, "network qualifier exceeded its wall budget")
                time.sleep(0.1)
            require(native.wait(10) == 0, "network native runtime exited unsuccessfully")
            require(coordinator.peer_started and coordinator.key_sent, "missing public registration/ringing input")
            require((directory / "run.log").stat().st_size < 4*1024**2, "unbounded native qualification log")
            text = (directory / "run.log").read_text(errors="replace")
            native_runtime = native_facts(text)
            peer.close()
            relay.close()
            report = json.loads((directory / "peer-report.json").read_text())
            want = "mt-connected" if kind == "mo" else "mo-connected"
            require(want in [m["event"] for m in report["milestones"]], "remote leg did not connect")
            samples = steady_rows(directory, "active")
            measured = speech_span(samples, rate, profile_training=profile_training,
                                   accept_current_speed=accept_current_speed, diagnostic=diagnostic)
            require(report["tx_datagrams"] > 0 and report["rx_datagrams"] > 0, "network voice media absent")
            sms_database(directory / "client.sqlite", ("mo", "mt"))
            sms_database(directory / "server.sqlite", ("messages",))
            results[kind] = dict(**measured,
                relay_inputs=relay_hashes,
                phase_source="bts_protocol", sms_runtime=True, peer_tx=report["tx_datagrams"],
                peer_rx=report["rx_datagrams"], native_runtime=native_runtime,
                input_so_sha256=hashlib.sha256(input_so.read_bytes()).hexdigest(),
                contention=dict(placement="same-host", relay_cpu_s=accounted_cpu(directory / "relay-cpu.json"),
                                peer_cpu_s=accounted_cpu(directory / "peer-cpu.json")))
            if profile_training or diagnostic:
                results[kind].update(profile_training=profile_training, runtime_qualified=False)
            if diagnostic:
                results[kind]["diagnostic_only"] = True
            if early_only:
                results[kind].update(functional_only=True, scenario="early-answer",
                                     remote_ring_delay_ms=0, remote_answer_delay_ms=0)
            print(f"Networked {kind}: {results[kind]}", flush=True)
        finally:
            os.close(fd)
            # Cleanup every owned group even if one cleanup action fails.
            failures = []
            for child in reversed(actors):
                try:
                    child.close()
                except (OSError, subprocess.SubprocessError) as error:
                    failures.append(type(error).__name__)
            require(not failures, "owned network qualifier cleanup failed")
    require(relay_hashes == {name: hashlib.sha256(path.read_bytes()).hexdigest()
                            for name, path in relay_files.items()},
            'relay binary or storage runtime changed during network workload')
    name = ("training-network.json" if profile_training else
            "early-answer.json" if early_only else
            "diagnostic-network.json" if diagnostic else "network.json")
    (work / name).write_text(json.dumps(results, indent=2)+"\n")
    return results
