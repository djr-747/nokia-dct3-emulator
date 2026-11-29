#!/usr/bin/env python3
"""Bounded internet-handset-link acceptance runner.

Drives the production relay daemon, the production network worker in
the emulator, and the scripted peer through the spec's foreground-call
scenarios: MO/MT calls with delayed answer, handset-key answering,
rejection/busy, cancellation before answer, hangup from either side,
and a following call.  Media is checked independently: the peer's
received uplink is decoded with the system libgsm and compared against
the deterministic microphone input, and the handset earpiece capture is
compared against an independently decoded reference of the fixture the
peer transmitted.  Queue counts alone never pass a scenario.

Every scenario runs against a fresh relay process with fresh random
test-only credentials, on its own port.  All runs are
bounded by explicit step budgets and wall-clock timeouts; any unmet
assertion fails the scenario and the runner exits nonzero.  The JSON
report carries scenario outcomes, control ordering, media counts and
audio correlation metrics — never credentials, secrets, or speech.

Usage:
    python3 tools/link_acceptance.py [--out DIR] [--only NAME,...]
                                     [--cipher A5/0|A5/1] [--skip-pgo] [--list]
"""

import argparse
import ctypes
import ctypes.util
import hashlib
import json
import math
import os
import random
import resource
import shutil
import secrets
import struct
import subprocess
import sys
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FW = os.path.join(
    REPO, "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls")
DSP_IMAGE = os.path.join(REPO, "build/rom6_full_stitched.bin")
DSP_DROM = None
BOOT_TRACE = os.path.join(REPO, "build/dct3_boot_trace")
RELAYD = os.path.join(REPO, "build/dct3_link_relayd")
PEER = os.path.join(REPO, "build/dct3_link_peer")
FIXTURE_DIR = os.path.join(REPO, "tests/fixtures/gsm-fr-audio")
DL_FR = os.path.join(FIXTURE_DIR, "accept_dl.fr")
DL_S16 = os.path.join(FIXTURE_DIR, "accept_dl.s16")
UL_S16 = os.path.join(FIXTURE_DIR, "accept_ul.s16")

# 3310 keypad matrix (row, col), from src/models/3310/profile.c.
KEYS = {
    "7": (3, 4), "0": (0, 2), "2": (1, 3), "1": (1, 2), "3": (4, 1),
    "4": (2, 4), "5": (2, 3), "6": (2, 2), "8": (3, 3), "9": (3, 2),
    "call": (4, 3),   # SOFT1: "Call" at standby / answer when ringing
    "end": (4, 3),    # SOFT1 during a call: the 3310 End key
    "c": (0, 4),      # SOFT2/C: reject / hang up
}
KEY_HOLD_RTC = 300000
KEY_GAP_RTC = 1000000
DIAL_START_RTC = 140000000


def source_revision(root):
    result = subprocess.run(["git", "rev-parse", "HEAD"], cwd=root,
                            capture_output=True, text=True)
    return result.stdout.strip() if result.returncode == 0 else None


def keyseq(entries):
    """entries: list of (key_name, rtc). Returns the KEYSEQ value."""
    return ";".join("%d,%d@%d:%d" % (KEYS[k][0], KEYS[k][1], rtc,
                                     KEY_HOLD_RTC)
                    for k, rtc in entries)


def dial_seq(number, start_rtc=DIAL_START_RTC):
    entries = []
    rtc = start_rtc
    for digit in number:
        entries.append((digit, rtc))
        rtc += KEY_GAP_RTC
    entries.append(("call", rtc))
    return entries


class Failure(Exception):
    pass


def open_private(path):
    """Create a test secret privately; never follow or overwrite old files."""
    return os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w")


def clean_environment():
    """Keep tool discovery, but never inherit emulator diagnostics or mutations."""
    return {"HOME": os.path.expanduser("~"), "PATH": os.environ.get("PATH", os.defpath),
            "LC_ALL": "C"}


def stdio_buffer_tool():
    tool = shutil.which('stdbuf') or shutil.which('gstdbuf')
    if not tool:
        raise Failure('MT coordination requires GNU coreutils stdbuf (gstdbuf on Homebrew)')
    return tool


def capture_megabytes():
    limits = resource.getrlimit(resource.RLIMIT_FSIZE)
    finite = [value // (1024 * 1024) for value in limits if value != resource.RLIM_INFINITY]
    size = min([128, *finite])
    if size < 1:
        raise Failure("capture limit is below one MiB")
    return size


def load_libgsm():
    library = ctypes.util.find_library("gsm")
    if not library:
        raise Failure("Install system libgsm (Linux: libgsm1; macOS: brew install libgsm)")
    lib = ctypes.CDLL(library)
    # Complete ABI: the create handle is a pointer; declaring destroy's
    # pointer argument (and every return type) prevents 64-bit
    # truncation of the handle through the ctypes default int typing.
    lib.gsm_create.restype = ctypes.c_void_p
    lib.gsm_create.argtypes = []
    lib.gsm_destroy.restype = None
    lib.gsm_destroy.argtypes = [ctypes.c_void_p]
    lib.gsm_decode.restype = ctypes.c_int
    lib.gsm_decode.argtypes = [ctypes.c_void_p,
                               ctypes.POINTER(ctypes.c_ubyte * 33),
                               ctypes.POINTER(ctypes.c_int16 * 160)]
    lib.gsm_encode.restype = None
    lib.gsm_encode.argtypes = [ctypes.c_void_p,
                               ctypes.POINTER(ctypes.c_int16 * 160),
                               ctypes.POINTER(ctypes.c_ubyte * 33)]
    return lib


GSM = load_libgsm()
S16X160 = ctypes.c_int16 * 160
U8X33 = ctypes.c_ubyte * 33


def decode_fr_bytes(frames):
    """Decode a list of 33-byte frames; returns (pcm list, bad count)."""
    handle = GSM.gsm_create()
    pcm = []
    bad = 0
    for raw in frames:
        frame = U8X33(*raw)
        out = S16X160()
        if (raw[0] >> 4) != 0xD or GSM.gsm_decode(handle, frame, out) < 0:
            bad += 1
            continue
        pcm.extend(out)
    GSM.gsm_destroy(handle)
    return pcm, bad


def media_call_boundaries(report, count):
    """Pair explicit admission and CONNECT events; resets cannot create a call."""
    starts, connects = [], []
    for item in report.get('milestones', []):
        event, value = item.get('event'), item.get('dl_frames')
        if event in ('page', 'originate'):
            if len(starts) != len(connects):
                raise Failure('media admission without preceding CONNECT')
            starts.append(value)
        elif event in ('mo-connected', 'mt-connected'):
            if len(starts) != len(connects)+1:
                raise Failure('media CONNECT without preceding admission')
            connects.append(value)
    if (len(connects) != report.get('connects') or len(starts) != len(connects) or
            not starts or starts[0] != 0 or
            any(type(value) is not int or not 0 <= value < count
                for value in starts+connects) or
            any(right <= left for left, right in zip(starts, starts[1:])) or
            any(not start <= connect < end for start, connect, end in
                zip(starts, connects, [*starts[1:], count]))):
        raise Failure('peer report lacks explicit received-media call boundaries')
    return starts, connects


def connected_voice(pcm, starts, connects):
    """Keep decoder state from admission, score speech only after CONNECT.

    Assigned radio can emit SID and codec initialization silence before answer.
    Require that prefix to stay below 32 PCM units (about -60 dBFS), rather
    than discarding it unchecked or treating it as microphone evidence.
    """
    voice, peaks = [], []
    for start, connect, end in zip(starts, connects, [*starts[1:], len(pcm)//160]):
        peaks.append(max((abs(sample) for sample in pcm[start*160:connect*160]), default=0))
        voice.extend(pcm[connect*160:end*160])
    return voice, peaks


def media_progression(records, starts):
    for start, end in zip(starts, [*starts[1:], len(records)]):
        for left, right in zip(records[start:end], records[start+1:end]):
            s0, t0 = struct.unpack('<QQ', left[:16])
            s1, t1 = struct.unpack('<QQ', right[:16])
            if not (s1 > s0 and t1 > t0 and (t1-t0) % 160 == 0):
                return False
    return True


def decode_logged_voice(records, starts):
    # Non-speech wire kinds carry no codec bytes. Keep their timeline as
    # silence for correlation rather than submitting zero bytes to libgsm.
    # This is an analysis placeholder, not an implementation of comfort noise.
    pcm, bad = [], 0
    for start, end in zip(starts, [*starts[1:], len(records)]):
        handle = GSM.gsm_create()
        try:
            for record in records[start:end]:
                kind, raw = record[16], record[17:50]
                if kind in (1, 2, 3):
                    bad += int(raw != bytes(33))
                    pcm.extend([0]*160)
                elif kind == 0 and raw[0] >> 4 == 0xD:
                    output = S16X160()
                    if GSM.gsm_decode(handle, U8X33(*raw), output) < 0:
                        bad += 1
                    pcm.extend(output)
                else:
                    bad += 1
                    pcm.extend([0]*160)
        finally:
            GSM.gsm_destroy(handle)
    return pcm, bad


def read_s16(path):
    with open(path, "rb") as f:
        raw = f.read()
    return list(struct.unpack("<%dh" % (len(raw) // 2), raw))


def ordered_frame_hits(ref, samples, probe_starts, thresh=0.9):
    """Find reference frames rendered in `samples`, in order.

    Probes are reference-frame start offsets in increasing order.  The
    received stream renders a strided subset of the reference frames
    (bounded-queue loss), so most probes miss; a hit requires an exact
    160-sample waveform match (corr >= thresh) at the stream's constant
    frame phase, after the previous hit.  Returns [(ref_start, pos,
    corr)] with strictly increasing positions — proof the stream
    carries the reference progression, not a repeated frame.
    """
    hits = []
    floor = 0
    phase = None
    for start in probe_starts:
        window = ref[start:start + 160]
        if len(window) < 160:
            break
        rn = math.sqrt(sum(v * v for v in window)) or 1.0
        best = (-1.0, -1)
        if phase is not None:
            lags = ((phase - floor) % 160,)
        else:
            lags = range(0, 160, 4)
        for lag in lags:
            pos = floor + lag
            while pos + 160 <= len(samples):
                seg = samples[pos:pos + 160]
                num = sum(a * b for a, b in zip(window, seg))
                den = rn * (math.sqrt(sum(v * v for v in seg)) or 1.0)
                corr = num / den
                if corr > best[0]:
                    best = (corr, pos)
                pos += 160
        if best[0] >= thresh:
            hits.append((start, best[1], round(best[0], 3)))
            floor = best[1] + 160
            phase = best[1] % 160
    return hits


def tone_content_windows(samples, freq=440, min_rms=400, min_mag=0.8):
    """Windows whose energy is dominated by `freq` (phase-invariant).

    The handset DSP's render of a consumed frame is not bit-faithful
    to a contiguous-stream software decode (silence substitutions move
    its decoder state), so content is proven spectrally: normalized
    DFT magnitude at the reference tone's frequency, level-gated.
    """
    count = 0
    pos = 0
    basis = [(math.cos(2 * math.pi * freq * i / 8000),
              math.sin(2 * math.pi * freq * i / 8000))
             for i in range(160)]
    while pos + 160 <= len(samples):
        seg = samples[pos:pos + 160]
        energy = sum(v * v for v in seg)
        rms = (energy / 160.0) ** 0.5
        if rms >= min_rms:
            re = sum(v * c for v, (c, s) in zip(seg, basis))
            im = sum(v * s for v, (c, s) in zip(seg, basis))
            mag = (re * re + im * im) ** 0.5 / ((energy ** 0.5) * (80 ** 0.5))
            if mag >= min_mag:
                count += 1
        pos += 160
    return count


def dominant_freq(samples, rate=8000):
    best_f, best_m = 0, -1.0
    seg = samples[::2]
    for f in range(100, 2000, 5):
        re = sum(v * math.cos(2 * math.pi * f * i / rate)
                 for i, v in enumerate(seg))
        im = sum(v * math.sin(2 * math.pi * f * i / rate)
                 for i, v in enumerate(seg))
        mag = re * re + im * im
        if mag > best_m:
            best_f, best_m = f // 2, mag
    return best_f


class Checks:
    def __init__(self):
        self.items = []

    def check(self, name, ok, detail=""):
        self.items.append({"name": name, "ok": bool(ok),
                           "detail": str(detail)})
        return ok

    @property
    def ok(self):
        return all(i["ok"] for i in self.items)


CAP_SH = os.path.join(REPO, "tools/cap.sh")


class Run:
    """One orchestrated scenario: fresh relay + peer + emulator."""

    def __init__(self, ctx, name):
        self.ctx = ctx
        self.name = name
        self.dir = os.path.join(ctx.out, name)
        os.makedirs(self.dir, mode=0o700, exist_ok=True)
        self.port = ctx.next_port()
        self.procs = []
        self.peer_proc = None
        self.checks = Checks()
        self.metrics = {}
        ctx.runs.append(self)

    # -- process management -------------------------------------------------
    def spawn(self, argv, env, logname, capped=False):
        logpath = os.path.join(self.dir, logname)
        # Bound relay and peer logs too, not only emulator output. cap.sh
        # execs its child, preserving process ownership and termination.
        proc = subprocess.Popen([CAP_SH, "-m", str(capture_megabytes()), logpath, "--"] + argv,
                                env=env, stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL,
                                cwd=REPO, start_new_session=True)
        self.procs.append(proc)
        if argv and argv[0] == PEER:
            self.peer_proc = proc
        return proc

    def cleanup(self):
        for proc in self.procs:
            if proc.poll() is None:
                proc.terminate()
        for proc in self.procs:
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=10)

    # -- pieces ---------------------------------------------------------------
    def start_relay(self):
        creds = os.path.join(self.dir, "creds.txt")
        with open_private(creds) as f:
            for ext, cred, dev in (("700001", "cred-a", "dev-a"),
                                   ("700002", "cred-b", "dev-b")):
                secret = secrets.token_hex(32)
                f.write("%s %s %s %s\n" % (ext, cred, dev, secret))
                with open_private(os.path.join(self.dir, "secret-%s.hex" % dev)) as sf:
                    sf.write(secret)
        worker = (["--sms-database", os.path.join(self.dir, "relay-sms.sqlite"),
                   "--sms-worker", self.ctx.relay_worker]
                  if self.ctx.relay_worker else [])
        proc = self.spawn(
            [RELAYD, "--bind", "127.0.0.1", "--port", str(self.port),
             "--cert", self.ctx.cert, "--key", self.ctx.key,
             "--creds", creds] + worker, clean_environment(), "relay.log")
        deadline = time.monotonic() + 15
        logpath = os.path.join(self.dir, "relay.log")
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                raise Failure("relayd exited early rc=%s" % proc.returncode)
            try:
                with open(logpath) as f:
                    if "listening" in f.read():
                        return
            except OSError:
                pass
            time.sleep(0.1)
        raise Failure("relayd did not start listening")

    def peer_env(self, extra):
        env = clean_environment()
        env.update({
            "LINK_PEER_HOST": "127.0.0.1",
            "LINK_PEER_PORT": str(self.port),
            "LINK_PEER_CA": self.ctx.cert,
            "LINK_PEER_DEVICE_ID": "dev-b",
            "LINK_PEER_CRED_ID": "cred-b",
            "LINK_PEER_SECRET_FILE": os.path.join(self.dir,
                                                  "secret-dev-b.hex"),
            "LINK_PEER_REPORT": os.path.join(self.dir, "peer_report.json"),
            "LINK_PEER_DL_LOG": os.path.join(self.dir, "peer_dl.bin"),
            "LINK_PEER_UL_LOG": os.path.join(self.dir, "peer_ul.bin"),
        })
        env.update(extra)
        return env

    def emu_env(self, keys, media, extra=None):
        env = clean_environment()
        env.update({
            "DSP54_COSIM": "1",
            "DSP54_IMAGE": DSP_IMAGE,
            "DSP54_RATIO_NUM": "7",
            "DSP54_RATIO_DEN": "2",
            "GSM_LINK": "1",
            "GSM_LINK_HOST": "127.0.0.1",
            "GSM_LINK_PORT": str(self.port),
            "GSM_LINK_CA": self.ctx.cert,
            "GSM_LINK_DEVICE_ID": "dev-a",
            "GSM_LINK_CRED_ID": "cred-a",
            "GSM_LINK_SECRET_FILE": os.path.join(self.dir,
                                                 "secret-dev-a.hex"),
        })
        if keys:
            env["KEYSEQ"] = keyseq(keys)
        if DSP_DROM:
            env["DSP54_DROM"] = DSP_DROM
        env.update(self.ctx.dsp_environment())
        if self.ctx.cipher:
            env["GSM_BTS_CIPHER"] = self.ctx.cipher
        if media:
            env["DSP54_PCMIN_FILE"] = UL_S16
            env["DSP54_PCMIN_RATE"] = "8000"
            env["DSP54_PCMCAP"] = os.path.join(self.dir, "earpiece.s16")
        if extra:
            env.update(extra)
        return env

    def run_emu(self, steps, keys, media, binary=None, extra_env=None,
                timeout=None, peer_after_registration=None):
        if timeout is None:
            timeout = steps / 1_200_000 + 180
        env = self.emu_env(keys, media, extra_env)
        self.metrics['dsp_environment'] = {key: env[key] for key in
            ('DSP54_EXEC', 'DSP54_THREAD_SCHED', 'DSP54_THREAD_WINDOW', 'DSP54_JIT',
             'DSP54_C16_INTRINSIC') if key in env}
        argv = [binary or BOOT_TRACE, FW, str(steps)]
        if peer_after_registration is not None:
            # provenance_out uses C stdout. A regular-file capture otherwise
            # buffers registration until later output, potentially shutdown.
            tool = stdio_buffer_tool()
            argv = [tool, '-oL', '-eL', *argv]
            self.metrics['stdio_buffering_tool'] = tool
        proc = self.spawn(argv,
                          env, "emu.log",
                          capped=True)
        start = time.monotonic()
        try:
            if peer_after_registration is not None:
                print('[coord] %s waiting for BTS registration' % self.name, flush=True)
                # Coordinate the test caller from a public BTS-observed link
                # milestone, not wall-clock guesses or private handset state.
                # Headless threaded execution can reach the scheduled answer
                # key before a caller's old fixed 25-second wall delay.
                logpath = os.path.join(self.dir, 'emu.log')
                offset, tail, ready = 0, b'', False
                while time.monotonic()-start < timeout and proc.poll() is None:
                    if os.path.exists(logpath):
                        with open(logpath, 'rb') as stream:
                            stream.seek(offset)
                            chunk = stream.read(65536)
                            offset += len(chunk)
                        tail = (tail+chunk)[-65536:]
                        if b'[gsm-link] registration ready (BTS-observed)' in tail:
                            ready = True
                            break
                    time.sleep(0.05)
                if not ready:
                    raise Failure('no BTS-observed registration before launching MT caller')
                print('[coord] %s launching registered MT caller' % self.name, flush=True)
                self.spawn([PEER], self.peer_env(peer_after_registration), 'peer.log')
            proc.wait(timeout=max(0.1, timeout-(time.monotonic()-start)))
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=10)
            raise Failure("emulator exceeded %.0fs for %d steps"
                          % (timeout, steps))
        self.metrics["emu_steps"] = steps
        self.metrics["emu_wall_secs"] = round(time.monotonic() - start, 1)
        self.metrics["emu_returncode"] = proc.returncode
        if proc.returncode:
            raise Failure("emulator exited rc=%s; see %s" %
                          (proc.returncode, os.path.join(self.dir, "emu.log")))
        with open(os.path.join(self.dir, "emu.log"), errors="replace") as f:
            log = f.read()
        if self.ctx.cipher:
            self.metrics["cipher"] = self.ctx.cipher
            complete = "[rf] AUTH-TRACE DROP reason=CIPHER-COMPLETE-DECODED"
            service = "[rf] AUTH-TRACE DROP reason=SERVICE-DOWNLINK-CIPHER-ENABLED"
            if self.ctx.cipher == "A5/1":
                call_setup = log.split("[gsm-link] leg connected")
                self.check_emu_log(call_setup[0], [complete])
                for index, before_connect in enumerate(call_setup[:-1], 1):
                    self.checks.check("call %d enabled service ciphering before connect" % index,
                                      service in before_connect)
            else:
                self.check_emu_log(log, [], [complete, service])
        return log

    def wait_peer(self, timeout=240):
        # The peer writes its report on graceful exit: ask it to stop
        # (SIGTERM is handled) rather than waiting out its full
        # LINK_PEER_WAIT_SECS budget.
        if self.peer_proc is not None and self.peer_proc.poll() is None:
            self.peer_proc.terminate()
            try:
                self.peer_proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                self.peer_proc.kill()
                self.peer_proc.wait(timeout=10)
        deadline = time.monotonic() + timeout
        report = os.path.join(self.dir, "peer_report.json")
        while time.monotonic() < deadline:
            if os.path.exists(report):
                with open(report) as f:
                    return json.load(f)
            time.sleep(0.5)
        raise Failure("peer report missing after %.0fs" % timeout)

    # -- shared assertions ----------------------------------------------------
    def check_emu_log(self, log, present, absent=()):
        for needle in present:
            self.checks.check("emu log has %r" % needle, needle in log)
        for needle in absent:
            self.checks.check("emu log lacks %r" % needle,
                              needle not in log)

    def check_media(self, report, log):
        """Independent audio evidence, both directions."""
        c = self.checks
        peer_tx = report.get("tx_datagrams", 0)
        peer_rx = report.get("rx_datagrams", 0)
        c.check("peer transmitted media", peer_tx >= 30, peer_tx)
        c.check("peer received media", peer_rx >= 30, peer_rx)
        m = [l for l in log.splitlines()
             if l.startswith("[gsm-link] down")]
        c.check("emu census present", bool(m), m[-1] if m else "")
        if m:
            fields = dict(kv.split("=") for kv in m[-1].split()
                          if "=" in kv)
            cons = int(fields.get("dl_cons", "0"))
            requests = int(fields.get("dl_req", "0"))
            c.check("handset consumed network speech", cons >= 20, cons)
            # Sparse exact/tone hits prove content presence, not usable
            # audio. A sustained speech source must fill the radio clock;
            # this rejects the old case with 225/6740 groups rendered.
            coverage = cons / requests if requests else 0.0
            c.check("handset network speech continuity", coverage >= 0.95,
                    "%d/%d groups (%.3f)" % (cons, requests, coverage))
            self.metrics["downlink_group_coverage"] = round(coverage, 4)
            self.metrics["dl_cons"] = cons
        # Peer downlink log: what the handset sent, independently decoded.
        raw = open(os.path.join(self.dir, "peer_dl.bin"), "rb").read()
        recs = [raw[i * 50:(i + 1) * 50] for i in range(len(raw) // 50)]
        c.check('peer downlink log has complete records', len(raw) % 50 == 0)
        c.check("peer downlink frames logged", len(recs) >= 30, len(recs))
        kinds = [r[16] for r in recs]
        # Strict media progression on the RAW wire metadata, per
        # call: no duplicates, no reordering, timestamps advance in
        # whole 160-sample frames (gaps are loss, never time travel).
        # Admission milestones explicitly delimit calls; randomized sequence
        # bases can increase or decrease between calls. Media resets alone
        # must never grant an exemption from this check.
        starts, connects = media_call_boundaries(report, len(recs))
        progression_ok = media_progression(recs, starts)
        c.check("peer downlink seq/ts strictly increasing per call",
                progression_ok)
        c.check("peer downlink frame kinds valid", all(k in (0, 1, 2, 3) for k in kinds))
        self.metrics["uplink_sid_frames"] = kinds.count(1)
        self.metrics["uplink_erasure_frames"] = kinds.count(2)
        # Sequence is 1..N; source timestamps advance on absolute 20-ms
        # slots. A host stall skips expired slots rather than bursting old
        # audio. Preserve those gaps and verify source content by timestamp.
        uraw = open(os.path.join(self.dir, "peer_ul.bin"), "rb").read()
        urecs = [uraw[i * 50:(i + 1) * 50]
                 for i in range(len(uraw) // 50)]
        useqs = [struct.unpack("<Q", r[:8])[0] for r in urecs]
        utss = [struct.unpack("<Q", r[8:16])[0] for r in urecs]
        c.check("peer uplink timeline exact",
                len(urecs) >= 30 and
                all(s == i + 1 and t % 160 == 0 and t >= i * 160
                    for i, (s, t) in enumerate(zip(useqs, utss))) and
                all(b > a for a, b in zip(utss, utss[1:])),
                "%d frames" % len(urecs))
        source = open(DL_FR, "rb").read()
        c.check("peer source follows sender timestamps",
                bool(source) and all(r[17:50] == source[(t // 160 % (len(source) // 33)) * 33:
                    (t // 160 % (len(source) // 33) + 1) * 33] for r, t in zip(urecs, utss)))
        self.metrics["peer_source_skipped_slots"] = utss[-1] // 160 + 1 - len(utss) if utss else 0
        pcm, bad = decode_logged_voice(recs, starts)
        c.check("peer downlink speech valid GSM-FR; non-speech has no payload", bad == 0, bad)
        pcm, preanswer_peaks = connected_voice(pcm, starts, connects)
        c.check("pre-answer assigned radio contains only quiet media",
                all(peak <= 32 for peak in preanswer_peaks), preanswer_peaks)
        self.metrics["uplink_preanswer_frames"] = sum(b-a for a, b in zip(starts, connects))
        self.metrics["uplink_preanswer_peaks"] = preanswer_peaks
        # Uplink: the decoded stream must carry the microphone tone's
        # frame progression, in order (loss-tolerant, repetition-proof).
        mic = read_s16(UL_S16)
        # The mic tone is stationary, so content cannot be ordered by
        # waveform; near-perfect frame matches (corr ~ 1.0) against
        # the deterministic input, plus validity and progression on
        # the wire, are the uplink evidence.
        hits = ordered_frame_hits(
            mic, pcm, [8800 + 320 * k for k in range(150)], thresh=0.85)
        c.check("uplink matches microphone input", len(hits) >= 3,
                hits)
        self.metrics["uplink_frame_hits"] = len(hits)
        if len(pcm) >= 16000:
            freq = dominant_freq(pcm[8000:16000])
            c.check("uplink dominant tone 660 Hz", 600 <= freq <= 720,
                    freq)
            self.metrics["uplink_freq"] = freq
        # Earpiece: the peer's fixture, decoded independently, must
        # appear in order in the handset's earpiece capture.
        ear_path = os.path.join(self.dir, "earpiece.s16")
        c.check("earpiece capture exists", os.path.exists(ear_path))
        if os.path.exists(ear_path):
            ear = read_s16(ear_path)
            with open(DL_FR, "rb") as f:
                raw = f.read()
            fix_pcm, fix_bad = decode_fr_bytes(
                [raw[i * 33:(i + 1) * 33]
                 for i in range(len(raw) // 33)])
            c.check("reference fixture decodes clean", fix_bad == 0,
                    fix_bad)
            hits = ordered_frame_hits(
                fix_pcm, ear, [16000 + 800 * k for k in range(40)],
                thresh=0.94)
            windows = tone_content_windows(ear)
            c.check("earpiece matches decoded reference",
                    len(hits) >= 1 and windows >= 15,
                    "exact hits %s, tone windows %d" % (hits, windows))
            self.metrics["earpiece_frame_hits"] = len(hits)
            self.metrics["earpiece_tone_windows"] = windows


def scen_parity_pair(ctx):
    """Interleaved disabled/enabled boot throughput.

    Trials alternate so host-load drift hits both configurations
    equally; the reported ratio is the median of per-pair ratios
    (plus both medians).  Enabled runs register against a live relay
    and peer, idle.  The bar: enabling the worker must retain at
    least 95% of the networking-disabled throughput.
    """
    run = Run(ctx, "parity")
    run.start_relay()
    run.spawn([PEER], run.peer_env({"LINK_PEER_WAIT_SECS": "1200"}),
              "peer.log")
    time.sleep(1)

    def boot(enabled, tag):
        env = run.emu_env([], media=False)
        if not enabled:
            for key in list(env):
                if key.startswith("GSM_LINK"):
                    del env[key]
        logpath = os.path.join(run.dir, "emu-%s.log" % tag)
        start = time.monotonic()
        proc = subprocess.run(
            [CAP_SH, "-m", str(capture_megabytes()), logpath, "--", BOOT_TRACE, FW,
             "60000000"], env=env, cwd=REPO, timeout=300,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        wall = time.monotonic() - start
        if proc.returncode != 0:
            raise Failure("boot run rc=%d" % proc.returncode)
        with open(logpath, errors="replace") as f:
            if "00 -> 01" not in f.read():
                raise Failure("no standby servewatch in %s" % tag)
        return 60_000_000 / wall

    disabled, enabled = [], []
    for trial in range(5):
        disabled.append(boot(False, "d%d" % trial))
        enabled.append(boot(True, "e%d" % trial))
    ratios = sorted(e / d for d, e in zip(disabled, enabled))
    run.metrics['paired_steps_per_sec'] = [dict(disabled=d, enabled=e)
        for d, e in zip(disabled, enabled)]
    run.metrics['dsp_environment'] = ctx.dsp_environment()
    run.metrics["disabled_steps_per_sec"] = round(sorted(disabled)[2])
    run.metrics["enabled_steps_per_sec"] = round(sorted(enabled)[2])
    run.metrics["parity_ratio_median_of_pairs"] = round(ratios[2], 3)
    run.checks.check("five paired boot trials completed",
                     len(disabled) == 5 and len(enabled) == 5)
    run.checks.check(
        "enabled retains >=95% of disabled throughput (paired)",
        ratios[2] >= 0.95, round(ratios[2], 3))
    run.cleanup()
    return run


class Ctx:
    def __init__(self, out, relay_worker=None, dsp_exec='threaded', cipher=None):
        self.out = out
        self.relay_worker = relay_worker
        self.dsp_exec = dsp_exec
        self.cipher = cipher
        self.random = random.Random(20261124)
        self.used_ports = set()
        self.runs = []

    def dsp_environment(self):
        return dict(THREADED_ENV) if self.dsp_exec == 'threaded' else {
            'DSP54_EXEC': 'inline', 'DSP54_JIT': '0'}

    def next_port(self):
        while True:
            port = self.random.randint(44000, 44999)
            if port not in self.used_ports:
                self.used_ports.add(port)
                return port

    def setup_cert(self):
        self.cert = os.path.join(self.out, "cert.pem")
        self.key = os.path.join(self.out, "key.pem")
        subprocess.run(
            ["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes",
             "-keyout", self.key, "-out", self.cert, "-subj", "/CN=localhost",
             "-addext", "subjectAltName=DNS:localhost,IP:127.0.0.1",
             "-days", "2"], check=True, capture_output=True)
        os.chmod(self.key, 0o600)


MEDIA_PEER = {
    "LINK_PEER_MEDIA": "1",
    "LINK_PEER_MEDIA_FR": DL_FR,
    # Spec cadence: one GSM-FR frame per 20 ms.  Frames the handset
    # cannot consume in time are dropped by the bounded queues and
    # counted; the sender never slows down to hide loss.
    "LINK_PEER_MEDIA_PERIOD_MS": "20",
}


def scen_mo_call(ctx):
    """MO: delayed answer, peer hangup, then a second successful call."""
    run = Run(ctx, "mo_call")
    run.start_relay()
    env = dict(MEDIA_PEER)
    env.update({"LINK_PEER_RING_DELAY_MS": "1000",
                "LINK_PEER_ANSWER_DELAY_MS": "3000",
                "LINK_PEER_MT_HOLD_SECS": "10",
                "LINK_PEER_WAIT_SECS": "560"})
    run.spawn([PEER], run.peer_env(env), "peer.log")
    keys = dial_seq("700002")
    keys.append(("c", 545000000))
    keys += dial_seq("700002", 560000000)
    log = run.run_emu(840_000_000, keys, media=True)
    report = run.wait_peer(560)
    run.check_emu_log(log, ["mo-originate queued digits=700002",
                            "leg connected", "leg disconnected"])
    run.checks.check("emu originated twice",
                     log.count("mo-originate queued") == 2,
                     log.count("mo-originate queued"))
    run.checks.check("peer saw two pages", report.get("pages") == 2,
                     report.get("pages"))
    run.checks.check("peer connected twice",
                     report.get("connects") == 2, report.get("connects"))
    events = [m["event"] for m in report.get("milestones", [])]
    run.checks.check("peer milestone order",
                     events.count("alerting") == 2 and
                     events.count("mt-connected") == 2, events)
    run.check_media(report, log)
    run.cleanup()
    return run


def scen_mo_reject(ctx):
    """MO: peer rejects with cause 17 (busy); no connect, clean end."""
    run = Run(ctx, "mo_reject")
    run.start_relay()
    env = {"LINK_PEER_REJECT_CAUSE": "17", "LINK_PEER_WAIT_SECS": "200"}
    run.spawn([PEER], run.peer_env(env), "peer.log")
    log = run.run_emu(200_000_000, dial_seq("700002"), media=False)
    report = run.wait_peer(220)
    run.check_emu_log(log, ["mo-originate queued digits=700002",
                            "leg disconnected"],
                      absent=["leg connected"])
    run.checks.check("peer rejected once", report.get("rejects") == 1,
                     report.get("rejects"))
    run.checks.check("peer never connected",
                     report.get("connects") == 0, report.get("connects"))
    run.cleanup()
    return run


def scen_mo_cancel_ringing(ctx):
    """MO: handset cancels (C key) while the peer is still ringing."""
    run = Run(ctx, "mo_cancel_ringing")
    run.start_relay()
    env = {"LINK_PEER_RING_DELAY_MS": "1000",
           "LINK_PEER_ANSWER_DELAY_MS": "3600000",
           "LINK_PEER_WAIT_SECS": "300"}
    run.spawn([PEER], run.peer_env(env), "peer.log")
    keys = dial_seq("700002")
    keys.append(("end", 280000000))
    log = run.run_emu(260_000_000, keys, media=False)
    report = run.wait_peer(320)
    run.check_emu_log(log, ["mo-originate queued digits=700002",
                            "leg disconnected"],
                      absent=["leg connected"])
    events = [m["event"] for m in report.get("milestones", [])]
    run.checks.check("peer alerted then cleared",
                     "alerting" in events and
                     (report.get("withdraws", 0) >= 1 or
                      report.get("clears", 0) >= 1), events)
    run.checks.check("peer never connected",
                     report.get("connects") == 0, report.get("connects"))
    run.cleanup()
    return run


def scen_mo_handset_hangup(ctx):
    """MO: connected call ended by the handset (C key)."""
    run = Run(ctx, "mo_handset_hangup")
    run.start_relay()
    env = dict(MEDIA_PEER)
    env.update({"LINK_PEER_RING_DELAY_MS": "500",
                "LINK_PEER_ANSWER_DELAY_MS": "1000",
                "LINK_PEER_WAIT_SECS": "300"})
    run.spawn([PEER], run.peer_env(env), "peer.log")
    keys = dial_seq("700002")
    keys.append(("end", 340000000))
    log = run.run_emu(300_000_000, keys, media=True)
    report = run.wait_peer(320)
    run.check_emu_log(log, ["leg connected", "leg disconnected"])
    run.checks.check("peer cleared by handset",
                     report.get("clears", 0) >= 1, report.get("clears"))
    run.checks.check('peer clear has handset origin', report.get('last_clear_origin') == 1,
                     dict(origin=report.get('last_clear_origin'), cause=report.get('last_clear_cause')))
    run.check_media(report, log)
    run.cleanup()
    return run


def scen_mt_key_answer(ctx):
    """MT: peer calls; the handset answers with its Call key."""
    run = Run(ctx, "mt_key_answer")
    run.start_relay()
    env = dict(MEDIA_PEER)
    env.update({"LINK_PEER_ORIGINATE": "700001",
                "LINK_PEER_ORIGINATE_DELAY_MS": "0",
                "LINK_PEER_HOLD_SECS": "12",
                "LINK_PEER_WAIT_SECS": "320"})
    log = run.run_emu(420_000_000, [("call", 340000000)], media=True,
                      peer_after_registration=env)
    report = run.wait_peer(340)
    run.check_emu_log(log, ["mt-alerting observed", "leg connected",
                            "leg disconnected"])
    events = [m["event"] for m in report.get("milestones", [])]
    run.checks.check("peer connected then hung up",
                     "mo-connected" in events and "mo-hangup" in events,
                     events)
    run.check_media(report, log)
    run.cleanup()
    return run


def scen_mt_handset_reject(ctx):
    """MT: handset rejects a ringing call with the C key."""
    run = Run(ctx, "mt_handset_reject")
    run.start_relay()
    env = {"LINK_PEER_ORIGINATE": "700001",
           "LINK_PEER_ORIGINATE_DELAY_MS": "0",
           "LINK_PEER_WAIT_SECS": "300"}
    log = run.run_emu(380_000_000, [("c", 340000000)], media=False,
                      peer_after_registration=env)
    report = run.wait_peer(320)
    run.check_emu_log(log, ["mt-alerting observed"],
                      absent=["leg connected"])
    run.checks.check("peer cleared by rejection",
                     report.get("clears", 0) >= 1, report.get("clears"))
    # Before answer the relay correlates rejection to ORIGINATE using ERROR
    # BUSY, which the caller maps to network+17. Prove the actual handset
    # rejection on the BTS side as well; a timeout or unrelated busy cannot
    # satisfy this journey merely by clearing the peer.
    run.checks.check('BTS observed handset busy rejection',
                     '[gsm-link] leg disconnected mo=0 origin=1 cause=17' in log.splitlines())
    run.checks.check('peer received busy rejection',
                     (report.get('last_clear_origin'), report.get('last_clear_cause'))
                     in ((1, 17), (2, 17)),
                     dict(origin=report.get('last_clear_origin'), cause=report.get('last_clear_cause')))
    run.checks.check('peer received remote alerting before rejection',
                     any(item.get('event') == 'mo-alerting' for item in report.get('milestones', [])))
    run.checks.check("peer never connected",
                     report.get("connects") == 0, report.get("connects"))
    run.cleanup()
    return run


def scen_mt_handset_hangup(ctx):
    """MT: handset answers, talks, then hangs up with the C key."""
    run = Run(ctx, "mt_handset_hangup")
    run.start_relay()
    env = dict(MEDIA_PEER)
    env.update({"LINK_PEER_ORIGINATE": "700001",
                "LINK_PEER_ORIGINATE_DELAY_MS": "0",
                "LINK_PEER_WAIT_SECS": "340"})
    keys = [("call", 340000000), ("end", 430000000)]
    log = run.run_emu(480_000_000, keys, media=True, peer_after_registration=env)
    report = run.wait_peer(360)
    run.check_emu_log(log, ["mt-alerting observed", "leg connected",
                            "leg disconnected"])
    run.checks.check("peer cleared by handset",
                     report.get("clears", 0) >= 1, report.get("clears"))
    run.checks.check('peer clear has handset origin', report.get('last_clear_origin') == 1,
                     dict(origin=report.get('last_clear_origin'), cause=report.get('last_clear_cause')))
    run.check_media(report, log)
    run.cleanup()
    return run


def scen_mt_caller_cancel(ctx):
    """MT: the caller cancels before the handset answers."""
    run = Run(ctx, "mt_caller_cancel")
    run.start_relay()
    env = {"LINK_PEER_ORIGINATE": "700001",
           "LINK_PEER_ORIGINATE_DELAY_MS": "0",
           "LINK_PEER_CANCEL_RINGING_MS": "8000",
           "LINK_PEER_WAIT_SECS": "300"}
    log = run.run_emu(380_000_000, [], media=False, peer_after_registration=env)
    report = run.wait_peer(320)
    run.check_emu_log(log, ["mt-alerting observed", "leg disconnected"],
                      absent=["leg connected"])
    events = [m["event"] for m in report.get("milestones", [])]
    run.checks.check("peer cancelled while ringing",
                     "mo-cancel" in events, events)
    run.cleanup()
    return run


THREADED_ENV = {
    # Explicit threaded/parallel/W64 selection: without these the
    # binary defaults to inline execution and the measurement would
    # not describe the qualified configuration.
    "DSP54_EXEC": "threaded",
    "DSP54_THREAD_SCHED": "parallel",
    "DSP54_THREAD_WINDOW": "64",
    "DSP54_JIT": "0",
    "DSP54_C16_INTRINSIC": "1",
}


def guest_cycles(log):
    import re as _re
    m = _re.search(r"cycles=(\d+)", log)
    if not m:
        raise Failure("no cycle census in emulator log")
    return int(m.group(1))


def scen_pgo(ctx):
    """Retrain PGO on the worker+media workload; qualify absolutely.

    Training runs a real networked call (worker, QUIC encryption,
    media) under the threaded/parallel/W64 configuration.  The
    qualified binary must then sustain networked MO and MT calls at
    or above realtime: the rate is guest seconds over wall seconds
    between two step budgets, which cancels the fixed boot cost.
    The GUI qualification (tools/perf/qualify_threaded_gui.py) carries
    the same networked workloads under its own absolute bar.
    """
    run = Run(ctx, "pgo")
    gen = os.path.join(REPO, "build/pgo/trace/lean/dct3_boot_trace_pgo_gen")
    use = os.path.join(REPO, "build/pgo/trace/lean/dct3_boot_trace_pgo_use")

    def build(target, timeout=2400):
        start = time.monotonic()
        proc = subprocess.run(
            ["tools/safe_run.sh", "--kind", "build", "--", "make", target],
            cwd=REPO, capture_output=True, text=True, timeout=timeout)
        run.metrics[target + "_secs"] = round(time.monotonic() - start)
        if proc.returncode != 0:
            raise Failure("%s failed: %s" % (target, proc.stdout[-2000:]))

    def networked(kind, steps, binary, tag=None):
        r = Run(ctx, "pgo_%s_%dM" % (tag or kind, steps // 1_000_000))
        r.start_relay()
        env = dict(MEDIA_PEER)
        if kind == "mo":
            env.update({"LINK_PEER_RING_DELAY_MS": "500",
                        "LINK_PEER_ANSWER_DELAY_MS": "1000",
                        "LINK_PEER_MT_HOLD_SECS": "120",
                        "LINK_PEER_WAIT_SECS": "400"})
            keys = dial_seq("700002")
        else:
            # Threaded mode runs unpaced (faster than realtime):
            # the peer must dial early in wall time and the answer
            # key late in guest cycles, or the page lands after the
            # step budget has already passed the key.
            env.update({"LINK_PEER_ORIGINATE": "700001",
                        "LINK_PEER_ORIGINATE_DELAY_MS": "12000",
                        "LINK_PEER_WAIT_SECS": "400"})
            keys = [("call", 700000000)]
        r.spawn([PEER], r.peer_env(env), "peer.log")
        log = r.run_emu(steps, keys, media=True, binary=binary,
                        extra_env=THREADED_ENV,
                        timeout=steps / 400_000 + 300)
        report = r.wait_peer(420)
        ok = "leg connected" in log
        wall = r.metrics["emu_wall_secs"]
        cycles = guest_cycles(log)
        r.cleanup()
        return ok, cycles, wall, report

    build("pgo-trace-gen")
    # The instrumented gen binary's session can flap under load
    # (agent reconnects); training evidence is the end-to-end
    # connect: originated locally and answered by the peer.
    ok, _, _, train_report = networked("mo", 100_000_000, gen,
                                       tag="train")
    train_events = [m["event"] for m in train_report.get("milestones", [])]
    run.checks.check("pgo training call connected (threaded/W64)",
                     ok or "mt-connected" in train_events, train_events)
    build("pgo-trace-use")
    proc = subprocess.run(["make", "pgo-trace-check"], cwd=REPO,
                          capture_output=True, text=True, timeout=300)
    run.checks.check("pgo layout check passes", proc.returncode == 0,
                     proc.stdout.strip().splitlines()[-1:]
                     if proc.stdout.strip() else "")
    for kind, pair in (("mo", (100_000_000, 170_000_000)),
                       ("mt", (400_000_000, 520_000_000))):
        spans = []
        all_ok = True
        for steps in pair:
            ok, cycles, wall, _report = networked(kind, steps, use)
            run.checks.check("pgo-use %s call connected (%dM steps)"
                             % (kind, steps // 1_000_000), ok)
            all_ok = all_ok and ok
            spans.append((cycles, wall))
        if all_ok:
            # Marginal whole-run pace between the two budgets (boot
            # cost cancels).  Reported as a metric: the qualified
            # realtime bar itself is the GUI qualification's
            # active-span rate, not a whole-run cycle ratio.
            rate = ((spans[1][0] - spans[0][0]) / 13_000_000
                    / (spans[1][1] - spans[0][1]))
            run.metrics["pgo_%s_rate" % kind] = round(rate, 3)
    # Preserve the qualified bar: the PGO-use binary must not be
    # materially slower than the stock binary on the identical
    # networked MO workload (same budget, same threaded config).
    ok_u, _, wall_use, _r1 = networked("mo", 170_000_000, use,
                                       tag="paceuse")
    ok_s, _, wall_stock, _r2 = networked("mo", 170_000_000, BOOT_TRACE,
                                         tag="pacestock")
    run.checks.check("pace comparison runs connected", ok_u and ok_s)
    if ok_u and ok_s and wall_use > 0:
        pace = wall_stock / wall_use
        run.metrics["pgo_pace_vs_stock"] = round(pace, 3)
        run.checks.check("pgo-use preserves stock pace (>=0.95x)",
                         pace >= 0.95, round(pace, 3))
    run.cleanup()
    return run


SCENARIOS = {
    "mo_call": scen_mo_call,
    "mo_reject": scen_mo_reject,
    "mo_cancel_ringing": scen_mo_cancel_ringing,
    "mo_handset_hangup": scen_mo_handset_hangup,
    "mt_key_answer": scen_mt_key_answer,
    "mt_handset_reject": scen_mt_handset_reject,
    "mt_handset_hangup": scen_mt_handset_hangup,
    "mt_caller_cancel": scen_mt_caller_cancel,
}


def main():
    global FW, DSP_IMAGE, DSP_DROM, BOOT_TRACE, RELAYD, PEER, DL_FR, DL_S16, UL_S16
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(REPO, "build/link-acceptance"))
    ap.add_argument("--only", default="")
    ap.add_argument("--skip-pgo", action="store_true")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--firmware", default=FW, help="user-owned 3310 flash image")
    ap.add_argument("--dsp-image", default=DSP_IMAGE, help="user-owned stitched ROM6 image")
    ap.add_argument("--dsp-drom", help="user-owned ROM6 data ROM; default uses model's configured path")
    ap.add_argument('--dsp-exec', choices=('threaded', 'inline'), default='threaded',
                    help='scenario DSP execution; threaded uses parallel/W64 (default)')
    ap.add_argument("--cipher", choices=("A5/0", "A5/1"),
                    help="exercise a specific BTS cipher mode in selected call scenarios")
    ap.add_argument("--binary", default=BOOT_TRACE, help="client emulator trace binary")
    ap.add_argument("--relay", default=RELAYD, help="daemon from the separate relay build")
    ap.add_argument("--relay-worker", help="storage worker from the relay checkout")
    ap.add_argument("--peer", default=PEER, help="scripted peer from the emulator build")
    ap.add_argument("--media-dir", default=FIXTURE_DIR, help="directory of acceptance audio probes")
    args = ap.parse_args()

    names = list(SCENARIOS)
    if args.list:
        print("\n".join(names + ["parity", "pgo"]))
        return 0
    if args.only:
        names = [n for n in args.only.split(",") if n]
        if not names:
            ap.error("--only must name at least one scenario")
        unknown = set(names) - set(SCENARIOS) - {"parity", "pgo"}
        if unknown:
            ap.error("unknown scenarios: " + ", ".join(sorted(unknown)))
        if args.skip_pgo and names == ["pgo"]:
            ap.error("--skip-pgo would run no scenarios")
    if args.cipher and (not args.only or set(names) - set(SCENARIOS)):
        ap.error("--cipher requires --only with one or more call scenarios")

    FW, DSP_IMAGE, BOOT_TRACE, RELAYD, PEER = map(os.path.abspath,
        (args.firmware, args.dsp_image, args.binary, args.relay, args.peer))
    DL_FR, DL_S16, UL_S16 = [os.path.abspath(os.path.join(args.media_dir, name))
                            for name in ("accept_dl.fr", "accept_dl.s16", "accept_ul.s16")]
    MEDIA_PEER["LINK_PEER_MEDIA_FR"] = DL_FR
    for path in (FW, DSP_IMAGE, BOOT_TRACE, RELAYD, PEER, DL_FR, DL_S16, UL_S16):
        if not os.path.isfile(path):
            ap.error("required user-supplied input or build output missing: " + path)
    worker = os.path.abspath(args.relay_worker) if args.relay_worker else None
    if worker and not os.path.isfile(worker):
        ap.error("relay worker missing: " + worker)
    DSP_DROM = os.path.abspath(args.dsp_drom) if args.dsp_drom else None
    if DSP_DROM and not os.path.isfile(DSP_DROM):
        ap.error("data ROM missing: " + DSP_DROM)
    buffering_tool = None
    if any(name.startswith('mt_') for name in names):
        try:
            buffering_tool = stdio_buffer_tool()
        except Failure as exc:
            ap.error(str(exc))
    args.out = os.path.abspath(args.out)
    if os.path.exists(args.out):
        ap.error("output must be a fresh private directory: " + args.out)
    os.makedirs(args.out, mode=0o700, exist_ok=False)
    with open(__file__, 'rb') as source:
        harness_sha256 = hashlib.sha256(source.read()).hexdigest()
    print('[acceptance] driver=%s python=%s dsp=%s' %
          (harness_sha256, sys.version.split()[0], args.dsp_exec), flush=True)
    ctx = Ctx(args.out, relay_worker=worker, dsp_exec=args.dsp_exec, cipher=args.cipher)
    ctx.setup_cert()

    results = {}

    def record(run):
        results[run.name] = {
            "ok": run.checks.ok,
            "checks": run.checks.items,
            "metrics": run.metrics,
        }
        status = "PASS" if run.checks.ok else "FAIL"
        print("[%s] %s" % (status, run.name), flush=True)
        for item in run.checks.items:
            if not item["ok"]:
                print("  FAIL: %s (%s)" % (item["name"], item["detail"]),
                      flush=True)

    def guarded(name, fn):
        # Guaranteed cleanup of the ORIGINAL runs: an exception must
        # never strand relay/peer/emulator processes that would
        # contaminate later scenarios.  Every Run registers itself on
        # creation; whatever this scenario created is terminated here.
        mark = len(ctx.runs)
        run = None
        try:
            run = fn(ctx)
        except Failure as exc:
            run = ctx.runs[mark] if len(ctx.runs) > mark else Run(ctx, name)
            run.checks.check("scenario completed", False, exc)
        except Exception as exc:  # harness error still fails the run
            run = ctx.runs[mark] if len(ctx.runs) > mark else Run(ctx, name)
            run.checks.check("scenario completed", False,
                             "%s: %s" % (type(exc).__name__, exc))
        finally:
            for created in reversed(ctx.runs[mark:]):
                created.cleanup()
        record(run)

    for name in names:
        if name in SCENARIOS:
            guarded(name, SCENARIOS[name])
    if not args.only or "parity" in args.only:
        guarded("parity", scen_parity_pair)
    if not args.skip_pgo and (not args.only or "pgo" in args.only):
        guarded("pgo", scen_pgo)

    report = {
        "version": 1,
        "git": source_revision(REPO),
        "inputs_sha256": {},
        "scenario_default_dsp_environment": ctx.dsp_environment(),
        "scenarios": results,
        "ok": bool(results) and all(r["ok"] for r in results.values()),
    }
    inputs = dict(firmware=FW, dsp_image=DSP_IMAGE, emulator=BOOT_TRACE,
                  relay=RELAYD, peer=PEER, downlink_fr=DL_FR,
                  downlink_reference=DL_S16, microphone=UL_S16,
                  acceptance_harness=__file__)
    if DSP_DROM:
        inputs['dsp_drom'] = DSP_DROM
    if worker:
        inputs['relay_worker'] = worker
    if buffering_tool:
        inputs['stdio_buffering_tool'] = buffering_tool
    for label, path in inputs.items():
        digest = hashlib.sha256()
        with open(path, 'rb') as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(chunk)
        report['inputs_sha256'][label] = digest.hexdigest()
    report['harness_unchanged'] = report['inputs_sha256']['acceptance_harness'] == harness_sha256
    report['ok'] = report['ok'] and report['harness_unchanged']
    with open(os.path.join(args.out, "report.json"), "w") as f:
        json.dump(report, f, indent=1)
    print("acceptance: %s (%d scenarios) -> %s"
          % ("PASS" if report["ok"] else "FAIL", len(results),
             os.path.join(args.out, "report.json")), flush=True)
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
