#!/usr/bin/env python3
"""Encode mono signed 16-bit little-endian PCM (.s16) as GSM-FR frames (.fr).

The emulator's downlink TCH fill ("fish") is a playlist of 33-byte GSM-FR
codec frames (src/host/tch_audio_fixture.c). Pointing GSM_TCH_FISH_FR at
your own .fr file replaces the fish with your audio on the downlink —
one transcode (encoded here, decoded once in the DSP earpiece path), so
none of the round-trip volume loss of the uplink-echo path.

For a 48 kHz recording in takes/hello.s16, run
    make pcm-resample  # also built with the normal GUI
    python3 tools/take_to_fr.py takes/hello.s16 --rate 48000
    GSM_TCH_FISH_FR=takes/hello.fr <your usual GSM_CALL_P1=1 ... ./run recipe>

Notes:
  - Input is resampled to 8 kHz mono with the same band-limited host adapter
    as the live microphone. Existing 8 kHz input passes through exactly.
  - Encoding uses system libgsm (libgsm.so.1) through ctypes. Build the small
    native resampler with make pcm-resample; no additional audio library is used.
  - DL fill loops every frame_count groups, and the fixture caps at 32768
    frames (~655 s). Longer takes are rejected — split them.
"""

import argparse
import ctypes
import ctypes.util
import os
from pathlib import Path
import re
import struct
import subprocess
import sys

FRAME_SAMPLES = 160
FRAME_BYTES = 33
TARGET_RATE = 8000
MAX_FRAMES = 32768


def load_gsm():
    name = ctypes.util.find_library("gsm")
    if not name:
        sys.exit("error: libgsm not found (need libgsm.so.1 for gsm_encode).")
    lib = ctypes.CDLL(name)
    lib.gsm_create.restype = ctypes.c_void_p
    lib.gsm_create.argtypes = []
    lib.gsm_encode.argtypes = [ctypes.c_void_p,
                               ctypes.POINTER(ctypes.c_int16 * FRAME_SAMPLES),
                               ctypes.POINTER(ctypes.c_ubyte * FRAME_BYTES)]
    lib.gsm_encode.restype = None
    lib.gsm_destroy.argtypes = [ctypes.c_void_p]
    lib.gsm_destroy.restype = None
    return lib


def read_s16(path):
    with open(path, "rb") as f:
        raw = f.read()
    if len(raw) < 2 or len(raw) & 1:
        sys.exit(f"error: {path} is empty or odd-sized; not S16LE mono.")
    n = len(raw) // 2
    return list(struct.unpack("<%dh" % n, raw))


def resample_8k(samples, rate):
    if not 1000 <= rate <= 384000:
        raise ValueError("sample rate must be between 1000 and 384000 Hz")
    if rate == TARGET_RATE:
        return samples
    root = Path(__file__).resolve().parents[1]
    binary = root / "build/dct3_pcm_resample"
    sources = [root / name for name in ("tools/pcm_resample.c", "src/host/pcm_input.c",
                                       "src/host/pcm_input.h")]
    if (not binary.is_file() or
            binary.stat().st_mtime_ns < max(p.stat().st_mtime_ns for p in sources)):
        raise ValueError("build the current resampler first: make pcm-resample")
    raw = struct.pack("<%dh" % len(samples), *samples)
    result = subprocess.run([str(binary), str(rate), str(len(samples))], input=raw,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            check=True, timeout=120)
    expected = len(samples) * TARGET_RATE // rate
    if len(result.stdout) != expected * 2:
        raise ValueError("native resampler returned an unexpected sample count")
    return list(struct.unpack("<%dh" % expected, result.stdout))


def main():
    ap = argparse.ArgumentParser(description="Encode a mic take to GSM-FR "
                                 "downlink fill (.fr).")
    ap.add_argument("take", help="input .s16 take (mono S16LE)")
    ap.add_argument("--rate", type=int, default=0,
                    help="take rate in Hz (default: read NNk from filename, "
                    "else 48000)")
    ap.add_argument("--out", default=None,
                    help="output .fr path (default: take basename + .fr)")
    args = ap.parse_args()

    rate = args.rate
    if not rate:
        m = re.search(r"(\d+)k", os.path.basename(args.take))
        rate = int(m.group(1)) * 1000 if m else 48000
    print(f"take rate: {rate} Hz", file=sys.stderr)

    try:
        pcm8 = resample_8k(read_s16(args.take), rate)
    except (ValueError, OSError, subprocess.SubprocessError) as exc:
        sys.exit(f"error: {exc}")
    peak = max(abs(v) for v in pcm8) if pcm8 else 0
    frames = len(pcm8) // FRAME_SAMPLES
    dropped_ms = (len(pcm8) % FRAME_SAMPLES) / TARGET_RATE * 1000.0
    if frames == 0:
        sys.exit("error: take shorter than one 20 ms FR frame.")
    if frames > MAX_FRAMES:
        sys.exit(f"error: {frames} frames exceeds the DL fixture cap "
                 f"({MAX_FRAMES} ~= 655 s); split the take.")
    print(f"8 kHz peak {peak}, {frames} FR frames "
          f"({frames * 20} ms audio, trailing {dropped_ms:.1f} ms dropped)",
          file=sys.stderr)

    lib = load_gsm()
    handle = lib.gsm_create()
    if not handle:
        sys.exit("error: gsm_create failed.")
    InBuf = ctypes.c_int16 * FRAME_SAMPLES
    OutBuf = ctypes.c_ubyte * FRAME_BYTES
    out = bytearray()
    try:
        for i in range(frames):
            ibuf = InBuf(*pcm8[i * FRAME_SAMPLES:(i + 1) * FRAME_SAMPLES])
            obuf = OutBuf()
            lib.gsm_encode(handle, ibuf, obuf)
            out += bytes(obuf)
    finally:
        lib.gsm_destroy(handle)

    dest = args.out
    if not dest:
        base = os.path.splitext(args.take)[0]
        dest = base + ".fr"
    with open(dest, "wb") as f:
        f.write(out)
    print(f"wrote {dest}: {frames} frames, {len(out)} bytes")
    print(f"use: GSM_TCH_FISH_FR={dest} <your GSM_CALL recipe>")


if __name__ == "__main__":
    main()
