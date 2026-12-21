"""Verify decoded 5110 earpiece audio in ordinary incoming and outgoing GUI calls."""
from array import array
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import wave


def pcm(data):
    values = array("h")
    values.frombytes(data)
    if sys.byteorder == "big":
        values.byteswap()
    return values


# The 5110 NSE-1 v5.30 firmware uses a different speech response with an
# empty accessory connector. These Q15 taps are a compact fit to the stock
# incoming-call capture. They also match the separate outgoing speech and
# Seq01 replays. Keep this transform on the test reference only.
HANDSET_EAR_TAPS = (
    349, -934, -224, 924, 1079, -2982, -482, 2714, -2,
    53, -19, -13, -44, 10, -17, 33, -57,
)


def handset_ear_reference(samples):
    # The BTS repeats the speech fixture, including at the wrap point.
    radius = len(HANDSET_EAR_TAPS) // 2
    wrapped = samples[-radius:] + samples + samples[:radius]
    return [
        sum(tap * wrapped[index + offset]
            for offset, tap in enumerate(HANDSET_EAR_TAPS)) // 32768
        for index in range(len(samples))
    ]


def alignment_keys(signs):
    # At 8 kHz a 4 ms window works for speech. Low notes in the generated
    # fixture need more time to cross zero four times. Try 12 ms as well.
    for width in (32, 96):
        for index in range(0, len(signs) - width + 1, 157):
            key = signs[index:index + width]
            if sum(a != b for a, b in zip(key, key[1:])) >= 4:
                yield index, key


def contains_speech(recording, reference):
    # The polarity keys only locate candidates. Check the last two seconds
    # of decoded earpiece PCM against the reference at each candidate.
    size = 16000
    with recording.open("rb") as stream:
        if recording.stat().st_size < 2 * size:
            return False
        stream.seek(-2 * size, 2)
        clip = pcm(stream.read(2 * size))
    samples = clip[::8]
    mean = sum(samples) / len(samples)
    centered = [s - mean for s in samples]
    energy = sum(s*s for s in centered)
    if energy < 100 * len(samples):
        return False
    repeat = reference * 2
    signs = bytes(s > 0 for s in repeat)
    clip_signs = bytes(s > 0 for s in clip)
    checked = set()
    for index, key in alignment_keys(clip_signs):
        offset = signs.find(key)
        for _ in range(24):
            if offset < 0:
                break
            start = offset - index
            if 0 <= start < len(reference) and start not in checked:
                checked.add(start)
                y = repeat[start:start + size:8]
                power = sum(v*v for v in y) - sum(y)**2 / len(y)
                dot = sum(a*b for a, b in zip(centered, y))
                if power > 0 and dot > 0 and dot**2 > 0.85**2 * energy * power:
                    return True
            offset = signs.find(key, offset + 1)
    return False


def check(direction, out, root, reference):
    env = dict(PATH=os.environ["PATH"], HOME=str(Path.home()), LC_ALL="C",
               GUICOSIM="1", DSP54_COSIM="1", GUIREALTIME="0", GUIVSYNC="0",
               SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy", GUI_RENDERER="software",
               GSM_TCH_FISH_FR="tests/fixtures/gsm-fr-audio/fish.fr",
               DSP54_PCMCAP=str(out / "ear.pcm"), REPLAY=str(out / "keys.json"),
               LCDOUT=str(out / "lcd.pgm"))
    if direction == "mt":
        script = out / "incoming.txt"
        script.write_text("260000000 mt-call +61412345678\n")
        env["GSM_LIVE_PEER_SCRIPT"] = str(script)
        keys = [(500000000, "soft1")]
        steps = "260000000"
    else:
        keys = [(260000000 + i*10000000, key) for i, key in enumerate("12345")]
        keys.append((320000000, "soft1"))
        steps = "210000000"
    (out / "keys.json").write_text(json.dumps(
        [dict(cycle=cycle, key=key, hold=6500000) for cycle, key in keys]))
    log = out / "run.log"
    subprocess.run([root / "tools/cap.sh", "-m", "64", log, "--", "./run",
                    "5110", "gui", steps], cwd=root, env=env, check=True)
    if not (out / "ear.pcm").is_file() or not contains_speech(out / "ear.pcm", reference):
        raise SystemExit(f"5110 {direction.upper()} earpiece did not reproduce the audio fixture. See {out}")
    print(f"5110 {direction.upper()} earpiece matched two seconds of reference audio")


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[2]
    with wave.open(str(root / "tests/fixtures/gsm-fr-audio/fish_dec.wav"), "rb") as source:
        if (source.getframerate(), source.getnchannels(), source.getsampwidth()) != (8000, 1, 2):
            raise SystemExit("Expected 8 kHz mono 16-bit audio reference")
        reference = handset_ear_reference(pcm(source.readframes(source.getnframes())))
    base = Path(sys.argv[1]).resolve()
    base.mkdir(parents=True, exist_ok=True)
    for direction in ("mt", "mo"):
        out = Path(tempfile.mkdtemp(prefix=f"earpiece-{direction}-", dir=base))
        check(direction, out, root, reference)
