"""Check continuous NME-3 5.13 A downlink speech across a cradle transfer.

Run with numpy and scipy under tools/safe_run.sh after make 6090-trace.
The simulated cell repeats the project's GSM-FR speech recording. Compare
two windows in the stock C54x DAC output at one fixed alignment.
"""
import os
from pathlib import Path
import subprocess
import tempfile
import wave

import numpy as np
from scipy.signal import correlate


ROOT = Path(__file__).resolve().parents[1]
SPEECH = ROOT / "tests/fixtures/gsm-fr-audio"
RATE = 8000


def read_reference():
    with wave.open(str(SPEECH / "fish_dec.wav"), "rb") as source:
        if (source.getframerate(), source.getnchannels(), source.getsampwidth()) != (RATE, 1, 2):
            raise ValueError("Expected an 8 kHz mono S16LE speech reference")
        return np.frombuffer(source.readframes(source.getnframes()), "<i2").astype(float)


def compare(recording, events):
    reference = read_reference()
    # A docked phone rings through the car output before the call. The
    # first audible sample is therefore not a speech marker. The codec
    # clock runs continuously through the end of this connected call.
    # Anchor both windows to emulated time, using the final 13 MHz count.
    stop, = (int(line.split()[0].split("=")[1]) for line in events
             if line.lstrip().startswith("cycles="))
    audio = np.fromfile(recording, dtype="<i2").astype(float)
    # Lift at 462M, replace at 548M. Check seconds 2–4 after the lift,
    # then the same length eight seconds later with the car speaker on.
    start = len(audio) - (stop - 488_000_000) * RATE // 13_000_000
    width = 2 * RATE
    if start < 0 or len(audio) < start + 8 * RATE + width:
        raise ValueError("Recording does not cover both speaker windows")
    clip = audio[start:start + width]
    centered = clip - clip.mean()
    # All possible offsets in the repeating source, including its seam.
    samples = np.tile(reference, 2)[:len(reference) + width - 1]
    sums = np.cumsum(np.r_[0., samples])
    squares = np.cumsum(np.r_[0., samples * samples])
    energy = squares[width:] - squares[:-width] - (sums[width:] - sums[:-width])**2 / width
    scores = correlate(samples, centered, mode="valid", method="fft") / np.sqrt(np.maximum(energy, 1))
    offset = int(np.argmax(scores))
    for path, delta in (("handset", 0), ("car", 8 * RATE)):
        heard = audio[start + delta:start + delta + width]
        expected = reference[(offset + delta + np.arange(width)) % len(reference)]
        score = np.corrcoef(heard, expected)[0, 1] if heard.std() > 10 else 0.
        print(f"{path} correlation {score:.4f}")
        if not score >= 0.85:
            raise ValueError(f"{path} speech did not match at the common alignment")


def run():
    tmp = Path(tempfile.mkdtemp(dir=os.environ["TMPDIR"], prefix="6090-speech.")).resolve()
    print(f"Speech capture in {tmp}", flush=True)
    script = tmp / "incoming.txt"
    script.write_text("310000000 mt-call +61412345678\n625000000 status\n")
    env = dict(PATH=os.environ["PATH"], HOME=str(tmp), TMPDIR=str(tmp), MDILOG="1",
               GSM_LINK="0", GSM_LIVE_PEER="1", GSM_LIVE_PEER_SCRIPT=str(script),
               GSM_TCH_FISH_FR=str(SPEECH / "fish.fr"), DSP54_PCMCAP=str(tmp / "dac.pcm"),
               DSP54_PRIVATE_OBS="1", SIM_OUT=str(tmp / "radio.sim"), HS_SIM_PROFILE="telstra",
               HS_SIM_OUT=str(tmp / "handset.sim"), LCDOUT=str(tmp / "call.pgm"),
               KEYSEQ="lift@462000000;0,1@538000000:1600000;replace@548000000")
    log = tmp / "voice.log"
    subprocess.run(["tools/cap.sh", "-m", "24", log, "--", "./run", "6090", "boot", "247000000"],
                   env=env, cwd=ROOT, check=True)
    events = log.read_text(errors="replace").splitlines()
    for expected in ("[dspb] DSP backend = C54x", "mt_call_stage=AUDIO_LOOP",
                     "[rte2hj-input] reports=5 queued=0 held=00000 overflow=0 lifted=0",
                     "REG-RESULT final verdict=REGISTERED step=247000000 reset_count=0"):
        if not any(expected in line for line in events):
            raise ValueError(f"Missing {expected} in {log}")
    if any("mt_call_stage=RELEASE" in line for line in events):
        raise ValueError(f"Call dropped during transfer, see {log}")
    compare(tmp / "dac.pcm", events)


if __name__ == "__main__":
    run()
