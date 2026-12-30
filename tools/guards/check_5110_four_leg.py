"""Replay the 5110's two calls and two SMS transactions on the native GUI."""
import argparse
import os
from pathlib import Path
import re
import subprocess


# Stock NSE-1 v5.30, BLS-2, clear mode. No microphone samples are
# supplied. The firmware selects MIC2/EAR or MIC1/HF, but the encoded
# uplink is identical. non_silence counts frames differing from the
# canonical GSM-FR silence frame, not audible speech.
def check_replay(root, directory, binary, accessory):
    name = "guard_5110_four_leg"
    if accessory:
        name += f"_{accessory}"
    log = directory / f"{name}.log"
    # The frame counts and codec hashes below describe a clear-mode capture.
    # Keep that radio configuration for both launcher and direct replays.
    env = dict(PATH=os.environ["PATH"], HOME=str(Path.home()), LC_ALL="C",
               SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy", DSP54_COSIM="1",
               GUI="0", DSP54_PRIVATE_OBS="1", MDILOG="2", GSM_MIXED_CHAIN="1",
               GSM_LIVE_PEER="0", GSM_BTS_CIPHER="A5/0", GSM_CALL_MO_NETWORK_CLEAR="1",
               REPLAY="tests/fixtures/mixed-chain-4leg-replay-relative.json",
               TMPDIR=str(directory), SIM_OUT=str(directory / f"{name}.swiccfs"),
               LCDOUT=str(directory / f"{name}.pgm"))
    if accessory:
        env["AUDIO_ACCESSORY"] = accessory
    if binary:
        env.update(DSP54_EXEC="threaded", DSP54_THREAD_SCHED="parallel",
                   DSP54_THREAD_WINDOW="64")
        cmd = [binary.resolve(), "firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls",
               "500000000"]
    else:
        cmd = ["./run", "5110", "gui", "500000000", "GUI=0"]
    result = subprocess.run([root / "tools/cap.sh", "-m", "64", log, "--", "stdbuf", "-oL",
                             *cmd], env=env, cwd=root)
    check_capture(log, result.returncode, accessory)


def check_capture(log, status, accessory):
    # The factory EEPROM takes 65,000 reference clocks per page. PLUSSA
    # presents the first receive block 110 quarter symbols after the P09
    # match. Both affect which frames the two calls occupy. With no input,
    # the incoming call yields 14 frames and the outgoing call 3.
    checks = (r"^\[gsm-mixed\] FINAL VERDICT=PASS transitions=4 replay=37/37$",
              r"^REG-RESULT final verdict=REGISTERED .*reset_count=0 .*handset_stable=1 ",
              r"^\[a1-tch\] decoded=17 .*return_failed=0 non_silence=17 "
              r"codec_hash=96786252 source_gen=1471\.\.2330 "
              r"burst_fn=6370\.\.10099 .*errors=0/0/0$")
    found = set()
    with log.open(errors="replace") as stream:
        for line in stream:
            found.update(i for i, pattern in enumerate(checks) if re.search(pattern, line))
    if status or len(found) != len(checks):
        raise SystemExit(f"5110 four-leg replay with {accessory or 'empty connector'} "
                         f"failed (exit {status}, {len(found)}/{len(checks)} "
                         f"checks). See {log}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--binary", type=Path, help="test a candidate before promotion")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    directory = args.out.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    for accessory in (None, "handsfree"):
        check_replay(root, directory, args.binary, accessory)


if __name__ == "__main__":
    main()
