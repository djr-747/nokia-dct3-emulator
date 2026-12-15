"""Replay the 5110's two calls and two SMS transactions on the native GUI."""
import argparse
import os
from pathlib import Path
import re
import subprocess


# Stock NSE-1 v5.30 uplink references for this exact key and peer replay.
# Firmware CLKMD, W64, BLS-2. With air-driven release the first 17 frames
# still hash to 3562B5BC / 96786252. One final speech block spans FN
# 8922..8929, after which the phone sends DISC at 8931.
REFERENCES = (
    (None, 18, "54754D39"),
    ("handsfree", 18, "769AEBD3"),
)


def check_replay(root, directory, binary, accessory, frames, codec_hash):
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
    checks = (r"^\[gsm-mixed\] FINAL VERDICT=PASS transitions=4 replay=37/37$",
              r"^REG-RESULT final verdict=REGISTERED .*reset_count=0 ",
              rf"^\[a1-tch\] decoded={frames} .*non_silence={frames} "
              rf"codec_hash={codec_hash} source_gen=1189\.\.2060 "
              r"burst_fn=5148\.\.8929 .*errors=0/0/0$")
    found = set()
    with log.open(errors="replace") as stream:
        for line in stream:
            found.update(i for i, pattern in enumerate(checks) if re.search(pattern, line))
    if result.returncode or len(found) != len(checks):
        raise SystemExit(f"5110 four-leg replay with {accessory or 'empty connector'} "
                         f"failed (exit {result.returncode}, {len(found)}/{len(checks)} "
                         f"checks). See {log}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--binary", type=Path, help="test a candidate before promotion")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    directory = args.out.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    for reference in REFERENCES:
        check_replay(root, directory, args.binary, *reference)


if __name__ == "__main__":
    main()
