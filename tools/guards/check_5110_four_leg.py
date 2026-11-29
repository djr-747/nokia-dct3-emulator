"""Replay the 5110's two calls and two SMS transactions on the native GUI."""
import argparse
import os
from pathlib import Path
import re
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--binary", type=Path, help="test a candidate before promotion")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    directory = args.out.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    log = directory / "guard_5110_four_leg.log"
    env = dict(PATH=os.environ["PATH"], HOME=str(Path.home()), LC_ALL="C",
               SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy", DSP54_COSIM="1",
               GUI="0", DSP54_PRIVATE_OBS="1", MDILOG="2", GSM_MIXED_CHAIN="1",
               GSM_LIVE_PEER="0", GSM_CALL_MO_NETWORK_CLEAR="1",
               REPLAY="tests/fixtures/mixed-chain-4leg-replay-relative.json",
               LCDOUT=str(directory / "guard_5110_four_leg.pgm"))
    if args.binary:
        env.update(DSP54_EXEC="threaded", DSP54_THREAD_SCHED="parallel",
                   DSP54_THREAD_WINDOW="64", DSP54_JIT="0", DSP54_C16_INTRINSIC="1")
        cmd = [args.binary.resolve(), "firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls",
               "500000000"]
    else:
        cmd = ["./run", "5110", "gui", "500000000", "GUI=0"]
    result = subprocess.run([root / "tools/cap.sh", "-m", "64", log, "--", "stdbuf", "-oL",
                             *cmd], env=env, cwd=root)
    # Correct long circular addressing changes the encoded speech checksum.
    # Pin the W64 result; check_5110_earpiece.py checks both PCM directions.
    checks = (r"^\[gsm-mixed\] FINAL VERDICT=PASS transitions=4 replay=37/37$",
              r"^REG-RESULT final verdict=REGISTERED .*reset_count=0 ",
              r"^\[a1-tch\] decoded=24 .*non_silence=24 codec_hash=B15F8DDD .*errors=0/0/0$")
    found = set()
    with log.open(errors="replace") as stream:
        for line in stream:
            found.update(i for i, pattern in enumerate(checks) if re.search(pattern, line))
    if result.returncode or len(found) != len(checks):
        raise SystemExit(f"5110 four-leg replay failed (exit {result.returncode}, "
                         f"{len(found)}/{len(checks)} checks). See {log}")


if __name__ == "__main__":
    main()
