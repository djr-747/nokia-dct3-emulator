#!/usr/bin/env python3
"""SDL event batches must remain observable between emulated instructions."""
import argparse
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui", default="build/dct3_boot_trace_gui")
    parser.add_argument("--cc", default="cc")
    args = parser.parse_args()
    if sys.platform != "linux":
        print("SKIP GUI key delivery: Linux SDL interposition fixture")
        return
    if not FIRMWARE.is_file():
        print("SKIP GUI key delivery: pinned 3310 firmware absent")
        return
    with tempfile.TemporaryDirectory(prefix="gui-key-delivery-") as directory:
        work = Path(directory)
        library = work / "key-batch.so"
        cflags = shlex.split(subprocess.check_output(
            ["sdl2-config", "--cflags"], text=True))
        for source, surface in enumerate(("keyboard", "mouse", "focus loss")):
            subprocess.run(shlex.split(args.cc) + ["-shared", "-fPIC", "-Wall",
                           f"-DBATCH_SOURCE={source}"] + cflags +
                           [str(ROOT / "tests/fixtures/gui_key_event_batch.c"),
                            "-ldl", "-o", str(library)], check=True)
            env = {"PATH": os.environ.get("PATH", "/usr/bin:/bin"),
                   "HOME": os.environ.get("HOME", str(work)), "LANG": "C.UTF-8",
                   "LD_PRELOAD": str(library), "DSP54_COSIM": "1", "GUI": "1",
                   "GUIKEYLOG": "1", "GUISHELL": "1", "GUIAUDIO": "0",
                   "SDL_VIDEODRIVER": "dummy", "SDL_AUDIODRIVER": "dummy",
                   "GUI_RENDERER": "software", "GUIVSYNC": "0", "GUIREALTIME": "0",
                   "GUIQUITAT": "5000000", "LCDOUT": str(work / "lcd.pgm")}
            result = subprocess.run([str((ROOT / args.gui).resolve()), str(FIRMWARE),
                                     "5000000"], cwd=ROOT, env=env,
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    text=True, timeout=20)
            assert result.returncode == 0, result.stdout[-4000:]
            assert "(shell)" in result.stdout, "3310 shell required for mouse fixture"
            assert "[batch-input] phase=1" in result.stdout, "fixture did not finish"
            edges = re.findall(r"\[gui-key\] MENU +(DOWN|UP) .*?@step (\d+)",
                               result.stdout)
            assert len(edges) == 2, (edges, result.stdout[-4000:])
            down, up = edges
            assert down[0] == "DOWN" and up[0] == "UP", edges
            assert int(up[1]) > int(down[1]), (
                f"{surface}: press and release at the same emulated step", edges)
    print("GUI key delivery: keyboard/mouse batches observable; focus loss releases PASS")


if __name__ == "__main__":
    main()
