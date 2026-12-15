#!/usr/bin/env python3
"""Use the 3310 SDL controls to switch, save, reopen and copy SIMs."""
import argparse
import os
from pathlib import Path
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
    if sys.platform != "linux" or not FIRMWARE.is_file():
        print("SKIP GUI SIM picker requires Linux SDL and pinned 3310 firmware")
        return
    with tempfile.TemporaryDirectory(prefix="gui-sim-") as directory:
        work = Path(directory)
        library = work / "tray-events.so"
        cards = work / "sim"
        cflags = shlex.split(subprocess.check_output(["sdl2-config", "--cflags"], text=True))
        subprocess.run(shlex.split(args.cc) + ["-shared", "-fPIC", "-Wall"] + cflags +
                       [str(ROOT / "tests/fixtures/gui_sim_picker.c"),
                        "-ldl", "-o", str(library)], check=True)
        env = dict(PATH=os.environ.get("PATH", os.defpath), HOME=str(work), LANG="C.UTF-8",
                   LD_PRELOAD=str(library), GUI="1", GUISHELL="1", GUIAUDIO="0",
                   SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy",
                   GUI_RENDERER="software", GUIVSYNC="0", GUIREALTIME="0",
                   GUIQUITAT="5000000", LCDOUT=str(work / "lcd.pgm"), SIM_DIR=str(cards))
        result = subprocess.run([str((ROOT / args.gui).resolve()), str(FIRMWARE),
                                 "5000000"], cwd=ROOT, env=env, text=True, timeout=30,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        assert result.returncode == 0 and "[tray-input] finished" in result.stdout, result.stdout[-3000:]
        images = {p.stem: p.read_bytes() for p in cards.glob("*.d3sim")}
        assert set(images) == {"Z-original", "A-Optus", "B-Telstra", "C-copy", "D-original"}, (
            list(images), result.stdout[-1500:])
        assert images["Z-original"] == images["D-original"]
        assert images["A-Optus"] == images["C-copy"] != images["B-Telstra"]
        for name in ("A-Optus", "B-Telstra"):
            info = subprocess.check_output([ROOT / "build/sim_card", "info",
                                            cards / (name + ".d3sim")], text=True)
            assert "toolkit=" + name[2:] in info, info
    print("PASS GUI SIM picker, removal, paging, independent copies and profile identities")


if __name__ == "__main__":
    main()
