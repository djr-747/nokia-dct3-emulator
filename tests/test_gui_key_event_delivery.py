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
NPM5 = ROOT / "firmware/5510/NPM-5/v3.50/Nokia 5510 NPM-5 v3.50 A.fls"


def check_key_sequence(binary, work):
    if not FIRMWARE.is_file():
        print(f"SKIP native key sequence: {FIRMWARE.name} absent")
        return
    # A zero hold still spans two polls. The last hold is longer than LONG_MAX
    # once the press cycle is included, and must remain down through the stop.
    results = []
    for gui in ("0", "1"):
        env = {"PATH": os.environ.get("PATH", "/usr/bin:/bin"),
               "HOME": str(work), "TMPDIR": str(work), "DSP54_COSIM": "1",
               "GUI": gui, "GUIQUITAT": "10000", "GUIAUDIO": "0",
               "GUIREALTIME": "0", "GUIVSYNC": "0", "GUI_RENDERER": "software",
               "SDL_VIDEODRIVER": "dummy", "SDL_AUDIODRIVER": "dummy",
               "SIM_OUT": str(work / f"keys-{gui}.swiccfs"),
               "LCDOUT": str(work / f"keys-{gui}.pgm"),
               "KEYPRESS": "3000", "KEYPRESSDUR": "18446744073709551615",
               "KEYSEQ": "1,2@400:0;3,4@400:250;bogus;0,1@3000:9223372036854775807"}
        result = subprocess.run([str(binary), str(FIRMWARE), "10000"], cwd=ROOT,
                                env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True, timeout=20)
        assert result.returncode == 0, result.stdout[-2000:]
        assert result.stdout.count("KEYPRESS: key DOWN") == 1
        assert "KEYPRESS: key UP" not in result.stdout
        edges = re.findall(r"\[keyseq\] (.+?) @rtc (\d+)", result.stdout)
        assert [event for event, _ in edges] == [
            "PRESS (1,2)", "PRESS (3,4)", "RELEASE", "RELEASE", "PRESS (0,1)"], edges
        a, b, c, d, e = (int(cycle) for _, cycle in edges)
        assert 400 <= a == b < c < 650 <= d < 3000 <= e, edges
        results.append(edges)
    assert results[0] == results[1], results
    print("Headless and SDL key sequences agree")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui", default="build/dct3_boot_trace_gui")
    parser.add_argument("--cc", default="cc")
    args = parser.parse_args()
    if sys.platform != "linux":
        print("SKIP GUI key delivery: Linux SDL interposition fixture")
        return
    with tempfile.TemporaryDirectory(prefix="gui-key-delivery-") as directory:
        work = Path(directory)
        check_key_sequence((ROOT / args.gui).resolve(), work)
        library = work / "key-batch.so"
        cflags = shlex.split(subprocess.check_output(
            ["sdl2-config", "--cflags"], text=True))
        surfaces = ("keyboard", "mouse", "focus loss", "5510 chords", "paused reboot")
        for source, surface in enumerate(surfaces):
            firmware = NPM5 if source == 3 else FIRMWARE
            if not firmware.is_file():
                print(f"SKIP GUI {surface}: {firmware.name} absent")
                continue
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
                   "GUIQUITAT": "5000000", "LCDOUT": str(work / "lcd.pgm"),
                   "TMPDIR": str(work), "SIM_OUT": str(work / f"sim-{source}.swiccfs")}
            if source == 4:
                # An explicit F12 retries REPLAY and the individual controls.
                # The electrical KEYSEQ keeps its cursor.
                replay = work / "retry.json"
                replay.write_text('[{"key":"2","cycle":4000,"hold":25}]', encoding="ascii")
                env["REPLAY"] = str(replay)
                env.update(KEYPRESS="500", KEYPRESSDUR="0", SLIDEOPEN="500",
                           SLIDECLOSE="500", KEYSEQ="1,2@100:20")
            result = subprocess.run([str((ROOT / args.gui).resolve()), str(firmware),
                                     "5000000"], cwd=ROOT, env=env,
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    text=True, timeout=20)
            assert result.returncode == 0, result.stdout[-4000:]
            assert "(shell)" in result.stdout, f"shell required for {surface}"
            if source == 4:
                markers = ("[batch-input] pause", "[batch-input] reboot",
                           "=== GUI: warm reboot", "[batch-input] resume")
                assert all(result.stdout.count(m) == 1 for m in markers), result.stdout[-4000:]
                order = [result.stdout.index(m) for m in markers]
                assert order == sorted(order), result.stdout[-4000:]
                commands = re.findall(r"SLIDEOPEN:|SLIDECLOSE:|KEYPRESS: key (?:DOWN|UP)",
                                      result.stdout)
                assert commands == ["SLIDEOPEN:", "SLIDECLOSE:", "KEYPRESS: key DOWN",
                                    "KEYPRESS: key UP"] * 2, commands
                assert result.stdout.count("[keyseq] PRESS") == 1
                for boot in result.stdout.split("=== GUI: warm reboot"):
                    assert boot.count("REPLAY: key DOWN 2 ") == 1, boot[-2000:]
                print("GUI paused reboot passed")
                continue
            if source == 3:
                edges = re.findall(r"\[gui-key\] .*? (DOWN|UP) +\(r\d c\d\) bridge raw=(\d+)",
                                   result.stdout)
                assert edges == [("DOWN", "36"), ("UP", "36"),
                                 ("DOWN", "49"), ("DOWN", "36"), ("UP", "49"), ("UP", "36"),
                                 ("DOWN", "49"), ("DOWN", "37"), ("UP", "49"), ("UP", "37"),
                                 ("DOWN", "36"), ("UP", "36")], (edges, result.stdout[-2000:])
                print("5510 SDL shell: both contacts, Shift release and keypad plus passed")
                continue
            assert "[batch-input] phase=1" in result.stdout, "fixture did not finish"
            edges = re.findall(r"\[gui-key\] MENU +(DOWN|UP) .*?@step (\d+)",
                               result.stdout)
            assert len(edges) == 2, (edges, result.stdout[-4000:])
            down, up = edges
            assert down[0] == "DOWN" and up[0] == "UP", edges
            assert int(up[1]) > int(down[1]), (
                f"{surface}: press and release at the same emulated step", edges)
            print(f"GUI {surface} delivery passed")


if __name__ == "__main__":
    main()
