#!/usr/bin/env python3
"""NME-3 5.13 A. Run via tools/safe_run.sh after make 6090-trace sim-card."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import re
import subprocess
import tempfile

from keypad_6090 import CANONICAL, C54, HLE, ROOT, Replay, card_file, press

TOOL = ROOT / "build/sim_card"
BACK = "c c c c c"
PIN2 = "5 6 7 8 menu"  # synthetic cards only
CALL_DENIED = "c184e20527bc80ca3a5eaeee95b95385830e3e104a16ea343859d574a9e414d3"
PIN_PROMPT = {
    "handset": "db70b441554be058fc929959861c042c7769967ca35a34971a9932f84f2618a3",
    "radio": "fd1266dcb79a47fe4bde7c44e1cd0fbf5685015190934c7d57c6fa15a5cb4b6a",
}


def board(reader):
    if reader == "radio":
        return CANONICAL.with_name("nme-3-v513-canonical-radio.bin")
    return CANONICAL


def resume(reader, previous, name, backend, steps, keys, options=()):
    run = Replay(name + "-" + reader, backend, steps, keys, live=True, options=options,
                 chip=previous.saved, sim=previous.radio, handset_sim=previous.handset)
    run.require("[rte2hj-cell] reader=" + reader + " ")
    other = "radio" if reader == "handset" else "handset"
    assert getattr(previous, other).read_bytes() == getattr(run, other).read_bytes()
    return run


def check_pin(run, reader, state):
    report = subprocess.check_output([TOOL, "info", getattr(run, reader)], text=True)
    assert f" pin={state} retries=3 " in report, report


def pin(reader):
    """Enable the prompt, change the code and use it across two cold starts."""
    first, second = (HLE, C54) if reader == "handset" else (C54, HLE)
    old = "7 8 2 6 menu" if reader == "handset" else "3 1 4 7 menu"
    new = "4 2 6 8 menu" if reader == "handset" else "6 3 5 1 menu"
    keys = (press("menu 4 3 1", 268_000_000) + press(old, 349_000_000)
            + press("up menu", 463_000_000, 15_200_000) + press(BACK, 574_000_000))
    start = Replay("pin-on-" + reader, first, 246_000_000, keys, chip=board(reader),
                   handset=True, live=True, options=("HS_SIMPIN=7826", "SIMPIN=3147",
                                                   "HS_SIMPINON=0", "SIMPINON=0"))
    start.require("[rte2hj-cell] reader=" + reader + " ")
    start.screen(11, "ac02e45b7101d4597e58722a68f1b67f893873c239a707074c9dbbac26aaf53f")
    check_pin(start, reader, "on")
    check_pin(start, "radio" if reader == "handset" else "handset", "off")

    keys = (press(old, 238_000_000, 9_400_000) + press("menu 4 3 5 2", 564_000_000)
            + press(old, 679_000_000) + press(new, 772_000_000) + press(new, 865_000_000)
            + press(BACK, 986_000_000))
    changed = resume(reader, start, "pin-change", second, 386_000_000, keys)
    changed.screen(0, PIN_PROMPT[reader])
    check_pin(changed, reader, "on")

    keys = (press(new, 238_000_000, 9_400_000) + press("menu 4 3 1", 564_000_000)
            + press(new, 657_000_000) + press("down menu", 772_000_000, 14_600_000)
            + press(BACK, 897_000_000))
    end = resume(reader, changed, "pin-off", first, 352_000_000, keys)
    end.screen(0, PIN_PROMPT[reader])
    end.screen(16, "f0cc9448d14ad38153417e5fd80005f2952e8c1ca9339c2ef356596a384c5dc6")
    check_pin(end, reader, "off")
    print(f"{reader} PIN enabled, changed, verified on restart and disabled.", flush=True)


def connected(run, expected):
    # Called party BCD number, including the length. Watch 1234,
    # 12345, 12346 and 123456 so a denied number cannot go unnoticed.
    setups = re.findall(r"m2d snd op=1B .*?data=[0-9A-F]+?5E(03812143|04812143[0-9A-F]{2})", run.log)
    assert setups == [expected], setups
    run.require("mo_call_state=active")
    run.require("mo_call_state=wait-release-complete")


def fixed_dialling(reader):
    """Require a working list and a permitted call as well as a local rejection."""
    first, second = (HLE, C54) if reader == "handset" else (C54, HLE)
    with tempfile.TemporaryDirectory(dir=os.environ["TMPDIR"]) as tmp:
        directory = Path(tmp).resolve()
        active, other = directory / "test.sim", directory / "other.sim"
        subprocess.run([TOOL, "new", "telstra", "--fdn", active], check=True)
        subprocess.run([TOOL, "new", "optus", other], check=True)
        radio, handset = (other, active) if reader == "handset" else (active, other)
        script = directory / "status.txt"
        script.write_text("200000000 status\n")
        watch = (f"GSM_LIVE_PEER_SCRIPT={script}",)
        keys = (press("menu 4 3 2 1", 270_000_000) + press(PIN2, 374_000_000)
                + press(BACK, 554_000_000))
        on = Replay("fdn-on-" + reader, first, 242_000_000, keys, chip=board(reader),
                    sim=radio, handset_sim=handset, live=True)
        on.require("[rte2hj-cell] reader=" + reader + " ")
        on.screen(10, "2fa6c9199fa2a3407885d2b1b23b44c9a73ab008f96eea57ca6ed2c2478c1438")
        assert other.read_bytes() == (on.radio if reader == "handset" else on.handset).read_bytes()

        # The empty list must block 12345 even after a cold restart. Add
        # ADG 12345 through Numbers > Add entry, including the PIN2 prompt.
        keys = (press("1 2 3 4 5 menu", 270_000_000) + press("c c c c c c c c", 356_000_000)
                + press("menu 4 3 2 3", 520_000_000) + press("down menu", 641_000_000)
                + press(PIN2, 745_000_000) + press("2 3 4 menu", 853_000_000)
                + press("1 2 3 4 5 menu", 960_000_000) + press("c c c c c c", 1_170_000_000))
        added = resume(reader, on, "fdn-add", second, 454_000_000, keys, watch)
        added.screen(6, CALL_DENIED)
        assert "mo_call_active=1" not in added.log
        records = card_file(getattr(added, reader), 0x7F10, 0x6F3B)
        assert records == b"ADG" + b"\xff" * 13 + bytes.fromhex("04 81 21 43 F5") + b"\xff" * 39

        # The stored digits must match the start of the dialled number.
        # 1234 is too short. 123456 connects. Change PIN2 on this card.
        new_pin2 = "4 8 2 6 menu" if reader == "handset" else "5 3 1 7 menu"
        keys = (press("1 2 3 4 menu", 279_000_000) + press("c c c c c c c", 356_000_000)
                + press("1 2 3 4 5 6 menu", 533_000_000) + press("menu", 885_000_000)
                + press("menu 4 3 5 3", 1_054_000_000) + press(PIN2, 1_169_000_000)
                + press(new_pin2, 1_264_000_000) + press(new_pin2, 1_360_000_000)
                + press(BACK, 1_499_000_000))
        prefix = resume(reader, added, "fdn-prefix", first, 565_000_000, keys, watch)
        prefix.screen(5, CALL_DENIED)
        connected(prefix, "0481214365")

        # One digit different must still be rejected. Only 12345 reaches
        # the cell. Use the new PIN2 after a cold start to turn FDN off.
        keys = (press("1 2 3 4 6 menu", 269_000_000) + press("c c c c c c c", 356_000_000)
                + press("1 2 3 4 5 menu", 533_000_000) + press("menu", 865_000_000)
                + press("menu 4 3 2 2", 1_044_000_000) + press(new_pin2, 1_178_000_000)
                + press(BACK, 1_359_000_000))
        dial = resume(reader, prefix, "fdn-call", second, 505_000_000, keys, watch)
        dial.screen(6, CALL_DENIED)
        dial.screen(30, "ccfb7f337850d9a2db57c482f5fb9b53a9271c5f9a423ddede65a07846e58532")
        connected(dial, "04812143F5")
        assert card_file(getattr(dial, reader), 0x7F10, 0x6F3B) == records
    print(f"{reader} denied 1234 and 12346, connected 12345 and 123456, then accepted the new PIN2.", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=("pin", "fdn", "both"), default="both")
    args = parser.parse_args()
    with ThreadPoolExecutor(max_workers=2) as pool:
        if args.case != "fdn":
            list(pool.map(pin, PIN_PROMPT))
        if args.case != "pin":
            list(pool.map(fixed_dialling, PIN_PROMPT))
