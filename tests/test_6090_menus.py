#!/usr/bin/env python3
"""Keypad settings on NME-3 5.13 A. Run via tools/safe_run.sh after make 6090-trace."""
import argparse
import re

from keypad_6090 import C54, HLE, Replay, press


def language():
    # Select German, turn automatic redial on and reopen its list.
    keys = (press("menu 4 2 1 3", 267_000_000) + press("c c c c c", 430_000_000)
            + press("menu 4 1 2 1", 603_000_000) + press("c c c c c", 750_000_000)
            + press("menu 4 1 2", 885_000_000) + press("c c c c", 1_001_000_000))
    first = Replay("german", HLE, 384_000_000, keys, live=True)
    german = "9149c494d579ac1df381ae5033ab4a30234d28face91668afc279631efd65b13"
    enabled = "f490550924bc19d75cb917dd4911e6feec3f2f26067fb5ee4727c0b7547a4877"
    first.screen(24, enabled)
    first.screen(None, german)
    assert first.data[0x334] == 1
    # Cold boot into the German UI and turn redial back off.
    keys = (press("menu 4 1 2", 267_000_000) + press("down menu", 397_000_000)
            + press("c c c c", 531_000_000) + press("menu 4 2 1", 675_000_000)
            + press("c c c c c", 788_000_000))
    cold = Replay("redial", C54, 320_000_000, keys, chip=first.saved, live=True)
    cold.screen(4, enabled)
    cold.screen(6, "baf61100087fd15ce94d6f1a2e5719e6b12a2907a2cf7919e28a3bd252c71a18")
    cold.screen(14, "bdc4536191f947ae70eddeeb1f14f0c212f6a39dbdc98357e785502757584fea")
    cold.screen(None, german)
    assert cold.data[0x334] == 0
    print("German and automatic redial survived a cold restart. Redial returned to Off.")


def welcome():
    # Type ADG on consecutive number keys, choose Save, then cold-start
    # the same board with the other DSP and erase the message.
    keys = (press("menu 4 2 3", 252_000_000, 11_200_000)
            + press("2 3 4", 334_000_000, 14_000_000)
            + press("menu menu", 401_000_000)
            + press("c c c", 496_000_000))
    first = Replay("note", HLE, 200_000_000, keys)
    first.screen(4, "d61c868288da6d75be56d1942354870175a95c237e4cdd46be0cf78830c8dd94")
    written = "65142d1224839491fb147783125fd70eaaa6e6f4a72e5083bb18329c4a7f24ee"
    first.screen(7, written)
    assert first.data[0x440:0x444] == b"ADG\0"
    keys = (press("menu 4 2 3", 252_000_000, 11_200_000)
            + press("menu down menu", 342_000_000) + press("c c c", 444_000_000))
    second = Replay("erase", C54, 181_000_000, keys, chip=first.saved)
    second.screen(4, written)
    assert second.data[0x440:0x465] == bytes(37)
    print("Menu 4-2-3 saved, reloaded and erased the welcome note.")


def calculator():
    keys = (press("menu 7", 249_000_000, 10_300_000)
            + press("1 2 * 3 menu menu", 300_000_000, 9_800_000)
            + press("c menu up menu", 393_000_000, 9_600_000)
            + press("menu 2 # 5 menu", 462_000_000, 9_900_000)
            + press("1 0 menu up up up menu", 574_000_000, 9_900_000))
    first = Replay("multiply-rate", HLE, 242_000_000, keys)
    # 12 + 3, initial rate, and 10 foreign units converted at 2.5.
    first.screen(8, "a3460ba46dee8d66d9cc03746e25a1524be333cd044702c0697e787890c041f0")
    first.screen(13, "a217c93b7a171fbd3fa07f1c717414005dba20b0d3bd62623e53be8054977425")
    first.screen(None, "8430d035c3aa2af7291a4b1da81b179195df170287bb8aef32c4b69cba375596")
    assert first.data[0x4B8:0x4BC] == b"2.5\0"
    keys = press("menu 7", 249_000_000) + press("1 0 menu up up menu", 302_000_000, 9_400_000)
    second = Replay("divide-rate", C54, 140_000_000, keys, chip=first.saved, handset=True)
    second.screen(None, "229fde0cecaa78a8618bef85e9cdc72612efd1b6af79d68bf2f4e5f74f2fc04d")
    assert second.data[0x4B8:0x4BC] == b"2.5\0"
    print("Menu 7 added 12 + 3 and converted 10 to 25 or 4 across a cold restart.")


def clock(snooze, *, repeat=False):
    keys = (press("menu 8 2 2", 251_000_000, 9_500_000)
            + press("1 2 3 4 menu", 323_000_000, 9_700_000)
            + press("c c c c", 413_000_000, 9_100_000)
            + press("menu 8 1", 519_000_000, 9_700_000)
            + press("1 2 3 5 menu", 603_000_000, 9_500_000)
            + press("c c c c", 706_000_000, 9_400_000))
    if snooze:
        mode, budget, button = HLE, 338_000_000, press("menu", 853_000_000)
    else:
        mode, budget, button = C54, 339_000_000, press("c", 857_000_000)
    if repeat:
        # Allow the CCONT to count the next six minute boundaries, including
        # the one after the low 32 bits of the 13 MHz cycle clock wrap.
        budget = 2_031_000_000
        button += press("c", 5_539_000_000)
    run = Replay("alarm", mode, budget, keys + button, handset=not snooze,
                 options=("CCLOG=1",), timeout=1200 if repeat else 420)
    run.screen(16, "e66b6160cfbaf4bf26898490fb3afb02d75a4fdf6a5b2ec02d5b7e9316e438b6")  # 00:00
    run.screen(25, "5c86b2a76a22aa7fe251af4e639ada37bb35a2addffb94fb4aa3519dd9e83786")  # Alarm!
    # CCONT uses integer minutes and hours. Bit 7 selects the clock
    # write. Alarm hour 30 disables comparison.
    writes = re.findall(r"\[cclog\] WR  reg0([BC]) = ([0-9A-F]{2})", run.log)
    assert all(a[0] + b[0] == "BC" for a, b in zip(writes[::2], writes[1::2]))
    pairs = [(int(m, 16), int(h, 16)) for (_, m), (_, h) in zip(writes[::2], writes[1::2])]
    assert len(writes) % 2 == 0 and pairs.index((34, 0x80 | 12)) < pairs.index((35, 12))
    run.require("RD  reg0E -> B3")
    run.require("ACK reg0E &= ~A0")
    if repeat:
        assert pairs.index((35, 12)) < pairs.index((41, 12))
        assert pairs[-1] == (0, 30)
        alarms = [int(value) for value in re.findall(
            r"\[cclog\] ACK reg0E &= ~A0 .*mono=(\d+)", run.log)]
        assert len(alarms) == 2 and abs(alarms[1] - alarms[0] - 360 * 13_000_000) < 13_000, alarms
        run.screen(26, "c4bfdeb53b2573637819279891b13ad7eca1a531f59be4878c48eb19954e4318")
        run.screen(None, "dac2c2a09a209e3ffa61289b95998c89d50b497af4d708d57b424c05f1c8f8f0")
        print("Menu 8 rang again at 12:41. Clear stopped the alarm.")
        return
    assert pairs[-1] == ((41, 12) if snooze else (0, 30)), pairs
    if not snooze:
        run.screen(None, "fc99414510bb2764bc69bdbf0eefb9104cd7ade1ec0aee711fce325b5d902321")
    print("Menu 8 rang at 12:35 and " + ("scheduled 12:41." if snooze else "returned to standby."))


if __name__ == "__main__":
    cases = {"welcome": welcome, "calculator": calculator, "language": language,
             "snooze": lambda: clock(True), "dismiss": lambda: clock(False)}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=[*cases, "repeat"])
    args = parser.parse_args()
    if args.case == "repeat":
        clock(True, repeat=True)
    for name, check in cases.items():
        if not args.case or name == args.case:
            check()
