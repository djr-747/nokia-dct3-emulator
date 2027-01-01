"""Stock NME-3 5.13 A phone book, speed dial and call durations.

Run under tools/safe_run.sh after make 6090-trace. A fresh test SIM and
a new D601 copy supply each branch of the test. All calls use the local cell.
"""
from concurrent.futures import ThreadPoolExecutor
import re

from keypad_6090 import C54, HLE, Replay, press


def add():
    keys = (press("menu menu down down menu", 251_000_000)
            + press("2 3 4 menu", 333_000_000) + press("1 2 3 4 5 menu", 405_000_000)
            + press("c c c c", 532_000_000)
            + press("menu menu up menu", 648_000_000)
            + press("down menu", 731_000_000) + press("menu", 800_000_000)
            + press("c c c c", 867_000_000))
    first = Replay("assign", HLE, 336_000_000, keys, live=True)
    first.screen(24, "cc43de99f231dfee21bdc83095b24df5b7ffb018bece38bd7e47f0b979df54ab")
    first.screen(26, "fe3874857321267bff90ee9efebd4cab8759978a011a11c3c4b8a1a8bdba4729")
    assert first.data[0x4CC:0x4D0] == bytes.fromhex("02010000")  # key 2, SIM record 1
    assert b"ADG" + b"\xff" * 13 + bytes.fromhex("04812143f5") in first.radio.read_bytes()
    return first


def verify_call(run):
    # Check ordered GSM SETUP (12345), CONNECT ACKNOWLEDGE, DISCONNECT
    # and RELEASE COMPLETE in frames from the phone. The key log contains
    # only the shortcut, so it cannot supply the called-party digits.
    frames = re.findall(r"m2d snd op=1B .*?data=([0-9A-F]+)", run.log)
    it = iter(frames)
    for part in ("03450404600200815E04812143F5", "09030F2B", "15036502E090", "09032A2B"):
        if not any(part in frame for frame in it):
            raise AssertionError(f"Missing outgoing message {part} in {run.path}")
    for start in (0x36C, 0x37C, 0x384):  # last, dialled, all
        assert run.data[start:start + 4] == bytes((0, 0, 10, 0))
    assert run.data[0x374:0x378] == bytes(4)  # received
    print("Phone sent 12345, connected, released and counted 10 seconds.", flush=True)


def short_dial(first):
    keys = (press("2 menu", 255_000_000) + press("menu", 484_000_000)
            + press("menu 3 3", 583_000_000) + press("c c c c", 659_000_000)
            + press("menu 6 1 1", 756_000_000) + press("c c c", 842_000_000))
    run = Replay("short", C54, 323_000_000, keys, chip=first.saved, sim=first.radio, live=True)
    verify_call(run)
    run.screen(2, "ec865c414361266e427f4d10ba80652dd8a106b158b23a4a29c26362bf2054f1")
    run.screen(6, "87c187fb649d83a0600a73453cc114e825398f8ea867b018ad7e79d2c57ffa88")  # Dialled 1
    run.screen(14, "4cf655b52e606756aa5d66968d7b54066564b86d9ebe3e8d1ad3ed2d8f219aa8")


def one_touch(first):
    keys = (press("menu 4 1 3 1", 251_000_000) + press("c c c c", 365_000_000)
            + press("2", 472_000_000, hold=24_000_000) + press("menu", 694_000_000)
            + press("menu 6 1", 803_000_000) + press("down down down", 882_000_000, 18_000_000))
    run = Replay("hold", HLE, 343_000_000, keys, chip=first.saved, sim=first.radio, live=True)
    verify_call(run)
    run.screen(10, "ec865c414361266e427f4d10ba80652dd8a106b158b23a4a29c26362bf2054f1")
    run.screen(15, "4fe59c3c53bfee832768bde6551ad6d4d6a1db313f0b4297e657bbc127eb6628")  # all
    run.screen(16, "e4bacd5b5fb6651e88b3ce93dc1093556458ffddd425f9549002a5e4510a8755")  # received
    run.screen(None, "d468244b1d42d21ed86bf245a434c7a6260ba29362480e9c16f514c9e1582536")  # dialled


def edit_and_erase(first):
    keys = (press("menu menu down down down down menu", 251_000_000)
            + press("menu", 357_000_000) + press("5 menu", 413_000_000)
            + press("6 menu", 482_000_000) + press("menu", 548_000_000)
            + press("c c c c", 634_000_000) + press("down c", 744_000_000, 34_000_000))
    edited = Replay("edit", HLE, 293_000_000, keys, chip=first.saved, sim=first.radio, live=True)
    edited.screen(12, "86866d604c4ff84795fdf23bbc93040117e29bd3e74647507ac6affa4ae839be")
    record = b"ADGJ" + b"\xff" * 12 + bytes.fromhex("0481214365")
    pos = edited.radio.read_bytes().index(record)
    keys = (press("menu menu down down down menu", 251_000_000)
            + press("menu", 354_000_000) + press("menu", 407_000_000)
            + press("menu", 466_000_000) + press("c c c c", 596_000_000)
            + press("down", 688_000_000))
    erased = Replay("erase", HLE, 261_000_000, keys, chip=edited.saved, sim=edited.radio, live=True)
    erased.screen(8, "1bde87aa7a244534a45c51d59273d62d33f087f5298eaf8208a0888abfe8b5eb")
    assert erased.radio.read_bytes()[pos:pos + 30] == b"\xff" * 30
    assert erased.data[0x4CC:0x4D0] == bytes(4)
    print("Replaced ADG with ADGJ, erased its card record and released speed dial 2.")


if __name__ == "__main__":
    saved = add()
    with ThreadPoolExecutor(max_workers=3) as pool:
        tasks = [pool.submit(case, saved) for case in (short_dial, one_touch, edit_and_erase)]
        for task in tasks:
            task.result()
