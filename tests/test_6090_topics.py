"""NME-3 5.13 A broadcast topics. Run under tools/safe_run.sh after make 6090-trace."""
from keypad_6090 import C54, HLE, Replay, press


ADD = "d783d88debc0cb2438c44492edb24dc73620899f9cf03c8c2800dda9362f3b97"
NUMBER = "98e37456160e0920fca14588b9f7a62882e8f08539556d40c10caa51acfc4a89"


def add_topic():
    keys = (press("menu 2 5 4", 251_000_000) + press("menu", 343_000_000)
            + press("5 0 menu", 425_000_000) + press("2 3 4 menu", 562_000_000)
            + press("c c c c", 716_000_000))
    run = Replay("add-topic", C54, 292_000_000, keys, live=True)
    run.screen(4, ADD)
    run.screen(7, NUMBER)
    run.screen(11, "d37f4f362045dfba3148b4ef66f3cb5473af0bd41c3ab5c35f98c7df31417461")
    assert run.data[0x3C4:0x3C8] == b"ADG\0" and run.data[0x3CE:0x3D1] == b"50\0"
    return run.saved


def edit_erase(chip):
    # With empty slots still available, Edit and Erase are options 3 and 4.
    keys = (press("menu 2 5 4 3", 251_000_000) + press("menu", 343_000_000)
            + press("c", 443_000_000) + press("1 menu", 516_000_000)
            + press("c 5 menu", 640_000_000) + press("c c c c", 741_000_000)
            + press("menu 2 5 4 4", 843_000_000) + press("menu", 929_000_000)
            + press("menu", 991_000_000))
    run = Replay("edit-topic", HLE, 390_000_000, keys, chip=chip, live=True)
    run.screen(6, NUMBER)
    run.screen(9, "8e4b57de743b670dd733506a2422379724654e361b25925a11d97f0ac2af2080")  # 51
    run.screen(21, "22c07174c803bcd562c855dbc00887595375afb0bbb6bd42c1bcf9dc9f16a923")  # ADJ
    run.screen(22, ADD)
    assert all(run.data[p] == run.data[p + 10] == 0 for p in range(0x3C4, 0x414, 16))
    print("Menu 2-5-4 added 50 / ADG, reloaded, edited to 51 / ADJ and erased the topic.")


def check_blocks(run):
    blocks = [bytes.fromhex(line.split("data=")[1].split()[0]) for line in run.log.splitlines()
              if "d2m rcv op=80 " in line and "data=A0" in line]
    assert [block[10] for block in blocks[:4]] == [0x20, 0x21, 0x22, 0x33], blocks
    # The same serial number repeats. ROM4 passes only its first block
    # each time, leaving the MMI to suppress duplicate notifications.
    assert len(blocks) > 4 and all(b[10:] == blocks[0][10:] for b in blocks[4:]), blocks


def subscribe(chip):
    keys = press("menu 2 5 1", 251_000_000) + press("c c c c", 365_000_000)
    for mode in (C54, HLE):
        on = Replay("info-on", mode, 176_000_000, keys, chip=chip, live=True)
        assert on.data[0x352] == 1
        on.require("data=0282000103050005")
        check_blocks(on)
        on.screen(6, "6f44d66acca15e9989ae53b2afda4c0d826798ead7798bcc52bae4ac21ba7aa6")
        on.screen(None, "789f64f6b565c89cf86b32c9a9a158da56c8e5a0a561608073d62c3dafa1a6f4")
    # The test cell broadcasts topic 50 in English. Read the saved
    # subscription on each DSP, then turn off the information service.
    keys = (press("menu", 312_000_000) + press("c c c c", 383_000_000)
            + press("menu 2 5 2", 497_000_000) + press("c c c c", 609_000_000))
    for mode in (C54, HLE):
        run = Replay("info-read", mode, 249_000_000, keys, chip=on.saved, live=True)
        check_blocks(run)
        run.screen(0, "6f44d66acca15e9989ae53b2afda4c0d826798ead7798bcc52bae4ac21ba7aa6")
        run.screen(1, "9dd0a2da030ab0a98685a5338bd6b147fa056c11fb876c3ccecdf8ee708bdd86")
        run.require("data=0082000103050005")
        assert run.data[0x352] == 0
    print("Menu 2-5 received one page for ADG, read it and switched the service off.")


def languages(chip):
    # Unmark All and Suomi. None of the remaining four languages is
    # the DCS of the test message. Save and turn on the service.
    keys = (press("menu 2 5 5", 251_000_000) + press("menu", 324_000_000)
            + press("down menu", 405_000_000, 18_000_000)
            + press("c menu", 553_000_000, 34_000_000) + press("c c c c c", 679_000_000)
            + press("menu 2 5 1", 835_000_000) + press("c c c c", 931_000_000))
    filtered = Replay("info-language", HLE, 376_000_000, keys, chip=chip, live=True)
    assert filtered.data[0x414:0x416] == b"\x3c\x00"
    for run in (filtered, Replay("info-restart", C54, 140_000_000, [], chip=filtered.saved, live=True)):
        run.require("data=02820001030504050A0607050032")
        assert "data=A00500" not in run.log
        run.screen(None, "789f64f6b565c89cf86b32c9a9a158da56c8e5a0a561608073d62c3dafa1a6f4")
    print("The four selected languages excluded the English broadcast on both backends.")


if __name__ == "__main__":
    saved = add_topic()
    edit_erase(saved)
    subscribe(saved)
    languages(saved)
