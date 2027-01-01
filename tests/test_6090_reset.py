"""NME-3 5.13 A menu 4-4 on disposable virtual boards under tools/safe_run.sh."""
from concurrent.futures import ThreadPoolExecutor

from keypad_6090 import C54, HLE, CANONICAL, Replay, press

STOCK = CANONICAL.with_name("nme-3-v513-stock-handset.bin")
RADIO = CANONICAL.with_name("nme-3-v513-canonical-radio.bin")


def reset_stock():
    clear = press("c c c c", 267_000_000)  # Dismiss the donor's stale missed calls.
    control = clear + press("c", 575_000_000)
    reset = (clear + press("menu 4 4", 348_000_000)
             + press("1 2 3 4 5 menu", 411_000_000)  # Virtual board's factory code
             + press("c", 496_000_000) + press("c", 575_000_000))
    with ThreadPoolExecutor(max_workers=2) as pool:
        a, b = [pool.submit(Replay, label, HLE, 221_000_000, keys, chip=STOCK, live=True)
                for label, keys in (("control", control), ("reset", reset))]
        before, after = a.result().data, b.result()
    after.screen(7, "6471d1a5803619c21c9c38659ea83bed01ffb1b8e80eef994f4c1868c3964bbd")
    saved = after.data
    assert saved == CANONICAL.with_name("nme-3-v513-reset.bin").read_bytes()
    chip = CANONICAL.read_bytes()
    assert chip[0x345] == saved[0x345] == 1  # One hour
    assert chip[0x359] == saved[0x359] == 30
    assert chip[0x3B8:0x3C0] == b"\xff" * 8
    assert chip[0x330:0x36C] == saved[0x330:0x36C]
    assert chip[0x250:0x25C] == bytes.fromhex("050505050505050504040000")
    assert before[0x359] == 33 and saved[0x359] == 30
    assert before[0x34E] == 0 and saved[0x34E] == 1
    assert saved[0x4B8:0x4BA] == b"1\0"
    assert saved[0x1CE4:0x1D08] == CANONICAL.read_bytes()[0x1CE4:0x1D08]
    for i in range(0x3C4, 0x414, 16):
        assert saved[i] == saved[i + 10] == 0
    # Compare against a boot of equal length. Some writes happen on startup.
    for lo, hi in ((0, 0x25C), (0x2D9, 0x2DA), (0x36C, 0x388), (0x418, 0x437),
                   (0x440, 0x465), (0x4C4, 0x4C8), (0x6C8, 0x1988), (0x1D08, 0x1D69)):
        assert before[lo:hi] == saved[lo:hi], hex(lo)
    return after.saved


def check_delay(chip):
    keys = (press("c c c", 267_000_000) + press("menu 5 3 1", 352_000_000)
            + press("down menu 6 5 4 3 2 menu", 420_000_000)
            + press("c c c c", 580_000_000) + press("menu 5 3 3", 695_000_000)
            + press("menu down menu c c", 833_000_000))
    run = Replay("delay", HLE, 327_000_000, keys, chip=chip, live=True)
    run.screen(23, "42c6ce76706d41b63458abdec1a1f8fb4d0815756dcc48c971716a25e98fa347")
    run.screen(26, "5b304e91357497b49cc420ade61a282e74a2bceac91610a3f29bae828f53a0ed")
    assert run.data[0x359] == 30
    print("Stock 4-4 retained the board data. 5-3 registered and read back 30 seconds.")


def reset_radio():
    keys = (press("menu 4 4", 267_000_000) + press("1 2 3 4 5 menu", 328_000_000)
            + press("c", 508_000_000))
    run = Replay("reset-radio", C54, 197_000_000, keys, chip=RADIO, live=True)
    assert RADIO.read_bytes()[0x347:0x349] == b"\0\1"
    assert run.data[0x347:0x349] == b"\1\0"
    assert run.data[0x359] == 30
    print("C54x 4-4 selected handset priority.")


if __name__ == "__main__":
    with ThreadPoolExecutor(max_workers=2) as workers:
        radio = workers.submit(reset_radio)
        check_delay(reset_stock())
        radio.result()
