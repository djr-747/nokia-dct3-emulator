"""NME-3 5.13 A menu 2-4 on two SIMs. Run under tools/safe_run.sh."""
from concurrent.futures import ThreadPoolExecutor

from keypad_6090 import C54, HLE, Replay, card_file, press

VALIDITY_72 = "55f46bbb3ad30f4bf79fc462f9b02d0a04f30737ef1d154ce3aa7e3b822795a5"
REPORTS = "5ef275e43376682f8668439ad0b8055d7be275f78e9f68492a78ab9161f7be93"


def settings(card):
    # Two records with 16 bytes of text and the 28-byte GSM 11.11 SMSP fields.
    data = card_file(card, 0x7F10, 0x6F42)
    assert len(data) == 88
    return data[:44], data[44:]


def validity():
    keys = (press("menu 2 4 1 3", 267_000_000) + press("down menu", 390_000_000)
            + press("c c c c c c", 511_000_000) + press("menu 2 4 3 1", 690_000_000)
            + press("up menu", 810_000_000) + press("c c c c c", 922_000_000))
    run = Replay("validity", HLE, 359_000_000, keys, live=True)
    run.screen(5, "37922ef39196812c040a603b9d8e15ca5ced191fb14be8315b4cc36febfc73b2")  # 24 hours
    run.screen(7, VALIDITY_72)
    run.screen(20, REPORTS)
    first, second = settings(run.radio)
    assert (first[16], first[43]) == (0xED, 0xA9)
    assert second == b"\xff" * 44
    assert run.data[0x340:0x342] == b"\0\1"
    return run


def move_card(saved):
    keys = (press("menu 2 4 1 3", 267_000_000) + press("c c c c c c", 390_000_000)
            + press("menu 2 4 3 1", 554_000_000) + press("c c c c c", 689_000_000)
            + press("menu 2 4 2 1", 830_000_000) + press("6 5 4 3 2 menu", 960_000_000)
            + press("c c c c c c", 1_130_000_000))
    run = Replay("move-card", C54, 437_000_000, keys, chip=saved.saved, handset_sim=saved.radio)
    run.require("[rte2hj-cell] reader=handset")
    run.screen(6, VALIDITY_72)
    run.screen(17, REPORTS)
    first, second = settings(run.handset)
    assert first == settings(saved.radio)[0]
    # The second service centre changed on the selected card only.
    assert second[16] == 0xFD
    assert second[29:34] == bytes.fromhex("04815634f2")
    assert settings(run.radio)[1] == b"\xff" * 44


def other_card(saved):
    keys = (press("menu 2 4 1", 267_000_000)
            + press("down down down down c c c c c", 375_000_000)
            + press("menu 2 4 3", 590_000_000) + press("down down down c c c c", 712_000_000))
    run = Replay("new-card", HLE, 305_000_000, keys, chip=saved.saved,
                 handset=True, options=("HS_SIM_PROFILE=optus",))
    run.require("[rte2hj-cell] reader=handset home=05F520")
    run.screen(6, "bb4d867610f9514b0e37ed6d8506489eba741dc88c503248ac9d6035cc53b045")  # 24 hours
    run.screen(17, REPORTS)
    run.screen(18, "cb1186bb98e46cdf62c149a2cf959f36701c45fc7310b8b7001279e65aeb1cc7")  # Reply via same centre, No
    assert settings(run.handset)[0][16] == 0xFD
    assert run.data[0x340:0x342] == b"\0\1"


def fax():
    keys = (press("menu 2 4 2 2", 267_000_000) + press("down menu", 390_000_000)
            + press("c c c c c c", 511_000_000) + press("menu 2 4 3 2", 690_000_000)
            + press("up menu", 810_000_000) + press("c c c c c", 922_000_000))
    run = Replay("sms-fax", HLE, 359_000_000, keys)
    run.screen(7, "4fd5b45b3bb4c3142fb1ce6d15d931738bd25f874cfe5ef3b96bbb7bce359ea0")
    run.screen(20, "4d156fc3e607916d5ca1a3a4569bf54ffcb618a4b9abb47fe1fa50d386531425")
    first, second = settings(run.radio)
    assert first[16] == 0xFD and first[41] == 0xFF
    assert (second[16], second[41]) == (0xFB, 0x22)
    assert run.data[0x340:0x342] == b"\1\0"


if __name__ == "__main__":
    with ThreadPoolExecutor(max_workers=3) as pool:
        alternate = pool.submit(fax)
        board = validity()
        fresh = pool.submit(other_card, board)
        move_card(board)
        fresh.result()
        alternate.result()
    print("SMS sets followed the card across readers. Both common options followed D601.")
