"""Save Menu 2-6 and call the stored mailbox on NME-3 5.13 A.

Run under tools/safe_run.sh after make 6090-trace. The simulated peer
answers the test number as an ordinary voice call.
"""
import re

from keypad_6090 import C54, HLE, Replay, press


def save_mailbox():
    keys = (press("menu 2 6", 255_000_000)
            + press("1 2 3 4 5 menu", 368_000_000)
            + press("c c c c", 526_000_000))
    saved = Replay("mailbox", HLE, 218_000_000, keys, live=True)
    saved.screen(3, "e678ed0cf8ba91c8667b99f9dcd2fbeacfbf5cbbc3cd0dc7374a67467440130f")
    assert saved.data[0x418:0x41E] == b"12345\0"
    return saved


def call_mailbox(saved):
    # Backspace to an empty editor and leave it without saving. Only the
    # stored number, never digits in this replay, can supply the SETUP.
    keys = (press("menu 2 6", 251_000_000) + press("c c c c c c", 340_000_000)
            + press("c c c c", 456_000_000) + press("1", 549_000_000, hold=26_000_000)
            + press("menu", 747_000_000))
    run = Replay("mail-dial", C54, 314_000_000, keys, chip=saved.saved, sim=saved.radio, live=True)
    run.screen(3, "97d9e61dfd72dc84786cdfe3a28abc95ea2074c013b64904ef9962e88535eade")
    run.screen(14, "1ae842682baa4b1865477a95fac9fb7162e0652cfa8bf5c375534f9931d0c738")
    frames = iter(re.findall(r"m2d snd op=1B .*?data=([0-9A-F]+)", run.log))
    for part in ("03450404600200815E04812143F5", "09030F2B", "15036502E090", "09032A2B"):
        if not any(part in frame for frame in frames):
            raise AssertionError(f"Mailbox call missing {part} in {run.path}")
    assert run.data[0x418:0x41E] == b"12345\0"
    print("Held 1 dialled 12345 after a cold start. Call connected and cleared.")


if __name__ == "__main__":
    call_mailbox(save_mailbox())
