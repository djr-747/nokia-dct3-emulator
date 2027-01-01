"""NME-3 v5.13 A cell information via the local BTS and RTE-2HJ.

Run with tools/safe_run.sh after make 6090-trace.
"""
import re

from keypad_6090 import C54, HLE, Replay, press


OPERATOR = "789f64f6b565c89cf86b32c9a9a158da56c8e5a0a561608073d62c3dafa1a6f4"
CELL_INFO = "13d9dac0abda9110d0e00fef342fd1a80b975032a5e1db1a27e6051051b29120"


def check_page(run):
    # The MCU requests message ID 50 on ARFCN 1. It stops the auxiliary
    # receiver upon completion, leaving the text visible in standby.
    events = re.findall(r"(m2d snd op=04|d2m rcv op=80) .*?data=([0-9A-F]+)", run.log)
    events = [bytes.fromhex(data) for kind, data in events
              if kind.startswith("m2d") or data.startswith("A0")]
    assert len(events) == 6, events
    start, *blocks, stop = events
    assert len(start) == 52 and start.startswith(bytes.fromhex("0282000103050101"))
    assert start[12:14] == bytes.fromhex("0032") and stop[:14] == b"\0" + start[1:14]
    assert [b[10] for b in blocks] == [0x20, 0x21, 0x22, 0x33]
    assert all(len(b) == 33 and b[:2] == b"\xA0\x05" and b[6:8] == bytes.fromhex("0001") for b in blocks)
    # Completion follows the fourth burst at T3=11, in TB=0,1,2,3.
    frames = [int.from_bytes(b[3:6], "big") for b in blocks]
    assert frames[0] % 408 == 12
    assert frames == [frames[0] + n * 51 for n in range(4)]
    assert blocks[0][11:17] == bytes.fromhex("c00000320111")


def exercise(backend):
    keys = (press("menu 4 2 2 1", 251_000_000) + press("c c c c", 379_000_000)
            + press("menu 4 2 2 2", 572_000_000) + press("c c c c", 692_000_000))
    run = Replay("cell-info", backend, 300_000_000, keys, live=True)
    check_page(run)
    run.screen(0, OPERATOR)
    run.screen(9, CELL_INFO)
    run.screen(None, OPERATOR)
    print(f"{backend} cell info appeared after four CBCH blocks and disappeared on Off.")


if __name__ == "__main__":
    exercise(C54)
    exercise(HLE)
