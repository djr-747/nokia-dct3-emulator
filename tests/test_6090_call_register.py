"""NME-3 5.13 A incoming calls on the local cell. Use tools/safe_run.sh."""
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import re
import tempfile

from keypad_6090 import C54, HLE, Replay, press


RINGING = "ae5970ed510aaee9a1530bf7d8bf755efb320c46c9c2a14673cda92160d6a933"
MISSED = "a993a54237c53eb1c9a68d65c8441bf1366de3f0e5f5cdcc29146e3dc62a4220"


def incoming(name, backend, steps, keys, reply, seconds=0):
    with tempfile.TemporaryDirectory(dir=os.environ["TMPDIR"]) as tmp:
        script = Path(tmp).resolve() / "caller.txt"
        clear = "412000000 mt-clear\n" if name == "missed" else ""
        script.write_text(f"310000000 mt-call 12345\n{clear}495000000 status\n")
        run = Replay(name, backend, steps, keys, live=True,
                     options=(f"GSM_LIVE_PEER_SCRIPT={script}",))
    run.require("accepted=1 state=mt-call reason=none")
    run.require("mt_call_stage=ALERTING")
    run.require("mt_call_stage=IDLE mt_call_state=13")
    run.require("state=ready reason=none")
    frames = re.findall(r"m2d snd op=1B .*?data=([0-9A-F]+)", run.log)
    if not any(reply in f for f in frames):
        raise AssertionError(f"No matching clearing response {reply} in {run.path}")
    assert ("mt_call_stage=AUDIO_LOOP" in run.log) == bool(seconds)
    for offset in (0x36C, 0x374, 0x384):  # last, received, all
        assert run.data[offset:offset + 4] == bytes((0, 0, seconds, 0))
    assert run.data[0x37C:0x380] == bytes(4)  # dialled
    return run


def accept():
    keys = (press("menu", 408_000_000) + press("menu", 563_000_000)
            + press("menu 3 2", 683_000_000) + press("c c c c", 776_000_000)
            + press("menu 6 1", 872_000_000) + press("down down down", 943_000_000, 16_000_000))
    run = incoming("received", HLE, 364_000_000, keys, "09832A2B", 12)
    run.screen(0, RINGING)
    run.screen(5, "7f499728321f66c87a26e58565894f02f90f58072e155df5252528cc7eb9772d")
    run.screen(14, "120f71cb88c9ec09c29852a57f218d62c1765f6afef8038db1ec571a5deae34b")
    print("Received 12345 and timed twelve seconds.")


def decline():
    keys = (press("c", 410_000_000) + press("c", 466_000_000)
            + press("menu 3 1", 623_000_000) + press("c c c c", 720_000_000))
    run = incoming("declined", HLE, 283_000_000, keys, "15832502E091")
    run.screen(0, RINGING)
    run.screen(5, "04a2165a88ab1e841843e9a21fa5f26eb081e749890ed7905d2f0e812a63a27c")
    print("C sent DISCONNECT with user busy. No elapsed time.")


def miss():
    keys = (press("menu", 549_000_000) + press("c c c", 620_000_000)
            + press("menu 3 1", 713_000_000) + press("c c c", 809_000_000)
            + press("menu 3 4", 902_000_000) + press("menu", 988_000_000)
            + press("c c c", 1_082_000_000) + press("menu 3 1", 1_190_000_000)
            + press("c", 1_289_000_000))
    run = incoming("missed", C54, 471_000_000, keys, "19832D0802E090")
    run.screen(0, "2209d2bfb7913086128b56f23750508deeab5945d0a4a7dd01d984757e19aa44")
    run.screen(1, MISSED)  # List from the notification
    run.screen(7, MISSED)  # Menu 3-1
    run.screen(20, "04a2165a88ab1e841843e9a21fa5f26eb081e749890ed7905d2f0e812a63a27c")
    print("Caller hung up. List and Menu 3-1 show 12345, erased by Menu 3-4.")


if __name__ == "__main__":
    with ThreadPoolExecutor(max_workers=3) as pool:
        tasks = [pool.submit(case) for case in (accept, decline, miss)]
        for task in tasks:
            task.result()
