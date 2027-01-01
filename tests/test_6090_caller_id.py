"""Own number sending on NME-3 5.13 A, with the local call peer only."""
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import re
import tempfile

from keypad_6090 import C54, HLE, Replay, press


def dial(backend, show):
    # On suppresses CLIR (A1). Off invokes it (A2). Both are single octets.
    select = "down menu" if show else "down down menu"
    option = ("ab28b562f1798c2feefc2bac9028fd23e92332e486ee6a0d284e825e40036dcb"
              if show else "265281c3c579704d9286f65038d39ae7ae286ef4f6b8a6f2847b9f7977997228")
    tag = "A1" if show else "A2"
    keys = (press("menu 4 1 5", 267_000_000) + press(select, 385_000_000)
            + press("c c c c c", 530_000_000) + press("1 2 3 4 5 menu", 714_000_000)
            + press("menu", 990_000_000) + press("menu 4 1 5", 1_190_000_000)
            + press("c c c c c", 1_301_000_000))
    with tempfile.TemporaryDirectory(dir=os.environ["TMPDIR"]) as d:
        script = Path(d).resolve() / "observer.txt"
        script.write_text("200000000 status\n")
        call = Replay(f"clir-{tag}", backend, 494_000_000, keys, live=True,
                      options=(f"GSM_LIVE_PEER_SCRIPT={script}",))
    call.screen(4, "dabf1ca7ec73eb33cfd6ddfc5b629facbc6dd736ef8333ef43df91b8b5c1f4fd")  # Preset
    call.screen(5 if show else 6, option)
    call.screen(len(keys) - 5, option)
    frames = re.findall(r"m2d snd op=1B .*?data=([0-9A-F]+)", call.log)
    assert any(f"5E04812143F5{tag}150101" in f for f in frames), tag
    call.require("mo_call_active=1")
    call.require("mo_call_state=wait-release-complete")
    call.screen(None, "789f64f6b565c89cf86b32c9a9a158da56c8e5a0a561608073d62c3dafa1a6f4")
    print(f"{backend} dialled and cleared 12345 with CLIR tag {tag}.")


if __name__ == "__main__":
    with ThreadPoolExecutor(max_workers=2) as pool:
        hidden = pool.submit(dial, HLE, False)
        dial(C54, True)
        hidden.result()
