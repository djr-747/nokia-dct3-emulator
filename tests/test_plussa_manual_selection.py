"""Check ROM4 neighbour measurement and manual registration on PLUSSA.

Run via tools/safe_run.sh after building build/dct3_boot_trace. Set FW_ROOT
to use an existing private firmware directory outside this checkout.
"""

import json
import os
from pathlib import Path
import subprocess
import tempfile


def select(root, firmware, keys, start, choose, hold, budget):
    phone = firmware.split("/")[0]
    dest = root / phone
    dest.mkdir()
    rom = Path(os.environ.get("FW_ROOT", "firmware")) / firmware
    replay = [dict(key=k, step=start + i * 13_000_000, hold=hold)
              for i, k in enumerate(keys.split())]
    replay.append(dict(key="menu", step=choose, hold=hold))
    log = dest / "search.log"
    env = dict(PATH=os.environ["PATH"], HOME=str(dest), TMPDIR=str(dest),
               SIM_OUT=str(dest / "radio.sim"), LCDOUT=str(dest / "lcd.pgm"),
               GSM_LINK="0", DSP54_COSIM="1", MDILOG="1", BTS_PLMN="505-01",
               BTS_SECOND_PLMN="505-02", BTS_SECOND_ARFCN="28",
               REPLAY=json.dumps(replay, separators=(",", ":")))
    subprocess.run(["tools/cap.sh", "-m", "16", log, "--", "build/dct3_boot_trace",
                    rom, str(budget)], env=env, check=True)
    lines = log.read_text(errors="replace").splitlines()
    assert sum(x.startswith("REPLAY: key DOWN ") for x in lines) == len(replay)
    # Check survey order at power-on and after manual search. Falling out
    # of service and then finding the higher channel is a different path.
    surveys = [x.split("data=")[1] for x in lines if "d2m rcv op=8B " in x and "data=0010" in x]
    assert len(surveys) >= 2
    assert all(x[4:8] == "0001" and x[12:16] == "001C" for x in surveys[:2])
    order = [x for x in lines if x.startswith(("REG-BTS stage=COMPLETE ",
             "REG-RESULT verdict=LOST_SERVICE ")) or "data=030D00380068001C" in x]
    assert len(order) == 4 and "lac=1 cid=1 arfcn=1 " in order[0], order
    assert "m2d snd op=11 " in order[1] and "LOST_SERVICE" in order[2], order
    assert "lac=2 cid=2 arfcn=28 " in order[3], order
    assert any(x.startswith("REG-RESULT final verdict=REGISTERED ") and
               "reset_count=0 " in x and "handset_stable=1 " in x and
               "early_stop=0 pm_severity=0" in x for x in lines)
    print(phone, order[3], flush=True)


if __name__ == "__main__":
    out = Path(tempfile.mkdtemp(prefix="plussa.", dir=os.environ["TMPDIR"])).resolve()
    print(out, flush=True)
    select(out, "5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls",
           "menu 4 2 4 2", 298_133_874, 708_000_000, 4_333_343, 308_000_000)
    select(out, "6110/NSE-3/v5.48/Nokia 6110 NSE-3 v5.48 A.fls",
           "menu 4 4 5 2", 287_000_000, 709_000_000, 2_300_000, 315_000_000)
