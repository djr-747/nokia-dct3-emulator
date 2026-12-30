#!/usr/bin/env python3
"""Exercise the 3310 v5.79 SIM tray from an uninterrupted firmware run."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import shlex
import subprocess

ROOT = Path(__file__).resolve().parents[1]
FW = ROOT / "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"
EEPROM = ROOT / "firmware/3310/NHM-5/nvram/3310-netmonitor-off-nvram.bin"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=ROOT / "build/dct3_boot_trace")
    parser.add_argument("--out", type=Path, required=True, help="new evidence directory")
    parser.add_argument("--manifest", type=Path)
    args = parser.parse_args()
    binary = args.binary.resolve()
    out = args.out.resolve()
    out.mkdir(parents=True)
    a, b, c = (out / name for name in ("A.d3sim", "B.d3sim", "A-copy.d3sim"))
    # The BTS finishes at 54,232,608. Allow the full 1,048,576 stable
    # observations before removing the card from the registered handset.
    # The first replacement follows an explicit removal. The second uses the
    # implicit 300 ms absence while swapping an occupied tray.
    events = [(60_000_000, "save-as=" + str(a)), (60_000_000, "remove"),
              (63_000_000, "new=optus"), (73_000_000, "save-as=" + str(b)),
              (73_000_000, "load=" + str(a)), (73_000_000, "save-as=" + str(c))]
    env = dict(PATH=os.environ["PATH"], HOME=str(Path.home()), LC_ALL="C",
               GUI="0", HLE_COLD_BOOT="1", GSM_LIVE_PEER="0", MDILOG="1", SIMLOG="1",
               DSP54_RFMODEL="1", DSP54_RF_BTS="1", GSM_BTS_CIPHER="A5/0", BTS_ARFCN="1",
               ROM6_MANIFEST=str(args.manifest.resolve() if args.manifest else out / "identity"),
               SIM_PROFILE="telstra", SIM_OUT=str(out / "after.d3sim"),
               SIM_EVENTS=";".join(f"{step}:{act}" for step, act in events),
               EEPROM=str(EEPROM), LCDOUT=str(out / "lcd.pgm"))
    log = out / "trace.log"
    command = [str(ROOT / "tools/cap.sh"), "-m", "12", str(log), "--",
               str(binary), str(FW), "87000000"]
    (out / "reproduce.txt").write_text(shlex.join(
        ["env", "-i", *(f"{k}={v}" for k, v in env.items()), *command]) + "\n")
    for path in (binary, FW, EEPROM):
        print(hashlib.sha256(path.read_bytes()).hexdigest(), path, flush=True)
    subprocess.run(command, env=env, cwd=ROOT, check=True, timeout=260)
    trace = log.read_text(errors="replace")
    assert "DSP backend = event-driven cold loader" in trace, log
    assert "[reset] CATCH" not in trace and "GUI: warm reboot" not in trace, log
    # Real menu negotiation must complete before removing the registered SIM.
    # Compare both halves. A bare 9000 reply would leave the handset without
    # a menu even though the APDU saw a successful status.
    toolkit = re.findall(r"^\[sim\] APDU CLA=A0 INS=(?:10|12|14) .*? : (.+)\n"
                         r"\[sim\]  -> (SW\w+ len=\d+ :.*)$", trace, re.MULTILINE)
    assert [cmd for cmd, _ in toolkit[:3]] == [
        "A0 10 00 00 05 0B 61 FF 77 11", "A0 12 00 00 4D",
        "A0 14 00 00 0C 81 03 01 25 00 02 02 82 81 03 01 00",
    ], toolkit
    assert toolkit[0][1].rstrip() == "SW914D len=0 :", toolkit
    assert toolkit[1][1].startswith("SW9000 len=77 : D0 4B 81 03 01 25 00 "
                                    "82 02 81 82 85 07 54 65 6C 73 74 72 61"), toolkit
    assert toolkit[2][1].rstrip() == "SW9000 len=0 :", toolkit
    registration = re.findall(r"^REG-RESULT verdict=(\w+) step=(\d+) reset_count=0 ",
                              trace, re.MULTILINE)
    assert "REG-BTS stage=COMPLETE epoch=1 lac=1 cid=1 arfcn=1 step=54232608\n" in trace
    assert registration == [("SEARCHING", "0"), ("REGISTERED", "55281184"),
                            ("LOST_SERVICE", "60211484")], registration
    assert "REG-RESULT final verdict=LOST_SERVICE step=87000000 reset_count=0 " in trace
    observed = re.findall(r"^\[sim\] event step=(\d+) cycle=(\d+) (.+) present=(\d) "
                          r"insert=(\d+) apdus=(\d+)$", trace, flags=re.MULTILINE)
    assert [(int(step), action) for step, _, action, *_ in observed] == events, observed
    assert [row[3] for row in observed] == list("101100"), observed
    assert int(observed[-1][4]) == int(observed[-1][1]) + 3_900_000, observed
    assert int(observed[0][5]) > 0 and int(observed[1][5]) == int(observed[2][5])
    assert a.read_bytes() == c.read_bytes() != b.read_bytes()
    for image, title in [(a, "Telstra"), (b, "Optus"), (out / "after.d3sim", "Telstra")]:
        info = subprocess.check_output([ROOT / "build/sim_card", "info", image], text=True)
        assert "toolkit=" + title in info, info
    # Separate observations of controller assertion and a guest W1C write.
    edges = re.findall(r"\[sim\] tray FIQ7 present=(\d) masked=(\d) cycle=(\d+)", trace)
    assert [item[0] for item in edges] == list("0101"), edges
    assert int(edges[-1][-1]) >= int(observed[-1][4]), edges
    ack = re.findall(r"\[sim\] guest cleared FIQ7 present=(\d) cycle=(\d+)", trace)
    after = [(p, int(t)) for p, t in ack if int(t) >= int(edges[0][-1])]
    print("Guest acknowledgments", after, "tray edges", edges)
    assert [p for p, _ in after] == list("0101"), log
    print("PASS 3310 live tray, exact steps, removal, card identity and independent saved contents")


if __name__ == "__main__":
    main()
