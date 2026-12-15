#!/usr/bin/env python3
"""Offline Nokia 3310 v5.79 Toolkit and card portability check, via nav.mjs.

Use a firmware-free web build, make sim-card and a fresh --out directory.
Keep the SIMLOG, exact invocation and the normal small LCD frames together.
"""
import argparse
import hashlib
from pathlib import Path
import re
import shlex
import subprocess

ROOT = Path(__file__).resolve().parents[1]
FW = ROOT / "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"
EEPROM = ROOT / "firmware/3310/NHM-5/nvram/3310-netmonitor-off-nvram.bin"
TOOL = ROOT / "build/sim_card"


def navigate(folder, options, keys, settle=1200):
    log = folder.with_suffix(".log")
    command = [str(ROOT / "tools/cap.sh"), "-m", "12", str(log), "--",
               "node", "tools/nav.mjs", str(FW), "--env", "SIMLOG=1",
               *map(str, options), "--out", str(folder), "--settle", str(settle),
               "--eeprom", str(EEPROM), "--", *keys]
    folder.with_suffix(".sh").write_text(shlex.join(command) + "\n")
    subprocess.run(command, check=True, cwd=ROOT, timeout=360)
    return read_trace(log)


def read_trace(log):
    assert 0 < log.stat().st_size <= 12 * 1024**2, log
    text = log.read_text(errors="replace")
    assert "done —" in text and "RESET-SUMMARY" not in text and "⚠" not in text, log
    return text


def commands(trace):
    # SIMLOG truncates at 32 input and 48 output bytes. This is enough for
    # the command details, result, title, text and first phonebook number.
    pattern = (r"^\[sim\] APDU CLA=A0 INS=\w\w .*? : ([0-9A-F ]+)\n"
               r"\[sim\]  -> SW([0-9A-F]{4}) len=(\d+) :([0-9A-F ]*)$")
    return [(bytes.fromhex(cmd), int(sw, 16), int(length), bytes.fromhex(data))
            for cmd, sw, length, data in re.findall(pattern, trace, re.MULTILINE)]


def toolkit(trace, results=None):
    """Validate the announcement, FETCH and result for each proactive command."""
    sequence, awaiting, announced = [], None, 0
    for cmd, sw, length, data in commands(trace):
        if cmd[1] == 0x10:
            assert cmd[5:] == bytes.fromhex("0B 61 FF 77 11") and sw >> 8 == 0x91
        if cmd[1] == 0xC2:
            assert cmd[5] == 0xD3 and sw >> 8 == 0x91, (cmd, sw)
        if cmd[1] == 0x12:
            assert not awaiting and sw == 0x9000 and length == cmd[4] == announced
            assert data[:4] == bytes([0xD0, length - 2, 0x81, 3]), data.hex()
            awaiting = data[4:7]
            sequence.append((data[5], data[11:]))
        if cmd[1] == 0x14:
            assert cmd[7:10] == awaiting and sw >> 8 in (0x90, 0x91), (cmd, sw)
            assert cmd[14:16] in (b"\x03\x01", b"\x83\x01"), cmd.hex()
            expected = results[len(sequence)-1] if results else 0
            assert cmd[16] == expected, cmd.hex()
            awaiting = None
            announced = 0
        if sw >> 8 == 0x91:
            announced = sw & 255
    assert sequence and not awaiting, sequence
    return sequence


def swap(out):
    a, b, b2, a2 = (out / (title + ".d3sim") for title in ("A", "B", "B2", "A2"))
    original = out / "Optus.d3sim"
    subprocess.run([TOOL, "new", "optus", original], check=True)
    keys = [f"sim:save={a}@1", "sim:remove@80", f"sim:load={original}@100",
            f"sim:save={b}@1", "reboot@1200", f"sim:save={b2}@1",
            f"sim:load={a}@100", "reboot@1200", f"sim:save={a2}@1"]
    trace = navigate(out / "swap", ["--sim-profile", "telstra"], keys)
    check_swap(trace)
    assert b.read_bytes() == original.read_bytes() != a.read_bytes()
    for path, title in [(a, "Telstra"), (b, "Optus"), (b2, "Optus"), (a2, "Telstra")]:
        info = subprocess.check_output([TOOL, "info", path], text=True)
        assert "toolkit=" + title in info, info
    print("PASS manual warm restart reads each replacement card", flush=True)


def check_swap(trace):
    events = re.findall(r"^\[tray\] (\w+) step=\d+ profile=(\w+) present=(\d) pending=(\d)",
                        trace, flags=re.MULTILINE)
    assert events == [
        ("save", "Telstra", "1", "0"), ("remove", "Telstra", "0", "0"),
        ("load", "Optus", "1", "0"), ("save", "Optus", "1", "0"),
        ("save", "Optus", "1", "0"), ("load", "Telstra", "1", "0"),
        ("save", "Telstra", "1", "0"),
    ], events
    menus = toolkit(trace)
    assert [ins for ins, _ in menus] == [0x25] * 3, menus
    for (_, body), name in zip(menus, [b"Telstra", b"Optus", b"Telstra"]):
        assert body.startswith(bytes([0x85, len(name)]) + name), body


def phonebook(out):
    # On the named cards Service Nos. precedes Add name. Two quick taps
    # on 6 enter the letter n. Wait for the confirmation before backing out.
    path = out / "contact.d3sim"
    keys = "menu menu down down menu 3 2 6@20 6@55 menu 1 2 3 4 5 6 menu wait@160 c c c menu up up menu down down menu 1 menu wait@40 menu".split()
    trace = navigate(out / "contact", ["--sim-profile", "optus", "--simsave", path], keys)
    verify_contact(trace)
    saved = path.read_bytes()
    keys = "menu up up menu menu menu down menu menu menu menu down menu menu down menu 1 menu wait@45 menu down menu wait@150".split()
    reopened = navigate(out / "reopened", ["--simload", path], keys)
    verify_services(reopened)
    sms(out, path)
    assert path.read_bytes() == saved
    print("PASS phone book write, persistent contact, SIM usage, input and tone", flush=True)


# 16 alpha bytes, then a national number with 3 packed digit pairs.
DAN = b"Dan" + b"\xff" * 13 + bytes.fromhex("04 81 21 43 65")


def first_record(trace, length):
    return [data for cmd, sw, size, data in commands(trace)
            if cmd == bytes([0xA0, 0xB2, 1, 4, length]) and sw == 0x9000 and size == length]


def sms(out, contact):
    saved = out / "message.d3sim"
    trace = navigate(out / "sms", ["--simload", contact, "--simsave", saved,
                     "--from", "123456", "--text", "SIM storage check"],
                     "sms wait@640 menu wait@140".split(), settle=1560)
    original = saved.read_bytes()
    reopened = navigate(out / "inbox", ["--simload", saved], ["wait@80"])
    verify_message(trace, reopened)
    assert saved.read_bytes() == original
    print("PASS incoming SMS saved, matched to the stored number and reopened", flush=True)


def verify_message(trace, reopened):
    assert 'queue MT SMS from 123456 "SIM storage check" → accepted' in trace
    writes = [cmd[5:] for cmd, sw, _, _ in commands(trace)
              if cmd[:5] == bytes.fromhex("A0 DC 01 04 B0") and sw == 0x9000]
    assert len(writes) == 1 and writes[0][0] == 3, writes
    assert writes[0][9:14] == bytes.fromhex("06 81 21 43 65"), writes
    assert any(record.startswith(DAN) for record in first_record(trace.split("02_wait@640")[-1], 30))
    # The date in TP-SCTS is assigned at delivery. Compare the bytes
    # supplied by the handset and unpack the complete GSM 7-bit text.
    records = first_record(reopened, 176)
    assert records and records[0].startswith(writes[0]), records
    pdu = records[0]
    packed = int.from_bytes(pdu[24:], "little")
    assert bytes((packed >> (7 * i)) & 127 for i in range(pdu[23])) == b"SIM storage check"


def verify_contact(trace):
    writes = [cmd for cmd, sw, _, _ in commands(trace)
              if cmd[1] == 0xDC and cmd[4] == 30 and sw == 0x9000]
    assert writes and writes[0][2:4] == b"\x01\x04" and writes[0][5:].startswith(DAN), writes
    menu = toolkit(trace)
    assert [ins for ins, _ in menu] == [0x25, 0x23, 0x21], menu
    assert b"Location" in menu[1][1] and b"Dan" in menu[2][1], menu


def verify_services(trace):
    assert any(record.startswith(DAN) for record in first_record(trace, 30))
    choices = [cmd[-1] for cmd, sw, _, _ in commands(trace)
               if cmd[1] == 0x14 and cmd[8] == 0x24 and sw >> 8 == 0x91]
    assert choices == [1, 2], choices
    menu = toolkit(trace)
    assert [ins for ins, _ in menu] == [0x25, 0x21, 0x24, 0x21, 0x24, 0x21, 0x23, 0x21, 0x20], menu
    for (_, body), label in zip(menu, [b"Optus", b"Optus Australia", b"Contacts",
            b"Contacts: 1/50 used", b"SIM memory", b"SMS: 0/15 used",
            b"Location", b"Dan", b"Play tone"]):
        assert label in body, body


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True)
    for path in [FW, EEPROM, TOOL, ROOT / "web/dct3.wasm"]:
        print(hashlib.sha256(path.read_bytes()).hexdigest(), path, flush=True)
    swap(out)
    phonebook(out)


if __name__ == "__main__":
    main()
