#!/usr/bin/env python3
"""Exercise paging and a stored SMS on a caller-supplied 3310 NHM-5 v5.79."""
import argparse
import json
from pathlib import Path
import struct
import subprocess
import tempfile
import zlib

ROOT = Path(__file__).resolve().parents[1]
SENDER = "447700900123"
TEXT = "Hello [5510] ~ ^ | {OK} \\"
# GSM 03.38, extension table. This fixture uses only shared printable
# characters plus all eight printable two-septet ASCII extensions.
EXTENSION = {0x14: "^", 0x28: "{", 0x29: "}", 0x2F: "\\",
             0x3C: "[", 0x3D: "~", 0x3E: "]", 0x40: "|"}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_sms(card):
    """Read one unread SMS from EF_SMS in a D3SIM v1 portable image."""
    require(card[:8] == b"D3SIM\0\1\0", "Unexpected card format")
    length, checksum = struct.unpack_from("<II", card, 8)
    require(length == len(card) and checksum == zlib.adler32(card[16:]), "Card checksum")
    records = []
    offset = 73
    for _ in range(struct.unpack_from("<H", card, 71)[0]):
        directory, file_id, size, kind, width, invalid = struct.unpack_from("<HHHBBB", card, offset)
        offset += 9
        if (directory, file_id) == (0x7F10, 0x6F3C):
            require((kind, width, invalid) == (1, 176, 0) and size % width == 0, "EF_SMS geometry")
            for start in range(offset, offset + size, width):
                if card[start] & 7 == 3:
                    records.append(card[start+1:start+width])
        offset += size
    require(offset == length and len(records) == 1, "Expected exactly one unread message")
    record = records[0]
    tpdu = record[1 + record[0]:]
    require(tpdu[0] & 0x43 == 0 and tpdu[1] == len(SENDER), "Expected plain SMS-DELIVER")
    end = 3 + (len(SENDER) + 1) // 2
    digits = "".join(f"{x & 15:x}{x >> 4:x}" for x in tpdu[3:end])
    require(digits == SENDER and tpdu[end+1] == 0, "Wrong caller or coding scheme")
    count = tpdu[end+9]
    packed = tpdu[end+10:end+10+(count*7+7)//8]
    require(0 < count <= 160 and len(packed)*8 >= count*7, "Short SMS")
    bits = int.from_bytes(packed, "little")
    chars = []
    escape = False
    for i in range(count):
        code = (bits >> (7*i)) & 127
        if escape:
            chars.append(EXTENSION[code])
            escape = False
        elif code == 0x1B:
            escape = True
        else:
            require(code not in b"[]\\^{}~|", "Missing GSM escape")
            chars.append(chr(code))
    require(not escape and "".join(chars) == TEXT, "Saved SMS content mismatch")


def verify(directory):
    log = (directory / "sms.log").read_text(errors="replace")
    frames = [json.loads(line[6:]) for line in log.splitlines() if line.startswith("RADIO ")]
    require(frames and "RESET-SUMMARY" not in log and "REJECTED" not in log, "Failed handset run")
    start, final = frames[0], frames[-1]
    require(not start["registered"] and final["registered"] and final["state"] == "ready"
            and final["progress"] == "complete" and not final["queued"], "SMS did not complete")
    stages = [s["progress"] for s in frames if s["state"] == "mt-sms"]
    require("on-air" in stages and "handset-response" in stages
            and stages.index("on-air") < stages.index("handset-response"), "Missing radio exchange")
    require(final["pages"] > start["pages"] and final["uplink"] > start["uplink"],
            "No page or uplink blocks observed")
    read_sms((directory / "phone.d3sim").read_bytes())
    print("PASS 3310 HLE v2 SMS, paging, handset response and saved EF_SMS payload")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("firmware", type=Path)
    parser.add_argument("--web", type=Path, default=ROOT / "web")
    args = parser.parse_args()
    web = args.web.resolve()
    firmware = args.firmware.resolve(strict=True)
    with tempfile.TemporaryDirectory(prefix="web-radio-") as folder:
        work = Path(folder).resolve()
        for name, command in (
            ("call", ["node", "tools/web_boot_test.mjs", web, firmware]),
            ("sms", ["node", "tools/nav.mjs", firmware, "--web-build", web, "--radio",
                     "--out", work / "display", "--settle", "1150", "--from", SENDER,
                     "--text", TEXT, "--simsave", work / "phone.d3sim", "--", "sms@1100"]),
        ):
            log = work / (name + ".log")
            subprocess.run(["tools/cap.sh", "-m", "48", log, "--", *command],
                           cwd=ROOT, check=True, timeout=600)
            if name == "call":
                require("PASS live HLE v2 radio" in log.read_text(errors="replace"),
                        "Call requires the HLE v2 radio build")
                print("PASS 3310 HLE v2 page, answer, uplink speech and earpiece audio")
        verify(work)


if __name__ == "__main__":
    main()
