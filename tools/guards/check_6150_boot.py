#!/usr/bin/env python3
"""Check the NSM-1 v5.23 DSP download and start of search on the 6150.

The trace is produced by ``build/dct3_boot_trace`` with ``DSP54_COSIM=1``
and ``MDILOG=1`` on a 21M-step budget.  This is deliberately a narrow
observer: it does not change guest state and does not require camp,
SI decode, or registration.  It requires:

1. No caught firmware reset (``^[reset] CATCH`` absent).
2. The seven stock op=51 transfers in order, with the full payload digest
   and exact ring positions. An earlier dwell regression went silent after
   step 11610733. A single word number alone cannot prove a download.
3. The MCU starts a search after the download and after step 13000000.

Usage: check_6150_boot.py <log>
Exit code: 0 = boot boundary met, 1 = not met, 2 = harness error.
"""

from __future__ import annotations

import hashlib
import re
import sys

RESET_RE = re.compile(r"^\[reset\] CATCH reason=")
SEND_RE = re.compile(
    r"^\[mdi\] cosim m2d snd op=(51|1A) len=(\d+)\s+word=(\d+)\s+"
    r"step=(\d+) mcu=\d+ data=([0-9A-Fa-f]+)\b"
)
DOWNLOAD_SHA256 = "72d8dc3f99dca63b1f84b24d204f8b45e5bfe225493ef52f66a5ddc9b2702edb"


def valid_download(lines: list[str]) -> bool:
    # The saved-channel probe, when present, occupies 35 of the 82
    # MDI ring words. Empty factory history skips that packet entirely.
    cursor = 17
    sizes = []
    payload = hashlib.sha256()
    last = 0
    for line in lines:
        match = SEND_RE.match(line)
        if not match:
            continue
        op, length, word, step, data = match.groups()
        size = int(length)
        if int(step) <= last or int(word) != cursor or len(data) != 2 * size:
            return False
        last = int(step)
        cursor = (cursor + 1 + size // 2) % 82
        if op == "1A":
            if size != 68:
                return False
            if not sizes and data.startswith("008098") and cursor == 52:
                continue
            return (last > 13_000_000 and data.startswith("008198")
                    and sizes == [80] * 6 + [16]
                    and payload.hexdigest() == DOWNLOAD_SHA256)
        sizes.append(size)
        payload.update(bytes.fromhex(data))
    return False


def main() -> int:
    if len(sys.argv) != 2:
        print("usage: check_6150_boot.py <log>", file=sys.stderr)
        return 2
    try:
        with open(sys.argv[1], "r", errors="replace") as f:
            lines = f.readlines()
    except OSError as e:
        print(f"check_6150_boot: cannot read log: {e}", file=sys.stderr)
        return 2

    resets = [ln for ln in lines if RESET_RE.match(ln)]
    if resets:
        print(f"check_6150_boot: FAIL — {len(resets)} firmware reset(s): "
              f"{resets[0].strip()}")
        return 1

    if not valid_download(lines):
        print("check_6150_boot: FAIL — incomplete or unexpected op=51 download "
              "or missing subsequent search request")
        return 1
    print("check_6150_boot: PASS — seven verified blocks followed by search, no reset")
    return 0


if __name__ == "__main__":
    sys.exit(main())
