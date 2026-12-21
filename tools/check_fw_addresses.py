#!/usr/bin/env python3
"""Firmware-address purity guard: no pinned firmware addresses in core paths.

A "firmware address" is a flash code/data address (0x002xxxxx) or a firmware
RAM cell (0x0010xxxx/0x0011xxxx) baked into behavior code. Those numbers die
with the firmware build they were read from; the sanctioned homes are:

  - src/models/*/profile.c ......... per-model/per-build fallback addresses,
  - src/models/mad2_sigs.* ......... the sig tables that re-derive them,
  - src/models/symbols_*_v*.h ...... generated symbol sidecars,
  - env overrides with a zero default (heap_shadow, telemetry invariants).

Everything else under src/ must reach firmware state through the profile, a
sig, the symbol store, or an explicit opt-in override. Comments and string
literals are exempt (RE documentation conventionally pins addresses).

Out of scope by convention: tools/ (diagnostic drivers that take fw addresses
via env overrides) and tests/ (which pin test vectors).

Structural memory-map constants (flash/RAM window bases, image sizes) are not
firmware-content addresses; the few that match the pattern are allowlisted
below with reasons. To allowlist a new one, add a (file, literal) entry here —
never silence the guard at the call site.
"""

from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

PAT = re.compile(
    r'\b0x(?:002[0-9A-Fa-f]{5}|001[0-9A-Fa-f]{5}'
    r'|[2-5][0-9A-Fa-f]{5}|1[0-3][0-9A-Fa-f]{4})[uUlL]*\b'
)

# Paths whose firmware addresses are the sanctioned home (profiles, sigs,
# generated sidecars). Matched as path suffixes.
EXEMPT_PATHS = (
    '/models/',
)

# (file, literal) structural constants that match the pattern but are not
# firmware-content addresses. literal is lowercase, no suffix.
ALLOW = {
    ('src/core/dct3_core.c', '0x200000'): 'image base, not a fw address',
    ('src/core/dct3_core.c', '0x200022'): 'image checksum structural offset',
    ('src/core/dct3_core.c', '0x200024'): 'image table structural offset',
    ('src/core/dct3_core.c', '0x400000'): 'max image span, not a fw address',
    ('src/core/dct3_flash_id.h', '0x100000'): '1 MiB B3 chip capacity, not a fw address',
    ('src/core/dct3_flash_id.h', '0x200000'): '2 MiB B3 chip capacity, not a fw address',
    ('src/core/dct3_flash_id.h', '0x400000'): '4 MiB B3 chip capacity, not a fw address',
    ('src/dsp/hle/rom4.c', '0x300000'): 'mapped-flash scan base',
    ('src/dsp/hle/rom6.c', '0x300000'): 'mapped-flash scan base',
    ('src/harness/diagnostics/diag.c', '0x00200000'): 'flash window fallback',
    ('src/harness/telemetry.c', '0x00200000'): 'flash/RAM window defines',
    ('src/harness/telemetry.c', '0x00100000'): 'flash/RAM window defines',
    ('src/hw/mad2/bus.c', '0x00200000'): 'flash window fallback',
    ('src/machine/machine.c', '0x400000'): 'flash window fallback',
    ('src/services/eeprom_provision.c', '0x100000'): '1 MB minimum size check',
    ('src/web/main.c', '0x00200000'): 'stack-walk flash window',
    ('src/web/main.c', '0x00340000'): 'stack-walk flash window',
    ('src/web/main.c', '0x00100000'): 'low-PC band bound',
}


def code_hits(path: Path) -> list[tuple[int, str, str]]:
    txt = path.read_text(encoding='utf-8', errors='replace')
    txt = re.sub(r'/\*.*?\*/', lambda m: '\n' * m.group(0).count('\n'),
                 txt, flags=re.S)
    out = []
    for i, ln in enumerate(txt.splitlines(), 1):
        s = re.sub(r'"(?:[^"\\]|\\.)*"', '""', ln)
        s = s.split('//')[0]
        for m in PAT.finditer(s):
            lit = m.group(0).rstrip('uUlL').lower()
            if re.fullmatch(r'0x[0-9a-f]*f{4,}', lit):
                continue  # masks/sentinels, not addresses
            out.append((i, lit, s.strip()[:110]))
    return out


def main() -> int:
    files = subprocess.run(['git', 'ls-files', 'src/'], capture_output=True,
                           text=True, cwd=ROOT).stdout.splitlines()
    files = [f for f in files if f.endswith(('.c', '.h'))
             and not any(p in f for p in EXEMPT_PATHS)]
    bad = 0
    for f in sorted(files):
        for ln, lit, src in code_hits(ROOT / f):
            if (f, lit) in ALLOW:
                continue
            print(f'{f}:{ln}: firmware address {lit}\n      {src}')
            bad += 1
    if bad:
        print(f'FAIL fwpurity: {bad} pinned firmware address(es) outside '
              f'sanctioned homes (profile/sig/symbol/env).')
        return 1
    print(f'PASS fwpurity: {len(files)} core files, no pinned firmware addresses.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
