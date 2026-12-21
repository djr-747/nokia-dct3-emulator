#!/usr/bin/env python3
"""GSM protocol purity gate (refactor Phase 5).

Acceptance rule for src/gsm/l1, l2, l3: protocol concerns only. These
packages may not depend on:

  - Mad2 or another whole-machine type;
  - COBBA or another hardware device;
  - MDI, HPI, or C54x implementation details;
  - getenv, files, host I/O, or logging policy;
  - weak hardware symbols;
  - process-global mutable runtime state (file-scope mutable variables;
    const tables and functions are fine).

Adapters (gsm_*_adapter.c), scenario orchestration (gsm_mixed_chain.c),
and the legacy mdi_gsm.c bridge are transport/scenario code and live
outside src/gsm/ — they are excluded from this gate by location.

Usage: python3 tools/check_gsm_purity.py
"""

from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

FORBIDDEN = [
    (r"\bMad2\b", "whole-machine type"),
    (r"\bDCT3Core\b", "whole-machine type"),
    (r"\bARMCore\b", "whole-machine type"),
    (r"\bcobba\b", "hardware device", re.IGNORECASE),
    (r"\bccont\b", "hardware device", re.IGNORECASE),
    (r"\bhpi\b", "DSP transport detail", re.IGNORECASE),
    (r"\bc54x\b", "DSP implementation detail", re.IGNORECASE),
    (r"\bDspOps\b", "DSP backend type"),
    (r"\bDSP_BRIDGE\b", "DSP bridge policy"),
    (r"\bgetenv\b", "environment dependency"),
    (r"\bfopen\b|\bfread\b|\bfwrite\b|\bpopen\b|\bsystem\b", "host I/O"),
    (r"\bfprintf\b|\bprintf\s*\(|\bstderr\b|\bstdout\b", "logging policy"),
    (r"__attribute__\s*\(\(\s*(?!flatten\s*\)\))",
     "unsupported compiler/linker attribute"),
]

STATIC_MUTABLE = re.compile(r"^static\s+(?!const\b)(?!.*\w+\s*\()")


def main() -> int:
    out = subprocess.check_output(
        ["git", "ls-files", "src/gsm/**/*.c", "src/gsm/**/*.h"],
        cwd=ROOT, text=True,
    )
    files = sorted(out.splitlines())
    if not files:
        print("gsm purity: no files under src/gsm/ tracked")
        return 1
    errors: list[str] = []
    for rel in files:
        text = (ROOT / rel).read_text(encoding="utf-8", errors="replace")
        for pat, *rest in FORBIDDEN:
            flags = rest[1] if len(rest) > 1 else 0
            kind = rest[0]
            for m in re.finditer(pat, text, flags):
                lineno = text.count("\n", 0, m.start()) + 1
                errors.append(f"{rel}:{lineno}: forbidden {kind}: {m.group(0)!r}")
        for i, line in enumerate(text.splitlines(), 1):
            if STATIC_MUTABLE.match(line):
                errors.append(f"{rel}:{i}: file-scope mutable state: {line.strip()[:60]}")
    if errors:
        print("gsm purity: FAIL")
        for e in errors:
            print(f"  {e}")
        return 1
    print(f"gsm purity: PASS ({len(files)} files, no hardware/DSP/env/host-I/O/global dependency)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
