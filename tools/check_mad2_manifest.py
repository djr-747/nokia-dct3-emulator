#!/usr/bin/env python3
"""src/mad2 manifest-coverage gate (refactor Phase 13 exit).

Every path under src/mad2/ must resolve to relocated/retired per
docs/architecture/src-mad2-relocation-manifest.md:

  - The only sanctioned residue is src/mad2/cobba.h (manifest SPLIT row
    9/11: aggregate CobbaRfState + observer-role decls stay because no
    single package header is layering-legal for its gsm + dsp/c54x +
    harness callers).
  - The 13 Phase-5 gsm_*.h shims are RETIRED: no tracked source may
    include them (zero-consumer proof).

Usage: python3 tools/check_mad2_manifest.py
"""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# Sanctioned residue: path -> manifest row that keeps it alive.
ALLOWED_RESIDUE = {
    "src/mad2/cobba.h": "SPLIT 9/11 (aggregate state + observer roles)",
}

RETIRED_PREFIX = "mad2/gsm_"

SOURCE_SUFFIXES = (".c", ".h", ".cpp", ".hpp", ".mk", "Makefile")


def tracked(path: str) -> list[str]:
    out = subprocess.check_output(
        ["git", "ls-files", path], cwd=ROOT, text=True,
    )
    return sorted(out.splitlines())


def main() -> int:
    errors: list[str] = []

    mad2_files = tracked("src/mad2")
    for rel in mad2_files:
        if rel not in ALLOWED_RESIDUE:
            errors.append(
                f"{rel}: present under src/mad2/ with no manifest "
                f"relocated/retired row"
            )

    consumers: list[str] = []
    for rel in tracked("src") + tracked("tests") + tracked("tools"):
        if not rel.endswith(SOURCE_SUFFIXES):
            continue
        if rel.startswith("src/mad2/"):
            continue  # residue self-reference is not a consumer
        try:
            text = (ROOT / rel).read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        if RETIRED_PREFIX in text:
            consumers.append(rel)
    for rel in sorted(set(consumers)):
        errors.append(f"{rel}: still references a retired mad2/gsm_* shim")

    if errors:
        print("mad2 manifest coverage: FAIL")
        for e in errors:
            print(f"  {e}")
        return 1
    print(
        f"mad2 manifest coverage: PASS "
        f"({len(mad2_files)} src/mad2 path(s): "
        f"{', '.join(sorted(ALLOWED_RESIDUE))} sanctioned residue; "
        f"0 retired-shim consumers)"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
