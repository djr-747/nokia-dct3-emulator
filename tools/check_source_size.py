#!/usr/bin/env python3
"""Source-size ratchet (refactor Phase 3).

Counts non-blank physical lines per tracked source file (a line counts when
it contains any non-whitespace character) and enforces:

  - new files respect per-class warn/fail thresholds;
  - existing monoliths recorded in mk/sizecheck.json may not grow past
    their baselined ceiling (shrinkage is reported; the ceiling is
    ratcheted down manually in the same work piece);
  - exclusions (vendored / generated / archived / build-output) are
    explicit path or dir-prefix entries, never broad glosses over
    project-owned integration code.

Usage:
  python3 tools/check_source_size.py            # check, exit 1 on violation
  python3 tools/check_source_size.py --regen    # print a proposed manifest
                                                # (review before adopting)
  make sizecheck                                 # same as the bare check
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MANIFEST = ROOT / "mk" / "sizecheck.json"

EXTS = {".c", ".cc", ".cpp", ".h", ".py", ".js", ".mjs"}

# (warn, fail) non-blank-line thresholds for NEW files, by class.
LIMITS = {
    "c_impl": (600, 1000),
    "header": (300, 500),
    "script": (600, 1000),
    "test": (1000, 1500),
}


def classify(path: str) -> str:
    if path.startswith("tests/") or "test" in Path(path).name:
        return "test"
    ext = Path(path).suffix
    if ext == ".h":
        return "header"
    if ext in (".py", ".js", ".mjs"):
        return "script"
    return "c_impl"


def count_lines(path: Path) -> int:
    n = 0
    with path.open(encoding="utf-8", errors="replace") as f:
        for line in f:
            if line.strip():
                n += 1
    return n


def tracked_sources() -> list[str]:
    out = subprocess.check_output(
        ["git", "ls-files", "*.c", "*.cc", "*.cpp", "*.h", "*.py",
         "*.js", "*.mjs"],
        cwd=ROOT, text=True,
    )
    return sorted(p for p in out.splitlines() if Path(p).suffix in EXTS)


def load_manifest() -> dict:
    with MANIFEST.open(encoding="utf-8") as f:
        return json.load(f)


def is_excluded(path: str, exclusions: dict) -> bool:
    if path in exclusions:
        return True
    return any(
        rule.endswith("/**") and path.startswith(rule[:-3])
        for rule in exclusions
    )


def check(manifest: dict) -> int:
    exclusions: dict = manifest.get("exclusions", {})
    baselines: dict = manifest.get("baselines", {})
    limits: dict = manifest.get("limits", LIMITS)
    failures: list[str] = []
    warnings: list[str] = []
    rows: list[tuple[int, str, str]] = []  # (size, path, budget label)

    for path in tracked_sources():
        if is_excluded(path, exclusions):
            continue
        size = count_lines(ROOT / path)
        if path in baselines:
            ceiling = baselines[path]["max"]
            delta = size - ceiling
            rows.append((size, path,
                         f"baseline {ceiling} delta {delta:+d}"))
            if delta > 0:
                failures.append(
                    f"{path}: {size} non-blank lines exceeds ratcheted "
                    f"baseline {ceiling} (+{delta})")
        else:
            cls = classify(path)
            warn, fail = limits[cls]
            rows.append((size, path, f"new-file {cls} warn>{warn} fail>{fail}"))
            if size > fail:
                failures.append(
                    f"{path}: {size} non-blank lines exceeds new-file {cls} "
                    f"fail limit {fail} (add a baseline or split by ownership)")
            elif size > warn:
                warnings.append(
                    f"{path}: {size} non-blank lines exceeds new-file {cls} "
                    f"warn limit {warn}")

    rows.sort(reverse=True)
    print("largest tracked files (size, budget):")
    for size, path, budget in rows[:15]:
        print(f"  {size:7d}  {path}  [{budget}]")
    for w in warnings:
        print(f"WARN {w}")
    for f in failures:
        print(f"FAIL {f}")
    print(f"checked {len(rows)} files, "
          f"{len(warnings)} warnings, {len(failures)} failures")
    return 1 if failures else 0


def regen() -> None:
    manifest = load_manifest()
    exclusions: dict = manifest.get("exclusions", {})
    limits: dict = manifest.get("limits", LIMITS)
    baselines: dict = dict(manifest.get("baselines", {}))
    for path in tracked_sources():
        if is_excluded(path, exclusions) or path in baselines:
            continue
        cls = classify(path)
        warn, _ = limits[cls]
        size = count_lines(ROOT / path)
        if size > warn:
            baselines[path] = {"max": size, "class": cls,
                               "reason": "pre-existing file over new-file "
                                         "warn limit at ratchet introduction"}
    manifest["baselines"] = dict(sorted(baselines.items()))
    print(json.dumps(manifest, indent=2))


def main(argv: list[str]) -> int:
    if not MANIFEST.exists():
        print(f"missing manifest: {MANIFEST}")
        return 2
    if "--regen" in argv:
        regen()
        return 0
    return check(load_manifest())


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
