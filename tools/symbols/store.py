"""Symbol-store location resolver — build tag -> firmware/<model>/.../symbols/.

The symbol store lives with the firmware it describes (firmware/<model>/<type>/
symbols/<build>.*.yaml + <build>.symbols.txt), relocated 2026-10-23 from
tools/symbols/. Every symbol tool imports this instead of resolving HERE.

Build tag -> model: the digits-and-optional-i prefix before the first '-'
("3310-v579" -> "3310", "5110i-v553" -> "5110i", "3310-v639" -> "3310" — the
custom v6.39 symbols shard under the base model). Within the model dir the
type subdir varies (NHM-5, NSE-1, ...); prefer the symbols/ dir that already
holds this build's files, else the first one sorted.
"""

from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent


def model_of(build: str) -> str:
    return build.split("-")[0]


def store_dir(build: str) -> Path:
    """Return the symbols/ dir holding <build>.* (raises SystemExit if none)."""
    model = model_of(build)
    base = REPO / "firmware" / model
    cands = sorted(p for p in base.glob("*/symbols") if p.is_dir())
    for c in cands:
        if list(c.glob(f"{build}.*")):
            return c
    if cands:
        return cands[0]
    raise SystemExit(f"no symbols dir for build {build!r} under firmware/{model}/")


def builds() -> list:
    """All build tags that have a store (nokix or overlay YAML anywhere)."""
    tags = set()
    for p in (REPO / "firmware").glob("*/*/symbols/*.nokix.yaml"):
        tags.add(p.name.replace(".nokix.yaml", ""))
    for p in (REPO / "firmware").glob("*/*/symbols/*.overlay.yaml"):
        tags.add(p.name.replace(".overlay.yaml", ""))
    return sorted(tags)
