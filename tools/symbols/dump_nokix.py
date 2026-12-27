#!/usr/bin/env python3
"""
Dump every NokiX locator name against a firmware → canonical symbols YAML.

Walks the LOCATE_*.rx files in `ref/NokiX-scripts/.../macros/` for every
`if func="NAME"` it can find (~500 names on the current 3310 macro set), runs
`tools/nokix/nokix locate_one.nrx NAME` on each, and emits a YAML file:

    firmware:
      id: 3bdfac2d
      file: flash/My 3310 NR1 v5.79.fls
      version: v5.79
      model: 3310
    addresses:
      DIALOG_OPEN:      { addr: 0x0028D278, source: nokix-locate }
      NETMONITOR_STATUS:{ addr: 0x0011FE07, source: nokix-locate }
      ...
    unresolved:        # names NokiX knows about but doesn't find in this fw
      - PHONE_MODEL    # (returns text, not addr — wrong kind for this lookup)
      - ...

This is the *generated* half of the symbol store. A sibling `<model>-<ver>.overlay.yaml`
holds hand-curated entries NokiX doesn't know about (msg IDs, RAM addresses we've RE'd
ourselves, fns like task_4_dispatcher that don't have a LOCATE macro).

Usage:
    tools/symbols/dump_nokix.py <firmware.fls> [--model MODEL]
        [--out firmware/<model>/.../symbols/<model>-<ver>.nokix.yaml]
        [--names PATH]          # override the auto-derived name list
        [--workers N]           # parallel nokix processes (default 8)
        [--limit N]             # only the first N names — useful for smoke tests

Runs ~500 nokix processes (~17 ms each ≈ 9 s wall-clock with -j 8).
"""

import argparse
import concurrent.futures
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mcu_id import TYPE_MODEL, fw_build_id, read_mcu_id  # noqa: E402

REPO     = Path(__file__).resolve().parent.parent.parent
NOKIX    = REPO / "tools" / "nokix" / "nokix"
LOC_ONE  = REPO / "tools" / "nokix" / "locate_one.nrx"
MACROS   = REPO / "ref" / "NokiX-scripts" / "NokiX" / "scripts" / "scripts" / "macros"

LOCATE_FILES = [
    "LOCATE_BUILTIN.rx", "LOCATE_OWN.rx", "LOCATE_SPECIAL.rx",
    "LOCATE_DATA.rx", "LOCATE_AUTO.rx",
    # LOCATE_MATH.rx and LOCATE_OBSOLETE.rx omitted on purpose:
    # MATH locators *unconditionally* `create` a Thumb blob in free flash
    # (NokiX uses them to inject math fns into firmware that lacks them) — every
    # call returns the free-pool base, not a real address. OBSOLETE is legacy
    # aliasing that returns through other locators. Neither helps symbol discovery.
]

# Names whose LOCATE handler returns text or has side effects we don't want.
# Skip these wholesale rather than firing nokix at them.
TEXT_OR_META = {
    "PHONE_MODEL", "FIRMWARE_TYPE", "FIRMWARE_VERSION", "FIRMWARE_DATE",
    "FIRMWARE_ID",
}

# Default free-flash pool base for 3310 v5.79 (auto-detected by nokix as the
# longest 0xFF run; ~240 KB at this address). Any locate() that returns an
# address from this base through the end of the image is a `create`-allocated
# stub, NOT a real firmware symbol — filter it out. Other builds may have a
# different pool base; the wrapper's -v flag is the fastest way to discover it
# for a new fw (look for "[nokix] create-pool: …").
DEFAULT_FREE_POOL = 0x00393EC0


def harvest_names(extra_files=()):
    """Grep `if func="NAME"` from every LOCATE_*.rx macro."""
    names = set()
    pat = re.compile(r'^\s*if\s+func\s*=\s*"([^"]+)"', re.MULTILINE)
    for rel in list(LOCATE_FILES) + list(extra_files):
        path = MACROS / rel
        if not path.exists():
            print(f"  [warn] {rel} not found at {path}", file=sys.stderr)
            continue
        for m in pat.finditer(path.read_text()):
            names.add(m.group(1))
    return sorted(names - TEXT_OR_META)


def run_one(fw, model, name, free_pool, flash_end, timeout=10):
    """Spawn nokix for a single locator. Returns (name, addr_int, reason).

    Suppresses the patched-flash write by redirecting `-o` to /dev/null — some
    locators (and any `create` side effects) would otherwise write a 2 MB
    .patched.fls per invocation.
    """
    env = os.environ.copy()
    env["REGINA_MACROS"] = str(MACROS)
    try:
        r = subprocess.run(
            [str(NOKIX), "-m", model, "-o", "/dev/null", str(fw), str(LOC_ONE), name],
            env=env, capture_output=True, text=True, timeout=timeout,
        )
    except subprocess.TimeoutExpired:
        return name, None, "timeout"
    if r.returncode != 0:
        return name, None, "fail"
    # Parse the one expected line: NAME=DEC
    for line in r.stdout.splitlines():
        if "=" not in line:
            continue
        k, _, v = line.partition("=")
        if k.strip() != name:
            continue
        try:
            addr = int(v.strip())
        except ValueError:
            return name, None, "parse"
        if free_pool <= addr < flash_end:
            return name, None, "stub-allocated"
        # A mismatched data locator can return a literal mask/sentinel.
        # Neither is an address in a supported DCT3 model's symbol map.
        if addr in (0x7FFFFFFF, 0xFFFFFFFF) or addr < 0:
            return name, None, "not-address"
        return name, addr, None
    return name, None, "nooutput"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("firmware", help="Path to .fls image")
    ap.add_argument("--model", help="override the model inferred from the MCU product type")
    ap.add_argument("--out", help="Output YAML path (default: firmware/<model>/.../symbols/<model>-<ver>.nokix.yaml)")
    ap.add_argument("--names", help="File with one name per line (override the LOCATE_*.rx harvest)")
    ap.add_argument("--workers", "-j", type=int, default=8)
    ap.add_argument("--limit", type=int, default=0, help="Process only the first N names")
    ap.add_argument("--free-pool", type=lambda s: int(s, 0), default=DEFAULT_FREE_POOL,
                    help=f"Free-flash pool base (any locate() returning this is a stub; default 0x{DEFAULT_FREE_POOL:08X})")
    args = ap.parse_args()

    if not NOKIX.exists():
        sys.exit(f"nokix binary missing — build via tools/nokix/Makefile first ({NOKIX})")
    if not LOC_ONE.exists():
        sys.exit(f"locate_one.nrx missing — expected at {LOC_ONE}")

    fw = Path(args.firmware).resolve()
    if not fw.exists():
        sys.exit(f"firmware not found: {fw}")

    fw_bytes = fw.read_bytes()
    mcu = read_mcu_id(fw_bytes)
    if not mcu:
        sys.exit("No valid MCU directory or version record in this image")
    if not args.model:
        args.model = TYPE_MODEL.get(mcu.type)
        if not args.model:
            sys.exit(f"Unknown MCU product {mcu.type}, specify --model")
    fw_id = f"{fw_build_id(fw_bytes):08x}"

    if args.names:
        names = [ln.strip() for ln in Path(args.names).read_text().splitlines() if ln.strip() and not ln.startswith("#")]
    else:
        names = harvest_names()
    if args.limit:
        names = names[: args.limit]

    print(f"[dump_nokix] fw={fw.name} id={fw_id} model={args.model} names={len(names)} workers={args.workers}", file=sys.stderr)

    results = {}
    skipped = {}    # name -> reason
    t0 = time.time()
    # DCT3 MCU flash is mapped at 0x200000. NokiX's create pool is a trailing
    # free-flash range, so locators may return offsets beyond its first byte
    # after creating dependency stubs. Filter that whole range, not only the
    # exact base address.
    flash_end = 0x00200000 + len(fw_bytes)
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
        futures = [pool.submit(run_one, fw, args.model, n, args.free_pool, flash_end) for n in names]
        for i, f in enumerate(concurrent.futures.as_completed(futures), 1):
            name, addr, reason = f.result()
            if addr is not None:
                results[name] = addr
            else:
                skipped[name] = reason
            if i % 50 == 0:
                elapsed = time.time() - t0
                print(f"  [dump_nokix] {i}/{len(names)} done  ok={len(results)}  skip={len(skipped)}  {elapsed:.1f}s", file=sys.stderr)

    elapsed = time.time() - t0
    print(f"[dump_nokix] total: ok={len(results)}  skip={len(skipped)}  in {elapsed:.1f}s", file=sys.stderr)

    fw_str, fw_type = mcu.version.zfill(5), mcu.type

    out = args.out
    if not out:
        # Drop the leading zero so "05.79" -> "v579" (matches our doc conventions).
        ver_tag = f"v{fw_str.replace('.', '').lstrip('0')}" if fw_str else fw_id[:6]
        from store import store_dir
        out = store_dir(f"{args.model}-{ver_tag}") / f"{args.model}-{ver_tag}.nokix.yaml"
    out = Path(out)

    # Hand-roll YAML (no PyYAML dependency).
    lines = [
        "# Generated by tools/symbols/dump_nokix.py — DO NOT EDIT by hand.",
        "# Re-run the script to refresh. Hand-curated symbols go in the sibling overlay.yaml.",
        "firmware:",
        f"  id: {fw_id}",
        f"  file: {fw.relative_to(REPO) if fw.is_relative_to(REPO) else fw}",
        f"  model: {args.model}",
    ]
    if fw_str:
        lines.append(f"  version: {fw_str}")
    if fw_type:
        lines.append(f"  type: {fw_type}")
    lines.append("addresses:")
    for name in sorted(results):
        addr = results[name]
        # NokiX returns RAM addresses for some objects (e.g. NETMONITOR_STATUS).
        # We don't try to classify here — every entry is "what locate() returned".
        lines.append(f"  {name}: {{ addr: 0x{addr:08X}, source: nokix-locate }}")
    if skipped:
        lines.append("unresolved:")
        # Group by reason so we can spot patterns (most will be 'fail' = locator unknown for this build)
        reasons = {}
        for n, r in skipped.items():
            reasons.setdefault(r, []).append(n)
        for r, ns in sorted(reasons.items()):
            lines.append(f"  # {r} ({len(ns)})")
            for n in sorted(ns):
                lines.append(f"  - {n}")

    out.write_text("\n".join(lines) + "\n")
    print(f"[dump_nokix] wrote {out}", file=sys.stderr)


if __name__ == "__main__":
    main()
