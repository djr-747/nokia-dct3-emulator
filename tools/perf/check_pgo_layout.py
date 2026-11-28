#!/usr/bin/env python3
"""Read-only sanity checks for the mirrored native PGO object/profile layout.

The check intentionally does not require every translation unit to have a gcda: a
short or scenario-specific training run may not execute all code.  It does ensure
that object paths are mirrored (so duplicate source basenames cannot collide) and
that any profiles emitted by GCC have unique relative paths.

It additionally requires profiles for the hot objects the throughput gates
depend on (DSP/CPU cores, per-frame radio, call coordinator). GUI builds
use stable relative auxiliary names, including for static-function IDs.
The legacy trace graph still uses absolute object paths.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys

from profile_bundle import HOT_OBJECTS, consumed_profile


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--obj-root", type=Path, required=True)
    parser.add_argument("--profile-root", type=Path, required=True)
    parser.add_argument("--identity", choices=("absolute", "canonical"), default="absolute")
    args = parser.parse_args()

    objects = sorted(args.obj_root.rglob("*.o")) if args.obj_root.is_dir() else []
    profiles = sorted(args.profile_root.rglob("*.gcda")) if args.profile_root.is_dir() else []

    if not objects:
        print(f"[pgo-check] no objects under {args.obj_root}; build pgo-*-gen first", file=sys.stderr)
        return 2

    # A mirrored graph must retain a directory component for every object.  Flat
    # object names are precisely the collision pattern this workflow avoids.
    flat = [obj for obj in objects if obj.parent == args.obj_root]
    if flat:
        print("[pgo-check] flat object paths would collide:", file=sys.stderr)
        for obj in flat:
            print(f"  {obj}", file=sys.stderr)
        return 1

    rel_profiles = [profile.relative_to(args.profile_root) for profile in profiles]
    if len(rel_profiles) != len(set(rel_profiles)):
        print("[pgo-check] duplicate profile paths detected", file=sys.stderr)
        return 1

    duplicate_object_names = {}
    for obj in objects:
        duplicate_object_names.setdefault(obj.name, []).append(obj)
    duplicate_names = {name: paths for name, paths in duplicate_object_names.items() if len(paths) > 1}

    hot_objects = HOT_OBJECTS
    missing = []
    for rel in hot_objects:
        if not (args.obj_root / rel).is_file():
            missing.append(f"{rel} (no such object)")
            continue
        if args.identity == "canonical":
            expect = consumed_profile(args.obj_root, args.profile_root, rel)
        else:
            expect = (args.profile_root / Path(
                os.path.abspath(args.obj_root / rel)).relative_to("/")).with_suffix(".gcda")
        if not expect.is_file():
            missing.append(f"{rel} (no profile at {expect})")
    if missing:
        print("[pgo-check] required hot objects lack consumed profiles:", file=sys.stderr)
        for entry in missing:
            print(f"  {entry}", file=sys.stderr)
        return 1

    print(f"[pgo-check] objects={len(objects)} profiles={len(profiles)} "
          f"hot={len(hot_objects) - len(missing)}/{len(hot_objects)}")
    if duplicate_names:
        print("[pgo-check] duplicate object basenames remain mirrored:")
        for name, paths in sorted(duplicate_names.items()):
            print(f"  {name}: {len(paths)} paths")
    print("[pgo-check] PASS: mirrored objects and unique profile paths")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
