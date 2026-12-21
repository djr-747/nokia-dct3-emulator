#!/usr/bin/env bash
# check_snapshot_roundtrip.sh — snapshot save/resume equivalence oracle (Phase 4).
#
# Resuming from a machine snapshot must reproduce the LCD hash and the
# entire portable SIM image of the uninterrupted run. The machine image
# carries RAM, ARM, MAD2, RF, DSP and the full card session. Reject any
# version-downgraded image before loading its machine state.
# The oracle exercises 5110 NSE-1 v5.30 C54x co-simulation.
# tests/test_hle_v2_checkpoint_replay.py covers HLE v2 independently.
#
# Usage: tools/check_snapshot_roundtrip.sh [fw] [save_at] [budget]
# With the defaults the oracle covers two resume points: early boot
# (1M -> 2M, fast) and CCCH-active registration traffic with a mounted
# SIM card (16M -> 20M, slower). Pass explicit args for a single point.

set -uo pipefail
cd "$(dirname "$0")/.."

FW="${1:-firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls}"
if [ $# -ge 3 ]; then POINTS="$2 $3"; else POINTS="1000000 2000000 16000000 20000000"; fi
# Scratch honors TMPDIR, else repo tmp/ (never bare /tmp): the surrounding
# tmpfs is quota-capped and flakes ~18 MB snapshot saves with EDQUOT. The
# oracle (save/resume hash comparisons below) is unchanged — only the
# scratch location moves.
mkdir -p "${TMPDIR:-tmp}"
OUTDIR="$(mktemp -d "${TMPDIR:-tmp}/dct3_snap_check.XXXXXX")"
trap 'rm -rf "$OUTDIR"' EXIT

if [ ! -f "$FW" ]; then echo "SNAP-CHECK: HARNESS ERROR — missing firmware: $FW"; exit 2; fi
if [ ! -x build/dct3_boot_trace ]; then echo "SNAP-CHECK: HARNESS ERROR — build/dct3_boot_trace missing"; exit 2; fi

export DSP54_COSIM=1

roundtrip() { # at budget tag
    local at="$1" budget="$2" tag="$3"
    local dir="$OUTDIR/$tag"; mkdir -p "$dir"
    env SNAPSHOT_OUT="$dir/snap.bin" SNAPSHOT_AT="$at" \
        ./build/dct3_boot_trace "$FW" "$at" > "$dir/save.log" 2>&1 || {
        echo "SNAP-CHECK: FAIL [$tag] — save run failed:"; tail -3 "$dir/save.log"; return 1; }
    grep -q "SNAPSHOT OUT $dir/snap.bin" "$dir/save.log" || {
        echo "SNAP-CHECK: FAIL [$tag] — no SNAPSHOT OUT verdict:"; tail -3 "$dir/save.log"; return 1; }

    env SIM_OUT="$dir/a.d3sim" ./build/dct3_boot_trace "$FW" "$budget" > "$dir/runA.log" 2>&1 || {
        echo "SNAP-CHECK: FAIL [$tag] — uninterrupted run failed:"; tail -3 "$dir/runA.log"; return 1; }
    md5sum build/lcd.pgm | awk '{print $1}' > "$dir/hashA"

    env SNAPSHOT_IN="$dir/snap.bin" SIM_OUT="$dir/b.d3sim" \
        ./build/dct3_boot_trace "$FW" "$budget" > "$dir/runB.log" 2>&1 || {
        echo "SNAP-CHECK: FAIL [$tag] — resume run failed:"; tail -3 "$dir/runB.log"; return 1; }
    grep -q "SNAPSHOT IN $dir/snap.bin" "$dir/runB.log" || {
        echo "SNAP-CHECK: FAIL [$tag] — no SNAPSHOT IN verdict:"; tail -3 "$dir/runB.log"; return 1; }
    md5sum build/lcd.pgm | awk '{print $1}' > "$dir/hashB"

    if ! [ -s "$dir/a.d3sim" ] || ! cmp -s "$dir/a.d3sim" "$dir/b.d3sim"; then
        echo "SNAP-CHECK: FAIL [$tag] — saved SIM differs or was missing"
        return 1
    fi
    if cmp -s "$dir/hashA" "$dir/hashB"; then
        echo "SNAP-CHECK: PASS [$tag] (save@$at resume->$budget lcd $(cat "$dir/hashA"))"
        return 0
    fi
    echo "SNAP-CHECK: FAIL [$tag] — lcd drift: uninterrupted $(cat "$dir/hashA") vs resumed $(cat "$dir/hashB")"
    return 1
}

set -- $POINTS
while [ $# -ge 2 ]; do
    tag="p$1"
    roundtrip "$1" "$2" "$tag" || exit 1
    shift 2
done

# Fail-closed probe: downgrade a saved image to a historical version and
# require the resume to fail (nonzero exit, no SNAPSHOT IN verdict).
SNAP="$(ls "$OUTDIR"/*/snap.bin 2>/dev/null | head -1)"
if [ -z "$SNAP" ]; then echo "SNAP-CHECK: FAIL — no snapshot to corrupt"; exit 1; fi
cp "$SNAP" "$OUTDIR/corrupt.bin"
printf '\x03' | dd of="$OUTDIR/corrupt.bin" bs=1 seek=8 conv=notrunc status=none 2>/dev/null || {
    echo "SNAP-CHECK: FAIL — image corrupt step failed"; exit 1; }
if env SNAPSHOT_IN="$OUTDIR/corrupt.bin" \
    ./build/dct3_boot_trace "$FW" 2000000 > "$OUTDIR/corrupt.log" 2>&1; then
    echo "SNAP-CHECK: FAIL [reject] — version-downgraded snapshot loaded:"
    tail -3 "$OUTDIR/corrupt.log"; exit 1
fi
if grep -q "SNAPSHOT IN " "$OUTDIR/corrupt.log"; then
    echo "SNAP-CHECK: FAIL [reject] — corrupted snapshot reported IN:"; exit 1
fi
echo "SNAP-CHECK: PASS [reject] (historical version refused)"
echo "SNAP-CHECK: ALL POINTS PASS"
