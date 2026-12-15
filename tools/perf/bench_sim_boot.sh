#!/bin/bash
set -euo pipefail
# From repository root, via tools/safe_run.sh --kind run. Supply a task directory.
out="${1:?choose a fresh scratch directory}"
mkdir -p "$out"
for path in "$out"/boot-{0..5}.{log,pgm,time,d3sim} "$out/boot-identity"; do
    if [[ -e "$path" || -L "$path" ]]; then echo "Existing benchmark output $path" >&2; exit 1; fi
done
name=boot
binary=build/dct3_boot_trace
flash="firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"
eeprom="firmware/3310/NHM-5/nvram/3310-netmonitor-off-nvram.bin"
sha256sum "$binary" "$flash" "$eeprom"
size "$binary"
# Discard boot 0. Its host identity cache may still need to be initialised.
for i in {0..5}; do
    p="$out/$name-$i"
    /usr/bin/time -f "real=%e user=%U rss=%M" -o "$p.time" tools/cap.sh -m 12 "$p.log" -- \
        env -i PATH=/usr/bin:/bin HOME="$HOME" LANG=C.UTF-8 GUI=0 HLE_COLD_BOOT=1 MDILOG=1 SIMLOG=1 GSM_LIVE_PEER=0 \
            DSP54_RFMODEL=1 DSP54_RF_BTS=1 GSM_BTS_CIPHER=A5/0 BTS_ARFCN=1 \
            EEPROM="$eeprom" LCDOUT="$p.pgm" ROM6_MANIFEST="$out/$name-identity" SIM_OUT="$p.d3sim" \
            "$binary" "$flash" 72000000 || { tail -n 8 "$p.log"; exit 1; }
    cat "$p.time"
    python3 tests/check_sim_boot.py "$p.log"
    if ((i)); then cmp "$out/boot-0.d3sim" "$p.d3sim"; fi
    sha256sum "$p.pgm" "$p.d3sim"
    grep -c '\[sim\] APDU' "$p.log"
    grep -iE 'REG-RESULT final|pcmsink' "$p.log" | cut -c1-184 | tail -5
done
python3 - "$out"/boot-{1..5}.time <<'PY'
from pathlib import Path
from statistics import median
import sys

times = [dict(pair.split('=') for pair in Path(path).read_text().split()) for path in sys.argv[1:]]
wall, user, rss = (median(float(row[key]) for row in times) for key in ('real', 'user', 'rss'))
print(f'Medians of {len(times)} boots, {wall:.2f} s wall, {user:.2f} s CPU, '
      f'{rss:.0f} KiB peak RSS, {72 / wall:.3f} Msteps/s')
PY
