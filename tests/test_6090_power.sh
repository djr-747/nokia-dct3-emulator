#!/usr/bin/env bash
# Stock 6090 NME-3 5.13 A. Run with tools/safe_run.sh after make 6090-trace.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-power.XXXXXXXX")
echo "Vehicle power captures in $tmp"
for mode in event c54x; do
    t="$tmp/$mode"
    if [[ $mode == c54x ]]; then
        opts=(HS_SIM_PROFILE=telstra HS_SIM_OUT="$t.hs")
    else
        opts=(HLE_COLD_BOOT=1)
    fi
    tools/cap.sh -m 16 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        SIM_OUT="$t.sim" GSM_LINK=0 MDILOG=1 CCLOG=1 WRWATCH=0x20022 WRWATCH_MAX=512 \
        ./run 6090 boot 193000000 "EE5110SAVE=$t.bin" \
        'KEYSEQ=pwr@269000000:6000000' "${opts[@]}"
    # Registration, physical key, POWERDOWN high (MCUGenOut2), then
    # WDReg=0 cuts the supply. The logged left byte is INT_CTRL.
    awk '/^REG-RESULT verdict=REGISTERED / {s=1}
         /^\[keyseq\] PRESS PWR / && s==1 {s=2}
         /^\[wrw\] WR \[20022\] ..->.[4567CDEF] / && s==2 {s=3}
         /^\[cclog\] WR +reg05 = 00 / && s==3 {s=4}
         /^=== stopped: POWER-OFF \(clean shutdown, WDT=0\)/ && s==4 {s=5}
         END {exit s!=5}' "$t.log"
    grep -qx '\[gm8b-outputs\] antenna=off stereo_mute=off' "$t.log"
    grep -q '^REG-RESULT final .*reset_count=0 ' "$t.log"
    grep -q '^\[rte2hj-light\] .* lcd=0 keys=0$' "$t.log"
    test "$(wc -c < "$t.bin")" -eq 8192
    echo "$mode completed a clean shutdown and saved D601."
done
