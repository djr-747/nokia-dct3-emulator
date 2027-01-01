#!/usr/bin/env bash
# Stock 5.13 A, both ROM4 backends. Run under tools/safe_run.sh after make 6090-trace.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-lights.XXXXXXXX")
echo "Lighting captures in $tmp"
boot() {
    local t="$tmp/$1" setting=$2 lights=$3
    shift 3
    tools/cap.sh -m 12 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        SIM_OUT="$t.sim" GSM_LINK=0 MDILOG=1 ./run 6090 boot 140000000 \
        "LCDOUT=$t.pgm" "EE5110SAVE=$t.bin" "$@"
    grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 ' "$t.log"
    grep -q '^\[rte2hj-lcd\] .*rejected=0 ' "$t.log"
    grep -Fx "[rte2hj-light] $lights" "$t.log"
    # The adjacent handset-first and radio-second settings must survive.
    test "$(od -An -tx1 -j 838 -N 3 "$t.bin" | tr -d ' \n')" = "$setting"0100
}

# Menu 4-2-5-2. Take the resulting chip from HLE v2 to the real DSP.
boot custom 01 'dimmer=50 ead=478 lcd=52 keys=52' HLE_COLD_BOOT=1 \
    KEYSEQ=dimmer-50@1 'REPLAY=[{"key":"menu","step":227000000,"hold":1300000},{"key":"4","step":235200000,"hold":1300000},{"key":"2","step":243400000,"hold":1300000},{"key":"5","step":251600000,"hold":1300000},{"key":"2","step":259800000,"hold":1300000}]'
# 5.13 A smooths changes and stops sending updates within a dead band.
# Check the final commands of this sweep, independent of the input duty.
boot reload 01 'dimmer=100 ead=0 lcd=97 keys=97' EE5110="$tmp/custom.bin" \
    'KEYSEQ=dimmer-50@1;dimmer-100@192000000'
# Menu 4-2-5-3 overrides even a bright dashboard.
boot off 02 'dimmer=83 ead=162 lcd=0 keys=0' HLE_COLD_BOOT=1 \
    KEYSEQ=dimmer-83@1 'REPLAY=[{"key":"menu","step":227000000,"hold":1300000},{"key":"4","step":235200000,"hold":1300000},{"key":"2","step":243400000,"hold":1300000},{"key":"5","step":251600000,"hold":1300000},{"key":"3","step":259800000,"hold":1300000}]'
