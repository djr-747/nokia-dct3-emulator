#!/usr/bin/env bash
# Stock NME-3 5.13 A. Run via tools/safe_run.sh after make 6090-trace.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-reader-restart.XXXXXXXX")
echo "Handset restart captures in $tmp"
chip=firmware/6090/NME-3/nvram/nme-3-v513-canonical.bin
[[ $(od -An -tx1 -j839 -N2 "$chip" | tr -d ' \n') == 0100 ]]
keys='REPLAY=[{"key":"menu","step":286000000,"hold":1300000},{"key":"4","step":296100000,"hold":1300000},{"key":"2","step":306200000,"hold":1300000},{"key":"7","step":316300000,"hold":1300000},{"key":"1","step":326400000,"hold":1300000}]'
change() {
    local t="$tmp/$1" budget=$2 reader=$3 profile=$4
    shift 4
    tools/cap.sh -m 32 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        SIM_OUT="$t.radio" HS_SIM_OUT="$t.handset" GSM_LINK=0 MDILOG=1 \
        ./run 6090 boot "$budget" EE5110="$chip" EE5110SAVE="$t.bin" LCDOUT="$t.pgm" \
        HS_SIM_PROFILE="$profile" "$keys" "$@"
    # The aggregate verdict records the requested software reset. Check
    # both sides of it and require the second location update to finish.
    awk '
        /^REG-BTS stage=COMPLETE / { if (resets) after++; else before++ }
        /^\[reset\] CATCH reason=33 / { resets++ }
        END { exit !(before && resets == 1 && after) }
    ' "$t.log"
    grep -q '^REG-RESULT final .*reset_count=1 reset_reason=33 .*bts=9 handset_stable=1 .*early_stop=0 pm_severity=0$' "$t.log"
    grep -q '^\[rte2hj\] attached=1 configured=1 .*bad=0 .*dropped=0$' "$t.log"
    grep -q "^\[rte2hj-cell\] reader=$reader " "$t.log"
    if [[ $reader == radio ]]; then
        grep -Eq '^\[rte2hj-sim\] present=1 announced=1 apdus=0 errors=0 .*radio_present=1 radio_apdus=[1-9][0-9]{2,}$' "$t.log"
    else
        grep -Eq '^\[rte2hj-sim\] present=1 announced=1 apdus=[1-9][0-9]{2,} errors=0 .*radio_present=0 radio_apdus=0$' "$t.log"
    fi
    [[ -s $t.pgm && -s $t.handset && -s $t.radio && $(wc -c < "$t.bin") -eq 8192 ]]
    [[ $(od -An -tx1 -j839 -N2 "$t.bin" | tr -d ' \n') == 0001 ]]
    grep '^\[rte2hj-sim\]' "$t.log"
}
# The restart replaces the volatile radio and starts a new clock. A local
# snapshot in that interval must still carry both cards and a bound peer.
restart() {
    local name=$1 t="$tmp/$1" r="$tmp/$1-resumed"
    shift
    change "$name" 222000000 radio telstra "$@" \
        SNAPSHOT_OUT="$t.snap" SNAPSHOT_AT=144000000 SNAPSHOT_CONT=1
    tools/cap.sh -m 12 "$r.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        SIM_OUT="$r.radio" HS_SIM_OUT="$r.handset" GSM_LINK=0 MDILOG=1 \
        ./run 6090 boot 222000000 EE5110="$chip" EE5110SAVE="$r.bin" LCDOUT="$r.pgm" \
        SNAPSHOT_IN="$t.snap" "$keys" "$@"
    grep -q 'SNAPSHOT IN .* @144000000 restored' "$r.log"
    grep -q '^REG-RESULT final .*bts=9 handset_stable=1 .*early_stop=0 pm_severity=0$' "$r.log"
    grep -q '^\[rte2hj-cell\] reader=radio ' "$r.log"
    for part in bin pgm radio handset; do cmp "$t.$part" "$r.$part"; done
}
restart event HLE_COLD_BOOT=1
restart c54x COSIM=1
change fallback 246000000 handset telstra HLE_COLD_BOOT=1 SIMABSENT=1
change roam 256000000 radio optus HLE_COLD_BOOT=1
grep -q '^\[rte2hj-cell\] reader=radio home=05F510 cell=05F520$' "$tmp/roam.log"
grep -q '^\[dspb\] DSP backend = C54x' "$tmp/c54x.log"
grep -q '^\[dspb\] DSP backend = event-driven cold loader' "$tmp/event.log"
cmp "$tmp/event.pgm" "$tmp/c54x.pgm"
echo "6090 radio-first switch, handset restart and fallback passed."
