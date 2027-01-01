#!/usr/bin/env bash
# NME-3 5.13 A, radio to handset while registered. Use tools/safe_run.sh.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-handset-priority.XXXXXXXX")
echo "Reader change captures in $tmp"
chip=firmware/6090/NME-3/nvram/nme-3-v513-canonical-radio.bin
[[ $(od -An -tx1 -j839 -N2 "$chip" | tr -d ' \n') == 0001 ]]
keys='REPLAY=[{"key":"menu","step":285000000,"hold":1300000},{"key":"4","step":295100000,"hold":1300000},{"key":"2","step":305200000,"hold":1300000},{"key":"7","step":315300000,"hold":1300000},{"key":"2","step":325400000,"hold":1300000}]'
run_case() {
    local t="$tmp/$1" results=$2
    shift 2
    tools/cap.sh -m 24 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        SIM_OUT="$t.radio" HS_SIM_OUT="$t.handset" MDILOG=1 GSM_LINK=0 \
        ./run 6090 boot 218000000 EE5110SAVE="$t.bin" LCDOUT="$t.pgm" "$@"
    [[ $(grep -c '^REG-BTS stage=COMPLETE ' "$t.log") -eq $results ]]
    grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 .*bts=9 handset_stable=1 ' "$t.log"
    grep -q '^\[rte2hj-cell\] reader=handset home=05F510 cell=05F510$' "$t.log"
    grep -Eq '^\[rte2hj-sim\] present=1 announced=1 apdus=[1-9][0-9]{2,} errors=0 .*radio_present=1 radio_apdus=[1-9][0-9]{2,}$' "$t.log"
    grep -q '^\[rte2hj-input\] reports=11 queued=0 held=00000 overflow=0 ' "$t.log"
    [[ $(od -An -tx1 -j839 -N2 "$t.bin" | tr -d ' \n') == 0100 ]]
    [[ -s $t.pgm && -s $t.radio && -s $t.handset && $(wc -c < "$t.bin") -eq 8192 ]]
    grep '^\[rte2hj-sim\]' "$t.log"
}
boot=(EE5110="$chip" HS_SIM_PROFILE=telstra "$keys")
run_case event 2 HLE_COLD_BOOT=1 "${boot[@]}"
# At 120M the old card has stopped using the radio and T3101 is running.
run_case c54x 2 "${boot[@]}" SNAPSHOT_OUT="$tmp/grant.snap" SNAPSHOT_AT=120000000 SNAPSHOT_CONT=1
run_case resume 1 SNAPSHOT_IN="$tmp/grant.snap"
grep -q '^\[dspb\] DSP backend = C54x' "$tmp/c54x.log"
grep -q '^\[dspb\] DSP backend = event-driven cold loader' "$tmp/event.log"
grep -q 'SNAPSHOT IN .* @120000000 restored' "$tmp/resume.log"
for part in pgm radio handset bin; do cmp "$tmp/c54x.$part" "$tmp/resume.$part"; done
cmp "$tmp/c54x.pgm" "$tmp/event.pgm"
echo "6090 live handset priority and saved grant replay passed."
