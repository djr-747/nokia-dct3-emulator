#!/usr/bin/env bash
# Stock NME-3 5.13 A. Run via tools/safe_run.sh after make 6090-trace.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-subscriber.XXXXXXXX")
echo "Handset paging captures in $tmp"
notice=33d29c8733ccdd211e4750b6fa87d0d11be868c649a6fa10ed605ddd8f09c97d
keys='REPLAY=[{"key":"menu","step":286000000,"hold":1300000},{"key":"4","step":296100000,"hold":1300000},{"key":"2","step":306200000,"hold":1300000},{"key":"7","step":316300000,"hold":1300000},{"key":"2","step":326400000,"hold":1300000}]'
chip=firmware/6090/NME-3/nvram/nme-3-v513-canonical-radio.bin
boot=(SIM_PROFILE=telstra HS_SIM_PROFILE=optus)

run_case() {
    local t="$tmp/$1" steps=$2 when=$3
    shift 3
    printf '%s mt-sms +61412345678 Test after changing reader\n' "$when" > "$t.script"
    tools/cap.sh -m 32 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        GSM_LINK=0 GSM_LIVE_PEER=1 GSM_LIVE_PEER_SCRIPT="$t.script" MDILOG=1 \
        SIM_OUT="$t.radio" HS_SIM_OUT="$t.handset" \
        ./run 6090 boot "$steps" EE5110="$chip" EE5110SAVE="$t.bin" LCDOUT="$t.pgm" "$keys" "$@"
}

delivered() {
    local t="$tmp/$1"
    grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 .*handset_stable=1 .*early_stop=0 pm_severity=0$' "$t.log"
    grep -q '^\[rte2hj-cell\] reader=handset home=05F520 ' "$t.log"
    awk '
        /^\[rf\] PAGE-TRACE QUEUE / { pages++; if (!/ imsi=505020000000002 /) bad++ }
        /^\[gsm-live-script\] peer / && /state=ready reason=none / && /mt_sms_state=26 / { done++ }
        END { exit !(pages && !bad && done == 1) }
    ' "$t.log"
    echo "$notice  $t.pgm" | sha256sum --check -
}
run_case event 344000000 610000000 HLE_COLD_BOOT=1 "${boot[@]}" \
    SNAPSHOT_OUT="$tmp/selected.snap" SNAPSHOT_AT=184000000 SNAPSHOT_CONT=1
[[ $(grep -c '^REG-BTS stage=COMPLETE ' "$tmp/event.log") -eq 2 ]]
delivered event
run_case resume 344000000 610000000 HLE_COLD_BOOT=1 SNAPSHOT_IN="$tmp/selected.snap"
grep -q 'SNAPSHOT IN .* @184000000 restored' "$tmp/resume.log"
delivered resume
for part in bin pgm radio handset; do cmp "$tmp/event.$part" "$tmp/resume.$part"; done

# The peer can match the selected card saved in the image. A conflicting
# host override must still reject the snapshot before changing the machine.
if run_case mismatch 344000000 610000000 HLE_COLD_BOOT=1 \
        SNAPSHOT_IN="$tmp/selected.snap" GSM_LIVE_PEER_IMSI=505010000000001; then exit 1; fi
grep -q 'invalid or unsupported live-peer state' "$tmp/mismatch.log"

# An explicit host target survives the switch. Paging the old address
# must leave the new subscriber registered without delivering a message.
run_case old 315000000 610000000 HLE_COLD_BOOT=1 "${boot[@]}" GSM_LIVE_PEER_IMSI=505010000000001
grep -q '^\[rf\] PAGE-TRACE QUEUE .* imsi=505010000000001 ' "$tmp/old.log"
grep -q '^REG-RESULT final verdict=REGISTERED .*handset_stable=1 ' "$tmp/old.log"
grep -q '^\[rte2hj-cell\] reader=handset home=05F520 ' "$tmp/old.log"
if grep -q 'mt_sms_state=26\|PAGE-TRACE QUEUE .* imsi=505020000000002 ' "$tmp/old.log"; then exit 1; fi

run_case c54x 456000000 915000000 COSIM=1 "${boot[@]}" \
    BTS_PLMN=505-01 BTS_SECOND_ARFCN=40 BTS_SECOND_PLMN=505-02
[[ $(grep -c '^REG-BTS stage=COMPLETE ' "$tmp/c54x.log") -eq 2 ]]
delivered c54x
echo "Incoming SMS on the newly registered handset SIM passed."
