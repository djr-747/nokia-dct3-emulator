#!/usr/bin/env bash
# Stock NME-3 5.13 A. Run via tools/safe_run.sh after make 6090-trace.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-calls.XXXXXXXX")
echo "Call and message captures in $tmp"
for mode in c54x event; do
    t="$tmp/$mode"
    if [[ $mode == c54x ]]; then
        options=(HS_SIM_PROFILE=telstra HS_SIM_OUT="$t.handset")
        reader=handset
    else
        options=(HLE_COLD_BOOT=1)
        reader=radio
    fi
    tools/cap.sh -m 32 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        SIM_OUT="$t.radio" GSM_LINK=0 MDILOG=2 DSP54_PRIVATE_OBS=1 WRWATCH=0x20022 WRWATCH_MAX=128 \
        GSM_MIXED_CHAIN=1 GSM_LIVE_PEER=0 GSM_CALL_MO_NETWORK_CLEAR=1 GSM_BTS_CIPHER=A5/0 \
        REPLAY=tests/fixtures/6090-calls-sms.json ./run 6090 boot 405000000 \
        LCDOUT="$t.pgm" "${options[@]}"
    grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 .*handset_stable=1 ' "$t.log"
    grep -q "^\[rte2hj-cell\] reader=$reader " "$t.log"
    grep -q '^\[rte2hj-input\] reports=75 queued=0 held=00000 overflow=0 ' "$t.log"
    grep -q '^\[rte2hj-lcd\] .*rejected=0 ' "$t.log"
    grep -q '^\[gsm-call\] released cycle=1 ' "$t.log"
    grep -q '^\[gsm-mo\] ACTIVE called=12345 .*connect_delivered=1 connect_ack=1 ' "$t.log"
    grep -q '^\[gsm-mo\] .*state=released ' "$t.log"
    grep -Eq '^\[a1-tch\] decoded=[1-9][0-9]* .*return_failed=0 .*errors=0/0/0$' "$t.log"
    grep -q '^\[gsm-mo-sms\] FINAL VERDICT=PASS ' "$t.log"
    grep -q '^\[gsm-mixed\] MO-SMS LCD Message sent observed ' "$t.log"
    grep -q '^\[gsm-mixed\] MO-SMS EF_SMSS observed ' "$t.log"
    grep -q '^\[gsm-sms\] FINAL VERDICT=PASS ' "$t.log"
    grep -q '^\[gsm-mixed\] FINAL VERDICT=PASS transitions=4 replay=37/37$' "$t.log"
    # Track the actual GENOUT latch through both calls. Ignore repeated
    # writes and the interrupt status byte printed to the left of ->.
    awk '/^\[wrw\] WR \[20022\] ..->28 / {mute=1}
         /^\[wrw\] WR \[20022\] ..->20 / {mute=0}
         /^\[gsm-call\] transition .*stage=TCH->AUDIO_LOOP / && mute {s=1}
         /^\[gsm-call\] released cycle=1 / && !mute && s==1 {s=2}
         /^\[gsm-mo\] ACTIVE called=12345 / && mute && s==2 {s=3}
         /^\[wrw\] WR \[20022\] ..->20 / && s==3 {s=4}
         END {exit s!=4}' "$t.log"
    echo "$mode passed both call directions, SMS submit and SMS delivery on the $reader reader."
done
