#!/usr/bin/env bash
# NME-3 5.13 A. Exercise the hook without pressing Navi or sending keys.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-cradle.XXXXXXXX")
echo "Cradle captures in $tmp"
for mode in event c54x; do
    t="$tmp/$mode"
    options=()
    if [[ $mode == event ]]; then options=(HLE_COLD_BOOT=1); fi
    tools/cap.sh -m 16 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        SIM_OUT="$t.radio" GSM_LINK=0 MDILOG=1 GSM_LIVE_PEER=0 GSM_CALL_P1=1 \
        GSM_CALL_P1_AFTER=97000000 ./run 6090 boot 195000000 "${options[@]}" \
        'KEYSEQ=lift@395000000;replace@488000000' LCDOUT="$t.pgm"
    awk '/stage=SETUP->ALERTING/ && !s { s=1 }
         /^\[keyseq\] HANDSET LIFT / && s==1 { s=2 }
         /stage=TCH->AUDIO_LOOP/ && s==2 { s=3 }
         /^\[keyseq\] HANDSET REPLACE / && s==3 { s=4 }
         /stage=AUDIO_LOOP->RELEASE/ && s==4 { s=5 }
         /stage=RELEASE->IDLE/ && s==5 { s=6 }
         END { exit s!=6 }' "$t.log"
    grep -q '^\[gsm-call\] FINAL VERDICT=PASS cycles=1/1' "$t.log"
    grep -q '^\[rte2hj-input\] reports=3 queued=0 held=00000 overflow=0 lifted=0$' "$t.log"
    grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 .*handset_stable=1 ' "$t.log"
    echo "$mode answered and ended the call with the cradle."
done
