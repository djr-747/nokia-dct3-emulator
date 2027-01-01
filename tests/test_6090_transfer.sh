#!/usr/bin/env bash
# Stock NME-3 5.13 A. Clear must leave the call active after replacement.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-transfer.XXXXXXXX")
echo "Hands-free transfer captures in $tmp"
# Answer with Navi, lift, press Clear, replace, choose Options and End all calls.
keys='0,2@395000000:1600000;lift@430000000;0,1@465000000:1600000;replace@475000000;0,2@513000000:1600000;0,2@525000000:1600000'
for mode in c54x event; do
    t="$tmp/$mode"
    options=()
    if [[ $mode == event ]]; then options=(HLE_COLD_BOOT=1); fi
    tools/cap.sh -m 16 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        SIM_OUT="$t.radio" GSM_LINK=0 MDILOG=1 GSM_LIVE_PEER=0 GSM_CALL_P1=1 \
        GSM_CALL_P1_AFTER=97000000 ./run 6090 boot 216000000 "${options[@]}" \
        "KEYSEQ=$keys" LCDOUT="$t.pgm"
    awk '/stage=SETUP->ALERTING/ && !s { s=1 }
         /^\[keyseq\] PRESS \(0,2\) / && (s==1 || s==6 || s==7) { s++ }
         /stage=TCH->AUDIO_LOOP/ && s==2 { s=3 }
         /^\[keyseq\] HANDSET LIFT / && s==3 { s=4 }
         /^\[keyseq\] PRESS \(0,1\) / && s==4 { s=5 }
         /^\[keyseq\] HANDSET REPLACE / && s==5 { s=6 }
         /stage=AUDIO_LOOP->RELEASE/ && s==8 { s=9 }
         /stage=RELEASE->IDLE/ && s==9 { s=10 }
         END { exit s!=10 }' "$t.log"
    grep -q '^\[gsm-call\] FINAL VERDICT=PASS cycles=1/1' "$t.log"
    grep -q '^\[rte2hj-input\] reports=11 queued=0 held=00000 overflow=0 lifted=0$' "$t.log"
    grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 .*handset_stable=1 ' "$t.log"
    echo "$mode kept the call during replacement and released it from Options."
done
