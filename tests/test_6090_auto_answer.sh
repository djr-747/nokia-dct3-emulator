#!/usr/bin/env bash
# NME-3 5.13 A. Use make 6090-trace and run under tools/safe_run.sh.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-answer.XXXXXXXX")
echo "Automatic answer captures in $tmp"

boot() {
    local t=$tmp/$1
    shift
    tools/cap.sh -m 20 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        SIM_OUT="$t.radio" GSM_LINK=0 MDILOG=1 GSM_LIVE_PEER=0 GSM_CALL_P1=1 \
        ./run 6090 boot "$@" "EE5110SAVE=$t.bin" "LCDOUT=$t.pgm"
    grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 .*handset_stable=1 ' "$t.log"
    grep -q '^\[rte2hj-lcd\] .*rejected=0 ' "$t.log"
}

# Network setup precedes the first audible ring. Bound that interval to
# include signalling and the phase of the two-second wake. The final key
# in the menu replay hangs up at 595M cycles, after the answer window.
verify_call() {
    local name=$1 manual=$2 t=$tmp/$1
    awk -v manual="$manual" '
        /stage=SETUP->ALERTING/ {split($NF,t,"="); alert=t[2]}
        /^\[keyseq\] PRESS / && alert {++keys}
        /stage=ALERTING->ACCEPT_WAIT/ && alert && keys==manual {
            split($NF,t,"=")
            delay=(t[2]-alert)/13000000
            answer=manual ? delay>7 : delay>=4 && delay<=7
        }
        /stage=TCH->AUDIO_LOOP/ && answer && keys==manual {talk=1}
        /stage=AUDIO_LOOP->RELEASE/ && talk {release=1}
        /stage=RELEASE->IDLE/ && release {idle=1}
        END {
            printf "Setup to answer %.3f s\n",delay
            exit !idle
        }' "$t.log"
    grep -q '^\[gsm-call\] FINAL VERDICT=PASS cycles=1/1' "$t.log"
    echo "6090 $name answer and release passed."
}

# Save menu 4-1-6 and receive a call during the same session.
for mode in event c54x; do
    t="$tmp/$mode"
    options=(HLE_COLD_BOOT=1)
    if [[ $mode == c54x ]]; then
        options=(COSIM=1 HS_SIM_PROFILE=telstra HS_SIM_OUT="$t.handset")
    fi
    boot "$mode" 249000000 "${options[@]}" GSM_CALL_P1_AFTER=156000000 \
        REPLAY=tests/fixtures/6090-auto-answer.json
    test "$(wc -c < "$t.bin")" -eq 8192
    test "$(od -An -tu1 -j $((0x1cf8)) -N1 "$t.bin" | tr -d ' ')" = 1
    grep -q '^\[rte2hj-input\] reports=23 queued=0 held=00000 overflow=0 lifted=0$' "$t.log"
    verify_call "$mode" 0
done

# Reload the setting across backends and call at different clock phases.
boot early 171000000 HLE_COLD_BOOT=1 "EE5110=$tmp/c54x.bin" \
    GSM_CALL_P1_AFTER=78500000 'KEYSEQ=0,2@390000000:1340000'
verify_call early 0
boot saved 198000000 COSIM=1 HS_SIM_PROFILE=telstra HS_SIM_OUT="$tmp/saved.hs" \
    "EE5110=$tmp/event.bin" GSM_CALL_P1_AFTER=109000000 'KEYSEQ=0,2@467000000:1340000'
verify_call saved 0

# The same chip off the cradle must wait for Navi.
boot lifted 211000000 HLE_COLD_BOOT=1 "EE5110=$tmp/event.bin" GSM_CALL_P1_AFTER=109000000 \
    'KEYSEQ=lift@220000000;0,2@432000000:1370000;0,2@512000000:1370000'
grep -q '^\[rte2hj-input\] reports=6 queued=0 held=10000 overflow=0 lifted=1$' "$tmp/lifted.log"
verify_call lifted 1
