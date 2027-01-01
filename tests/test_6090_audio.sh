#!/usr/bin/env bash
# NME-3 5.13 A. The test cell allocates the traffic channel before
# answer. Feed a finite microphone signal through the actual ADC path.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-audio.XXXXXXXX")
echo "Voice captures in $tmp"
for mode in c54x event; do
    for path in handset car; do
        t="$tmp/$mode-$path"
        options=()
        if [[ $mode == event ]]; then options=(HLE_COLD_BOOT=1); fi
        keys='lift@395000000;replace@488000000'
        if [[ $path == car ]]; then
            keys='0,2@395000000:1600000;0,2@488000000:1600000'
        fi
        tools/cap.sh -m 16 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
            SIM_OUT="$t.radio" GSM_LINK=0 MDILOG=1 GSM_LIVE_PEER=0 GSM_CALL_P1=1 \
            DSP54_PCMIN_FIXTURE=1 PCMSINK=1 GSM_CALL_P1_AFTER=97000000 \
            ./run 6090 boot 198000000 "${options[@]}" "KEYSEQ=$keys" LCDOUT="$t.pgm"
        grep -q '^\[gsm-call\] FINAL VERDICT=PASS cycles=1/1' "$t.log"
        grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 .*handset_stable=1 ' "$t.log"
        grep -Eq '^\[pcmsink\] ch1=[1-9][0-9]* samples nonzero=[1-9][0-9]* peak=[1-9]' "$t.log"
        grep -q '^\[pcmin-fixture\] .*supplied=3520 nonzero=1792 .*hash=3DAFAA30$' "$t.log"
        awk '/^\[pcmin-fixture\] version=/ {
                for (i=1; i<=NF; ++i) {
                    split($i, a, "=")
                    if (a[1]=="first_cycle") first=a[2]+0
                    if (a[1]=="last_cycle") last=a[2]+0
                }
             }
             END { exit !(first >= 395000000 && first < 398000000 &&
                          last > first && last < 488000000) }' "$t.log"
        grep -Eq '^\[a1-tch\] decoded=[1-9][0-9]* .*returned=[1-9][0-9]* return_failed=0 .*errors=0/0/0$' "$t.log"
        echo "$mode $path accepted the test input after answer and returned traffic."
    done
done
