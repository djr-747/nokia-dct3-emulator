#!/usr/bin/env bash
# Stock NME-3 5.13 A. Run via tools/safe_run.sh after make 6090-trace.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-volume.XXXXXXXX")
echo "Volume saves in $tmp"
chip=firmware/6090/NME-3/nvram/nme-3-v513-canonical.bin
levels() {
    od -An -tx1 -j 592 -N 12 "$1" | tr -d ' \n'
}
test "$(levels "$chip")" = 050505050505050504040000
for receiver in handset car; do
    t="$tmp/$receiver"
    if [[ $receiver == handset ]]; then
        keys='lift@395000000;0,3@422000000:1600000;replace@488000000'
        expected=050505050505050505040000
    else
        keys='0,2@395000000:1600000;0,0@422000000:1600000;0,2@488000000:1600000'
        expected=050505050505050505030000
    fi
    tools/cap.sh -m 16 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        SIM_OUT="$t.sim" GSM_LINK=0 MDILOG=1 GSM_CALL_P1=1 GSM_LIVE_PEER=0 \
        GSM_CALL_P1_AFTER=97000000 ./run 6090 boot 249000000 HLE_COLD_BOOT=1 \
        "EE5110=$chip" "EE5110SAVE=$t.bin" "KEYSEQ=$keys;pwr@580000000:15000000"
    grep -q '^\[gsm-call\] FINAL VERDICT=PASS cycles=1/1' "$t.log"
    grep -q '^\[keyseq\] PRESS PWR ' "$t.log"
    grep -q '^=== stopped: POWER-OFF (clean shutdown, WDT=0)' "$t.log"
    test "$(wc -c < "$t.bin")" -eq 8192
    chip="$t.bin"
    echo "$receiver saved $(levels "$chip")"
    test "$(levels "$chip")" = "$expected"
done
