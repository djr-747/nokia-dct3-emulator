#!/usr/bin/env bash
# NME-3 5.13 A. After make 6090-trace, run via tools/safe_run.sh.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-inbox.XXXXXXXX")
echo "Card and LCD captures in $tmp"
make -s build/dct3_test_6090_inbox
radio_first=firmware/6090/NME-3/nvram/nme-3-v513-canonical-radio.bin
read_keys='REPLAY=[{"key":"menu","step":334000000,"hold":1300000},{"key":"2","step":347000000,"hold":1300000},{"key":"1","step":360000000,"hold":1300000},{"key":"menu","step":416000000,"hold":1500000}]'
notice=33d29c8733ccdd211e4750b6fa87d0d11be868c649a6fa10ed605ddd8f09c97d
message=1e978653d26b7c4781261175612683e448faec3568566bcd1bdf11444fd71852

boot() {
    local t=$1 hash=$2
    shift 2
    tools/cap.sh -m 16 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        SIM_OUT="$t.radio" HS_SIM_OUT="$t.handset" GSM_LINK=0 MDILOG=1 \
        ./run 6090 boot LCDOUT="$t.pgm" EE5110SAVE="$t.bin" "$@"
    grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 .*handset_stable=1 ' "$t.log"
    grep -Eq '^\[rte2hj-sim\] present=1 announced=1 apdus=[1-9][0-9]* errors=0 .*radio_apdus=0$' "$t.log"
    grep -q '^\[rte2hj-lcd\] .*rejected=0 ' "$t.log"
    echo "$hash  $t.pgm" | sha256sum --check -
}

# Choose No tone in menu 9-4. Use a fresh SIM on the next boot to avoid
# replaying a stored message. Only the D601 settings follow the phone.
standby=f453a3e18e0817d14e6ff7038d4de7cb224e027e38c2abff2ce5d07d4815087c
boot "$tmp/silent" "$standby" 180000000 HLE_COLD_BOOT=1 HS_SIM_PROFILE=optus \
    REPLAY=tests/fixtures/6090-no-tone.json

# C54x with both slots full. HLE v2 tries an empty radio slot first,
# including on the second boot when the phone has a saved location.
check_backend() {
    local mode=$1 receive open quiet
    local -a options=() first=()
    if [[ $mode == event ]]; then
        options=(HLE_COLD_BOOT=1 SIMABSENT=1)
    fi
    receive="$tmp/$mode-in"
    open="$tmp/$mode-read"
    if [[ $mode == event ]]; then first=(EE5110="$radio_first"); fi
    boot "$receive" "$notice" 168000000 PCMSINK=1 "${options[@]}" "${first[@]}" \
        HS_SIM_PROFILE=optus GSM_MT_SMS=1 GSM_MT_SMS_AFTER=103000000
    grep -q '^\[gsm-sms\] FINAL VERDICT=PASS ' "$receive.log"
    grep -Eq '^\[pcmsink\] ch1=[1-9][0-9]* samples nonzero=[1-9][0-9]{3,} peak=[1-9]' "$receive.log"
    boot "$open" "$message" 179000000 "${options[@]}" EE5110="$receive.bin" \
        SIM_IN="$receive.radio" HS_SIM_IN="$receive.handset" "$read_keys"
    grep -q '^\[rte2hj-input\] reports=9 queued=0 held=00000 overflow=0 ' "$open.log"
    cmp "$receive.radio" "$open.radio"
    build/dct3_test_6090_inbox "$receive.handset" "$open.handset"

    quiet="$tmp/$mode-quiet"
    boot "$quiet" "$notice" 168000000 PCMSINK=1 "${options[@]}" EE5110="$tmp/silent.bin" \
        HS_SIM_PROFILE=optus GSM_MT_SMS=1 GSM_MT_SMS_AFTER=103000000
    grep -q '^\[gsm-sms\] FINAL VERDICT=PASS ' "$quiet.log"
    grep -Eq '^\[pcmsink\] ch1=[1-9][0-9]* samples nonzero=0 peak=0 .*ch0=[0-9]+ nonzero=0 ' "$quiet.log"
}

check_backend c54x & c54x=$!
check_backend event & event=$!
rc=0
wait "$c54x" || rc=1
wait "$event" || rc=1
exit "$rc"
