#!/usr/bin/env bash
# Two synthetic cards on NME-3 5.13 A. Use tools/safe_run.sh, 6090-trace and build/sim_card.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-pin.XXXXXXXX")
echo "6090 PIN and reader captures in $tmp"
fresh=(HS_SIM_PROFILE=telstra HS_SIMPINON=1 HS_SIMPIN=7826 HS_SIMPUK=97162385 SIMPINON=1 SIMPIN=3147)
radio=EE5110=firmware/6090/NME-3/nvram/nme-3-v513-canonical-radio.bin
run_case() {
    local t="$tmp/$1" budget=$2
    shift 2
    tools/cap.sh -m 12 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        GSM_LINK=0 MDILOG=1 SIM_OUT="$t.radio" HS_SIM_OUT="$t.handset" \
        ./run 6090 boot "$budget" "LCDOUT=$t.pgm" "EE5110SAVE=$t.bin" "$@"
}
retries() {
    build/sim_card info "$tmp/$1" | grep -q " pin=on retries=$2 "
}
screen() {
    echo "$2  $tmp/$1.pgm" | sha256sum --check --status
    grep -q '^REG-RESULT final .*reset_count=0 .*bts=0 .*pm_severity=0$' "$tmp/$1.log"
}
registered() {
    grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 .*bts=9 handset_stable=1 .*pm_severity=0$' "$tmp/$1.log"
    grep -q "^\[rte2hj-cell\] reader=$2 " "$tmp/$1.log"
    retries "$1.handset" 3
    retries "$1.radio" 3
}

# The prompt names the selected reader. An unused card sees no APDUs.
run_case handset 100000000 "${fresh[@]}"
run_case radio 85000000 "${fresh[@]}" "$radio"
prompt=db70b441554be058fc929959861c042c7769967ca35a34971a9932f84f2618a3
screen handset "$prompt"
screen radio fd1266dcb79a47fe4bde7c44e1cd0fbf5685015190934c7d57c6fa15a5cb4b6a
grep -Eq '^\[rte2hj-sim\] .* apdus=16 errors=0 .*radio_apdus=0$' "$tmp/handset.log"
grep -Eq '^\[rte2hj-sim\] .* apdus=0 errors=0 .*radio_apdus=16$' "$tmp/radio.log"
cmp "$tmp/handset.handset" "$tmp/radio.handset"
cmp "$tmp/handset.radio" "$tmp/radio.radio"
retries handset.handset 3

# One mistyped digit on the virtual handset card. Its retry count belongs
# to that card even after a cold start with a different DSP backend.
run_case typo 139000000 HLE_COLD_BOOT=1 "${fresh[@]}" \
    'REPLAY=[{"key":"7","step":238000000,"hold":1300000},{"key":"8","step":247400000,"hold":1300000},{"key":"2","step":256800000,"hold":1300000},{"key":"5","step":266200000,"hold":1300000},{"key":"menu","step":275600000,"hold":1300000}]'
screen typo "$prompt"
retries typo.handset 2
cmp "$tmp/typo.radio" "$tmp/handset.radio"
if run_case conflict 20000 "HS_SIM_IN=$tmp/typo.handset" HS_SIMPINON=1; then exit 1; fi
grep -q 'handset PIN settings need a new HS_SIM_PROFILE' "$tmp/conflict.log"
retries typo.handset 2
run_case retry 194000000 "HS_SIM_IN=$tmp/typo.handset" "SIM_IN=$tmp/typo.radio" \
    'REPLAY=[{"key":"7","step":238000000,"hold":1300000},{"key":"8","step":247400000,"hold":1300000},{"key":"2","step":256800000,"hold":1300000},{"key":"6","step":266200000,"hold":1300000},{"key":"menu","step":275600000,"hold":1300000}]'
registered retry handset
cmp "$tmp/retry.radio" "$tmp/typo.radio"
retries typo.handset 2
run_case other 163000000 HLE_COLD_BOOT=1 "${fresh[@]}" "$radio" \
    'REPLAY=[{"key":"3","step":238000000,"hold":1300000},{"key":"1","step":247400000,"hold":1300000},{"key":"4","step":256800000,"hold":1300000},{"key":"7","step":266200000,"hold":1300000},{"key":"menu","step":275600000,"hold":1300000}]'
registered other radio
cmp "$tmp/other.handset" "$tmp/handset.handset"
echo "6090 reader-specific PIN screens, retry persistence and registration passed."
