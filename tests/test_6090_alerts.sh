#!/usr/bin/env bash
# NME-3 5.13 A. Check the saved selection and the pixels at menu entry.
# Run via tools/safe_run.sh after make 6090-trace and prepare_6090.py.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-alerts.XXXXXXXX")
echo "6090 alert settings in $tmp"
chip=firmware/6090/NME-3/nvram/nme-3-v513-canonical.bin

check_alert() {
    local n=$1 backend=$2 hash=$3 t="$tmp/$1"
    local keys='[{"key":"menu","step":240000000,"hold":1430000},{"key":"9","step":254500000,"hold":1430000},{"key":"X","step":269000000,"hold":1430000}]'
    tools/cap.sh -m 12 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        SIM_OUT="$t.sim" GSM_LINK=0 MDILOG=1 \
        ./run 6090 boot 116000000 "$backend" EE5110="$chip" EE5110SAVE="$t.bin" \
        LCDOUT="$t.pgm" "REPLAY=${keys/X/$n}"
    grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 .*handset_stable=1 ' "$t.log"
    local mute=off
    if [[ $n == 2 || $n == 3 ]]; then mute=on; fi
    grep -Fxq "[gm8b-outputs] antenna=on stereo_mute=$mute" "$t.log"
    cmp -i $((0x1ce4)) -n 36 "$chip" "$t.bin"
    echo "$hash  $t.pgm" | sha256sum --check -
}

# Incoming alert, ringing tone and level, message alert, keys, warnings.
# Each value must open the actual selected item without a scroll.
check_alert 1 HLE_COLD_BOOT=1 dfd441df978828c112db3b288193c5dd3c15a3f8df535ca3d9a5ea45fd44b9dd & a=$!
check_alert 2 HLE_COLD_BOOT=1 fda6cd66a646a453dcaabe9cd9652d55e771449970c3d0067e4bef0d59aa84df & b=$!
check_alert 3 COSIM=1 4ba83c735a1715f3010159a1e1eb4fc23758f487a699875e1e5c885d3a2231b6 & c=$!
rc=0
for pid in "$a" "$b" "$c"; do wait "$pid" || rc=$?; done
if ((rc)); then exit "$rc"; fi
check_alert 4 COSIM=1 b397345e1324e452d9a1ad8747838a38493c5a9c53e6d773ae3eecc84a3e879c & a=$!
check_alert 5 HLE_COLD_BOOT=1 aa4125a8b720a52b703b650c4ca6ee40972dafffbc0dc1f211ddb61da7ae8973 & b=$!
check_alert 6 HLE_COLD_BOOT=1 2051fa8daac5932bb89c206bd58e3283ce3fecfc1c074cae59becbafac8fb690 & c=$!
for pid in "$a" "$b" "$c"; do wait "$pid" || rc=$?; done
if ((rc)); then exit "$rc"; fi
echo "All six 6090 alert menus opened on valid settings."
