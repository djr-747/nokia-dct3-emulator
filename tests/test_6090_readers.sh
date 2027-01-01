#!/usr/bin/env bash
# Firmware integration test. Run under tools/safe_run.sh after make 6090-trace.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-readers.XXXXXXXX")
echo "Reader captures in $tmp"
nvram=firmware/6090/NME-3/nvram
chip="$nvram/nme-3-v513-canonical-radio.bin"
[[ -f "$chip" && -f "$nvram/nme-3-v513-canonical.bin" ]] || {
    echo "Install both factory reader settings with tools/prepare_6090.py first" >&2
    exit 2
}

boot() {
    local name=$1 expected=$2
    local t="$tmp/$name" counts budget=99000000
    # The radio-first fallback starts handset card selection after
    # the local reader timeout. Allow that extra search interval.
    if [[ $name == handset_only* ]]; then budget=125000000; fi
    shift 2
    tools/cap.sh -m 12 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        MDILOG=1 GSM_LINK=0 SIM_OUT="$t.radio" ./run 6090 boot "$budget" \
        EE5110SAVE="$t.bin" LCDOUT="$t.pgm" "$@"
    grep -q '^REG-RESULT final .*reset_count=0 ' "$t.log"
    grep -q '^\[rte2hj\] attached=1 configured=1 .*bad=0 .*dropped=0$' "$t.log"
    counts=$(grep '^\[rte2hj-sim\]' "$t.log")
    echo "$name $counts"
    grep -q "^\[rte2hj-cell\] reader=$expected " "$t.log"
    grep -q '^\[rte2hj-lcd\] .*rejected=0 ' "$t.log"
    if [[ $expected != empty ]]; then
        grep -q '^REG-BTS stage=COMPLETE ' "$t.log"
        grep -q '^REG-RESULT final verdict=REGISTERED .*bts=9 handset_stable=1 ' "$t.log"
    fi
    [[ $counts == *" errors=0 "* && -s $t.radio && -s $t.pgm ]]
    case "$expected" in
        handset) [[ $counts =~ ' apdus='[1-9][0-9]+\  && $counts == *" radio_apdus=0" ]] ;;
        radio) [[ $counts == *" apdus=0 "* && $counts =~ ' radio_apdus='[1-9][0-9]+$ ]] ;;
        empty) [[ $counts == *" apdus=0 "* && $counts == *" radio_apdus=0" ]] ;;
    esac
}

# Different operators expose a stale radio IMSI even if both slots speak T=0.
boot both handset HS_SIM_PROFILE=optus HS_SIM_OUT="$tmp/both.handset"
grep -q 'reader=handset home=05F520 cell=05F520$' "$tmp/both.log"
echo "f453a3e18e0817d14e6ff7038d4de7cb224e027e38c2abff2ce5d07d4815087c  $tmp/both.pgm" | sha256sum --check -
boot reverse radio EE5110="$chip" SIM_IN="$tmp/both.radio" \
    HS_SIM_IN="$tmp/both.handset" HS_SIM_OUT="$tmp/reverse.handset"
cmp "$tmp/both.handset" "$tmp/reverse.handset"
grep -q 'reader=radio home=05F510 cell=05F510$' "$tmp/reverse.log"
if cmp -s "$tmp/both.handset" "$tmp/both.radio"; then
    echo "Two distinct SIM profiles produced one card image" >&2
    exit 1
fi
boot radio_only radio
echo "789f64f6b565c89cf86b32c9a9a158da56c8e5a0a561608073d62c3dafa1a6f4  $tmp/radio_only.pgm" | sha256sum --check -
boot handset_only handset EE5110="$chip" SIMABSENT=1 HS_SIM_PROFILE=default
# A display update can interrupt the response to SELECT EF_SMSS here.
boot handset_only_optus handset EE5110="$chip" SIMABSENT=1 HS_SIM_PROFILE=optus
cmp "$tmp/both.pgm" "$tmp/handset_only_optus.pgm"
# The loader receives a fresh 1A sweep after the first location update.
boot handset_only_cold handset EE5110="$chip" SIMABSENT=1 HS_SIM_PROFILE=optus HLE_COLD_BOOT=1
cmp "$tmp/both.pgm" "$tmp/handset_only_cold.pgm"
boot empty empty SIMABSENT=1
boot cold handset HLE_COLD_BOOT=1 HS_SIM_PROFILE=optus
cmp "$tmp/both.pgm" "$tmp/cold.pgm"
boot cold_radio radio HLE_COLD_BOOT=1
boot reload radio EE5110="$tmp/radio_only.bin" SIM_IN="$tmp/radio_only.radio"
cmp "$tmp/radio_only.bin" "$tmp/reload.bin"
if grep -q '^REG-RESULT .*verdict=REGISTERED ' "$tmp/empty.log"; then
    echo "Empty phone unexpectedly registered" >&2
    exit 1
fi
grep -q '^\[dspb\] DSP backend = C54x' "$tmp/both.log"
grep -q '^\[dspb\] DSP backend = event-driven cold loader' "$tmp/cold.log"
# An explicit cell must not follow the active subscriber. Check its actual
# broadcast setting before any automatic roaming or rejection is possible.
tools/cap.sh -m 8 "$tmp/override.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
    GSM_LINK=0 SIM_OUT="$tmp/override.sim" ./run 6090 boot 2000000 \
    HS_SIM_PROFILE=optus BTS_PLMN=505-01
grep -q 'reader=handset home=05F520 cell=05F510$' "$tmp/override.log"
echo "Both SIM readers and fallback orders passed."
