#!/usr/bin/env bash
# Stock 5.13 A LCD oracles. Run via tools/safe_run.sh with a disk TMPDIR.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-keys.XXXXXXXX")
echo "Key captures in $tmp"

screen() {
    # Each session starts with one Hall switch sample before the key edges.
    local name=$1 count=$2 digest=$3
    local t="$tmp/$name"
    shift 3
    tools/cap.sh -m 32 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        MDILOG=1 GSM_LINK=0 SIM_OUT="$t.sim" ./run 6090 boot LCDOUT="$t.pgm" "$@"
    grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 .*bts=9 handset_stable=1 ' "$t.log"
    grep -q '^\[rte2hj\] attached=1 configured=1 .*bad=0 .*dropped=0$' "$t.log"
    grep -q "^\[rte2hj-input\] reports=$((count+1)) queued=0 held=00000 overflow=0 " "$t.log"
    grep -q '^\[rte2hj-lcd\] .*rejected=0 ' "$t.log"
    echo "$digest  $t.pgm" | sha256sum --check -
}

# The radio firmware draws the digits and the Call softkey. Neither
# sequence presses Call. The named and raw paths use the AH89 matrix.
# The first key report is seven bytes into its 14-byte transmission
# at this boundary on the stock HLE v2 boot.
digits='REPLAY=[{"key":"1","step":227000000,"hold":1300000},{"key":"2","step":234600000,"hold":1300000},{"key":"3","step":242200000,"hold":1300000},{"key":"4","step":249800000,"hold":1300000}]'
dial=8bbf8fe2423ddd93024328ea2c431c7704632cabd0850fe78e915c62142db75b
screen named-1234 8 "$dial" 107000000 HLE_COLD_BOOT=1 "$digits" \
    SNAPSHOT_OUT="$tmp/key.snap" SNAPSHOT_AT=79383000 SNAPSHOT_CONT=1
screen resumed-1234 8 "$dial" 107000000 HLE_COLD_BOOT=1 "$digits" SNAPSHOT_IN="$tmp/key.snap"
grep -q 'SNAPSHOT IN .* @79383000 restored' "$tmp/resumed-1234.log"
cmp "$tmp/named-1234.sim" "$tmp/resumed-1234.sim"
screen matrix-6090 8 13f37c85cddd7c44c9a256130cedef465e23e437afe7e85886083fe5f41d3265 \
    122000000 \
    'KEYSEQ=2,2@262000000:1400000;3,1@268000000:1400000;3,3@274000000:1400000;3,1@280000000:1400000'
screen messages 4 cf31100e952e1c1123dc16d596186888573f8a15795606a64d1db09a1a141f67 \
    97000000 HLE_COLD_BOOT=1 \
    'REPLAY=[{"key":"menu","step":227000000,"hold":1100000},{"key":"down","step":235200000,"hold":1100000}]'
screen empty-dialled 6 a905d96bc3c60e02af7d189ba216b27909d55d59261ac5822b91ee9d09818801 \
    101000000 HLE_COLD_BOOT=1 \
    'REPLAY=[{"key":"menu","step":227000000,"hold":1100000},{"key":"3","step":239500000,"hold":1100000},{"key":"3","step":252000000,"hold":1100000}]'
grep -q '^\[dspb\] DSP backend = C54x' "$tmp/matrix-6090.log"
grep -q '^REPLAY: key DOWN 1 (row 1,col 3) + RTE-2HJ MBUS' "$tmp/named-1234.log"
echo "6090 input and LCD checks passed."
