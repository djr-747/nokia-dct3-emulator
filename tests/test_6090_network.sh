#!/usr/bin/env bash
# Native NME-3 5.13 A under tools/safe_run.sh after make 6090-trace.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-network.XXXXXXXX")
echo "6090 manual network search in $tmp"
keys='REPLAY=[{"key":"menu","step":298133874,"hold":1410000},{"key":"4","step":311133874,"hold":1410000},{"key":"2","step":324133874,"hold":1410000},{"key":"4","step":337133874,"hold":1410000},{"key":"2","step":350133874,"hold":1410000},{"key":"down","step":630000000,"hold":1400000},{"key":"menu","step":645000000,"hold":1400000},{"key":"menu","step":926000000,"hold":1410000},{"key":"4","step":940000000,"hold":1410000},{"key":"2","step":954000000,"hold":1410000},{"key":"7","step":968000000,"hold":1410000},{"key":"1","step":982000000,"hold":1410000}]'
search() {
    local backend=$1 t="$tmp/${1%=*}"
    mkdir -p "$t"
    echo "Checking $backend"
    tools/cap.sh -m 16 "$t/search.log" -- env -i PATH="$PATH" HOME="$t" TMPDIR="$t" \
        GSM_LINK=0 SIM_OUT="$t/radio" HS_SIM_OUT="$t/handset" MDILOG=1 \
        ./run 6090 boot 595000000 "$backend" HS_SIM_PROFILE=telstra SIM_PROFILE=optus \
        BTS_PLMN=505-01 BTS_SECOND_PLMN=505-02 BTS_SECOND_ARFCN=40 \
        RF_CELL_DBM_AT=880000000:1:-69 \
        EE5110SAVE="$t/chip" LCDOUT="$t/lcd" "$keys"
    # Move into stronger coverage of the second network after selecting it.
    # Its advantage must survive the firmware restart to change readers.
    awk '
        /^REPLAY: key DOWN/ { keys++ }
        # A later retry can register even if the first survey measured
        # stale slots. Check both the boot and menu surveys separately.
        /^\[rf-cell-dbm\] .* arfcn=1 dbm=-69 result=applied$/ {
            if (count == 2 && !reset) moved++
        }
        /d2m rcv op=8B len=162 / {
            if (++surveys <= 2 && /data=00100001....0028/) ranked++
            if (reset && !rescanned++ && /data=00100028....0001/) reversed++
        }
        /^REG-BTS stage=COMPLETE / {
            count++
            if (count == 1 && /lac=1 cid=1 arfcn=1 /) primary++
            if (count == 2 && !reset && /lac=2 cid=2 arfcn=40 /) secondary++
            if (count == 3 && reset == 1 && /lac=2 cid=2 arfcn=40 /) home++
        }
        /^\[reset\] CATCH reason=33 / { reset++ }
        END {exit !(keys == 12 && ranked == 2 && moved == 1 && reversed &&
                     primary && secondary && home && count == 3 && reset == 1)}
    ' "$t/search.log"
    grep -q '^REG-RESULT final .*reset_count=1 reset_reason=33 .*bts=9 handset_stable=1 .*early_stop=0 pm_severity=0$' "$t/search.log"
    grep -q '^\[rte2hj-cell\] reader=radio home=05F520 cell=05F520$' "$t/search.log"
    grep -Eq '^\[rte2hj-sim\] present=1 announced=1 apdus=0 errors=0 .*radio_present=1 radio_apdus=[1-9][0-9]{2,}$' "$t/search.log"
    [[ $(wc -c < "$t/chip") -eq 8192 && -s $t/handset && -s $t/radio && -s $t/lcd ]]
    [[ $(od -An -tx1 -j839 -N2 "$t/chip" | tr -d ' \n') == 0001 ]]
    grep '^REG-BTS stage=COMPLETE ' "$t/search.log"
}
search HLE_COLD_BOOT=1 & event=$!
search COSIM=1 & cosim=$!
rc=0
wait "$event" || rc=$?
wait "$cosim" || rc=$?
if ((rc)); then exit "$rc"; fi
echo "6090 manual selection and reader change passed."
