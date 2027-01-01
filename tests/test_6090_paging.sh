#!/usr/bin/env bash
# Stock NME-3 5.13 A. Run via tools/safe_run.sh after make 6090-trace.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-paging.XXXXXXXX")
echo "Subscriber paging captures in $tmp"
notice=33d29c8733ccdd211e4750b6fa87d0d11be868c649a6fa10ed605ddd8f09c97d
keys='REPLAY=[{"key":"menu","step":286000000,"hold":1300000},{"key":"4","step":296100000,"hold":1300000},{"key":"2","step":306200000,"hold":1300000},{"key":"7","step":316300000,"hold":1300000},{"key":"1","step":326400000,"hold":1300000}]'

# The reader change requests a restart before the script's first action.
# The new radio clock must reach that action once, after registering.
receive() {
    local t="$tmp/$1" steps=$2 when=$3
    shift 3
    printf '%s mt-sms +61412345678 Test after changing reader\n' "$when" > "$t.script"
    tools/cap.sh -m 22 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        GSM_LINK=0 GSM_LIVE_PEER=1 GSM_LIVE_PEER_SCRIPT="$t.script" MDILOG=1 \
        HS_SIM_OUT="$t.handset" SIM_OUT="$t.radio" \
        ./run 6090 boot "$steps" SIM_PROFILE=telstra HS_SIM_PROFILE=optus \
        LCDOUT="$t.pgm" "$keys" "$@"
    awk '
        /^REG-BTS stage=COMPLETE / { if (resets) after++; else before++ }
        /^\[reset\] CATCH reason=33 / { resets++ }
        /^\[gsm-live-script\] action=1 / && /accepted=1 / { if (after) requests++ }
        /^\[rf\] PAGE-TRACE QUEUE / {
            # RF tracing and script reports have different output buffers.
            if (!after || !/ imsi=505010000000001 /) bad++
            pages++
        }
        /^\[gsm-live-script\] peer / && /state=ready reason=none / && /mt_sms_state=26 / {
            if (pages) delivered++
        }
        END { exit !(!bad && before == 1 && resets == 1 && after == 1 &&
                      requests == 1 && pages && delivered == 1) }
    ' "$t.log"
    grep -q '^\[rte2hj-cell\] reader=radio home=05F510 ' "$t.log"
    grep -q '^REG-RESULT final .*reset_count=1 reset_reason=33 .*handset_stable=1 .*early_stop=0 pm_severity=0$' "$t.log"
    echo "$notice  $t.pgm" | sha256sum --check -
}
receive event 360000000 430000000 HLE_COLD_BOOT=1 & event=$!
# The new card's home carrier becomes stronger during the menu change.
receive c54x 498000000 610000000 COSIM=1 BTS_SECOND_PLMN=505-01 \
    BTS_SECOND_ARFCN=40 RF_CELL_DBM_AT=300000000:1:-69 & home=$!
# With only the original Optus cell available, the Telstra SIM must
# reacquire that cell and receive its own page while roaming.
receive roam 475000000 660000000 COSIM=1 BTS_PLMN=505-02 & roam=$!
rc=0
for pid in "$event" "$home" "$roam"; do wait "$pid" || rc=$?; done
if ((rc)); then exit "$rc"; fi
grep -q '^\[rte2hj-cell\] reader=radio home=05F510 cell=05F520$' "$tmp/roam.log"
grep -q '^\[rte2hj-cell\] reader=radio home=05F510 cell=05F510$' "$tmp/c54x.log"
echo "Incoming SMS after changing to the radio SIM passed."
