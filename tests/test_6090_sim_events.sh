#!/usr/bin/env bash
# NME-3 v5.13 A. Run with tools/safe_run.sh after make 6090-trace.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-trays.XXXXXXXX")
echo "SIM tray replays in $tmp"

run_case() {
    local t="$tmp/$1" steps=$2
    shift 2
    tools/cap.sh -m 32 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        SIM_OUT="$t.radio" HS_SIM_OUT="$t.handset" GSM_LINK=0 MDILOG=1 \
        ./run 6090 boot "$steps" EE5110SAVE="$t.bin" LCDOUT="$t.pgm" "$@"
}
reject() {
    local name=$1 error=$2
    shift 2
    if run_case "$name" 500000 "$@"; then
        echo "Unexpected success for $name" >&2
        exit 1
    fi
    grep -Fq "$error" "$tmp/$name.log"
}
# The reader starts empty. Save a removed card, load it again, and keep
# the old card on disk while the new one waits for its contact to close.
run_case cold 4500000 \
    "SIM_EVENTS=1000:handset-new=optus;2000:handset-remove;3000:handset-save-as=$tmp/optus;4000:handset-insert"
cmp "$tmp/optus" "$tmp/cold.handset"
grep -q 'handset-remove present=0 insert=0 apdus=0' "$tmp/cold.log"
grep -q 'handset-insert present=1 insert=0 apdus=0' "$tmp/cold.log"
run_case change 28000000 HS_SIM_PROFILE=telstra \
    "SIM_EVENTS=1000:handset-load=$tmp/optus" SNAPSHOT_OUT="$tmp/pending.snap" \
    SNAPSHOT_AT=20000 SNAPSHOT_CONT=1
grep -Eq 'handset-load=.* present=0 insert=[1-9][0-9]+ apdus=0' "$tmp/change.log"
grep -q '^\[rte2hj-sim\] present=1 ' "$tmp/change.log"
run_case resume 28000000 SNAPSHOT_IN="$tmp/pending.snap"
grep -q '^\[rte2hj-sim\] present=1 ' "$tmp/resume.log"
cmp "$tmp/optus" "$tmp/change.handset"
for part in handset radio bin pgm; do cmp "$tmp/change.$part" "$tmp/resume.$part"; done

# Never bind both readers to the same file, including through aliases.
reject alias 'use separate card files' HS_SIM_PROFILE=optus HS_SIM_OUT="$tmp/./alias.radio"
[[ ! -e "$tmp/alias.radio" ]]
ln "$tmp/optus" "$tmp/link"
reject linked 'use separate card files' SIM_IN="$tmp/link" HS_SIM_IN="$tmp/optus"
reject live 'File used by other reader' SIM_IN="$tmp/link" "SIM_EVENTS=1000:handset-load=$tmp/optus"
reject empty 'Create or load a card first' SIM_EVENTS=1000:handset-insert
cmp "$tmp/cold.handset" "$tmp/optus"

# On removal the firmware requests one restart. The radio can use its
# own card, and the handset file still holds the updates from before it.
# The original Optus cell remains on the air during the longer roaming
# search by the Telstra radio card, including after the MCU restart.
run_case active 610000000 HS_SIM_PROFILE=optus \
    "SIM_EVENTS=90000000:handset-remove;91000000:handset-save-as=$tmp/removed"
grep -Eq 'handset-remove present=0 insert=0 apdus=[1-9][0-9]{2,}' "$tmp/active.log"
grep -q '^\[rte2hj-sim\] present=0 announced=0 apdus=0 errors=0 .*radio_present=1 radio_apdus=' "$tmp/active.log"
grep -q '^REG-RESULT final .*reset_count=1 reset_reason=33 .*bts=9 handset_stable=1 ' "$tmp/active.log"
[[ $(grep -c '^REG-BTS stage=COMPLETE ' "$tmp/active.log") == 2 ]]
grep -q '^\[rte2hj-cell\] reader=radio home=05F510 cell=05F520$' "$tmp/active.log"
cmp "$tmp/removed" "$tmp/active.handset"

# An idle reader never takes the other reader's subscription or commands.
run_case idle 125000000 HLE_COLD_BOOT=1 HS_SIM_PROFILE=telstra \
    EE5110=firmware/6090/NME-3/nvram/nme-3-v513-canonical-radio.bin \
    'SIM_EVENTS=83000000:handset-new=optus'
cmp "$tmp/optus" "$tmp/idle.handset"
grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 ' "$tmp/idle.log"
grep -Eq '^\[rte2hj-sim\] present=1 announced=1 apdus=0 errors=0 writes=0 radio_present=1 radio_apdus=[1-9][0-9]{2,}' "$tmp/idle.log"
# A card updated by the phone cannot be displaced before saving.
if run_case dirty 85000000 HLE_COLD_BOOT=1 HS_SIM_PROFILE=telstra \
        SIM_EVENTS=80000000:handset-new=optus; then
    echo 'Overwrote handset changes' >&2
    exit 1
fi
grep -Fq 'handset-new=optus failed: Save before switching' "$tmp/dirty.log"
echo "6090 dual tray, separate media and pending insertion replay passed."
