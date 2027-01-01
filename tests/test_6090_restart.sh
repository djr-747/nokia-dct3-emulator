#!/usr/bin/env bash
# NME-3 v5.13 A. Run with tools/safe_run.sh after make 6090-gui.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-restart.XXXXXXXX")
echo "Restart capture in $tmp"
tools/cap.sh -m 12 "$tmp/gui.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
    SIM_OUT="$tmp/radio.sim" HS_SIM_PROFILE=telstra HS_SIM_OUT="$tmp/handset.sim" \
    SDL_VIDEODRIVER=dummy SDL_AUDIODRIVER=dummy SDL_RENDER_DRIVER=software \
    GSM_LINK=0 MDILOG=1 ./run 6090 gui 110000000 GUIREBOOTAT=98500000 \
    'KEYSEQ=ignition-off@100000;lift@130000000' LCDOUT="$tmp/lcd.pgm" EE5110SAVE="$tmp/d601.bin"
log="$tmp/gui.log"
# The first boot must be online before the restart, then register again.
awk '/^=== GUI: warm reboot/ { ++boot }
     /^REG-BTS stage=COMPLETE / { ++registrations[boot+0] }
     END { exit !(boot == 1 && registrations[0] == 1 && registrations[1] == 1) }' "$log"
grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 ' "$log"
grep -q '^\[gm8b\] ignition=off$' "$log"
grep -Eq '^\[rte2hj-sim\] present=1 announced=1 apdus=[1-9][0-9]* errors=0 .*radio_present=1 radio_apdus=0$' "$log"
grep -q '^\[rte2hj-input\] reports=1 queued=0 held=10000 overflow=0 lifted=1$' "$log"
[[ -s "$tmp/radio.sim" && -s "$tmp/handset.sim" ]]
echo "6090 retained both cards, the lifted handset and ignition across a C54x GUI restart."
