#!/usr/bin/env bash
# 6090 5.13 A with the vehicle supply. Run via tools/safe_run.sh after make 6090-gui.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-car.XXXXXXXX")
echo "GUI ignition and cradle captures in $tmp"
read -ra flags <<< "$(sdl2-config --cflags)"
"${CC:-cc}" -Wall -Wextra -shared -fPIC "${flags[@]}" tests/fixtures/6090-vehicle.c \
    -ldl -o "$tmp/input.so"
log="$tmp/gui.log"
tools/cap.sh -m 16 "$log" -- timeout 200 env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
    LD_PRELOAD="$tmp/input.so" GUI_6090_INPUT_LOG="$log" GSM_LINK=0 MDILOG=1 \
    SIM_OUT="$tmp/radio.sim" HS_SIM_PROFILE=telstra HS_SIM_OUT="$tmp/handset.sim" \
    SDL_VIDEODRIVER=dummy SDL_AUDIODRIVER=dummy SDL_RENDER_DRIVER=software \
    ./run 6090 gui 155000000 GUIPWROFF=1 GUIKEYLOG=1 \
    'KEYSEQ=pwr@269000000:6000000' EE5110SAVE="$tmp/d601.bin"
# The scanner samples the cradle at each start. Only the second boot
# receives a subsequent lift and holds the hook contact.
awk '/^REG-BTS stage=COMPLETE / {++online[boot+0]}
     /^=== stopped: POWER-OFF / {++cuts}
     /^\[gm8b\] ignition=off/ && !boot {parked=1}
     /^=== GUI: warm reboot \(ignition\) / {++boot}
     /^\[gm8b\] ignition=on/ && boot==1 {running=1}
     /^\[rte2hj-input\] reports=1 queued=0 held=00000 overflow=0 lifted=0$/ && !boot {docked=1}
     /^\[rte2hj-input\] reports=2 queued=0 held=10000 overflow=0 lifted=1$/ && boot==1 {lifted=1}
     END {exit !(online[0]==1 && parked && docked && cuts==1 &&
                 boot==1 && online[1]==1 && running && lifted)}' "$log"
grep -q '^REG-RESULT final verdict=REGISTERED .*reset_count=0 ' "$log"
grep -q '^\[rte2hj-cell\] reader=handset ' "$log"
test "$(wc -c < "$tmp/d601.bin")" -eq 8192
echo "6090 woke twice on ignition and reported the lifted handset."
