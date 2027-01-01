#!/usr/bin/env bash
# Model 6090 5.13 A. Use tools/safe_run.sh after make 6090-gui.
set -euo pipefail
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-tray-gui.XXXXXXXX")
echo "SIM panel test directory $tmp"
read -ra flags <<< "$(sdl2-config --cflags)"
"${CC:-cc}" -Wall -Wextra -Werror -shared -fPIC "${flags[@]}" tests/fixtures/6090-sim.c \
    -ldl -o "$tmp/input.so"
log="$tmp/gui.log"
tools/cap.sh -m 18 "$log" -- timeout 180 env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
    LD_PRELOAD="$tmp/input.so" GUI_6090_INPUT_LOG="$log" GSM_LINK=0 MDILOG=1 \
    SIM_DIR="$tmp/cards" SIM_OUT="$tmp/radio.out" HS_SIM_OUT="$tmp/handset.out" \
    SDL_VIDEODRIVER=dummy SDL_AUDIODRIVER=dummy SDL_RENDER_DRIVER=software \
    GUISHOT=107000000 GUISHOT_OUT="$tmp/panel.bmp" GUIREALTIME=0 GUIVSYNC=0 \
    ./run 6090 gui 118000000 GUIPWROFF=1 EE5110SAVE="$tmp/chip.bin"
grep -q '^\[tray-input\] 16$' "$log"
grep -q '^REG-BTS stage=COMPLETE ' "$log"
grep -q '^\[rte2hj-cell\] reader=handset home=05F520 cell=05F520$' "$log"
grep -Eq '^\[rte2hj-sim\] present=1 announced=1 apdus=[1-9][0-9]{2,} errors=0 writes=[1-9][0-9]* radio_present=1 radio_apdus=0$' "$log"
[[ -s $tmp/cards/handset.d3sim && -s $tmp/cards/radio.d3sim && -s $tmp/panel.bmp ]]
cmp "$tmp/radio.out" "$tmp/cards/radio.d3sim"
if cmp -s "$tmp/handset.out" "$tmp/cards/handset.d3sim" ||
   cmp -s "$tmp/handset.out" "$tmp/radio.out"; then
    echo "Expected the handset card to retain its own registration writes" >&2
    exit 1
fi
echo "6090 SIM panel created both cards, saved the removed card and registered on the handset."
