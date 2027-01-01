#!/usr/bin/env bash
# NME-3 v5.13 A. The MCU owns the timed warning, its debounce and clearing.
# Run with tools/safe_run.sh and a disk-backed TMPDIR.
set -euo pipefail
case "$#:${1:-}" in
    0:) hour_backend= ;;
    1:--hour) hour_backend=HLE_COLD_BOOT=1; hour_label="event-driven cold loader" ;;
    1:--hour-c54x) hour_backend=COSIM=1; hour_label="C54x" ;;
    *) echo "Usage: $0 [--hour | --hour-c54x]" >&2; exit 2 ;;
esac
cd "$(dirname "$0")/.."
umask 077
tmp=$(mktemp -d "${TMPDIR:?use a disk-backed TMPDIR}/6090-vehicle.XXXXXXXX")
echo "Vehicle captures in $tmp"
standby=789f64f6b565c89cf86b32c9a9a158da56c8e5a0a561608073d62c3dafa1a6f4
warning=0ff7d14a8bfbba949705b9075565cd8dc1e33ae2155f2fde96fe5420a33f1e99

canonical=firmware/6090/NME-3/nvram/nme-3-v513-canonical.bin
board=$canonical

boot() {
    local name=$1
    shift
    local t="$tmp/$name"
    tools/cap.sh -m 16 "$t.log" -- env -i PATH="$PATH" HOME="$tmp" TMPDIR="$tmp" \
        MDILOG=1 CCLOG=1 GSM_LINK=0 SIM_OUT="$t.sim" ./run 6090 boot \
        LCDOUT="$t.pgm" EE5110="$board" EE5110SAVE="$t.bin" "$@"
    grep -q '^REG-RESULT final .*reset_count=0 ' "$t.log"
    grep -q '^\[rte2hj-lcd\] .*rejected=0 ' "$t.log"
}

screen() {
    local t="$tmp/$1"
    grep -q '^REG-RESULT final verdict=REGISTERED .*bts=9 handset_stable=1 ' "$t.log"
    grep -qx "\[gm8b\] ignition=$2" "$t.log"
    echo "$3  $t.pgm" | sha256sum --check -
}

# Time the first loss of the serving state against the ignition input or
# the Clear key. Require a normal detach and the hardware power cut.
shutdown_check() {
    local name=$1 start=$2 low=$3 high=$4
    awk -v name="$name" -v start="$start" -v low="$low" -v high="$high" '
        /^REG-RESULT verdict=REGISTERED / {online=1}
        /^\[keyseq\] IGNS OFF / && online {off=$NF; if (start=="off") ref=off}
        /^\[keyseq\] PRESS \(0,1\) / && off && start=="clear" {ref=$NF}
        /^\[servewatch\] 80 -> / && off && !seen {
            split($7,t,"=")
            lost=t[2]
            delay=(lost-ref)/13000000
            seen=1
            detach=ref && delay>=low && delay<=high
        }
        /^\[cclog\] WR +reg05 = 00 / && detach {cut=1}
        /^=== stopped: POWER-OFF \(clean shutdown, WDT=0\)/ && cut {clean=1}
        /^ +cycles=/ && clean {
            split($1,c,"=")
            power=(c[2]-lost)/13000000
        }
        END {
            printf "%s from %s: detach %.3f s, cut %.3f s\n",name,start,delay,delay+power
            exit !(clean && power>=5 && power<=7)
        }' "$tmp/$name.log" || return 1
    grep -qx '\[gm8b\] ignition=off' "$tmp/$name.log" || return 1
    grep -qx '\[gm8b-outputs\] antenna=off stereo_mute=off' "$tmp/$name.log"
}

boot running 152000000 HLE_COLD_BOOT=1
screen running on "$standby"
# The real menu reset selects one hour. Select the short delay on a
# separate board before measuring expiry and Clear with both engines.
test "$(od -An -tx1 -j $((0x345)) -N1 "$tmp/running.bin" | tr -d ' ')" = 01
boot short 152000000 HLE_COLD_BOOT=1 REPLAY=tests/fixtures/6090-power-off-45s.json
screen short on "$standby"
board="$tmp/short.bin"
test "$(od -An -tx1 -j $((0x345)) -N1 "$board" | tr -d ' ')" = 00
boot parked 152000000 HLE_COLD_BOOT=1 KEYSEQ=ignition-off@1
screen parked off "$warning"
boot restart 226000000 HLE_COLD_BOOT=1 'KEYSEQ=ignition-off@1;ignition-on@439000000'
grep -q '^\[keyseq\] IGNS ON' "$tmp/restart.log"
screen restart on "$standby"

# On the 45 s setting, the MCU qualifies IGNS, starts the warning
# timer, requests detach at expiry, then shuts down through CCONT.
for mode in event c54x; do
    opts=(HLE_COLD_BOOT=1)
    if [[ $mode == c54x ]]; then
        opts=(COSIM=1 HS_SIM_PROFILE=telstra HS_SIM_OUT="$tmp/$mode.hs")
    fi
    boot "$mode" 394000000 "${opts[@]}" KEYSEQ=ignition-off@264000000
    shutdown_check "$mode" off 48 55
done

# Clear on the warning and Disabled in menu 4-2-6 both keep the
# radio registered beyond the ordinary cut.
boot defer 390000000 HLE_COLD_BOOT=1 'KEYSEQ=ignition-off@264000000;0,1@448000000:1340000'
screen defer off "$standby"
boot disabled 405000000 HLE_COLD_BOOT=1 KEYSEQ=ignition-off@378000000 \
    REPLAY=tests/fixtures/6090-power-off-disabled.json
screen disabled off "$standby"
test "$(od -An -tx1 -j $((0x345)) -N1 "$tmp/disabled.bin" | tr -d ' ')" = 19
# The full period needs billions of MCU steps. Both runs are independent
# and have separate EEPROM, LCD and SIM output files. Pin the measured
# emulated time here. The current wake schedule delivers 60 firmware
# minutes in about 3,485 s before the warning. See docs/6090.md.
if [[ -n $hour_backend ]]; then
    (
        board=$canonical
        boot hour 18000000000 "$hour_backend" GSM_LIVE_PEER=0 KEYSEQ=ignition-off@264000000
        shutdown_check hour off 3526 3536
        grep -Fq "[dspb] DSP backend = $hour_label" "$tmp/hour.log"
    ) & first=$!
    (
        boot clear 18000000000 "$hour_backend" GSM_LIVE_PEER=0 \
            'KEYSEQ=ignition-off@264000000;0,1@448000000:1340000'
        shutdown_check clear clear 3526 3536
        grep -Fq "[dspb] DSP backend = $hour_label" "$tmp/clear.log"
    ) & second=$!
    rc=0
    wait "$first" || rc=1
    wait "$second" || rc=1
    (( rc == 0 )) || exit 1
fi
echo "6090 ignition checks passed."
