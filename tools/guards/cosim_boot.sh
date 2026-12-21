#!/usr/bin/env bash
# cosim_boot.sh — automated PASS/FAIL oracle for the 5110 cosim boot.
#
# Runs the faithful boot (DSP54_COSIM=1) to 30M steps (past the 8.63M DSP
# self-test timeout + the ~9M CONTACT SERVICE latch) and classifies the LCD:
#
#   FAIL  blank screen (all pixels off) or stuck splash (all pixels on)
#   FAIL  CONTACT SERVICE (exact-hash match — the screen is static)
#   FAIL  firmware reset caught (reason-N reboot before the step budget)
#   PASS  anything else (normal MMI: Security code / standby / PIN prompt)
#
# Extra env knobs pass straight through, so this is the oracle for A/B work:
#   tools/guards/cosim_boot.sh                       # base faithful config
#   DSP54_CMDPOLL=1 tools/guards/cosim_boot.sh       # + experimental knob
#   STEPS=12000000 tools/guards/cosim_boot.sh        # shorter budget
#
# Exit code: 0 = PASS, 1 = FAIL, 2 = harness error.

set -uo pipefail
cd "$(dirname "$0")/../.."

FW="${FW:-firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls}"
STEPS="${STEPS:-30000000}"
LOG="${LOG:-/tmp/check5110.log}"
# COSIM=0 drops the DSP54_COSIM knob entirely (it is PRESENCE-checked, =0 still
# enables) — the pure-HLE control: COSIM=0 tools/guards/cosim_boot.sh
COSIM="${COSIM:-1}"
# CONTACT SERVICE screen (cosim @30M, 84x48 P5) — static, exact match.
CS_MD5="b86d6d5cbb90fd5ea687d21a7115d0b0"

[ -f "$FW" ] || { echo "check5110: missing firmware: $FW" >&2; exit 2; }
[ -x build/dct3_boot_trace ] || { echo "check5110: build/dct3_boot_trace missing (make trace)" >&2; exit 2; }

if [ "$COSIM" = 0 ]; then
    ./build/dct3_boot_trace "$FW" "$STEPS" > "$LOG" 2>&1
else
    DSP54_COSIM=1 ./build/dct3_boot_trace "$FW" "$STEPS" > "$LOG" 2>&1
fi
rc=$?
[ -f build/lcd.pgm ] || { echo "check5110: no build/lcd.pgm produced (see $LOG)" >&2; exit 2; }

# A firmware self-reset caught before the budget = FAIL regardless of screen.
if grep -qE "^\[reset\] CATCH reason=" "$LOG"; then
    reason=$(grep -m1 -E "^\[reset\] CATCH reason=" "$LOG")
    echo "FAIL: firmware reset before ${STEPS} steps — ${reason}  (log: $LOG)"
    exit 1
fi
if [ $rc -ne 0 ]; then
    echo "FAIL: emulator exited rc=$rc before classification (log: $LOG)"
    exit 1
fi

md5=$(md5sum build/lcd.pgm | awk '{print $1}')
if [ "$md5" = "$CS_MD5" ]; then
    echo "FAIL: CONTACT SERVICE at ${STEPS} steps (lcd md5 $md5, log: $LOG)"
    exit 1
fi

# Uniform screen = blank (all off) or stuck splash (all on) — no MMI content.
verdict=$(python3 - <<'EOF'
import sys
with open("build/lcd.pgm","rb") as f:
    data = f.read()
# P5: "P5\n84 48\n255\n" + raw bytes
parts = data.split(b"\n", 3)
px = parts[3]
vals = set(px)
if len(vals) == 1:
    print("uniform")
else:
    on = sum(1 for b in px if b < 128)   # dark pixels = lit LCD segments
    print(f"content {on}")
EOF
)
if [ "$verdict" = "uniform" ]; then
    echo "FAIL: uniform screen (blank or stuck splash) at ${STEPS} steps (log: $LOG)"
    exit 1
fi

echo "PASS: MMI content at ${STEPS} steps (${verdict#content } lit px, lcd md5 $md5, log: $LOG)"
exit 0
