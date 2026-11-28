#!/usr/bin/env bash
# check_guardrails.sh — the regression gate for core/HAL refactor work.
#
# Pins the three canonical boots BYTE-IDENTICAL (exact lcd.pgm md5) plus the
# unit suites. Run it before AND after any change to the bus dispatch, the
# peripheral models, the model profiles, or the C54x core. Any drift = stop.
#
#   tools/check_guardrails.sh            # default gates (fast set — see SCOPE CUT below)
#   GATES="3310 5110" tools/check_guardrails.sh   # subset while iterating
#   GATES="test 3310cosim 3410 5110cosim 5510hold 6110cosim 5130cosim 6130cosim 6150cosim 7110cosim 8810cosim 5110icosim 3210cosim 5190cosim 6190cosim 6150boot hotpath native84rom callaudio hlequiet rfbts replay sizecheck snapshot gsmpurity mad2manifest sigresolve" tools/check_guardrails.sh  # FULL set
#
# PROFILES (one selector per DSP backend family; unconditional firmware-free
# gates — archcheck, fwpurity, bridge-hygiene, private-observations,
# tx-provenance — always run regardless of profile):
#   make guard-raw    # HLE raw boots: 3410 5510hold
#   make guard-rom4   # cosim ROM4 holds: 5110cosim 6110cosim 5130cosim 6130cosim 6150cosim 7110cosim 8810cosim 5110icosim 3210cosim 5190cosim 6190cosim + 6150boot handshake
#   make guard-rom6   # cosim ROM6 holds: 3310cosim
#
# The architecture guard (archcheck + checker self-tests, firmware-free) always
# runs first below, regardless of GATES — it is unconditional, never a subset.
# Makefile builds preflight separately; this cheap repeat keeps direct script
# invocation and recursive builds independent, without a bypass flag.
#
# SCOPE CUT (refactor velocity, authorized 2026-09-03): the default set dropped
# the 3410 (33s) and 5110-HLE (4s) boots during the refactor. REINSTATED at
# Phase 13 exit (2026-09-06, compat removal complete): the default set is the
# full boot set again — 3310 + 3410 + 5110 + 5110cosim plus all fast gates.
#
# Baselines pinned 2026-06-12 on commit 183d22f (see git log for context):
#   3410  NHM-2 v5.46 assembled,   plain boot_trace 250M, 0 resets -> standby
#   3310cosim  Factory Reset NR1 v5.79, DSP54_COSIM=1 100M, ordered MDI setup chain
#   5110cosim  same image, DSP54_COSIM=1 50M, organic registration -> standby
#   6110cosim  NSE-3 v5.48 A, DSP54_COSIM=1 50M, registered standby (Telstra) -> standby
# Consolidation 2026-10-25: single strongest guard per model survives — the
# 3310/5110 HLE boots, 5110keys, and the 5510 short boot are dropped;
# 3310cosim, 5110cosim, and 5510hold are the survivors.
#
# ROM4 COSIM GUARD INVENTORY (pinned 2026-10-25, range-bound hold pins —
# staging/latch step WINDOWS, never exact steps; see check_rom4_cosim.py):
#   PINNED (register + hold 0x80 to budget, 0 resets):
#   5130cosim  NSK-1 v5.30, DSP54_COSIM=1 50M,  latch~44.2M win[37M,49M,  lcd 995f4e5390f83e2f9c801bdb7ec221cc
#   6130cosim  NSK-3 v5.61, DSP54_COSIM=1 50M,  latch~44.8M win[38M,49M,  lcd fbe5fc85f9be33708dd41730b1fc817d
#   6150cosim  NSM-1 v5.23, DSP54_COSIM=1 120M, latch~51.2M win[43M,59M,  lcd 921c979bc10eb7d62638bf7b7e6631d7
#   8810cosim  NSE-6 v6.02, DSP54_COSIM=1 120M, latch~53.3M win[45M,62M,  lcd f2678728cea5d45c2c2775b008eceb2e
#   7110cosim  NSE-5 v5.01, DSP54_COSIM=1 150M + nse-5-rom4-nvram.bin sidecar,
#              latch~117.0M headless (user cosim-gui ground truth: 100M),
#              win[85M,130M, lcd b907fc6e89ad545fa62645a7c2e33f97
#   5110icosim NSE-2 v5.53, DSP54_COSIM=1 120M + COBBA_REG5/6=1297/67 pins,
#              stage 0D->02 @15.2M (win[12M,18M]), latch~43.2M win[35M,52M,
#              lcd e9cb87b4e2b66be8ed391d25cd183df4
#   3210cosim  NSE-8 v6.00, DSP54_COSIM=1 150M + profile rf_offchannel_noise,
#              latch~50.2M win[42M,58M, lcd a29602151818e644989129665d31aa73
#              (3 scans, no excursion drop to 150M; sibling ROM4s keep the
#              exact-zero floor — default-on regressed 5110/6110/7110)
#   5190cosim  NSB-1 v6.71, DSP54_COSIM=1 50M, BTS-COMPLETE recipe (no MMI
#              serving watch on this handset): COMPLETE~47.3M win[40M,55M,
#              lcd b1f344e2c47d68d1895f3e424247b3ad, 0 resets
#   6190cosim  NSB-3 v6.13, DSP54_COSIM=1 80M, stage 0D->02 @15.2M
#              win[12M,18M], latch 02->80 @49.5M win[42M,57M,
#              lcd c59602134a87aa873257f29dce0cb096 (held to 80M, 0 resets)
#   TRACKED-KNOWN-BAD (no pass-pin — never green, listed so regressions stay visible):
#   7110-bare (no sidecar): 20x WARM-RESET loop — the sidecar is load-bearing, never drop it
#
# A firmware self-reset fails the gate even if the final screen matches.
#
# Exit code: 0 = all gates pass, 1 = drift/failure, 2 = harness error.

set -uo pipefail
cd "$(dirname "$0")/.."

if [ "$#" -ne 0 ]; then
    echo "Usage: $0" >&2
    exit 2
fi

GATES="${GATES:-test 3310cosim 3410 5110cosim keyedreg 5510hold 6110cosim 5130cosim 6130cosim 6150cosim 7110cosim 8810cosim 5110icosim 3210cosim 5190cosim 6190cosim hotpath native84rom callaudio hlequiet rfbts replay sizecheck snapshot gsmpurity mad2manifest sigresolve}"
FAILED=0

# Scratch dir for gate logs (honors TMPDIR; /tmp may be quota-limited).
GUARD_TMP="${TMPDIR:-/tmp}"

# Exact-match boot gate: plain boot_trace, no resets allowed, pinned lcd md5.
boot_gate() { # name fw steps want_md5 [extra env...]
    local name="$1" fw="$2" steps="$3" want="$4"; shift 4
    local log="${GUARD_TMP}/guard_${name}.log"
    if [ ! -f "$fw" ]; then echo "GUARD $name: HARNESS ERROR — missing firmware: $fw"; return 2; fi
    env "$@" ./build/dct3_boot_trace "$fw" "$steps" > "$log" 2>&1
    local rc=$?
    if [ $rc -ne 0 ]; then
        echo "GUARD $name: FAIL — emulator rc=$rc (log: $log)"; return 1
    fi
    if grep -qE "^\[reset\] CATCH reason=" "$log"; then
        echo "GUARD $name: FAIL — $(grep -cE '^\[reset\] CATCH reason=' "$log") firmware reset(s): $(grep -m1 -E '^\[reset\] CATCH reason=' "$log") (log: $log)"
        return 1
    fi
    local got; got=$(md5sum build/lcd.pgm | awk '{print $1}')
    if [ "$got" != "$want" ]; then
        echo "GUARD $name: FAIL — lcd drift: got $got want $want (log: $log, screen: build/lcd.pgm)"
        return 1
    fi
    echo "GUARD $name: PASS ($steps steps, lcd $got)"
    return 0
}

# Serving-cell sig gate: short boot per wired model, assert the [sigdump]
# resolves mmi_serving_state to the RE-pinned cell (a broken pattern or table
# shows as MISS / wrong address). Images are the ./run-curated picks where
# defined (same fls the GUI boots), else the newest registering library image.
sig_gate() { # name fw want_hex
    local name="$1" fw="$2" want="$3"
    local log="${GUARD_TMP}/guard_sig_${name}.log"
    if [ ! -f "$fw" ]; then echo "GUARD sigresolve:$name: HARNESS ERROR — missing firmware: $fw"; return 2; fi
    ./build/dct3_boot_trace "$fw" 300000 > "$log" 2>&1
    local got; got=$(grep -ao "mmi_serving_state=0x[0-9A-F]*" "$log" | head -1 | sed 's/.*=//')
    if [ "$got" != "$want" ]; then
        echo "GUARD sigresolve:$name: FAIL — serving $got want $want (log: $log)"; return 1
    fi
    echo "GUARD sigresolve:$name: PASS ($got)"
    return 0
}

# Range-bound ROM4 cosim hold gate: DSP54_COSIM=1 boot with RAMWATCH on the
# model's mmi_serving_state byte, then check_rom4_cosim.py asserts the
# 0D->02 staging and 02->80 latch windows, hold-to-budget, and the LCD.
# No exact steps anywhere — a missed window or an early drop fails.
rom4_cosim_gate() { # name fw steps want_md5 serving_addr win02_lo win02_hi latch_lo latch_hi [extra env...]
    local name="$1" fw="$2" steps="$3" want="$4" addr="$5"
    local w02lo="$6" w02hi="$7" wllo="$8" wlhi="$9"; shift 9
    local log="${GUARD_TMP}/guard_${name}.log" check="${GUARD_TMP}/guard_${name}_check.log"
    if [ ! -f "$fw" ]; then echo "GUARD $name: HARNESS ERROR — missing firmware: $fw"; return 2; fi
    env -i PATH="$PATH" LC_ALL=C TMPDIR="$GUARD_TMP" DSP54_COSIM=1 \
        RAMWATCH="$addr" RAMWATCHLEN=1 MDILOG=1 "$@" \
        ./build/dct3_boot_trace "$fw" "$steps" > "$log" 2>&1
    local rc=$?
    if [ $rc -ne 0 ]; then
        echo "GUARD $name: FAIL — emulator rc=$rc (log: $log)"; return 1
    fi
    if python3 tools/guards/check_rom4_cosim.py "$log" --model "$name" \
        --lcd build/lcd.pgm --lcd-md5 "$want" --steps "$steps" \
        --serving-addr "$addr" --win02 "$w02lo" "$w02hi" \
        --win-latch "$wllo" "$wlhi" > "$check" 2>&1; then
        echo "GUARD $name: PASS ($steps steps, $(grep -E '^latch_step=' "$check" | tail -1), lcd $want)"
        return 0
    else
        echo "GUARD $name: FAIL — $(tail -1 "$check") (log: $log)"; return 1
    fi
}

# ROM6 registration pin gate: ./run cosim boot, then assert the servewatch
# latch window, the BTS COMPLETE window, zero firmware resets, a REGISTERED
# final verdict (holds to budget), and the pinned standby LCD. Range-bound,
# never exact steps. No guest state is changed; the trace is read-only.
rom6_registration_gate() { # name model steps latch_lo latch_hi comp_lo comp_hi want_md5 [keyseq]
    local name="$1" model="$2" steps="$3" llo="$4" lhi="$5" clo="$6" chi="$7" want="$8" keyseq="${9:-}"
    local log="${GUARD_TMP}/guard_${name}.log"
    local keyseq_env=()
    # Only export KEYSEQ when a sequence is pinned: an empty-but-set knob would
    # needlessly arm the probe bypass on every gate.
    [ -n "$keyseq" ] && keyseq_env=("KEYSEQ=$keyseq")
    env -i PATH="$PATH" HOME="$HOME" LC_ALL=C TMPDIR="$GUARD_TMP" \
        DSP54_PRIVATE_OBS=1 DSP54_COSIM=1 DSP54_RATIO_NUM=7 DSP54_RATIO_DEN=2 \
        MDILOG=2 DSP54_UNKNOWN_PROFILE_HALT=1 "${keyseq_env[@]}" \
        ./run "$model" boot "$steps" > "$log" 2>&1
    local rc=$?
    if [ $rc -ne 0 ]; then
        echo "GUARD $name: FAIL — emulator rc=$rc (log: $log)"; return 1
    fi
    if grep -qE "^\\[reset\\] +CATCH" "$log"; then
        echo "GUARD $name: FAIL — firmware reset caught (log: $log)"; return 1
    fi
    local latch_step="n/a"
    if [ "$llo" != "0" ] || [ "$lhi" != "0" ]; then
    latch_step=$(grep -a -E "^\\[servewatch\\] 00 -> 01" "$log" | tail -1 | grep -ao "@step [0-9]*" | awk '{print $2}')
        if [ -z "$latch_step" ]; then
            echo "GUARD $name: FAIL — no servewatch latch (log: $log)"; return 1
        fi
        if [ "$latch_step" -lt "$llo" ] || [ "$latch_step" -gt "$lhi" ]; then
            echo "GUARD $name: FAIL — latch at step $latch_step outside window [$llo,$lhi] (log: $log)"; return 1
        fi
    fi
    local complete_step
    complete_step=$(grep -a -E "REG-BTS stage=COMPLETE" "$log" | head -1 | sed -E 's/.*step=([0-9]+).*/\1/')
    if [ -z "$complete_step" ]; then
        echo "GUARD $name: FAIL — no BTS COMPLETE (log: $log)"; return 1
    fi
    if [ "$complete_step" -lt "$clo" ] || [ "$complete_step" -gt "$chi" ]; then
        echo "GUARD $name: FAIL — COMPLETE at step $complete_step outside window [$clo,$chi] (log: $log)"; return 1
    fi
    if ! grep -qa -E "^REG-RESULT final verdict=REGISTERED " "$log"; then
        echo "GUARD $name: FAIL — final verdict not REGISTERED (log: $log)"; return 1
    fi
    local got_md5
    got_md5=$(md5sum build/lcd.pgm | awk '{print $1}')
    if [ "$got_md5" != "$want" ]; then
        echo "GUARD $name: FAIL — LCD md5 is $got_md5; expected $want (log: $log)"; return 1
    fi
    echo "GUARD $name: PASS ($steps steps, latch=$latch_step complete=$complete_step, lcd $want)"
    return 0
}

# BTS-complete ROM4 cosim gate: for handsets with no MMI serving watch (no
# 02->80 edge to window) but a proven BTS-side registration. Asserts the
# BTS COMPLETE step falls inside a calibrated window, zero firmware resets,
# and the pinned standby LCD. No guest state is changed; the trace is read-only.
rom4_bts_complete_gate() { # name fw steps want_md5 win_lo win_hi [extra env...]
    local name="$1" fw="$2" steps="$3" want="$4" wlo="$5" whi="$6"; shift 6
    local log="${GUARD_TMP}/guard_${name}.log"
    if [ ! -f "$fw" ]; then echo "GUARD $name: HARNESS ERROR — missing firmware: $fw"; return 2; fi
    env -i PATH="$PATH" LC_ALL=C TMPDIR="$GUARD_TMP" DSP54_COSIM=1 \
        MDILOG=1 "$@" \
        ./build/dct3_boot_trace "$fw" "$steps" > "$log" 2>&1
    local rc=$?
    if [ $rc -ne 0 ]; then
        echo "GUARD $name: FAIL — emulator rc=$rc (log: $log)"; return 1
    fi
    if grep -qE "^\[reset\] +CATCH" "$log"; then
        echo "GUARD $name: FAIL — firmware reset caught (log: $log)"; return 1
    fi
    local complete_step
    complete_step=$(grep -E "REG-BTS stage=COMPLETE" "$log" | head -1 | sed -E 's/.*step=([0-9]+).*/\1/')
    if [ -z "$complete_step" ]; then
        echo "GUARD $name: FAIL — no BTS COMPLETE (log: $log)"; return 1
    fi
    if [ "$complete_step" -lt "$wlo" ] || [ "$complete_step" -gt "$whi" ]; then
        echo "GUARD $name: FAIL — COMPLETE at step $complete_step outside window [$wlo,$whi] (log: $log)"; return 1
    fi
    local got_md5
    got_md5=$(md5sum build/lcd.pgm | awk '{print $1}')
    if [ "$got_md5" != "$want" ]; then
        echo "GUARD $name: FAIL — LCD md5 is $got_md5; expected $want (log: $log)"; return 1
    fi
    echo "GUARD $name: PASS ($steps steps, complete_step=$complete_step complete_window=[$wlo,$whi], lcd $want)"
    return 0
}

python3 tools/check_fw_addresses.py > ${GUARD_TMP}/guard_fwpurity.log 2>&1 || { echo "GUARD fwpurity: FAIL ($(tail -1 ${GUARD_TMP}/guard_fwpurity.log), see ${GUARD_TMP}/guard_fwpurity.log)"; FAILED=1; }
if [ "$FAILED" = "0" ]; then echo "GUARD fwpurity: PASS ($(tail -1 ${GUARD_TMP}/guard_fwpurity.log))"; fi
python3 tools/check_bridge_header_hygiene.py || { echo "GUARD bridge-hygiene: FAIL"; FAILED=1; }
python3 tools/guards/check_private_observations.py || { echo "GUARD private-observations: FAIL"; FAILED=1; }
python3 tools/guards/check_tx_provenance.py || { echo "GUARD tx-provenance: FAIL"; FAILED=1; }

# Architecture guard (Unit 4): UNCONDITIONAL — runs before the GATES loop and
# is never gated by a GATES subset flag. Firmware-free, no build tree.
if python3 tools/check_architecture.py > ${GUARD_TMP}/guard_archcheck.log 2>&1; then
    echo "GUARD archcheck: PASS ($(tail -1 ${GUARD_TMP}/guard_archcheck.log))"
else
    echo "GUARD archcheck: FAIL ($(tail -1 ${GUARD_TMP}/guard_archcheck.log), see ${GUARD_TMP}/guard_archcheck.log)"
    exit 1
fi
if python3 tests/architecture/run.py > ${GUARD_TMP}/guard_archcheck_test.log 2>&1; then
    echo "GUARD archcheck-test: PASS ($(grep -E '[0-9]+/[0-9]+ fixtures' ${GUARD_TMP}/guard_archcheck_test.log | tail -1))"
else
    echo "GUARD archcheck-test: FAIL (see ${GUARD_TMP}/guard_archcheck_test.log)"; FAILED=1
fi

for g in $GATES; do
    case "$g" in
    test)
        if make -s test > ${GUARD_TMP}/guard_test.log 2>&1; then
            echo "GUARD test: PASS ($(grep -cE 'passed, 0 failed' ${GUARD_TMP}/guard_test.log) suites green)"
        else
            echo "GUARD test: FAIL (see ${GUARD_TMP}/guard_test.log)"; FAILED=1
        fi ;;
    3310cosim)
        # Clean native ROM6 setup boundary (80/14 -> 02 -> 80/33).  This gate
        # does not prove camp, a serving-state latch, or registration.
        guard_3310_root="$(pwd)/.evidence/guard-3310cosim"
        guard_3310_tmp="${guard_3310_root}/tmp"
        guard_3310_swsim="${guard_3310_root}/swsim.swiccfs"
        guard_3310_log="${guard_3310_root}/run.log"
        guard_3310_env="${guard_3310_root}/env.txt"
        guard_3310_rc="${guard_3310_root}/exit-status.txt"
        guard_3310_steps=100000000
        guard_3310_path="${PATH:-/usr/bin:/bin}"
        guard_3310_image="$(pwd)/build/rom6_full_stitched.bin"
        guard_3310_fw="$(pwd)/firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"
        mkdir -p "$guard_3310_tmp" || {
            echo "GUARD 3310cosim: HARNESS ERROR — cannot create $guard_3310_root"
            FAILED=1
            continue
        }
        guard_3310_env_args=(
            "PATH=$guard_3310_path" "LC_ALL=C" "TZ=UTC"
            "TMPDIR=$guard_3310_tmp" "SWSIM_FS_OUT=$guard_3310_swsim"
            "DSP54_COSIM=1" "DSP54_LOG=1" "DSP54_IMAGE=$guard_3310_image"
            "DSP54_RATIO_NUM=7" "DSP54_RATIO_DEN=2"
            "DSP54_PRIVATE_OBS=1" "DSP54_PRIVATE_OBS_AUDIT=1"
            "DSP54_PRIVATE_MUTATION_AUDIT=1" "DSP54_HOST_OBS=1"
            "DSP54_HOST_OBS_AUDIT=1" "RAMWATCH=0x11FD09" "RAMWATCHLEN=1"
            "MDILOG=1"
        )
        env -i "${guard_3310_env_args[@]}" env | sort > "$guard_3310_env"
        env -i "${guard_3310_env_args[@]}" \
            ./build/dct3_boot_trace "$guard_3310_fw" "$guard_3310_steps" \
            2>&1 | tools/cap.sh -m 40 "$guard_3310_log" -- \
            sed -u -E \
                -e '/^\[dsp54\] PORTR pa=0x[0-9A-F]{2} -> 0x[0-9A-F]{4}$/d' \
                -e '/^\[dsp54\] PORTW pa=0x[0-9A-F]{2} val=0x[0-9A-F]{4}$/d'
        # Only raw port-value rows are discarded. Preserve every MDI event,
        # audit, stop/fault/reset marker and both pipeline exit statuses.
        guard_3310_statuses=("${PIPESTATUS[@]}")
        guard_3310_status=${guard_3310_statuses[0]}
        if [ "$guard_3310_status" -eq 0 ]; then
            guard_3310_status=${guard_3310_statuses[1]}
        fi
        printf '%s\n' "$guard_3310_status" > "$guard_3310_rc"
        if [ "$guard_3310_status" -ne 0 ]; then
            echo "GUARD 3310cosim: FAIL — emulator rc=$guard_3310_status (log: $guard_3310_log)"
            FAILED=1
        elif python3 tools/guards/check_registration_setup.py "$guard_3310_log" \
                --model 3310 --steps "$guard_3310_steps" \
                --env-manifest "$guard_3310_env"; then
            echo "GUARD 3310cosim: PASS (native ROM6 setup chain, 100M)"
        else
            echo "GUARD 3310cosim: FAIL — setup-chain contract (log: $guard_3310_log)"
            FAILED=1
        fi ;;
    3310reg)
        # Pinned 2026-10-28: 3310 ROM6 cosim REGISTERS headless. Latch
        # 00->01 @44,942,379, BTS COMPLETE @47,930,064, REGISTERED verdict
        # @48,978,640 holding to budget (step-exact across captures).
        # Windows carry ~+/-15% margin; LCD is the 52M registered standby.
        # Depends on the served-cell BTS observer bootstrap +
        # completion-pinned serving_valid (no SCH host lock on ROM6 DSP).
        rom6_registration_gate 3310reg 3310 52000000 38000000 51000000 41000000 51500000 \
                  d4a5ac956a2671689a62841ba435fe92 || FAILED=1 ;;
    3330reg)
        # Pinned 2026-10-28: 3330 ROM6 cosim REGISTERS headless. Latch
        # 00->01 @6,928,811, BTS COMPLETE @52,963,598, REGISTERED verdict
        # @54,012,174 holding to budget. Range-bound (~+/-15% margins).
        rom6_registration_gate 3330reg 3330 60000000 5800000 8100000 45000000 57000000 \
                  a29602151818e644989129665d31aa73 || FAILED=1 ;;
    3350reg)
        # Pinned 2026-10-28: 3350 ROM6 cosim REGISTERS headless. Latch
        # 00->01 @12,150,048, BTS COMPLETE @54,059,162, REGISTERED verdict
        # @55,107,738 holding to budget. Range-bound (~+/-15% margins).
        rom6_registration_gate 3350reg 3350 60000000 10300000 14000000 46000000 58000000 \
                  d3a69cc70d1427ef2a323aaab75eaf69 || FAILED=1 ;;
    3410reg)
        # Pinned 2026-10-28: 3410 ROM6 cosim REGISTERS headless. Latch
        # 00->01 @31,130,632, BTS COMPLETE @47,324,227, REGISTERED verdict
        # @48,372,803 holding to budget. Range-bound (~+/-15% margins).
        # LCD matches the existing 3410 boot-gate standby hash.
        rom6_registration_gate 3410reg 3410 60000000 26000000 36000000 40000000 55000000 \
                  70558787fc72f875975e230eeda1b0c6 || FAILED=1 ;;
    5510reg)
        # Pinned 2026-10-28: 5510 ROM6 cosim REGISTERS headless. BTS
        # COMPLETE @54,636,961, REGISTERED verdict @55,685,537 holding to
        # budget. servewatch watches the 3310 serving byte, so the latch
        # window is 0 0 (skipped); COMPLETE + verdict + LCD carry the pin.
        rom6_registration_gate 5510reg 5510 60000000 0 0 46000000 58000000 \
                  a29602151818e644989129665d31aa73 || FAILED=1 ;;
    5210reg)
        # Pinned 2026-10-28: 5210 ROM6 cosim REGISTERS headless. BTS
        # COMPLETE @53,310,931, REGISTERED verdict @54,359,507 holding to
        # budget. No servewatch latch on this model (latch 0 0 skipped).
        rom6_registration_gate 5210reg 5210 60000000 0 0 45000000 57000000 \
                  dbfccf0f06d3675e72071257fd56e765 || FAILED=1 ;;
    2100reg)
        # Pinned 2026-10-29: 2100 ROM6 cosim REGISTERS headless. MM
        # procedure-state byte [0x13FBFB] latches 02 at camp (servewatch
        # 01 -> 02 @45,638,382; the 00 -> 01 pattern never fires on this
        # model's two-step cycle, so latch 0 0 skipped). BTS COMPLETE
        # @46,757,361, REGISTERED verdict @47,805,937 holding to budget.
        # LCD is the Telstra standby (same hash as the 3410 standby gate).
        rom6_registration_gate 2100reg 2100 60000000 0 0 41000000 53000000 \
                  70558787fc72f875975e230eeda1b0c6 || FAILED=1 ;;
    8210reg)
        # Pinned 2026-10-28: 8210 ROM6 cosim REGISTERS headless. BTS
        # COMPLETE @52,759,729, REGISTERED verdict @53,808,305 holding to
        # budget. No servewatch latch on this model (latch 0 0 skipped).
        rom6_registration_gate 8210reg 8210 60000000 0 0 45000000 57000000 \
                  a63b217693e878d7bfaa9aed19aa9729 || FAILED=1 ;;
    8250reg)
        # Pinned 2026-10-30: 8250 ROM6 cosim REGISTERS headless with the
        # user-recorded 9x END key sequence (rtc-domain replay of the iaexp
        # gui_keys_20261029_223618.json timeline, row 3 col 0). Plain boot
        # stalls after 2 scans (12M FF, 32M live) with the clock dialog parked
        # and never camps; with the sequence, servewatch cycles 00->02
        # (@12,203,397) then 02->80 (@50,169,990), BTS COMPLETE @53,246,283,
        # REGISTERED verdict holding to budget (bts=9, 0 resets). Latch 0 0
        # skipped (no 00->01 pattern). LCD is the shared standby hash.
        # OPEN: a plain boot should not need keys — the sequence only prevents
        # the post-2-scan stall; the underlying stall mechanism is unrooted.
        rom6_registration_gate 8250reg 8250 70000000 0 0 45000000 61000000 \
                  f2678728cea5d45c2c2775b008eceb2e \
                  "3,0@13866688:216668;3,0@19500031:216668;3,0@30550047:216667;3,0@37700059:216669;3,0@38566726:650002;3,0@56550089:650000;3,0@57416755:1;3,0@63483431:433337;3,0@66300104:1733335" || FAILED=1 ;;
    8850reg)
        # Pinned 2026-10-29: 8850 ROM6 cosim REGISTERS headless on the
        # (EEPROM) curated variant. BTS COMPLETE @45,685,676, REGISTERED
        # verdict @46,734,252 holding to budget (bts=9, 0 resets). Latch
        # 0 0 skipped: this model cycles 00->02 (@12,506,560) then
        # 02->80 (@42,470,455), the 00->01 pattern never fires. FAID was
        # auto-completed 0x0315->0x0318 by the provisioner. (The FuBu
        # full-backup parks at the clock prompt with op56 all-FF.)
        rom6_registration_gate 8850reg 8850 60000000 0 0 39000000 53000000 \
                  f2678728cea5d45c2c2775b008eceb2e || FAILED=1 ;;
    8855reg)
        # Pinned 2026-10-28: 8855 ROM6 cosim REGISTERS headless. BTS
        # COMPLETE @53,369,654, REGISTERED verdict @54,418,230 holding to
        # budget. No servewatch latch on this model (latch 0 0 skipped).
        # LCD matches the 5210 pin (shared standby layout).
        rom6_registration_gate 8855reg 8855 60000000 0 0 45000000 57000000 \
                  dbfccf0f06d3675e72071257fd56e765 || FAILED=1 ;;
    8890reg)
        # Pinned 2026-10-28: 8890 ROM6 cosim REGISTERS headless. BTS
        # COMPLETE @52,953,168, REGISTERED verdict @54,001,744 holding to
        # budget. No servewatch latch on this model (latch 0 0 skipped).
        rom6_registration_gate 8890reg 8890 60000000 0 0 45000000 57000000 \
                  a1ae0f9f848da1873abfeafb922c9c12 || FAILED=1 ;;
    6210reg)
        # Pinned 2026-10-28: 6210 ROM6 cosim REGISTERS headless. BTS
        # COMPLETE @45,601,109, REGISTERED verdict @46,649,685 holding to
        # budget. No servewatch latch on this model (latch 0 0 skipped).
        rom6_registration_gate 6210reg 6210 60000000 0 0 39000000 53000000 \
                  09faefc4d7d4688b037db755c92b7f33 || FAILED=1 ;;
    6250reg)
        # Pinned 2026-10-28: 6250 ROM6 cosim REGISTERS headless. BTS
        # COMPLETE @46,688,565, REGISTERED verdict @47,737,141 holding to
        # budget. No servewatch latch on this model (latch 0 0 skipped).
        rom6_registration_gate 6250reg 6250 60000000 0 0 40000000 54000000 \
                  c9898cb67532841fd17c0adfd9daa5ef || FAILED=1 ;;
    3410)
        # Re-blessed 2026-07-25: the 3410 now REGISTERS. Two rom6 fixes landed — the 0x55
        # blind-band-search responder (it previously stalled forever at the mailbox), and a
        # structural RACH-matcher locator that resolves on v5.46 where the old byte signature
        # did not. Screen went from unregistered standby to registered standby with an
        # operator name; old hash was 5a284ea4d2cfe72792c2c696c598b51f.
        # Re-blessed 2026-09-11 (Telstra identity, MCC 505 / MNC 01): the registered
        # standby operator line now reads "Telstra" (verified glyph-by-glyph from the
        # framebuffer; firmware PLMN table maps 505-01 to Telstra), Menu/Name softkeys,
        # no reset. Old hash was 63700ff1c69b4ef5b36d8500e8135fb3 ("Orange F" on 208-01).
        boot_gate 3410 "firmware/3410/NHM-2/v5.46/Nokia 3410 NHM-2 v5.46 (assembled).fls" 250000000 \
                  70558787fc72f875975e230eeda1b0c6 || FAILED=1 ;;
    5510hold)
        # Re-blessed 2026-10-19: with coherent identity and the EXT-UI
        # daughterboard peer delivering the registration RESP, the v3.53 boot
        # reaches and holds the normal standby/Menu frame through 250M with
        # 0 resets. CONTACT SERVICE / REG TIMEOUT does not appear.
        # NOTE: the [0]=30 media byte is a user-authorized diagnostic shim
        # (unproducible on the wire; firmware-side closure exhaustive — see
        # src/hw/extui/extui.h); retire it on a real-HW BtoB J301 capture.
        # Full keyboard explicitly still out of scope.
        boot_gate 5510hold "firmware/5510/NPM-5/v3.53/Nokia 5510 NPM-5 v3.53 A.fls" 250000000 \
                  1d1dee9bd7e1c4e81b2e13f2f9324788 || FAILED=1 ;;
    5110cosim)
        # Bare native C54x co-sim, factory EEPROM path.  The registration checker
        # pins the raw MCU M2D op=1A observer -> [109B87] 28->2D setup, followed by the
        # firmware-owned [109B7D] 02->80 service latch at its exact PC/step.  The
        # 50M budget reaches the completed organic registration standby screen;
        # it deliberately does not accept an old SI-camp trace or any RAM/firmware
        # poke.
        native_log=${GUARD_TMP}/guard_5110_registration_setup.log
        oracle_log=${GUARD_TMP}/guard_5110_registration_setup_oracle.log
        check_log=${GUARD_TMP}/guard_5110_registration_setup_check.log
        if env -i PATH="$PATH" LC_ALL=C DSP54_COSIM=1 \
           DSP54_PRIVATE_OBS_AUDIT=1 \
           DSP54_PRIVATE_MUTATION_AUDIT=1 \
           DSP54_HOST_OBS_AUDIT=1 \
           RAMWATCH=0x109B7D RAMWATCHLEN=11 MDILOG=1 \
           LOG="$native_log" STEPS=50000000 COSIM=1 \
           tools/guards/cosim_boot.sh > "$oracle_log" 2>&1; then
            if ! grep -q "PRIVATE-OBS-AUDIT count=0" "$native_log"; then
                echo "GUARD 5110cosim: FAIL — private DSP observation reached (see $native_log)"; FAILED=1
            elif ! grep -q "PRIVATE-MUTATION-AUDIT count=0" "$native_log"; then
                echo "GUARD 5110cosim: FAIL — private DSP mutation reached (see $native_log)"; FAILED=1
            elif ! grep -q "HOST-OBS-AUDIT count=0" "$native_log"; then
                echo "GUARD 5110cosim: FAIL — host/BTS cursor observation reached (see $native_log)"; FAILED=1
            elif python3 tools/guards/check_registration_setup.py "$native_log" \
                 --lcd build/lcd.pgm --steps 50000000 > "$check_log" 2>&1; then
                cat "$check_log"
                # Current clean-HEAD reference: service latch at 42,064,653
                # (three source-pinned 50M captures, 2026-10-14). The former
                # 42,064,072 pin was 581 steps early; the A0 source-matched
                # current-tree capture at 42,063,732 was 921 steps early.
                # for provenance.
                # LCD a29602151818e644989129665d31aa73.
                echo "GUARD 5110cosim: PASS (completed organic registration, 50M, lcd a29602151818e644989129665d31aa73)"
            else
                echo "GUARD 5110cosim: FAIL — $(tail -1 "$check_log")"; FAILED=1
            fi
        else
            echo "GUARD 5110cosim: FAIL — $(tail -1 "$oracle_log")"; FAILED=1
        fi ;;
    keyedreg)
        if python3 tools/guards/check_keyed_registration.py --threaded \
            --fixture tests/fixtures/cosim_5110_early_keys_many.json \
            --log-dir "$GUARD_TMP/keyedreg"; then
            echo "GUARD keyedreg: PASS (5110, twelve early digits, parallel W64)"
        else
            echo "GUARD keyedreg: FAIL"; FAILED=1
        fi ;;
    6110cosim)
        # Bare native C54x co-sim, factory EEPROM path.  The NSE-3 MMI keeps its
        # registration state at different RAM than the NSE-1 latch pair, so this
        # gate pins the registered standby screen itself (operator "Telstra" +
        # signal bars, no reset) rather than an exact latch step.  Blessed
        # 2026-09-16 from two deterministic lean 50M runs (same hash twice).
        boot_gate 6110cosim "firmware/6110/NSE-3/v5.48/Nokia 6110 NSE-3 v5.48 A.fls" 50000000 \
                  f2678728cea5d45c2c2775b008eceb2e DSP54_COSIM=1 || FAILED=1 ;;
    5130cosim)
        # NSK-1 v5.30: bare cosim registers + holds (latch 02->80 @0x10A8F9,
        # observed 44,212,050 over two step-exact captures). Range-bound.
        # LCD re-baselined 2026-10-29: AUS 01 registered standby (Register +
        # hold verified); clean-tree A/B reproduces the new hash, so the
        # drift predates the 2100 work.
        rom4_cosim_gate 5130cosim "firmware/5130/NSK-1/v5.30/Nokia 5130 NSK-1 v5.30 A.fls" 50000000 \
                  05ae6a802f25343448ef40085706abcb 0x10A8F9 12000000 18000000 37000000 49000000 || FAILED=1 ;;
    6130cosim)
        # NSK-3 v5.61: bare cosim registers + holds (latch 02->80 @0x10ADF9,
        # observed 44,843,615 over two step-exact captures). Range-bound.
        # LCD re-baselined 2026-10-29: AUS 01 registered standby (Register +
        # hold verified); clean-tree A/B reproduces the new hash, so the
        # drift predates the 2100 work.
        # 2026-11-25: assigned-idle priority over TS0 capture padding changes
        # the initial signal-bar settling. Exact old priority restores the
        # old LCD; current service holds to100M with bars returning. Keep
        # the50M exact LCD and unchanged registration/latch windows strict.
        rom4_cosim_gate 6130cosim "firmware/6130/NSK-3/v5.61/Nokia 6130 NSK-3 v5.61 A.fls" 50000000 \
                  fbe5fc85f9be33708dd41730b1fc817d 0x10ADF9 13000000 19000000 38000000 49000000 || FAILED=1 ;;
    6150cosim)
        # NSM-1 v5.23: bare cosim registers + holds (latch 02->80 @0x10FF26
        # @51,242,998; still staging at 50M, so the budget is 120M). Range-bound.
        rom4_cosim_gate 6150cosim "firmware/6150/NSM-1/v5.23/Nokia 6150 NSM-1 v5.23 A.fls" 120000000 \
                  921c979bc10eb7d62638bf7b7e6631d7 0x10FF26 15000000 21000000 43000000 59000000 || FAILED=1 ;;
    8810cosim)
        # NSE-6 v6.02: bare cosim registers + holds (latch 02->80 @0x11F315
        # @53,347,783; still staging at 50M, so the budget is 120M). Range-bound.
        rom4_cosim_gate 8810cosim "firmware/8810/NSE-6/v6.02/Nokia 8810 NSE-6 v6.02 A.fls" 120000000 \
                  f2678728cea5d45c2c2775b008eceb2e 0x11F315 18000000 25000000 45000000 62000000 || FAILED=1 ;;
    7110cosim)
        # NSE-5 v5.01: cosim registers LATE + holds (latch 02->80 @0x161F2E
        # @117,036,117 headless; user cosim-gui ground truth: 100M — the window
        # covers both with margin, budget 150M). The nse-5-rom4-nvram.bin
        # sidecar is load-bearing: without it the boot warm-resets x20.
        # Range-bound, DSP54_COSIM backend recorded with the pin.
        rom4_cosim_gate 7110cosim "firmware/7110/NSE-5/v5.01/Nokia 7110 NSE-5 v5.01 A.fls" 150000000 \
                  b907fc6e89ad545fa62645a7c2e33f97 0x161F2E 14000000 21000000 85000000 130000000 \
                  EEPROM=firmware/7110/NSE-5/nvram/nse-5-rom4-nvram.bin || FAILED=1 ;;
    5110icosim)
        # NSE-2 v5.53: cosim registers + holds (staging 0D->02 @0x10ABD9
        # @15,172,685, latch 02->80 @43,178,584; COMPLETE @46.2M, held to
        # 120M, 0 resets). The COBBA serial pins are load-bearing (the DSP
        # identity gate needs the 5110i serial: without them no 0D->02 ever)
        # and the NSE-2 sub14/sub15 EEPROM provisioning likewise
        # (eeprom_provision.c NSE-2 rebind; without it the DSP takes the
        # 3E22 idle-3 reject). Range-bound, DSP54_COSIM backend.
        rom4_cosim_gate 5110icosim "firmware/5110i/NSE-2/v5.53/Nokia 5110i NSE-2 v5.53 A.fls" 120000000 \
                  e9cb87b4e2b66be8ed391d25cd183df4 0x10ABD9 12000000 18000000 35000000 52000000 \
                  DSP54_COBBA_REG5=1297 DSP54_COBBA_REG6=67 || FAILED=1 ;;
    3210cosim)
        # NSE-8 v6.00: cosim registers + holds (staging 0D->02 @0x10FCC6
        # @16,244,335, latch 02->80 @50,222,079; COMPLETE @53.3M, held to
        # budget 150M, 0 resets). Requires the profile rf_offchannel_noise
        # bit (off-channel dwells serve noise, not exact-zero IQ — zeros
        # corrupted the ROM's measurement calibration: 7 SEARCH rounds +
        # the 107.19M excursion drop; noise reads dead-air honestly so it
        # tunes back). Range-bound, DSP54_COSIM backend.
        rom4_cosim_gate 3210cosim "firmware/3210/NSE-8/v6.00/Nokia 3210 NSE-8 v6.00 A.fls" 150000000 \
                  a29602151818e644989129665d31aa73 0x10FCC6 13000000 19000000 42000000 58000000 || FAILED=1 ;;
    5190cosim)
        # NSB-1 v6.71: cosim registers at the BTS (COMPLETE @47.3M, LU Accept
        # processed, 0 resets) but the handset exposes no MMI serving watch —
        # RE scan found no known lattice pattern — so the harness verdict
        # stays TIMED_OUT and there is no 02->80 edge to window. Pin on the
        # BTS observer (COMPLETE within [40M,55M]), zero resets, and the
        # standby LCD instead. Range-bound on the COMPLETE step.
        rom4_bts_complete_gate 5190cosim "firmware/5190/NSB-1/v6.71/Nokia 5190 NSB-1 v6.71 A.fls" 50000000 \
                  b1f344e2c47d68d1895f3e424247b3ad 40000000 55000000 || FAILED=1 ;;
    6190cosim)
        # NSB-3 v6.13: cosim registers + holds (staging 0D->02 @0x10AE26
        # @15.2M, latch 02->80 @49.5M; COMPLETE @52.6M, held to budget 80M,
        # 0 resets). The serving cell is the display-struct byte 0x10AE26
        # (struct base 0x10AE0C +0x1A), NOT the dispatch-struct 0x1089E0
        # (ORR-0x80 tail that never fires live headless: 00->40 only).
        # Range-bound, DSP54_COSIM backend.
        rom4_cosim_gate 6190cosim "firmware/6190/NSB-3/v6.13/Nokia 6190 NSB-3 v6.13 A.fls" 80000000 \
                  c59602134a87aa873257f29dce0cb096 0x10AE26 12000000 18000000 42000000 57000000 || FAILED=1 ;;
    6150boot)
        # Bare native C54x co-sim boot handshake only (NOT registration).
        # Pins the MCU DSP-firmware download past the download-era synth
        # probe: a dwell-reseed variant stalled MDI after step 11610733.
        # 20M budget; no LCD pin (boot screen not characterized).
        boot_log=${GUARD_TMP}/guard_6150boot.log
        if [ ! -f "firmware/6150/NSM-1/v5.23/Nokia 6150 NSM-1 v5.23 A.fls" ]; then
            echo "GUARD 6150boot: HARNESS ERROR — missing firmware"; FAILED=1
        elif env -i PATH="$PATH" LC_ALL=C DSP54_COSIM=1 \
             DSP54_UNKNOWN_PROFILE_HALT=1 MDILOG=1 \
             ./build/dct3_boot_trace "firmware/6150/NSM-1/v5.23/Nokia 6150 NSM-1 v5.23 A.fls" \
             20000000 > "$boot_log" 2>&1; then
            if python3 tools/guards/check_6150_boot.py "$boot_log" \
               > ${GUARD_TMP}/guard_6150boot_check.log 2>&1; then
                echo "GUARD 6150boot: PASS (FW download past synth probe, 20M, no reset)"
            else
                echo "GUARD 6150boot: FAIL — $(tail -1 ${GUARD_TMP}/guard_6150boot_check.log)"; FAILED=1
            fi
        else
            echo "GUARD 6150boot: FAIL — emulator rc=$? (log: $boot_log)"; FAILED=1
        fi ;;
    hotpath)
        if python3 tools/guards/check_hotpath_env.py > ${GUARD_TMP}/guard_hotpath.log 2>&1; then
            echo "GUARD hotpath: PASS (RF/C54x environment knobs cached)"
        else
            echo "GUARD hotpath: FAIL — $(tail -1 ${GUARD_TMP}/guard_hotpath.log)"; FAILED=1
        fi ;;
    native84rom)
        if python3 tools/guards/check_native84_rom_contract.py > ${GUARD_TMP}/guard_native84rom.log 2>&1; then
            echo "GUARD native84rom: PASS (ROM ownership and 0x84 candidate shape)"
        else
            echo "GUARD native84rom: FAIL — $(tail -1 ${GUARD_TMP}/guard_native84rom.log)"; FAILED=1
        fi ;;
    callaudio)
        if python3 tools/guards/check_call_audio_boundary.py > ${GUARD_TMP}/guard_callaudio.log 2>&1; then
            echo "GUARD callaudio: PASS (native 5110 call/audio stimulus boundary)"
        else
            echo "GUARD callaudio: FAIL — $(tail -1 ${GUARD_TMP}/guard_callaudio.log)"; FAILED=1
        fi
        # Exercise the GUI launcher's DSP defaults with the display disabled.
        # The SMS legs verify that both call releases leave usable service.
        if python3 tools/guards/check_5110_four_leg.py --out "$GUARD_TMP"; then
            echo "GUARD 5110-four-leg: PASS (both calls and SMS, registered after release, matched speech)"
        else
            echo "GUARD 5110-four-leg: FAIL (see $GUARD_TMP/guard_5110_four_leg.log)"; FAILED=1
        fi
        if python3 tools/guards/check_5110_earpiece.py "$GUARD_TMP"; then
            echo "GUARD 5110-earpiece: PASS (reference speech in both call directions)"
        else
            echo "GUARD 5110-earpiece: FAIL (see $GUARD_TMP/earpiece-{mt,mo})"; FAILED=1
        fi ;;
    replay)
        if tools/check_replay_determinism.sh > ${GUARD_TMP}/guard_replay.log 2>&1; then
            echo "GUARD replay: PASS (native fork-checkpoint determinism)"
        else
            echo "GUARD replay: FAIL — $(tail -1 ${GUARD_TMP}/guard_replay.log)"; FAILED=1
        fi ;;
    hlequiet)
        if python3 tools/guards/check_hle_quiet_contract.py > ${GUARD_TMP}/guard_hlequiet.log 2>&1; then
            echo "GUARD hlequiet: PASS (co-sim owns DSP signals)"
        else
            echo "GUARD hlequiet: FAIL — $(tail -1 ${GUARD_TMP}/guard_hlequiet.log)"; FAILED=1
        fi ;;
    rfbts)
        if python3 tools/guards/check_rf_bts_contract.py > ${GUARD_TMP}/guard_rfbts.log 2>&1; then
            echo "GUARD rfbts: PASS (native RF owns fixed BTS timeline)"
        else
            echo "GUARD rfbts: FAIL — $(tail -1 ${GUARD_TMP}/guard_rfbts.log)"; FAILED=1
        fi ;;
    sizecheck)
        if python3 tools/check_source_size.py > ${GUARD_TMP}/guard_sizecheck.log 2>&1; then
            echo "GUARD sizecheck: PASS (no monolith growth, no oversize new files)"
        else
            echo "GUARD sizecheck: FAIL — $(grep -m1 '^FAIL' ${GUARD_TMP}/guard_sizecheck.log)"; FAILED=1
        fi ;;
    snapshot)
        if tools/check_snapshot_roundtrip.sh > ${GUARD_TMP}/guard_snapshot.log 2>&1; then
            echo "GUARD snapshot: PASS (save/resume transcript-identical)"
        else
            echo "GUARD snapshot: FAIL — $(tail -1 ${GUARD_TMP}/guard_snapshot.log)"; FAILED=1
        fi ;;
    gsmpurity)
        if python3 tools/check_gsm_purity.py > ${GUARD_TMP}/guard_gsmpurity.log 2>&1; then
            echo "GUARD gsmpurity: PASS (protocol packages hardware/DSP/env-clean)"
        else
            echo "GUARD gsmpurity: FAIL — $(tail -1 ${GUARD_TMP}/guard_gsmpurity.log)"; FAILED=1
        fi ;;
    mad2manifest)
        if python3 tools/check_mad2_manifest.py > ${GUARD_TMP}/guard_mad2manifest.log 2>&1; then
            echo "GUARD mad2manifest: PASS ($(tail -1 ${GUARD_TMP}/guard_mad2manifest.log))"
        else
            echo "GUARD mad2manifest: FAIL — $(grep -m1 -v '^mad2 manifest coverage: FAIL' ${GUARD_TMP}/guard_mad2manifest.log)"; FAILED=1
        fi ;;
    sigresolve)
        # All 16 registering models resolve their sig-derived serving cell
        # (pinned 2026-09-16; see model profiles + mad2_sigs.h).
        sig_gate 3210 "firmware/3210/NSE-8/v6.00/Nokia 3210 NSE-8 v6.00 A.fls" 0x10FCC6 || FAILED=1
        sig_gate 3310 "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls" 0x11FD09 || FAILED=1
        sig_gate 3330 "firmware/3330/NHM-6/v4.50/Nokia 3330 NHM-6 v4.50 A (EEPROM).fls" 0x13FC52 || FAILED=1
        sig_gate 3350 "firmware/3350/NHM-9/archive/Nokia 3350 NHM-9 v5.22 A (EEPROM serving).fls" 0x13FC56 || FAILED=1
        sig_gate 3410 "firmware/3410/NHM-2/archive/Nokia 3410 NHM-2 v5.46 (FAID off, cksum fixed).fls" 0x17FC37 || FAILED=1
        sig_gate 5110 "firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls" 0x109B7D || FAILED=1
        sig_gate 5210 "firmware/5210/NSM-5/v5.40/Nokia 5210 NSM-5 v5.40 A (EEPROM).fls" 0x13B4AE || FAILED=1
        sig_gate 6110 "firmware/6110/NSE-3/v5.48/Nokia 6110 NSE-3 v5.48 A.fls" 0x10AAD0 || FAILED=1
        sig_gate 6150 "firmware/6150/NSM-1/v5.23/Nokia 6150 NSM-1 v5.23 A.fls" 0x10FF26 || FAILED=1
        sig_gate 6210 "firmware/6210/NPE-3/v5.56/Nokia 6210 NPE-3 v5.56 A.fls" 0x16FE36 || FAILED=1
        sig_gate 6250 "firmware/6250/NHM-3/v5.00/Nokia 6250 NHM-3 v5.00 A.fls" 0x16E199 || FAILED=1
        sig_gate 7110 "firmware/7110/NSE-5/v5.01/Nokia 7110 NSE-5 v5.01 A.fls" 0x161F2E || FAILED=1
        sig_gate 8210 "firmware/8210/NSM-3/v5.31/Nokia 8210 NSM-3 v5.31 A (EEPROM).fls" 0x136B09 || FAILED=1
        sig_gate 8250 "firmware/8250/NSM-3D/v6.02/Nokia 8250 NSM-3D v6.02 J.fls" 0x12F488 || FAILED=1
        sig_gate 8810 "firmware/8810/NSE-6/v6.02/Nokia 8810 NSE-6 v6.02 A.fls" 0x11F315 || FAILED=1
        sig_gate 8850 "firmware/8850/NSM-2/v5.31/Nokia 8850 NSM-2 v5.31 A (EEPROM).fls" 0x136A6D || FAILED=1 ;;
    *) echo "GUARD: unknown gate '$g' (have: test 3310cosim 3410 5110cosim 5510hold 6110cosim 5130cosim 6130cosim 6150cosim 7110cosim 8810cosim 5110icosim 3210cosim 5190cosim 6190cosim 6150boot hotpath native84rom callaudio hlequiet rfbts replay sizecheck snapshot gsmpurity mad2manifest sigresolve)"; FAILED=1 ;;
    esac
done

if [ $FAILED -ne 0 ]; then echo "GUARDRAILS: FAIL"; exit 1; fi
echo "GUARDRAILS: ALL PASS"
exit 0
