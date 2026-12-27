#!/usr/bin/env bash
# check_guardrails.sh — stock boot and paired native service regression gates.
#
#   tools/check_guardrails.sh            # default gates
#   GATES="3310cosim 5110cosim" tools/check_guardrails.sh   # subset while iterating
#   GATES="test 3310cosim 5110cosim 6110cosim 5130cosim 6130cosim 6150cosim 7110cosim 8810cosim 5110icosim 3210cosim 5190cosim 6190cosim 6150boot hotpath native84rom callaudio nativefourleg hlequiet rfbts replay sizecheck snapshot gsmpurity mad2manifest sigresolve" tools/check_guardrails.sh  # FULL set
#
# PROFILES (one selector per DSP backend family; unconditional firmware-free
# gates — archcheck, fwpurity, bridge-hygiene, private-observations,
# tx-provenance — always run regardless of profile):
#   make native-four-leg-test  # paired stock C54x and HLE v2 services
#   make guard-rom4   # cosim ROM4 holds: 5110cosim 6110cosim 5130cosim 6130cosim 6150cosim 7110cosim 8810cosim 5110icosim 3210cosim 5190cosim 6190cosim + 6150boot handshake
#   make guard-rom5   # NSM-3 v5.21 upload and five ROM5 registration checks
#   make guard-rom6   # cosim ROM6 holds and registration
#
# The architecture guard (archcheck + checker self-tests, firmware-free) always
# runs first below, regardless of GATES — it is unconditional, never a subset.
# Makefile builds preflight separately; this cheap repeat keeps direct script
# invocation and recursive builds independent, without a bypass flag.
#
# Stock boot gates preserve exact LCD hashes and reject unexpected resets.
# The paired native gate covers MO and MT calls and SMS on both DSP backends.
#
# ROM4 holds check staging, service, the full standby display and zero
# resets. The cases below specify the windows and firmware revisions.
# Serial profiles use the factory EEPROM and a 65,000-clock write.
#   5110cosim  NSE-1 v5.30, latch 68.55M, registration complete 72.67M
#   6110cosim  NSE-3 v5.48, latch 57.71M, registration complete 61.82M
#   5130cosim  NSK-1 v5.30, latch 58.10M, registration complete 62.23M
#   6130cosim  NSK-3 v5.61, latch 57.81M, registration complete 61.93M
#   6150cosim  NSM-1 v5.23, latch 59.41M, registration complete 63.54M
#   8810cosim  NSE-6 v6.02, latch 61.57M, registration complete 65.69M
#   7110cosim  NSE-5 v5.01, DSP54_COSIM=1 150M + nse-5-rom4-nvram.bin sidecar,
#              latch~71.0M headless, win[50M,75M], lcd e0f37c9aae97ba54f5dce1ed90203f32
#   5110icosim NSE-2 v5.53, DSP54_COSIM=1 120M, stock COBBA,
#              stage 0D->02 @15.36M (win[12M,18M]), latch~57.84M win[55M,60M],
#              lcd a29602151818e644989129665d31aa73
#   3210cosim  NSE-8 v6.00 with rf_offchannel_noise, latch 58.17M,
#              registration complete 62.28M and held through 150M
#   5190cosim  NSB-1 v6.71, DSP54_COSIM=1 75M, latch~57.2M win[51M,63M],
#              COMPLETE~61.3M win[55M,67M], lcd b1f344e2c47d68d1895f3e424247b3ad
#   6190cosim  NSB-3 v6.13, DSP54_COSIM=1 80M, stage 0D->02 @15.4M
#              win[12M,18M], latch 02->80 @57.3M win[51M,63M], COMPLETE~61.4M win[55M,67M],
#              lcd d2adc38d4cd1862235587c99e7bddf09 (held to 80M, 0 resets)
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

GATES="${GATES:-test 3310cosim 5110cosim keyedreg 6110cosim 5130cosim 6130cosim 6150cosim 7110cosim 8810cosim 5110icosim 3210cosim 5190cosim 6190cosim hotpath native84rom callaudio nativefourleg hlequiet rfbts replay sizecheck snapshot gsmpurity mad2manifest sigresolve}"
FAILED=0

# Keep each guard run under the chosen build scratch directory.
GUARD_TMP="${TMPDIR:-$PWD/tmp}"
mkdir -p -- "$GUARD_TMP" || exit 1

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
        local arfcn=""
        case "$name" in
            6110cosim) arfcn=1 ;;
            5130cosim|6130cosim|5190cosim|6190cosim) arfcn=600 ;;
        esac
        if [[ -n "$arfcn" ]] &&
           { ! grep -Eq "^REG-BTS stage=COMPLETE .* arfcn=$arfcn step=" "$log" ||
             ! grep -Eq "^REG-RESULT final verdict=REGISTERED step=$steps reset_count=0 .* handset_stable=1( |$)" "$log"; }; then
            echo "GUARD $name: FAIL — incomplete registration on ARFCN $arfcn (log: $log)"
            return 1
        fi
        if [[ "$name" = 5190cosim || "$name" = 6190cosim ]]; then
            local complete_step
            complete_step=$(sed -nE 's/^REG-BTS stage=COMPLETE .* step=([0-9]+).*/\1/p' "$log" | head -1)
            if [[ -z "$complete_step" || "$complete_step" -lt 55000000 || "$complete_step" -gt 67000000 ]]; then
                echo "GUARD $name: FAIL — COMPLETE at step $complete_step outside [55M,67M] (log: $log)"
                return 1
            fi
        fi
        echo "GUARD $name: PASS ($steps steps, $(grep -E '^latch_step=' "$check" | tail -1), lcd $want)"
        return 0
    else
        echo "GUARD $name: FAIL — $(tail -1 "$check") (log: $log)"; return 1
    fi
}

# Native registration gate: ./run cosim boot, then assert the servewatch
# latch window, the BTS COMPLETE window, zero firmware resets, a REGISTERED
# final verdict (holds to budget), and the pinned standby LCD. Range-bound,
# never exact steps. No guest state is changed; the trace is read-only.
cosim_registration_gate() { # rom name model steps latch_lo latch_hi comp_lo comp_hi want_md5 [keyseq [run options...]]
    local rom="$1"; shift
    local name="$1" model="$2" steps="$3" llo="$4" lhi="$5" clo="$6" chi="$7" want="$8" keyseq="${9:-}"
    local log="${GUARD_TMP}/guard_${name}.log"
    local keyseq_env=()
    local lcd
    lcd=$(mktemp "$GUARD_TMP/guard_${name}.XXXXXXXX.pgm") || return 1
    # Only export KEYSEQ when a sequence is pinned: an empty-but-set knob would
    # needlessly arm the probe bypass on every gate.
    [ -n "$keyseq" ] && keyseq_env=("KEYSEQ=$keyseq")
    # Use the firmware-programmed PLL and a fresh LCD capture for every board.
    tools/cap.sh -m 32 "$log" -- \
        env -i PATH="$PATH" HOME="$HOME" LC_ALL=C TMPDIR="$GUARD_TMP" \
        DSP54_PRIVATE_OBS=1 DSP54_COSIM=1 LCDOUT="$lcd" SIM_OUT="$lcd.swiccfs" \
        MDILOG=2 DSP54_UNKNOWN_PROFILE_HALT=1 ${keyseq_env[@]+"${keyseq_env[@]}"} \
        ./run "$model" boot "$steps" "${@:10}"
    local rc=$?
    if [ $rc -ne 0 ]; then
        echo "GUARD $name: FAIL — emulator rc=$rc (log: $log)"; return 1
    fi
    # The ROM tag can be the final field of an MDI record.
    if ! grep -aEq "^\[mdi\] .* backend=cosim model=$model rom=$rom([[:space:]]|$)" "$log"; then
        echo "GUARD $name: FAIL — no $model $rom co-simulation trace (log: $log)"; return 1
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
    if ! grep -qa -E "^REG-RESULT final verdict=REGISTERED .*reset_count=0 .*handset_stable=1" "$log"; then
        echo "GUARD $name: FAIL — final verdict not REGISTERED (log: $log)"; return 1
    fi
    local got_md5
    got_md5=$(md5sum "$lcd" | awk '{print $1}')
    if [ "$got_md5" != "$want" ]; then
        echo "GUARD $name: FAIL — LCD md5 is $got_md5; expected $want (log: $log)"; return 1
    fi
    echo "GUARD $name: PASS ($steps steps, latch=$latch_step complete=$complete_step, lcd $want)"
    return 0
}

rom6_registration_gate() {
    cosim_registration_gate rom6 "$@"
}

nsm3_rom5_upload_gate() {
    # The v5.21 library image has only the ROM5 upload. Exercise the real
    # MCU and DSP exchange before user-specific EEPROM settings matter.
    local fw="firmware/8210/NSM-3/v5.21/Nokia 8210 NSM-3 v5.21 A.fls"
    local run_dir log
    run_dir=$(mktemp -d "$GUARD_TMP/guard_8210upload.XXXXXXXX") || return 1
    log="$run_dir/boot.log"
    tools/cap.sh -m 16 "$log" -- \
        env -i PATH="$PATH" HOME="$HOME" LC_ALL=C TMPDIR="$run_dir" \
        SIM_OUT="$run_dir/sim.swiccfs" LCDOUT="$run_dir/lcd.pgm" \
        GSM_LINK=0 MDILOG=1 ROM6_IDENTITY=0 \
        stdbuf -oL -eL ./run fubu boot FW="$fw" FLASHASIC=A1 FLASHCHIP=00B00048 \
        COSIM=1 DSP54_IMAGE=firmware/dsp/rom5/program.be16 DSP54_RF_CELLS=1:-84 4000000 || {
        echo "GUARD 8210upload: FAIL — v5.21 launch failed (log: $log)"; return 1
    }
    if ! awk '
        /^\[mdi\] cosim d2m rcv / && /backend=cosim model=8210 rom=rom5/ {
            replies++
            if ($5 != "op=74") bad=1
            lengths=lengths " " $6
        }
        /^REG-RESULT final .*step=4000000 reset_count=0 / { finished=1 }
        END { exit !(finished && !bad && replies == 3 && lengths == " len=16 len=52 len=2") }
    ' "$log"; then
        echo "GUARD 8210upload: FAIL — v5.21 ROM5 replies or resets (log: $log)"; return 1
    fi
    echo "GUARD 8210upload: PASS (NSM-3 v5.21, three ROM5 replies, zero resets)"
}

dual_rom_registration_gate() { # rom model name
    local rom="$1" model="$2" name="$3" type embedded expected rc=0
    local lo=45000000 hi=57000000 factory=9b7c617612bfc63a3f578e3e230513e5
    local args=()
    if [ "$rom" = rom5 ]; then
        args+=(DSP54_IMAGE=firmware/dsp/rom5/program.be16)
        [ "$model" != 8210 ] || args+=(DSP54_RF_CELLS=1:-84)
    fi
    case "$model" in
        8210) type=NSM-3; embedded=ab558fdd8c3316f212654b8935512e0d ;; # Silent
        8290) type=NSB-7; embedded=067bc024448ac58ef08ebc54b1c8a7d2
              factory=842ed4b16fe04e0994c4e151aca89eeb; lo=40000000 ;;
        8850) type=NSM-2; embedded="$factory"; lo=39000000; hi=53000000 ;;
        8890) type=NSB-6; embedded=a1ae0f9f848da1873abfeafb922c9c12 ;; # time prompt
        *) return 2 ;;
    esac
    # The embedded and factory settings can lead to different standby
    # screens. The same settings must give the same pixels on both DSPs.
    expected="$embedded"
    if [ -f "firmware/$model/$type/nvram/factory-default.bin" ]; then
        cosim_registration_gate "$rom" "$name-embedded" "$model" 60000000 0 0 "$lo" "$hi" \
            "$embedded" "" EEPROM= "${args[@]}" || rc=1
        expected="$factory"
    fi
    cosim_registration_gate "$rom" "$name" "$model" 60000000 0 0 "$lo" "$hi" \
        "$expected" "" "${args[@]}" || rc=1
    return "$rc"
}

python3 tools/check_fw_addresses.py > ${GUARD_TMP}/guard_fwpurity.log 2>&1 || { echo "GUARD fwpurity: FAIL ($(tail -1 ${GUARD_TMP}/guard_fwpurity.log), see ${GUARD_TMP}/guard_fwpurity.log)"; FAILED=1; }
if [ "$FAILED" = "0" ]; then echo "GUARD fwpurity: PASS ($(tail -1 ${GUARD_TMP}/guard_fwpurity.log))"; fi
python3 tools/check_bridge_header_hygiene.py || { echo "GUARD bridge-hygiene: FAIL"; FAILED=1; }
python3 tools/guards/check_private_observations.py || { echo "GUARD private-observations: FAIL"; FAILED=1; }
python3 tools/guards/check_tx_provenance.py || { echo "GUARD tx-provenance: FAIL"; FAILED=1; }

# Architecture guard (Unit 4): UNCONDITIONAL — runs before the GATES loop and
# is never gated by a GATES subset flag. Firmware-free, no build tree.
if python3 tools/check_architecture.py --public-tree > ${GUARD_TMP}/guard_archcheck.log 2>&1; then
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
        guard_3310_root="${GUARD_3310_EVIDENCE_DIR:-$(pwd)/.evidence/guard-3310cosim}"
        guard_3310_tmp="${guard_3310_root}/tmp"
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
            "TMPDIR=$guard_3310_tmp"
            "DSP54_COSIM=1" "DSP54_LOG=1" "DSP54_IMAGE=$guard_3310_image"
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
        # Production ROM6 PLL, cycle grants and MAD2 port waits.
        # Serving latches at 44,883,273 and BTS completes at 48,963,087.
        # The 54M standby LCD includes two battery bars with the BMC-3 defaults.
        rom6_registration_gate 3310reg 3310 54000000 38000000 51000000 41000000 51500000 \
                  f1cc6eb4bcbd430ff416a440c9c4fbea || FAILED=1 ;;
    3330reg)
        # Production ROM6 PLL: serving latch at 9,079,841 and BTS COMPLETE
        # at 54,394,112. The BMC-3 inputs change only the battery pixels.
        rom6_registration_gate 3330reg 3330 60000000 7700000 10500000 45000000 57000000 \
                  d46f013c67aa1d0499c4416ddb8dc348 || FAILED=1 ;;
    3350reg)
        # NHM-9 v5.22. With embedded settings the serving cell latches at
        # 17,217,237 and registration completes at 57,997,895.
        rom6_registration_gate 3350reg 3350 75000000 14500000 20000000 46000000 61000000 \
                  71cabb4cbd670dcdba26161bdb06f077 "" EEPROM= || FAILED=1
        if [ -f firmware/3350/NHM-9/nvram/factory-default.bin ]; then
            # The launcher's verified factory partition has different
            # standby pixels and reaches these events at 7,396,038 and 54,481,830.
            rom6_registration_gate 3350reg-factory 3350 75000000 6000000 9000000 46000000 59000000 \
                      a5be6053b64c98b84b446fac682a3855 || FAILED=1
        fi ;;
    3390reg|3390rom5)
        # NPB-1 v7.16 A with virgin settings. Enter the factory code and
        # press Navi on the actual matrix, including 1 at (1,4).
        npb_rom=rom6
        [ "$g" != 3390rom5 ] || npb_rom=rom5
        cosim_registration_gate "$npb_rom" "$g" 3390 72000000 39000000 45000000 43000000 51000000 \
                  e5b6d9130853557044c643878de9f227 \
                  "1,4@60000000:1150000;1,3@64400000:1150000;4,1@68800000:1150000;2,4@73200000:1150000;2,3@77600000:1150000;4,3@82000000:1150000" \
                  "DSP54_IMAGE=firmware/dsp/$npb_rom/program.be16" \
                  "FW=firmware/3390/NPB-1/v7.16/Nokia 3390 NPB-1 v7.16 A (EEPROM).fls" || FAILED=1 ;;
    3395reg)
        # NPB-1BB v4.03 A with the reset partition. No first-start keystrokes.
        rom6_registration_gate 3395reg 3395 82000000 43000000 50000000 47000000 55000000 \
                  e5b6d9130853557044c643878de9f227 "" GSM_BTS_CIPHER=A5/1 \
                  ROM6_KEY_LO=1 ROM6_KEY_HI=0 || FAILED=1 ;;
    3410reg)
        # Production ROM6 PLL: serving latch at 34,641,281 and BTS COMPLETE
        # at 55,963,436. The BMC-3 inputs change only the battery pixels.
        rom6_registration_gate 3410reg 3410 60000000 26000000 36000000 40000000 58500000 \
                  f3912891795fca09c56aacc356773f2a || FAILED=1 ;;
    5510reg)
        # NPM-5 v3.50. Keep the original embedded-EEPROM timing even
        # when the launcher can also select a local factory partition.
        npm5_lcd=d46f013c67aa1d0499c4416ddb8dc348
        rom6_registration_gate 5510reg 5510 60000000 0 0 46000000 58000000 \
                  "$npm5_lcd" "" EEPROM= MU4_DIR= || FAILED=1
        if [ -f firmware/5510/NPM-5/nvram/factory-default.bin ]; then
            # Factory settings delay the first survey by about 22M steps.
            rom6_registration_gate 5510reg-factory 5510 80000000 0 0 70000000 77000000 \
                      "$npm5_lcd" "" MU4_DIR= || FAILED=1
            # With MU4 disconnected the handset later powers off. Check
            # sustained service with its music board and a fresh RAM-only NAND.
            mu4=firmware/5510/NPM-5/dsp/mu4/R061
            if [ -f "$mu4/ResidentBoot.bin" ] && [ -f "$mu4/FactoryNAND.pages.bin" ]; then
                rom6_registration_gate 5510reg-mu4 5510 104000000 0 0 70000000 77000000 \
                          "$npm5_lcd" || FAILED=1
                mu4_log="$GUARD_TMP/guard_5510reg-mu4.log"
                if ! grep -aq '^\[mu4-mcbsp2\].* U301->U101 ' "$mu4_log" ||
                   ! grep -aq '^\[mu4-mcbsp2\].* U101->U301 ' "$mu4_log"; then
                    echo "GUARD 5510reg-mu4: FAIL — missing music DSP request or reply"
                    FAILED=1
                elif grep -aq '^REG-RESULT .*verdict=LOST_SERVICE' "$mu4_log"; then
                    echo "GUARD 5510reg-mu4: FAIL — lost service with the board attached"
                    FAILED=1
                fi
            fi
        fi ;;
    5210reg)
        # NSM-5 v5.40. The embedded and factory settings differ on screen.
        rom6_registration_gate 5210reg 5210 60000000 0 0 45000000 57000000 \
                  1b914d4add54d74c9acaed26789f0de5 "" EEPROM= || FAILED=1
        if [ -f firmware/5210/NSM-5/nvram/factory-default.bin ]; then
            rom6_registration_gate 5210reg-factory 5210 60000000 0 0 45000000 57000000 \
                      9b7c617612bfc63a3f578e3e230513e5 || FAILED=1
        fi ;;
    2100reg)
        # NAM-2 v5.84 reaches registration at 56.4M steps with the
        # embedded settings and 49.5M with the factory partition.
        rom6_registration_gate 2100reg 2100 60000000 0 0 53000000 58000000 \
                  c9682f6bc17ecc8a26dbab141f5b341a "" EEPROM= || FAILED=1
        if [ -f firmware/2100/NAM-2/nvram/factory-default.bin ]; then
            rom6_registration_gate 2100reg-factory 2100 60000000 0 0 48000000 51000000 \
                      c9682f6bc17ecc8a26dbab141f5b341a || FAILED=1
        fi ;;
    8210upload)
        nsm3_rom5_upload_gate || FAILED=1 ;;
    8210reg|8290reg|8850reg|8890reg)
        dual_rom_registration_gate rom6 "${g%reg}" "$g" || FAILED=1 ;;
    8210rom5|8290rom5|8850rom5|8890rom5)
        dual_rom_registration_gate rom5 "${g%rom5}" "$g" || FAILED=1 ;;
    8250reg)
        # A clean boot registers at the time prompt without keys.
        # Keep the recorded nine END presses as a separate standby check.
        rom6_registration_gate 8250plain 8250 70000000 0 0 45000000 61000000 \
                  6db2c2860ab295126bb10483aca93c06 || FAILED=1
        rom6_registration_gate 8250reg 8250 70000000 0 0 45000000 61000000 \
                  9b7c617612bfc63a3f578e3e230513e5 \
                  "3,0@13866688:216668;3,0@19500031:216668;3,0@30550047:216667;3,0@37700059:216669;3,0@38566726:650002;3,0@56550089:650000;3,0@57416755:1;3,0@63483431:433337;3,0@66300104:1733335" || FAILED=1 ;;
    8855reg)
        # Net Monitor shares the 5210 layout and receive level.
        rom6_registration_gate 8855reg 8855 60000000 0 0 45000000 57000000 \
                  1b914d4add54d74c9acaed26789f0de5 || FAILED=1 ;;
    6210reg)
        # The 96x60 display omits five previously padded blank rows.
        rom6_registration_gate 6210reg 6210 60000000 0 0 39000000 53000000 \
                  b114d4476dbafce99c2b689d17bf3bb8 || FAILED=1 ;;
    6250reg)
        # Same padding change as 6210. Only the battery bars change on screen.
        rom6_registration_gate 6250reg 6250 60000000 0 0 40000000 54000000 \
                  fa4115b4cbdf6d8d14868c4685fd1e0d || FAILED=1 ;;
    5110cosim)
        # NSE-1 v5.30. The longer power scan moves service to 57.33M
        # and registration to 61.45M. Keep the exact service PC and step.
        steps=75000000
        native_log=${GUARD_TMP}/guard_5110_registration_setup.log
        oracle_log=${GUARD_TMP}/guard_5110_registration_setup_oracle.log
        check_log=${GUARD_TMP}/guard_5110_registration_setup_check.log
        if env -i PATH="$PATH" LC_ALL=C TMPDIR="$GUARD_TMP" DSP54_COSIM=1 \
           DSP54_PRIVATE_OBS_AUDIT=1 \
           DSP54_PRIVATE_MUTATION_AUDIT=1 \
           DSP54_HOST_OBS_AUDIT=1 \
           RAMWATCH=0x109B7D RAMWATCHLEN=11 MDILOG=1 \
           LOG="$native_log" STEPS="$steps" COSIM=1 \
           tools/guards/cosim_boot.sh > "$oracle_log" 2>&1; then
            if ! grep -q "PRIVATE-OBS-AUDIT count=0" "$native_log"; then
                echo "GUARD 5110cosim: FAIL — private DSP observation reached (see $native_log)"; FAILED=1
            elif ! grep -q "PRIVATE-MUTATION-AUDIT count=0" "$native_log"; then
                echo "GUARD 5110cosim: FAIL — private DSP mutation reached (see $native_log)"; FAILED=1
            elif ! grep -q "HOST-OBS-AUDIT count=0" "$native_log"; then
                echo "GUARD 5110cosim: FAIL — host/BTS cursor observation reached (see $native_log)"; FAILED=1
            elif python3 tools/guards/check_registration_setup.py "$native_log" \
                 --lcd build/lcd.pgm --steps "$steps" > "$check_log" 2>&1; then
                cat "$check_log"
                echo "GUARD 5110cosim: PASS (completed organic registration, $steps steps, lcd a29602151818e644989129665d31aa73)"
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
        rom4_cosim_gate 6110cosim "firmware/6110/NSE-3/v5.48/Nokia 6110 NSE-3 v5.48 A.fls" 75000000 \
                  f2678728cea5d45c2c2775b008eceb2e 0x10AAD0 13000000 17000000 55000000 60000000 || FAILED=1 ;;
    5130cosim)
        # The last gain write lands inside the SCH burst on this setup.
        # Check that the DSP recovers and registers on the correct carrier.
        rom4_cosim_gate 5130cosim "firmware/5130/NSK-1/v5.30/Nokia 5130 NSK-1 v5.30 A.fls" 65000000 \
                  05ae6a802f25343448ef40085706abcb 0x10A8F9 12000000 18000000 55000000 60000000 || FAILED=1 ;;
    6130cosim)
        rom4_cosim_gate 6130cosim "firmware/6130/NSK-3/v5.61/Nokia 6130 NSK-3 v5.61 A.fls" 65000000 \
                  859047d9a613406f59ce4ffc1cf2e941 0x10ADF9 13000000 19000000 55000000 60000000 || FAILED=1 ;;
    6150cosim)
        rom4_cosim_gate 6150cosim "firmware/6150/NSM-1/v5.23/Nokia 6150 NSM-1 v5.23 A.fls" 120000000 \
                  f2678728cea5d45c2c2775b008eceb2e 0x10FF26 15000000 21000000 57000000 62000000 || FAILED=1 ;;
    8810cosim)
        rom4_cosim_gate 8810cosim "firmware/8810/NSE-6/v6.02/Nokia 8810 NSE-6 v6.02 A.fls" 120000000 \
                  f2678728cea5d45c2c2775b008eceb2e 0x11F315 18000000 25000000 45000000 62000000 || FAILED=1 ;;
    7110cosim)
        # NSE-5 v5.01: latch 02->80 at 71.0M and hold to 150M. The
        # archived and clean partitions have the same standby display.
        # The nse-5-rom4-nvram.bin sidecar is required for this fixture.
        fw="firmware/7110/NSE-5/v5.01/Nokia 7110 NSE-5 v5.01 A.fls"
        eeprom="firmware/7110/NSE-5/nvram/nse-5-rom4-nvram.bin"
        rom4_cosim_gate 7110cosim "$fw" 150000000 \
                  e0f37c9aae97ba54f5dce1ed90203f32 0x161F2E 14000000 21000000 50000000 75000000 \
                  EEPROM="$eeprom" || FAILED=1
        # On the same sidecar the threaded run releases at 77.28M and
        # completes registration at 79.35M. Check the first completion
        # and require at least another 3M steps of stable service.
        log="${GUARD_TMP}/guard_7110_threaded_cipher.log"
        if tools/cap.sh -m 8 "$log" -- env -i PATH="$PATH" LC_ALL=C TMPDIR="$GUARD_TMP" \
                DSP54_COSIM=1 DSP54_EXEC=threaded DSP54_THREAD_SCHED=parallel \
                DSP54_THREAD_WINDOW=64 DSP54_UNKNOWN_PROFILE_HALT=1 \
                GSM_BTS_CIPHER=A5/1 MDILOG=1 EEPROM="$eeprom" \
                LCDOUT="${log%.log}.pgm" SIM_OUT="${log%.log}.swiccfs" \
                ./build/dct3_boot_trace "$fw" 85000000 &&
            grep -qF 'SRES-VERIFIED-CMC-QUEUED' "$log" &&
            grep -qF 'CIPHER-COMPLETE-DECODED' "$log" &&
            grep -qE 'd2m rcv op=80 .*060D00' "$log" &&
            awk -F ' step=' '/^REG-BTS stage=COMPLETE / {
                                step = $2 + 0; channel = $0 ~ / arfcn=1 step=/; exit
                            }
                            END { exit (!channel || step < 65000000 || step > 82000000) }' "$log" &&
            ! grep -qE '^REG-RESULT .*verdict=LOST_SERVICE' "$log" &&
            grep -qE '^REG-RESULT final verdict=REGISTERED step=85000000 reset_count=0 .* handset_stable=1( |$)' "$log"; then
            echo "GUARD 7110-threaded-cipher: PASS (A5/1 registration, release and idle)"
        else
            echo "GUARD 7110-threaded-cipher: FAIL (log: $log)"; FAILED=1
        fi ;;
    5110icosim)
        # NSE-2 v5.53: the default COBBA identity and provisioned EEPROM
        # must agree for stock co-simulation to register without lab pins.
        rom4_cosim_gate 5110icosim "firmware/5110i/NSE-2/v5.53/Nokia 5110i NSE-2 v5.53 A.fls" 120000000 \
                  a29602151818e644989129665d31aa73 0x10ABD9 12000000 18000000 55000000 60000000 || FAILED=1 ;;
    3210rom6)
        # Both secondary uploads use the external 24C128 and SUMMA.
        # Exercise the normal A2 selection and the explicit A1 override.
        for version in 6.00 5.36; do
            board_args=()
            if [ "$version" = 5.36 ]; then board_args+=(FLASHASIC=A1); fi
            rom6_registration_gate "3210rom6-$version" 3210 90000000 0 0 59500000 65500000 \
                a29602151818e644989129665d31aa73 "" "VER=$version" \
                DSP54_IMAGE=firmware/dsp/rom6/program.be16 DSP54_RF_CELLS=1:-84 \
                "${board_args[@]}" || FAILED=1
        done ;;
    3210cosim)
        # Keep the board's vacant-channel noise and the full 150M hold.
        # The previous zero-input control lost service around 107M.
        rom4_cosim_gate 3210cosim "firmware/3210/NSE-8/v6.00/Nokia 3210 NSE-8 v6.00 A.fls" 150000000 \
                  a29602151818e644989129665d31aa73 0x10FCC6 13000000 19000000 55000000 60000000 || FAILED=1 ;;
    5190cosim)
        # Both NSB builds complete around 61M on the measured Timer0 clock
        # with either the original or the ten-slot EEPROM layout.
        rom4_cosim_gate 5190cosim "firmware/5190/NSB-1/v6.71/Nokia 5190 NSB-1 v6.71 A.fls" 75000000 \
                  b1f344e2c47d68d1895f3e424247b3ad 0x10AF46 12000000 18000000 51000000 63000000 || FAILED=1 ;;
    6190cosim)
        # NSB-3 v6.13 holds until 80M. The serving cell is the display-struct byte 0x10AE26
        # (struct base 0x10AE0C +0x1A), NOT the dispatch-struct 0x1089E0
        # (ORR-0x80 tail that never fires live headless: 00->40 only).
        # Range-bound, DSP54_COSIM backend.
        rom4_cosim_gate 6190cosim "firmware/6190/NSB-3/v6.13/Nokia 6190 NSB-3 v6.13 A.fls" 80000000 \
                  d2adc38d4cd1862235587c99e7bddf09 0x10AE26 12000000 18000000 51000000 63000000 || FAILED=1 ;;
    6150boot)
        # Bare native C54x co-sim boot handshake only (NOT registration).
        # Pins the MCU DSP-firmware download past the download-era synth
        # probe: a dwell-reseed variant stalled MDI after step 11610733.
        # The next stock op=1A arrives at 20.16M with cycle-granted DSP timing.
        boot_log=${GUARD_TMP}/guard_6150boot.log
        if [ ! -f "firmware/6150/NSM-1/v5.23/Nokia 6150 NSM-1 v5.23 A.fls" ]; then
            echo "GUARD 6150boot: HARNESS ERROR — missing firmware"; FAILED=1
        elif env -i PATH="$PATH" LC_ALL=C TMPDIR="$GUARD_TMP" DSP54_COSIM=1 \
             DSP54_UNKNOWN_PROFILE_HALT=1 MDILOG=1 \
             ./build/dct3_boot_trace "firmware/6150/NSM-1/v5.23/Nokia 6150 NSM-1 v5.23 A.fls" \
             21000000 > "$boot_log" 2>&1; then
            if python3 tools/guards/check_6150_boot.py "$boot_log" \
               > ${GUARD_TMP}/guard_6150boot_check.log 2>&1; then
                echo "GUARD 6150boot: PASS (FW download past synth probe, 21M, no reset)"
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
        if python3 tools/guards/check_native84_program.py > ${GUARD_TMP}/guard_native84rom.log 2>&1; then
            echo "GUARD native84rom: PASS (ROM4 matches the program verified for 0x84)"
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
            echo "GUARD 5110-four-leg: PASS (both calls and SMS, registered after release, handset and handsfree speech)"
        else
            echo "GUARD 5110-four-leg: FAIL (see $GUARD_TMP/guard_5110_four_leg*.log)"; FAILED=1
        fi
        if python3 tools/guards/check_5110_earpiece.py "$GUARD_TMP"; then
            echo "GUARD 5110-earpiece: PASS (reference audio in both call directions)"
        else
            echo "GUARD 5110-earpiece: FAIL (see $GUARD_TMP/earpiece-{mt,mo})"; FAILED=1
        fi ;;
    nativefourleg)
        if ! out=$(mktemp -d "${GUARD_TMP}/native-four-leg.XXXXXXXX"); then
            echo "GUARD nativefourleg: HARNESS ERROR — could not create capture directory"
            FAILED=1
        elif python3 tools/guards/check_native_four_leg.py \
                 --jobs "${GUARD_NATIVE_FOUR_LEG_JOBS:-4}" \
                 --binary build/dct3_boot_trace_gui --out "$out"; then
            echo "GUARD nativefourleg: PASS (3310 and 6150 on stock C54x and HLE v2)"
        else
            echo "GUARD nativefourleg: FAIL (see $out)"
            FAILED=1
        fi ;;
    replay)
        if ! out=$(mktemp -d "${GUARD_TMP}/hle-v2-checkpoint.XXXXXXXX"); then
            echo "GUARD replay: HARNESS ERROR — could not create capture directory"
            FAILED=1
        elif python3 tests/test_hle_v2_checkpoint_replay.py \
                 --binary build/dct3_boot_trace --out "$out"; then
            echo "GUARD replay: PASS (independent HLE v2 snapshot continuations)"
        else
            echo "GUARD replay: FAIL (see $out)"
            FAILED=1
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
    *) echo "GUARD: unknown gate '$g' (have: test 3310cosim 5110cosim 6110cosim 5130cosim 6130cosim 6150cosim 7110cosim 8810cosim 5110icosim 3210cosim 5190cosim 6190cosim 6150boot hotpath native84rom callaudio nativefourleg hlequiet rfbts replay sizecheck snapshot gsmpurity mad2manifest sigresolve)"; FAILED=1 ;;
    esac
done

if [ $FAILED -ne 0 ]; then echo "GUARDRAILS: FAIL"; exit 1; fi
echo "GUARDRAILS: ALL PASS"
exit 0
