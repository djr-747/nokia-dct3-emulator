# Native build for the DCT3 Android front-end (Nokia 3410 only — see
# src/models/model.c's DCT3_MODEL_3410_ONLY registry).
#
# Links the repo's own C core + machine composition root + relocated hardware/
# GSM/DSP packages + shared fault/recovery harness + mGBA ARM interpreter,
# unmodified, against dct3_engine.c (the Android driver loop) and dct3_jni.c
# (the thin JNI wrapper). This is the 3410-HLE composition: the shared 3410
# profile + the MAD2_SIGS table only — not the other 25 phone profiles and not
# the C54x DSP co-sim (src/dsp/c54x/), which only the serial-bus profiles
# (5110/6110/3210/7110) need; the 3410 uses the HLE DSP.
#
# The source lists below mirror mk/components/{native,gsm}.mk (NAT_CORE,
# NAT_MACHINE, NAT_MAD2, NAT_MAD2_DSP, NAT_HARNESS, NAT_SERVICES, GSM_L1/L2/L3/
# BTS) with exactly three documented deltas: NAT_MODELS trimmed to the 3410
# profile (+ model registry + sig table), the C54x backend excluded per the
# paragraph above (dct3_c54x_stub.c covers its one link reference — see that
# file), and src/harness/snapshot.c excluded (needs the C54x bridge + swsim —
# see DCT3_HARNESS_SRCS). They are NOT a second hand-maintained graph:
# android/check_android_closure.py cross-checks every entry against those
# manifests and fails on drift (run it after touching either side).
cmake_minimum_required(VERSION 3.22)
project(dct3jni C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

# android/app/src/main/cpp -> repo root (this module lives inside the main repo,
# not against an external checkout).
get_filename_component(EMU_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../../.." ABSOLUTE)

if(NOT EXISTS "${EMU_ROOT}/src/core/dct3_core.c")
    message(FATAL_ERROR "repo root not found at ${EMU_ROOT} — this CMakeLists.txt expects to live at android/app/src/main/cpp/ inside the nokia-dct3-emulator repo")
endif()

# --- 3410-HLE composition (mirrors mk/components/*.mk; see header comment) ---
set(DCT3_CORE_SRCS
    "${EMU_ROOT}/src/core/dct3_core.c"
    "${EMU_ROOT}/src/core/dct3_debug_stub.c"
)

# Composition root: Dct3Machine owns the whole handset (refactor Phase 10.5).
set(DCT3_MACHINE_SRCS
    "${EMU_ROOT}/src/machine/machine.c"
    "${EMU_ROOT}/src/machine/dsp_image_selection.c"
    "${EMU_ROOT}/src/machine/scheduler.c"
)

# Hardware + radio + BTS-session + scenario packages (NAT_MAD2 in native.mk).
set(DCT3_HW_SRCS
    "${EMU_ROOT}/src/hw/cobba/cobba.c"
    "${EMU_ROOT}/src/machine/cobba_snapshot.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_ledger.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tx.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tx_monitor.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tx_coded.c"
    "${EMU_ROOT}/src/harness/diagnostics/tx_trace.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_synth.c"
    "${EMU_ROOT}/src/harness/p1_stream.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tch_fill.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_sacch_dl.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_native.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tx_sched.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tx_receive.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_sdcch_dl.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_facch_dl.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_rach.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_page.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_assigned_idle.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_ua.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_ded.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_svc.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_capture.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_sync.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_latch.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_tx_service.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_sync.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_traffic.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_sch.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_config.c"
    "${EMU_ROOT}/src/harness/diagnostics/contract.c"
    "${EMU_ROOT}/src/host/audio.c"
    "${EMU_ROOT}/src/models/eeprom_blobs.c"
    "${EMU_ROOT}/src/hw/eeprom/ext_eeprom.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_call_adapter.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_call_caller_id.c"
    "${EMU_ROOT}/src/harness/mixed_chain.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mo_call_adapter.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mo_call_rf.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mo_sms_adapter.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mt_sms_adapter.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mt_sms_retry.c"
    "${EMU_ROOT}/src/hw/mad2/bus.c"
    "${EMU_ROOT}/src/hw/eeprom/eeprom.c"
    "${EMU_ROOT}/src/hw/ccont/ccont.c"
    "${EMU_ROOT}/src/hw/flash/flash.c"
    "${EMU_ROOT}/src/hw/keypad/keypad.c"
    "${EMU_ROOT}/src/hw/display/display.c"
    "${EMU_ROOT}/src/hw/mbus/mbus.c"
    "${EMU_ROOT}/src/hw/sim/sim.c"
    "${EMU_ROOT}/src/hw/mad2/timer.c"
    "${EMU_ROOT}/src/harness/d2m_observe.c"
    "${EMU_ROOT}/src/harness/nse1_capture.c"
    "${EMU_ROOT}/src/host/pcm_input.c"
    "${EMU_ROOT}/src/host/pcm_loopback.c"
)

# DSP/HLE + MDI transport + data-call hosts (NAT_MAD2_DSP in native.mk).
set(DCT3_DSP_SRCS
    "${EMU_ROOT}/src/dsp/mdi/mdi_transport.c"
    "${EMU_ROOT}/src/dsp/mdi/mdi_gsm.c"
    "${EMU_ROOT}/src/dsp/hle/hle_compat.c"
    "${EMU_ROOT}/src/dsp/hle/rom4.c"
    "${EMU_ROOT}/src/dsp/hle/rom6.c"
    "${EMU_ROOT}/src/dsp/hle/tone.c"
    "${EMU_ROOT}/src/dsp/mdi/mdi_queue.c"
    "${EMU_ROOT}/src/dsp/mdi/mdi_trace.c"
    "${EMU_ROOT}/src/host/ppp.c"
    "${EMU_ROOT}/src/host/rlp.c"
    "${EMU_ROOT}/src/host/wap.c"
    "${EMU_ROOT}/src/host/wap_gateway.c"
)

# Shared harness: fault/recovery orchestration + instruments (NAT_HARNESS minus
# src/harness/snapshot.c — the snapshot service calls into the native C54x bridge
# (mad2_dsp_c54x_ensure_init) and the swsim backend, neither of which this HLE-only
# composition links; the Android frontend never snapshots. Same rationale as the
# Makefile's NATIVE_ONLY_SRCS wasm exclusion. Documented delta #3; the drift check
# enforces it (snapshot.c must stay ABSENT here)).
set(DCT3_HARNESS_SRCS
    "${EMU_ROOT}/src/harness/dsp_image_request.c"
    "${EMU_ROOT}/src/harness/dsp_machine_init.c"
    "${EMU_ROOT}/src/harness/diagnostics/diag.c"
    "${EMU_ROOT}/src/harness/difftrace.c"
    "${EMU_ROOT}/src/harness/fault.c"
    "${EMU_ROOT}/src/harness/heap_shadow.c"
    "${EMU_ROOT}/src/harness/runloop.c"
    "${EMU_ROOT}/src/harness/seccode.c"
    "${EMU_ROOT}/src/harness/telemetry.c"
    "${EMU_ROOT}/src/harness/rf_trace.c"
)

# Pure GSM protocol packages (GSM_L1/L2/L3/BTS in gsm.mk).
set(DCT3_GSM_SRCS
    "${EMU_ROOT}/src/gsm/l1/gsm_agch.c"
    "${EMU_ROOT}/src/gsm/l1/gsm_dl.c"
    "${EMU_ROOT}/src/gsm/l1/gsm_pch.c"
    "${EMU_ROOT}/src/gsm/l1/gsm_rach.c"
    "${EMU_ROOT}/src/gsm/l1/gsm_ul.c"
    "${EMU_ROOT}/src/gsm/l2/gsm_ua.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_call.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mm.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mo_call.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mo_sms.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mt_call.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mt_sms.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_sms.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_sms_loopback.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_si.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_air.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_clock.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_hle.c"
)

# Standalone services (NAT_SERVICES in native.mk).
set(DCT3_SERVICES_SRCS
    "${EMU_ROOT}/src/services/cobba_serial.c"
    "${EMU_ROOT}/src/services/dct3_calcul.c"
    "${EMU_ROOT}/src/services/eeprom_provision.c"
    "${EMU_ROOT}/src/services/identity_provision.c"
    "${EMU_ROOT}/src/services/rom6_identity.c"
    "${EMU_ROOT}/src/services/rom6_identity_refresh.c"
)

# Models: NAT_MODELS trimmed to the 3410 (registry + profile + sig table).
# eeprom_blobs.c lives in DCT3_HW_SRCS (same as native.mk).
set(DCT3_MODEL_SRCS
    "${EMU_ROOT}/src/models/sha1.c"
    "${EMU_ROOT}/src/models/dsp_image_catalog.c"
    "${EMU_ROOT}/src/models/model.c"
    "${EMU_ROOT}/src/models/3410/profile.c"
    "${EMU_ROOT}/src/models/mad2_sigs.c"
)

# Host-side SIM bridge (tools/, same as the native TRACE_SRCS). tools/mbus_bridge.c
# is deliberately excluded: it is a host-pty serial harness the Android frontend
# never drives (same as the pre-relocation build, which never linked it).
set(DCT3_TOOL_SRCS
    "${EMU_ROOT}/tools/sim_bridge.c"
)

file(GLOB MGBA_SRCS "${EMU_ROOT}/third_party/mgba-arm/src/arm/*.c")

add_library(dct3jni SHARED
    dct3_jni.c
    dct3_engine.c
    dct3_c54x_stub.c   # Android-owned fail-closed stub, not part of mk/components
    ${DCT3_CORE_SRCS}
    ${DCT3_MACHINE_SRCS}
    ${DCT3_HW_SRCS}
    ${DCT3_DSP_SRCS}
    ${DCT3_HARNESS_SRCS}
    ${DCT3_GSM_SRCS}
    ${DCT3_SERVICES_SRCS}
    ${DCT3_MODEL_SRCS}
    ${DCT3_TOOL_SRCS}
    ${MGBA_SRCS}
)

target_include_directories(dct3jni PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${EMU_ROOT}/src"
    "${EMU_ROOT}/third_party/mgba-arm/include"
    "${EMU_ROOT}/tools"
)

# Selects the single-model registry in src/models/model.c (see the edit there) — the
# ONLY nokia-dct3-emulator source change this app required.
target_compile_definitions(dct3jni PRIVATE DCT3_MODEL_3410_ONLY)

# Perf: this interpreter is CPU-bound on a weak armeabi-v7a SoC (QCM2290) — measured
# on-device at only ~34-36% of real-time (13 MHz) with a plain -O2 build. Empirically
# tried, on-device, in this order (nokia-dct3-emulator's Makefile carries -flto for
# its native/x86 build and explicitly found -O3 REGRESSED there from I-cache pressure
# — neither claim held on this ARM target, so don't trust either without remeasuring):
#   -O2 -flto=thin           -> no measurable change (~32-35%, noise)
#   -O3 -flto (full)         -> ~41-44%, consistently — KEPT
# Still well under real-time: this looks like a genuine single-core throughput
# ceiling on this device's cores for a branchy/pointer-chasing decode-dispatch loop
# (CPU governor confirmed already pinned at max frequency — not throttling), not
# something a compiler flag closes the rest of the way.
#
# check_ipo_supported() was tried instead of the raw -flto flags below and rejected:
# its try_compile probe picks up the HOST's ld.gold instead of the NDK's own LLD on
# this toolchain and fails, even though the real target build resolves the correct
# NDK linker fine on its own.
target_compile_options(dct3jni PRIVATE -O3 -flto -Wall)
target_link_options(dct3jni PRIVATE -flto)

target_link_libraries(dct3jni PRIVATE log m)
