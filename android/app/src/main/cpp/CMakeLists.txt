# Native build for the DCT3 Android front-end (Nokia 3410 only — see
# src/models/model.c's DCT3_MODEL_3410_ONLY registry).
#
# The portable HLE composition follows mk/components/{web,gsm}.mk.
# Replace browser bindings with the Android engine, JNI, the 3410 model
# and the native SIM bridge. The software card is the shared GSM library.
# Run android/check_android_closure.py after changing either source list.
cmake_minimum_required(VERSION 3.22)
project(dct3jni C)

set(CMAKE_C_STANDARD 11)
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

set(DCT3_MACHINE_SRCS
    "${EMU_ROOT}/src/machine/machine.c"
    "${EMU_ROOT}/src/machine/machine_extui.c"
    "${EMU_ROOT}/src/machine/warm_reset.c"
    "${EMU_ROOT}/src/machine/dsp_image_selection.c"
    "${EMU_ROOT}/src/machine/dsp_domain.c"
    "${EMU_ROOT}/src/machine/dsp_domain_clock.c"
    "${EMU_ROOT}/src/machine/dsp_domain_worker.c"
    "${EMU_ROOT}/src/machine/dsp_event_worker.c"
    "${EMU_ROOT}/src/machine/dsp_cold_boot.c"
    "${EMU_ROOT}/src/machine/dsp_cold_radio_reports.c"
    "${EMU_ROOT}/src/machine/dsp_cold_mu4.c"
    "${EMU_ROOT}/src/machine/dsp_cold_serial.c"
    "${EMU_ROOT}/src/machine/dsp_cold_fbus.c"
    "${EMU_ROOT}/src/machine/dsp_cold_irda.c"
    "${EMU_ROOT}/src/machine/dsp_cold_runtime.c"
    "${EMU_ROOT}/src/machine/dsp_rom4_gain.c"
    "${EMU_ROOT}/src/machine/dsp_cold_snapshot.c"
    "${EMU_ROOT}/src/machine/dsp_boot_aux_control.c"
    "${EMU_ROOT}/src/machine/dsp_boot_mdi.c"
    "${EMU_ROOT}/src/machine/dsp_boot_radio.c"
    "${EMU_ROOT}/src/machine/dsp_boot_radio_scan.c"
    "${EMU_ROOT}/src/machine/dsp_boot_rom6_sweep.c"
    "${EMU_ROOT}/src/machine/dsp_boot_rom6_sweep_pages.c"
    "${EMU_ROOT}/src/machine/dsp_boot_rom6_paging.c"
    "${EMU_ROOT}/src/machine/dsp_boot_traffic.c"
    "${EMU_ROOT}/src/machine/dsp_boot_csd.c"
    "${EMU_ROOT}/src/machine/dsp_boot_radio_hw.c"
    "${EMU_ROOT}/src/machine/dsp_boot_rom4_fcch.c"
    "${EMU_ROOT}/src/machine/dsp_boot_rom4_candidate.c"
    "${EMU_ROOT}/src/machine/dsp_boot_rom4_mode3.c"
    "${EMU_ROOT}/src/machine/dsp_boot_rom4_bcch.c"
    "${EMU_ROOT}/src/machine/dsp_boot_rom4_sch.c"
    "${EMU_ROOT}/src/machine/rom6_sound_meter.c"
    "${EMU_ROOT}/src/machine/rom6_sound_meter_session.c"
    "${EMU_ROOT}/src/machine/dsp_rom6_voice_capture.c"
    "${EMU_ROOT}/src/machine/dsp_rom6_voice_features.c"
    "${EMU_ROOT}/src/machine/dsp_rom6_voice_spectrum.c"
    "${EMU_ROOT}/src/machine/dsp_rom6_voice_template.c"
    "${EMU_ROOT}/src/machine/dsp_rom6_voice_playback.c"
    "${EMU_ROOT}/src/machine/dsp_sync_observer.c"
    "${EMU_ROOT}/src/machine/dsp_transport.c"
    "${EMU_ROOT}/src/machine/charger.c"
    "${EMU_ROOT}/src/machine/ccont_serial.c"
    "${EMU_ROOT}/src/machine/audio_accessory.c"
    "${EMU_ROOT}/src/machine/peripheral_events.c"
    "${EMU_ROOT}/src/machine/scheduler.c"
)

set(DCT3_HW_SRCS
    "${EMU_ROOT}/src/hw/extui/extui.c"
    "${EMU_ROOT}/src/hw/cobba/cobba.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_rf_owner.c"
    "${EMU_ROOT}/src/machine/cobba_snapshot.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_ledger.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tx.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tx_traffic.c"
    "${EMU_ROOT}/src/harness/diagnostics/tx_trace.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_synth.c"
    "${EMU_ROOT}/src/harness/p1_stream.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tch_fill.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tch_audio.c"
    "${EMU_ROOT}/src/host/tchfill_playlist.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_sacch_dl.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_native.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tx_sched.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tx_receive.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_sdcch_dl.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_facch_dl.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_rach.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_page.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_ua.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_ded.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_disc_teardown.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_svc.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_capture.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_capture_image.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_sync.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_latch.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_tx_service.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_sync.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_traffic.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_sch.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_config.c"
    "${EMU_ROOT}/src/harness/diagnostics/contract.c"
    "${EMU_ROOT}/src/host/audio.c"
    "${EMU_ROOT}/src/host/buzzer.c"
    "${EMU_ROOT}/src/host/tch_audio_fixture.c"
    "${EMU_ROOT}/src/host/rf_interference.c"
    "${EMU_ROOT}/src/host/rf_sideband_queue.c"
    "${EMU_ROOT}/src/models/eeprom_blobs.c"
    "${EMU_ROOT}/src/hw/eeprom/ext_eeprom.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_call_adapter.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_call_lifecycle.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_call_target_adapter.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_call_p1_retry.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_call_caller_id.c"
    "${EMU_ROOT}/src/harness/mixed_chain.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_live_peer_link.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_live_peer.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_live_peer_ss.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_live_peer_sms_requests.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_live_peer_sms_mo.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_live_peer_sms_mt.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_live_peer_sms_tpdu.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_live_peer_machine.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_live_peer_prelude.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_live_peer_retry.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_live_peer_status.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mo_call_adapter.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mo_call_lifecycle.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mo_call_target_adapter.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mo_call_rf.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mo_sms_adapter.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mo_sms_native.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mt_sms_adapter.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mt_sms_expiry.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mt_sms_adapter_init.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mt_sms_link.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mt_sms_native.c"
    "${EMU_ROOT}/src/harness/scenarios/gsm_mt_sms_retry.c"
    "${EMU_ROOT}/src/hw/mad2/bus.c"
    "${EMU_ROOT}/src/hw/eeprom/eeprom.c"
    "${EMU_ROOT}/src/hw/ccont/ccont.c"
    "${EMU_ROOT}/src/hw/flash/flash.c"
    "${EMU_ROOT}/src/hw/flash/geometry.c"
    "${EMU_ROOT}/src/hw/flash/jedec.c"
    "${EMU_ROOT}/src/hw/flash/lrs13071.c"
    "${EMU_ROOT}/src/hw/keypad/keypad.c"
    "${EMU_ROOT}/src/hw/display/display.c"
    "${EMU_ROOT}/src/hw/mbus/mbus.c"
    "${EMU_ROOT}/src/hw/sim/sim.c"
    "${EMU_ROOT}/src/hw/mad2/timer.c"
    "${EMU_ROOT}/src/harness/d2m_observe.c"
    "${EMU_ROOT}/src/harness/nse1_capture.c"
    "${EMU_ROOT}/src/host/pcm_input.c"
    "${EMU_ROOT}/src/host/pcm_loopback.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tx_wave.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_fcch_detector.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_rf_fcch.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_rf_fcch_blocks.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_rf_fcch_phase.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_rf_fcch_provenance.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_rf_sch.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tx_monitor.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tx_coded.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_tx_target.c"
    "${EMU_ROOT}/src/gsm/radio/gsm_radio_assigned_idle.c"
    "${EMU_ROOT}/src/hw/cobba/cobba_rf_phase_contract.c"
)

set(DCT3_DSP_SRCS
    "${EMU_ROOT}/src/dsp/mdi/mdi_transport.c"
    "${EMU_ROOT}/src/dsp/mdi/mdi_gsm.c"
    "${EMU_ROOT}/src/dsp/hle/hle_compat.c"
    "${EMU_ROOT}/src/dsp/hle/rom4.c"
    "${EMU_ROOT}/src/dsp/hle/rom6.c"
    "${EMU_ROOT}/src/dsp/hle/rom6_csd_trace.c"
    "${EMU_ROOT}/src/dsp/hle/tone.c"
    "${EMU_ROOT}/src/dsp/hle/upload_verify.c"
    "${EMU_ROOT}/src/dsp/mdi/mdi_queue.c"
    "${EMU_ROOT}/src/dsp/mdi/mdi_trace.c"
    "${EMU_ROOT}/src/host/ppp.c"
    "${EMU_ROOT}/src/host/rlp.c"
    "${EMU_ROOT}/src/host/wap.c"
    "${EMU_ROOT}/src/host/wap_gateway.c"
)

set(DCT3_HARNESS_SRCS
    "${EMU_ROOT}/src/harness/dsp_image_request.c"
    "${EMU_ROOT}/src/harness/dsp_machine_init.c"
    "${EMU_ROOT}/src/harness/diagnostics/diag.c"
    "${EMU_ROOT}/src/harness/diagnostics/dsp_mdi_trace.c"
    "${EMU_ROOT}/src/harness/diagnostics/dsp_rom6_csd_trace.c"
    "${EMU_ROOT}/src/harness/difftrace.c"
    "${EMU_ROOT}/src/harness/fault.c"
    "${EMU_ROOT}/src/harness/diagnostics/heap_shadow.c"
    "${EMU_ROOT}/src/harness/runloop.c"
    "${EMU_ROOT}/src/harness/observation.c"
    "${EMU_ROOT}/src/harness/bus_observe.c"
    "${EMU_ROOT}/src/harness/seccode.c"
    "${EMU_ROOT}/src/harness/telemetry.c"
    "${EMU_ROOT}/src/harness/rf_trace.c"
    "${EMU_ROOT}/src/harness/diagnostics/rf_monitor.c"
    "${EMU_ROOT}/src/harness/diagnostics/tx_event_monitor.c"
    "${EMU_ROOT}/src/harness/diagnostics/dsp54_rf_counter_trace.c"
    "${EMU_ROOT}/src/harness/provenance/registration_observer.c"
    "${EMU_ROOT}/src/harness/provenance/registration_sources.c"
    "${EMU_ROOT}/src/harness/provenance/registration_bts_observer.c"
    "${EMU_ROOT}/src/harness/provenance/registration_bts_trace.c"
    "${EMU_ROOT}/src/harness/provenance/registration_run.c"
)

set(DCT3_GSM_SRCS
    "${EMU_ROOT}/third_party/gsm610/add.c"
    "${EMU_ROOT}/third_party/gsm610/code.c"
    "${EMU_ROOT}/third_party/gsm610/dct3_gsm_fr.c"
    "${EMU_ROOT}/third_party/gsm610/decode.c"
    "${EMU_ROOT}/third_party/gsm610/gsm_decode.c"
    "${EMU_ROOT}/third_party/gsm610/gsm_encode.c"
    "${EMU_ROOT}/third_party/gsm610/long_term.c"
    "${EMU_ROOT}/third_party/gsm610/lpc.c"
    "${EMU_ROOT}/third_party/gsm610/preprocess.c"
    "${EMU_ROOT}/third_party/gsm610/rpe.c"
    "${EMU_ROOT}/third_party/gsm610/short_term.c"
    "${EMU_ROOT}/third_party/gsm610/table.c"
    "${EMU_ROOT}/src/lib/gsm_sim/auth.c"
    "${EMU_ROOT}/src/lib/gsm_sim/card.c"
    "${EMU_ROOT}/src/lib/gsm_sim/codec.c"
    "${EMU_ROOT}/src/lib/gsm_sim/command.c"
    "${EMU_ROOT}/src/lib/gsm_sim/legacy.c"
    "${EMU_ROOT}/src/lib/gsm_sim/toolkit.c"
    "${EMU_ROOT}/src/gsm/l1/gsm_agch.c"
    "${EMU_ROOT}/src/gsm/l1/gsm_dl.c"
    "${EMU_ROOT}/src/gsm/l1/gsm_gmsk.c"
    "${EMU_ROOT}/src/gsm/l1/gsm_pch.c"
    "${EMU_ROOT}/src/gsm/l1/gsm_rach.c"
    "${EMU_ROOT}/src/gsm/l1/gsm_ul.c"
    "${EMU_ROOT}/src/gsm/l2/gsm_ua.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_call.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mm.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mo_call.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_ss.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mo_call_sdcch.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mo_call_timeout.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mo_call_link.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mo_call_setup.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mo_call_target.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mo_sms.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mt_call.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mt_call_timeout.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mt_call_link.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_mt_sms.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_sms.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_sms_rp_result.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_sms_status_report.c"
    "${EMU_ROOT}/src/gsm/l3/gsm_sms_loopback.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_si.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_air.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_clock.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_withdraw.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_bts_hle.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_link_endpoint.c"
    "${EMU_ROOT}/src/gsm/bts/gsm_link_sms_port.c"
)

set(DCT3_SERVICES_SRCS
    "${EMU_ROOT}/src/services/cobba_serial.c"
    "${EMU_ROOT}/src/services/dct3_calcul.c"
    "${EMU_ROOT}/src/services/eeprom_provision.c"
    "${EMU_ROOT}/src/services/factory_eeprom.c"
    "${EMU_ROOT}/src/services/identity_provision.c"
    "${EMU_ROOT}/src/services/rom6_identity.c"
    "${EMU_ROOT}/src/services/rom6_audio_provision.c"
    "${EMU_ROOT}/src/services/rom6_identity_refresh.c"
    "${EMU_ROOT}/src/services/selftest_provision.c"
)

set(DCT3_MODEL_SRCS
    "${EMU_ROOT}/src/models/battery_pack.c"
    "${EMU_ROOT}/src/models/sha1.c"
    "${EMU_ROOT}/src/models/dsp_image_catalog.c"
    "${EMU_ROOT}/src/models/board.c"
    "${EMU_ROOT}/src/models/model.c"
    "${EMU_ROOT}/src/models/3410/profile.c"
    # EXT-UI links its board constants from the 5510 profile. The 3410
    # registry still exposes a single model.
    "${EMU_ROOT}/src/models/5510/profile.c"
    "${EMU_ROOT}/src/models/5510/keymap.c"
    "${EMU_ROOT}/src/models/mad2_sigs.c"
)

set(DCT3_TOOL_SRCS
    "${EMU_ROOT}/tools/sim_bridge.c"
)

file(GLOB MGBA_SRCS "${EMU_ROOT}/third_party/mgba-arm/src/arm/*.c")

add_library(dct3jni SHARED
    dct3_jni.c
    dct3_engine.c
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

target_compile_definitions(dct3jni PRIVATE
    DCT3_MODEL_3410_ONLY DCT3_HLE_ONLY C54X_DIAGNOSTIC_BUILD=0)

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
