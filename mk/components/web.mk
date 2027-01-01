# Web (wasm) composition - explicit source manifest (refactor Phase 3).
# Replaces `find src -name '*.c'`. Lists are sorted for deterministic links.
# Content must equal the old glob: the Makefile errors on drift (see
# WEBAPP_SRCS check). Add new src files here AND to native lists.

COMP_CORE := \
    src/core/dct3_core.c \
    src/core/dct3_debug_stub.c

COMP_HARNESS := \
    src/harness/dsp_image_request.c \
    src/harness/dsp_machine_init.c \
    src/harness/diagnostics/diag.c \
    src/harness/diagnostics/dsp_mdi_trace.c \
    src/harness/diagnostics/dsp_rom6_csd_trace.c \
    src/harness/difftrace.c \
    src/harness/fault.c \
    src/harness/diagnostics/heap_shadow.c \
    src/harness/runloop.c \
    src/harness/observation.c \
    src/harness/bus_observe.c \
    src/harness/seccode.c \
    src/harness/telemetry.c \
    src/harness/rf_trace.c \
    src/harness/diagnostics/rf_monitor.c \
    src/harness/diagnostics/tx_event_monitor.c \
    src/harness/diagnostics/dsp54_rf_counter_trace.c \
    src/harness/provenance/registration_observer.c \
    src/harness/provenance/registration_sources.c \
    src/harness/provenance/registration_bts_observer.c \
    src/harness/provenance/registration_bts_trace.c \
    src/harness/provenance/registration_run.c

COMP_MAD2 := \
    src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/gsm/radio/gsm_radio_tch_audio.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c \
    src/host/audio.c \
    src/host/buzzer.c \
    src/host/tch_audio_fixture.c \
    src/host/rf_interference.c \
    src/host/rf_sideband_queue.c \
    src/models/eeprom_blobs.c \
    src/hw/eeprom/ext_eeprom.c \
    src/harness/scenarios/gsm_call_adapter.c \
    src/harness/scenarios/gsm_call_lifecycle.c \
    src/harness/scenarios/gsm_call_target_adapter.c \
    src/harness/scenarios/gsm_call_p1_retry.c \
    src/harness/scenarios/gsm_call_caller_id.c \
    src/harness/mixed_chain.c \
    src/harness/scenarios/gsm_live_peer.c \
    src/harness/scenarios/gsm_live_peer_ss.c \
    src/harness/scenarios/gsm_live_peer_sms_requests.c \
    src/harness/scenarios/gsm_live_peer_sms_mo.c \
    src/harness/scenarios/gsm_live_peer_sms_mt.c \
    src/harness/scenarios/gsm_live_peer_sms_tpdu.c \
    src/harness/scenarios/gsm_live_peer_machine.c \
    src/harness/scenarios/gsm_live_peer_prelude.c \
    src/harness/scenarios/gsm_live_peer_retry.c \
    src/harness/scenarios/gsm_live_peer_status.c \
    src/harness/scenarios/gsm_mo_call_adapter.c \
    src/harness/scenarios/gsm_mo_call_lifecycle.c \
    src/harness/scenarios/gsm_mo_call_target_adapter.c \
    src/harness/scenarios/gsm_mo_call_rf.c \
    src/harness/scenarios/gsm_mo_sms_adapter.c \
    src/harness/scenarios/gsm_mo_sms_native.c \
    src/harness/scenarios/gsm_mt_sms_adapter.c \
    src/harness/scenarios/gsm_mt_sms_expiry.c \
    src/harness/scenarios/gsm_mt_sms_adapter_init.c \
    src/harness/scenarios/gsm_mt_sms_link.c \
    src/harness/scenarios/gsm_mt_sms_native.c \
    src/harness/scenarios/gsm_mt_sms_retry.c \
    src/hw/mad2/bus.c \
    src/hw/eeprom/eeprom.c \
    src/hw/ccont/ccont.c \
    src/hw/flash/flash.c \
    src/hw/flash/geometry.c \
    src/hw/flash/jedec.c \
    src/hw/flash/lrs13071.c \
    src/hw/keypad/keypad.c \
    src/hw/display/display.c \
    src/hw/mbus/mbus.c \
    src/hw/sim/sim.c \
    $(GSM_SIM_SRCS) \
    src/hw/mad2/timer.c \
    src/harness/d2m_observe.c \
    src/harness/nse1_capture.c \
    src/host/pcm_input.c \
    src/host/pcm_loopback.c \

COMP_MAD2 += src/gsm/radio/gsm_radio_tx_wave.c
COMP_MAD2 += src/gsm/radio/gsm_radio_fcch_detector.c
COMP_MAD2 += src/hw/cobba/cobba_rf_fcch.c
COMP_MAD2 += src/hw/cobba/cobba_rf_fcch_blocks.c
COMP_MAD2 += src/hw/cobba/cobba_rf_fcch_phase.c
COMP_MAD2 += src/hw/cobba/cobba_rf_fcch_provenance.c
COMP_MAD2 += src/hw/cobba/cobba_rf_sch.c
COMP_MAD2 += src/gsm/radio/gsm_radio_tx_monitor.c
COMP_MAD2 += src/gsm/radio/gsm_radio_tx_coded.c
COMP_MAD2 += src/gsm/radio/gsm_radio_tx_target.c
COMP_MAD2 += src/gsm/radio/gsm_radio_assigned_idle.c
COMP_MAD2 += src/hw/cobba/cobba_rf_phase_contract.c

COMP_MAD2_DSP := \
    src/dsp/mdi/mdi_transport.c \
    src/dsp/mdi/mdi_gsm.c \
    src/dsp/hle/hle_compat.c \
    src/dsp/hle/rom4.c \
    src/dsp/hle/rom6.c \
    src/dsp/hle/rom6_csd_trace.c \
    src/dsp/hle/tone.c \
    src/dsp/hle/upload_verify.c \
    src/dsp/mdi/mdi_queue.c \
    src/dsp/mdi/mdi_trace.c \
    src/host/ppp.c \
    src/host/rlp.c \
    src/host/wap.c \
    src/host/wap_gateway.c

COMP_MODELS := \
    src/models/sha1.c \
    src/models/dsp_image_catalog.c \
    src/models/2100/profile.c \
    src/models/3210/profile.c \
    src/models/3310/profile.c \
    src/models/3315/profile.c \
    src/models/3330/profile.c \
    src/models/3350/profile.c \
    src/models/3390/profile.c \
    src/models/3395/profile.c \
    src/models/3410/profile.c \
    src/models/3610/profile.c \
    src/models/5110i/profile.c \
    src/models/5110/profile.c \
    src/models/5130/profile.c \
    src/models/5190/profile.c \
    src/models/5210/profile.c \
    src/models/5510/profile.c \
    src/models/5510/keymap.c \
    src/hw/extui/extui.c \
    src/models/6110/profile.c \
    src/models/6130/profile.c \
    src/models/6150/profile.c \
    src/models/6190/profile.c \
    src/models/6210/profile.c \
    src/models/6250/profile.c \
    src/models/7110/profile.c \
    src/models/8210/profile.c \
    src/models/8250/profile.c \
    src/models/8290/profile.c \
    src/models/8810/profile.c \
    src/models/8850/profile.c \
    src/models/8855/profile.c \
    src/models/8890/profile.c \
    src/models/mad2_sigs.c \
    src/models/battery_pack.c \
    src/models/board.c \
    src/models/model.c

COMP_SERVICES := \
    src/services/cobba_serial.c \
    src/services/dct3_calcul.c \
    src/services/eeprom_provision.c \
    src/services/factory_eeprom.c \
    src/services/identity_provision.c \
    src/services/rom6_identity.c \
    src/services/rom6_audio_provision.c \
    src/services/rom6_identity_refresh.c \
    src/services/selftest_provision.c

COMP_WEB := \
    src/web/identity.c \
    src/web/cosim.c \
    src/web/scope.c \
    src/web/music.c \
    src/web/diagnostics.c \
    src/web/main.c

COMP_MACHINE := \
    src/machine/machine.c \
    src/machine/machine_extui.c \
    src/machine/warm_reset.c \
    src/machine/dsp_image_selection.c \
    src/machine/dsp_domain.c \
    src/machine/dsp_domain_clock.c \
    src/machine/dsp_domain_worker.c \
    src/machine/dsp_event_worker.c \
    src/machine/dsp_cold_boot.c \
    src/machine/dsp_cold_radio_reports.c \
    src/machine/dsp_cold_mu4.c \
    src/machine/dsp_cold_serial.c \
    src/machine/dsp_cold_fbus.c \
    src/machine/dsp_cold_irda.c \
    src/machine/dsp_cold_runtime.c \
    src/machine/dsp_rom4_gain.c \
    src/machine/dsp_cold_snapshot.c \
    src/machine/dsp_boot_aux_control.c \
    src/machine/dsp_boot_mdi.c \
    src/machine/dsp_boot_radio.c \
    src/machine/dsp_boot_radio_scan.c \
    src/machine/dsp_boot_rom6_sweep.c \
    src/machine/dsp_boot_rom6_sweep_pages.c \
    src/machine/dsp_boot_rom6_paging.c \
    src/machine/dsp_boot_traffic.c \
    src/machine/dsp_boot_csd.c \
    src/machine/dsp_boot_radio_hw.c \
    src/machine/dsp_boot_rom4_fcch.c \
    src/machine/dsp_boot_rom4_candidate.c \
    src/machine/dsp_boot_rom4_mode3.c \
    src/machine/dsp_boot_rom4_bcch.c \
    src/machine/dsp_boot_rom4_sch.c \
    src/machine/rom6_sound_meter.c \
    src/machine/rom6_sound_meter_session.c \
    src/machine/dsp_rom6_voice_capture.c \
    src/machine/dsp_rom6_voice_features.c \
    src/machine/dsp_rom6_voice_spectrum.c \
    src/machine/dsp_rom6_voice_template.c \
    src/machine/dsp_rom6_voice_playback.c \
    src/machine/dsp_sync_observer.c \
    src/machine/dsp_transport.c \
    src/machine/charger.c \
    src/machine/ccont_serial.c \
    src/machine/audio_accessory.c \
    src/machine/peripheral_events.c \
    src/machine/scheduler.c

WEBAPP_SRCS := $(COMP_CORE) $(COMP_HARNESS) $(COMP_MAD2) $(COMP_MAD2_DSP) \
               $(COMP_MODELS) $(COMP_SERVICES) $(COMP_MACHINE) $(COMP_WEB) \
               $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS)

# The native bridge owns the optional I/O observer.
C54X_DIAGNOSTIC_COMPAT_SRCS += src/harness/diagnostics/dsp54_diag_edge_io.c
