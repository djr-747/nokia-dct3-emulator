# Native composition components - explicit source manifest (refactor Phase 3).
# Mirrors mk/components/web.mk for the native drivers/tests (minus src/web).
# C54X_SRCS stays defined in the Makefile (already an explicit list).
# Drift-checked in the Makefile against the legacy globs.

NAT_CORE := \
    src/core/dct3_core.c \
    src/core/dct3_debug_stub.c

NAT_HARNESS := \
    src/harness/dsp_image_request.c \
    src/harness/dsp_machine_init.c \
    src/harness/diagnostics/diag.c \
    src/harness/diagnostics/dsp_mdi_trace.c \
    src/harness/diagnostics/dsp_rom6_csd_trace.c \
    src/harness/difftrace.c \
    src/harness/fault.c \
    src/harness/diagnostics/heap_shadow.c \
    src/harness/runloop.c \
    src/harness/seccode.c \
    src/harness/snapshot.c \
    src/harness/staged_file.c \
    src/harness/telemetry.c \
    src/harness/rf_trace.c \
    src/harness/diagnostics/rf_monitor.c \
    src/harness/diagnostics/tx_event_monitor.c \
    src/harness/mixed_chain_runner.c \
    src/harness/observation.c \
    src/harness/bus_observe.c \
    src/harness/provenance/provenance.c \
    src/harness/provenance/registration_observer.c \
    src/harness/provenance/registration_sources.c \
    src/harness/provenance/registration_bts_observer.c \
    src/harness/provenance/registration_bts_trace.c \
    src/harness/provenance/registration_run.c \
    src/harness/provenance/replay_runner.c

# C54x diagnostics that use native bridge types are linked by C54X_SRCS, but
# remain part of the drift-checked native source composition.
NAT_C54X_TRACE_EDGE := \
    src/harness/diagnostics/dsp54_descriptor_oracle.c \
    src/harness/diagnostics/dsp54_rx_conjugation_control.c \
    src/harness/diagnostics/dsp54_tx_ram_oracle_observer.c \
    src/harness/diagnostics/dsp54_a5_p0f_contract.c \
    src/harness/diagnostics/dsp54_rf_refill_trace_edge.c \
    src/harness/diagnostics/dsp54_voice_trace_edge.c \
    src/harness/diagnostics/dsp54_comm_trace.c \
    src/harness/diagnostics/dsp54_hpi_trace.c \
    src/harness/diagnostics/dsp54_lifecycle_trace.c \
    src/harness/diagnostics/dsp54_hpi_report_trace.c \
    src/harness/diagnostics/dsp54_upload_trace.c \
    src/harness/diagnostics/dsp54_reset_trace.c \
    src/harness/diagnostics/dsp54_synth_trace.c \
    src/harness/diagnostics/dsp54_rf_edge_trace.c \
    src/harness/diagnostics/dsp54_bridge_inputs.c \
    src/harness/diagnostics/dsp54_cobba_inputs.c \
    src/harness/diagnostics/dsp54_p27_trace.c \
    src/harness/diagnostics/dsp54_port_trace.c \
    src/harness/diagnostics/dsp54_rf_schedule_trace.c \
    src/harness/diagnostics/dsp54_rf_counter_trace.c
NAT_C54X_TRACE_EDGE += src/harness/diagnostics/dsp54_diag_edge_io.c
NAT_C54X_TRACE_EDGE += src/harness/diagnostics/dsp54_fcch_signal_observer.c

# Native-only frontend adapter.  The trace/GUI recipes append this source to
# their explicit frontend closure; it is intentionally outside NAT_ALL because
# the latter is the drift-checked src/ composition manifest.
NAT_COSIM_CONSOLE := \
    tools/cosim_console.c \
    tools/cosim_console_report.c \
    tools/cosim_console_action.c

NAT_MU4_FRONTEND := tools/mu4_native.c

# GUI-only sources shared by the developer, PGO and 3310 release builds.
# The 3310 target excludes the audio timeline and the MU4 worker.
NAT_GUI_FRONTEND := \
    src/harness/handset_dump.c \
    tools/gui_sdl.c tools/gui_host_inputs.c tools/gui_mic.c \
    tools/gui_audio_playback.c tools/gui_buzzer_playback.c tools/gui_audio_timeline.c \
    tools/gui_key_record.c tools/gui_rf_monitor.c tools/gui_rf_monitor_tx.c \
    tools/gui_rf_render.c tools/gui_dsp_render.c tools/gui_rf_fft.c \
    tools/gui_rf_worker.c tools/gui_rf_analysis.c tools/gui_rf_rx_windows.c

NAT_LIVE_PEER_SCRIPT := \
    tools/gsm_live_peer_script.c \
    tools/gsm_live_peer_snapshot.c

# These units are common to the native driver, SDL (including PGO) and
# the single-model release. Keep optional transports in the owning target.
NAT_BOOT_TRACE := \
    tools/boot_trace.c \
    tools/boot_trace_calls.c \
    tools/boot_trace_config.c \
    tools/boot_trace_diagnostics.c \
    tools/boot_trace_frontend.c \
    tools/boot_trace_gui.c \
    tools/boot_trace_idle.c \
    tools/boot_trace_image.c \
    tools/boot_trace_io.c \
    tools/boot_trace_link.c \
    tools/boot_trace_loop.c \
    tools/boot_trace_mt_sms.c \
    tools/boot_trace_pcm.c \
    tools/boot_trace_power.c \
    tools/boot_trace_registration.c \
    tools/boot_trace_report.c \
    tools/boot_trace_restart.c \
    tools/boot_trace_scenario_config.c \
    tools/boot_trace_scenarios.c \
    tools/boot_trace_sms.c \
    tools/boot_trace_snapshot.c \
    tools/boot_trace_sync_stats.c

NAT_BOOT_TRACE_HEADERS := \
    tools/boot_trace_calls.h \
    tools/boot_trace_config.h \
    tools/boot_trace_diagnostics.h \
    tools/boot_trace_flasher.h \
    tools/boot_trace_frontend.h \
    tools/boot_trace_gui.h \
    tools/boot_trace_idle.h \
    tools/boot_trace_image.h \
    tools/boot_trace_io.h \
    tools/boot_trace_link.h \
    tools/boot_trace_loop.h \
    tools/boot_trace_pcm.h \
    tools/boot_trace_power.h \
    tools/boot_trace_registration.h \
    tools/boot_trace_report.h \
    tools/boot_trace_restart.h \
    tools/boot_trace_run.h \
    tools/boot_trace_scenarios.h \
    tools/boot_trace_serial.h \
    tools/boot_trace_sms.h \
    tools/boot_trace_snapshot.h \
    tools/boot_trace_sync_stats.h

ifneq ($(sort $(NAT_BOOT_TRACE)),$(sort $(wildcard tools/boot_trace*.c)))
$(error Runner sources changed. Update NAT_BOOT_TRACE in mk/components/native.mk)
endif
ifneq ($(sort $(NAT_BOOT_TRACE_HEADERS)),$(sort $(wildcard tools/boot_trace*.h)))
$(error Runner headers changed. Update NAT_BOOT_TRACE_HEADERS in mk/components/native.mk)
endif

# Header dependencies for native trace/GUI closures.  Keep these separate from
# NAT_LIVE_PEER_SCRIPT: the latter is passed directly to the compiler.
NAT_LIVE_PEER_HEADERS := \
    src/harness/scenarios/gsm_live_peer_wait.h \
    src/harness/scenarios/gsm_live_peer_sms_wait.h \
    src/harness/scenarios/gsm_live_peer.h \
    src/harness/scenarios/gsm_live_peer_prelude.h \
    src/harness/scenarios/gsm_live_peer_retry.h \
    tools/gsm_live_peer_script.h \
    tools/gsm_live_peer_snapshot.h

# SDL targets compile and link in one command, without object depfiles.
NAT_FRONTEND_HEADERS := \
    $(NAT_BOOT_TRACE_HEADERS) \
    $(NAT_LIVE_PEER_HEADERS) \
    src/dsp/host/dsp54_rx_conjugation_control.h \
    tools/cosim_console.h \
    tools/mu4_native.h \
    tools/fbus_bridge.h \
    tools/irda_bridge.h \
    tools/fiasco.h \
    tools/serial_port.h \
    tools/gsm_live_peer_pcm.h \
    tools/gsm_link_bootstrap.h \
    tools/dsp_sync_stats.h \
    tools/gsm_live_peer_gui_queue.h \
    $(wildcard tools/handset_shells/*.h) tools/handset_shells.h tools/gui_shell_assets.h tools/gui_shell_slide.h \
    tools/gui.h \
    tools/gui_sdl_worker.h \
    tools/gui_pacing.h \
    tools/gui_controls.h \
    tools/gui_controls_render.h \
    tools/gui_host_monitor.h \
    tools/gui_host_wifi.h \
    tools/gui_host_inputs.h \
    tools/gui_handset_render.h \
    tools/gui_accessory.h \
    tools/gui_vehicle.h \
    tools/gui_audio_playback.h \
    tools/gui_rf_monitor.h \
    tools/gui_rf_fft.h \
    tools/gui_rf_worker.h \
    src/harness/diagnostics/rf_monitor.h \
    src/harness/diagnostics/tx_event_monitor.h \
    src/harness/mixed_chain_runner.h \
    src/harness/provenance/provenance.h \
    src/harness/provenance/replay_runner.h \
    src/dsp/c54x/dsp54_rf_monitor_binding.h

# The host PCM adapter configures its anti-alias kernel with libm. Consumers
# of this device closure must retain its link dependency, including unit tests.
NAT_MAD2_LIBS := -lm
NAT_MAD2 := \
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
    src/harness/scenarios/gsm_live_peer_link.c \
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

NAT_MAD2 += $(NME3_HW_SRCS)
NAT_MAD2 += src/gsm/radio/gsm_radio_tx_wave.c
NAT_MAD2 += src/gsm/radio/gsm_radio_fcch_detector.c
NAT_MAD2 += src/hw/cobba/cobba_rf_fcch.c
NAT_MAD2 += src/hw/cobba/cobba_rf_fcch_blocks.c
NAT_MAD2 += src/hw/cobba/cobba_rf_fcch_phase.c
NAT_MAD2 += src/hw/cobba/cobba_rf_fcch_provenance.c
NAT_MAD2 += src/hw/cobba/cobba_rf_sch.c
NAT_MAD2 += src/gsm/radio/gsm_radio_tx_monitor.c
NAT_MAD2 += src/gsm/radio/gsm_radio_tx_coded.c
NAT_MAD2 += src/gsm/radio/gsm_radio_tx_target.c
NAT_MAD2 += src/gsm/radio/gsm_radio_assigned_idle.c
NAT_MAD2 += src/hw/cobba/cobba_rf_phase_contract.c

NAT_MAD2_DSP := \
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
    src/host/v110.c \
    src/host/fax_page.c \
    src/host/fax_bcs.c \
    src/host/fax.c \
    src/host/wap.c \
    src/host/wap_gateway.c

NAT_MODELS := \
    src/models/battery_pack.c \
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
    src/models/6090/profile.c \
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
    src/models/board.c \
    src/models/model.c

NAT_SERVICES := \
    src/services/cobba_serial.c \
    src/services/dct3_calcul.c \
    src/services/eeprom_provision.c \
    src/services/factory_eeprom.c \
    src/services/identity_provision.c \
    src/services/rom6_identity.c \
    src/services/rom6_audio_provision.c \
    src/services/rom6_identity_refresh.c \
    src/services/selftest_provision.c

# Composition root (refactor Phase 10.5): Dct3Machine wrapper + construction +
# step driver. Adopted one shell per slice; the unit test proves the wrapper.
NAT_MACHINE := \
    $(GSM_FR_CODEC_SRCS) \
    src/machine/machine.c \
    src/machine/machine_extui.c \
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
NAT_MACHINE_CPU := src/machine/warm_reset.c

NAT_ALL := $(NAT_CORE) $(NAT_HARNESS) $(NAT_MAD2) $(NAT_MAD2_DSP) \
           $(NAT_MODELS) $(NAT_SERVICES) $(NAT_MACHINE) $(NAT_MACHINE_CPU) $(NAT_C54X_TRACE_EDGE) \
           $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS)

# Only the two link fixtures in gsm_tests.mk call the pump. Keep it in
# the inventory without making offline targets depend on the network owner.
NAT_ALL += src/harness/scenarios/gsm_live_peer_link_pump.c
NAT_ALL += $(filter src/%,$(NAT_GUI_FRONTEND))
