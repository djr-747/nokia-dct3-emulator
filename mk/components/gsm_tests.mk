# Focused GSM/COBBA test closures - explicit component manifest (refactor Phase 3).
# Each var is the FULL prerequisite list (sources + headers + fixtures);
# recipes compile $(filter %.c,...). Content-identical to the former inline lists.

GSM_CLOCKS_TEST := \
    tests/test_gsm_clocks.c \
    src/gsm/radio/clocks.h

GSM_BTS_TEST := \
    tests/test_gsm_bts.c \
    src/gsm/bts/gsm_bts.c \
    src/gsm/bts/gsm_bts.h

GSM_BTS_SI_TEST := \
    tests/test_gsm_bts_si.c \
    src/gsm/bts/gsm_bts.c \
    src/gsm/bts/gsm_bts_si.c \
    src/gsm/bts/gsm_bts_clock.c \
    src/gsm/bts/gsm_bts_clock.h \
    src/gsm/bts/gsm_bts.h \
    src/gsm/bts/gsm_bts_si.h
GSM_BTS_AIR_TEST := \
    tests/test_gsm_bts_air.c \
    src/gsm/bts/gsm_bts.c \
    src/gsm/bts/gsm_bts_si.c \
    src/gsm/bts/gsm_bts_clock.c \
    src/gsm/bts/gsm_bts_clock.h \
    src/gsm/bts/gsm_bts_air.c \
    src/gsm/bts/gsm_bts.h \
    src/gsm/bts/gsm_bts_si.h \
    src/gsm/bts/gsm_bts_air.h
GSM_BTS_CLOCK_TEST := \
    tests/test_gsm_bts_clock.c \
    src/gsm/bts/gsm_bts_clock.c \
    src/gsm/bts/gsm_bts_clock.h
GSM_BTS_HLE_TEST := \
    tests/test_gsm_bts_hle.c \
    src/gsm/bts/gsm_bts.c \
    src/gsm/bts/gsm_bts_si.c \
    src/gsm/bts/gsm_bts_air.c \
    src/gsm/bts/gsm_bts_clock.c \
    src/gsm/bts/gsm_bts_hle.c \
    src/gsm/bts/gsm_bts.h \
    src/gsm/bts/gsm_bts_si.h \
    src/gsm/bts/gsm_bts_air.h \
    src/gsm/bts/gsm_bts_clock.h \
    src/gsm/bts/gsm_bts_hle.h

GSM_MT_SMS_ADAPTER_TEST := \
    tests/test_gsm_mt_sms_adapter.c \
    tests/test_gsm_sms_assignment.h \
    tests/test_mt_sms_expiry.h \
    tests/test_mt_sms_cancel.h \
    src/harness/scenarios/gsm_mt_sms_adapter.c \
    src/harness/scenarios/gsm_p1_assignment.h \
    src/harness/scenarios/gsm_mt_sms_expiry.c \
    src/gsm/bts/gsm_bts_withdraw.c \
    src/harness/scenarios/gsm_mt_sms_adapter_init.c \
    src/harness/scenarios/gsm_mt_sms_link.c \
    src/harness/scenarios/gsm_mt_sms_native.c \
    src/harness/scenarios/gsm_mt_sms_link.h \
    src/harness/scenarios/gsm_mt_sms_native.h \
    src/harness/scenarios/gsm_mt_sms_retry.c \
    src/harness/scenarios/gsm_mt_sms_adapter.h \
    src/harness/scenarios/gsm_mt_sms_internal.h \
    src/gsm/l3/gsm_mt_sms.c \
    src/gsm/l3/gsm_mt_sms.h \
    src/gsm/l3/gsm_sms.c \
    src/gsm/l3/gsm_sms_rp_result.c src/gsm/l3/gsm_sms_status_report.c \
    src/gsm/l3/gsm_sms.h \
    src/gsm/l2/gsm_ua.c \
    src/gsm/l2/gsm_ua.h \
    src/gsm/l1/gsm_ul.h \
    src/mad2/cobba.h \
    src/harness/d2m_observe.h \
    src/hw/cobba/cobba_rf_owner.c

GSM_MT_SMS_TEST := \
    tests/test_gsm_mt_sms.c \
    src/gsm/l3/gsm_mt_sms.c \
    src/gsm/l3/gsm_mt_sms.h \
    src/gsm/l3/gsm_sms.c \
    src/gsm/l3/gsm_sms_rp_result.c src/gsm/l3/gsm_sms_status_report.c \
    src/gsm/l3/gsm_sms.h

GSM_MO_SMS_TEST := \
    tests/test_gsm_mo_sms.c \
    src/gsm/l3/gsm_mo_sms.c \
    src/gsm/l3/gsm_mo_sms.h \
    src/gsm/l3/gsm_sms.c \
    src/gsm/l3/gsm_sms_rp_result.c src/gsm/l3/gsm_sms_status_report.c \
    src/gsm/l3/gsm_sms.h

GSM_MM_TEST := \
    tests/test_gsm_mm.c \
    src/gsm/l3/gsm_mm.c \
    src/gsm/l3/gsm_mm.h

GSM_MO_SMS_ADAPTER_TEST := \
    tests/test_gsm_mo_sms_adapter.c \
    tests/test_gsm_sms_assignment.h \
    src/gsm/bts/gsm_bts_withdraw.c \
    src/harness/scenarios/gsm_mo_sms_adapter.c \
    src/gsm/l3/gsm_mm.h \
    src/harness/scenarios/gsm_p1_assignment.h \
    src/harness/scenarios/gsm_mo_sms_native.c \
    src/harness/scenarios/gsm_mo_sms_adapter.h \
    src/harness/scenarios/gsm_mo_sms_native.h \
    src/gsm/l3/gsm_mo_sms.c \
    src/gsm/l3/gsm_mo_sms.h \
    src/gsm/l3/gsm_sms.c \
    src/gsm/l3/gsm_sms_rp_result.c src/gsm/l3/gsm_sms_status_report.c \
    src/gsm/l3/gsm_sms.h \
    src/gsm/l2/gsm_ua.c \
    src/gsm/l2/gsm_ua.h \
    src/gsm/l1/gsm_ul.h \
    src/mad2/cobba.h \
    src/harness/d2m_observe.h \
    src/hw/cobba/cobba_rf_owner.c

GSM_SMS_LOOPBACK_TEST := \
    tests/test_gsm_sms_loopback.c \
    src/gsm/l3/gsm_sms_loopback.c \
    src/gsm/l3/gsm_sms_loopback.h

GSM_MIXED_CHAIN_TEST := \
    tests/test_gsm_mixed_chain.c \
    src/harness/provenance/provenance.h \
    src/harness/mixed_chain.c \
    src/harness/mixed_chain.h \
    src/mad2/cobba.h \
    src/harness/d2m_observe.h \
    src/gsm/l1/gsm_ul.h

REGISTRATION_OBSERVER_TEST := \
    tests/test_registration_observer.c \
    src/harness/provenance/registration_observer.c \
    src/harness/provenance/registration_observer.h

REGISTRATION_SOURCES_TEST := \
    tests/test_registration_sources.c \
    src/harness/provenance/registration_sources.c \
    src/harness/provenance/registration_sources.h \
    src/harness/provenance/registration_observer.h

REGISTRATION_BTS_OBSERVER_TEST := \
    tests/test_registration_bts_observer.c \
    src/harness/provenance/registration_bts_observer.c \
    src/harness/provenance/registration_bts_observer.h

REGISTRATION_BTS_TRACE_TEST := \
    tests/test_registration_bts_trace.c \
    src/harness/provenance/registration_bts_trace.c \
    src/harness/provenance/registration_bts_trace.h \
    src/harness/provenance/registration_bts_observer.c \
    src/harness/provenance/registration_bts_observer.h

REGISTRATION_RUN_TEST := \
    tests/test_registration_run.c \
    src/harness/provenance/registration_run.c \
    src/harness/provenance/registration_run.h \
    src/harness/provenance/registration_bts_trace.c \
    src/harness/provenance/registration_bts_trace.h \
    src/harness/provenance/registration_bts_observer.c \
    src/harness/provenance/registration_bts_observer.h \
    src/harness/provenance/registration_observer.c \
    src/harness/provenance/registration_observer.h \
    src/harness/provenance/registration_sources.c \
    src/harness/provenance/registration_sources.h

GSM_DL_TEST := \
    tests/test_gsm_dl.c \
    tests/fixtures/xcch_si3.h \
    src/gsm/l1/gsm_dl.c \
    src/gsm/l1/gsm_dl.h

GSM_GMSK_TEST := \
    tests/test_gsm_gmsk.c \
    src/gsm/l1/gsm_gmsk.c \
    src/gsm/l1/gsm_gmsk.h \
    src/gsm/l1/gsm_dl.c \
    src/gsm/l1/gsm_dl.h \
    src/gsm/radio/gsm_radio_tx_wave.c \
    src/gsm/radio/gsm_radio_tx_wave.h \
    src/gsm/radio/radio_tx.h \
    src/gsm/l1/gsm_ul.h \
    src/gsm/l1/gsm_softbit.h \
    src/gsm/l1/gsm_rach.c \
    src/gsm/l1/gsm_rach.h

GSM_FCCH_DETECTOR_TEST := \
    tests/test_gsm_radio_fcch_detector.c \
    src/gsm/radio/gsm_radio_fcch_detector.c \
    src/gsm/radio/gsm_radio_fcch_detector.h

COBBA_RF_FCCH_TEST := \
    tests/test_cobba_rf_fcch.c \
    src/hw/cobba/cobba_rf_fcch.c \
    src/hw/cobba/cobba_rf_fcch_blocks.c \
    src/hw/cobba/cobba_rf_fcch_phase.c \
    src/hw/cobba/cobba_rf_fcch_provenance.c \
    src/hw/cobba/cobba_rf_fcch.h \
    src/hw/cobba/cobba.h \
    src/hw/cobba/cobba_rf_phase_contract.c \
    src/hw/cobba/cobba_rf_phase_contract.h \
    src/gsm/radio/radio_acquisition.h \
    src/gsm/radio/gsm_radio_fcch_detector.c \
    src/gsm/radio/gsm_radio_fcch_detector.h

COBBA_RF_SCH_TEST := \
    tests/test_cobba_rf_sch.c \
    src/hw/cobba/cobba_rf_sch.c \
    src/hw/cobba/cobba_rf_sch.h \
    src/hw/cobba/cobba.c \
    src/hw/cobba/cobba_synth.c \
    src/gsm/l1/gsm_gmsk.h \
    src/gsm/l1/gsm_dl.c \
    src/gsm/l1/gsm_dl.h \
    src/gsm/l1/gsm_softbit.h \
    src/gsm/l1/gsm_ul.c \
    src/gsm/l1/gsm_ul.h

COBBA_LAURENT_ROUNDTRIP_TEST := \
    tests/test_cobba_laurent_roundtrip.c \
    src/hw/cobba/cobba.c \
    src/hw/cobba/cobba_synth.c \
    src/gsm/l1/gsm_gmsk.c \
    src/gsm/l1/gsm_gmsk.h

# Shared production FCCH closure for tests that exercise COBBA sample
# completion.
COBBA_RF_FCCH_SUPPORT := \
    src/hw/cobba/cobba_rf_fcch.c \
    src/hw/cobba/cobba_rf_fcch_blocks.c \
    src/hw/cobba/cobba_rf_fcch_phase.c \
    src/hw/cobba/cobba_rf_fcch_provenance.c \
    src/hw/cobba/cobba_rf_fcch.h \
    src/hw/cobba/cobba_rf_phase_contract.c \
    src/hw/cobba/cobba_rf_phase_contract.h \
    src/gsm/radio/radio_acquisition.h \
    src/gsm/radio/gsm_radio_fcch_detector.c \
    src/gsm/radio/gsm_radio_fcch_detector.h

GSM_FCCH_SIGNAL_OBSERVER_TEST := \
    tests/test_dsp54_fcch_signal_observer.c \
    src/harness/diagnostics/dsp54_fcch_signal_observer.c \
    src/harness/diagnostics/dsp54_fcch_signal_observer.h \
    src/gsm/radio/gsm_radio_fcch_detector.c \
    src/gsm/radio/gsm_radio_fcch_detector.h

COBBA_RF_PHASE_CONTRACT_TEST := \
    tests/test_cobba_rf_phase_contract.c \
    src/hw/cobba/cobba_rf_phase_contract.c \
    src/hw/cobba/cobba_rf_phase_contract.h

GSM_RACH_TEST := \
    tests/test_gsm_rach.c \
    src/gsm/l1/gsm_softbit.h \
    src/gsm/l1/gsm_rach.c \
    src/gsm/l1/gsm_rach.h

GSM_AGCH_TEST := \
    tests/test_gsm_agch.c \
    src/gsm/l1/gsm_agch.c \
    src/gsm/l1/gsm_agch.h

GSM_UL_TEST := \
    tests/test_gsm_ul.c \
    tests/fixtures/xcch_si3.h \
    src/gsm/l1/gsm_softbit.h \
    src/gsm/l1/gsm_ul.c \
    src/gsm/l1/gsm_ul.h \
    src/gsm/l1/gsm_dl.c \
    src/gsm/l1/gsm_dl.h

GSM_UA_TEST := \
    tests/test_gsm_ua.c \
    src/gsm/l2/gsm_ua.c \
    src/gsm/l2/gsm_ua.h

GSM_CALL_TEST := \
    tests/test_gsm_call.c \
    src/gsm/l3/gsm_call.c \
    src/gsm/l3/gsm_call.h

GSM_MT_CALL_TEST := \
    tests/test_gsm_mt_call.c \
    src/gsm/l3/gsm_mt_call.c \
    src/gsm/l3/gsm_mt_call_timeout.c \
    src/gsm/l3/gsm_mt_call_link.c \
    src/gsm/l3/gsm_mt_call.h \
    src/gsm/l2/gsm_ua.c \
    src/gsm/l2/gsm_ua.h

GSM_CALL_ADAPTER_TEST := \
    tests/test_gsm_call_adapter.c \
    tests/test_gsm_call_target.c \
    src/harness/scenarios/gsm_call_adapter.c \
    src/gsm/radio/clocks.h \
    src/harness/scenarios/gsm_call_lifecycle.c \
    src/harness/scenarios/gsm_p1_assignment.h \
    src/harness/scenarios/gsm_call_target_adapter.c \
    src/harness/scenarios/gsm_call_adapter.h \
    src/harness/scenarios/gsm_call_caller_id.c \
    src/harness/scenarios/gsm_call_caller_id.h \
    src/gsm/l3/gsm_call.c \
    src/gsm/l3/gsm_mt_call.c \
    src/gsm/l3/gsm_mt_call_timeout.c \
    src/gsm/l3/gsm_mt_call_link.c \
    src/gsm/l3/gsm_mt_call.h \
    src/gsm/l2/gsm_ua.c \
    src/gsm/l2/gsm_ua.h \
    src/gsm/l1/gsm_softbit.h \
    src/gsm/l1/gsm_ul.c \
    src/gsm/l1/gsm_ul.h \
    src/gsm/l1/gsm_dl.c \
    src/gsm/l1/gsm_dl.h \
    src/mad2/cobba.h \
    src/hw/cobba/cobba_rf_owner.c

GSM_CALL_P1_RETRY_TEST := \
    tests/test_gsm_call_p1_retry.c \
    src/harness/scenarios/gsm_call_adapter.c \
    src/gsm/radio/clocks.h \
    src/harness/scenarios/gsm_call_lifecycle.c \
    src/harness/scenarios/gsm_p1_assignment.h \
    src/harness/scenarios/gsm_call_target_adapter.c \
    src/harness/scenarios/gsm_call_adapter.h \
    src/harness/scenarios/gsm_call_p1_retry.c \
    src/harness/scenarios/gsm_call_caller_id.c \
    src/harness/scenarios/gsm_call_caller_id.h \
    src/gsm/l3/gsm_call.c \
    src/gsm/l3/gsm_mt_call.c \
    src/gsm/l3/gsm_mt_call_timeout.c \
    src/gsm/l3/gsm_mt_call_link.c \
    src/gsm/l3/gsm_mt_call.h \
    src/gsm/l2/gsm_ua.c \
    src/gsm/l2/gsm_ua.h \
    src/gsm/l1/gsm_softbit.h \
    src/gsm/l1/gsm_ul.c \
    src/gsm/l1/gsm_ul.h \
    src/gsm/l1/gsm_dl.c \
    src/gsm/l1/gsm_dl.h \
    src/mad2/cobba.h \
    src/hw/cobba/cobba_rf_owner.c

GSM_SS_TEST := \
    tests/test_gsm_ss.c \
    src/gsm/l3/gsm_ss.c \
    src/gsm/l3/gsm_ss.h

GSM_MO_CALL_TEST := \
    tests/test_gsm_mo_call.c \
    src/gsm/l3/gsm_mo_call.c \
    src/gsm/l3/gsm_mo_call_sdcch.c \
    src/gsm/l3/gsm_ss.c \
    src/gsm/l3/gsm_ss.h \
    src/gsm/l3/gsm_mo_call_internal.h \
    src/gsm/l3/gsm_mo_call_timeout.c \
    src/gsm/l3/gsm_mo_call_link.c \
    src/gsm/l3/gsm_mo_call_setup.c \
    src/gsm/l3/gsm_mm.h \
    src/gsm/l3/gsm_mo_call_setup.h \
    src/gsm/l3/gsm_mo_call_target.c \
    src/gsm/l3/gsm_mo_call.h \
    src/gsm/l2/gsm_ua.c \
    src/gsm/l2/gsm_ua.h

GSM_LINK_WIRE_TEST := \
    tests/test_gsm_link_wire.c \
    src/net/gsm_link_wire.c src/net/gsm_link_wire_sms.c \
    src/net/gsm_link_wire.h src/net/gsm_link_wire_internal.h \
    third_party/jsmn/jsmn.h


GSM_LINK_AGENT_TEST := \
    tests/test_gsm_link_agent.c \
    src/net/gsm_link_agent.c src/net/gsm_link_agent_stream.c src/net/gsm_link_agent_sms.c \
    src/net/gsm_link_agent.h src/net/gsm_link_agent_internal.h src/net/gsm_link_agent_sms.h \
    src/net/gsm_link_crypto.c \
    src/net/gsm_link_crypto.h \
    src/net/gsm_link_wire.c src/net/gsm_link_wire_sms.c \
    src/net/gsm_link_wire.h src/net/gsm_link_wire_internal.h \
    src/gsm/bts/gsm_link_endpoint.c \
    src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h \
    third_party/jsmn/jsmn.h

GSM_LINK_QUIC_TEST := \
    tests/test_gsm_link_quic.c \
    src/net/gsm_link_quic.c \
    src/net/gsm_link_quic.h \
    src/net/gsm_link_owner.c \
    src/net/gsm_link_owner.h \
    src/net/gsm_link_agent.c src/net/gsm_link_agent_stream.c src/net/gsm_link_agent_sms.c \
    src/net/gsm_link_agent.h src/net/gsm_link_agent_internal.h src/net/gsm_link_agent_sms.h \
    src/net/gsm_link_crypto.c \
    src/net/gsm_link_crypto.h \
    src/net/gsm_link_wire.c src/net/gsm_link_wire_sms.c \
    src/net/gsm_link_wire.h src/net/gsm_link_wire_internal.h \
    src/gsm/bts/gsm_link_endpoint.c \
    src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h \
    third_party/jsmn/jsmn.h \
    third_party/klib/khash.h \
    third_party/quicly/lib/bplus_ranges.c \
    third_party/quicly/lib/cc-cubic.c \
    third_party/quicly/lib/cc-pico.c \
    third_party/quicly/lib/defaults.c \
    third_party/quicly/lib/frame.c \
    third_party/quicly/lib/local_cid.c \
    third_party/quicly/lib/loss.c \
    third_party/quicly/lib/quicly.c \
    third_party/quicly/lib/ranges.c \
    third_party/quicly/lib/rate.c \
    third_party/quicly/lib/recvstate.c \
    third_party/quicly/lib/remote_cid.c \
    third_party/quicly/lib/sendstate.c \
    third_party/quicly/lib/sentmap.c \
    third_party/quicly/lib/streambuf.c \
    third_party/picotls/lib/asn1.c \
    third_party/picotls/lib/hpke.c \
    third_party/picotls/lib/openssl.c \
    third_party/picotls/lib/pembase64.c \
    third_party/picotls/lib/picotls.c

GSM_LINK_WORKER_TEST := \
    tests/test_gsm_link_worker.c \
    src/net/gsm_link_worker.c \
    src/net/gsm_link_worker.h \
    src/net/gsm_link_owner.c \
    src/net/gsm_link_owner.h \
    src/net/gsm_link_quic.c \
    src/net/gsm_link_quic.h \
    src/net/gsm_link_agent.c src/net/gsm_link_agent_stream.c src/net/gsm_link_agent_sms.c \
    src/net/gsm_link_agent.h src/net/gsm_link_agent_internal.h src/net/gsm_link_agent_sms.h \
    src/net/gsm_link_crypto.c \
    src/net/gsm_link_crypto.h \
    src/net/gsm_link_wire.c src/net/gsm_link_wire_sms.c \
    src/net/gsm_link_wire.h src/net/gsm_link_wire_internal.h \
    src/gsm/bts/gsm_link_endpoint.c \
    src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h \
    third_party/jsmn/jsmn.h \
    third_party/klib/khash.h \
    third_party/quicly/lib/bplus_ranges.c \
    third_party/quicly/lib/cc-cubic.c \
    third_party/quicly/lib/cc-pico.c \
    third_party/quicly/lib/defaults.c \
    third_party/quicly/lib/frame.c \
    third_party/quicly/lib/local_cid.c \
    third_party/quicly/lib/loss.c \
    third_party/quicly/lib/quicly.c \
    third_party/quicly/lib/ranges.c \
    third_party/quicly/lib/rate.c \
    third_party/quicly/lib/recvstate.c \
    third_party/quicly/lib/remote_cid.c \
    third_party/quicly/lib/sendstate.c \
    third_party/quicly/lib/sentmap.c \
    third_party/quicly/lib/streambuf.c \
    third_party/picotls/lib/asn1.c \
    third_party/picotls/lib/hpke.c \
    third_party/picotls/lib/openssl.c \
    third_party/picotls/lib/pembase64.c \
    third_party/picotls/lib/picotls.c

GSM_LINK_MT_TEST := \
    src/harness/scenarios/gsm_live_peer_wait.h \
    src/harness/scenarios/gsm_live_peer_sms_wait.h \
    src/gsm/bts/gsm_bts_clock.c \
    tests/test_gsm_live_peer_link_mt.c \
    src/gsm/bts/gsm_bts_withdraw.c \
    src/harness/scenarios/gsm_live_peer.c \
    src/harness/scenarios/gsm_live_peer_ss.c \
    src/harness/scenarios/gsm_live_peer_ss.h \
    src/gsm/l3/gsm_mo_call_setup.c \
    src/gsm/l3/gsm_mm.h \
    src/gsm/l3/gsm_mo_call_setup.h \
    src/harness/scenarios/gsm_live_peer_sms_requests.c \
    src/harness/scenarios/gsm_live_peer_sms_mo.c \
    src/harness/scenarios/gsm_live_peer_sms_mt.c \
    src/gsm/bts/gsm_link_sms_port.c \
    src/harness/scenarios/gsm_live_peer_internal.h \
    src/harness/scenarios/gsm_live_peer_link.c \
    src/harness/scenarios/gsm_live_peer_link.h \
    src/harness/scenarios/gsm_call_target_adapter.c \
    src/harness/scenarios/gsm_live_peer_prelude.c \
    src/gsm/radio/clocks.h \
    src/harness/scenarios/gsm_live_peer_prelude.h \
    src/harness/scenarios/gsm_live_peer_retry.h \
    src/harness/scenarios/gsm_live_peer_status.c \
    src/harness/scenarios/gsm_live_peer.h \
    src/harness/scenarios/gsm_live_peer_sms_state.h \
    src/harness/scenarios/gsm_call_adapter.h \
    src/harness/scenarios/gsm_mo_call_adapter.h \
    src/harness/scenarios/gsm_mo_sms_adapter.c \
    src/harness/scenarios/gsm_p1_assignment.h \
    src/harness/scenarios/gsm_mo_sms_native.c \
    src/harness/scenarios/gsm_mo_sms_adapter.h \
    src/harness/scenarios/gsm_mo_sms_native.h \
    src/harness/scenarios/gsm_mt_sms_adapter.h \
    src/harness/scenarios/gsm_mt_sms_internal.h \
    src/harness/diagnostics/contract.h \
    src/harness/d2m_observe.h \
    src/gsm/l3/gsm_mo_sms.c \
    src/gsm/l3/gsm_mo_sms.h \
    src/gsm/l3/gsm_sms.c \
    src/gsm/l3/gsm_sms_rp_result.c src/gsm/l3/gsm_sms_status_report.c \
    src/gsm/l3/gsm_sms.h \
    src/gsm/l2/gsm_ua.c \
    src/gsm/l2/gsm_ua.h \
    src/gsm/l1/gsm_ul.h \
    src/gsm/radio/gsm_radio_tch_audio.h \
    src/gsm/bts/gsm_link_endpoint.c \
    src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h \
    src/hw/cobba/cobba_rf_owner.c \
    $(COBBA_RF_FCCH_SUPPORT)




# Pump-cost measurement (NOT a gate: prints numbers, asserts only function).

GSM_MO_CALL_ADAPTER_TEST := \
    tests/test_gsm_mo_call_adapter.c \
    src/harness/scenarios/gsm_mo_call_adapter.c \
    src/gsm/radio/clocks.h \
    src/harness/scenarios/gsm_p1_assignment.h \
    src/harness/scenarios/gsm_mo_call_lifecycle.c \
    src/harness/scenarios/gsm_mo_call_target_adapter.c \
    src/harness/scenarios/gsm_mo_call_rf.c \
    src/harness/scenarios/gsm_call_target_adapter.c \
    src/harness/scenarios/gsm_mo_call_adapter.h \
    src/gsm/l3/gsm_mo_call.c \
    src/gsm/l3/gsm_mo_call_sdcch.c \
    src/gsm/l3/gsm_ss.c \
    src/gsm/l3/gsm_ss.h \
    src/gsm/l3/gsm_mo_call_internal.h \
    src/gsm/l3/gsm_mo_call_timeout.c \
    src/gsm/l3/gsm_mo_call_link.c \
    src/gsm/l3/gsm_mo_call_setup.c \
    src/gsm/l3/gsm_mm.h \
    src/gsm/l3/gsm_mo_call_setup.h \
    src/gsm/l3/gsm_mo_call_target.c \
    src/gsm/l3/gsm_mo_call.h \
    src/gsm/l2/gsm_ua.c \
    src/gsm/l2/gsm_ua.h \
    src/gsm/l1/gsm_softbit.h \
    src/gsm/l1/gsm_ul.c \
    src/gsm/l1/gsm_ul.h \
    src/gsm/l1/gsm_dl.c \
    src/gsm/l1/gsm_dl.h \
    src/mad2/cobba.h \
    src/harness/d2m_observe.h \
    src/hw/cobba/cobba_rf_owner.c

GSM_SMS_TEST := \
    tests/test_gsm_sms.c \
    src/gsm/l3/gsm_sms.c \
    src/gsm/l3/gsm_sms_rp_result.c src/gsm/l3/gsm_sms_status_report.c \
    src/gsm/l3/gsm_sms.h

# gsm_radio_tx.c reports TX lane and RACH events through this monitor. Keep the
# pair in one closure fragment so every native test that links the radio TX
# implementation gets the same support symbols and header dependency.
GSM_RADIO_TX_MONITOR_SRCS := \
    src/harness/diagnostics/tx_event_monitor.c \
    src/gsm/radio/gsm_radio_tx_monitor.c \
    src/gsm/radio/gsm_radio_tx_coded.c
GSM_RADIO_TX_MONITOR_SUPPORT := \
    $(GSM_RADIO_TX_MONITOR_SRCS) \
    src/harness/diagnostics/tx_event_monitor.h

GSM_RADIO_ASSIGNED_IDLE_SUPPORT := \
    src/gsm/radio/gsm_radio_assigned_idle.c

# TCH fill now delegates fish/echo selection to the radio audio binding. Keep
# this source/header pair in every native closure that compiles gsm_radio_tch_fill.c.
GSM_RADIO_TCH_AUDIO_SRCS := \
    src/gsm/radio/gsm_radio_tch_audio.c
GSM_RADIO_TCH_AUDIO_SUPPORT := \
    $(GSM_RADIO_TCH_AUDIO_SRCS) \
    src/gsm/radio/gsm_radio_tch_audio.h \
    src/gsm/radio/gsm_radio_tch_audio_state.h

GSM_RADIO_TX_IQ_SUPPORT := \
    src/gsm/l1/gsm_gmsk.c \
    src/gsm/l1/gsm_gmsk.h \
    src/gsm/radio/gsm_radio_tx_wave.c \
    src/gsm/radio/gsm_radio_tx_wave.h

COBBA_RACH_TEST := \
    tests/test_cobba_rach.c \
    tests/test_cobba_rach_clock_only.h \
    tests/test_cobba_rach_source_windows.c \
    tests/test_cobba_rach_source_windows.h \
    $(GSM_RADIO_TX_IQ_SUPPORT) \
    $(GSM_RADIO_ASSIGNED_IDLE_SUPPORT) \
    src/hw/cobba/cobba.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/harness/rf_trace.c \
    $(GSM_RADIO_TX_MONITOR_SUPPORT) \
    $(GSM_RADIO_TCH_AUDIO_SUPPORT) \
    src/mad2/cobba.h \
    src/gsm/bts/gsm_bts.c \
    src/gsm/bts/gsm_bts.h \
    src/gsm/bts/gsm_bts_si.c \
    src/gsm/bts/gsm_bts_clock.c \
    src/gsm/bts/gsm_bts_clock.h \
    src/gsm/bts/gsm_bts_si.h \
    src/gsm/l1/gsm_dl.c \
    src/gsm/l1/gsm_dl.h \
    src/gsm/l1/gsm_softbit.h \
    src/gsm/l1/gsm_ul.c \
    src/gsm/l1/gsm_ul.h \
    src/gsm/l1/gsm_rach.c \
    src/gsm/l1/gsm_rach.h \
    src/gsm/l1/gsm_agch.c \
    src/gsm/l1/gsm_agch.h \
    src/gsm/l2/gsm_ua.c \
    src/gsm/l2/gsm_ua.h \
    src/gsm/l1/gsm_pch.c \
    src/gsm/l1/gsm_pch.h \
    src/hw/cobba/cobba_rf_owner.c \
    $(COBBA_RF_FCCH_SUPPORT)

# Keep immutable P1 done-queue lifecycle checks in a focused translation unit.
COBBA_P1_DONE_TEST := \
    tests/test_cobba_p1_done.c \
    tests/test_cobba_p1_agch_done.c \
    tests/test_cobba_p1_facch_done.c \
    $(filter-out tests/test_cobba_rach.c tests/test_cobba_rach_source_windows.c,$(COBBA_RACH_TEST))

COBBA_TX_TEST := \
    tests/test_cobba_tx_bridge.c tests/test_cobba_tx_facch.c \
    tests/test_cobba_capture_stream.h tests/test_cobba_tx_cipher.h \
    tests/test_cobba_tx_clock_only.h tests/test_cobba_tx_receive_idle.h \
    tests/test_cobba_tx_phase_origin.c \
    tests/test_cobba_tx_tchfill.c tests/test_cobba_tx_tchfill.h \
    $(GSM_RADIO_ASSIGNED_IDLE_SUPPORT) \
    src/hw/cobba/cobba.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/harness/rf_trace.c \
    src/gsm/l1/gsm_gmsk.c src/gsm/radio/gsm_radio_tx_wave.c \
    $(GSM_RADIO_TX_MONITOR_SUPPORT) \
    $(GSM_RADIO_TCH_AUDIO_SUPPORT) \
    src/mad2/cobba.h \
    src/gsm/bts/gsm_bts.c \
    src/gsm/bts/gsm_bts.h \
    src/gsm/bts/gsm_bts_si.c \
    src/gsm/bts/gsm_bts_clock.c \
    src/gsm/bts/gsm_bts_clock.h \
    src/gsm/bts/gsm_bts_si.h \
    src/gsm/l1/gsm_dl.c \
    src/gsm/l1/gsm_dl.h \
    src/gsm/l1/gsm_softbit.h \
    src/gsm/l1/gsm_ul.c \
    src/gsm/l1/gsm_ul.h \
    src/gsm/l1/gsm_rach.c \
    src/gsm/l1/gsm_rach.h \
    src/gsm/l1/gsm_agch.c \
    src/gsm/l1/gsm_agch.h \
    src/gsm/l2/gsm_ua.c \
    src/gsm/l2/gsm_ua.h \
    src/gsm/l1/gsm_pch.c \
    src/gsm/l1/gsm_pch.h \
    src/hw/cobba/cobba_rf_owner.c \
    $(COBBA_RF_FCCH_SUPPORT)

# RX P27 and TX air-event monitor contract tests.  Reuse the complete COBBA
# support closure, but remove the existing bridge test's main translation unit.
COSIM_RF_MONITOR_TEST := \
    tests/test_cosim_rf_monitor.c \
    tests/test_cosim_rf_tx_monitor.c \
    tests/test_cosim_rf_rx_gaps.c \
    tools/cosim_console.c \
    tools/cosim_console_report.c \
    src/harness/diagnostics/rf_monitor.c \
    src/harness/diagnostics/tx_event_monitor.c \
    src/gsm/radio/gsm_radio_tx_monitor.c \
    src/dsp/c54x/dsp54_rf_monitor_bridge.c \
    $(C54X_TX_MONITOR_SUPPORT) \
    $(filter-out tests/test_cobba_tx_bridge.c tests/test_cobba_tx_phase_origin.c tests/test_cobba_tx_tchfill.c $(GSM_RADIO_TX_MONITOR_SUPPORT),$(COBBA_TX_TEST)) \
    tools/cosim_console.h \
    tests/cosim_rf_monitor_test_support.h \
    src/dsp/c54x/dsp54_rf_monitor_binding.h \
    src/dsp/c54x/dsp54_rf_monitor_bridge.h \
    src/dsp/c54x/dct3_dsp54.h \
    src/dsp/c54x/dsp54_bridge_internal.h \
    src/hw/cobba/cobba_audio.h \
    src/machine/machine.h

# GUI-side RX discontinuity tests use the real snapshot callback boundary and
# caller-owned records, without opening a window or touching emulator state.
COSIM_GUI_RF_TEST := \
    tests/test_gui_rf_monitor.c \
    tools/gui_audio_meter.h \
    tools/gui.h \
    tools/gui_rf_monitor.h \
    tools/gui_rf_fft.h \
    tools/gui_rf_worker.h \
    tools/gui_rf_monitor_tx.h \
    tools/gui_rf_monitor.c \
    tools/gui_rf_monitor_tx.c \
    tools/gui_rf_render.c tools/gui_dsp_render.c tools/gui_rf_fft.c tools/gui_rf_worker.c tools/gui_rf_analysis.c tools/gui_rf_rx_windows.c

# RF spectrum acceptance uses the real COBBA P27 path and the same complete
# BTS/radio closure as the monitor contract, with its own 256-complex-sample
# Hann/gap/slot assertions.
COSIM_RF_SPECTRUM_TEST := \
    tests/test_cosim_rf_spectrum.c \
    src/harness/diagnostics/rf_monitor.c \
    $(filter-out tests/test_cobba_tx_bridge.c tests/test_cobba_tx_phase_origin.c tests/test_cobba_tx_tchfill.c,$(COBBA_TX_TEST)) \
    src/harness/diagnostics/rf_monitor.h \
    src/mad2/cobba.h

# Live-peer TCH audio source selection stays a narrow host-edge closure: the
# radio binding plus the playlist adapter, without pulling the full RF bridge.
GSM_LIVE_PEER_AUDIO_TEST := \
    tests/test_gsm_live_peer_audio.c \
    src/gsm/l1/gsm_dl.h \
    src/gsm/radio/gsm_radio_tch_audio.c \
    src/gsm/radio/gsm_radio_tch_audio.h \
    src/gsm/radio/gsm_radio_tch_audio_state.h \
    src/gsm/bts/gsm_bts.h \
    src/gsm/radio/radio.h \
    src/gsm/radio/radio_timing_map.h \
    src/host/tchfill_playlist.c \
    src/host/tchfill_playlist.h \
    src/host/tch_audio_fixture.c \
    src/host/tch_audio_fixture.h

# PCM input binding is driven only by the machine-owned BTS/native TCH state;
# this closure tests the optional host edge without the live-peer coordinator.
GSM_LIVE_PEER_PCM_TEST := \
    tests/test_gsm_live_peer_pcm.c \
    tools/gsm_live_peer_pcm.c \
    tools/gsm_live_peer_pcm.h \
    src/machine/machine.h \
    src/mad2/cobba.h \
    src/hw/mad2/mad2.h \
    src/gsm/bts/gsm_bts.h \
    src/gsm/radio/radio.h \
    src/gsm/radio/radio_rx.h \
    src/gsm/radio/radio_timing_map.h

# Production link ports (Internet handset-link milestones): the endpoint TU
# plus the focused contract test.  The RF decode and TCH source call sites
# are covered by the UL publication and NET-source integration cases in the
# existing bridge/serve suites; disabled ports keep legacy behavior exact.
GSM_LINK_PORTS_TEST := \
    tests/test_gsm_link_ports.c \
    src/gsm/l1/gsm_dl.h \
    src/gsm/bts/gsm_link_endpoint.c \
    src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h \
    src/gsm/bts/gsm_bts.h \
    src/harness/scenarios/gsm_live_peer.h

# GUI action bridge coverage uses the production live-peer coordinator with
# protocol/RF seams stubbed in the test, so it remains a small native closure.
COSIM_LIVE_PEER_ACTIONS_TEST := \
    src/gsm/l3/gsm_mo_call_lapdm.h \
    src/gsm/l3/gsm_sms.h \
    src/harness/scenarios/gsm_live_peer_wait.h \
    src/harness/scenarios/gsm_live_peer_sms_wait.h \
    src/gsm/bts/gsm_bts_clock.c \
    tests/test_cosim_live_peer_actions.c \
    tools/cosim_console.c \
    tools/cosim_console_report.c \
    tools/cosim_console_action.c \
    tools/gsm_live_peer_script.c \
    src/gsm/l3/gsm_call.c \
    tools/cosim_console.h \
    tools/gsm_live_peer_script.h \
    tools/gui.h \
    src/harness/scenarios/gsm_live_peer.c \
    src/harness/scenarios/gsm_live_peer_ss.c \
    src/harness/scenarios/gsm_live_peer_ss.h \
    src/harness/scenarios/gsm_live_peer_sms_requests.c \
    src/harness/scenarios/gsm_live_peer_sms_mo.c \
    src/harness/scenarios/gsm_live_peer_sms_mt.c \
    src/gsm/l3/gsm_mo_call.c \
    src/gsm/l3/gsm_mo_call_sdcch.c \
    src/gsm/l3/gsm_ss.c \
    src/gsm/l3/gsm_ss.h \
    src/gsm/l3/gsm_mo_call_internal.h \
    src/gsm/l3/gsm_mo_call_setup.c \
    src/gsm/l3/gsm_mm.h \
    src/gsm/l3/gsm_mo_call_setup.h \
    src/gsm/l3/gsm_sms.c \
    src/gsm/l3/gsm_sms_rp_result.c src/gsm/l3/gsm_sms_status_report.c \
    src/gsm/bts/gsm_link_sms_port.c \
    src/harness/scenarios/gsm_live_peer_internal.h \
    src/harness/scenarios/gsm_live_peer_link.c \
    src/harness/scenarios/gsm_live_peer_link.h \
    src/harness/scenarios/gsm_call_target_adapter.c \
    src/harness/scenarios/gsm_live_peer_prelude.c \
    src/gsm/radio/clocks.h \
    src/harness/scenarios/gsm_live_peer_prelude.h \
    src/harness/scenarios/gsm_live_peer_retry.c \
    src/harness/scenarios/gsm_live_peer_retry.h \
    src/harness/scenarios/gsm_live_peer_status.c \
    src/harness/scenarios/gsm_live_peer.h \
    src/harness/scenarios/gsm_live_peer_sms_state.h \
    src/gsm/bts/gsm_link_endpoint.c \
    src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h \
    src/harness/scenarios/gsm_call_adapter.h \
    src/harness/scenarios/gsm_mo_call_adapter.h \
    src/harness/scenarios/gsm_mo_sms_adapter.h \
    src/harness/scenarios/gsm_mo_sms_native.h \
    src/harness/scenarios/gsm_mt_sms_adapter.h \
    src/harness/scenarios/gsm_mt_sms_internal.h \
    src/gsm/bts/gsm_bts_ports.h \
    src/gsm/radio/radio_api.h \
    src/harness/diagnostics/contract.h \
    src/mad2/cobba.h \
    src/hw/cobba/cobba_rf_owner.c

# Live-peer MO prelude regression uses the production coordinator and the
# production MO-SMS adapter, while stubbing unrelated protocol/RF owners.
COSIM_LIVE_PEER_MO_PRELUDE_TEST := \
    src/harness/scenarios/gsm_live_peer_wait.h \
    src/harness/scenarios/gsm_live_peer_sms_wait.h \
    src/gsm/bts/gsm_bts_clock.c \
    tests/test_cosim_live_peer_mo_prelude.c \
    src/gsm/bts/gsm_bts_withdraw.c \
    tests/test_live_peer_sms_mo.h \
    tests/test_live_peer_sms_mt.h \
    src/harness/scenarios/gsm_live_peer.c \
    src/harness/scenarios/gsm_live_peer_ss.c \
    src/harness/scenarios/gsm_live_peer_ss.h \
    src/gsm/l3/gsm_mo_call_setup.c \
    src/gsm/l3/gsm_mm.h \
    src/gsm/l3/gsm_mo_call_setup.h \
    src/harness/scenarios/gsm_live_peer_sms_requests.c \
    src/harness/scenarios/gsm_live_peer_sms_mo.c \
    src/harness/scenarios/gsm_live_peer_sms_mt.c \
    src/gsm/bts/gsm_link_sms_port.c \
    src/harness/scenarios/gsm_live_peer_sms_tpdu.c \
    src/harness/scenarios/gsm_live_peer_sms.h \
    src/harness/scenarios/gsm_mt_sms_adapter_init.c \
    src/gsm/l3/gsm_mt_sms.c \
    src/harness/scenarios/gsm_live_peer_internal.h \
    src/harness/scenarios/gsm_live_peer_link.c \
    src/harness/scenarios/gsm_live_peer_link.h \
    src/harness/scenarios/gsm_call_target_adapter.c \
    src/harness/scenarios/gsm_live_peer_prelude.c \
    src/gsm/radio/clocks.h \
    src/harness/scenarios/gsm_live_peer_prelude.h \
    src/harness/scenarios/gsm_live_peer.h \
    src/harness/scenarios/gsm_live_peer_sms_state.h \
    src/harness/scenarios/gsm_live_peer_retry.h \
    src/harness/scenarios/gsm_live_peer_status.c \
    src/harness/scenarios/gsm_call_adapter.h \
    src/harness/scenarios/gsm_mo_call_adapter.h \
    src/harness/scenarios/gsm_mo_sms_adapter.c \
    src/harness/scenarios/gsm_p1_assignment.h \
    src/harness/scenarios/gsm_mo_sms_native.c \
    src/harness/scenarios/gsm_mo_sms_adapter.h \
    src/harness/scenarios/gsm_mo_sms_native.h \
    src/harness/scenarios/gsm_mt_sms_adapter.h \
    src/harness/scenarios/gsm_mt_sms_internal.h \
    src/harness/diagnostics/contract.h \
    src/harness/d2m_observe.h \
    src/gsm/l3/gsm_mo_sms.c \
    src/gsm/l3/gsm_mo_sms.h \
    src/gsm/l3/gsm_sms.c \
    src/gsm/l3/gsm_sms_rp_result.c src/gsm/l3/gsm_sms_status_report.c \
    src/gsm/l3/gsm_sms.h \
    src/gsm/l2/gsm_ua.c \
    src/gsm/l2/gsm_ua.h \
    src/gsm/l1/gsm_ul.h \
    src/gsm/radio/gsm_radio_tch_audio.h \
    src/gsm/bts/gsm_link_endpoint.c \
    src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h \
    src/mad2/cobba.h \
    src/hw/cobba/cobba_rf_owner.c \
    $(COBBA_RF_FCCH_SUPPORT)

COBBA_UA_TEST := \
    tests/test_cobba_ua.c \
    tests/test_cobba_ua_capture_internal.h \
    tests/test_cobba_ua_registration.h \
    $(GSM_RADIO_TX_IQ_SUPPORT) \
    $(GSM_RADIO_ASSIGNED_IDLE_SUPPORT) \
    src/hw/cobba/cobba.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/harness/rf_trace.c \
    $(GSM_RADIO_TX_MONITOR_SUPPORT) \
    $(GSM_RADIO_TCH_AUDIO_SUPPORT) \
    src/mad2/cobba.h \
    src/gsm/bts/gsm_bts.c \
    src/gsm/bts/gsm_bts.h \
    src/gsm/bts/gsm_bts_si.c \
    src/gsm/bts/gsm_bts_clock.c \
    src/gsm/bts/gsm_bts_clock.h \
    src/gsm/bts/gsm_bts_si.h \
    src/gsm/l1/gsm_dl.c \
    src/gsm/l1/gsm_dl.h \
    src/gsm/l1/gsm_softbit.h \
    src/gsm/l1/gsm_ul.c \
    src/gsm/l1/gsm_ul.h \
    src/gsm/l1/gsm_rach.c \
    src/gsm/l1/gsm_rach.h \
    src/gsm/l1/gsm_agch.c \
    src/gsm/l1/gsm_agch.h \
    src/gsm/l2/gsm_ua.c \
    src/gsm/l2/gsm_ua.h \
    src/gsm/l1/gsm_pch.c \
    src/gsm/l1/gsm_pch.h \
    src/hw/cobba/cobba_rf_owner.c \
    $(COBBA_RF_FCCH_SUPPORT)

# Target TCH/F capture-arm fixture is isolated from the broader UA suite so
# its cookie/phase rejection cases do not grow the ratcheted UA translation
# unit. Reuse the same production closure, replacing only its test TU.
COBBA_TARGET_ARM_TEST := \
    tests/test_cobba_target_arm.c \
    $(filter-out tests/test_cobba_ua.c,$(COBBA_UA_TEST))

COBBA_CAPTURE_POISON_TEST := \
    tests/test_cobba_capture_poison.c \
    $(filter-out tests/test_cobba_ua.c,$(COBBA_UA_TEST))

COBBA_FACCH_DL_TARGET_ERA_TEST := \
    tests/test_cobba_facch_dl_target_era.c \
    $(filter-out tests/test_cobba_ua.c,$(COBBA_UA_TEST))

COBBA_FCCH_FRAMING_TEST := \
    tests/test_cobba_fcch_framing.c \
    $(filter-out tests/test_cobba_ua.c,$(COBBA_UA_TEST))

COBBA_HOLD_SCH_DECODE_TEST := \
    tests/test_cobba_hold_sch_decode.c \
    $(filter-out tests/test_cobba_ua.c,$(COBBA_UA_TEST))

COBBA_BCCH_CATCHUP_TEST := \
    tests/test_cobba_bcch_catchup.c \
    $(filter-out tests/test_cobba_ua.c,$(COBBA_UA_TEST))

COBBA_MO_DISC_TEST := $(COBBA_UA_TEST)

COBBA_MO_DISC_LATE_TEST := $(COBBA_UA_TEST)

COBBA_MO_DISC_DEFERRED_TEST := $(COBBA_UA_TEST)

COBBA_CONTRACT_TEST := \
    tests/test_cobba_contract.c \
    $(GSM_RADIO_TX_IQ_SUPPORT) \
    $(GSM_RADIO_ASSIGNED_IDLE_SUPPORT) \
    src/hw/cobba/cobba.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/harness/rf_trace.c \
    $(GSM_RADIO_TX_MONITOR_SUPPORT) \
    $(GSM_RADIO_TCH_AUDIO_SUPPORT) \
    src/mad2/cobba.h \
    src/gsm/bts/gsm_bts.c \
    src/gsm/bts/gsm_bts.h \
    src/gsm/bts/gsm_bts_si.c \
    src/gsm/bts/gsm_bts_clock.c \
    src/gsm/bts/gsm_bts_clock.h \
    src/gsm/bts/gsm_bts_si.h \
    src/gsm/l1/gsm_dl.c \
    src/gsm/l1/gsm_dl.h \
    src/gsm/l1/gsm_softbit.h \
    src/gsm/l1/gsm_ul.c \
    src/gsm/l1/gsm_ul.h \
    src/gsm/l1/gsm_rach.c \
    src/gsm/l1/gsm_rach.h \
    src/gsm/l1/gsm_agch.c \
    src/gsm/l1/gsm_agch.h \
    src/gsm/l2/gsm_ua.c \
    src/gsm/l2/gsm_ua.h \
    src/gsm/l1/gsm_pch.c \
    src/gsm/l1/gsm_pch.h \
    src/hw/cobba/cobba_rf_owner.c \
    $(COBBA_RF_FCCH_SUPPORT)


# These bundles contain the native network owner (or exercise its client over
# real TLS). Explicitly share its complete SMS module closure, once per source.
GSM_LINK_QUIC_TEST := $(filter-out $(LINK_SMS_CLIENT_COMMON),$(GSM_LINK_QUIC_TEST)) $(LINK_SMS_CLIENT_COMMON)
GSM_LINK_WORKER_TEST := $(filter-out $(LINK_SMS_CLIENT_COMMON),$(GSM_LINK_WORKER_TEST)) $(LINK_SMS_CLIENT_COMMON)
