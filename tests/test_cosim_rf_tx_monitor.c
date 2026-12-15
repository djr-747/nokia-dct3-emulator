#include "harness/diagnostics/rf_monitor.h"
#include "harness/diagnostics/tx_event_monitor.h"
#include "mad2/cobba.h"
#include "cosim_rf_monitor_test_support.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/radio/gsm_radio_tx_wave.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

extern int failures;

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
        ++failures; \
    } \
} while (0)

static CobbaRfState rf_tx_iq_off;
static CobbaRfState rf_tx_iq_on;
static CobbaRfMonitor tx_iq_monitor;

static TxEventMonitorNativeLane packed_lane(void)
{
    TxEventMonitorNativeLane lane;

    memset(&lane, 0, sizeof lane);
    lane.generation = 9u;
    lane.config_epoch = 4u;
    lane.host_cycle = 1000u;
    lane.start_cycle = 1200u;
    lane.active_end_cycle = 1792u;
    lane.end_cycle = 1833u;
    lane.local_qs = 77u;
    lane.frame_fn = 1234u;
    lane.frame_pos = 4321u;
    lane.timeslot = 3u;
    lane.lane = 1u;
    lane.phase = 2u;
    lane.steal_mask = 6u;
    lane.arfcn = 62u;
    lane.bsic = 5u;
    lane.channel_type = 1u;
    lane.subslot = 0u;
    lane.tsc = 3u;
    lane.word_count = 2u;
    lane.bit_count = 32u;
    lane.words[0] = 0xA55Au;
    lane.words[1] = 0x1357u;
    return lane;
}

void test_tx_event_monitor_labels_and_timing(void)
{
    TxEventMonitor monitor;
    TxEventMonitorNativeLane lane = packed_lane();
    TxEventMonitorNativeLane timing = packed_lane();
    TxEventMonitorEvent events[2];
    TxEventMonitorSnapshotInfo info;
    int owner_a;
    int owner_b;

    tx_event_monitor_init(&monitor);
    CHECK(tx_event_monitor_attach(&monitor, &owner_a) == 1);
    CHECK(tx_event_monitor_attach(&monitor, &owner_b) == 0);
    CHECK(tx_event_monitor_enabled(&monitor) == 0);
    CHECK(tx_event_monitor_record_native_lane(&monitor, &lane) == 0);
    CHECK(tx_event_monitor_pending(&monitor) == 0u);

    tx_event_monitor_enable(&monitor, 1);
    CHECK(tx_event_monitor_record_native_lane(&monitor, &lane) == 1);
    timing.word_count = 0u;
    timing.bit_count = 0u;
    timing.start_cycle = 2000u;
    timing.active_end_cycle = 2592u;
    timing.end_cycle = 2633u;
    CHECK(tx_event_monitor_record_native_lane(&monitor, &timing) == 1);
    CHECK(tx_event_monitor_snapshot(&monitor, 0u, events, 2u, &info) == 2u);
    CHECK(info.available == 2u && info.copied == 2u);
    CHECK(events[0].source == TX_EVENT_MONITOR_SOURCE_NATIVE_LANE);
    CHECK(events[0].kind == TX_EVENT_MONITOR_KIND_UPLINK_BURST);
    CHECK(events[0].payload == TX_EVENT_MONITOR_PAYLOAD_PACKED_BITS);
    CHECK(events[0].timing_valid == 1u && events[0].payload_valid == 1u);
    CHECK(events[0].word_count == 2u && events[0].bit_count == 32u);
    CHECK(events[0].words[0] == 0xA55Au && events[0].words[1] == 0x1357u);
    CHECK(strcmp(tx_event_monitor_source_label(events[0].source),
                 "native uplink packed lane") == 0);
    CHECK(strcmp(tx_event_monitor_kind_label(events[0].kind),
                 "uplink burst") == 0);
    CHECK(strcmp(tx_event_monitor_payload_label(events[0].payload),
                 "packed bit lane (no TX IQ)") == 0);
    CHECK(events[1].payload == TX_EVENT_MONITOR_PAYLOAD_NONE);
    CHECK(events[1].timing_valid == 1u && events[1].payload_valid == 0u);
    CHECK(strcmp(tx_event_monitor_payload_label(events[1].payload),
                 "timing only (no payload)") == 0);
}

void test_tx_ring_overflow_accounting(void)
{
    TxEventMonitor monitor;
    TxEventMonitorNativeLane lane = packed_lane();
    TxEventMonitorEvent event;
    TxEventMonitorSnapshotInfo info;
    unsigned i;

    tx_event_monitor_init(&monitor);
    tx_event_monitor_enable(&monitor, 1);
    for (i = 0u; i < TX_EVENT_MONITOR_CAPACITY + 1u; ++i) {
        lane.frame_fn = 2000u + i;
        CHECK(tx_event_monitor_record_native_lane(&monitor, &lane) == 1);
    }
    CHECK(tx_event_monitor_dropped(&monitor) == 1u);
    CHECK(tx_event_monitor_snapshot(&monitor, 0u, &event, 1u, &info) == 1u);
    CHECK(info.first_sequence == 2u);
    CHECK(info.available == TX_EVENT_MONITOR_CAPACITY);
    CHECK(event.sequence == 2u);
    CHECK(event.frame_fn == 2001u);
}

void test_tx_iq_monitor_off_timing_guard_and_bound(void)
{
    static CobbaRfTxIqEvent records[313u];
    uint8_t bits[GSM_RACH_ACTIVE_BITS];
    GsmRadioTxWave wave;
    GsmRadioTxWave before;
    GsmRadioTxIqBlock metadata;
    CobbaRfTxIqMonitorSnapshot snapshot;
    size_t count;
    size_t produced = 0u;

    for (unsigned i = 0u; i < GSM_RACH_ACTIVE_BITS; ++i)
        bits[i] = (uint8_t)(i & 1u);
    CHECK(gsm_radio_tx_wave_build_bits(bits, GSM_RACH_ACTIVE_BITS,
                                       1001u, &wave) == 0);
    before = wave;
    metadata = (GsmRadioTxIqBlock){
        1001u, 77u, 42u, 62u, GSM_RACH_ACTIVE_BITS * 4u,
        3u, GSM_RADIO_TX_IQ_SOURCE_P27_RACH, 0xffu
    };
    cobba_rf_monitor_init(&tx_iq_monitor);
    CHECK(cobba_rf_monitor_tx_iq_enabled(&tx_iq_monitor) == 0);
    CHECK(cobba_rf_monitor_tx_iq_capture_wave(
              &tx_iq_monitor, &wave, &metadata) == 0u);
    cobba_rf_monitor_tx_iq_snapshot(&tx_iq_monitor, &snapshot);
    CHECK(snapshot.captured_samples == 0u && snapshot.pending == 0u);

    cobba_rf_monitor_set_tx_iq_enabled(&tx_iq_monitor, 1);
    CHECK(cobba_rf_monitor_tx_iq_enabled(&tx_iq_monitor) == 1);
    count = cobba_rf_monitor_tx_iq_capture_wave(
        &tx_iq_monitor, &wave, &metadata);
    CHECK(count == 312u);
    CHECK(memcmp(&wave, &before, sizeof wave) == 0);
    cobba_rf_monitor_tx_iq_snapshot(&tx_iq_monitor, &snapshot);
    CHECK(snapshot.captured_samples == 312u && snapshot.pending == 312u);
    CHECK(snapshot.active_samples == 176u && snapshot.guard_samples == 136u);
    CHECK(cobba_rf_monitor_tx_iq_drain(&tx_iq_monitor, records, 312u,
                                       &snapshot) == 312u);
    CHECK(snapshot.pending == 0u);
    CHECK(records[0].sequence == 1u && records[0].absolute_qs == 1002u);
    CHECK(records[0].start_absolute_qs == 1001u);
    CHECK(records[0].frame_fn == 42u && records[0].arfcn == 62u);
    CHECK(records[0].timeslot == 3u && records[0].lane == 0xffu);
    CHECK(records[0].source == COBBA_RF_TX_IQ_SOURCE_P27_RACH);
    CHECK(records[0].source_generation == 77u);
    CHECK(records[0].status == COBBA_RF_TX_IQ_STATUS_ACTIVE);
    CHECK(records[176].absolute_qs == 1354u);
    CHECK(records[176].status == COBBA_RF_TX_IQ_STATUS_GUARD);
    CHECK(records[176].i == 0 && records[176].q == 0);
    CHECK(records[311].absolute_qs == 1624u);
    CHECK(records[311].status == COBBA_RF_TX_IQ_STATUS_GUARD);
    for (size_t i = 0u; i < count; ++i) {
        CHECK((records[i].absolute_qs & 1u) == 0u);
        if (records[i].status == COBBA_RF_TX_IQ_STATUS_GUARD)
            CHECK(records[i].i == 0 && records[i].q == 0);
    }

    cobba_rf_monitor_set_tx_iq_enabled(&tx_iq_monitor, 0);
    CHECK(cobba_rf_monitor_tx_iq_capture_wave(
              &tx_iq_monitor, &wave, &metadata) == 0u);
    cobba_rf_monitor_tx_iq_snapshot(&tx_iq_monitor, &snapshot);
    CHECK(snapshot.captured_samples == 312u && snapshot.pending == 0u);

    cobba_rf_monitor_set_tx_iq_enabled(&tx_iq_monitor, 1);
    for (unsigned i = 0u;
         i < COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY / 312u + 1u; ++i)
        produced += cobba_rf_monitor_tx_iq_capture_wave(
            &tx_iq_monitor, &wave, &metadata);
    cobba_rf_monitor_tx_iq_snapshot(&tx_iq_monitor, &snapshot);
    CHECK(produced > COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY);
    CHECK(snapshot.pending == COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY);
    CHECK(snapshot.ring_dropped ==
          produced - COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY);
    CHECK(snapshot.oldest_sequence == snapshot.ring_dropped + 1u);
    CHECK(cobba_rf_monitor_tx_iq_drain(&tx_iq_monitor, records, 1u,
                                       &snapshot) == 1u);
    CHECK(records[0].sequence == snapshot.oldest_sequence - 1u);
    CHECK(cobba_rf_monitor_set_tx_iq_enabled(&tx_iq_monitor, 0) == 1);
}

static GsmRfRachServiceContext tx_iq_rach_context(CobbaRfState *rf)
{
    return (GsmRfRachServiceContext){
        .bts = &rf->bts, .radio = &rf->radio, .handset = &rf->handset,
        .obs = &rf->observer, .bts_on = &rf->bts_on,
        .bts_phase_qs = &rf->bts_phase_qs, .ctsi_oracle = &rf->ctsi_oracle,
        .ctsi_bcch_sch = &rf->ctsi_bcch_sch, .log_on = &rf->log_on,
        .lcg = &rf->lcg, .bts_locked = &rf->bts_locked,
        .bts_emit_qs = &rf->bts_emit_qs,
        .ctsi_sync_pending = &rf->ctsi_sync_pending,
        .ctsi_release_resync = &rf->ctsi_release_resync,
        .bts_lock_fn = &rf->bts_lock_fn, .bts_lock_read = &rf->bts_lock_read
    };
}

static void setup_rejected_p27_air(CobbaRfState *rf)
{
    setup_direct_rf(rf, 0u);
    rf->bts.epoch = 1u;
    rf->bts.cfg.arfcn = 62u;
    rf->bts.clock.qs = 1625u;
    rf->observer.rach_prev_service_valid = 1u;
    rf->observer.rach_prev_service_s = 0u;
    rf->bts.rach.request_count = 12u;
    rf->bts.rach.request_cfg_epoch = 1u;
    rf->bts.rach.air_pending = 1u;
    rf->bts.rach.air_fn = 42u;
    rf->bts.rach.air_ts = 3u;
    rf->bts.rach.air_start_qs = 1000u;
    rf->bts.rach.air_active_end_qs = 1352u;
    rf->bts.rach.air_slot_end_qs = 1625u;
    rf->bts.rach.emitted_bsic = 5u;
    memset(rf->bts.rach.air_bits, 0, sizeof rf->bts.rach.air_bits);
}

void test_tx_iq_p27_decode_failure_is_visible_without_feedback(void)
{
    GsmRfRachServiceContext off_context;
    GsmRfRachServiceContext on_context;
    CobbaRfTxIqMonitorSnapshot snapshot;
    CobbaRfTxIqEvent first;

    setup_rejected_p27_air(&rf_tx_iq_off);
    setup_rejected_p27_air(&rf_tx_iq_on);
    off_context = tx_iq_rach_context(&rf_tx_iq_off);
    on_context = tx_iq_rach_context(&rf_tx_iq_on);
    cobba_rf_monitor_init(&tx_iq_monitor);
    cobba_rf_monitor_set_tx_iq_enabled(&tx_iq_monitor, 1);
    on_context.tx_iq_observer =
        cobba_rf_monitor_tx_iq_observer(&tx_iq_monitor);

    CobbaRfOwner off_owner = cobba_rf_owner_from_state(&rf_tx_iq_off);
    CobbaRfOwner on_owner = cobba_rf_owner_from_state(&rf_tx_iq_on);
    cobba_rf_rach_service_ctx(&off_context, &off_owner);
    cobba_rf_rach_service_ctx(&on_context, &on_owner);
    CHECK(rf_tx_iq_on.bts.rach.air_consumed == 1u);
    CHECK(rf_tx_iq_on.bts.rach.decode_result != GSM_RACH_DECODE_OK);
    CHECK(rf_tx_iq_off.bts.rach.decode_result ==
          rf_tx_iq_on.bts.rach.decode_result);
    CHECK(memcmp(&rf_tx_iq_off, &rf_tx_iq_on, sizeof rf_tx_iq_off) == 0);
    cobba_rf_monitor_tx_iq_snapshot(&tx_iq_monitor, &snapshot);
    CHECK(snapshot.captured_samples == 313u);
    CHECK(snapshot.active_samples == 176u && snapshot.guard_samples == 137u);
    CHECK(cobba_rf_monitor_tx_iq_drain(&tx_iq_monitor, &first, 1u,
                                       &snapshot) == 1u);
    CHECK(first.absolute_qs == 1000u && first.frame_fn == 42u);
    CHECK(first.arfcn == 62u && first.timeslot == 3u);
    CHECK(first.source == COBBA_RF_TX_IQ_SOURCE_P27_RACH);
    CHECK(cobba_rf_monitor_set_tx_iq_enabled(&tx_iq_monitor, 0) == 1);
}

static void setup_rejected_p39_air(CobbaRfState *rf,
                                   CobbaRfTxReceiverState *receiver,
                                   CobbaRfTxTiming *timing)
{
    const uint64_t first_qs = 100000u;
    GsmBtsRxAssignment assignment = {0};
    uint64_t last_end = 0u;

    setup_direct_rf(rf, 0u);
    assignment.generation = 1u;
    assignment.config_epoch = 1u;
    assignment.valid = assignment.locked = assignment.config_frozen = 1u;
    assignment.channel_type = 8u;
    assignment.tn = 0u;
    assignment.subslot = 0u;
    assignment.tsc = 5u;
    assignment.arfcn = 1u;
    assignment.bsic = 5u;
    assignment.source_seq = assignment.transaction_seq = 1u;
    rf->bts.frozen = 1u;
    rf->bts.epoch = rf->bts.assignment_generation = 1u;
    rf->radio.rx_assignment = assignment;
    rf->radio.air_count = 4u;
    rf->radio.scheduler.have_receive_cycle = 1u;
    rf->radio.scheduler.last_receive_cycle = 0u;
    memset(rf->radio.air, 0, sizeof rf->radio.air);
    for (unsigned lane = 0u; lane < 4u; ++lane) {
        CobbaRfTxAirEvent *event = &rf->radio.air[lane];
        uint64_t start_qs = first_qs + (uint64_t)lane * 5000u;
        event->record.generation = 91u;
        event->record.config_epoch = 1u;
        event->record.p39_words = 12u;
        event->record.lane = (uint8_t)lane;
        event->record.steal_mask = 3u;
        event->start_cycle = start_qs * 12u;
        event->end_cycle = (start_qs + 625u) * 12u;
        event->timing_generation = 1u;
        event->anchor_generation = 2u;
        event->cycles_per_qs = 12u;
        last_end = event->end_cycle;
    }
    memset(receiver, 0, sizeof *receiver);
    receiver->valid = receiver->locked = receiver->config_frozen = 1u;
    receiver->master_cycle = last_end;
    receiver->assignment_generation = receiver->assignment_config_epoch = 1u;
    receiver->arfcn = 1u;
    receiver->bsic = 5u;
    receiver->channel_type = 8u;
    receiver->tn = 0u;
    receiver->subslot = 0u;
    receiver->tsc = 5u;
    memset(timing, 0, sizeof *timing);
    timing->now_cycle = last_end;
    timing->timing_generation = 1u;
    timing->anchor_generation = 2u;
    timing->cycles_per_qs = 12u;
    timing->unified_valid = 1u;
}

void test_tx_iq_p39_decode_failure_is_visible_without_feedback(void)
{
    CobbaRfTxReceiverState receiver_off;
    CobbaRfTxReceiverState receiver_on;
    CobbaRfTxTiming timing_off;
    CobbaRfTxTiming timing_on;
    static CobbaRfTxIqEvent records[4u * 313u];
    CobbaRfTxIqMonitorSnapshot snapshot;
    size_t count;

    setup_rejected_p39_air(&rf_tx_iq_off, &receiver_off, &timing_off);
    setup_rejected_p39_air(&rf_tx_iq_on, &receiver_on, &timing_on);
    cobba_rf_monitor_init(&tx_iq_monitor);
    cobba_rf_monitor_set_tx_iq_enabled(&tx_iq_monitor, 1);

    CobbaRfOwner owner_off = cobba_rf_owner_from_state(&rf_tx_iq_off);
    cobba_rf_tx_bts_receive_service_after_master_with_iq_observer(
        &owner_off, &timing_off, &receiver_off, NULL);
    CobbaRfOwner owner_on = cobba_rf_owner_from_state(&rf_tx_iq_on);
    cobba_rf_tx_bts_receive_service_after_master_with_iq_observer(
        &owner_on, &timing_on, &receiver_on,
        cobba_rf_monitor_tx_iq_observer(&tx_iq_monitor));

    CHECK(rf_tx_iq_off.radio.scheduler.stats.last_result ==
          rf_tx_iq_on.radio.scheduler.stats.last_result);
    CHECK(rf_tx_iq_on.radio.scheduler.stats.bts_rejected > 0u);
    CHECK(memcmp(&rf_tx_iq_off, &rf_tx_iq_on, sizeof rf_tx_iq_off) == 0);
    cobba_rf_monitor_tx_iq_snapshot(&tx_iq_monitor, &snapshot);
    CHECK(snapshot.captured_samples == 4u * 313u);
    CHECK(snapshot.active_samples == 4u * 296u);
    CHECK(snapshot.guard_samples == 4u * 17u);
    count = cobba_rf_monitor_tx_iq_drain(&tx_iq_monitor, records,
                                         4u * 313u, &snapshot);
    CHECK(count == 4u * 313u);
    CHECK(records[0].absolute_qs == 100000u);
    CHECK(records[0].frame_fn == 20u && records[0].timeslot == 0u);
    CHECK(records[0].arfcn == 1u &&
          records[0].source == COBBA_RF_TX_IQ_SOURCE_P39);
    CHECK(records[0].source_generation == 91u && records[0].lane == 0u);
    CHECK(records[296].status == COBBA_RF_TX_IQ_STATUS_GUARD);
    CHECK(records[296].i == 0 && records[296].q == 0);
    CHECK(records[313].absolute_qs == 105000u);
    CHECK(records[313].frame_fn == 21u && records[313].lane == 1u);

    receiver_on.master_cycle += 5000u * 12u;
    timing_on.now_cycle = receiver_on.master_cycle;
    CobbaRfOwner owner_later = cobba_rf_owner_from_state(&rf_tx_iq_on);
    cobba_rf_tx_bts_receive_service_after_master_with_iq_observer(
        &owner_later, &timing_on, &receiver_on,
        cobba_rf_monitor_tx_iq_observer(&tx_iq_monitor));
    cobba_rf_monitor_tx_iq_snapshot(&tx_iq_monitor, &snapshot);
    CHECK(snapshot.captured_samples == 4u * 313u);
    CHECK(cobba_rf_monitor_set_tx_iq_enabled(&tx_iq_monitor, 0) == 1);
}
