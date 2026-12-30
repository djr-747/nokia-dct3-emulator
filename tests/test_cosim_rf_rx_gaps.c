#include "cosim_rf_monitor_test_support.h"
#include "hw/cobba/cobba.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int rx_gap_failures;

typedef struct CobbaRfSampleRecorder {
    unsigned count;
    CobbaRfSampleEvent event;
} CobbaRfSampleRecorder;

static void record_cobba_rf_sample(void *opaque,
                                   const CobbaRfSampleEvent *event)
{
    CobbaRfSampleRecorder *recorder = (CobbaRfSampleRecorder *)opaque;
    recorder->count++;
    recorder->event = *event;
}

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
        ++rx_gap_failures; \
    } \
} while (0)

static void cosim_rf_test_setup_console_gap(Dct3Machine *machine,
                                           CosimConsole *console,
                                           CobbaRfMonitor *monitor,
                                           TxEventMonitor *tx_monitor)
{
    memset(machine, 0, sizeof *machine);
    setup_direct_rf(&machine->cobba_rf, 0u);
    machine->cobba_rf.radio.acquisition.fcch_on = 1;
    machine->cobba_rf.radio.acquisition.fcch_len = 592;
    machine->cobba_rf.radio.acquisition.fcch_step = 2;
    machine->cobba_rf.handset.synth_arfcn = 1u;
    machine->cobba_rf.observer.tx_trace_init = 1;
    setenv("GUICOSIM", "1", 1);
    cosim_console_init(console, monitor, tx_monitor);
    cosim_console_set_enabled(console, 1);
    CHECK(cosim_console_bind_machine(console, machine) == 1);
}

static void feed_console_capture_component(CobbaRfMonitor *monitor,
                                           CosimConsole *console,
                                           uint64_t sequence,
                                           uint32_t capture_epoch,
                                           uint32_t capture_index,
                                           uint32_t source_pos,
                                           char lane,
                                           int16_t value)
{
    CobbaRfSampleEvent event;

    memset(&event, 0, sizeof event);
    event.sequence = sequence;
    event.source_qs = 1000u + source_pos;
    event.source_fn = 23u;
    event.source_pos = source_pos;
    event.source_block = 7u;
    event.capture_epoch = capture_epoch;
    event.capture_index = capture_index;
    event.arfcn = 1u;
    event.value = value;
    event.status = (uint16_t)(COBBA_RF_SAMPLE_STATUS_PROVENANCE |
                              COBBA_RF_SAMPLE_STATUS_FIFO |
                              COBBA_RF_SAMPLE_STATUS_CAPTURE);
    event.source = COBBA_RF_SAMPLE_SOURCE_CAPTURE;
    event.burst = 'N';
    event.lane = lane;

    CHECK(monitor->observer_context.observer != NULL);
    monitor->observer_context.observer(monitor->observer_context.opaque,
                                       &event);
    cosim_console_service(console);
}

static void check_console_capture_gap(GuiCosimProvider *provider,
                                      uint64_t sequence,
                                      char lane,
                                      int16_t value)
{
    GuiCosimSnapshot snapshot;
    GuiCosimRxSample samples[2];

    memset(&snapshot, 0, sizeof snapshot);
    snapshot.rx_iq = samples;
    snapshot.rx_iq_capacity = sizeof samples / sizeof samples[0];
    CHECK(provider->snapshot(provider->opaque, &snapshot) == 1);
    CHECK(snapshot.rx_iq_count == 0u);
    CHECK(snapshot.rx_gaps != NULL && snapshot.rx_gap_count == 1u);
    if (snapshot.rx_gap_count == 1u) {
        CHECK(snapshot.rx_gaps[0].sequence == sequence);
        CHECK(snapshot.rx_gaps[0].lane == lane);
        CHECK(snapshot.rx_gaps[0].value == value);
        CHECK(snapshot.rx_gaps[0].source == COBBA_RF_SAMPLE_SOURCE_CAPTURE);
    }
}

static void check_console_capture_pair(GuiCosimProvider *provider,
                                       uint64_t sequence,
                                       int16_t i_value,
                                       int16_t q_value,
                                       uint32_t source_pos,
                                       uint32_t capture_index)
{
    GuiCosimSnapshot snapshot;
    GuiCosimRxSample samples[2];

    memset(&snapshot, 0, sizeof snapshot);
    snapshot.rx_iq = samples;
    snapshot.rx_iq_capacity = sizeof samples / sizeof samples[0];
    CHECK(provider->snapshot(provider->opaque, &snapshot) == 1);
    CHECK(snapshot.rx_iq_count == 1u);
    if (snapshot.rx_iq_count == 1u) {
        CHECK(samples[0].sequence == sequence);
        CHECK(samples[0].i == i_value && samples[0].q == q_value);
        CHECK(samples[0].sequence_step == 2u);
        CHECK(samples[0].source == COBBA_RF_SAMPLE_SOURCE_CAPTURE);
        CHECK(samples[0].source_qs_valid == 1u);
        CHECK(samples[0].frame_pos == source_pos);
        CHECK(samples[0].capture_index == capture_index);
    }
    CHECK(snapshot.rx_gap_count == 0u);
}

static void test_console_capture_pairing_uses_source_positions(void)
{
    static Dct3Machine machine;
    static CosimConsole console;
    static CobbaRfMonitor monitor;
    static TxEventMonitor tx_monitor;
    GuiCosimProvider provider;

    cosim_rf_test_setup_console_gap(&machine, &console, &monitor, &tx_monitor);
    provider = cosim_console_provider(&console);

    /* Adjacent capture indices do not make source positions 1 and 2 an IQ
     * pair. Keep I@2, then accept Q@3 in the same source-position bucket. */
    feed_console_capture_component(&monitor, &console, 1u, 11u, 10u, 1u,
                                   'Q', 101);
    feed_console_capture_component(&monitor, &console, 2u, 11u, 11u, 2u,
                                   'I', 102);
    check_console_capture_gap(&provider, 1u, 'Q', 101);
    feed_console_capture_component(&monitor, &console, 3u, 11u, 12u, 3u,
                                   'Q', 103);
    check_console_capture_pair(&provider, 3u, 102, 103, 2u, 11u);

    /* Reversed IQ serialization has the same source-bucket boundary: I@1
     * and Q@2 are separated, while Q@2 pairs with I@3. */
    feed_console_capture_component(&monitor, &console, 4u, 12u, 20u, 1u,
                                   'I', 201);
    feed_console_capture_component(&monitor, &console, 5u, 12u, 21u, 2u,
                                   'Q', 202);
    check_console_capture_gap(&provider, 4u, 'I', 201);
    feed_console_capture_component(&monitor, &console, 6u, 12u, 22u, 3u,
                                   'I', 203);
    check_console_capture_pair(&provider, 6u, 203, 202, 2u, 21u);

    /* A capture beginning on source position 1 has an odd lane origin.
     * Capture indices 0/1 cross a pair boundary; 1/2 share the next pair. */
    feed_console_capture_component(&monitor, &console, 7u, 13u, 0u, 1u,
                                   'Q', 301);
    feed_console_capture_component(&monitor, &console, 8u, 13u, 1u, 2u,
                                   'I', 302);
    check_console_capture_gap(&provider, 7u, 'Q', 301);
    feed_console_capture_component(&monitor, &console, 9u, 13u, 2u, 3u,
                                   'Q', 303);
    check_console_capture_pair(&provider, 9u, 302, 303, 2u, 1u);

    cosim_console_set_enabled(&console, 0);
}

static void read_console_scan_component(CobbaRfMonitor *monitor,
                                        CosimConsole *console)
{
    (void)cobba_rf_monitor_sample(monitor, 1u);
    cosim_console_service(console);
}

static void skip_scan_component_without_observer(Dct3Machine *machine)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&machine->cobba_rf);
    (void)cobba_rf_sample(&cobba_owner, 1u);
}

static void clock_console_scan_block(Dct3Machine *machine, unsigned words)
{
    CobbaRfState *rf = &machine->cobba_rf;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    cobba_rf_clock_scan_block(&cobba_owner,
                              1u, words);
}

static void check_console_scan_gap(GuiCosimProvider *provider,
                                   uint64_t sequence,
                                   char lane)
{
    GuiCosimSnapshot snapshot;
    GuiCosimRxSample samples[2];

    memset(&snapshot, 0, sizeof snapshot);
    snapshot.rx_iq = samples;
    snapshot.rx_iq_capacity = sizeof samples / sizeof samples[0];
    CHECK(provider->snapshot(provider->opaque, &snapshot) == 1);
    CHECK(snapshot.rx_iq_count == 0u);
    CHECK(snapshot.rx_gaps != NULL && snapshot.rx_gap_count == 1u);
    if (snapshot.rx_gap_count == 1u) {
        CHECK(snapshot.rx_gaps[0].sequence == sequence);
        CHECK(snapshot.rx_gaps[0].lane == lane);
        CHECK(snapshot.rx_gaps[0].source == COBBA_RF_SAMPLE_SOURCE_FIFO);
    }
}

static void check_console_scan_pair(GuiCosimProvider *provider,
                                    uint64_t sequence,
                                    uint32_t source_block,
                                    uint32_t source_pos)
{
    GuiCosimSnapshot snapshot;
    GuiCosimRxSample samples[2];

    memset(&snapshot, 0, sizeof snapshot);
    snapshot.rx_iq = samples;
    snapshot.rx_iq_capacity = sizeof samples / sizeof samples[0];
    CHECK(provider->snapshot(provider->opaque, &snapshot) == 1);
    CHECK(snapshot.rx_iq_count == 1u);
    if (snapshot.rx_iq_count == 1u) {
        CHECK(samples[0].sequence == sequence);
        CHECK(samples[0].sequence_step == 2u);
        CHECK(samples[0].source == COBBA_RF_SAMPLE_SOURCE_FIFO);
        CHECK(samples[0].burst == 'P');
        CHECK(samples[0].source_qs == 0u);
        CHECK(samples[0].source_qs_valid == 0u);
        CHECK(samples[0].frame_fn == 0u);
        CHECK(samples[0].frame_pos == source_pos);
        CHECK(samples[0].source_block == source_block);
        CHECK(samples[0].capture_index == UINT32_MAX);
    }
    CHECK(snapshot.rx_gap_count == 0u);
}

static void test_console_scan_pairing_uses_block_offsets(void)
{
    static Dct3Machine machine;
    static CosimConsole console;
    static CobbaRfMonitor monitor;
    static TxEventMonitor tx_monitor;
    GuiCosimProvider provider;
    uint32_t block;

    cosim_rf_test_setup_console_gap(&machine, &console, &monitor, &tx_monitor);
    provider = cosim_console_provider(&console);

    /* The producer's initial I/Q scan offsets form a pair, but power-scan
     * provenance deliberately carries no absolute air timestamp. */
    clock_console_scan_block(&machine, 2u);
    read_console_scan_component(&monitor, &console);
    read_console_scan_component(&monitor, &console);
    block = machine.cobba_rf.handset.fifo_block_generation;
    check_console_scan_pair(&provider, 2u, block, 0u);

    /* Start observation one word into the next scan block. Q@1 and I@2
     * cross a complex-sample boundary and must not pair; I@2/Q@3 recovers. */
    clock_console_scan_block(&machine, 4u);
    skip_scan_component_without_observer(&machine);
    read_console_scan_component(&monitor, &console);
    read_console_scan_component(&monitor, &console);
    check_console_scan_gap(&provider, 3u, 'Q');
    read_console_scan_component(&monitor, &console);
    block = machine.cobba_rf.handset.fifo_block_generation;
    check_console_scan_pair(&provider, 5u, block, 2u);

    cosim_console_set_enabled(&console, 0);
    cosim_rf_test_setup_console_gap(&machine, &console, &monitor, &tx_monitor);
    provider = cosim_console_provider(&console);

    /* Adjacent observer callbacks cannot repair a lost two-word interval:
     * I@0 and Q@3 are both from this block but are not an IQ pair. */
    clock_console_scan_block(&machine, 4u);
    read_console_scan_component(&monitor, &console);
    skip_scan_component_without_observer(&machine);
    skip_scan_component_without_observer(&machine);
    read_console_scan_component(&monitor, &console);
    check_console_scan_gap(&provider, 1u, 'I');

    cosim_console_set_enabled(&console, 0);
    cosim_rf_test_setup_console_gap(&machine, &console, &monitor, &tx_monitor);
    provider = cosim_console_provider(&console);

    /* Matching offsets from separate scan blocks still cannot form a pair. */
    clock_console_scan_block(&machine, 1u);
    read_console_scan_component(&monitor, &console);
    clock_console_scan_block(&machine, 2u);
    skip_scan_component_without_observer(&machine);
    read_console_scan_component(&monitor, &console);
    check_console_scan_gap(&provider, 1u, 'I');

    cosim_console_set_enabled(&console, 0);
}

static void test_console_rx_gap_boundary_and_resume(void)
{
    static Dct3Machine machine;
    static CosimConsole console;
    static CobbaRfMonitor monitor;
    static TxEventMonitor tx_monitor;
    GuiCosimProvider provider;
    GuiCosimSnapshot snapshot;
    GuiCosimRxSample samples[4];
    uint16_t i_value;
    uint16_t q_value;

    cosim_rf_test_setup_console_gap(&machine, &console, &monitor, &tx_monitor);
    provider = cosim_console_provider(&console);

    /* The local RF monitor pause skips provider polls. Keep its queued gap
     * and latest paired detail intact until the next (resumed) poll. */
    i_value = cobba_rf_monitor_sample(&monitor, 1u); /* I, sequence 1 */
    cosim_console_service(&console);
    machine.cobba_rf.handset.rx_enabled = 0u;
    (void)cobba_rf_monitor_sample(&monitor, 1u); /* closed gap, sequence 2 */
    cosim_console_service(&console);
    machine.cobba_rf.handset.rx_enabled = 1u;
    q_value = cobba_rf_monitor_sample(&monitor, 1u); /* Q, sequence 3 */
    cosim_console_service(&console);
    CHECK(console.rx_gap_queue_count == 2u);
    CHECK(console.rx_queue_count == 0u);
    CHECK(console.have_q && !console.have_i);

    /* Keep the provider unpolled through a second break, as the local RF
     * detail pause does; resume only after a fresh pair has been produced. */
    machine.cobba_rf.handset.rx_enabled = 0u;
    (void)cobba_rf_monitor_sample(&monitor, 1u);
    cosim_console_service(&console);
    machine.cobba_rf.handset.rx_enabled = 1u;
    (void)cobba_rf_monitor_sample(&monitor, 1u);
    cosim_console_service(&console);
    (void)cobba_rf_monitor_sample(&monitor, 1u);
    cosim_console_service(&console);
    CHECK(console.rx_gap_queue_count == 4u);
    CHECK(console.rx_queue_count == 1u);
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.rx_iq = samples;
    snapshot.rx_iq_capacity = 4u;
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.rx_iq_count == 1u && samples[0].sequence == 6u);
    CHECK(snapshot.rx_gap_count == 4u && snapshot.rx_gaps != NULL);
    CHECK(snapshot.rx_gaps[0].sequence == 1u &&
          snapshot.rx_gaps[0].value == (int16_t)i_value);
    CHECK(snapshot.rx_gaps[0].status == (COBBA_RF_SAMPLE_STATUS_DIRECT |
                                         COBBA_RF_SAMPLE_STATUS_PROVENANCE));
    CHECK(snapshot.rx_gaps[0].source == COBBA_RF_SAMPLE_SOURCE_DIRECT);
    CHECK(snapshot.rx_gaps[0].lane == 'I');
    CHECK(snapshot.rx_gaps[1].sequence == 2u &&
          snapshot.rx_gaps[1].value == 0);
    CHECK(snapshot.rx_gaps[1].status == (COBBA_RF_SAMPLE_STATUS_RX_CLOSED |
                                         COBBA_RF_SAMPLE_STATUS_ZERO));
    CHECK(snapshot.rx_gaps[1].source == COBBA_RF_SAMPLE_SOURCE_UNKNOWN);
    CHECK(snapshot.rx_gaps[1].lane == '-');
    CHECK(snapshot.rx_gaps[2].sequence == 3u &&
          snapshot.rx_gaps[2].value == (int16_t)q_value);
    CHECK(snapshot.rx_gaps[2].status ==
          (uint16_t)(COBBA_RF_SAMPLE_STATUS_DIRECT |
                     COBBA_RF_SAMPLE_STATUS_PROVENANCE |
                     (q_value == 0u ? COBBA_RF_SAMPLE_STATUS_ZERO : 0u)));
    CHECK(snapshot.rx_gaps[2].source == COBBA_RF_SAMPLE_SOURCE_DIRECT);
    CHECK(snapshot.rx_gaps[2].lane == 'Q');
    CHECK(snapshot.rx_gaps[3].sequence == 4u &&
          snapshot.rx_gaps[3].value == 0);
    CHECK(snapshot.rx_gaps[3].status == (COBBA_RF_SAMPLE_STATUS_RX_CLOSED |
                                         COBBA_RF_SAMPLE_STATUS_ZERO));
    CHECK(snapshot.rx_gaps[3].source == COBBA_RF_SAMPLE_SOURCE_UNKNOWN);
    CHECK(snapshot.rx_gaps[3].lane == '-');
    CHECK(snapshot.rx_received == 6u && snapshot.rx_closed == 2u);
    CHECK(snapshot.rx_pair_discontinuities == 4u);
    cosim_console_set_enabled(&console, 0);
}

static void test_console_rx_gap_order_overflow_and_clear(void)
{
    static Dct3Machine machine;
    static CosimConsole console;
    static CobbaRfMonitor monitor;
    static TxEventMonitor tx_monitor;
    GuiCosimProvider provider;
    GuiCosimSnapshot snapshot;
    GuiCosimRxSample samples[GUI_COSIM_RX_BATCH_MAX];

    cosim_rf_test_setup_console_gap(&machine, &console, &monitor, &tx_monitor);
    provider = cosim_console_provider(&console);

    /* A gap after the first 4K emitted pairs must wait until the remaining
     * pair is returned, so both streams can be merged by read sequence. */
    for (unsigned i = 0u; i < (GUI_COSIM_RX_BATCH_MAX + 1u) * 2u; ++i) {
        (void)cobba_rf_monitor_sample(&monitor, 1u);
        cosim_console_service(&console);
    }
    machine.cobba_rf.handset.rx_enabled = 0u;
    (void)cobba_rf_monitor_sample(&monitor, 1u);
    cosim_console_service(&console);
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.rx_iq = samples;
    snapshot.rx_iq_capacity = GUI_COSIM_RX_BATCH_MAX;
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.rx_iq_count == GUI_COSIM_RX_BATCH_MAX);
    CHECK(samples[GUI_COSIM_RX_BATCH_MAX - 1u].sequence ==
          (uint64_t)GUI_COSIM_RX_BATCH_MAX * 2u);
    CHECK(snapshot.rx_gaps != NULL);
    CHECK(snapshot.rx_gap_count == 0u && console.rx_gap_queue_count == 1u);
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.rx_iq = samples;
    snapshot.rx_iq_capacity = GUI_COSIM_RX_BATCH_MAX;
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.rx_iq_count == 1u);
    CHECK(samples[0].sequence ==
          (uint64_t)(GUI_COSIM_RX_BATCH_MAX + 1u) * 2u);
    CHECK(snapshot.rx_gap_count == 1u);
    CHECK(snapshot.rx_gaps[0].sequence == samples[0].sequence + 1u);

    /* A monitor clear resets both retained gaps and cumulative loss. */
    for (unsigned i = 0u; i < GUI_COSIM_RX_GAP_BATCH_MAX + 2u; ++i) {
        (void)cobba_rf_monitor_sample(&monitor, 1u);
        cosim_console_service(&console);
    }
    CHECK(console.rx_gap_queue_count == GUI_COSIM_RX_GAP_BATCH_MAX);
    CHECK(console.rx_gap_dropped == 2u);
    memset(&snapshot, 0, sizeof snapshot);
    snapshot.rx_iq = samples;
    snapshot.rx_iq_capacity = GUI_COSIM_RX_BATCH_MAX;
    CHECK(provider.snapshot(provider.opaque, &snapshot) == 1);
    CHECK(snapshot.rx_iq_count == 0u);
    CHECK(snapshot.rx_gaps != NULL);
    CHECK(snapshot.rx_gap_count == GUI_COSIM_RX_GAP_BATCH_MAX);
    CHECK(snapshot.rx_gap_dropped == 2u);
    CHECK(snapshot.rx_gaps[GUI_COSIM_RX_GAP_BATCH_MAX - 1u].sequence ==
          snapshot.rx_gaps[0].sequence + GUI_COSIM_RX_GAP_BATCH_MAX - 1u);
    CHECK(snapshot.rx_gaps[0].value == 0);
    CHECK(snapshot.rx_gaps[0].status == (COBBA_RF_SAMPLE_STATUS_RX_CLOSED |
                                         COBBA_RF_SAMPLE_STATUS_ZERO));
    CHECK(snapshot.rx_gaps[0].source == COBBA_RF_SAMPLE_SOURCE_UNKNOWN);
    CHECK(snapshot.rx_gaps[0].lane == '-');
    {
        GuiCosimAction clear;
        memset(&clear, 0, sizeof clear);
        clear.code = GUI_COSIM_ACTION_MONITOR_CLEAR;
        provider.action(provider.opaque, &clear);
        cosim_console_apply_actions(&console);
    }
    CHECK(console.rx_gap_queue_count == 0u && console.rx_gap_dropped == 0u);
    CHECK(console.rx_queue_count == 0u && console.rx_queue_dropped == 0u);

    /* A fresh closed read is retained until polling resumes. Disable then
     * retires the observer and clears that queued record and its counters. */
    machine.cobba_rf.handset.rx_enabled = 0u;
    (void)cobba_rf_monitor_sample(&monitor, 1u);
    cosim_console_service(&console);
    CHECK(console.rx_gap_queue_count == 1u);
    cosim_console_set_enabled(&console, 0);
    CHECK(console.rx_gap_queue_count == 0u && console.rx_gap_dropped == 0u);
    (void)cobba_rf_monitor_sample(&monitor, 1u);
    cosim_console_service(&console);
    CHECK(monitor.received == 0u && console.rx_gap_queue_count == 0u);
}

static void check_sample_event_matches_result(
    const CobbaRfSampleEvent *event, const CobbaRfSampleResult *result)
{
    CHECK(event->source_qs == result->source_qs);
    CHECK(event->source_fn == result->source_fn);
    CHECK(event->source_pos == result->source_pos);
    CHECK(event->source_block == result->source_block);
    CHECK(event->capture_epoch == result->capture_epoch);
    CHECK(event->capture_index == result->capture_index);
    CHECK(event->fifo_dropped == result->fifo_dropped);
    CHECK(event->fifo_underruns == result->fifo_underruns);
    CHECK(event->arfcn == result->arfcn);
    CHECK(event->value == (int16_t)result->value);
    CHECK(event->status == result->status);
    CHECK(event->source == result->source);
    CHECK(event->burst == (result->burst ? result->burst : '-'));
    CHECK(event->lane == (result->lane ? result->lane : '-'));
}

static void check_sample_result_has_no_source(
    const CobbaRfSampleResult *result)
{
    CHECK(result->source_qs == 0u);
    CHECK(result->source_fn == 0u);
    CHECK(result->source_pos == 0u);
    CHECK(result->source_block == 0u);
    CHECK(result->capture_epoch == 0u);
    CHECK(result->capture_index == UINT32_MAX);
    CHECK(result->source == COBBA_RF_SAMPLE_SOURCE_UNKNOWN);
    CHECK(result->burst == '-');
    CHECK(result->lane == '-');
    CHECK((result->status & (COBBA_RF_SAMPLE_STATUS_PROVENANCE |
                             COBBA_RF_SAMPLE_STATUS_FIFO |
                             COBBA_RF_SAMPLE_STATUS_CAPTURE |
                             COBBA_RF_SAMPLE_STATUS_DIRECT)) == 0u);
}

static void test_cobba_typed_sample_result(void)
{
    CobbaRfState bare;
    CobbaRfState typed;
    CobbaRfState closed;
    CobbaRfState underrun;
    CobbaRfSampleRecorder recorder;
    CobbaRfSampleRecorder legacy_recorder;
    CobbaRfSampleObserverContext context;
    CobbaRfSampleObserverContext legacy_context;
    CobbaRfSampleResult result;
    CobbaRfOwner owner;
    CobbaRfOwner bare_owner;
    CobbaRfState legacy_observed;
    uint16_t bare_value;
    uint16_t legacy_value;
    unsigned head;
    uint64_t reads_before;

    /* Consume a real scan FIFO word, then compare its typed result and
     * observer event with the compatibility scalar read on an identical
     * machine. This pins the block/value join as well as full provenance. */
    setup_direct_rf(&bare, 2u);
    owner = cobba_rf_owner_from_state(&bare);
    cobba_rf_clock_scan_block(&owner, 1u, 2u);
    typed = bare;
    head = typed.handset.fifo_head;
    legacy_observed = typed;
    bare_owner = cobba_rf_owner_from_state(&bare);
    bare_value = cobba_rf_sample(&bare_owner, 1u);

    memset(&recorder, 0, sizeof recorder);
    memset(&legacy_recorder, 0, sizeof legacy_recorder);
    cobba_rf_sample_observer_context_init(&context,
                                          record_cobba_rf_sample,
                                          &recorder);
    cobba_rf_sample_observer_context_init(&legacy_context,
                                          record_cobba_rf_sample,
                                          &legacy_recorder);
    legacy_value = cobba_rf_sample_with_observer(
        &legacy_observed, 1u, &legacy_context);
    owner = cobba_rf_owner_from_state(&typed);
    result = cobba_rf_sample_result(&owner, 1u, &context);
    CHECK(result.reason == COBBA_RF_SAMPLE_REASON_FIFO);
    CHECK(result.arfcn == 1u);
    CHECK(result.value == bare_value);
    CHECK(result.value == legacy_value);
    CHECK(result.value == typed.handset.fifo[head]);
    CHECK(result.source == COBBA_RF_SAMPLE_SOURCE_FIFO);
    CHECK(result.status & COBBA_RF_SAMPLE_STATUS_FIFO);
    CHECK(result.source_block != 0u);
    CHECK(result.source_qs == typed.handset.fifo_src_qs[head]);
    CHECK(result.source_fn == typed.handset.fifo_src_fn[head]);
    CHECK(result.source_pos == typed.handset.fifo_src_pos[head]);
    CHECK(result.source_block == typed.handset.fifo_src_block[head]);
    CHECK(result.capture_epoch == typed.handset.fifo_src_capture_epoch[head]);
    CHECK(result.capture_index == typed.handset.fifo_src_capture_index[head]);
    CHECK(result.burst == typed.handset.fifo_src_burst[head]);
    CHECK(result.lane == typed.handset.fifo_src_lane[head]);
    CHECK(result.status & COBBA_RF_SAMPLE_STATUS_PROVENANCE);
    CHECK(recorder.count == 1u);
    if (recorder.count == 1u) {
        CHECK(recorder.event.sequence == 1u);
        check_sample_event_matches_result(&recorder.event, &result);
    }
    CHECK(legacy_recorder.count == 1u);
    if (recorder.count == 1u && legacy_recorder.count == 1u)
        CHECK(memcmp(&recorder.event, &legacy_recorder.event,
                     sizeof recorder.event) == 0);
    CHECK(memcmp(&bare, &typed, sizeof typed) == 0);
    CHECK(memcmp(&legacy_observed, &typed, sizeof typed) == 0);

    /* Closed RX and a clocked empty FIFO are distinct transport outcomes.
     * The latter increments only the existing underrun counter. */
    setup_direct_rf(&closed, 0u);
    closed.handset.rx_enabled = 0;
    reads_before = closed.radio.nreads;
    owner = cobba_rf_owner_from_state(&closed);
    result = cobba_rf_sample_result(&owner, 1u, NULL);
    CHECK(result.reason == COBBA_RF_SAMPLE_REASON_RX_CLOSED);
    CHECK(result.arfcn == 1u);
    CHECK(result.value == 0u);
    CHECK(result.status == (COBBA_RF_SAMPLE_STATUS_RX_CLOSED |
                            COBBA_RF_SAMPLE_STATUS_ZERO));
    check_sample_result_has_no_source(&result);
    CHECK(result.fifo_dropped == 0u);
    CHECK(result.fifo_underruns == 0u);
    CHECK(closed.radio.nreads == reads_before);

    /* The DSP port's disabled return is a distinct typed outcome, while the
     * established reason numbers remain stable for FIFO/direct consumers. */
    CHECK(COBBA_RF_SAMPLE_REASON_FIFO == 0);
    CHECK(COBBA_RF_SAMPLE_REASON_RX_CLOSED == 1);
    CHECK(COBBA_RF_SAMPLE_REASON_FIFO_UNDERRUN == 2);
    CHECK(COBBA_RF_SAMPLE_REASON_PRECLOCK_DIRECT == 3);
    CHECK(COBBA_RF_SAMPLE_REASON_DISABLED == 4);
    memset(&recorder, 0, sizeof recorder);
    cobba_rf_sample_observer_context_init(&context,
                                          record_cobba_rf_sample,
                                          &recorder);
    closed.handset.synth_arfcn = 17;
    cobba_rf_sample_observer_bind_owner(&context, &owner);
    CHECK(cobba_rf_sample_observer_owns(&context, &owner));
    CHECK(!cobba_rf_sample_observer_owns(&context, &bare_owner));
    CHECK(!cobba_rf_sample_observer_owns(&context, NULL));
    cobba_rf_sample_observe_returned(&bare_owner, 1u, COBBA_RF_SAMPLE_STATUS_DISABLED, &context);
    cobba_rf_sample_observe_returned(NULL, 1u, COBBA_RF_SAMPLE_STATUS_DISABLED, &context);
    CHECK(!recorder.count && !context.sequence);
    cobba_rf_sample_observe_returned(&owner, 0u,
        COBBA_RF_SAMPLE_STATUS_DISABLED | COBBA_RF_SAMPLE_STATUS_ZERO, &context);
    CHECK(closed.radio.nreads == reads_before);
    CHECK(recorder.count == 1u);
    if (recorder.count == 1u) {
        CHECK(recorder.event.arfcn == 17u);
        CHECK(recorder.event.reason == COBBA_RF_SAMPLE_REASON_DISABLED);
        CHECK(recorder.event.status & COBBA_RF_SAMPLE_STATUS_DISABLED);
    }

    setup_direct_rf(&underrun, 0u);
    underrun.handset.fifo_clocked = 1u;
    underrun.handset.fifo_underruns = 4u;
    reads_before = underrun.radio.nreads;
    memset(&recorder, 0, sizeof recorder);
    cobba_rf_sample_observer_context_init(&context,
                                          record_cobba_rf_sample,
                                          &recorder);
    owner = cobba_rf_owner_from_state(&underrun);
    result = cobba_rf_sample_result(&owner, 1u, &context);
    CHECK(result.reason == COBBA_RF_SAMPLE_REASON_FIFO_UNDERRUN);
    CHECK(result.arfcn == 1u);
    CHECK(result.value == 0u);
    CHECK(result.status == (COBBA_RF_SAMPLE_STATUS_UNDERRUN |
                            COBBA_RF_SAMPLE_STATUS_ZERO));
    check_sample_result_has_no_source(&result);
    CHECK(result.fifo_dropped == 0u);
    CHECK(result.fifo_underruns == 5u);
    CHECK(underrun.handset.fifo_underruns == 5u);
    CHECK(underrun.radio.nreads == reads_before);
    CHECK(recorder.count == 1u);
    if (recorder.count == 1u)
        check_sample_event_matches_result(&recorder.event, &result);

    /* Before block clocking starts, the same core still exposes the legacy
     * direct generator while naming that boundary explicitly. */
    setup_direct_rf(&bare, 3u);
    bare.radio.nreads = (uint64_t)2u * 5000u + 37u;
    typed = bare;
    memset(&recorder, 0, sizeof recorder);
    cobba_rf_sample_observer_context_init(&context,
                                          record_cobba_rf_sample,
                                          &recorder);
    owner = cobba_rf_owner_from_state(&typed);
    result = cobba_rf_sample_result(&owner, 1u, &context);
    bare_owner = cobba_rf_owner_from_state(&bare);
    bare_value = cobba_rf_sample(&bare_owner, 1u);
    CHECK(result.reason == COBBA_RF_SAMPLE_REASON_PRECLOCK_DIRECT);
    CHECK(result.arfcn == 1u);
    CHECK(result.value == bare_value);
    CHECK(result.source == COBBA_RF_SAMPLE_SOURCE_DIRECT);
    CHECK(result.status & COBBA_RF_SAMPLE_STATUS_DIRECT);
    CHECK(result.status & COBBA_RF_SAMPLE_STATUS_PROVENANCE);
    CHECK(result.source_qs == 10037u);
    CHECK(result.source_fn == 2u);
    CHECK(result.source_pos == 37u);
    CHECK(result.source_block == 0u);
    CHECK(result.capture_epoch == 0u);
    CHECK(result.capture_index == UINT32_MAX);
    CHECK(result.burst == '-');
    CHECK(recorder.count == 1u);
    if (recorder.count == 1u)
        check_sample_event_matches_result(&recorder.event, &result);
    CHECK(memcmp(&bare, &typed, sizeof typed) == 0);
}

int test_cosim_rf_rx_gaps(void)
{
    test_console_capture_pairing_uses_source_positions();
    test_console_scan_pairing_uses_block_offsets();
    test_console_rx_gap_boundary_and_resume();
    test_console_rx_gap_order_overflow_and_clear();
    test_cobba_typed_sample_result();
    return rx_gap_failures;
}
