/* Observer-only native RX monitor for the COBBA port-0x27 stream. */
#include "harness/diagnostics/rf_monitor.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t g_preclock_direct_report_hits;
static CobbaRfSampleEvent g_preclock_direct_report_first;
static int g_preclock_direct_report_enabled;
static int g_preclock_direct_report_first_valid;
static int g_preclock_direct_report_registered;
static int g_producer_observe_enabled = -1;
static int g_producer_observe_fn_loaded;
static int g_producer_observe_fn_filter;
static int g_producer_observe_fn_invalid;
static uint32_t g_producer_observe_fn;
static int g_producer_observe_qs_filter;
static int g_producer_observe_qs_invalid;
static uint64_t g_producer_observe_qs;
static unsigned g_producer_observe_rows;

int cobba_rf_monitor_producer_observation_enabled(void)
{
    const char *enabled;

    if (g_producer_observe_enabled < 0) {
        enabled = getenv("DSP54_RF_PRODUCER_OBS");
        g_producer_observe_enabled = enabled && *enabled &&
                                     strtol(enabled, NULL, 0) != 0;
    }
    return g_producer_observe_enabled;
}

static const char *rf_producer_dedicated_subprovider_name(unsigned subprovider)
{
    switch (subprovider) {
    case COBBA_RF_DEDICATED_FACCH_DL: return "facch_dl";
    case COBBA_RF_DEDICATED_SACCH_DL: return "sacch_dl";
    case COBBA_RF_DEDICATED_UA: return "ua";
    case COBBA_RF_DEDICATED_LU_ACCEPT: return "lu_accept";
    case COBBA_RF_DEDICATED_RELEASE: return "release";
    case COBBA_RF_DEDICATED_DISC: return "disc";
    case COBBA_RF_DEDICATED_SDCCH_DL: return "sdcch_dl";
    default: return "none";
    }
}

static void rf_monitor_producer_observe(
    void *opaque, const CobbaRfProducerDecision *event)
{
    CobbaRfMonitor *monitor = (CobbaRfMonitor *)opaque;
    const char *fn_filter;

    if (!monitor || !event)
        return;
    if (!cobba_rf_monitor_producer_observation_enabled())
        return;
    if (!g_producer_observe_fn_loaded) {
        char *end = NULL;
        unsigned long value;

        g_producer_observe_fn_loaded = 1;
        fn_filter = getenv("DSP54_RF_PRODUCER_OBS_FN");
        if (fn_filter && *fn_filter) {
            g_producer_observe_fn_filter = 1;
            value = strtoul(fn_filter, &end, 0);
            if (end == fn_filter || *end != '\0' || value > UINT32_MAX)
                g_producer_observe_fn_invalid = 1;
            else
                g_producer_observe_fn = (uint32_t)value;
        }
        fn_filter = getenv("DSP54_RF_PRODUCER_OBS_QS");
        if (fn_filter && *fn_filter) {
            char *end = NULL;
            unsigned long long value;

            g_producer_observe_qs_filter = 1;
            errno = 0;
            value = strtoull(fn_filter, &end, 0);
            if (errno == ERANGE || end == fn_filter || *end != '\0' ||
                fn_filter[0] == '-')
                g_producer_observe_qs_invalid = 1;
            else
                g_producer_observe_qs = (uint64_t)value;
        }
    }
    if (g_producer_observe_fn_invalid ||
        (g_producer_observe_fn_filter && event->fn != g_producer_observe_fn) ||
        g_producer_observe_qs_invalid ||
        (g_producer_observe_qs_filter &&
         event->source_qs != g_producer_observe_qs))
        return;
    if (g_producer_observe_rows >= 256u)
        return;
    ++g_producer_observe_rows;
    fprintf(stderr,
            "[rf] PRODUCER-DECISION #%u provider=%u hit=%u sample=%04x "
            "fn=%u pos=%u source_qs=%llu dedicated_subprovider=%s "
            "dedicated_hit=%u assignment_locked=%u config_frozen=%u "
            "generation=%u config_epoch=%u tn=%u sdcch_eligible=%u "
            "sdcch_span=%u slot_pos=%u sdcch_fallback=%u "
            "sdcch_start_qs=%llu sdcch_end_qs=%llu\n",
            g_producer_observe_rows, event->provider, event->hit,
            (unsigned)event->sample, event->fn, event->pos,
            (unsigned long long)event->source_qs,
            rf_producer_dedicated_subprovider_name(
                event->dedicated_subprovider), event->dedicated_hit,
            event->assignment_locked, event->config_frozen,
            event->assignment_generation, event->config_epoch, event->tn,
            event->sdcch_eligible, event->sdcch_span, event->slot_pos,
            event->sdcch_fallback,
            (unsigned long long)event->sdcch_start_qs,
            (unsigned long long)event->sdcch_end_qs);
}

static void rf_monitor_bind_producer_observer(CobbaRfMonitor *monitor)
{
    cobba_rf_sample_observer_set_producer(
        &monitor->observer_context, rf_monitor_producer_observe, monitor);
}

static void rf_monitor_preclock_direct_report(void)
{
    const CobbaRfSampleEvent *first = &g_preclock_direct_report_first;

    if (!g_preclock_direct_report_enabled)
        return;
    fprintf(stderr, "[rf] PRECLOCK_DIRECT_COUNT enabled=1 hits=%llu\n",
            (unsigned long long)g_preclock_direct_report_hits);
    if (!g_preclock_direct_report_first_valid) {
        fprintf(stderr, "[rf] PRECLOCK_DIRECT_FIRST enabled=1 present=0\n");
        return;
    }
    fprintf(stderr,
            "[rf] PRECLOCK_DIRECT_FIRST enabled=1 reason=PRECLOCK_DIRECT "
            "sequence=%llu source_qs=%llu source_fn=%u source_pos=%u "
            "arfcn=%04x value=%04x status=0x%04x "
            "rx_enabled_before=1 fifo_count_before=0 fifo_clocked_before=0\n",
            (unsigned long long)first->sequence,
            (unsigned long long)first->source_qs,
            first->source_fn, first->source_pos,
            (unsigned)first->arfcn, (unsigned)(uint16_t)first->value,
            (unsigned)first->status);
}

static void rf_monitor_account_source_edge(
    CobbaRfMonitor *monitor, const CobbaRfSampleEvent *event)
{
    uint64_t delta;

    if (!(event->status & COBBA_RF_SAMPLE_STATUS_PROVENANCE) ||
        event->burst == 'P')
        return;
    if (monitor->source_edge_have &&
        monitor->source_edge_source == event->source &&
        event->source_qs > monitor->source_edge_last_qs) {
        delta = event->source_qs - monitor->source_edge_last_qs;
        if (delta > 1u)
            monitor->source_edge_collapsed += delta - 1u;
    }
    monitor->source_edge_last_qs = event->source_qs;
    monitor->source_edge_source = event->source;
    monitor->source_edge_have = 1u;
}

static void rf_monitor_observe(void *opaque,
                               const CobbaRfSampleEvent *event)
{
    CobbaRfMonitor *monitor = (CobbaRfMonitor *)opaque;
    uint32_t fifo_delta;
    uint32_t underrun_delta;
    unsigned index;

    if (!monitor || !event)
        return;

    if (monitor->preclock_direct_count_enabled &&
        event->reason == COBBA_RF_SAMPLE_REASON_PRECLOCK_DIRECT) {
        monitor->preclock_direct_hits++;
        if (g_preclock_direct_report_enabled) {
            g_preclock_direct_report_hits++;
            if (!g_preclock_direct_report_first_valid) {
                g_preclock_direct_report_first = *event;
                g_preclock_direct_report_first_valid = 1;
            }
        }
    }
    if (monitor->preclock_direct_count_only)
        return;

    monitor->received++;
    monitor->next_sequence = event->sequence + 1u;
    if (event->status & COBBA_RF_SAMPLE_STATUS_SOURCE_GAP)
        monitor->source_gaps++;
    rf_monitor_account_source_edge(monitor, event);
    if (event->status & COBBA_RF_SAMPLE_STATUS_RX_CLOSED)
        monitor->rx_closed++;
    if (event->status & COBBA_RF_SAMPLE_STATUS_ZERO)
        monitor->zero_values++;

    /* The event carries the peripheral's cumulative counters.  Count deltas
     * so a single monitor row can account for an arbitrary FIFO overwrite or
     * a run of underruns without conflating them with ring overwrites. */
    /* A snapshot restore can legitimately rewind the peripheral counters.
     * Treat that as a new baseline instead of turning the unsigned subtraction
     * into a multi-billion-event false drop. */
    fifo_delta = event->fifo_dropped >= monitor->fifo_dropped_seen
               ? event->fifo_dropped - monitor->fifo_dropped_seen
               : event->fifo_dropped;
    underrun_delta = event->fifo_underruns >= monitor->fifo_underruns_seen
                   ? event->fifo_underruns - monitor->fifo_underruns_seen
                   : event->fifo_underruns;
    if (monitor->fifo_counts_valid) {
        monitor->fifo_dropped += fifo_delta;
        monitor->underruns += underrun_delta;
    } else {
        /* The first event may itself be an underrun or may report FIFO
         * overflows that happened before the monitor was attached.  Preserve
         * those real peripheral counts instead of silently losing them. */
        monitor->fifo_dropped += event->fifo_dropped;
        monitor->underruns += event->fifo_underruns;
        monitor->fifo_counts_valid = 1u;
    }
    monitor->fifo_dropped_seen = event->fifo_dropped;
    monitor->fifo_underruns_seen = event->fifo_underruns;

    if (monitor->write_index - monitor->read_index >=
        (uint64_t)COBBA_RF_MONITOR_RING_CAPACITY) {
        ++monitor->read_index;
        ++monitor->ring_dropped;
    }
    index = (unsigned)(monitor->write_index &
                       (COBBA_RF_MONITOR_RING_CAPACITY - 1u));
    monitor->ring[index] = *event;
    ++monitor->write_index;
}

static void rf_monitor_tx_iq_observe(
    void *opaque, const GsmRadioTxWave *wave,
    const GsmRadioTxIqBlock *block)
{
    (void)cobba_rf_monitor_tx_iq_capture_wave(
        (CobbaRfMonitor *)opaque, wave, block);
}

void cobba_rf_monitor_init(CobbaRfMonitor *monitor)
{
    if (!monitor)
        return;
    memset(monitor, 0, sizeof *monitor);
    cobba_rf_sample_observer_context_init(&monitor->observer_context,
                                          rf_monitor_observe, monitor);
    rf_monitor_bind_producer_observer(monitor);
    monitor->tx_iq_observer.context = monitor;
}

int cobba_rf_monitor_dispose(CobbaRfMonitor *monitor)
{
    if (!monitor)
        return 0;
    if (monitor->tx_iq_observer_attached)
        return 0;
    cobba_rf_monitor_detach(monitor);
    cobba_rf_monitor_clear(monitor);
    return cobba_rf_monitor_set_tx_iq_enabled(monitor, 0);
}

int cobba_rf_monitor_attach(CobbaRfMonitor *monitor, void *rf)
{
    if (!monitor || !rf)
        return 0;
    if (monitor->rf == rf) {
        if (monitor->observer_context.observer != rf_monitor_observe ||
            monitor->observer_context.opaque != monitor ||
            monitor->observer_context.producer_observer !=
                rf_monitor_producer_observe ||
            monitor->observer_context.producer_opaque != monitor) {
            cobba_rf_sample_observer_context_init(&monitor->observer_context,
                                                  rf_monitor_observe, monitor);
            rf_monitor_bind_producer_observer(monitor);
            CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
            monitor->fifo_dropped_seen = cobba_rf_fifo_dropped(&cobba_owner);
            CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
            monitor->fifo_underruns_seen = cobba_rf_fifo_underruns(&cobba_owner2);
            monitor->observer_context.fifo_dropped_seen =
                monitor->fifo_dropped_seen;
            monitor->observer_context.fifo_underruns_seen =
                monitor->fifo_underruns_seen;
            monitor->source_edge_last_qs = 0u;
            monitor->source_edge_source = 0u;
            monitor->source_edge_have = 0u;
            monitor->fifo_counts_valid = 1u;
        }
        monitor->observer_context.rf = rf;
        return 1;
    }
    if (monitor->rf)
        return 0;
    /* A detached monitor may be rebound to a different machine.  Start the
     * new ownership epoch with an empty ring so records and sequence numbers
     * cannot be mixed across machines. */
    cobba_rf_monitor_clear(monitor);
    /* Keep the observer state beside the ring.  No process-global registry is
     * needed, so two machines may sample independently without address based
     * routing or teardown races. */
    cobba_rf_sample_observer_context_init(&monitor->observer_context,
                                          rf_monitor_observe, monitor);
    rf_monitor_bind_producer_observer(monitor);
    monitor->observer_context.rf = rf;
    monitor->rf = rf;
    /* Rebinding starts a fresh peripheral-counter baseline.  The emulated
     * FIFO counters are cumulative and may be restored with the machine. */
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(rf);
    monitor->fifo_dropped_seen = cobba_rf_fifo_dropped(&cobba_owner3);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(rf);
    monitor->fifo_underruns_seen = cobba_rf_fifo_underruns(&cobba_owner4);
    monitor->observer_context.fifo_dropped_seen = monitor->fifo_dropped_seen;
    monitor->observer_context.fifo_underruns_seen =
        monitor->fifo_underruns_seen;
    monitor->fifo_counts_valid = 1u;
    return 1;
}

void cobba_rf_monitor_detach(CobbaRfMonitor *monitor)
{
    if (!monitor)
        return;
    /* Clear the callback before dropping the RF pointer.  A bridge callback
     * can still be in flight during teardown; its context then fails closed
     * without dereferencing this monitor as an active observer. */
    cobba_rf_sample_observer_context_init(&monitor->observer_context,
                                          NULL, NULL);
    monitor->rf = NULL;
}

uint16_t cobba_rf_monitor_sample(CobbaRfMonitor *monitor,
                                  uint16_t cell_arfcn)
{
    if (!monitor || !monitor->rf)
        return 0u;
    return cobba_rf_sample_with_observer(monitor->rf, cell_arfcn,
                                         &monitor->observer_context);
}

void cobba_rf_monitor_clear(CobbaRfMonitor *monitor)
{
    void *rf;

    if (!monitor)
        return;
    rf = monitor->rf;
    monitor->read_index = 0u;
    monitor->write_index = 0u;
    monitor->next_sequence = 0u;
    monitor->received = 0u;
    monitor->ring_dropped = 0u;
    monitor->source_gaps = 0u;
    monitor->source_edge_collapsed = 0u;
    monitor->fifo_dropped = 0u;
    monitor->underruns = 0u;
    monitor->rx_closed = 0u;
    monitor->zero_values = 0u;
    cobba_rf_monitor_tx_iq_clear(monitor);
    /* Reset sequence/source baselines with the UI history.  Keep the
     * callback, opaque monitor ownership, and process-lifetime reachability
     * tally intact when attached. */
    monitor->observer_context.sequence = 0u;
    monitor->observer_context.last_source_qs = 0u;
    monitor->observer_context.fifo_dropped_seen = 0u;
    monitor->observer_context.fifo_underruns_seen = 0u;
    monitor->observer_context.last_sample_status = 0u;
    monitor->observer_context.source_have = 0u;
    memset(&monitor->observer_context.producer_latch, 0,
           sizeof monitor->observer_context.producer_latch);
    monitor->observer_context.producer_latch_pending = 0u;
    monitor->observer_context.producer_latch_seen = 0u;
    monitor->observer_context.signal_join_armed = 0u;
    dsp54_rf_signal_join_init(&monitor->observer_context.signal_join);
    monitor->source_edge_last_qs = 0u;
    monitor->source_edge_source = 0u;
    monitor->source_edge_have = 0u;
    monitor->rf = rf;
    if (rf) {
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
        monitor->fifo_dropped_seen = cobba_rf_fifo_dropped(&cobba_owner);
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
        monitor->fifo_underruns_seen = cobba_rf_fifo_underruns(&cobba_owner2);
        monitor->observer_context.fifo_dropped_seen =
            monitor->fifo_dropped_seen;
        monitor->observer_context.fifo_underruns_seen =
            monitor->fifo_underruns_seen;
        monitor->fifo_counts_valid = 1u;
    } else {
        monitor->fifo_dropped_seen = 0u;
        monitor->fifo_underruns_seen = 0u;
        monitor->observer_context.fifo_dropped_seen = 0u;
        monitor->observer_context.fifo_underruns_seen = 0u;
        monitor->fifo_counts_valid = 0u;
    }
}

void cobba_rf_monitor_preclock_direct_configure(CobbaRfMonitor *monitor,
                                                int enabled,
                                                int counter_only)
{
    if (!monitor)
        return;
    monitor->preclock_direct_count_enabled = enabled != 0;
    monitor->preclock_direct_count_only = enabled && counter_only;
}

uint64_t cobba_rf_monitor_preclock_direct_hits(
    const CobbaRfMonitor *monitor)
{
    return monitor ? monitor->preclock_direct_hits : 0u;
}

int cobba_rf_monitor_preclock_direct_counter_init(CobbaRfMonitor *monitor)
{
    const char *value;
    int enabled;

    if (!monitor)
        return 0;
    value = getenv("DSP54_RF_PRECLOCK_DIRECT_COUNT");
    enabled = value && *value && atoi(value) != 0;
    cobba_rf_monitor_preclock_direct_configure(monitor, enabled, 1);
    if (!enabled)
        return 0;
    g_preclock_direct_report_enabled = 1;
    if (!g_preclock_direct_report_registered) {
        if (atexit(rf_monitor_preclock_direct_report) == 0) {
            g_preclock_direct_report_registered = 1;
        } else {
            fprintf(stderr,
                    "[rf] PRECLOCK_DIRECT_COUNT enabled=1 "
                    "hits=unavailable report=atexit-registration-failed\n");
        }
    }
    return 1;
}

void cobba_rf_monitor_snapshot(const CobbaRfMonitor *monitor,
                               CobbaRfMonitorSnapshot *snapshot)
{
    uint64_t pending;

    if (!snapshot)
        return;
    memset(snapshot, 0, sizeof *snapshot);
    if (!monitor)
        return;
    pending = monitor->write_index - monitor->read_index;
    snapshot->received = monitor->received;
    snapshot->pending = pending;
    snapshot->oldest_sequence = pending
                              ? monitor->ring[monitor->read_index &
                                  (COBBA_RF_MONITOR_RING_CAPACITY - 1u)].sequence
                              : 0u;
    snapshot->next_sequence = monitor->next_sequence;
    snapshot->ring_dropped = monitor->ring_dropped;
    snapshot->source_gaps = monitor->source_gaps;
    snapshot->source_edge_collapsed = monitor->source_edge_collapsed;
    snapshot->fifo_dropped = monitor->fifo_dropped;
    snapshot->underruns = monitor->underruns;
    snapshot->rx_closed = monitor->rx_closed;
    snapshot->zero_values = monitor->zero_values;
}

size_t cobba_rf_monitor_drain(CobbaRfMonitor *monitor,
                              CobbaRfSampleEvent *records,
                              size_t capacity,
                              CobbaRfMonitorSnapshot *snapshot)
{
    uint64_t pending;
    size_t count;
    size_t i;

    if (!monitor || !records || capacity == 0u) {
        if (snapshot)
            cobba_rf_monitor_snapshot(monitor, snapshot);
        return 0u;
    }
    pending = monitor->write_index - monitor->read_index;
    count = pending < (uint64_t)capacity ? (size_t)pending : capacity;
    for (i = 0; i < count; ++i) {
        unsigned index = (unsigned)((monitor->read_index + i) &
                                    (COBBA_RF_MONITOR_RING_CAPACITY - 1u));
        records[i] = monitor->ring[index];
    }
    monitor->read_index += count;
    if (snapshot)
        cobba_rf_monitor_snapshot(monitor, snapshot);
    return count;
}

void cobba_rf_monitor_tx_iq_clear(CobbaRfMonitor *monitor)
{
    if (!monitor)
        return;
    monitor->tx_iq_read_index = 0u;
    monitor->tx_iq_write_index = 0u;
    monitor->tx_iq_next_sequence = 0u;
    monitor->tx_iq_received = 0u;
    monitor->tx_iq_ring_dropped = 0u;
    monitor->tx_iq_active_samples = 0u;
    monitor->tx_iq_guard_samples = 0u;
}

int cobba_rf_monitor_set_tx_iq_enabled(CobbaRfMonitor *monitor,
                                       int enabled)
{
    uint8_t next;

    if (!monitor)
        return 0;
    next = enabled != 0;
    if (!next) {
        if (monitor->tx_iq_observer_attached)
            return 0;
        monitor->tx_iq_enabled = 0u;
        monitor->tx_iq_observer.context = monitor;
        monitor->tx_iq_observer.observe = NULL;
        /* Keep the last visible counters until clear or a later enable, but
         * discard pending storage and detach the producer tap. */
        monitor->tx_iq_read_index = 0u;
        monitor->tx_iq_write_index = 0u;
        free(monitor->tx_iq_ring);
        monitor->tx_iq_ring = NULL;
        return 1;
    }
    if (!monitor->tx_iq_ring) {
        monitor->tx_iq_ring = (CobbaRfTxIqEvent *)malloc(
            sizeof *monitor->tx_iq_ring *
            (size_t)COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY);
        if (!monitor->tx_iq_ring) {
            monitor->tx_iq_enabled = 0u;
            monitor->tx_iq_observer.context = monitor;
            monitor->tx_iq_observer.observe = NULL;
            return 0;
        }
    }
    if (!monitor->tx_iq_enabled)
        cobba_rf_monitor_tx_iq_clear(monitor);
    monitor->tx_iq_enabled = next;
    monitor->tx_iq_observer.context = monitor;
    monitor->tx_iq_observer.observe = rf_monitor_tx_iq_observe;
    return 1;
}

int cobba_rf_monitor_tx_iq_enabled(const CobbaRfMonitor *monitor)
{
    return monitor && monitor->tx_iq_enabled && monitor->tx_iq_ring;
}

GsmRadioTxIqObserver *cobba_rf_monitor_tx_iq_observer(
    CobbaRfMonitor *monitor)
{
    return monitor && monitor->tx_iq_enabled && monitor->tx_iq_ring
         ? &monitor->tx_iq_observer : NULL;
}

int cobba_rf_monitor_set_tx_iq_observer_attached(CobbaRfMonitor *monitor,
                                                  int attached)
{
    uint8_t next;

    if (!monitor)
        return 0;
    next = attached != 0;
    if (next && (!monitor->tx_iq_enabled || !monitor->tx_iq_ring ||
                 !monitor->tx_iq_observer.observe))
        return 0;
    monitor->tx_iq_observer_attached = next;
    return 1;
}

static void rf_monitor_tx_iq_record(
    CobbaRfMonitor *monitor, const GsmRadioTxIqBlock *block,
    uint64_t absolute_qs, const int16_t iq[2], int active)
{
    CobbaRfTxIqEvent event = {0};
    unsigned index;

    if (monitor->tx_iq_write_index - monitor->tx_iq_read_index >=
        (uint64_t)COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY) {
        ++monitor->tx_iq_read_index;
        ++monitor->tx_iq_ring_dropped;
    }
    if (++monitor->tx_iq_next_sequence == 0u)
        ++monitor->tx_iq_next_sequence;
    event.sequence = monitor->tx_iq_next_sequence;
    event.absolute_qs = absolute_qs;
    event.start_absolute_qs = block->start_absolute_qs;
    event.source_generation = block->source_generation;
    event.frame_fn = block->frame_fn;
    event.arfcn = block->arfcn;
    event.timeslot = block->timeslot;
    event.source = block->source;
    event.lane = block->lane;
    if (active) {
        event.i = iq[0];
        event.q = iq[1];
        event.status = COBBA_RF_TX_IQ_STATUS_ACTIVE;
        ++monitor->tx_iq_active_samples;
    } else {
        event.status = COBBA_RF_TX_IQ_STATUS_GUARD;
        ++monitor->tx_iq_guard_samples;
    }
    index = (unsigned)(monitor->tx_iq_write_index &
                       (COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY - 1u));
    monitor->tx_iq_ring[index] = event;
    ++monitor->tx_iq_write_index;
    ++monitor->tx_iq_received;
}

size_t cobba_rf_monitor_tx_iq_capture_wave(
    CobbaRfMonitor *monitor, const GsmRadioTxWave *wave,
    const GsmRadioTxIqBlock *block)
{
    uint64_t active_end_qs;
    uint64_t slot_end_qs;
    uint64_t sample_qs;
    size_t count = 0u;

    if (!monitor || !monitor->tx_iq_enabled || !monitor->tx_iq_ring ||
        !wave || !block ||
        block->source == 0u || block->active_qs == 0u ||
        block->active_qs > GSM_RADIO_TX_WAVE_SLOT_QS ||
        wave->start_absolute_qs != block->start_absolute_qs ||
        block->start_absolute_qs > UINT64_MAX -
                                   GSM_RADIO_TX_WAVE_SLOT_QS)
        return 0u;
    active_end_qs = block->start_absolute_qs + block->active_qs;
    slot_end_qs = block->start_absolute_qs + GSM_RADIO_TX_WAVE_SLOT_QS;
    sample_qs = block->start_absolute_qs +
                (block->start_absolute_qs & 1u);
    for (; sample_qs < slot_end_qs; sample_qs +=
                                     GSM_RADIO_TX_WAVE_SAMPLE_PERIOD_QS) {
        int16_t iq[2] = {0, 0};
        int active = sample_qs < active_end_qs;

        if (active && gsm_radio_tx_wave_sample_at(wave, sample_qs, iq) != 0)
            return count;
        rf_monitor_tx_iq_record(monitor, block, sample_qs, iq, active);
        ++count;
        if (sample_qs > UINT64_MAX -
                        GSM_RADIO_TX_WAVE_SAMPLE_PERIOD_QS)
            break;
    }
    return count;
}

void cobba_rf_monitor_tx_iq_snapshot(
    const CobbaRfMonitor *monitor,
    CobbaRfTxIqMonitorSnapshot *snapshot)
{
    uint64_t pending;

    if (!snapshot)
        return;
    memset(snapshot, 0, sizeof *snapshot);
    if (!monitor)
        return;
    snapshot->captured_samples = monitor->tx_iq_received;
    snapshot->next_sequence = monitor->tx_iq_next_sequence + 1u;
    snapshot->ring_dropped = monitor->tx_iq_ring_dropped;
    snapshot->active_samples = monitor->tx_iq_active_samples;
    snapshot->guard_samples = monitor->tx_iq_guard_samples;
    if (!monitor->tx_iq_enabled || !monitor->tx_iq_ring)
        return;
    pending = monitor->tx_iq_write_index - monitor->tx_iq_read_index;
    snapshot->pending = pending;
    snapshot->oldest_sequence = pending
        ? monitor->tx_iq_ring[monitor->tx_iq_read_index &
            (COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY - 1u)].sequence
        : 0u;
}

size_t cobba_rf_monitor_tx_iq_drain(
    CobbaRfMonitor *monitor, CobbaRfTxIqEvent *records, size_t capacity,
    CobbaRfTxIqMonitorSnapshot *snapshot)
{
    uint64_t pending;
    size_t count;
    size_t i;

    if (!monitor || !monitor->tx_iq_enabled || !monitor->tx_iq_ring ||
        !records || capacity == 0u) {
        if (snapshot)
            cobba_rf_monitor_tx_iq_snapshot(monitor, snapshot);
        return 0u;
    }
    pending = monitor->tx_iq_write_index - monitor->tx_iq_read_index;
    count = pending < (uint64_t)capacity ? (size_t)pending : capacity;
    for (i = 0u; i < count; ++i) {
        unsigned index = (unsigned)((monitor->tx_iq_read_index + i) &
            (COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY - 1u));
        records[i] = monitor->tx_iq_ring[index];
    }
    monitor->tx_iq_read_index += count;
    if (snapshot)
        cobba_rf_monitor_tx_iq_snapshot(monitor, snapshot);
    return count;
}
