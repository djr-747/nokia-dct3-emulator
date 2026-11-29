#include "dsp54_descriptor_oracle.h"
/* dsp54_bridge_tick: canonical tick orchestrator (Unit 11 item 2).
 * Extracted verbatim from the bridge body; owns the documented tick order
 * (cobba master cycle -> CTSI deadline/RX fill -> C54x slice -> TX-lane
 * service -> PCM output).  Diagnostics reached through the diag module;
 * GATELOG/SPLEAK step-seam lands with the facade pass. */
#include "dsp54_bridge_internal.h"
#include "dsp54_rf_edge_contract.h"
#include "dsp54_bridge_rf_edge.h"
#include "dsp/mdi/mdi_trace.h"
#include "harness/rf_trace.h"   /* TEMP-DIAG edge ports (MDI census) */
#include "mad2/cobba.h"
#include "hw/cobba/cobba_rf_fcch.h"
#include "hw/cobba/cobba_audio.h"
#include "gsm/radio/clocks.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/radio_acquisition.h"
#include "dsp/host/dsp54_rf_edge_trace.h"
#include "gsm/l1/gsm_dl.h"
#include "dct3_dsp54.h"
#include "calypso_c54x.h"
#include "hw/arm/calypso/calypso_debug.h"
#include "dsp54_bridge_hpi.h"
#include "dsp54_bridge_diag.h"
#include "harness/diagnostics/dsp54_sync_probe.h"
#include "harness/diagnostics/dsp54_rf_signal_join.h"
#include "dsp54_rf_signal_join_bridge.h"
#include "dsp54_bridge_tx_monitor.h"
#include "dsp54_rf_monitor_bridge.h"
#include <stdlib.h>
#include <stdio.h>
#include <limits.h>
#include <string.h>


Dsp54BridgeCtx *dsp54_bridge_active_ctx(void);
#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_tick_pa09_private.h"

#if defined(DSP54_TEST_HOOKS)
unsigned g_test_fifo_counter_fault;
#if defined(DSP54_TEST_HOOKS)
uint64_t g_test_confirmed_edge_qs;
uint64_t g_test_hidden_feed_count;
int g_test_confirmed_edge_pending;
int g_test_hidden_feed_failure;
int g_test_fifo_source_gap;
int16_t g_test_sch_window[DSP54_PA09_ACQUISITION_WINDOW_WORDS];
unsigned g_test_sch_window_offset;
int g_test_sch_window_active;

void dsp54_bridge_pa09_test_load_sch_window(const int16_t *window,
                                            unsigned count)
{
    if (!window || count != DSP54_PA09_ACQUISITION_WINDOW_WORDS) {
        g_test_sch_window_active = 0;
        g_test_sch_window_offset = 0u;
        return;
    }
    memcpy(g_test_sch_window, window, sizeof g_test_sch_window);
    g_test_sch_window_offset = 0u;
    g_test_sch_window_active = 1;
}

void dsp54_bridge_pa09_test_clear_sch_window(void)
{
    g_test_sch_window_active = 0;
    g_test_sch_window_offset = 0u;
}

void dsp54_bridge_pa09_test_confirm_edge_on_next_hidden_feed(uint64_t edge_qs)
{
    g_test_confirmed_edge_qs = edge_qs;
    g_test_confirmed_edge_pending = 1;
}

uint64_t dsp54_bridge_pa09_test_hidden_feed_count(void)
{
    return g_test_hidden_feed_count;
}

void dsp54_bridge_pa09_test_fail_next_hidden_feed(void)
{
    g_test_hidden_feed_failure = 1;
}

void dsp54_bridge_test_rf_fifo_source_gap(void)
{
    g_test_fifo_source_gap = 1;
}

void pa09_test_publish_confirmed_edge(
    CobbaRadioAcquisition *acquisition, CobbaRfOwner *owner)
{
    CobbaRadioFcchSignal *signal;
    if (!g_test_confirmed_edge_pending || !acquisition || !owner ||
        !owner->radio)
        return;
    signal = &acquisition->fcch_signal;
    if (g_test_confirmed_edge_qs == UINT64_MAX &&
        signal->last_sample_qs >= DSP54_PA09_PRODUCER_CADENCE_QS - 1u)
        g_test_confirmed_edge_qs = signal->last_sample_qs -
            (DSP54_PA09_PRODUCER_CADENCE_QS - 1u);
    signal->anchor_qs = g_test_confirmed_edge_qs;
    signal->lattice_period_qs = acquisition->rpf > 0
        ? (uint64_t)(unsigned)acquisition->rpf : 50000u;
    signal->anchor_confidence = 32u;
    signal->anchor_arfcn = cobba_rf_receiver_channel(owner);
    signal->anchor_capture_epoch = owner->radio->capture_epoch;
    signal->anchor_owner_epoch = signal->owner_epoch;
    signal->anchor_counter_epoch = signal->counter_epoch;
    signal->anchor_stream_epoch = cobba_rf_fcch_stream_epoch(acquisition);
    signal->anchor_source = COBBA_RF_SAMPLE_SOURCE_FIFO;
    signal->anchor_valid = 1u;
    g_test_confirmed_edge_pending = 0;
}
#endif
void dsp54_bridge_test_rf_fifo_counter_fault(unsigned counter)
{
    g_test_fifo_counter_fault = counter <= 2u ? counter : 0u;
}
#endif

void dsp54_bridge_tx_iq_observer_bind(
    struct Dsp54BridgeCtx *bridge,
    const struct GsmRadioTxIqObserver *observer)
{
    if (bridge)
        bridge->rach_service.tx_iq_observer = observer;
}

/* Export one validated handset-local hardware clock to the neutral COBBA
 * lane scheduler.  The provider is selected from the actual programmed RF
 * counter or anchored CTSI state; BTS time, image identity, freeframe probes,
 * and rephase knobs are intentionally outside this contract. */
static enum Dsp54TxTimingProvider c54x_native_tx_provider(
    const Dsp54BridgeCtx *bridge, Dsp54MachineStamp now)
{
    const Dsp54RfCounter *rf;
    const Dsp54CounterBlock *ctsi;
    int rf_ready, ctsi_ready;
    uint64_t rf_anchor;

    if (!bridge)
        return DSP54_TX_TIMING_PROVIDER_NONE;
    rf = &bridge->rf_frame_counter.counter;
    ctsi = &bridge->counter;
    rf_ready = rf->configured && rf->valid && rf->epoch_generation != 0u &&
               rf->top == 4999u;
    ctsi_ready = ctsi->valid && ctsi->frame_anchored &&
                 ctsi->period == GSM_QS_PER_FRAME;
    if (rf_ready && now.mono_cycles / GSM_QS_PER_MCU_CYCLE <
                    rf->anchor_tick)
        rf_ready = 0;
    if (ctsi_ready && now.mono_cycles < ctsi->tick_cycle)
        ctsi_ready = 0;
    if (!rf_ready)
        return ctsi_ready ? DSP54_TX_TIMING_PROVIDER_CTSI_COUNTER
                          : DSP54_TX_TIMING_PROVIDER_NONE;
    if (!ctsi_ready)
        return DSP54_TX_TIMING_PROVIDER_RF_COUNTER;
    if (rf->anchor_tick > UINT64_MAX / GSM_QS_PER_MCU_CYCLE)
        return DSP54_TX_TIMING_PROVIDER_CTSI_COUNTER;
    rf_anchor = rf->anchor_tick * GSM_QS_PER_MCU_CYCLE;
    if (rf_anchor > ctsi->tick_cycle)
        return DSP54_TX_TIMING_PROVIDER_RF_COUNTER;
    if (rf_anchor < ctsi->tick_cycle)
        return DSP54_TX_TIMING_PROVIDER_CTSI_COUNTER;
    return DSP54_TX_TIMING_PROVIDER_NONE;
}

static void c54x_sync_rf_anchor_epoch(Dsp54BridgeCtx *bridge)
{
    uint32_t rf_epoch;

    if (!bridge)
        return;
    rf_epoch = bridge->rf_frame_counter.counter.epoch_generation;
    if (!rf_epoch)
        return;
    if (!bridge->epoch.rf_anchor_epoch_seen) {
        bridge->epoch.rf_anchor_epoch_seen = rf_epoch;
        if (!bridge->epoch.unified_anchor_generation)
            bridge->epoch.unified_anchor_generation = 1u;
        return;
    }
    if (bridge->epoch.rf_anchor_epoch_seen == rf_epoch)
        return;
    bridge->epoch.rf_anchor_epoch_seen = rf_epoch;
    if (bridge->epoch.unified_anchor_generation == UINT64_MAX)
        bridge->epoch.unified_anchor_generation = 1u;
    else if (!bridge->epoch.unified_anchor_generation)
        bridge->epoch.unified_anchor_generation = 1u;
    else
        ++bridge->epoch.unified_anchor_generation;
}

static int c54x_ctsi_tx_counter_advance(Dsp54BridgeCtx *bridge,
                                        Dsp54MachineStamp now)
{
    Dsp54CounterBlock *counter;
    uint64_t scale, ticks;

    if (!bridge)
        return 0;
    counter = &bridge->counter;
    if (!counter->valid || !counter->period ||
        bridge->slottimer_scale <= 0 || now.mono_cycles < counter->tick_cycle)
        return 0;
    scale = (uint64_t)bridge->slottimer_scale;
    const uint64_t elapsed = now.mono_cycles - counter->tick_cycle;
    if (elapsed < scale)
        return 1;
    ticks = elapsed / scale;
    counter->tick_cycle += ticks * scale;
    if (!counter->shadow_valid) {
        counter->count = (uint32_t)((counter->count + ticks) %
                                    counter->period);
        return 1;
    }
    while (ticks) {
        uint64_t to_edge = counter->period - counter->count;
        if (ticks < to_edge) {
            counter->count += (uint32_t)ticks;
            break;
        }
        ticks -= to_edge;
        counter->count = 0u;
        if (counter->shadow_edges)
            --counter->shadow_edges;
        if (!counter->shadow_edges) {
            counter->period = counter->shadow_period;
            counter->shadow_period = 0u;
            counter->shadow_valid = 0;
        }
    }
    return 1;
}

static int c54x_native_tx_timing_observe(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
    CobbaRfTxTiming *out, Dsp54TxTimingSnapshot *snapshot)
{
    enum Dsp54TxTimingProvider provider;
    uint64_t scale;

    if (snapshot) {
        memset(snapshot, 0, sizeof *snapshot);
        snapshot->service_now = now.mono_cycles;
        snapshot->scale = bridge && bridge->slottimer_scale > 0
                        ? (uint64_t)bridge->slottimer_scale : 0u;
        if (bridge) {
            const Dsp54RfCounter *rf_counter =
                &bridge->rf_frame_counter.counter;
            snapshot->counter_top = bridge->rf_frame_counter.counter.top;
            snapshot->counter_loaded_count =
                bridge->rf_frame_counter.counter.loaded_count;
            snapshot->counter_valid = rf_counter->valid ? 1u : 0u;
            snapshot->counter_anchored = rf_counter->valid ? 1u : 0u;
            snapshot->counter_period = (uint32_t)rf_counter->top + 1u;
            if (rf_counter->anchor_tick <=
                UINT64_MAX / (uint64_t)GSM_QS_PER_MCU_CYCLE)
                snapshot->counter_tick = rf_counter->anchor_tick *
                    (uint64_t)GSM_QS_PER_MCU_CYCLE;
            snapshot->compare_value = bridge->rf_frame_counter.compare;
            snapshot->compare_valid = bridge->rf_frame_counter.compare_valid;
            snapshot->compare_armed = bridge->rf_frame_counter.compare_armed;
        }
    }

    if (!out) {
        if (snapshot)
            snapshot->gate = DSP54_TX_TIMING_NO_OUTPUT;
        return 0;
    }
    if (!bridge) {
        if (snapshot)
            snapshot->gate = DSP54_TX_TIMING_COUNTER_INVALID;
        return 0;
    }
    /* SCH-seeded TX frame epoch (oracle path, passing 2026-09-01): the
     * local SCH compare rides a dedicated 5000-qs lattice whose phase is
     * the capture-derived sub-frame position, honest by construction.  The
     * bias-accumulated CTSI counter grid below sits 267 qs off that
     * lattice at TCH time, so prefer the epoch whenever its seed is live
     * and fall back to the counter grid only when the seed is stale. */
    if (g_hot_env.ctsi_freeframe && bridge->tx_frame_epoch_valid) {
        uint64_t epoch_scale = bridge->slottimer_scale > 0
                             ? (uint64_t)bridge->slottimer_scale : 0u;
        uint64_t frame_period = ctsi_free_frame_period_cycles();

        if (epoch_scale && frame_period &&
            ctsi_tx_frame_epoch_advance(now) &&
            bridge->tx_frame_epoch_next &&
            bridge->tx_frame_epoch_phase_qs < 5000u) {
            memset(out, 0, sizeof *out);
            out->now_cycle = now.mono_cycles;
            out->frame_next = bridge->tx_frame_epoch_next;
            out->frame_period_cycles = frame_period;
            out->timing_generation = bridge->tx_frame_epoch_generation
                                   ? bridge->tx_frame_epoch_generation : 1u;
            out->anchor_generation = g_ctsi_trace_epoch_generation
                                   ? g_ctsi_trace_epoch_generation : 1u;
            out->cycles_per_qs = (uint32_t)epoch_scale;
            out->frame_phase_qs = bridge->tx_frame_epoch_phase_qs;
            out->unified_valid = 1;
            out->phase_valid = 1;
            if (snapshot) {
                snapshot->provider = DSP54_TX_TIMING_PROVIDER_TX_EPOCH;
                snapshot->gate = DSP54_TX_TIMING_OK;
            }
            return 1;
        }
    }
    if (bridge->slottimer_scale > 0 &&
        bridge->rf_frame_counter.epoch_scale != (uint32_t)bridge->slottimer_scale)
        dsp54_bridge_rf_counter_note_scale(
            &bridge->rf_frame_counter,
            (uint32_t)bridge->slottimer_scale);
    provider = c54x_native_tx_provider(bridge, now);
    if (provider == DSP54_TX_TIMING_PROVIDER_RF_COUNTER)
        c54x_sync_rf_anchor_epoch(bridge);
    if (snapshot)
        snapshot->provider = provider;
    if (provider == DSP54_TX_TIMING_PROVIDER_NONE) {
        if (snapshot)
            snapshot->gate = (bridge->rf_frame_counter.counter.configured &&
                              bridge->rf_frame_counter.counter.valid &&
                              bridge->counter.valid &&
                              bridge->counter.frame_anchored)
                           ? DSP54_TX_TIMING_PROVIDER_AMBIGUOUS
                           : DSP54_TX_TIMING_COUNTER_INVALID;
        return 0;
    }
    scale = provider == DSP54_TX_TIMING_PROVIDER_RF_COUNTER
          ? (uint64_t)GSM_QS_PER_MCU_CYCLE
          : (bridge->slottimer_scale > 0
             ? (uint64_t)bridge->slottimer_scale : 0u);
    if (!scale || scale > UINT32_MAX) {
        if (snapshot)
            snapshot->gate = DSP54_TX_TIMING_SCALE_INVALID;
        return 0;
    }
    if (snapshot)
        snapshot->scale = scale;
    memset(out, 0, sizeof *out);
    out->now_cycle = now.mono_cycles;
    out->cycles_per_qs = (uint32_t)scale;
    out->frame_phase_qs = 0u;
    out->unified_valid = 1;
    out->phase_valid = 1;
    if (provider == DSP54_TX_TIMING_PROVIDER_RF_COUNTER) {
        uint64_t now_qs = now.mono_cycles / GSM_QS_PER_MCU_CYCLE;
        uint64_t wrap_qs = 0u;
        uint64_t compare_qs = 0u;
        uint16_t count = 0u;
        /* Provider selection proved configured, loaded and at or past
         * the anchor. Live lane scheduling uses only the equality
         * deadlines, so only the snapshot needs this instantaneous count. */
        Dsp54RfCounterStatus status = snapshot ? dsp54_rf_counter_read(
            &bridge->rf_frame_counter.counter, now_qs, &count)
            : DSP54_RF_COUNTER_OK;
        /* A3: reuse the cached wrap/compare deadlines while the full
         * counter-state key matches and both remain strictly future
         * (the absolute next-equality ticks are pure functions of
         * that state). Any programming, generation, anchor, or
         * expiry change recomputes below. */
        {
            Dsp54BridgeRfCounter *fc = &bridge->rf_frame_counter;
            int cache_hit = fc->cache_valid &&
                status == DSP54_RF_COUNTER_OK &&
                fc->cache_timing_generation == fc->timing_generation &&
                fc->cache_epoch_generation ==
                    fc->counter.epoch_generation &&
                fc->cache_anchor_tick == fc->counter.anchor_tick &&
                fc->cache_top == fc->counter.top &&
                fc->cache_loaded_count == fc->counter.loaded_count &&
                fc->cache_compare == fc->compare &&
                fc->cache_compare_valid == fc->compare_valid &&
                fc->cache_compare_armed == fc->compare_armed &&
                now_qs < fc->cache_wrap_qs &&
                now_qs < fc->cache_compare_qs;
            if (cache_hit) {
                wrap_qs = fc->cache_wrap_qs;
                compare_qs = fc->cache_compare_qs;
            } else if (!fc->compare_valid || !fc->compare_armed ||
                status != DSP54_RF_COUNTER_OK ||
                dsp54_rf_counter_next_equality_tick(
                    &fc->counter, now_qs, 0u,
                    DSP54_RF_COUNTER_STRICTLY_FUTURE, &wrap_qs) !=
                    DSP54_RF_COUNTER_OK ||
                dsp54_rf_counter_next_equality_tick(
                    &fc->counter, now_qs, fc->compare,
                    DSP54_RF_COUNTER_STRICTLY_FUTURE, &compare_qs) !=
                    DSP54_RF_COUNTER_OK || wrap_qs > UINT64_MAX / scale ||
                compare_qs > UINT64_MAX / scale) {
                if (snapshot)
                    snapshot->gate = DSP54_TX_TIMING_COUNTER_INVALID;
                return 0;
            } else {
                fc->cache_wrap_qs = wrap_qs;
                fc->cache_compare_qs = compare_qs;
                fc->cache_timing_generation = fc->timing_generation;
                fc->cache_epoch_generation =
                    fc->counter.epoch_generation;
                fc->cache_anchor_tick = fc->counter.anchor_tick;
                fc->cache_top = fc->counter.top;
                fc->cache_loaded_count = fc->counter.loaded_count;
                fc->cache_compare = fc->compare;
                fc->cache_compare_valid = fc->compare_valid;
                fc->cache_compare_armed = fc->compare_armed;
                fc->cache_valid = 1u;
            }
        }
        out->frame_wrap_cycle = wrap_qs * scale;
        out->compare_edge_cycle = compare_qs * scale;
        out->frame_next = out->compare_edge_cycle;
        out->frame_period_cycles =
            ((uint64_t)bridge->rf_frame_counter.counter.top + 1u) * scale;
        out->compare_value = bridge->rf_frame_counter.compare;
        out->compare_valid = bridge->rf_frame_counter.compare_valid;
        out->compare_armed = bridge->rf_frame_counter.compare_armed;
        out->timing_generation = bridge->rf_frame_counter.timing_generation
                               ? bridge->rf_frame_counter.timing_generation : 1u;
        out->anchor_generation = bridge->epoch.unified_anchor_generation
                               ? bridge->epoch.unified_anchor_generation : 1u;
        if (snapshot) {
            snapshot->trace_generation = out->anchor_generation;
            snapshot->counter_block = 0u;
            snapshot->counter_valid = 1u;
            snapshot->counter_anchored = 1u;
            snapshot->counter_count = count;
            snapshot->counter_period =
                (uint32_t)bridge->rf_frame_counter.counter.top + 1u;
            snapshot->counter_top = bridge->rf_frame_counter.counter.top;
            snapshot->counter_loaded_count =
                bridge->rf_frame_counter.counter.loaded_count;
            snapshot->counter_tick =
                bridge->rf_frame_counter.counter.anchor_tick *
                GSM_QS_PER_MCU_CYCLE;
            snapshot->frame_wrap_cycle = out->frame_wrap_cycle;
            snapshot->compare_edge_cycle = out->compare_edge_cycle;
            snapshot->compare_value = bridge->rf_frame_counter.compare;
            snapshot->compare_valid =
                bridge->rf_frame_counter.compare_valid;
            snapshot->compare_armed =
                bridge->rf_frame_counter.compare_armed;
        }
    } else {
        if (!c54x_ctsi_tx_counter_advance(bridge, now) ||
            !bridge->counter.period) {
            if (snapshot)
                snapshot->gate = DSP54_TX_TIMING_COUNTER_INVALID;
            return 0;
        }
        {
            uint64_t remaining_qs = bridge->counter.count
                                  ? bridge->counter.period -
                                    bridge->counter.count
                                  : bridge->counter.period;
            if (remaining_qs > UINT64_MAX / scale ||
                bridge->counter.tick_cycle > UINT64_MAX -
                    remaining_qs * scale) {
                if (snapshot)
                    snapshot->gate = DSP54_TX_TIMING_COUNTER_INVALID;
                return 0;
            }
            out->frame_next = bridge->counter.tick_cycle +
                              remaining_qs * scale;
            out->frame_period_cycles =
                (uint64_t)bridge->counter.period * scale;
        }
        out->timing_generation = bridge->counter.generation
                               ? bridge->counter.generation : 1u;
        /* Counter generation advances on ordinary P0E frame programming.
         * That is a schedule-generation detail, not a handset-local phase
         * change.  Anchor identity is bumped only by CTSI sync/reset or a
         * changed-period reprogram, so queued ordinary P39 lanes survive the
         * intervening frame rolls. */
        out->anchor_generation = bridge->epoch.unified_anchor_generation
                               ? bridge->epoch.unified_anchor_generation : 1u;
        if (snapshot) {
            snapshot->trace_generation = out->anchor_generation;
            snapshot->counter_block = 1u;
            snapshot->counter_valid = 1u;
            snapshot->counter_anchored = 1u;
            snapshot->counter_count = bridge->counter.count;
            snapshot->counter_period = bridge->counter.period;
            snapshot->counter_top = bridge->counter.period
                                  ? bridge->counter.period - 1u : 0u;
            snapshot->counter_loaded_count = bridge->counter.count;
            snapshot->counter_tick = bridge->counter.tick_cycle;
            snapshot->frame_wrap_cycle = out->frame_next;
        }
    }
    if (!out->frame_next || !out->frame_period_cycles) {
        if (snapshot)
            snapshot->gate = DSP54_TX_TIMING_DEADLINE_ZERO;
        return 0;
    }
    if (snapshot)
        snapshot->gate = DSP54_TX_TIMING_OK;
    return 1;
}

static int c54x_native_tx_timing(Dsp54BridgeCtx *bridge,
                                 Dsp54MachineStamp now,
                                 CobbaRfTxTiming *out)
{
    return c54x_native_tx_timing_observe(bridge, now, out, NULL);
}

// Platform pump. Always run the legacy handshake work; in co-sim, advance the
// real DSP by the independently clocked budget accumulated since the last pump.
/* Runtime-only sample; deliberately outside Dsp54BridgeCtx because the v19
 * backend snapshot serializes that context byte-for-byte. */
static MdiCursorSnapshot g_ring_snapshot;
static Dsp54BridgeCtx *g_ring_snapshot_ctx;
static Dsp54 *g_ring_snapshot_dsp;
static uint64_t g_ring_snapshot_host;
static int g_ring_snapshot_valid;

void dsp54_ring_snapshot_invalidate(void)
{
    memset(&g_ring_snapshot, 0, sizeof g_ring_snapshot);
    g_ring_snapshot_ctx = NULL;
    g_ring_snapshot_dsp = NULL;
    g_ring_snapshot_host = 0u;
    g_ring_snapshot_valid = 0;
}

const MdiCursorSnapshot *dsp54_ring_snapshot_current(void)
{
    if (!g_ring_snapshot_valid || !g_ring_snapshot_ctx ||
        g_ring_snapshot_ctx != g_bc || g_ring_snapshot_dsp != g_dsp ||
        !g_dsp_run || g_ring_snapshot_host != g_host_cycle)
        return NULL;
    return &g_ring_snapshot;
}

/* Acquire the four shared HPI ring cursors once after a DSP slice.  Several
 * independent consumers need these values, but issuing their own reads made
 * one host tick perform the same cursor transaction repeatedly.  Keep the
 * MCU-shadow and DSP-live views separate: this sample is sourced only from
 * the C54x API RAM and is handed to the native D2M observer explicitly. */
/* 9A-13: non-static for the composition-edge hub helper (which owns the
 * mutable machine link); the Dct3Machine* param is 9B owner-method work. */
int c54x_ring_snapshot_sample(Dct3Machine *mach, int full_required)
{
    MdiCursorSnapshot next;
    if (!mach || !g_dsp || !g_dsp_run || !g_bc)
        return 0;
    /* Automatic collection can omit an unused full sample. Explicit callers
     * pass full_required=1. Never retain a mid-slice or supplied old sample. */
    if (!full_required && !native_d2m_observer_poll_enabled(mach)) {
        g_ring_snapshot_valid = 0;
        native_d2m_observer_invalidate_snapshot(mach);
        return 0;
    }
    if (g_ring_snapshot_ctx != g_bc || g_ring_snapshot_dsp != g_dsp ||
        g_ring_snapshot_host > g_host_cycle) {
        memset(&g_ring_snapshot, 0, sizeof g_ring_snapshot);
        g_ring_snapshot_ctx = g_bc;
        g_ring_snapshot_dsp = g_dsp;
        g_ring_snapshot_valid = 0;
    }
    memset(&next, 0, sizeof next);
    if (!dsp54_hpi_shared_read(g_dsp, 0x0852u, &next.snd_tail) ||
        !dsp54_hpi_shared_read(g_dsp, 0x0853u, &next.snd_head) ||
        !dsp54_hpi_shared_read(g_dsp, 0x08E4u, &next.rcv_tail) ||
        !dsp54_hpi_shared_read(g_dsp, 0x08E5u, &next.rcv_head)) {
        g_ring_snapshot_valid = 0;
        return 0;
    }
    next.valid = 1u;
    g_ring_snapshot = next;
    g_ring_snapshot_host = g_host_cycle;
    g_ring_snapshot_valid = 1;
    native_d2m_observer_supply_snapshot(mach, &next);
    return 1;
}

/* Keep host PCM signed-16 and quantize only at the physical serial ADC
 * boundary. A firmware LD shift alone does not determine the wire width. */
static uint16_t c54x_codec_adc_word(int16_t sample)
{
    return cobba_audio_adc_word(sample);
}

uint16_t mad2_dsp_c54x_test_codec_adc_word(int16_t sample)
{
    return c54x_codec_adc_word(sample);
}

/* One fired codec frame always completes a McBSP0 RX transfer.  The physical
 * COBBA shifts an ADC conversion into BDRR0 every serial frame whether or not
 * a host PCM source feeds the microphone path; with no source the conversion
 * is of a silent line, i.e. the zero code — the same idle word the ADC
 * presents for a zero sample.  The transfer must still complete: skipping it
 * would freeze a live peripheral register at stale residue. */
static uint16_t c54x_codec_frame_rx_word(int have_pcm, int16_t pcm_input)
{
    return c54x_codec_adc_word(have_pcm ? pcm_input : 0);
}

uint16_t mad2_dsp_c54x_test_codec_frame_rx_word(int have_pcm, int16_t sample)
{
    return c54x_codec_frame_rx_word(have_pcm, sample);
}

/* Codec re-arm edge. The free-running codec grid is anchored at rtc=0
 * (power-on); enabling the receiver catches the next grid edge. */
static uint64_t c54x_cobba_arm_next(uint64_t rtc_now, uint64_t period)
{
    return ctsi_frame_roll_strict(0u, rtc_now, period);
}

uint64_t mad2_dsp_c54x_test_cobba_arm_next(uint64_t rtc_now, uint64_t period)
{
    return c54x_cobba_arm_next(rtc_now, period);
}

int mad2_dsp_c54x_test_native_tx_timing(Dsp54BridgeCtx *bridge,
                                       uint64_t mono_cycles,
                                       uint64_t dsp_steps,
                                       CobbaRfTxTiming *out)
{
    Dsp54MachineStamp now;

    now.mono_cycles = mono_cycles;
    now.dsp_steps = dsp_steps;
    return c54x_native_tx_timing(bridge, now, out);
}

/* ATD1: next service-due bound from validated TX deadlines and any
 * pending PA09 compare (all in grant-stamp mono cycles). */
static uint64_t dsp54_bridge_compute_next_due(Dsp54BridgeCtx *bridge,
                                              const CobbaRfTxTiming *tx,
                                              int master_bts_on,
                                              uint64_t master_clock_qs)
{
    uint64_t due = tx->frame_wrap_cycle;
    if (tx->compare_valid && tx->compare_edge_cycle < due)
        due = tx->compare_edge_cycle;
    if (bridge->pa09_compare.pending &&
        bridge->pa09_compare.deadline_rtc_mono < due)
        due = bridge->pa09_compare.deadline_rtc_mono;
    /* ATD3g: publish the remaining instrumented services' deadlines
     * into the same conservative bound (publication only; no service
     * is skipped on this bound — ATD2 proved block skipping unsafe).
     * Slottimer follows the provider selection its service uses. */
    if (bridge->timed_output.pending && bridge->timed_output.deadline_valid &&
        bridge->timed_output.deadline_rtc_mono < due)
        due = bridge->timed_output.deadline_rtc_mono;
    if (dsp54_bridge_rf_counter_selected(
            bridge->selected_image_protocol,
            bridge->selected_image_protocol_valid)) {
        if (bridge->rf_frame_counter.compare_armed &&
            bridge->slottimer_deadline &&
            bridge->slottimer_deadline < due)
            due = bridge->slottimer_deadline;
    } else if (dsp54_bridge_rf_counter_legacy_selected(
                   bridge->selected_image_protocol,
                   bridge->selected_image_protocol_valid)) {
        if (g_slottimer_deadline && g_slottimer_deadline < due)
            due = g_slottimer_deadline;
    }
    /* Master timeline work fires on the next quarter-symbol boundary;
     * the caller supplies the tick-scope owner's BTS clock scalars so
     * this helper adds no new radio-aggregate reach. */
    if (master_bts_on && master_clock_qs < UINT64_MAX / 12u) {
        uint64_t next_qs_cycle = (master_clock_qs + 1u) * 12u;
        if (next_qs_cycle < due)
            due = next_qs_cycle;
    }
    return due;
}

uint64_t mad2_dsp_c54x_test_next_due_mono(Dsp54BridgeCtx *bridge,
                                          uint64_t mono_cycles,
                                          uint64_t dsp_steps)
{
    CobbaRfTxTiming tx;
    Dsp54MachineStamp now;

    if (!bridge)
        return 0;
    now.mono_cycles = mono_cycles;
    now.dsp_steps = dsp_steps;
    if (!c54x_native_tx_timing(bridge, now, &tx))
        return 0;
    return dsp54_bridge_compute_next_due(bridge, &tx, 0, 0u);
}

/* Default-off, bounded admission diagnostic.  It is deliberately initialized
 * once, outside the post-slice branch, so the hot path never reparses the
 * environment.  This observer only reports the existing edge/request state;
 * it does not alter the edge detector or RF contract. */

void dsp54_bridge_descriptor_oracle_service(Dsp54BridgeCtx *bridge,
    Dsp54MachineStamp now, CobbaRfOwner *owner, uint64_t cycles_per_qs)
{
    if (bridge && bridge == dsp54_bridge_active_ctx() &&
        dsp54_descriptor_oracle_tick(bridge, bridge->dsp, owner,
                                               now.mono_cycles, cycles_per_qs))
        ctsi_int0_deliver(now, "descriptor-oracle-UNFAITHFULL", 1u);
}

/* McBSP hold on the long CTSI frame terminal (MT-P1/MT-SMS vs 3210 dual,
 * settled 2026-10-08). The vec16 long tick and the vec20 McBSP0 codec frame
 * share the 33B4 FIR engine with no ownership check, so a long tick with RX
 * closed while a codec transfer is in flight (SPC0 RRST) re-enters the
 * tone-armed FIR and marches its cursor into the stack (3210 wedge). With
 * the serial idle the same tick is L1 timekeeping the fw scheduler is
 * calibrated on (withholding it drifts RX phase 656 qs by 60M steps and
 * starves LAPDm establishment). Hold only that conjunction: long period,
 * RX closed, serial RX enabled. Short terminals and RX-open ticks never
 * hold here. Pure predicate (all inputs are values); the caller supplies
 * serial_rx from dsp54_serial_rx_enabled. */
int ctsi_frame_serial_hold(uint64_t period, int rx_enabled,
                           uint64_t cycles_per_qs, int serial_rx)
{
    if (!period || !cycles_per_qs)
        return 0;
    return !rx_enabled && period > 32u * cycles_per_qs && serial_rx;
}

/* HPI ring-byte reader for the shared MDI tracer (fixed MdiPeekFn contract;
 * ignores the Mad2* arg; ring bytes live in DSP API RAM behind the HPI
 * window, not in MCU RAM. Recovered from the merge that deleted the whole
 * DSP-side observer path; the hub poll below re-attaches it.) */
uint8_t c54x_mdi_peek(const struct Mad2 *m, void *ctx, uint32_t mcu_addr) {
    (void)m;
    uint16_t w = dsp54_hpi_read((Dsp54 *)ctx, mcu_addr & ~1u);
    return (mcu_addr & 1u) ? (uint8_t)(w & 0xFFu) : (uint8_t)(w >> 8);
}

/* ATD3e: exact call-site due test for dsp54_bridge_slottimer_service.
 * Replicates BOTH provider branches' full entry conditions: the RF
 * counter branch (ROM6) and the legacy branch keyed on
 * g_slottimer_deadline (ROM4), selected the same way the service
 * selects them. ATD3c gated only the RF condition for every model
 * and starved the legacy branch. */
static int dsp54_bridge_slottimer_due(Dsp54BridgeCtx *bridge,
                                      Dsp54MachineStamp now)
{
    slottimer_lazy();
    if (dsp54_bridge_rf_counter_selected(
            bridge ? bridge->selected_image_protocol : 0u,
            bridge ? bridge->selected_image_protocol_valid : 0u))
        return g_slottimer && g_dsp_run && bridge &&
               bridge->rf_frame_counter.compare_armed &&
               now.mono_cycles >= bridge->slottimer_deadline;
    if (dsp54_bridge_rf_counter_legacy_selected(
            bridge ? bridge->selected_image_protocol : 0u,
            bridge ? bridge->selected_image_protocol_valid : 0u))
        return g_slottimer && g_dsp_run && g_slottimer_deadline &&
               now.mono_cycles >= g_slottimer_deadline;
    return 0;
}

void c54x_tick(void *ctx, const DspTickServices *svc) {
    int dsp_slice_completed = 0;
    /* Hot (ctx, svc) entry. The 9A-4 recovery hoist is gone: narrow
     * memory arrives as svc->mem, clocks as svc->clock, and the RF
     * aggregate as svc->radio.rf (whole aggregate, 9A-7 precedent), and
     * m->dsp_backend IS ctx. Gap families with no services port (PCM
     * source/sink, CCONT reg 0x06, irq/fiq pending, lazy-init, mailbox,
     * radio, ring, MDI) go through narrow hub-side helpers. */
    DspMem mem = svc->mem;
    DspClock clk = svc->clock; CobbaRfState *rf = svc->radio.rf;
    Dsp54BridgeCtx *bridge = (Dsp54BridgeCtx *)ctx; Dsp54MachineStamp now = { clk.rtc_mono, clk.dsp_steps };
    Dsp54RfProtocol protocol =
        (Dsp54RfProtocol)svc->radio.dsp_image_protocol;
    int rom6_timed_output =
        dsp54_bridge_timed_output_selected(bridge);
    const Dsp54RfP04Result p04_result = dsp54_rf_p04_result(
        protocol, bridge ? bridge->port4_latch : g_port4_latch);

    /* A restored unsupported scan latch must fault before this tick can
     * service an RF deadline/generation or change a sample/window path. */
    if (bridge && !rom6_timed_output && p04_result.tick_preflight &&
        dsp54_bridge_rf_edge_preflight(
            bridge, &svc->radio, clk, bridge->port4_latch,
            bridge->port4_latch, DSP54_RF_EDGE_TICK))
        return;
    dsp54_sync_probe_tick_if_enabled(now.mono_cycles, now.dsp_steps, bridge, g_dsp, bridge->fcch_epoch_stage, bridge->port4_latch, bridge->fcch_epoch_p29_stage);
    unsigned snap_fiq = 0u;
    /* The disabled observer must not read main-owned controller bytes
     * from the worker. Exact grants serialize the subscribed observer. */
    if (dsp54_diag_initlog_enabled())
        c54x_hub_pending_snapshot(ctx, NULL, &snap_fiq);
    g_ctsi_tick_rtc = clk.rtc_mono;
    /* A sample belongs only to the current host tick.  Make consumers fall
     * back to live reads until the post-slice sample below is published
     * (important when a DSP store hook invokes CMDLEVEL during the slice). */
    if (g_ring_snapshot_ctx == g_bc && g_ring_snapshot_dsp == g_dsp)
        g_ring_snapshot_valid = 0;
    hot_env_lazy();
    port_lazy();
    if (!rf->radio.init || !rf->observer.tx_trace_init)
        rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    if (bridge->rach_service.bts != &rf->bts) {
        const struct GsmRadioTxIqObserver *tx_iq_observer =
            bridge->rach_service.tx_iq_observer;
        bridge->rach_service = (GsmRfRachServiceContext){.bts=&rf->bts, .radio=&rf->radio, .handset=&rf->handset, .obs=&rf->observer, .bts_on=&rf->bts_on, .bts_phase_qs=&rf->bts_phase_qs, .ctsi_oracle=&rf->ctsi_oracle, .ctsi_bcch_sch=&rf->ctsi_bcch_sch, .log_on=&rf->log_on, .lcg=&rf->lcg, .bts_locked=&rf->bts_locked, .bts_emit_qs=&rf->bts_emit_qs, .ctsi_sync_pending=&rf->ctsi_sync_pending, .ctsi_release_resync=&rf->ctsi_release_resync, .bts_lock_fn=&rf->bts_lock_fn, .bts_lock_read=&rf->bts_lock_read, .tx_iq_observer=tx_iq_observer};
    }

    /* A pending ROM6 serial output is a neutral handset-clock event. Deliver
     * it after RF state setup, but before the RF master-cycle, DSP slice,
     * sample producer or IRQ path can consume the same boundary. */
    if (rom6_timed_output && bridge->timed_output.pending)
        dsp54_bridge_timed_output_service(bridge, now, g_host_cycle);

    /* RF/BTS time and CTSI deadlines share the emulated 13 MHz cadence, but
     * the BTS source keeps its own immutable phase.  A DSP read or receive arm
     * is not allowed to advance or retime the network clock. */
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    /* ATD3: rf_master_cycle's timeline work runs only when the BTS
     * quarter-symbol advances or the service flag is dirty; skip the
     * call in the provably-clean same-QS case. The skipped call still
     * advanced bts.clock.cycle to the current cycle before returning,
     * so replicate that store exactly (all other cases call through). */
    if (rf && rf->rf_master_service_valid && !rf->rf_master_service_dirty &&
        rf->bts_on && clk.rtc_mono >= rf->bts.clock.cycle &&
        gsm_bts_clock_qs_for_cycle(clk.rtc_mono) == rf->bts.clock.qs)
        rf->bts.clock.cycle = clk.rtc_mono;
    else
        cobba_rf_master_cycle_after_init(&cobba_owner, clk.rtc_mono, NULL);
    /* A due PA09 compare has one bounded receive attempt after the shared BTS
     * clock advances. Its deadline is independent of rf_block_next; normal
     * sample production and INT0 remain the delivery path. */
    (void)dsp54_bridge_pa09_probe_service(
        bridge, now, bridge->sem.host_cycle, &cobba_owner);
    /* UNFAITHFULL independent diagnostic deadline: request-row polling and
     * one block do not require physical P03/RX/PLL/capture gates. */
    dsp54_bridge_descriptor_oracle_service(bridge, now, &cobba_owner,
        bridge->slottimer_scale > 0 ? (uint64_t)bridge->slottimer_scale : 0u);
    /* Optional ordering A/B: when enabled, service an already-due CTSI
     * compare after the RF master has advanced, but before any DSP diagnostic
     * read or instruction step.  The default remains historic post-slice-only
     * ordering; the second helper call below catches newly-due events. */
    if (g_hot_env.ctsi_pre_dsp_expiry &&
        dsp54_bridge_slottimer_due(bridge, now))
        dsp54_bridge_slottimer_service(bridge, now, svc);
/* The RF snapshot/P03SCHED/RFLOG/XCCHCAP/FIFO provenance bundle is a
 * read-only forensic observer.  Keep the complete block available to
 * diagnostic builds, but remove it from the canonical bridge tick at
 * translation time so the lean path does not even evaluate its gates or
 * sample DSP state. */
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    {
        static int rft = -1;
        static uint16_t last_pc = 0xffff;
        uint16_t xcch_last_mode = g_rf_xcch_last_mode;
        static uint16_t xcch_last_sched = 0xffff;
        int rf_aligned_stream = 0;
        static int rf_prov_mode2_armed;
        uint16_t rf_capture_setup_last_mode = g_rf_capture_setup_last_mode;
        uint16_t rf_capture_setup_last_desc = g_rf_capture_setup_last_desc;
        static int rf_snap_trace = -1;
        static unsigned rf_snap_trace_n;
        static uint64_t rf_snap_trace_at;
        static unsigned n;
        if (rf_snap_trace < 0) {
            const char *trace = getenv("DSP54_FRAME_SNAPSHOT_TRACE");
            const char *at = getenv("DSP54_FRAME_SNAPSHOT_TRACE_AT");
            rf_snap_trace = trace ? 1 : 0;
            rf_snap_trace_at = at && *at ? strtoull(at, NULL, 0) : 130000000u;
        }
        /* PC and resident mode/descriptor are diagnostic labels only.  Do
         * not even sample them on the canonical path: an explicitly enabled
         * observer must own every read in this block. */
        if (g_dsp &&
            (rf_snap_trace || g_hot_env.p03schedtrace_on || g_rflog ||
             g_hot_env.xcchcap ||
             dsp54_diag_rf_fifo_prov_mode2_enabled())) {
        uint16_t pc = dsp54_diag_pc();
        uint16_t rf_mode = dsp54_diag_data_peek(g_dsp, 0xAC);
        uint16_t rf_desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
        if (rf_snap_trace && rf_snap_trace_n < 32u &&
            clk.dsp_steps >= rf_snap_trace_at) {
            fprintf(stderr,
                    "[dsp54] RF-SNAPSHOT-PROBE #%u dsp=%llu host=%llu "
                    "mode=%04x desc=%04x rx=%u aligned=%d prov=%d "
                    "xcch_mode=%04x xcch_sched=%04x cap_mode=%04x cap_desc=%04x "
                    "hint=%llu ring_rcv=%04x ring_snd=%04x ts0=%d cb_next=%llu "
                    "ft_next=%llu epoch_ft_next=%llu\n",
                    ++rf_snap_trace_n,
                    (unsigned long long)clk.dsp_steps,
                    (unsigned long long)g_host_cycle,
                    rf_mode, rf_desc, (unsigned)g_rxstream_on,
                    rf_aligned_stream, rf_prov_mode2_armed,
                    xcch_last_mode, xcch_last_sched,
                    rf_capture_setup_last_mode, rf_capture_setup_last_desc,
                    (unsigned long long)g_hint_irq_seen,
                    g_ring_fiq_rcv, g_ring_fiq_snd, g_ts0_seen0080,
                    (unsigned long long)g_cobba_cb_next,
                    (unsigned long long)g_frame_tick_next,
                    (unsigned long long)g_ctsi_epoch.ft_next_snapshot);
        }
        if (p03schedtrace_pc(pc))
            p03schedtrace_emit(clk.rtc_mono, clk.dsp_steps, pc, "pc", g_rxstream_on);
        if (rft < 0) rft = g_rflog;
        /* Retain mode/descriptor only for the opt-in snapshot observer. P04,
         * P03, capture validity and FIFO state own setup-token lifetime. */
        rf_capture_setup_last_mode = rf_mode;
        rf_capture_setup_last_desc = rf_desc;
        /* Capture activation is owned by P04 publication, P03 enable and the
         * first P27 consume. Mode/descriptor transitions remain available to
         * observers below but never align or flush the peripheral. */
        if (!g_rxstream_on)
            rf_prov_mode2_armed = 0;
        /* The finite, opt-in mode-2 provenance ledger is an observer only; it
         * neither arms reception nor changes FIFO timing.
         * Consumer-scoped FIFO provenance starts only after the setup FIFO
         * was flushed and the resident has installed a complete mode-2
         * consumer window.  SCH is descriptor 0040/win=23; the separate
         * XCCH observer covers serving BCCH 0050 and common-control 0060,
         * both win=19. Producer/clock policy is untouched; this only marks
         * the following win*32 actual pops, and remains entirely opt-in. */
        if (g_dsp && g_rxstream_on &&
            !rf_prov_mode2_armed &&
            dsp54_diag_rf_fifo_prov_mode2_enabled()) {
            uint16_t prov_mode, prov_desc, prov_win, prov_b1;
            int prov_state = rf_window_core_state(
                &prov_mode, &prov_desc, &prov_win, &prov_b1);
            int prov_sch = dsp54_diag_rf_fifo_prov_sch_enabled() &&
                           prov_desc == 0x0040u && prov_win == 23u;
            int prov_xcch = dsp54_diag_rf_fifo_prov_xcch_enabled() &&
                            (prov_desc == 0x0050u || prov_desc == 0x0060u) &&
                            prov_win == 19u;
            if (prov_state && prov_mode == 2u && (prov_sch || prov_xcch)) {
            dsp54_diag_rf_fifo_prov_arm_mode2(prov_desc, prov_win, prov_b1);
            if (g_fcchpairtrace) {
                CobbaRfContractState phase_rf;
                dsp54_diag_rf_contract_state(&phase_rf);
                fprintf(stderr,
                        "[dsp54] CTSI-SCH-PHASE mode2-arm gen=%llu "
                        "host=%llu since_service=%llu master_cycle=%llu "
                        "master_qs=%llu air_qs=%llu air_fn=%u air_pos=%u "
                        "fifo=%u mode=%04x desc=%04x win=%u\n",
                        (unsigned long long)g_ctsi_sch_phase_join.generation,
                        (unsigned long long)g_host_cycle,
                        (unsigned long long)
                            (g_ctsi_sch_phase_join.serviced_host &&
                             g_host_cycle >= g_ctsi_sch_phase_join.serviced_host
                                 ? g_host_cycle -
                                       g_ctsi_sch_phase_join.serviced_host
                                 : 0u),
                        (unsigned long long)phase_rf.master_cycle,
                        (unsigned long long)phase_rf.master_qs,
                        (unsigned long long)(phase_rf.master_qs +
                            (uint64_t)phase_rf.bts_phase_qs),
                        phase_rf.frame, phase_rf.pos, phase_rf.fifo_count,
                        prov_mode, prov_desc, prov_win);
            }
            rf_prov_mode2_armed = 1;
            }
        }
        if (g_dsp && g_hot_env.xcchcap &&
            (rf_mode != xcch_last_mode ||
             dsp54_diag_data_peek(g_dsp, 0x194Cu) != xcch_last_sched)) {
            static unsigned cap_n;
            uint16_t sched = dsp54_diag_data_peek(g_dsp, 0x194Cu);
            CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
            if (cap_n++ < 4096 &&
                (cobba_rf_xcch_pending(&cobba_owner2) || sched == 0x0060u ||
                 xcch_last_sched == 0x0060u)) {
                CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(rf);
                fprintf(stderr,
                        "[rf] XCCHCAP #%u pc=%04x mode=%u->%u rx=%u "
                        "fn=%04x desc=%04x done=%04x flags=%04x "
                        "read=%u airfn=%u pos=%u pending=%u\n",
                        cap_n, pc, xcch_last_mode, rf_mode, g_rxstream_on,
                        dsp54_diag_data_peek(g_dsp, 0x0915), sched,
                        dsp54_diag_data_peek(g_dsp, 0x194Fu),
                        dsp54_diag_data_peek(g_dsp, 0x194Bu), dsp54_diag_rf_time(),
                        dsp54_diag_rf_last_frame(), dsp54_diag_rf_last_pos(),
                        cobba_rf_xcch_pending(&cobba_owner7));
            }
            xcch_last_sched = sched;
        }
        xcch_last_mode = rf_mode;
        if (rft && pc != last_pc &&
            (pc == 0x0B4A || pc == 0x0B55 || pc == 0x0B6A ||
             pc == 0x0BBD || pc == 0x0C08 || pc == 0x0C98) && n++ < 256) {
            uint32_t rt = dsp54_diag_rf_time();
            fprintf(stderr,
                    "[rf] fwpc=%04x time=%u fn=%u pos=%u mode=%u rx=%u cycle=%llu\n",
                    pc, rt, rt / 5000u, rt % 5000u,
                    g_dsp ? dsp54_diag_data_peek(g_dsp, 0xAC) : 0, g_rxstream_on,
                    (unsigned long long)g_host_cycle);
        }
        last_pc = pc;
        /* These are execution state, not observers: carry them with the
         * bridge context so a fresh process resumes the same RF lifecycle. */
        g_rf_aligned_stream = rf_aligned_stream;
        g_rf_xcch_last_mode = xcch_last_mode;
        g_rf_capture_setup_last_mode = rf_capture_setup_last_mode;
        g_rf_capture_setup_last_desc = rf_capture_setup_last_desc;
        }
    }
#endif
    /* Optional independent producer clock.  This check is intentionally
     * outside the frame-tick branch above: a 5000-qs CTSI deadline must not be
     * the only opportunity to observe a 32-qs p03-owned block edge. */
    if (!rom6_timed_output)
        ctsi_rx_block_async_service(now, rf);
    c54x_hub_lazy_init(ctx);
    /* The first selected image binding may be installed by hub lazy-init
     * above. Port callbacks query the bound identity directly; refresh this
     * tick-local policy before it gates post-slice legacy paths. */
    rom6_timed_output = dsp54_bridge_timed_output_selected(bridge);
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    dsp54_diag_initlog_dsp_tick(mem, clk.dsp_steps, snap_fiq);
#endif
    if (g_state == 1 && g_cosim) {
        uint64_t dsp_host_start = g_dsp_advanced_cycle;
        uint64_t elapsed_host_cycles = g_host_cycle - dsp_host_start;
        g_dsp_advanced_cycle = g_host_cycle;
        /* Unit 8: the ratio remainder is per-Mad2 context state and the
         * conversion is the shared, unit-tested accumulator. */
        int dsp_budget = dsp54_tick_ratio_budget(elapsed_host_cycles,
                                                 (uint64_t)g_ratio_num,
                                                 (uint64_t)g_ratio_den,
                                                 &g_bc->dsp_cycle_remainder);
        // NOTE: the 5110 DSP is largely RESIDENT mask-ROM — it self-populates its overlay/
        // vector/working RAM from its own DROM at boot (data[0x0F00]/0x500/0x580 etc. get real
        // content the firmware never wrote). The firmware only streams small block descriptors
        // (13-word staging window 0x100-0x10C) + handshake. So we do NOT hold the DSP in reset:
        // free-running, it boots and drains to the 0x408B idle (~23M steps, ~43% idle). Holding
        // it until "upload complete" actually prevents it reaching idle (it boots into a
        // continuous filter loop), so hold is opt-in only (DSP54_HOLD=1, for A/B). The essential
        // fix is on the READ side (c54x_read serves the handshake from the rom4 body so the
        // firmware boots + performs its upload); writes still mirror into the C54x (harmless).
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
        // DSP54_PCTRACE=<step>: once dsp_steps >= step, dump the next N (default 400) consecutive
        // DSP PCs (ratio-1) so the exact steady-state cycle is visible — which the histogram alone
        // can't show (it loses control-flow order).
        {
            static int pt_init = 0, pt_on = 0, pt_left = 0; static uint64_t pt_at = 0;
            if (!pt_init) { pt_init = 1; const char *p = getenv("DSP54_PCTRACE");
                if (p && *p) { pt_on = 1; long v = strtol(p,0,0); if (v>0) pt_at=(uint64_t)v;
                    const char *n = getenv("DSP54_PCTRACEN"); pt_left = n&&*n ? atoi(n) : 400; } }
            if (pt_on && clk.dsp_steps >= pt_at && pt_left > 0) {
                Dsp54Status st; dsp54_diag_status(g_dsp, &st);
                fprintf(stderr, "%04X ", st.pc);
                if (--pt_left == 0) fprintf(stderr, "\n[dsp54] PCTRACE done\n");
            }
        }
        // DSP54_PCWHEN=0xADDR[,0xADDR2] (R1 timing diag): log dsp_steps the first N times the
        // DSP executes each given PC. Pins WHEN the scheduler 0x926 / frame-gate 0x0A0C run vs the
        // MCU's MDISND post (~577k) — i.e. did the one scheduler sweep see an empty ring? The
        // optional DSP54_PCWHENMAX controls the per-PC cap (default 16). State words in the report /
        // descriptor walker are included so a hit identifies the predicate, not merely its timing.
        // Default OFF.
        { static int pw_init = 0; static uint16_t pw_a[8]; static int pw_n = 0; static int pw_hit[8];
          static int pw_max = 16; static uint64_t pw_after = 0;
          if (!pw_init) { pw_init = 1; const char *p = getenv("DSP54_PCWHEN");
              const char *mx = getenv("DSP54_PCWHENMAX");
              const char *af = getenv("DSP54_PCWHENAFTER");
              if (mx && *mx && atoi(mx) > 0) pw_max = atoi(mx);
              if (af && *af) pw_after = strtoull(af, 0, 0);
              if (p && *p) { char buf[64]; snprintf(buf,sizeof buf,"%s",p);
                  for (char *t = strtok(buf,","); t && pw_n < 8; t = strtok(0,",")) pw_a[pw_n++] = (uint16_t)strtoul(t,0,0); } }
          if (pw_n && clk.dsp_steps >= pw_after) { Dsp54Status st; dsp54_diag_status(g_dsp, &st);
              for (int i = 0; i < pw_n; i++) if (st.pc == pw_a[i] && pw_hit[i] < pw_max) {
                  pw_hit[i]++;
                  fprintf(stderr, "[pcwhen] PC=0x%04X hit #%d @dsp_steps=%lluk "
                          "0284=%04X 06AB=%04X 06BC=%04X 06D8=%04X 06E3=%04X "
                          "1835=%04X 1838=%04X 091F=%04X 1932=%04X 1949=%04X 194A=%04X "
                          "0000=%04X 0001=%04X 0002=%04X 0003=%04X 0004=%04X 0005=%04X 0006=%04X 0007=%04X "
                          "00AA=%04X 00AB=%04X 00AC=%04X 00AD=%04X 00AF=%04X "
                          "0285=%04X 03FD=%04X 0E12=%04X 0E13=%04X 0E14=%04X 0E15=%04X "
                          "194B=%04X 194C=%04X 195C=%04X 195D=%04X 195E=%04X 195F=%04X 1960=%04X 1961=%04X "
                          "1962=%04X 1963=%04X\n",
                          pw_a[i], pw_hit[i], (unsigned long long)(clk.dsp_steps/1000),
                          dsp54_diag_data_peek(g_dsp,0x0284), dsp54_diag_data_peek(g_dsp,0x06AB),
                          dsp54_diag_data_peek(g_dsp,0x06BC), dsp54_diag_data_peek(g_dsp,0x06D8),
                          dsp54_diag_data_peek(g_dsp,0x06E3),
                          dsp54_diag_data_peek(g_dsp,0x1835), dsp54_diag_data_peek(g_dsp,0x1838),
                          dsp54_diag_data_peek(g_dsp,0x091F), dsp54_diag_data_peek(g_dsp,0x1932),
                          dsp54_diag_data_peek(g_dsp,0x1949), dsp54_diag_data_peek(g_dsp,0x194A),
                          dsp54_diag_data_peek(g_dsp,0x0000), dsp54_diag_data_peek(g_dsp,0x0001),
                          dsp54_diag_data_peek(g_dsp,0x0002), dsp54_diag_data_peek(g_dsp,0x0003),
                          dsp54_diag_data_peek(g_dsp,0x0004), dsp54_diag_data_peek(g_dsp,0x0005),
                          dsp54_diag_data_peek(g_dsp,0x0006), dsp54_diag_data_peek(g_dsp,0x0007),
                          dsp54_diag_data_peek(g_dsp,0x00AA), dsp54_diag_data_peek(g_dsp,0x00AB),
                          dsp54_diag_data_peek(g_dsp,0x00AC), dsp54_diag_data_peek(g_dsp,0x00AD),
                          dsp54_diag_data_peek(g_dsp,0x00AF),
                          dsp54_diag_data_peek(g_dsp,0x0285), dsp54_diag_data_peek(g_dsp,0x03FD),
                          dsp54_diag_data_peek(g_dsp,0x0E12), dsp54_diag_data_peek(g_dsp,0x0E13),
                          dsp54_diag_data_peek(g_dsp,0x0E14), dsp54_diag_data_peek(g_dsp,0x0E15),
                          dsp54_diag_data_peek(g_dsp,0x194B), dsp54_diag_data_peek(g_dsp,0x194C),
                          dsp54_diag_data_peek(g_dsp,0x195C), dsp54_diag_data_peek(g_dsp,0x195D),
                          dsp54_diag_data_peek(g_dsp,0x195E), dsp54_diag_data_peek(g_dsp,0x195F),
                          dsp54_diag_data_peek(g_dsp,0x1960), dsp54_diag_data_peek(g_dsp,0x1961),
                          dsp54_diag_data_peek(g_dsp,0x1962), dsp54_diag_data_peek(g_dsp,0x1963)); } } }
#endif
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
        dsp54_diag_gatelog_tick(g_dsp, clk.dsp_steps);
#endif
        /* An armed SPLEAK performs the ratio-1 slice and skips this path. */
        if (dsp54_diag_spleak_enabled() &&
            dsp54_diag_spleak_step(g_dsp, clk.dsp_steps, g_dsp_run,
                                   (unsigned)(g_ratio_num / g_ratio_den)))
            goto spleak_done;
        /* HPI conflict-stall debit (SPRS039C HPI SAM: host priority + DSP waits one
         * cycle per conflict; recorded EXACT-TRUE-only by the slice-end resolve
         * below): the DSP slice runs short by the recorded wait cycles — host
         * cycles are unaffected. While the DSP is held there is no contender
         * (HOM-like), so pending cycles are dropped rather than banked.
         * Remainder carries to the next slice. */
        if (g_dsp_run && dsp_budget > 0)
            dsp_budget -= dsp54_hpi_take_stall(g_dsp, dsp_budget);
        else if (!g_dsp_run) {
            dsp54_hpi_drop_stall(g_dsp);
            dsp54_hpi_observe_drop(g_dsp);
        }
        {
            Dsp54Status ctsi58e0_before;
            int ctsi58e0_edge = 0;
            if (g_dsp_run && dsp_budget > 0 &&
                g_hot_env.ctsi_58e0_trace) {
                dsp54_diag_status(g_dsp, &ctsi58e0_before);
                ctsi58e0_edge = ctsi58e0_before.pc == 0x58E0u;
                if (ctsi58e0_edge)
                    ctsi_58e0_trace(now, &ctsi58e0_before, "before");
            }
            if (g_dsp_run && dsp_budget > 0) {
                dsp54_step(g_dsp, dsp_budget);
                dsp_slice_completed = 1;
                /* Publish one coherent live-ring sample for every consumer
                 * below and for the MCU-side native observer after this DSP
                 * tick returns. */
                c54x_hub_ring_snapshot_sample(ctx);
            }
            if (ctsi58e0_edge) {
                Dsp54Status ctsi58e0_after;
                dsp54_diag_status(g_dsp, &ctsi58e0_after);
                ctsi_58e0_trace(now, &ctsi58e0_after, "after");
            }
        }

        /* Service output at the post-slice boundary before native RF lanes,
         * frame/sample production, or IRQ consumers. The entry call handled
         * an already-due deadline; this catches a compare made due by the DSP
         * slice at the same neutral RTC boundary. */
        /* ATD3: the timed-output service can only deliver when a P04
         * event is pending (its take_due is otherwise a no-op);
         * programming paths invoke the service directly. */
        if (rom6_timed_output && bridge->timed_output.pending)
            dsp54_bridge_timed_output_service(bridge, now, g_host_cycle);

        /* Service native physical lanes only at the post-slice boundary.
         * The explicit BTS-reference option is UNFAITHFULL and diagnostic;
         * the canonical branch requires a validated local RF-counter or CTSI
         * provider. */
        if (dsp_slice_completed) {
            CobbaRfTxTiming tx_timing;
            int timing_ready = c54x_native_tx_timing(
                bridge, now, &tx_timing);
            /* The next-due bound (dsp54_bridge_compute_next_due) is
             * deliberately NOT published or consumed here: it covers
             * selected deadlines only, ATD2 showed real work can fire
             * earlier than it, and no production reader exists. It
             * stays reachable only through the test shim until a
             * specific consumer has a complete due-work proof. */
            if (timing_ready) {
                /* The receiver crosses the independent master clock before
                 * the local TX scheduler can publish a newly due event.  A
                 * lane therefore cannot be decoded in the same host slice in
                 * which its deadline is enqueued. */
                /* LB2: reuse the tick-scope owner (pure pointer
                 * bundle into rf; identical at every use site). */
                cobba_rf_tx_bts_receive_service_after_master_with_iq_observer(&cobba_owner,
                    &tx_timing, NULL,
                    bridge->rach_service.tx_iq_observer);
                dsp54_bridge_tx_service_current(bridge, bridge ? bridge->dsp : NULL, &svc->radio, &tx_timing);
            }
        }

        /* RACH service remains available to a future external TX transaction,
         * but private resident tuple stores cannot enqueue it. */
        cobba_rf_rach_service_ctx(&bridge->rach_service);

        /* The serving-3800 ownership probe intentionally lets the physical
         * match/request survive while suppressing only its aggregate INT2
         * edge.  Release after the synchronous receive callback has returned
         * through the 0x9D20/0x9D37 service and the ROM has restored limit=7;
         * this is the smallest point at which the retained request may be
         * delivered without editing ROM state or the event cursor. */
        if (g_hot_env.ctsi_hold_serving3800 &&
            g_ctsi_serving3800_held && !g_ctsi_serving3800_released &&
            g_dsp &&
            dsp54_diag_data_peek(g_dsp, 0x194Cu) == 0x0050u &&
            dsp54_diag_data_peek(g_dsp, 0x00ACu) == 0x0002u &&
            dsp54_diag_data_peek(g_dsp, 0x19FFu) == 0x0007u &&
            !(dsp54_diag_data_peek(g_dsp, 0x195Cu) & 0x0002u)) {
            Dsp54Status release_st;
            dsp54_diag_status(g_dsp, &release_st);
            g_ctsi_serving3800_held = 0;
            g_ctsi_serving3800_released = 1;
            g_cmdlevel_state = 0;
            fprintf(stderr,
                    "[dsp54] CTSI-HOLD-SERVING3800 release host=%llu "
                    "hold_host=%llu pc=%04x idx=%04x limit=%04x "
                    "state=%04x local=%04x/%04x/%04x/%04x air=%u/%u/%c\n",
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)g_ctsi_serving3800_hold_host,
                    release_st.pc, dsp54_diag_data_peek(g_dsp, 0x19FEu),
                    dsp54_diag_data_peek(g_dsp, 0x19FFu),
                    dsp54_diag_data_peek(g_dsp, 0x195Cu),
                    dsp54_diag_data_peek(g_dsp, 0x0913u),
                    dsp54_diag_data_peek(g_dsp, 0x0914u),
                    dsp54_diag_data_peek(g_dsp, 0x0915u),
                    dsp54_diag_data_peek(g_dsp, 0x0916u),
                    dsp54_diag_rf_last_frame(), dsp54_diag_rf_last_pos(),
                    dsp54_diag_rf_last_burst() ? dsp54_diag_rf_last_burst() : '-');
            /* p1 bit 3 remains latched from the comparator match.  Re-run the
             * ordinary level comparator now that the hold is gone so exactly
             * one normal INT2 edge is generated. */
            cmdlevel_eval(clk.dsp_steps);
        }

        /* The terminal-service probe uses the same ownership boundary as the
         * proven 3800 match/wake discriminator, but only for the event-table
         * 15000 generation.  The retained request is delivered after the
         * callback has returned through 0x9D37 and restored limit=7; this
         * preserves the ROM walker and all raw DROM reads. */
        if (g_hot_env.ctsi_hold_terminal_service &&
            g_ctsi_terminal_service_held &&
            !g_ctsi_terminal_service_released && g_dsp &&
            dsp54_diag_data_peek(g_dsp, 0x194Cu) == 0x0050u &&
            dsp54_diag_data_peek(g_dsp, 0x00ACu) == 0x0002u &&
            dsp54_diag_data_peek(g_dsp, 0x19FFu) == 0x0007u &&
            !(dsp54_diag_data_peek(g_dsp, 0x195Cu) & 0x0002u)) {
            Dsp54Status release_st;
            dsp54_diag_status(g_dsp, &release_st);
            g_ctsi_terminal_service_held = 0;
            g_ctsi_terminal_service_released = 1;
            g_cmdlevel_state = 0;
            fprintf(stderr,
                    "[dsp54] CTSI-HOLD-TERMINAL-SERVICE release host=%llu "
                    "hold_host=%llu pc=%04x idx=%04x limit=%04x "
                    "state=%04x local=%04x/%04x/%04x/%04x air=%u/%u/%c\n",
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)g_ctsi_terminal_service_hold_host,
                    release_st.pc, dsp54_diag_data_peek(g_dsp, 0x19FEu),
                    dsp54_diag_data_peek(g_dsp, 0x19FFu),
                    dsp54_diag_data_peek(g_dsp, 0x195Cu),
                    dsp54_diag_data_peek(g_dsp, 0x0913u),
                    dsp54_diag_data_peek(g_dsp, 0x0914u),
                    dsp54_diag_data_peek(g_dsp, 0x0915u),
                    dsp54_diag_data_peek(g_dsp, 0x0916u),
                    dsp54_diag_rf_last_frame(), dsp54_diag_rf_last_pos(),
                    dsp54_diag_rf_last_burst() ? dsp54_diag_rf_last_burst() : '-');
            cmdlevel_eval(clk.dsp_steps);
        }

        /* DSP54_WAITTRACE=1 — read-only host-tick ledger for the two
         * completion waits in resident ROM 0x4C6F.  COREPCWHEN proves the
         * retired instruction edges, but an IDLE instruction stops the core
         * loop while CTSI/RF time continues in this host pump.  This hook
         * records those otherwise invisible intervals without changing the
         * timer, interrupt, FIFO, or DSP state. */
        {
            static int wt_init = -1;
            static unsigned wt_n;
            static unsigned wt_phase_seen;
            static uint16_t wt_prev_b1 = 0xffffu;
            static uint16_t wt_prev_mode = 0xffffu, wt_prev_desc = 0xffffu;
            static uint64_t wt_last_log_host;
            if (wt_init < 0)
                wt_init = getenv("DSP54_WAITTRACE") ? 1 : 0;
            if (wt_init) {
                Dsp54Status wt_st;
                dsp54_diag_status(g_dsp, &wt_st);
                uint16_t wt_mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
                uint16_t wt_desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
                uint16_t wt_b1 = dsp54_diag_data_peek(g_dsp, 0x00B1u);
                int wt_phase = 0;
                if (wt_desc == 0x0050u && (wt_mode == 2u || wt_mode == 10u)) {
                    if (wt_st.pc >= 0x4c8eu && wt_st.pc <= 0x4c96u)
                        wt_phase = 1; /* 4C8E/4C95 RF completion wait */
                    else if (wt_st.pc >= 0x4ca3u && wt_st.pc <= 0x4cabu)
                        wt_phase = 2; /* 4CA3/4CAA post-completion wait */
                }
                int wt_relevant = wt_phase != 0;
                if (wt_desc != 0x0050u ||
                    (wt_mode != 2u && wt_mode != 10u))
                    wt_phase_seen = 0;
                int wt_first_phase = wt_phase != 0 &&
                                     !(wt_phase_seen & (1u << wt_phase));
                int wt_changed = wt_first_phase || wt_b1 != wt_prev_b1 ||
                                 wt_mode != wt_prev_mode || wt_desc != wt_prev_desc;
                int wt_periodic = wt_relevant &&
                                  (g_host_cycle - wt_last_log_host >= 5000u);
                /* A transition into the relevant callback or out of it is
                 * useful; unrelated boot/scheduler PC changes are not. */
                if (wt_relevant && (wt_changed || wt_periodic) && wt_n < 256u) {
                    CobbaRfContractState wt_rf;
                    dsp54_diag_rf_contract_state(&wt_rf);
                    fprintf(stderr,
                            "[dsp54] WAITTRACE #%u host=%llu rtc=%llu dsp=%llu "
                            "pc=%04x idle=%u mode=%04x desc=%04x b1=%04x "
                            "194b=%04x 195c=%04x 19fe=%04x 19ff=%04x "
                            "p0f_deadline=%llu p0f_gen=%llu ifr=%04x imr=%04x "
                            "rf=%u/%u/%c fifo=%u master_qs=%llu wt_st_ifr_known=%04x\n",
                            ++wt_n,
                            (unsigned long long)g_host_cycle,
                            (unsigned long long)clk.rtc_mono,
                            (unsigned long long)clk.dsp_steps,
                            wt_st.pc, (unsigned)wt_st.idle, wt_mode, wt_desc,
                            wt_b1, dsp54_diag_data_peek(g_dsp, 0x194Bu),
                            dsp54_diag_data_peek(g_dsp, 0x195Cu),
                            dsp54_diag_data_peek(g_dsp, 0x19FEu),
                            dsp54_diag_data_peek(g_dsp, 0x19FFu),
                            (unsigned long long)g_slottimer_deadline,
                            (unsigned long long)g_ctsi_port0f_generation,
                            wt_st.ifr, wt_st.imr,
                            wt_rf.frame, wt_rf.pos,
                            wt_rf.burst ? wt_rf.burst : '-', wt_rf.fifo_count,
                            (unsigned long long)wt_rf.master_qs, wt_st.ifr_known);
                    wt_last_log_host = g_host_cycle;
                }
                if (wt_phase != 0)
                    wt_phase_seen |= 1u << wt_phase;
                wt_prev_b1 = wt_b1;
                wt_prev_mode = wt_mode;
                wt_prev_desc = wt_desc;
            }
        }
spleak_done:;
        /* HPI conflict EXACT cross-reference (always on — resolves stamped
         * host writes against DSP-side HPI-RAM touches into TRUE /
         * non-conflict counts + host-step buckets, and records exactly 1
         * DSP wait cycle per TRUE for the next tick's slice budget).
         * Placed at the slice-convergence point so the SPLEAK bypass
         * resolves too. */
        dsp54_hpi_observe_slice_end(g_dsp, g_host_cycle);
        // DSP54_DSPHALT: the DSP froze at the armed PC — dump the full live memory map + regs ONCE,
        // then stop the process so we can disassemble what is REALLY there (DSP54_DSPHALTGO=1 to
        // dump-and-continue instead of exiting).
        { static int halt_dumped = 0;
          if (!halt_dumped && dsp54_halted(g_dsp)) {
              halt_dumped = 1;
              const char *pre = getenv("DSP54_DSPHALTDUMP"); if (!pre || !*pre) pre = "/tmp/dsphalt";
              Dsp54Status st; dsp54_diag_status(g_dsp, &st);
              dsp54_dump_full(g_dsp, pre);
              const char *hsnap = getenv("DSP54_DSPHALTSNAPSHOT");
              if (hsnap && *hsnap) {
                  int src = dsp54_snapshot(g_dsp, hsnap);
                  fprintf(stderr, "[dsp54] halted core snapshot -> %s (rc=%d)\n",
                          hsnap, src);
              }
              fprintf(stderr, "\n[dsp54] *** DSP HALTED at PC=0x%04X  sp=0x%04X st1=0x%04X INTM=%d xpc=%u "
                      "pmst=0x%04X @dsp_steps=%lluk ***\n", st.pc, st.sp, st.st1, (st.st1 >> 11) & 1, st.xpc,
                      st.pmst, (unsigned long long)(clk.dsp_steps / 1000));
              fprintf(stderr, "[dsp54] full live memory map -> %s.{prog,api,data,regs}\n", pre);
              fprintf(stderr, "[dsp54] disasm: tools/dsp/disasm_dump.py %s 0xADDR N   "
                      "(auto: api for [0x800,0x2800), prog elsewhere)\n\n", pre);
              if (!getenv("DSP54_DSPHALTGO")) { fflush(0); exit(0); }
          } }
        // === DSP54_HSLOG / DSP54_HSHALT — MCU<->DSP loader1 upload-handshake monitor ===
        // The block-upload handshake (MCU 0x271B00 loop) is a double-buffer mailbox protocol:
        //   MCU copies a block into the HPI window [0x10200..], then per block-parity signals a
        //   mailbox and SPIN-WAITS (unbounded beq) for loader1 to consume+clear it:
        //     MBOX0 = MCU[0x100FE] <-> DSP word 0x87F (api_ram[0x7F])   (even blocks)
        //     MBOX1 = MCU[0x10100] <-> DSP word 0x880 (api_ram[0x80])   (odd blocks)
        //   loader1 polls 0x87F (f17: ld *(0x87f); bc 0xf17,aneq), CRCs the buffer (call 0x8023),
        //   then clears the mailbox so the MCU advances. A timing race / non-coherent window =
        //   loader1 never sees the signal (mcu-view != dsp-view) OR never clears it = DEADLOCK.
        // HSLOG=1 logs every state-machine TRANSITION (mbox values BOTH views + loader1 phase),
        //   so the exact ordering "MCU set MBOX0 @T1 / loader1 read @T2 / cleared @T3-or-never" is
        //   visible. HSHALT=0xDSPPC freezes + dumps a combined state block when the DSP hits that
        //   PC (e.g. 0x8023 = first CRC, 0xF17 = first mailbox poll) and exits. Read-only.
        {
            static int hs_init = 0, hs_log = 0; static long hs_halt = -1;
            static uint64_t hs_after = 0;
            static uint16_t p_m0m=0xFFFF,p_m0d=0xFFFF,p_m1m=0xFFFF,p_m1d=0xFFFF,
                            p_cmd=0xFFFF,p_sts=0xFFFF,p_vAm=0xFFFF,p_vAd=0xFFFF;
            static int p_phase=-1; static int hs_done=0;
            if (!hs_init) { hs_init = 1;
                hs_log = getenv("DSP54_HSLOG") ? 1 : 0;
                const char *h = getenv("DSP54_HSHALT"); if (h && *h) hs_halt = strtol(h,0,0);
                const char *a = getenv("DSP54_HSAFTER"); if (a && *a) hs_after = strtoull(a,0,0);
            }
            if ((hs_log || hs_halt >= 0) && clk.dsp_steps >= hs_after) {
                Dsp54Status st; dsp54_diag_status(g_dsp, &st);
                uint16_t m0m = mcu_word(mem, 0x100FEu), m0d = dsp54_diag_data_peek(g_dsp, 0x87F);
                uint16_t m1m = mcu_word(mem, 0x10100u), m1d = dsp54_diag_data_peek(g_dsp, 0x880);
                uint16_t cmd = dsp54_diag_data_peek(g_dsp, 0x872), sts = dsp54_diag_data_peek(g_dsp, 0x871);
                // version slots: MCU's bounded readiness gate reads [0x10004]/[0x10006] (0x271ABE/
                // 0x271AF4); DSP-side cells are 0x802/0x803. Shows WHO writes the version (real DSP
                // loader1 vs the HLE) and whether the two views agree.
                uint16_t vAm = mcu_word(mem, 0x10004u), vAd = dsp54_diag_data_peek(g_dsp, 0x802);
                uint16_t vBm = mcu_word(mem, 0x10006u), vBd = dsp54_diag_data_peek(g_dsp, 0x803);
                // loader1 execution phase (so we don't log on every PC tick):
                //  0=loader1-init/clear (<0xF17) 1=mailbox-poll(0xF17-0xF21) 2=CRC(0x8023 region)
                //  3=cmd-wait(0xF3D-0xF41) 4=parked(0xF6A+) 5=RESIDENT/BIST(>=0x2800) 6=other-window
                int ph;
                uint16_t pc = st.pc;
                if      (pc >= 0x2800)               ph = 5;
                else if (pc >= 0x8000 && pc < 0x8060) ph = 2;            // 0x8023 CRC routine
                else if (pc >= 0x0F17 && pc <= 0x0F21) ph = 1;
                else if (pc >= 0x0F3D && pc <= 0x0F41) ph = 3;
                else if (pc >= 0x0F6A && pc <  0x0F80) ph = 4;
                else if (pc <  0x0F17)                ph = 0;
                else                                  ph = 6;
                int changed = (m0m!=p_m0m)||(m0d!=p_m0d)||(m1m!=p_m1m)||(m1d!=p_m1d)||
                              (cmd!=p_cmd)||(sts!=p_sts)||(ph!=p_phase)||(vAm!=p_vAm)||(vAd!=p_vAd);
                if (hs_log && changed) {
                    static const char *PHN[7] = {"init","POLL","CRC","CMD-WAIT","PARK","RESIDENT/BIST","win"};
                    const char *coh0 = (m0m==m0d)?"":" !M0COH"; const char *coh1 = (m1m==m1d)?"":" !M1COH";
                    const char *cohV = (vAm==vAd)?"":" !VCOH";
                    fprintf(stderr,
                      "[hs %8lluk] dpc=0x%04X %-13s | M0 mcu=%04X dsp=%04X%s | M1 mcu=%04X dsp=%04X%s | sts=%04X cmd=%04X | ver[4]m=%04X d=%04X[6]m=%04X d=%04X%s\n",
                      (unsigned long long)(clk.dsp_steps/1000), st.pc, PHN[ph],
                      m0m,m0d,coh0, m1m,m1d,coh1, sts, cmd, vAm,vAd,vBm,vBd, cohV);
                }
                p_m0m=m0m;p_m0d=m0d;p_m1m=m1m;p_m1d=m1d;p_cmd=cmd;p_sts=sts;p_phase=ph;
                p_vAm=vAm;p_vAd=vAd;
                if (hs_halt >= 0 && !hs_done && st.pc == (uint16_t)hs_halt) {
                    hs_done = 1;
                    fprintf(stderr, "\n=== DSP54_HSHALT — DSP reached 0x%04X @dsp_steps=%lluk ===\n",
                            (unsigned)hs_halt, (unsigned long long)(clk.dsp_steps/1000));
                    fprintf(stderr, "  DSP regs: pc=0x%04X sp=0x%04X st0=0x%04X st1=0x%04X imr=%04X ifr=%04X pmst=%04X xpc=%u INTM=%d st_ifr_known=%04x\n",
                            st.pc, st.sp, st.st0, st.st1, st.imr, st.ifr, st.pmst, st.xpc, (st.st1>>11)&1, st.ifr_known);
                    fprintf(stderr, "  DSP AR0..7:");
                    for (int i=0;i<8;i++) fprintf(stderr," %04X", st.ar[i]);
                    fprintf(stderr, "  A=0x%08X\n", st.acc_a);
                    fprintf(stderr, "  MBOX0 0x87F: mcu[0x100FE]=%04X dsp[0x7F]=%04X %s\n",
                            m0m, m0d, (m0m==m0d)?"COHERENT":"*** INCOHERENT (MCU signal not in DSP window) ***");
                    fprintf(stderr, "  MBOX1 0x880: mcu[0x10100]=%04X dsp[0x80]=%04X %s\n",
                            m1m, m1d, (m1m==m1d)?"COHERENT":"*** INCOHERENT ***");
                    fprintf(stderr, "  status 0x871=%04X  cmd 0x872=%04X  ver[0x10004]=%04X [0x10006]=%04X\n",
                            sts, cmd, mcu_word(mem,0x10004u), mcu_word(mem,0x10006u));
                    fprintf(stderr, "  upload buf [0x10200..] mcu:");
                    for (int i=0;i<8;i++) fprintf(stderr," %04X", mcu_word(mem, 0x10200u + 2u*i));
                    fprintf(stderr, "\n  bufA 0x900 dsp:");
                    for (int i=0;i<8;i++) fprintf(stderr," %04X", dsp54_diag_data_peek(g_dsp, 0x900+i));
                    fprintf(stderr, "\n=== HSHALT end (DSP54_HSHALT) ===\n");
                    fflush(stderr);
                    if (getenv("DSP54_HSSTOP")) exit(0);
                }
            }
        }
        // DSP54_SNAPSHOT=<path>: freeze the whole DSP core (regs+prog+data+api_ram
        // OVLY window) to a file for fast standalone replay (tools/dsp/dsp_replay).
        // Trigger: DSP54_SNAPPC=<dsp pc> (first hit, after DSP54_SNAPAFTER steps) OR
        // DSP54_SNAPAT=<dsp_step>, DSP54_SNAPHOST=<ARM hardware cycle>, or
        // DSP54_SNAPRTC=<rtc_mono cycle>.
        // DSP54_SNAPSTOP=1 ends the run right after saving.  SNAPHOST is useful
        // for late idle states whose DSP instruction count no longer advances.
        // Lets us snapshot the post-upload / pre-BIST state once, then iterate on the
        // BIST in seconds instead of re-running the ~6-min co-sim each time.
        {
            static int   snp_init = 0, snp_stop = 0, snp_done = 0;
            static const char *snp_path = NULL;
            static long  snp_pc = -1;
            static uint64_t snp_at = 0, snp_host = 0, snp_rtc = 0, snp_after = 0;
            if (!snp_init) { snp_init = 1;
                snp_path = getenv("DSP54_SNAPSHOT");
                const char *p = getenv("DSP54_SNAPPC"); if (p && *p) snp_pc = strtol(p,0,0);
                const char *a = getenv("DSP54_SNAPAT"); if (a && *a) snp_at = strtoull(a,0,0);
                const char *h = getenv("DSP54_SNAPHOST"); if (h && *h) snp_host = strtoull(h,0,0);
                const char *r = getenv("DSP54_SNAPRTC"); if (r && *r) snp_rtc = strtoull(r,0,0);
                const char *g = getenv("DSP54_SNAPAFTER"); if (g && *g) snp_after = strtoull(g,0,0);
                snp_stop = getenv("DSP54_SNAPSTOP") ? 1 : 0;
            }
            if (snp_path && !snp_done && clk.dsp_steps >= snp_after) {
                int hit = 0;
                if (snp_at && clk.dsp_steps >= snp_at) hit = 1;
                else if (snp_host && g_host_cycle >= snp_host) hit = 1;
                else if (snp_rtc && clk.rtc_mono >= snp_rtc) hit = 1;
                else if (snp_pc >= 0) { Dsp54Status st; dsp54_diag_status(g_dsp, &st);
                                        if (st.pc == (uint16_t)snp_pc) hit = 1; }
                if (hit) {
                    snp_done = 1;
                    int rc = dsp54_snapshot(g_dsp, snp_path);
                    Dsp54Status st; dsp54_diag_status(g_dsp, &st);
                    fprintf(stderr, "[dsp54] SNAPSHOT %s @dsp_steps=%lluk host=%llu rtc=%llu pc=0x%04X (rc=%d)\n",
                            snp_path, (unsigned long long)(clk.dsp_steps/1000),
                            (unsigned long long)g_host_cycle,
                            (unsigned long long)clk.rtc_mono, st.pc, rc);
                    if (snp_stop) { fprintf(stderr, "[dsp54] SNAPSHOT done — DSP54_SNAPSTOP, exiting.\n");
                                    fflush(stderr); exit(rc ? 1 : 0); }
                }
            }
        }
        // DSP54_HINTIRQ4 (faithful default ON under cosim): wire the DSP->host HINT doorbell to
        // MCU IRQ4. The run-mode bootstrap (loader2 @0xF00) signals "ready" by pulsing BSCR(0x29)
        // bit3 (0xF30 set / 0xF33 clear) then parks at 0xF3D waiting for the MCU's run-mode go-
        // command in [0x872]. That doorbell is the HINT line -> MCU IRQ4 (handler 0x2BCEF0, the DSP
        // mailbox), which delivers the go-command AFTER the DSP cleared [0x872] in its own init
        // (0xF2A). Without this wiring the doorbell is invisible: the MCU only writes [0x872]=2 once,
        // BEFORE release (0x271D1A), the DSP clobbers it, and the DSP spins at 0xF3D forever. The
        // core counts bit3 rising edges (g_c54x_bscr_hint_edges); latch IRQ4 each time it advances.
        { static int hi_init = 0, hi_on = 0; unsigned long long hi_seen = g_hint_irq_seen;
          static unsigned long long hi_seen_cl = 0;
          if (!hi_init) { hi_init = 1; hi_on = dsp54_faithful("DSP54_HINTIRQ4"); }
          if (hi_on && g_dsp_run) {
              unsigned long long e = dsp54_hint_edges(g_dsp);
              /* The C54x edge counter itself is process-local; only the
               * persisted baseline belongs to the bridge snapshot.  On a
               * cross-process resume the source counter starts at zero, so
               * rebase it without replaying historical IRQ4 edges. */
              if (e < hi_seen) {
                  hi_seen = e;
                  g_hint_irq_seen = hi_seen;
              }
              if (e != hi_seen) {
                  hi_seen = e;
                  g_hint_irq_seen = hi_seen;
                  svc->irq.raise_irq(svc->irq.ctx, 4);   // IRQ4 = DSP mailbox doorbell (handler 0x2BCEF0)
                  if (g_log) { static unsigned n; if (++n <= 16)
                      fprintf(stderr, "[dsp54] HINT->IRQ4 #%u: DSP BSCR.b3 doorbell (edge %llu) -> "
                              "MCU IRQ4 @dsp_steps=%lluk\n", n, e,
                              (unsigned long long)(clk.dsp_steps/1000)); } }
              int cl_edge = (e != hi_seen_cl); hi_seen_cl = e;
              dsp54_diag_commlog_hint(clk.dsp_steps, cl_edge, e); } }
        }
        /* Cursor-to-FIQ delivery remains an UNFAITHFULL compatibility
         * mechanism: the MDIRCV tail path is still modeled for all profiles,
         * while MDISND-head FIQ1 is suppressed for selected ROM6. Its FIQ1
         * request/ACK experiment uses the typed MCU bus and DSP PA1 paths. */
        {
        /* Ring sampling below remains an emulator compatibility mechanism;
         * it never reads or dispatches MDI record contents. */
        { static int rf_init = 0, rf_on = 0;
          uint16_t rf_rcv = g_ring_fiq_rcv, rf_snd = g_ring_fiq_snd;
          const int rom6_requests = dsp54_bridge_requests_selected(g_bc);
          if (!rf_init) { rf_init = 1; rf_on = dsp54_faithful("DSP54_RINGFIQ"); }
          if (rf_on && g_dsp_run) {
              uint16_t rcv = 0, snd = 0;
              {
                  const MdiCursorSnapshot *sample = dsp54_ring_snapshot_current();
                  if (sample) {
                      rcv = sample->rcv_tail;
                      if (!rom6_requests) snd = sample->snd_head;
                  } else {
                      (void)dsp54_hpi_shared_read(g_dsp, 0x08E4u, &rcv);
                      if (!rom6_requests)
                          (void)dsp54_hpi_shared_read(g_dsp, 0x0853u, &snd);
                  }
              }
              if (rf_rcv == 0xFFFF) rf_rcv = rcv;             // prime on first sight (not a transition)
              else if (rcv != rf_rcv) { svc->irq.raise_fiq(svc->irq.ctx, 0); rf_rcv = rcv;   // FIQ0 = MDIRCV
                  if (mdi_trace_level() || g_log) { static unsigned n; char og[80];
                      mdi_trace_origin_fields(og, sizeof og);
                      /* TEMP-DIAG leg-4 MDIRCV census (remove after fix). */
                      if (++n <= 1000000) rf_trace_mdi_fiq("FIQ0 MDIRCV", "tail",
                      rcv & 0xFF, og, (unsigned long long)(clk.dsp_steps/1000)); } }
              if (!rom6_requests) {
                  if (rf_snd == 0xFFFF) rf_snd = snd;
                  else if (snd != rf_snd) { svc->irq.raise_fiq(svc->irq.ctx, 1); rf_snd = snd;   // legacy FIQ1 = MDISND
                      if (mdi_trace_level() || g_log) { static unsigned n; char og[80];
                          mdi_trace_origin_fields(og, sizeof og);
                          /* TEMP-DIAG leg-4 MDIRCV census (remove after fix). */
                          if (++n <= 1000000) rf_trace_mdi_fiq("FIQ1 MDISND", "head",
                          snd & 0xFF, og, (unsigned long long)(clk.dsp_steps/1000)); } }
              }
              g_ring_fiq_rcv = rf_rcv;
              if (!rom6_requests) g_ring_fiq_snd = rf_snd;
          }
        }
        // === DSP54_FRAMETICK — the CTSI frame-sync interrupt INT0 (vec16) ==================
        // FAITHFUL DEFAULT under DSP54_COSIM since 2026-07-30 (DSP54_FRAMETICK=0 opts out).
        // This is the stimulus the GSM layer runs on: without it the DSP completes its
        // identity/self-test exchange and then idles forever, which is why the co-sim never
        // produced a single GSM report. With it the real mask ROM sweeps the MCU's SEARCH_LIST
        // and posts ALL_RSSI_RESULTS (d2m 0x8B) + NO_PSW_FOUND (d2m 0x8A).
        //   PERIOD: taken from the firmware's OWN frame-length register — DSP port 0x0E, which
        //   it programs to 4999 (+1 = 5000 quarter-symbols = 1250 symbols = one 4.615 ms TDMA
        //   frame) and later retunes to 1350 in the radio sequencer. Times DSP54_SLOTTIMER_SCALE
        //   host cycles per quarter-symbol (12 at 13 MHz). DSP54_FRAMEPER overrides for A/B.
        //   ARM: CCONT register 0x06 bit1 — see the gate comment below.
        // DSP54_FRAMETICK=1 (legacy explicit form; the block below is now default-on):
        // the DSP's autonomous poll cadence is the external MAD2 frame-sync interrupt INT0 (vec16 ->
        // frame ISR 0x3204, which reads the frame-status port pa33). MADos confirms mdi_send rings NO
        // doorbell (ref/Nok-MADos-master/hw/mdi.c) — the MCU just advances the MDISND tail and the DSP
        // consumes the ring on its own frame cadence. Without a frame tick the DSP never re-polls after
        // the initial host-cmd arm (the cosim faked the wake via the [0x20008]->vec25 hack). Period =
        // DSP54_FRAMEPER hardware cycles (default 50000). Kept OFF by default so the tested config stays
        // byte-identical; promote to faithful-default only once it's proven to drive consumption.
        { static int ft_init = 0, ft_on = 0; static long ft_per = 50000;
          long ft_last_cur = (long)g_frame_tick_last_cur;
          unsigned long long ft_next = g_frame_tick_next;
          uint16_t ft_last_mode = g_frame_tick_last_mode
                                ? g_frame_tick_last_mode : 0xffffu;
          /* Diagnostic-only snapshot proof.  The v3 machine envelope already
           * serializes epoch.ft_next_snapshot, while this live executor
           * deadline/cadence is now context-owned.  When enabled, report the
           * first bounded state mismatch before the normal scheduler can
           * re-arm it from current host time.  This observer never changes
           * timing or DSP/RF state. */
          static int bts_xcch_delay_applied;
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
          static int frame_snap_trace = -1;
          static unsigned frame_snap_trace_n;
          static uint64_t frame_snap_trace_after;
          static unsigned ctsi_ledger_n;
          static unsigned ctsi_irq_ledger_n;
          static unsigned ctsi_xcch_irq_ledger_n;
          static uint64_t rf_edge_total, rf_delivered_total, rf_busy_total,
                          rf_held_total, rf_collapsed_total;
          static unsigned rf_clock_log_n;
          static unsigned p0032_frame_trace_n;
          static int rx_admission_trace_after_init;
          static uint64_t rx_admission_trace_after;
          static int frame_expiry_trace_init;
          static int frame_expiry_trace_on;
          static uint64_t frame_expiry_trace_after;
          static unsigned frame_expiry_trace_n;
#endif
          int rx_block_clock;
          Dsp54RfRxBlockGateVector rx_block_gates = { 0 };
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
          int same_tick_rf_block = 0;
#endif
          if (!ft_init) { ft_init = 1; ft_on = dsp54_faithful("DSP54_FRAMETICK");
              const char *p = getenv("DSP54_FRAMEPER"); if (p && *p) ft_per = strtol(p, 0, 0);
              else ft_per = 0;                      /* 0 = derive from the frame-length reg */
              if (ft_per < 0) ft_per = 0; }
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
          if (frame_snap_trace < 0)
          {
              const char *trace = getenv("DSP54_FRAME_SNAPSHOT_TRACE");
              const char *after = getenv("DSP54_FRAME_SNAPSHOT_TRACE_AFTER");
              frame_snap_trace = trace ? 1 : 0;
              frame_snap_trace_after = after && *after
                  ? strtoull(after, NULL, 0) : 0u;
          }
          if (!rx_admission_trace_after_init) {
              const char *after = getenv("DSP54_RX_ADMISSION_TRACE_AFTER");
              rx_admission_trace_after = after && *after
                  ? strtoull(after, NULL, 0) : 0u;
              rx_admission_trace_after_init = 1;
          }
          if (!frame_expiry_trace_init) {
              const char *trace = getenv("DSP54_CTSI_FRAME_EXPIRY_TRACE");
              const char *after = getenv("DSP54_CTSI_FRAME_EXPIRY_TRACE_AFTER");
              frame_expiry_trace_on = trace && *trace && strcmp(trace, "0") != 0;
              frame_expiry_trace_after = after && *after
                  ? strtoull(after, NULL, 0) : 0u;
              frame_expiry_trace_init = 1;
          }
#endif
          /* This is peripheral state only: P03 plus the locally established
           * CTSI epoch.  Resident PC/mode/descriptor values are observations,
           * never clock-selection inputs. */
          /* The ROM6 timed-output boundary owns P04 scheduling. Do not let
           * the legacy P04/0032/0174 block clock remain visible to this tick;
           * ROM4 keeps the existing gate and producer behavior. Every
           * consumer below is legacy-only, so build its view only there. */
          rx_block_clock = 0;
          if (!rom6_timed_output) {
              rx_block_gates = ctsi_rx_block_gate_vector(rf && rf->radio.on);
              rx_block_clock = rx_block_gates.active;
          }
          /* Derive the period from the LIVE frame-length register each time we re-arm, so a
           * retune (the sequencer drops it 4999 -> 1350) changes the cadence like real HW. */
          long ft_cur = ft_per;
          uint32_t ft_qs = g_slottimer_framelen
                         ? (uint32_t)g_slottimer_framelen + 1u : 5000u;
          if (!ft_cur) { slottimer_lazy();
              ft_qs = g_slottimer_framelen ? (uint32_t)g_slottimer_framelen + 1u : 5000u;
              // Capture modes ([0xAC] = 1 PSW hunt / 2 SCH capture / 9 hunt arm): on real
              // HW INT0 in these modes is the COBBA RX sample-block interrupt — the serial
              // RX FIFO strobes one ISR per 16-complex block at 2x symbol rate = 8 symbols
              // = 32 quarter-symbols. The frame-length cadence is only the idle/RSSI pace.
              // Without block pacing the PSW hunt starves: its 17-block metric primer never
              // completes and the FCCH detector never evaluates a single metric (measured).
              // Gated on the RF model (DSP54_RFMODEL): the block interrupt only means
              // anything when there is an RX sample stream behind port 0x27 to block up,
              // and the whole RF path is opt-in so the default cadence stays byte-identical.
              // ...AND only while the receiver is actually streaming: DSP port 0x03 bit0
              // (see g_rxstream_on). A capture window is one-shot — the RX-mode setter arms
              // the stream, the ISR counts [0xAF] blocks down, and at 0 the DSP clears bit0
              // itself. Without that gate the block strobe kept firing after the window
              // closed and the mode-2 (SCH capture) FIR at 0x33C9 kept storing 16 words per
              // ISR through its LINEAR output pointer [0xB1] — measured: [0xAF] wrapped
              // 0 -> 0xFFFF at DSP insn 301843 and [0xB1] walked from 0x121E into the stack
              // at 0x1EC3, overwriting the vec16 return address with a sample value, so the
              // RETE at 0x340F branched to PC 0x0002 and the DSP ran away. That crash — not
              // any signal-model effect — is what killed cell search under DSP54_RFMODEL=1.
              // Resample after the DSP slice, which can write P04.
              if (!rom6_timed_output && rf->radio.on && !rx_block_clock &&
                  g_rxstream_on &&
                  (ctsi_rx_immediate_block_profile_active() ||
                   ctsi_rx_sch_terminal_profile_active()))
                  ft_qs = 32u;
              ft_cur = (long)ft_qs * g_slottimer_scale; }
          if (ft_cur < 1) ft_cur = 1;
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
          if (frame_snap_trace && frame_snap_trace_n < 32u &&
              (clk.dsp_steps >= frame_snap_trace_after) &&
              g_ctsi_epoch.ft_next_snapshot != ft_next) {
              /* Keep this deliberately bounded and read-only.  The first
               * line on a resumed process shows the saved epoch deadline
               * beside the zero/uninitialized live static; a cold process
               * reaches the same boundary with both values established by
               * the prior tick. */
              fprintf(stderr,
                      "[dsp54] FRAME-SNAPSHOT-PROBE #%u dsp=%llu host=%llu "
                      "rtc=%llu ft_next=%llu epoch_ft_next=%llu "
                      "ft_cur=%ld ft_last_cur=%ld mode=%04x desc=%04x\n",
                      ++frame_snap_trace_n,
                      (unsigned long long)(clk.dsp_steps),
                      (unsigned long long)g_host_cycle,
                      (unsigned long long)(clk.rtc_mono),
                      (unsigned long long)ft_next,
                      (unsigned long long)g_ctsi_epoch.ft_next_snapshot,
                      ft_cur, ft_last_cur,
                      g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00acu) : 0u,
                      g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194cu) : 0u);
          }
#endif
          if (g_hot_env.ctsi_counter_immediate_reload &&
              g_ctsi_counter_immediate_frame_pending && ft_next) {
              uint64_t old_frame_deadline = ft_next;
              ft_next = g_ctsi_counter_immediate_frame_deadline;
              g_ctsi_counter_immediate_frame_pending = 0;
              fprintf(stderr,
                      "[dsp54] CTSI-COUNTER immediate-frame-commit "
                      "host=%llu old_deadline=%llu new_deadline=%llu "
                      "ft_qs=%u\n",
                      (unsigned long long)clk.rtc_mono,
                      (unsigned long long)old_frame_deadline,
                      (unsigned long long)ft_next, (unsigned)ft_qs);
          }
          /* The shared timer owns one active terminal across reload-period
           * changes. Separate-clock probes below retain their own phase and
           * never move the immutable BTS clock. */
          /* A cadence change is already visible at the CTSI/COBBA boundary:
           * ft_cur comes from the programmed frame length or the physical P03
           * receive-block clock.  Do not consult the resident's private
           * capture-state flag to decide whether the peripheral retunes. */
          /* P0E and P03/P04 select the reload period/source for the next
           * terminal; they do not restart an already-running shared count.
           * Explicit separate-clock experiments may still re-arm their own
           * producer on a genuine long/32-qs domain crossing below. */
          if (ft_last_cur && ft_cur != ft_last_cur && ft_next && g_dsp &&
              ctsi_frame_clock_domain_changed(
                  (uint64_t)ft_last_cur, (uint64_t)ft_cur,
                  (uint64_t)(g_slottimer_scale > 0
                                 ? g_slottimer_scale : 12))) {
              if (g_hot_env.ctsi_unified && g_ctsi_epoch.unified_valid) {
                  /* One local CTSI epoch owns both the long GSM-frame
                   * compare and the short COBBA block cadence.  A mode
                   * change must not re-anchor the frame compare at host
                   * ``now``; only the block-side deadline is allowed to
                   * start from this transition. */
                  uint64_t block_period = 32u * (uint64_t)
                      (g_slottimer_scale > 0 ? g_slottimer_scale : 12);
                  uint64_t frame_period =
                      g_ctsi_epoch.unified_frame_period_cycles
                          ? g_ctsi_epoch.unified_frame_period_cycles
                          : ctsi_free_frame_period_cycles();
                  if ((uint64_t)ft_cur <= block_period) {
                      ctsi_candidate_frame_set(now, &ft_next,
                                               g_host_cycle + (uint64_t)ft_cur,
                                               "unified-block-arm");
                  } else {
                      g_ctsi_epoch.unified_frame_period_cycles = frame_period;
                      g_ctsi_epoch.unified_frame_next = ctsi_frame_roll_strict(
                          g_ctsi_epoch.unified_frame_next, g_host_cycle,
                          frame_period);
                      ctsi_candidate_frame_set(now, &ft_next,
                                               g_ctsi_epoch.unified_frame_next,
                                               "unified-frame-restore");
                  }
                  ++g_ctsi_epoch.unified_generation;
              } else if (g_hot_env.ctsi_freeframe && g_ctsi_free_frame_valid) {
                  /* The shared historical deadline changes units when RX
                   * switches between the 5000-qs frame cadence and 32-qs
                   * FIFO blocks.  Keep the local frame compare untouched;
                   * only the block-side deadline is restarted here. */
                  uint64_t block_period = (uint64_t)ft_cur;
                  if (ft_cur <= (long)(32u * (g_slottimer_scale > 0
                                              ? g_slottimer_scale : 12))) {
                      ctsi_candidate_frame_set(now, &ft_next,
                                               g_host_cycle + block_period,
                                               "freeframe-block-arm");
                  } else {
                      uint64_t frame_period = ctsi_free_frame_period_cycles();
                      g_ctsi_free_frame_next = ctsi_frame_roll_strict(
                          g_ctsi_free_frame_next, g_host_cycle, frame_period);
                      ctsi_candidate_frame_set(now, &ft_next,
                                               g_ctsi_free_frame_next,
                                               "freeframe-frame-restore");
                  }
                  ++g_ctsi_free_frame_generation;
              } else if (g_hot_env.ctsi_persist_frame &&
                  g_ctsi_persist_frame_valid) {
                  ctsi_candidate_frame_set(now, &ft_next,
                                           ctsi_frame_roll_strict(
                                               ft_next, g_host_cycle,
                                               (uint64_t)ft_cur),
                                           "frame-persist-retune");
              } else {
                  /* P03/P04 select between the shared 32-qs receive-block
                   * source and the programmed P0E frame source.  A source
                   * change transfers the terminal to the newly selected
                   * divider; carrying the almost-expired block terminal into
                   * the 5,000-qs domain produces a spurious early INT0 and
                   * phase-locks the following P10/P0F acquisition attempts.
                   * Restart from this external clock-selection edge only.
                   * No resident PC/RAM/descriptor or BTS time participates,
                   * and the edge does not manufacture an interrupt. */
                  ctsi_candidate_frame_set(now, &ft_next,
                                           g_host_cycle + (uint64_t)ft_cur,
                                           "source-domain-commit");
              }
          }
          ft_last_cur = ft_cur;
          /* CTSI derives its frame clock from the 13 MHz clock while the DSP
           * runs. CCONT register 6 bit 1 enables the separate RTC; using it
           * as a CTSI gate starves 7110's receive producer. RX admission below
           * controls INT0 delivery without stopping the shared counter. */
          if (ft_on && g_dsp_run) {
              if (ft_next == 0) {
                  if (g_ctsi_epoch.unified_valid &&
                      g_ctsi_epoch.unified_phase_valid &&
                      ft_cur == (long)g_ctsi_epoch.unified_frame_period_cycles) {
                      uint64_t period = g_ctsi_epoch.unified_frame_period_cycles;
                      g_ctsi_epoch.unified_frame_next = ctsi_frame_roll_strict(
                          g_ctsi_epoch.unified_frame_next, g_host_cycle,
                          period);
                      ctsi_candidate_frame_set(now, &ft_next,
                                               g_ctsi_epoch.unified_frame_next,
                                               "unified-frame-arm");
                      ++g_ctsi_epoch.unified_generation;
                  } else if (g_hot_env.ctsi_freeframe && g_ctsi_free_frame_valid &&
                      ft_cur == (long)ctsi_free_frame_period_cycles()) {
                      g_ctsi_free_frame_next = ctsi_frame_roll_strict(
                          g_ctsi_free_frame_next, g_host_cycle,
                          ctsi_free_frame_period_cycles());
                      ctsi_candidate_frame_set(now, &ft_next,
                                               g_ctsi_free_frame_next,
                                               "freeframe-frame-arm");
                  } else {
                      ctsi_candidate_frame_set(now, &ft_next,
                                               g_host_cycle + (unsigned long long)ft_cur,
                                               "frame-arm");
                  }
              }
              /* Diagnostic-only timing discriminator.  After the serving
               * command is posted, the resident enters a mode-10 setup
               * window before its first xCCH mode-2 capture.  Delay that
               * local CTSI deadline by a supplied number of quarter-symbols
               * without moving the immutable BTS cursor.  This tests whether
               * the first post-SCH window is simply opening before the next
               * scheduled B opportunity; production leaves the value zero. */
              if (g_hot_env.bts_xcch_delay_qs ||
                  g_hot_env.ctsi_eventbank_boundary_reset) {
                  uint16_t timer_mode = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0xffffu;
                  CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(rf);
                  if (!bts_xcch_delay_applied && g_hot_env.bts_xcch_delay_qs &&
                      dsp54_diag_rf_bts_timeline() && cobba_rf_xcch_pending(&cobba_owner8) &&
                      !g_ctsi_persist_frame_valid &&
                      timer_mode == 10u && ft_last_mode != 10u &&
                      dsp54_diag_data_peek(g_dsp, 0x1836u) == 0x0050u) {
                      uint64_t old_deadline = ft_next;
                      ctsi_candidate_frame_set(now, &ft_next,
                          ft_next + g_hot_env.bts_xcch_delay_qs * 12u,
                          "frame-bts-xcch-delay");
                      bts_xcch_delay_applied = 1;
                      if (g_rflog || g_fcchpairtrace)
                          fprintf(stderr,
                                  "[dsp54] BTS-XCCH-DELAY qs=%llu deadline=%llu->%llu "
                                  "host=%llu mode=%04x cfg=%04x airfn=%u\n",
                                  (unsigned long long)g_hot_env.bts_xcch_delay_qs,
                                  (unsigned long long)old_deadline,
                                  (unsigned long long)ft_next,
                                  (unsigned long long)g_host_cycle, timer_mode,
                                  dsp54_diag_data_peek(g_dsp, 0x1836u),
                                  dsp54_diag_rf_last_frame());
                  }
                  /* Boundary-only event-bank probe.  The ROM's first mode-2
                   * INT2 can arrive with the mode-10 cursor still at index 7;
                   * its walker then pre-increments to index 8 and reads the
                   * word after the DROM delay table.  If channel installation
                   * commits a fresh CTSI event bank here, the reset must be
                   * visible before that first expiry.  Keep this opt-in and
                   * never infer the production contract from the poke. */
                  {
                      static int boundary_reset_done;
                      if (g_hot_env.ctsi_eventbank_boundary_reset &&
                          !boundary_reset_done && dsp54_diag_rf_bts_timeline() &&
                          timer_mode == 2u && ft_last_mode != 2u && g_dsp &&
                          dsp54_diag_data_peek(g_dsp, 0x194Cu) == 0x0040u) {
                          uint16_t old_idx = dsp54_diag_data_peek(g_dsp, 0x19FEu);
                          uint16_t old_limit = dsp54_diag_data_peek(g_dsp, 0x19FFu);
                          uint16_t old_state = dsp54_diag_data_peek(g_dsp, 0x195Bu);
                          if ((old_state & 0x0200u) && old_idx >= 0x0007u) {
                              boundary_reset_done = 1;
                              dsp54_diag_data_poke(g_dsp, 0x19FEu, 0x0000u);
                              fprintf(stderr,
                                      "[dsp54] CTSI-EVENTBANK-BOUNDARY-RESET "
                                      "mode=%04x desc=%04x prev_mode=%04x "
                                      "idx=%04x limit=%04x state=%04x -> idx=0000 "
                                      "rtc=%llu host=%llu local=%04x/%04x/%04x/%04x "
                                      "ft_deadline=%llu\n",
                                      timer_mode,
                                      dsp54_diag_data_peek(g_dsp, 0x194Cu),
                                      ft_last_mode, old_idx, old_limit, old_state,
                                      (unsigned long long)clk.rtc_mono,
                                      (unsigned long long)g_host_cycle,
                                      dsp54_diag_data_peek(g_dsp, 0x0913u),
                                      dsp54_diag_data_peek(g_dsp, 0x0914u),
                                      dsp54_diag_data_peek(g_dsp, 0x0915u),
                                      dsp54_diag_data_peek(g_dsp, 0x0916u),
                                      (unsigned long long)ft_next);
                          }
                      }
                  }
                  ft_last_mode = timer_mode;
              }
              /* Separate COBBA producer clock discriminator.  Port 0x03 is
               * the physical RX/DMA gate; once asserted, 32-qs blocks mature
               * from their own absolute deadline across the mode 0x0A -> 2
               * transition.  The long frame/event deadline below is left
               * untouched, so this branch cannot re-anchor CTSI time. */
                  Dsp54RfBlockAdvance rf_block_advance = { 0 };
                  if (!rom6_timed_output && rx_block_clock &&
                      !g_hot_env.ctsi_rx_block_async &&
                      dsp54_bridge_rf_block_deadline_advance_due(
                          bridge, clk.rtc_mono,
                          DSP54_RF_BLOCK_SERVICE_TICK,
                          &rf_block_advance)) {
                  rx_block_gates.due = 1u;
                  uint64_t block_deadline = rf_block_advance.deadline;
                  uint64_t block_events = rf_block_advance.events;
                  uint64_t elapsed_qs = rf_block_advance.elapsed_qs;
                  ++g_rf_block_generation;
                  dsp54_bridge_rf_schedule_edge(bridge,
                      rf_block_advance.reason, rf_block_advance.before,
                      g_host_cycle, clk.rtc_mono, now.dsp_steps,
                      block_deadline, block_events, 1);
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                  same_tick_rf_block = 1;
#endif
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                  rf_edge_total += block_events;
                  rf_delivered_total++;
                  rf_collapsed_total += block_events - 1u;
#endif
                  int producer_claimed = 0;
                  int live_edge_hidden = 0;
                  if (rf->radio.on && g_rxstream_on) {
                      CobbaRfOwner producer_owner =
                          cobba_rf_owner_from_state(rf);
                      Dsp54Pa09LiveEdgeFifoState live_before;
                      Dsp54RfProducerOwnership ownership;
                      Dsp54RfProducerResult admission_result = { 0 };
                      Dsp54RfProducerRequest producer = {
                          .plan = dsp54_rf_producer_plan(
                              DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE,
                              0, 0, 0),
                          .channel = c54x_rf_channel(rf),
                          .elapsed_qs = elapsed_qs,
                          .host_cycle = g_host_cycle,
                          .rtc_mono = clk.rtc_mono,
                          .dsp_steps = now.dsp_steps,
                          .consumed_deadline = block_deadline,
                          .consumed_events = block_events,
                          .consumed_valid = 1u,
                      };
                      dsp54_bridge_pa09_live_edge_fifo_snapshot(
                          bridge, &producer_owner, &live_before);
                      bridge->pa09_compare.live_edge_block_hidden = 0u;
                      ownership = dsp54_bridge_rf_emit_producer(
                          bridge, &producer_owner, &producer, rx_block_gates);
                      producer_claimed = ownership !=
                          DSP54_RF_PRODUCER_PHYSICAL;
                      if (ownership == DSP54_RF_PRODUCER_PHYSICAL) {
                          (void)dsp54_bridge_pa09_live_edge_admit_block(
                              bridge, now, g_host_cycle, &producer_owner,
                              producer.channel, &live_before,
                              &admission_result);
                          live_edge_hidden = bridge->pa09_compare.
                              live_edge_block_hidden != 0u;
                      }
                      rf_window_note_block((unsigned)block_events);
                  }
                  ctsi_rx_block_note_delivery(clk.rtc_mono);
                  if (!producer_claimed && !live_edge_hidden)
                      ctsi_int0_deliver(now, "rf-block", block_events);
                  ctsi_rx_edge_ledger_block(now, rf, "frame-executor",
                                             block_deadline,
                                             g_rf_block_next,
                                             block_events);
                  p0000_window_block(now, rf, "frame-executor",
                                     block_deadline,
                                     g_rf_block_next,
                                     block_events);
              }
              if (g_host_cycle >= ft_next) {
                  if (g_fcchpairtrace &&
                      g_ctsi_sch_phase_join.pending_service) {
                      CobbaRfContractState phase_rf;
                      dsp54_diag_rf_contract_state(&phase_rf);
                      g_ctsi_sch_phase_join.pending_service = 0;
                      g_ctsi_sch_phase_join.serviced_host = g_host_cycle;
                      g_ctsi_sch_phase_join.serviced_master_qs =
                          phase_rf.master_qs;
                      fprintf(stderr,
                              "[dsp54] CTSI-SCH-PHASE service gen=%llu "
                              "programmed_deadline=%llu current_deadline=%llu "
                              "service_host=%llu lateness=%llu "
                              "service_tick=%llu service_subtick=%llu "
                              "master_cycle=%llu master_qs=%llu "
                              "air_qs=%llu air_fn=%u air_pos=%u mode=%04x "
                              "desc=%04x\n",
                              (unsigned long long)g_ctsi_sch_phase_join.generation,
                              (unsigned long long)
                                  g_ctsi_sch_phase_join.programmed_deadline,
                              (unsigned long long)ft_next,
                              (unsigned long long)g_host_cycle,
                              (unsigned long long)
                                  (g_host_cycle >= ft_next
                                       ? g_host_cycle - ft_next : 0u),
                              (unsigned long long)(g_host_cycle / 12u),
                              (unsigned long long)(g_host_cycle % 12u),
                              (unsigned long long)phase_rf.master_cycle,
                              (unsigned long long)phase_rf.master_qs,
                              (unsigned long long)(phase_rf.master_qs +
                                  (uint64_t)phase_rf.bts_phase_qs),
                              phase_rf.frame, phase_rf.pos,
                              dsp54_diag_data_peek(g_dsp, 0x00ACu),
                              dsp54_diag_data_peek(g_dsp, 0x194Cu));
                  }
                  /* Shadow/commit discriminator: a post-install 0x994F
                   * compare becomes active at the first long handset-frame
                   * boundary after the ROM write.  The commit uses the
                   * boundary timestamp, not the host time at which this
                   * scheduler happens to service the edge, and leaves the
                   * event cursor/ROM state untouched.  Short 32-qs FIFO
                   * edges are deliberately not activation edges. */
                  if (g_hot_env.ctsi_shadow_commit &&
                      g_ctsi_shadow_pending &&
                      g_ctsi_shadow_program_host < clk.rtc_mono &&
                      (uint64_t)ft_cur >
                          32u * (uint64_t)(g_slottimer_scale > 0
                                               ? g_slottimer_scale : 12)) {
                      uint64_t commit_host = ft_next;
                      uint64_t shadow_ticks = g_ctsi_shadow_value
                                            ? (uint64_t)g_ctsi_shadow_value
                                            : 1u;
                      uint64_t old_active_deadline = g_slottimer_deadline;
                      uint64_t active_deadline =
                          commit_host + shadow_ticks *
                          (uint64_t)(g_slottimer_scale > 0
                                         ? g_slottimer_scale : 12);
                      CobbaRfContractState shadow_rf;
                      dsp54_diag_rf_contract_state(&shadow_rf);
                      g_slottimer_deadline = active_deadline;
                      g_slottimer_qs = (uint32_t)shadow_ticks;
                      g_bc->ctsi_port0f_active_value = g_ctsi_shadow_value;
                      g_bc->ctsi_port0f_active_phasebank = 0;
                      g_ctsi_shadow_active_generation =
                          g_ctsi_shadow_bank_generation;
                      g_ctsi_shadow_pending = 0;
                      ++g_ctsi_shadow_commit_n;
                      fprintf(stderr,
                              "[dsp54] CTSI-SHADOW commit #%u host=%llu "
                              "edge=%llu p0f_gen=%llu shadow_gen=%llu "
                              "epoch=%llu value=%04x ticks=%llu "
                              "active_deadline=%llu old_active=%llu "
                              "air=%u/t3=%u/pos=%u/%c mode=%04x desc=%04x\n",
                              g_ctsi_shadow_commit_n,
                              (unsigned long long)clk.rtc_mono,
                              (unsigned long long)commit_host,
                              (unsigned long long)g_ctsi_shadow_program_generation,
                              (unsigned long long)g_ctsi_shadow_active_generation,
                              (unsigned long long)g_ctsi_shadow_program_epoch,
                              g_ctsi_shadow_value,
                              (unsigned long long)shadow_ticks,
                              (unsigned long long)active_deadline,
                              (unsigned long long)old_active_deadline,
                              shadow_rf.frame, shadow_rf.frame % 51u,
                              shadow_rf.pos,
                              shadow_rf.burst ? shadow_rf.burst : '-',
                              dsp54_diag_data_peek(g_dsp, 0x00ACu),
                              dsp54_diag_data_peek(g_dsp, 0x194Cu));
                  }
                  /* Release the single queued pre-SCH compare at the first
                   * descriptor-0040 frame edge.  Setting its deadline to the
                   * current host cycle lets the normal p0F expiry block below
                   * deliver the queued event in this same tick; no ROM/RAM
                   * cursor or BTS state is modified by the probe. */
                  if (g_hot_env.ctsi_hold_presch_compare &&
                      g_ctsi_presch_compare_held &&
                      !g_ctsi_presch_compare_released &&
                      dsp54_diag_rf_bts_timeline() &&
                      dsp54_diag_data_peek(g_dsp, 0x00ACu) == 0x0002u &&
                      dsp54_diag_data_peek(g_dsp, 0x194Cu) == 0x0040u) {
                      g_ctsi_presch_compare_held = 0;
                      g_ctsi_presch_compare_released = 1;
                      g_slottimer_qs = g_ctsi_presch_compare_qs;
                      g_slottimer_deadline = g_host_cycle;
                      fprintf(stderr,
                              "[dsp54] CTSI-HOLD-PRESCH release host=%llu "
                              "queued_deadline=%llu qs=%u mode=%04x desc=%04x "
                              "idx=%04x limit=%04x local=%04x/%04x/%04x/%04x "
                              "air=%u/%u/%c\n",
                              (unsigned long long)g_host_cycle,
                              (unsigned long long)g_ctsi_presch_compare_deadline,
                              (unsigned)g_ctsi_presch_compare_qs,
                              dsp54_diag_data_peek(g_dsp, 0x00ACu),
                              dsp54_diag_data_peek(g_dsp, 0x194Cu),
                              dsp54_diag_data_peek(g_dsp, 0x19FEu),
                              dsp54_diag_data_peek(g_dsp, 0x19FFu),
                              dsp54_diag_data_peek(g_dsp, 0x0913u),
                              dsp54_diag_data_peek(g_dsp, 0x0914u),
                              dsp54_diag_data_peek(g_dsp, 0x0915u),
                              dsp54_diag_data_peek(g_dsp, 0x0916u),
                              dsp54_diag_rf_last_frame(), dsp54_diag_rf_last_pos(),
                              dsp54_diag_rf_last_burst() ? dsp54_diag_rf_last_burst() : '-');
                  }
                  /* P03 withdraws only the COBBA FIFO producer.  It masks
                   * a selected 32-qs block edge, but the independent long
                   * CTSI frame compare keeps ticking while RX is closed:
                   * that tick is L1 timekeeping the fw scheduler is
                   * calibrated on.  The tick is withheld only while a
                   * McBSP0 codec transfer is in flight (SPC0 RRST): vec16
                   * and vec20 share the 33B4 FIR engine with no ownership
                   * check, so ticking into a tone-armed FIR re-enters it
                   * and wedges the DSP.  All three inputs (selected period,
                   * P03 gate, McBSP SPC) are peripheral-boundary state; no
                   * resident mode/descriptor/PC state participates. */
                  {
                      static unsigned p03_capture_hold_n;
                      static int p03_capture_hold_trace_init;
                      static uint64_t p03_capture_hold_trace_after;
                      if (!p03_capture_hold_trace_init) {
                          const char *after = getenv(
                              "DSP54_CTSI_P03_CAPTURE_HOLD_TRACE_AFTER");
                          p03_capture_hold_trace_after = after && *after
                              ? strtoull(after, NULL, 0) : 0u;
                          p03_capture_hold_trace_init = 1;
                      }
                      /* P03 has withdrawn the finite FIFO transaction while
                       * the external 0834/01F4 phase-bank capture profile
                       * remains selected. Advance the shared compare silently
                       * until the next physical P03 arm; no resident
                       * mode/count/descriptor participates. */
                      if (!g_rxstream_on && g_bc->ctsi_rx_frame_hold) {
                          ctsi_candidate_frame_set(now, &ft_next,
                              ctsi_frame_roll_strict(
                                  ft_next, g_host_cycle, (uint64_t)ft_cur),
                              "p03-capture-hold");
                          if (g_hot_env.ctsi_p03_capture_hold_trace &&
                              g_host_cycle >= p03_capture_hold_trace_after &&
                              p03_capture_hold_n++ < 64u)
                              fprintf(stderr,
                                      "[dsp54] CTSI-P03-CAPTURE-HOLD "
                                      "host=%llu next=%llu p0f=%04x/%04x "
                                      "bank=%u/%u\n",
                                      (unsigned long long)g_host_cycle,
                                      (unsigned long long)ft_next,
                                      g_bc->ctsi_port0f_active_value,
                                      g_ctsi_port0f_last_write,
                                      (unsigned)g_bc->ctsi_port0f_active_phasebank,
                                      (unsigned)g_bc->ctsi_port0f_phasebank_selected);
                          goto frame_tick_done;
                      }
                  }
                  if (!ctsi_frame_terminal_deliverable(
                          (uint64_t)ft_cur, g_rxstream_on != 0,
                          (uint64_t)(g_slottimer_scale > 0
                                         ? g_slottimer_scale : 12)) ||
                      ctsi_frame_serial_hold(
                          (uint64_t)ft_cur, g_rxstream_on != 0,
                          (uint64_t)(g_slottimer_scale > 0
                                         ? g_slottimer_scale : 12),
                          g_dsp && dsp54_serial_rx_enabled(g_dsp, 0u))) {
                      if (g_hot_env.ctsi_unified && g_ctsi_epoch.unified_valid) {
                          uint64_t period =
                              g_ctsi_epoch.unified_frame_period_cycles
                                  ? g_ctsi_epoch.unified_frame_period_cycles
                                  : ctsi_free_frame_period_cycles();
                          g_ctsi_epoch.unified_frame_period_cycles = period;
                          g_ctsi_epoch.unified_frame_next = ctsi_frame_roll_strict(
                              g_ctsi_epoch.unified_frame_next, g_host_cycle,
                              period);
                          ctsi_candidate_frame_set(now, &ft_next,
                                                   g_ctsi_epoch.unified_frame_next,
                                                   "unified-capture-stop");
                          ++g_ctsi_epoch.unified_generation;
                      } else if (g_hot_env.ctsi_freeframe &&
                          g_ctsi_free_frame_valid) {
                          /* RX closure ends only the block clock.  The
                           * local GSM-frame compare remains alive and will
                           * be restored when the scheduler returns to its
                           * 5000-qs cadence. */
                          ctsi_candidate_frame_set(now, &ft_next, 0,
                                                   "freeframe-capture-stop");
                      } else if (g_hot_env.ctsi_persist_frame &&
                          g_ctsi_persist_frame_valid) {
                          /* RX disable has already withdrawn INT0 at the
                           * port-3 boundary.  Keep the free-running local
                           * phase, consume this compare quietly, and do not
                           * manufacture a catch-up block or a new host-time
                           * epoch. */
                          ctsi_candidate_frame_set(now, &ft_next,
                                                   ctsi_frame_roll_strict(
                                                       ft_next, g_host_cycle,
                                                       (uint64_t)ft_cur),
                                                   "frame-persist-quiet");
                      } else {
                          /* P03 withdraws the COBBA FIFO/INT0 consumer; it
                           * does not stop or clear the shared CTSI counter.
                           * Consume the masked terminal on the existing
                           * absolute grid so the next receive window sees
                           * the FCCH-installed epoch instead of a host-now
                           * re-arm. */
                          ctsi_candidate_frame_set(now, &ft_next,
                                                   ctsi_frame_roll_strict(
                                                       ft_next, g_host_cycle,
                                                       (uint64_t)ft_cur),
                                                   "frame-rx-gate-roll");
                      }
                      goto frame_tick_done;
                  }
                  /*
                   * INT0 is level-latched, while COBBA can hold the next block in
                   * its FIFO.  Assert it even while vec16 is active: IFR retains
                   * the request and the queued block is consumed after RETE.
                   */
                  uint64_t events;
                  uint64_t deadline_before = ft_next;
                  if (g_ctsi_epoch.unified_valid &&
                      g_ctsi_epoch.unified_phase_valid &&
                      ft_cur == (long)g_ctsi_epoch.unified_frame_period_cycles) {
                      uint64_t period = g_ctsi_epoch.unified_frame_period_cycles;
                      uint64_t frame_deadline = g_ctsi_epoch.unified_frame_next;
                      if (!frame_deadline || frame_deadline > g_host_cycle)
                          frame_deadline = ft_next;
                      events = 1u + (g_host_cycle - frame_deadline) / period;
                      g_ctsi_epoch.unified_frame_next = frame_deadline +
                                                        events * period;
                      ctsi_candidate_frame_set(now, &ft_next,
                                               g_ctsi_epoch.unified_frame_next,
                                               "unified-frame-expiry");
                      ++g_ctsi_epoch.unified_generation;
                  } else if (g_hot_env.ctsi_freeframe &&
                      g_ctsi_free_frame_valid &&
                      ft_cur == (long)ctsi_free_frame_period_cycles()) {
                      uint64_t period = ctsi_free_frame_period_cycles();
                      if (g_ctsi_free_frame_next != ft_next)
                          g_ctsi_free_frame_next = ft_next;
                      events = 1u + (g_host_cycle -
                                     g_ctsi_free_frame_next) / period;
                      g_ctsi_free_frame_next += events * period;
                      ctsi_candidate_frame_set(now, &ft_next,
                                               g_ctsi_free_frame_next,
                                               "freeframe-expiry");
                      ++g_ctsi_free_frame_generation;
                  } else {
                      events = 1u + (g_host_cycle - ft_next) /
                               (uint64_t)ft_cur;
                      ctsi_candidate_frame_set(now, &ft_next,
                          ft_next + events * (uint64_t)ft_cur,
                          "frame-expiry");
                  }
                  if (g_hot_env.ctsi_port0e_shadow_reload &&
                      g_ctsi_port0e_shadow_pending &&
                      (uint64_t)ft_cur >
                          32u * (uint64_t)(g_slottimer_scale > 0
                                               ? g_slottimer_scale : 12)) {
                      if (g_ctsi_port0e_shadow_edges > events)
                          g_ctsi_port0e_shadow_edges -= (unsigned)events;
                      else
                          g_ctsi_port0e_shadow_edges = 0;
                      if (!g_ctsi_port0e_shadow_edges) {
                          uint64_t new_period =
                              ((uint64_t)g_ctsi_port0e_shadow_value + 1u) *
                              (uint64_t)(g_slottimer_scale > 0
                                             ? g_slottimer_scale : 12);
                          uint64_t commit_edge = deadline_before +
                              (events - 1u) * (uint64_t)ft_cur;
                          uint64_t new_deadline = commit_edge + new_period;
                          CobbaRfContractState shadow_rf;
                          while (new_deadline <= g_host_cycle)
                              new_deadline += new_period;
                          g_slottimer_framelen = g_ctsi_port0e_shadow_value;
                          ft_last_cur = (long)new_period;
                          ctsi_candidate_frame_set(now, &ft_next, new_deadline,
                                                   "p0e-shadow-commit");
                          dsp54_diag_rf_contract_state(&shadow_rf);
                          fprintf(stderr,
                                  "[dsp54] CTSI-P0E-SHADOW commit gen=%u "
                                  "host=%llu edge=%llu value=%04x period=%llu "
                                  "next=%llu air=%u/%u/%c\n",
                                  g_ctsi_port0e_shadow_generation,
                                  (unsigned long long)g_host_cycle,
                                  (unsigned long long)commit_edge,
                                  g_ctsi_port0e_shadow_value,
                                  (unsigned long long)new_period,
                                  (unsigned long long)new_deadline,
                                  shadow_rf.frame, shadow_rf.pos,
                                  shadow_rf.burst ? shadow_rf.burst : '-');
                          g_ctsi_port0e_shadow_pending = 0;
                      }
                  }
                  /* An already-short shared executor can hand its next phase
                   * to the independent 32-qs producer.  Deferred long P0F
                   * profiles are transferred by the P0F one-shot expiry,
                   * not by this distinct frame-timer terminal. */
                  if (!rom6_timed_output &&
                      g_hot_env.ctsi_rx_block_clock && g_rxstream_on &&
                      !rx_block_clock && ft_qs == 32u) {
                      Dsp54RfScheduleSnapshot rf_before =
                          dsp54_bridge_rf_schedule_snapshot(bridge);
                      dsp54_bridge_rf_block_deadline_set(bridge, ft_next);
                      dsp54_bridge_rf_schedule_edge(bridge,
                          DSP54_RF_SCHEDULE_REASON_SHARED_FRAME_HANDOFF,
                          rf_before, g_host_cycle, clk.rtc_mono,
                          now.dsp_steps, 0u, 0u, 0);
                  }
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                  rf_edge_total += events;
                  rf_delivered_total++;
                  rf_collapsed_total += events - 1u;
#endif
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                  /* Bounded post-acquisition timing ledger. This is an
                   * observation of the local CTSI deadline beside the
                   * immutable BTS cursor; it never changes either clock and
                   * is disabled without an environment read on this path. */
                  if (g_hot_env.ctsi_ledger && ctsi_ledger_n < 512u &&
                      dsp54_diag_rf_bts_timeline()) {
                      CobbaRfContractState ctsi_led;
                      dsp54_diag_rf_contract_state(&ctsi_led);
                      if (ctsi_led.bts_locked) {
                          fprintf(stderr,
                                  "[dsp54] CTSILEDGER fire#%u host=%llu events=%llu "
                                  "ft_qs=%u ft_cur=%ld deadline=%llu->%llu "
                                  "mode=%04x desc=%04x local=%04x/%04x/%04x/%04x "
                                  "air=%u/%u/%c master_qs=%llu\n",
                                  ++ctsi_ledger_n,
                                  (unsigned long long)g_host_cycle,
                                  (unsigned long long)events, (unsigned)ft_qs,
                                  ft_cur, (unsigned long long)deadline_before,
                                  (unsigned long long)ft_next,
                                  dsp54_diag_data_peek(g_dsp, 0x00acu),
                                  dsp54_diag_data_peek(g_dsp, 0x194cu),
                                  dsp54_diag_data_peek(g_dsp, 0x0913u),
                                  dsp54_diag_data_peek(g_dsp, 0x0914u),
                                  dsp54_diag_data_peek(g_dsp, 0x0915u),
                                  dsp54_diag_data_peek(g_dsp, 0x0916u),
                                  ctsi_led.frame, ctsi_led.pos,
                                  ctsi_led.burst ? ctsi_led.burst : '-',
                                  (unsigned long long)ctsi_led.master_qs);
                      }
                  }
#endif
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                  CobbaRfContractState rf_before, rf_after;
#endif
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                  CobbaRfContractState ctsi_irq_rf;
                  Dsp54Status ctsi_irq_before, ctsi_irq_after;
                  int ctsi_irq_trace = 0;
                  if (g_hot_env.ctsi_ledger &&
                      ctsi_irq_ledger_n < 512u &&
                      dsp54_diag_rf_bts_timeline()) {
                      dsp54_diag_rf_contract_state(&ctsi_irq_rf);
                      if (ctsi_irq_rf.bts_locked) {
                          uint16_t irq_mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
                          uint16_t irq_desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
                          int irq_xcch = irq_mode == 2u && irq_desc == 0x0050u;
                          ctsi_irq_trace = irq_xcch
                                         ? ctsi_xcch_irq_ledger_n < 128u
                                         : ctsi_irq_ledger_n < 128u;
                          dsp54_diag_status(g_dsp, &ctsi_irq_before);
                      }
                  }
#endif
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                  int hwtrace_block = 0;
                  int hwtrace_xcch_block = 0;
#endif
                  /* A 32-qs deadline is the COBBA FIFO producer even in the
                   * proven acquisition path; only the long local-frame
                   * deadline is a CTSI frame source. */
                  const char *int0_source = ft_qs == 32u
                                           ? "rf-block" : "ctsi-frame";
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                  int p0032_trace =
                      g_hot_env.rx_admission_trace &&
                      g_port4_latch == 0x0032u && g_rxstream_on &&
                      g_host_cycle >= rx_admission_trace_after &&
                      p0032_frame_trace_n < 32u;
                  Dsp54Status p0032_before;
                  if (p0032_trace) {
                      ++p0032_frame_trace_n;
                      dsp54_diag_status(g_dsp, &p0032_before);
                      fprintf(stderr,
                              "[dsp54] P0032-FRAME-FIRE host=%llu "
                              "deadline=%llu next=%llu events=%llu "
                              "ft_qs=%u rx_block=%u rf_next=%llu "
                              "p0f_deadline=%llu p03=%04x\n",
                              (unsigned long long)g_host_cycle,
                              (unsigned long long)deadline_before,
                              (unsigned long long)ft_next,
                              (unsigned long long)events,
                              (unsigned)ft_qs, (unsigned)rx_block_clock,
                              (unsigned long long)g_rf_block_next,
                              (unsigned long long)g_slottimer_deadline,
                              g_port3_latch);
                  }
#endif
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                  if (g_hwtrace && rf->radio.on) {
                      dsp54_diag_rf_contract_state(&rf_before);
                      uint16_t timer_mode = dsp54_diag_data_peek(g_dsp, 0xACu);
                      uint16_t timer_desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
                      int timer_xcch = timer_mode == 2u && timer_desc == 0x0050u;
                      unsigned *timer_quota = timer_xcch ? &g_hwtrace_xcch_timer_fire_n
                                                         : &g_hwtrace_timer_fire_n;
                      if (dsp54_diag_hwtrace_take(timer_quota)) {
                          fprintf(stderr,
                                  "[hwtrace] TIMER fire host=%llu dsp=%llu mcu=%llu "
                                  "events=%llu ft_qs=%u ft_cur=%ld deadline=%llu "
                                  "pc=%04x mode=%04x desc=%04x fn=%04x phase=%04x capture=%u ",
                                  (unsigned long long)g_host_cycle,
                                  (unsigned long long)clk.dsp_steps,
                                  (unsigned long long)clk.rtc_mono,
                                  (unsigned long long)events, (unsigned)ft_qs,
                                  ft_cur, (unsigned long long)ft_next,
                                  dsp54_diag_pc(), timer_mode, timer_desc,
                                  dsp54_diag_data_peek(g_dsp, 0x0913u),
                                  dsp54_diag_data_peek(g_dsp, 0x193Du), timer_xcch);
                          hwtrace_rf_state(&rf_before);
                          fprintf(stderr, "\n");
                      }
                      uint16_t block_mode = dsp54_diag_data_peek(g_dsp, 0xACu);
                      uint16_t block_desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
                      if (block_mode == 2u && block_desc == 0x0050u) {
                          if (dsp54_diag_hwtrace_take(&g_hwtrace_xcch_block_n)) {
                              hwtrace_block = 1;
                              hwtrace_xcch_block = 1;
                          }
                      } else if (dsp54_diag_hwtrace_take(&g_hwtrace_block_n)) {
                          hwtrace_block = 1;
                      }
                  }
#endif
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                  if (events > 1u && g_rflog && rf_clock_log_n++ < 256u)
                      fprintf(stderr,
                              "[rf] CLOCK collapsed=%llu totals edge=%llu delivered=%llu busy=%llu held=%llu collapsed=%llu\n",
                              (unsigned long long)(events - 1u),
                              (unsigned long long)rf_edge_total,
                              (unsigned long long)rf_delivered_total,
                              (unsigned long long)rf_busy_total,
                              (unsigned long long)rf_held_total,
                              (unsigned long long)rf_collapsed_total);
#endif
                  if (dsp54_fcch_inject_due(&g_hot_env, clk.dsp_steps) && rf) {
                      /* FCCH test-stimulus (see Dsp54HotEnv): arm before
                       * this edge's block clock so the forced tone is
                       * inside the words the DSP is about to read. */
                      CobbaRfOwner fcch_owner =
                          cobba_rf_owner_from_state(rf);
                      uint32_t qs = g_hot_env.fcch_inject_qs
                                  ? g_hot_env.fcch_inject_qs : 1024u;
                      cobba_rf_inject_fcch(&fcch_owner, qs,
                                           g_hot_env.fcch_inject_structured);
                      dsp54_fcch_inject_fired(&g_hot_env, clk.dsp_steps);
                  }
                  int diagnostic_block_claimed = 0;
                  if (!rom6_timed_output && rf->radio.on &&
                      g_rxstream_on && !rx_block_clock) {
                      /* COBBA's ADC/FIFO is clocked by the peripheral edge,
                       * not by PORTR, but port-3 bit0 is the receiver/DMA
                       * enable.  The BTS air clock continues while RX is
                       * closed; the handset must not accumulate synthetic
                       * FIFO words during boot/search gaps.  Advance across
                       * the complete elapsed hardware interval only for an
                       * armed receive window, retaining its newest 32 words. */
                      uint64_t elapsed_qs = events * (uint64_t)ft_qs;
                      diagnostic_block_claimed =
                          dsp54_bridge_rf_produce_window_with_gates(
                          &cobba_owner, c54x_rf_channel(rf), elapsed_qs,
                          DSP54_RF_PRODUCER_TRIGGER_FRAME_EDGE,
                          rx_block_gates) == DSP54_RF_PRODUCER_DIAGNOSTIC_CLAIM;
                      rf_window_note_block((unsigned)events);
                      p0000_window_block(now, rf, "shared",
                                         deadline_before, ft_next, events);
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                      if (hwtrace_block) {
                          dsp54_diag_rf_contract_state(&rf_after);
                          fprintf(stderr,
                                  "[hwtrace] BLOCK host=%llu dsp=%llu mcu=%llu "
                                  "events=%llu elapsed_qs=%llu words=32 capture=%u ",
                                  (unsigned long long)g_host_cycle,
                                  (unsigned long long)clk.dsp_steps,
                                  (unsigned long long)clk.rtc_mono,
                                  (unsigned long long)events,
                                  (unsigned long long)elapsed_qs, hwtrace_xcch_block);
                          hwtrace_rf_state(&rf_before);
                          fprintf(stderr, " -> ");
                          hwtrace_rf_state(&rf_after);
                          fprintf(stderr, "\n");
                      }
#endif
                  }
                  /* INT0 is the final scheduler boundary: the timer expiry and
                   * COBBA FIFO fill above are complete before the external frame
                   * edge is asserted.  Keep the pre/post core status in the
                   * ledger so a held level (IFR remains set) is distinguishable
                   * from an immediately serviced edge (IFR clears and PC vectors).
                   * This is observation-only and stays outside the sample path. */
                  /* On supported RF topologies, PA09 compare expiry and
                   * sampled block-ready are separate events. Frame time
                   * advances above, but a frame expiry cannot duplicate the
                   * compare producer's INT0 for the same fresh block. */
                  int pa09_owns_block_int0 =
                      dsp54_bridge_pa09_scheduler_owned(bridge);
                  /* In the assigned immediate-capture profile
                   * (P04=0834/P0F=01F4 phase bank), COBBA's block strobe
                   * is the only vec16 source: while the DSP has closed
                   * the receiver (port 3 bit0 clear) after a finite
                   * window, a frame-paced strobe would still be consumed
                   * by the ISR as one 16-word FIFO block, walking the
                   * mode-2 output cursor past its buffer into the stack
                   * (5110 ROM4: [0xAF] underflows and [0xB1] reaches the
                   * saved callback pointer). Ownership belongs to the
                   * receive arm and survives P0F expiry and P03 close.
                   * Keep the frame compare running without a FIFO IRQ. */
                  int suppress_frame_int0 =
                      ft_qs > 32u && !strcmp(int0_source, "ctsi-frame") &&
                      (pa09_owns_block_int0 ||
                       (g_hot_env.ctsi_rx_block_suppress_frame_int0 &&
                        ((rx_block_clock && g_rxstream_on) ||
                         (!g_rxstream_on && bridge->rf_block_irq_owner))));
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                  uint64_t last_block_host =
                      ctsi_rx_block_last_delivery_host();
                  if (frame_expiry_trace_on &&
                      frame_expiry_trace_n < 256u &&
                      g_host_cycle >= frame_expiry_trace_after) {
                      fprintf(stderr,
                              "[dsp54] CTSI-FRAME-EXPIRY #%u host=%llu "
                              "deadline=%llu events=%llu next=%llu "
                              "ft_qs=%u ft_cur=%ld p03=%04x p04=%04x "
                              "p0f=%04x rx=%u rx_block=%u ccont_bit1=%u "
                              "source=%s suppress=%u pa09_owner=%u rf_block_next=%llu "
                              "rf_gen=%u prior_block_host=%llu "
                              "same_tick_block=%u collision=%u\n",
                              ++frame_expiry_trace_n,
                              (unsigned long long)g_host_cycle,
                              (unsigned long long)deadline_before,
                              (unsigned long long)events,
                              (unsigned long long)ft_next,
                              (unsigned)ft_qs, ft_cur,
                              g_port3_latch, g_port4_latch,
                              g_bc->ctsi_port0f_active_value,
                              (unsigned)(g_rxstream_on != 0),
                              (unsigned)(rx_block_clock != 0),
                              (unsigned)c54x_hub_ccont_frame_bit(ctx),
                              int0_source ? int0_source : "-",
                              (unsigned)(suppress_frame_int0 != 0),
                              (unsigned)(pa09_owns_block_int0 != 0),
                              (unsigned long long)g_rf_block_next,
                              g_rf_block_generation,
                              (unsigned long long)last_block_host,
                              (unsigned)(same_tick_rf_block != 0),
                              (unsigned)(same_tick_rf_block != 0 ||
                                  last_block_host == g_host_cycle));
                  }
#endif
                  if (suppress_frame_int0 || diagnostic_block_claimed) {
                      /* The long frame compare remains live and has already
                       * advanced above. The active block producer (or explicit
                       * diagnostic owner) supplies its own notification.
                       * Calling vec16 again here would request a second
                       * 32-word drain without another produced block. */
                      if (g_hot_env.ctsi_int0_source_trace && g_dsp &&
                          g_host_cycle >= g_hot_env.ctsi_int0_source_trace_after) {
                          static unsigned suppressed_trace_n;
                          /* Observe the host-side decision without consulting
                           * firmware-private state or changing IRQ delivery. */
                          if (suppressed_trace_n < 4096u) {
                              ++suppressed_trace_n;
                              fprintf(stderr,
                                      "[dsp54] INT0-SOURCE source=ctsi-frame "
                                      "suppressed=1 events=%llu host=%llu rtc=%llu\n",
                                      (unsigned long long)events,
                                      (unsigned long long)g_host_cycle,
                                      (unsigned long long)(clk.rtc_mono));
                          }
                      }
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                      if (ctsi_irq_trace)
                          ctsi_irq_after = ctsi_irq_before;
#endif
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                  } else if (g_hwtrace && rf->radio.on) {
                      uint16_t int0_mode = dsp54_diag_data_peek(g_dsp, 0xACu);
                      uint16_t int0_desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
                      int int0_xcch = int0_mode == 2u && int0_desc == 0x0050u;
                      unsigned *int0_quota = int0_xcch ? &g_hwtrace_xcch_int0_n
                                                        : &g_hwtrace_int0_n;
                      int int0_log = dsp54_diag_hwtrace_take(int0_quota);
                      Dsp54Status before, after;
                      if (int0_log)
                          dsp54_diag_status(g_dsp, &before);
                      ctsi_int0_deliver(now, int0_source, events);
                      if (int0_log) {
                          dsp54_diag_status(g_dsp, &after);
                          fprintf(stderr,
                                  "[hwtrace] INT0 host=%llu dsp=%llu mcu=%llu "
                                  "events=%llu mode=%04x desc=%04x capture=%u "
                                  "pre_pc=%04x post_pc=%04x pre_ifr=%04x post_ifr=%04x "
                                  "imr=%04x pre_st1=%04x post_st1=%04x "
                                  "pre_idle=%u post_idle=%u serviced=%u  before_ifr_known=%04x after_ifr_known=%04x",
                                  (unsigned long long)g_host_cycle,
                                  (unsigned long long)clk.dsp_steps,
                                  (unsigned long long)clk.rtc_mono,
                                  (unsigned long long)events, int0_mode, int0_desc,
                                  int0_xcch, before.pc, after.pc, before.ifr,
                                  after.ifr, after.imr, before.st1, after.st1,
                                  (unsigned)before.idle, (unsigned)after.idle,
                                  (unsigned)((after.ifr & 0x0001u) == 0), before.ifr_known, after.ifr_known);
                          hwtrace_rf_state(&rf_before);
                          fprintf(stderr, "\n");
                      }
#endif
                  } else {
                      ctsi_int0_deliver(now, int0_source, events);
                  }
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                  if (p0032_trace) {
                      Dsp54Status p0032_after;
                      dsp54_diag_status(g_dsp, &p0032_after);
                      fprintf(stderr,
                              "[dsp54] P0032-INT0 host=%llu "
                              "pc=%04x->%04x ifr=%04x->%04x imr=%04x "
                              "idle=%u->%u p03=%04x p0032_before_ifr_known=%04x p0032_after_ifr_known=%04x\n",
                              (unsigned long long)g_host_cycle,
                              p0032_before.pc, p0032_after.pc,
                              p0032_before.ifr, p0032_after.ifr,
                              p0032_after.imr,
                              (unsigned)p0032_before.idle,
                              (unsigned)p0032_after.idle,
                              g_port3_latch, p0032_before.ifr_known, p0032_after.ifr_known);
                  }
#endif
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                  if (ctsi_irq_trace) {
                      dsp54_diag_status(g_dsp, &ctsi_irq_after);
                      uint16_t irq_mode = dsp54_diag_data_peek(g_dsp, 0x00ACu);
                      uint16_t irq_desc = dsp54_diag_data_peek(g_dsp, 0x194Cu);
                      int irq_xcch = irq_mode == 2u && irq_desc == 0x0050u;
                      unsigned irq_n = irq_xcch ? ++ctsi_xcch_irq_ledger_n
                                                : ++ctsi_irq_ledger_n;
                      fprintf(stderr,
                              "[dsp54] CTSIIRQ family=%s #%u host=%llu events=%llu "
                              "deadline=%llu ft_qs=%u mode=%04x desc=%04x "
                              "pre_pc=%04x post_pc=%04x pre_ifr=%04x "
                              "post_ifr=%04x imr=%04x pre_st1=%04x post_st1=%04x "
                              "pre_idle=%u post_idle=%u serviced=%u "
                              "local=%04x/%04x/%04x/%04x raw_p10=%04x model_p10=%04x "
                              "epoch_bias_qs=%lld epoch_gen=%llu p0f_gen=%llu "
                              "air=%u/%u/%c compare_bank=%s "
                              "shadow_gen=%llu shadow_active=%llu ctsi_irq_before_ifr_known=%04x ctsi_irq_after_ifr_known=%04x\n",
                              irq_xcch ? "xcch" : "other", irq_n,
                              (unsigned long long)g_host_cycle,
                              (unsigned long long)events,
                              (unsigned long long)deadline_before,
                              (unsigned)ft_qs,
                              dsp54_diag_data_peek(g_dsp, 0x00acu),
                              dsp54_diag_data_peek(g_dsp, 0x194cu),
                              ctsi_irq_before.pc, ctsi_irq_after.pc,
                              ctsi_irq_before.ifr, ctsi_irq_after.ifr,
                              ctsi_irq_before.imr, ctsi_irq_before.st1,
                              ctsi_irq_after.st1,
                              (unsigned)ctsi_irq_before.idle,
                              (unsigned)ctsi_irq_after.idle,
                              (unsigned)((ctsi_irq_after.ifr & 0x0001u) == 0),
                              dsp54_diag_data_peek(g_dsp, 0x0913u),
                              dsp54_diag_data_peek(g_dsp, 0x0914u),
                              dsp54_diag_data_peek(g_dsp, 0x0915u),
                              dsp54_diag_data_peek(g_dsp, 0x0916u),
                              (uint16_t)((clk.rtc_mono / 12u) & 0xffffu),
                              ctsi_epoch_port10(now),
                              (long long)g_ctsi_epoch.phase_bias_qs,
                              (unsigned long long)g_ctsi_trace_epoch_generation,
                              (unsigned long long)g_ctsi_port0f_generation,
                              ctsi_irq_rf.frame, ctsi_irq_rf.pos,
                              ctsi_irq_rf.burst ? ctsi_irq_rf.burst : '-',
                              ctsi_compare_bank_label(),
                              (unsigned long long)g_ctsi_shadow_bank_generation,
                              (unsigned long long)g_ctsi_shadow_active_generation, ctsi_irq_before.ifr_known, ctsi_irq_after.ifr_known);
                  }
#endif
                  if (g_log) { static unsigned n; if (++n <= 8) fprintf(stderr,
                      "[dsp54] FRAMETICK: INT0 (vec16 frame) @cycle=%llu (period=%ld cycles)\n",
                      (unsigned long long)g_host_cycle, ft_cur); }
frame_tick_done: ;
              }
              if (ctsi_epoch_candidate_enabled())
                  g_ctsi_epoch.ft_next_snapshot = ft_next;
          /* Persist the live deadline/cadence state even when the frame gate
           * is inactive.  This also covers the quiet/early-goto paths, so a
           * machine snapshot taken on the next ARM boundary sees exactly the
           * state that the uninterrupted run will use. */
          g_frame_tick_next = ft_next;
          g_frame_tick_last_cur = (int64_t)ft_last_cur;
          g_frame_tick_last_mode = ft_last_mode == 0xffffu
                                 ? 0u : ft_last_mode;
          }
        }
        // === DSP54_COBBA — fake COBBA-GJ codec: the codec FRAME CLOCK (vec20 RINT0) =========
        // RE'd 2026-06-11: the COBBA codec is clocked per sample by the vec20 RINT0 serial ISR
        // (0x3416 -> 0x3558 -> tone gen 0xA617 / FIR). The held McBSP0 DXR word (MMR 0x21) is
        // the earpiece output; legacy I/O-port 0x21 writes are control/flush traffic and are not
        // PCM. Our cosim has no physical codec, so
        // vec20 never fires and the audio loop never runs (tone synthesizer proven via INJTONE
        // but can't sustain without a frame clock — see memory 5110-dsp-tone-synthesis-runs).
        // This models the minimum faithful COBBA: a continuous vec20 at the codec sample rate
        // while in run-mode, so a tone the MCU legitimately starts (keypress with tones-on ->
        // 0xA598 setup) is clocked frame-by-frame. ADC input + DAC sink are the port handlers
        // (c54x_port_read: 0x21/0x27 read = COBBA_IN silence/test). Period =
        // DSP54_COBBA_FRAMEPER rtc_mono cycles (default 1625 = 8.0 kHz at the
        // 13 MHz host clock). Default OFF; promote once proven to drive a clean tone.
        { static int cb_init = 0, cb_on = 0; static long cb_per = 0;
          unsigned long long cb_next = g_cobba_cb_next;
          if (!cb_init) { cb_init = 1; cb_on = dsp54_faithful("DSP54_COBBA");
              // FRAME CLOCK = the codec sample rate in EMULATED (rtc_mono) time, NOT dsp_steps.
              // The codec runs at DCT3_CODEC_HZ; one vec20 frame = one sample, so fire every
              // DCT3_ARM_HZ/DCT3_CODEC_HZ rtc_mono cycles (1625 @ 13 MHz / 8000 Hz). The old
              // cb_per=1000 dsp_steps was an arbitrary clock that worked out to ~5 kHz in real
              // time (dsp_steps is an INSTRUCTION counter, ~2.6 cyc each) -> the DSP produced
              // samples too slowly for the codec device, so the GUI ring starved between
              // frames and the tone played as fast taps. Clocking the frame off rtc_mono at the
              // documented physical rate feeds the device at its own rate. (At sub-realtime
              // cosim speed the ring can still under-run — that is
              // a host-speed ceiling, separate from this rate match.) DSP54_COBBA_FRAMEPER
              // overrides the period in rtc_mono cycles (A/B).
              cb_per = (long)(13000000L / (long)DCT3_CODEC_HZ);   // DCT3_ARM_HZ / codec rate
              const char *p = getenv("DSP54_COBBA_FRAMEPER"); if (p && *p) cb_per = strtol(p, 0, 0);
              if (cb_per < 1) cb_per = 1; }
          /* The C54x serial receiver owns frame admission.  SPC0 RRST is a
           * genuine on-chip peripheral bit visible to this timing block. */
          if (cb_on && g_dsp_run) {
              if (!dsp54_serial_rx_enabled(g_dsp, 0u)) { cb_next = 0; }
              /* The COBBA codec clock free-runs from power-on; RRST only enables the
               * McBSP transfer and cannot rephase the external clock. Arm on the next
               * free-grid edge (rtc=0 anchored) instead of enable+period, so each beep
               * catches HW-like arbitrary phase. Enable-locked phase sat the DSP audio/L1
               * alignment on a single-cycle knife-edge (5110 tones-ON N=4 stuck in SEARCH;
               * +/-1 FRAMEPER healed symmetrically). */
              else if (cb_next == 0) cb_next = c54x_cobba_arm_next(clk.rtc_mono,
                                                           (unsigned long long)cb_per);
              else if (clk.rtc_mono >= cb_next) {
                  unsigned long long frame_deadline = cb_next;
                  /* Preserve the physical COBBA epoch: bridge latency may
                   * skip an edge, but must not accumulate pitch drift. */
                  cb_next = ctsi_frame_roll_strict(frame_deadline, clk.rtc_mono,
                                                   (unsigned long long)cb_per);
                  /* Clock exactly one host ADC sample into the COBBA input
                   * latch per physical codec frame.  Port 0x21 may be read
                   * more than once by one ISR; those reads must see the same
                   * held sample rather than advancing the host source. */
                  /* 9A-13: the host PCM source callback takes Mad2* and the
                   * latch/valid_mask are machine state (no services port):
                   * one codec-frame sample via the hub helper. No source
                   * configured leaves the latch alone; the serial transfer
                   * below still completes with the ADC idle word. */
                  {
                      int16_t pcm_input = 0;
                      int have_pcm = c54x_hub_pcm_sample(ctx, &pcm_input);
                      /* McBSP0 receives the microphone word through BDRR0.
                       * The C54x maps that peripheral register at data 0x20;
                       * vec20 reads DRR20 at 0x342d/0x3447/0x3461.  Poking
                       * this register models the codec serial transfer, not
                       * an application/DSP-RAM shortcut.  Every fired frame
                       * completes the transfer, sourceless or not. */
                      dsp54_serial_receive_word(
                          g_dsp, 0u,
                          c54x_codec_frame_rx_word(have_pcm, pcm_input));
                  }
                  // FIXED-RATE PCM RESAMPLE (the pitch/warble fix, 2026-06-14). The codec FRAME
                  // is the sample clock: the DSP writes exactly one earpiece sample to DXR (MMR
                  // 0x21) per vec20 frame, and a frame is a fixed cb_per rtc_mono cycles — uniform
                  // in emulated time. So capture the HELD DXR once per frame, here, with NO dedup.
                  // The old per-write tap (`if (dxr != pc_last)`) DROPPED repeated samples (flat parts
                  // of the wave / low-amplitude envelope) and fired on c54x_tick's irregular
                  // instruction cadence -> non-uniform spacing and audible warble. One sample per
                  // frame here is the firmware's true stream at COBBA's documented 8 kHz PCMSClk;
                  // keypad-tone synthesis remains wholly resident-DSP-owned. DXR holds the
                  // PREVIOUS frame's output (the vec20 ISR writes it a few hundred steps later), so
                  // this is a clean one-frame-delayed feed. Gated like the frame itself (COBBA on +
                  // SPC0 receiver enabled), so standby stays silent. pcm_capture self-gates the file/sink.
                  { static int pc_on = -1; if (pc_on < 0) pc_on = getenv("DSP54_PCMCAP") ? 1 : 0;
                    c54x_hub_pcm_capture(ctx, pc_on,
                        dsp54_serial_tx_word(g_dsp, 0u), frame_deadline,
                        (uint32_t)((uint64_t)cb_per > GSM_MCU_HZ ? 1 :
                                   GSM_MCU_HZ / (uint64_t)cb_per)); }
                  /* Production observer seam: this is the actual native
                   * codec-frame clock, not a DSP-RAM poll.  COBBA accepts the
                   * note only for a live frozen TCH/F op02 epoch. */
                  cobba_rf_codec_frame_note(&cobba_owner, frame_deadline);
                  /* Raw diagnostic seam: capture the held codec words and
                   * counters immediately before the host interrupt. */
                  dsp54_diag_voice_frame(g_dsp, clk.rtc_mono, clk.dsp_steps, frame_deadline, 0u);
                  dsp54_bridge_interrupt(g_bc, 20);   // RINT0 = COBBA codec frame
                  if (g_log) { static unsigned n; if (++n <= 8) fprintf(stderr,
                      "[dsp54] COBBA: codec frame RINT0 (vec20) @dsp_steps=%lluk (audio active)\n",
                      (unsigned long long)(clk.dsp_steps/1000)); }
              }
          }
          g_cobba_cb_next = cb_next;
        }
        // === DSP54_COBBA — COBBA BSP serial DIGITAL LOOPBACK (DXR -> DRR) ===================
        // RE'd 2026-06-12 (docs/research/5110-, phase-2): the cmd-0x70
        // self-test's loader2 routine (demand-page block 18, flash 0x298934, dest 0x0D80) runs
        // a TWO-PHASE COBBA codec check that folds the verdict cell data[0x06F9] (== MCU verdict
        // byte[9] = [0x101441]; gate = byte9&3==0):
        //   phase 1 (0x0E35-0x0E47): walking-bit loopback over the bit-banged COBBA SERIAL link
        //            (I/O ports 0x2C select / 0x2D data; helpers 0x45C2 W / 0x4610 R) — ALREADY
        //            PASSES in our model (cobba serial reg file round-trips 0x555/0xAAA/0x000);
        //   phase 2 (0x0E58-0x0E66): the BSP (baseband serial port to the COBBA codec) loopback.
        //            It writes DXR (MMR 0x21) = 0x0AAA and polls DRR (MMR 0x20, `ldm drr0`) for
        //            5001 iterations expecting the SAME word to come back (re-arming DXR=0x0AAA
        //            at 0x0E62 each pass); on the first DRR==DXR it skips the fail store, leaving
        //            data[0x06F9]=0x00 (FULL PASS). Otherwise it writes 0x01 (phase-2 FAIL = bit0).
        // SPC0 (MMR 0x22, 0xC008/0xC0C8 at 0x0E20/0x0E22) resets then enables the codec serial
        // receiver/transmitter. On the physical COBBA-GJ, the self-test echo makes the
        // transmit register's word appear in the receive register each serial frame — so DRR
        // mirrors DXR. Our core has no McBSP/BSP model: DRR (MMR 0x20) is never driven, so the
        // poll never matches and the test scores 0x01 (MEASURED: CELLWATCH 0x21<-0x0AAA @0x0E30,
        // 0x20 never changes, 0x06F9<-0x01 @0x0E63). Model the codec's faithful loopback here:
        // while COBBA is present, mirror DXR (0x21) -> DRR (0x20). This is store-path independent
        // (the BSP regs are plain MMR/DARAM cells with no write hook reachable from the host model)
        // and gated entirely by DSP54_COBBA, so the 3310/MAD2 path and base-off cosim are untouched.
        // FAITHFUL VALUE = the echoed transmit word (a loopback returns what was written), NOT an
        // arbitrary constant: DRR := DXR. Opt out for A/B with DSP54_COBBA_NOBSPLOOP=1.
        // BOOT-ONLY (perf, 2026-06-14): the loopback exists ONLY to make the cmd-0x70
        // self-test's DRR-echo poll pass — the synth never reads DRR, so once the self-test
        // is done the per-tick DXR/DRR peeks are pure overhead. The self-test is a one-shot
        // early-boot event: it drives the probe DXR=0x0AAA and reads it back. We latch the
        // loopback OFF once it has echoed that probe and the verdict has had time to validate
        // (~1.77M steps). MEASURED: only the ~939k self-test echo (dxr=0x0AAA) affects the boot
        // — disabling the loopback after it leaves the 30M LCD byte-identical (4921792d); the
        // sole sanity check (loopback fully off) regresses to CONTACT SERVICE, confirming the
        // probe echo is load-bearing. (A warm reboot re-runs the self-test, but DSP warm
        // re-staging is a separate open gap; not re-armed here — matches current behaviour.)
        { static int bl_init = 0, bl_on = 0;
          if (!bl_init) { bl_init = 1;
              bl_on = (dsp54_faithful("DSP54_COBBA") && !getenv("DSP54_COBBA_NOBSPLOOP")) ? 1 : 0; }
          if (bl_on && !g_cobba_loopback_done && g_dsp && g_dsp_run) {
              /* This one-shot external echo exists only through the early
               * self-test validation interval.  Its completion latch, not a
               * private audio-mode cell, prevents it reaching playback. */
              uint16_t dxr = dsp54_serial_tx_word(g_dsp, 0u);
              uint16_t drr = dsp54_serial_rx_word(g_dsp, 0u);
              if (drr != dxr) {
                  dsp54_serial_receive_word(g_dsp, 0u, dxr);
                  if (dxr == 0x0AAA && !g_cobba_loopback_echo_cycle)
                      g_cobba_loopback_echo_cycle = g_host_cycle ? g_host_cycle : 1;
                  if (g_log) { static unsigned n; if (++n <= 8) fprintf(stderr,
                      "[dsp54] COBBA: BSP loopback DRR[0x20] <- DXR[0x21]=0x%04X @dsp_steps=%lluk\n",
                      dxr, (unsigned long long)(clk.dsp_steps/1000)); }
              }
              // Self-test echoed + validated -> codec out of loopback; stop the per-tick peeks.
              if (g_cobba_loopback_echo_cycle &&
                  g_host_cycle > g_cobba_loopback_echo_cycle + 2000000ull)
                  g_cobba_loopback_done = 1;
          }
        }
        // DSP54_CMDLEVEL per-tick sample: keeps the line-level state honest between event
        // hooks (the DSP's MDISND head-advance during a drain is a plain DARAM store with no
        // write hook — sampling here observes the resulting deassert so the next MCU ring
        // post produces a fresh edge).
        // Inputs are the typed HPI port/ring words.  Evaluate them directly;
        // no private core dirty bit may suppress or create an edge.
        // TEST-ONLY DSPEDGE: skip (it would re-sync the edge ~1 MCU step after the
        // post); DSP-side eval points (port writes, slot-timer) still run.
        if (!dsp54_cmdlevel_dspedge_only())
            cmdlevel_eval(clk.dsp_steps);
        /* The existing P0F/PA15 compare service follows CMDLEVEL; ROM6
         * timed output was consumed at the post-slice boundary above.
         * (ATD3c tried gating this call on the RF compare condition;
         * the service also owns the legacy-provider branch keyed on
         * g_slottimer_deadline, so the gate starved ROM4 models —
         * reverted. ATD3e gates on dsp54_bridge_slottimer_due, which
         * replicates both providers' full entry conditions.) */
              if (dsp54_bridge_slottimer_due(bridge, now))
                  dsp54_bridge_slottimer_service(bridge, now, svc);
        // DSP54_CMDPOLL=1 (EXPLICIT opt-in, default OFF): the host-command channel INT2 (vec18 ->
        // 0x3598/0x35B9) is NOT MCU-pulsed (the command poster 0x272018 writes only [0x30000]+
        // [0x20008]; 0x3598 is IVT-only). So INT2 must be a SEPARATE periodic source — a tick that
        // makes the DSP poll the LATCHED port1 cmd word (cmd=(~[0x100AA])&[0x100A8]) and act on it:
        // bit1 -> 0x3621 arms the MDISND dequeue ([0x866]bit0). This probe fires vec18 every
        // DSP54_CMDPOLLPER hardware cycles to test that timer-poll model.
        { static int cp_init = 0, cp_on = 0; static long cp_per = 50000; static unsigned long long cp_next = 0;
          if (!cp_init) { cp_init = 1; cp_on = getenv("DSP54_CMDPOLL") ? 1 : 0;
              const char *p = getenv("DSP54_CMDPOLLPER"); if (p && *p) cp_per = strtol(p, 0, 0);
              if (cp_per < 1) cp_per = 1; }
          if (cp_on && g_dsp_run) {
              if (cp_next == 0) cp_next = g_host_cycle + (unsigned long long)cp_per;
              else if (g_host_cycle >= cp_next) {
                  uint64_t events = 1u + (g_host_cycle - cp_next) / (uint64_t)cp_per;
                  cp_next += events * (uint64_t)cp_per;
                  dsp54_host_interrupt(g_dsp, 18);   // INT2 = host-cmd poll (vec18 -> 0x3598/0x35B9)
                  if (g_log) { static unsigned n; if (++n <= 8) fprintf(stderr,
                      "[dsp54] CMDPOLL: INT2 (vec18 host-cmd poll) @cycle=%llu (period=%ld)\n",
                      (unsigned long long)g_host_cycle, cp_per); }
              }
          }
        }
        // DSP54_PCHIST: sample the co-sim DSP PC every MCU step into a fine histogram, dump the
        // top PCs at DSP54_PCHIST steps (default 15M). Pins the actual hot loop the DSP cycles
        // (its RTOS dispatch + the data/HPI word it polls) — the missing codec/host input.
        {
            static int      ph_init = 0, ph_on = 0, ph_dumped = 0, ph_rtc_started = 0;
            static uint64_t ph_at = 15000000u, ph_rtc_start = 0, ph_rtc_at = 0;
            static uint32_t *ph = 0;
            if (!ph_init) {
                ph_init = 1;
                const char *p = getenv("DSP54_PCHIST");
                if (p && *p) { ph_on = 1; long v = strtol(p, 0, 0); if (v > 1) ph_at = (uint64_t)v; }
                const char *rs = getenv("DSP54_PCHISTSTART_RTC");
                if (rs && *rs) { ph_on = 1; ph_rtc_start = strtoull(rs, 0, 0); }
                const char *ra = getenv("DSP54_PCHISTRTC");
                if (ra && *ra) { ph_on = 1; ph_rtc_at = strtoull(ra, 0, 0); }
                if (ph_on) { ph = calloc(0x10000, sizeof *ph);
                    // Fill the histogram inside the core's run loop (per executed DSP instruction)
                    // so reach/PC counts are RELIABLE at any DSP:MCU RATIO (the old per-MCU-tick
                    // ph[st.pc]++ sampled 1-of-RATIO and aliased badly at RATIO>1).
                    dsp54_set_pc_histogram(g_dsp, ph); }
            }
            if (ph_on && ph) {
                if (ph_rtc_start && !ph_rtc_started && clk.rtc_mono >= ph_rtc_start) {
                    memset(ph, 0, 0x10000 * sizeof *ph);
                    ph_rtc_started = 1;
                }
                int ph_hit = ph_rtc_at ? (clk.rtc_mono >= ph_rtc_at)
                                       : (clk.dsp_steps >= ph_at);
                if (!ph_dumped && ph_hit && (!ph_rtc_start || ph_rtc_started)) {
                    ph_dumped = 1;
                    // DSP54_DATADUMP=<path>: snapshot live DSP data[] (DARAM, BE words) for
                    // offline tic54x-objdump of the scheduler/handler code that runs from OVLY
                    // DARAM ([0x80,0x2800)) — not visible in the PROM disasm (0x3000+).
                    const char *dd = getenv("DSP54_DATADUMP");
                    if (dd && *dd) {
                        char pp[512]; snprintf(pp, sizeof pp, "%s.prog", dd);
                        dsp54_dump_mem(g_dsp, pp, dd, 0x2800);
                        fprintf(stderr, "[dsp54] dumped DSP data[0..0x2800) -> %s, prog[] -> %s\n", dd, pp);
                        // ALSO dump the OVLY window api_ram (the store the DSP's own data writes hit,
                        // and where loader1 SCATTERS the uploaded overlays). prog_fetch reads data[]
                        // for [0x80,0x2800) but DSP stores go to api_ram — so for [0x800,0x2800) these
                        // are TWO copies. data_peek(0x800+i) returns api_ram[i]. (diagnostic, BE words)
                        char ap[512]; snprintf(ap, sizeof ap, "%s.api", dd);
                        FILE *af = fopen(ap, "wb");
                        if (af) { for (uint32_t i = 0; i < 0x2000u; i++) {
                                uint16_t w = dsp54_diag_data_peek(g_dsp, (uint16_t)(0x800u + i));
                                uint8_t b[2] = { (uint8_t)(w >> 8), (uint8_t)w }; fwrite(b, 1, 2, af); }
                            fclose(af);
                            fprintf(stderr, "[dsp54] dumped DSP api_ram[0x800..0x2800) -> %s\n", ap); }
                    }
                    // Idle-reachability probe: does the DSP ever reach the 0x408B idle / its
                    // scheduler idle-entry 0x407C? (never-idles vs idles-but-rewoken). Plus the
                    // host-cmd ISR 0x3598/0x35B9 — did a host command ever get serviced?
                    fprintf(stderr, "[dsp54] reach: idle408C=%u idleEntry407C=%u hostISR3598=%u hostCmd35B9=%u\n",
                            ph[0x408C], ph[0x407C], ph[0x3598], ph[0x35B9]);
                    // INTM=0 windows + frame/codec sites: 0x45C2 codec-read entry, 0x460E codec
                    // INTM=0 return, 0x3204 INT0(frame ISR), 0x3416 TINT0, 0x45F8 codec port-2D wait.
                    fprintf(stderr, "[dsp54] reach2: codec45C2=%u codecRet460E=%u int0_3204=%u tint0_3416=%u p2dwait45F8=%u busy16=%d busy17=%d busy18=%d busy19=%d\n",
                            ph[0x45C2], ph[0x460E], ph[0x3204], ph[0x3416], ph[0x45F8],
                            dsp54_interrupt_busy(g_dsp, 16), dsp54_interrupt_busy(g_dsp, 17),
                            dsp54_interrupt_busy(g_dsp, 18), dsp54_interrupt_busy(g_dsp, 19));
                    // reach3: superloop dispatch (0x24D3/0x2470/0x2503) vs audio-frame entry/loop
                    // (0xE035 frameproc call, 0xDE37, 0xE08A outer codec loop, 0xDE10 gate). Tells
                    // whether the scheduler is sweeping tasks or we're stuck inside one audio task.
                    fprintf(stderr, "[dsp54] reach3: disp24D3=%u disp2470=%u disp2503=%u | E035=%u DE37=%u E08A=%u DE10=%u DD83=%u\n",
                            ph[0x24D3], ph[0x2470], ph[0x2503], ph[0xE035], ph[0xDE37], ph[0xE08A], ph[0xDE10], ph[0xDD83]);
                    // reach4: functional-region time split. superloop=PROM 0x0900-0x0CFF (the task
                    // sweep that calls idle 0x407C via the [0x6E4] bitmap), idle=0x4070-0x4097,
                    // bist=0xD800-0xF200, daram=0x0080-0x2800 (OVLY), prom_lo=0x0000-0x0080 (ret/fret pad).
                    { uint64_t sl=0,id=0,bi=0,da=0,pad=0,other=0;
                      for (uint32_t i=0;i<0x10000;i++){ uint32_t c=ph[i]; if(!c) continue;
                        if(i>=0x0900&&i<=0x0CFF) sl+=c; else if(i>=0x4070&&i<=0x4097) id+=c;
                        else if(i>=0xD800&&i<=0xF200) bi+=c; else if(i>=0x0080&&i<0x2800) da+=c;
                        else if(i<0x0080) pad+=c; else other+=c; }
                      fprintf(stderr, "[dsp54] reach4: superloop=%llu idle=%llu bist=%llu daram=%llu retpad=%llu other=%llu\n",
                            (unsigned long long)sl,(unsigned long long)id,(unsigned long long)bi,
                            (unsigned long long)da,(unsigned long long)pad,(unsigned long long)other);
                      fprintf(stderr, "[dsp54] superloop top 0x0926=%u 0x0935=%u | taskbmp[0x6E4]=0x%04X [0x195C]=0x%04X [0x195B]=0x%04X\n",
                            ph[0x0926], ph[0x0935], dsp54_diag_data_peek(g_dsp,0x6E4),
                            dsp54_diag_data_peek(g_dsp,0x195C), dsp54_diag_data_peek(g_dsp,0x195B));
                      // cascade cells: [0x866] bit0 = MDISND-enable gate (set by port cmd bit1 @0x3621);
                      // [0x6E1] bit3 = MDISND dequeue enable (gate @0x387C). PC hits on the gate/dequeue.
                      fprintf(stderr, "[dsp54] cascade: [0x866]=0x%04X [0x6E1]=0x%04X | dequeueGate394F=%u dequeue3860=%u enq37CE=%u 3804=%u idleGate0A0C=%u\n",
                            dsp54_diag_data_peek(g_dsp,0x866), dsp54_diag_data_peek(g_dsp,0x6E1),
                            ph[0x394F], ph[0x3860], ph[0x37CE], ph[0x3804], ph[0x0A0C]);
                      // enqueue-route (R1): MDIRCV ring head/tail (DSP 0x8E5/0x8E4 == MCU 0x101CA/0x101C8)
                      // + the tail-update gate [0x6E1]bit2 (set => skip tail, route to secondary buf 0x12C8);
                      // tailUpd3803 = PC hits on the tail-write, enqRetEmpty37E1 = early "ring full" returns.
                      fprintf(stderr, "[dsp54] enqroute: MDIRCVhead[0x8E5]=0x%04X tail[0x8E4]=0x%04X [0x6E1]&4=%u sec12C8=0x%04X..%04X tailUpd3803=%u enqFull37E1=%u\n",
                            dsp54_diag_data_peek(g_dsp,0x8E5), dsp54_diag_data_peek(g_dsp,0x8E4),
                            dsp54_diag_data_peek(g_dsp,0x6E1)&4, dsp54_diag_data_peek(g_dsp,0x12C8),
                            dsp54_diag_data_peek(g_dsp,0x12C9), ph[0x3803], ph[0x37E1]);
                      // cmd-handler reach: did the ISR route to the gate setters?
                      // 0x3621=bit1->[0x866]|=1 ; 0x362F/0x363C=0x1C-grp bit4->[0x6E4]|=0x40 ;
                      // 0x25C0=alt bit4 setter ; 0x35B9=ISR entry ; 0x0A14=int(19h) frame-launch.
                      fprintf(stderr, "[dsp54] handlers: isr35B9=%u h3621=%u h362F=%u h363C=%u h25C0=%u idleSpin0A0B=%u frameLaunch0A14=%u\n",
                            ph[0x35B9], ph[0x3621], ph[0x362F], ph[0x363C], ph[0x25C0], ph[0x0A0B], ph[0x0A14]);
                      // reach5: superloop/codec transition. 0x3000=superloop head, 0x30BF=frame
                      // block (calls 241e->926 + a15f), 0x31AE=task dispatcher, 0x9956=standby
                      // idle-loop, 0xF1A5=vocoder caller, 0xE310=vocoder wrapper, 0xA15F=ovl frame.
                      fprintf(stderr, "[dsp54] reach5: superloop3000=%u frameblk30BF=%u disp31AE=%u standby9956=%u | vocF1A5=%u vocE310=%u ovlA15F=%u\n",
                            ph[0x3000], ph[0x30BF], ph[0x31AE], ph[0x9956], ph[0xF1A5], ph[0xE310], ph[0xA15F]); }
                    /* DSP54_PCHISTWATCH=0xAAAA[,0xBBBB...]: exact counts for up
                     * to 8 named PCs (verdict branches, recovery writers)
                     * too rare for the top 30.  Read before the top-30
                     * selection zeroes its winners.  Read-only counters;
                     * default off; no behavior change. */
                    {
                        const char *w = getenv("DSP54_PCHISTWATCH");
                        if (w && *w) {
                            char buf[128];
                            size_t n = 0;
                            snprintf(buf, sizeof buf, "%s", w);
                            fprintf(stderr, "[dsp54] PC watch:");
                            for (char *tok = strtok(buf, ", ;");
                                 tok && n < 8u;
                                 tok = strtok(NULL, ", ;"), ++n) {
                                unsigned long pc = strtoul(tok, NULL, 0);
                                fprintf(stderr, " 0x%04lX=%u",
                                        pc & 0xFFFFu,
                                        pc < 0x10000u ? ph[(uint32_t)pc] : 0u);
                            }
                            fprintf(stderr, "\n");
                        }
                    }
                    // simple top-30 selection
                    fprintf(stderr, "[dsp54] PC histogram (top 30) @%lluM steps:\n",
                            (unsigned long long)(clk.dsp_steps / 1000000u));
                    for (int k = 0; k < 30; k++) {
                        uint32_t best = 0, bi = 0;
                        for (uint32_t i = 0; i < 0x10000; i++) if (ph[i] > best) { best = ph[i]; bi = i; }
                        if (!best) break;
                        fprintf(stderr, "    0x%04X : %u\n", bi, best);
                        ph[bi] = 0;
                    }
                }
            }
        }
        // Level-trigger experiment: a single DSPINT edge that lands while the DSP has INTM=1
        // (mid DSP-math block-repeat) goes pending then is lost. Re-pulse periodically to test
        // whether the host-cmd ISR runs once it gets an INTM=0 window. Only after the firmware
        // has issued at least one real doorbell (g_dspint_edges>0), so we don't poke pre-boot.
        if (g_intrepeat && g_dspint_edges && !g_intrepeat_next_cycle)
            g_intrepeat_next_cycle = g_host_cycle + (uint64_t)g_intrepeat;
        if (g_intrepeat_next_cycle && g_host_cycle >= g_intrepeat_next_cycle) {
            uint64_t periods = 1u +
                (g_host_cycle - g_intrepeat_next_cycle) / (uint64_t)g_intrepeat;
            g_intrepeat_next_cycle += periods * (uint64_t)g_intrepeat;
            if (g_log) {
                static int nlog = 0;
                if (nlog < 12) { nlog++;
                    Dsp54Status st; dsp54_diag_status(g_dsp, &st);
                    fprintf(stderr, "[dsp54] INTREPEAT inject vec=%d @%lluk pre{pc=0x%04X idle=%d INTM=%d imr.b2=%d ifr.b2=%d pmst=0x%04X iptr=0x%X} st_ifr_known=%04x\n",
                            g_intvec, (unsigned long long)(clk.dsp_steps/1000), st.pc, st.idle,
                            (st.st1>>11)&1, (st.imr>>2)&1, (st.ifr>>2)&1, st.pmst, (st.pmst>>7)&0x1FF, st.ifr_known);
                }
            }
            dsp54_host_interrupt(g_dsp, g_intvec);
            if (g_log) {
                static int nlog2 = 0;
                if (nlog2 < 12) { nlog2++;
                    Dsp54Status st; dsp54_diag_status(g_dsp, &st);
                    fprintf(stderr, "[dsp54]   post-inject{pc=0x%04X idle=%d INTM=%d ifr.b2=%d} st_ifr_known=%04x\n",
                            st.pc, st.idle, (st.st1>>11)&1, (st.ifr>>2)&1, st.ifr_known);
                }
            }
        }
        // DSP54_PCHIST=1: every ~5M MCU steps, snapshot where the DSP is parked + whether
        // INT2 is unmasked / it's IDLE. Pins the boot blocker during co-sim bring-up.
        if (g_log) {
            static uint64_t next = 5000000u;
            if (clk.dsp_steps >= next) {
                next += 5000000u;
                Dsp54Status st; dsp54_diag_status(g_dsp, &st);
                fprintf(stderr, "[dsp54] @%lluM pc=0x%04X sp=0x%04X pmst=0x%04X imr=0x%04X ifr=0x%04X "
                        "INTM=%d idle=%d INT2(imr.b2)=%d (ifr.b2)=%d st_ifr_known=%04x\n",
                        (unsigned long long)(clk.dsp_steps / 1000000u), st.pc, st.sp, st.pmst, st.imr, st.ifr,
                        (st.st1 >> 11) & 1, st.idle, (st.imr >> 2) & 1, (st.ifr >> 2) & 1, st.ifr_known);
            }
        }
    }
    // This backend is selected only by the ROM-4 5110 profile. In pass-through
    // mode its HLE fallback must therefore have ROM-4 idle behaviour, not the
    // ROM-6 group-0x03 keep-alive stream the shared body would emit.
    // F-A: bridge driver block (lazy_init above ensured the ctx).
    Dsp54BridgeCtx *tick_bc = (Dsp54BridgeCtx *)ctx;
    tick_bc->drv.no_keepalive = 1;
    c54x_hub_mailbox_tick(ctx);
    /* COSIM idle telemetry (3310-family ROM-6 only; self-gated inside):
     * feeds the 0xE4 watchdog counter the silent-at-standby real DSP never
     * supplies. Narrow D2M telemetry only — not part of the silenced
     * fake-signal tick above (no block-ack/IRQ4/self-test fakery). */
    c54x_hub_mdi_idle_heartbeat(ctx);
    // MDILOG: the DSP-side ring view. The shared tracer does the decode; all
    // this backend supplies is the HPI ring-byte reader. Without this observer
    // the co-sim DSP-side records are invisible (the scheduler's MCU-RAM view
    // cannot see DSP memory). Restored from the merge that deleted it.
    if (g_dsp && mdi_trace_level())
        c54x_hub_mdi_cosim_poll(ctx);
}
