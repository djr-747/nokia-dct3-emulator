#include "dsp54_rf_signal_join_bridge.h"
#include "dsp54_bridge_port_trace.h"
#include "dsp54_bridge_diag.h"
#include "mad2/cobba.h"
#include <string.h>

struct Dsp54BridgeCtx;
extern struct Dsp54BridgeCtx *dsp54_bridge_active_ctx(void);

typedef struct Dsp54RfSignalJoinSidecar {
    void *bridge_key;
    void *dsp_key;
    void *rf_key;
    uint32_t counter_epoch;
    uint8_t active;
    CobbaRfSampleObserverContext context;
} Dsp54RfSignalJoinSidecar;

static Dsp54RfSignalJoinSidecar g_rf_signal_join_sidecar;

/* rf_producer_observe() performs the chronological latch in the context
 * before dispatching this callback.  The callback itself is intentionally a
 * no-op: it exists only to make the existing producer seam active, without
 * installing or replacing any DSP port callback. */
static void dsp54_rf_signal_join_producer_noop(
    void *opaque, const CobbaRfProducerDecision *event)
{
    (void)opaque;
    (void)event;
}

static void dsp54_rf_signal_join_sidecar_rebind(
    void *bridge_key, void *dsp_key, void *rf_key,
    uint32_t counter_epoch)
{
    memset(&g_rf_signal_join_sidecar, 0,
           sizeof g_rf_signal_join_sidecar);
    cobba_rf_sample_observer_context_init(
        &g_rf_signal_join_sidecar.context, NULL, NULL);
    cobba_rf_sample_observer_set_producer(
        &g_rf_signal_join_sidecar.context,
        dsp54_rf_signal_join_producer_noop, NULL);
    g_rf_signal_join_sidecar.context.rf = rf_key;
    g_rf_signal_join_sidecar.bridge_key = bridge_key;
    g_rf_signal_join_sidecar.dsp_key = dsp_key;
    g_rf_signal_join_sidecar.rf_key = rf_key;
    g_rf_signal_join_sidecar.counter_epoch = counter_epoch;
    g_rf_signal_join_sidecar.active = 1u;
}

struct CobbaRfSampleObserverContext *dsp54_rf_signal_join_observer(
    void *bridge_key, void *dsp_key, void *rf_key,
    uint32_t counter_epoch)
{
    if (!bridge_key || !dsp_key || !rf_key ||
        !dsp54_diag_private_observation_enabled() ||
        !dsp54_rf_signal_join_trace_enabled() ||
        (void *)dsp54_bridge_active_ctx() != bridge_key)
        return NULL;
    if (!g_rf_signal_join_sidecar.active ||
        g_rf_signal_join_sidecar.bridge_key != bridge_key ||
        g_rf_signal_join_sidecar.dsp_key != dsp_key ||
        g_rf_signal_join_sidecar.rf_key != rf_key ||
        g_rf_signal_join_sidecar.counter_epoch != counter_epoch)
        dsp54_rf_signal_join_sidecar_rebind(
            bridge_key, dsp_key, rf_key, counter_epoch);
    return &g_rf_signal_join_sidecar.context;
}

/* Convert one already-consumed P27 result into the host-only join contract.
 * This adapter is deliberately downstream of the FIFO pop: it cannot arm a
 * receiver, schedule a block, or alter the returned sample. */
void dsp54_rf_signal_join_p27_observe(
    const struct CobbaRfSampleResult *sample_arg,
    struct CobbaRfSampleObserverContext *observer,
    uint32_t counter_epoch)
{
    const CobbaRfSampleResult *sample = sample_arg;
    Dsp54RfSignalJoinSample join_sample;
    Dsp54RfSignalJoinResult result;
    int physical;

    if (!sample || !observer ||
        !observer->signal_join_armed ||
        !dsp54_diag_private_observation_enabled() ||
        !dsp54_rf_signal_join_trace_enabled())
        return;
    memset(&join_sample, 0, sizeof join_sample);
    join_sample.owner_epoch = observer->owner_epoch;
    join_sample.counter_epoch = counter_epoch;
    join_sample.fifo_generation = sample->source_block;
    join_sample.source_qs = sample->source_qs;
    join_sample.source_arfcn = sample->source_arfcn;
    join_sample.read_arfcn = sample->arfcn;
    join_sample.source_fn = sample->source_fn;
    join_sample.source_pos = sample->source_pos;
    join_sample.lane = sample->lane;
    observer->last_sample_status = sample->status;
    if (!observer->counts_seeded) {
        observer->fifo_dropped_seen = sample->fifo_dropped;
        observer->fifo_underruns_seen = sample->fifo_underruns;
        observer->counts_seeded = 1u;
    } else {
        if (sample->fifo_dropped != observer->fifo_dropped_seen)
            observer->last_sample_status |= COBBA_RF_SAMPLE_STATUS_FIFO_DROP;
        if (sample->fifo_underruns != observer->fifo_underruns_seen)
            observer->last_sample_status |= COBBA_RF_SAMPLE_STATUS_UNDERRUN;
        observer->fifo_dropped_seen = sample->fifo_dropped;
        observer->fifo_underruns_seen = sample->fifo_underruns;
    }
    join_sample.fifo_dropped = ((sample->status |
        observer->last_sample_status) & COBBA_RF_SAMPLE_STATUS_FIFO_DROP) != 0u;
    join_sample.fifo_underrun = ((sample->status |
        observer->last_sample_status) & COBBA_RF_SAMPLE_STATUS_UNDERRUN) != 0u;
    physical = (sample->status & (COBBA_RF_SAMPLE_STATUS_FIFO |
                                  COBBA_RF_SAMPLE_STATUS_PROVENANCE)) ==
               (COBBA_RF_SAMPLE_STATUS_FIFO |
                COBBA_RF_SAMPLE_STATUS_PROVENANCE) &&
               !(sample->status & COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC) &&
               sample->reason == COBBA_RF_SAMPLE_REASON_FIFO;
    join_sample.physical = physical ? 1u : 0u;
    result = dsp54_rf_signal_join_sample(&observer->signal_join,
                                         &join_sample);
    if (!result.valid || result.projection.sample_count >= 32u)
        dsp54_rf_signal_join_trace(&observer->signal_join,
                                   sample->source_block,
                                   result.valid ? "window" : "invalid");
}
