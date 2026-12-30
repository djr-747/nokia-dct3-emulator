#include "dsp54_bridge_rf_edge.h"

#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_diag.h"
#include "dct3_dsp54.h"
#include "gsm/radio/clocks.h"

/* PA09 has its own per-receiver quota in both builds. The private
 * and host observers independently redact fields on an admitted row. */
static void dsp54_trace_pa09(const Dsp54BridgeCtx *ctx,
                             Dsp54Pa09ProbeEventKind kind, Dsp54MachineStamp now,
                             uint64_t host_cycle, Dsp54RfCounterStatus status,
                             Dsp54RfProducerResult result)
{
    Dsp54RfRuntime *runtime = ctx->sem.rf_runtime;
    if (!runtime || runtime->pa09_trace.retired)
        return;

    const Dsp54Pa09CompareState *pa = &ctx->pa09_compare;
    Dsp54Pa09ProbeEvent event = {
        .kind = kind,
        .host_cycle = host_cycle,
        .generation = pa->generation,
        .target = pa->target,
        .mode = pa->mode,
        .result_status = result.status,
        .produced_words = result.produced_words,
    };
    if (!dsp54_diag_pa09_probe_admit(&runtime->pa09_trace, &event))
        return;

    const Dsp54RfCounter *counter = &ctx->rf_frame_counter.counter;
    event.rtc_mono = now.mono_cycles;
    event.dsp_steps = now.dsp_steps;
    event.deadline_rtc_mono = pa->deadline_rtc_mono;
    event.opportunity_index = pa->opportunity_index;
    event.skipped_opportunities = pa->skipped_opportunities;
    event.cancel_reason = pa->cancel_reason;
    event.period = counter->configured ? (uint32_t)counter->top + 1u : 0u;
    event.phase_valid = dsp54_bridge_rf_counter_read(
        &ctx->rf_frame_counter, now.mono_cycles, &event.phase) == DSP54_RF_COUNTER_OK;
    event.counter_status = (uint8_t)status;
    event.fifo_generation = result.fifo_generation;
    event.irq_requested = result.irq_requested;

    if (ctx->dsp) {
        Dsp54Status dsp;
        dsp54_diag_status(ctx->dsp, &dsp);
        event.writer_pc = dsp.pc;
        event.resident_mode = dsp54_diag_data_peek(ctx->dsp, 0x00ACu);
        event.resident_desc = dsp54_diag_data_peek(ctx->dsp, 0x194Cu);
    }
    CobbaRfOwner owner = cobba_rf_owner_from_radio(&ctx->tick_svc.radio);
    CobbaRfContractState rf;
    bridge_rf_contract_peek(&owner, &rf);
    event.air_fn = rf.frame;
    event.air_pos = rf.pos;
    event.air_burst = rf.burst;
    event.fifo_count = rf.fifo_count;
    event.rx_enabled = (uint8_t)rf.rx_enabled;
    dsp54_diag_pa09_probe_emit(&runtime->pa09_trace, &event);
}

/* The early comparator is measured on a ROM4 board. A ROM6
 * serial controller on this topology is not a supported combination. */
static bool pa09_supported(const Dsp54BridgeCtx *ctx, Dsp54RfTopology topology)
{
    return dsp54_rf_topology_has_pa09(topology) &&
        (topology != DSP54_RF_TOPOLOGY_PLUSSA_CRFU ||
         dsp54_bridge_rom4_selected(ctx->selected_image_protocol,
                                    ctx->selected_image_protocol_valid));
}

void dsp54_bridge_pa09_probe_configure(Dsp54BridgeCtx *ctx,
                                       Dsp54RfTopology topology)
{
    if (!ctx)
        return;
    ctx->pa09_compare.mode =
        pa09_supported(ctx, topology) &&
        ctx->rf_frame_counter.counter.valid
            ? DSP54_PA09_PROBE_CADENCE : DSP54_PA09_PROBE_DISABLED;
}

int dsp54_bridge_pa09_scheduler_owned(const Dsp54BridgeCtx *ctx)
{
    return ctx && ctx->pa09_compare.mode == DSP54_PA09_PROBE_CADENCE &&
           pa09_supported(ctx, ctx->tick_svc.radio.rf_topology) &&
           ctx->rf_frame_counter.counter.valid;
}

static Dsp54RfCounterStatus pa09_probe_deadline(Dsp54BridgeCtx *ctx,
                                               Dsp54MachineStamp now)
{
    uint64_t deadline;
    const Dsp54RfTopology topology = ctx->tick_svc.radio.rf_topology;
    Dsp54RfCounterStatus status = dsp54_rf_counter_capture_deadline(
        &ctx->rf_frame_counter.counter, ctx->pa09_compare.target, now.mono_cycles,
        topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU
            ? DSP54_RF_COUNTER_STRICTLY_FUTURE : DSP54_RF_COUNTER_INCLUDE_CURRENT, &deadline);
    /* Offset the first block from the absolute compare deadline,
     * including across frame wrap. See receiver-measurements-6110-20261229. */
    if (status == DSP54_RF_COUNTER_OK && !ctx->pa09_compare.opportunity_index) {
        ctx->pa09_compare.match_rtc_mono = deadline;
        const uint64_t first_block = dsp54_rf_receive_clock(topology).first_block_qs *
                                     GSM_QS_PER_MCU_CYCLE;
        if (deadline > UINT64_MAX - first_block)
            status = DSP54_RF_COUNTER_TIME_OVERFLOW;
        else
            deadline += first_block;
    }
    if (status == DSP54_RF_COUNTER_OK)
        ctx->pa09_compare.deadline_rtc_mono = deadline;
    ctx->pa09_compare.pending = status == DSP54_RF_COUNTER_OK;
    return status;
}

/* The 6110 samples P09 at the match. Rewriting or parking P09
 * during fill leaves the current train running. */
static bool receiving(const Dsp54BridgeCtx *ctx, Dsp54MachineStamp now)
{
    Dsp54RfTopology topology = ctx->tick_svc.radio.rf_topology;
    const Dsp54Pa09CompareState *pa = &ctx->pa09_compare;
    if (topology != DSP54_RF_TOPOLOGY_PLUSSA_CRFU || !pa->pending || !ctx->sem.rxstream_on)
        return false;
    return pa->opportunity_index || now.mono_cycles >= pa->match_rtc_mono;
}

Dsp54RfCounterStatus dsp54_bridge_pa09_probe_arm(Dsp54BridgeCtx *ctx,
    uint16_t target, Dsp54MachineStamp now, uint64_t host_cycle)
{
    Dsp54RfCounterStatus status;
    if (!dsp54_bridge_pa09_scheduler_owned(ctx))
        return DSP54_RF_COUNTER_DISABLED;
    if (receiving(ctx, now)) {
        ctx->pa09_compare.target = target;
        return DSP54_RF_COUNTER_OK;
    }
    if (ctx->pa09_compare.pending)
        dsp54_trace_pa09(ctx, DSP54_PA09_PROBE_REPLACE, now, host_cycle,
            DSP54_RF_COUNTER_OK, (Dsp54RfProducerResult){ 0 });
    ctx->pa09_compare.pending = 0u;
    ctx->pa09_compare.inflight = 0u;
    ctx->pa09_compare.opportunity_index = 0u;
    ctx->pa09_compare.skipped_opportunities = 0u;
    ctx->pa09_compare.cancel_reason = DSP54_PA09_CANCEL_NONE;
    dsp54_bridge_pa09_probe_phase_clear(&ctx->pa09_compare);
    ctx->pa09_compare.target = target;
    ctx->pa09_compare.match_rtc_mono = 0u;
    ctx->pa09_compare.deadline_rtc_mono = 0u;
    if (ctx->pa09_compare.generation == UINT64_MAX)
        status = DSP54_RF_COUNTER_TIME_OVERFLOW;
    else {
        ++ctx->pa09_compare.generation;
        status = pa09_probe_deadline(ctx, now);
    }
    dsp54_trace_pa09(ctx, status == DSP54_RF_COUNTER_OK
        ? DSP54_PA09_PROBE_ARM : DSP54_PA09_PROBE_REJECT, now, host_cycle,
        status, (Dsp54RfProducerResult){ 0 });
    return status;
}

void dsp54_bridge_pa09_probe_counter_reprogrammed(Dsp54BridgeCtx *ctx,
    Dsp54MachineStamp now, uint64_t host_cycle)
{
    Dsp54RfCounterStatus status;
    if (!ctx || ctx->pa09_compare.mode == DSP54_PA09_PROBE_DISABLED ||
        !ctx->pa09_compare.pending || receiving(ctx, now))
        return;
    /* A guest counter load/top write rephases the grid, not its clock.
     * Keep attempt/missed counts within this same PA09 generation. */
    status = pa09_probe_deadline(ctx, now);
    if (status != DSP54_RF_COUNTER_OK)
        ctx->pa09_compare.cancel_reason = DSP54_PA09_CANCEL_COUNTER_INVALID;
    dsp54_trace_pa09(ctx, status == DSP54_RF_COUNTER_OK
        ? DSP54_PA09_PROBE_REPROGRAM : DSP54_PA09_PROBE_REJECT, now, host_cycle,
        status, (Dsp54RfProducerResult){ 0 });
}

void dsp54_bridge_pa09_probe_cancel(Dsp54BridgeCtx *ctx,
    Dsp54MachineStamp now, uint64_t host_cycle, Dsp54Pa09ProbeCancelReason reason)
{
    if (!ctx || (!ctx->pa09_compare.pending && !ctx->pa09_compare.inflight))
        return;
    ctx->pa09_compare.cancel_reason = reason;
    dsp54_trace_pa09(ctx, DSP54_PA09_PROBE_CANCEL, now, host_cycle,
        DSP54_RF_COUNTER_OK, (Dsp54RfProducerResult){ 0 });
    ctx->pa09_compare.pending = 0u;
    ctx->pa09_compare.inflight = 0u;
    dsp54_bridge_pa09_probe_phase_clear(&ctx->pa09_compare);
}

int dsp54_bridge_pa09_probe_take_due(Dsp54BridgeCtx *ctx,
    Dsp54MachineStamp now, uint64_t host_cycle)
{
    if (!dsp54_bridge_pa09_scheduler_owned(ctx) ||
        ctx->pa09_compare.inflight ||
        !dsp54_pa09_due(&ctx->pa09_compare, now.mono_cycles))
        return 0;
    if (ctx->pa09_compare.opportunity_index == UINT64_MAX) {
        dsp54_bridge_pa09_probe_cancel(ctx, now, host_cycle,
            DSP54_PA09_CANCEL_TIME_OVERFLOW);
        return 0;
    }
    ctx->pa09_compare.pending = 0u;
    ctx->pa09_compare.inflight = 1u;
    ++ctx->pa09_compare.opportunity_index;
    dsp54_trace_pa09(ctx, DSP54_PA09_PROBE_DUE, now, host_cycle,
        DSP54_RF_COUNTER_OK, (Dsp54RfProducerResult){ 0 });
    return 1;
}

void dsp54_bridge_pa09_probe_finish(Dsp54BridgeCtx *ctx,
    Dsp54MachineStamp now, uint64_t host_cycle, Dsp54RfProducerResult result)
{
    uint64_t period, missed, next = 0u;
    Dsp54Pa09ProbeCancelReason cancel = DSP54_PA09_CANCEL_NONE;
    if (!ctx || !ctx->pa09_compare.inflight)
        return;
    if (ctx->pa09_compare.mode == DSP54_PA09_PROBE_CADENCE) {
        /* Continue the 32-QS grid after the first block. Use the shared
         * QS conversion and checked CTSI roll helper without retiming the
         * source clock, rf_block_next, or a frame deadline. */
        period = air_qs_to_mcu_floor((GsmQs){ 32u }).cyc;
        missed = (now.mono_cycles - ctx->pa09_compare.deadline_rtc_mono) / period;
        if (result.status != DSP54_RF_PROBE_PRODUCED)
            ++missed;
        if (missed > UINT64_MAX - ctx->pa09_compare.skipped_opportunities)
            cancel = DSP54_PA09_CANCEL_TIME_OVERFLOW;
        else
            ctx->pa09_compare.skipped_opportunities += missed;
        next = ctsi_frame_roll_strict(ctx->pa09_compare.deadline_rtc_mono,
                                      now.mono_cycles, period);
        if (next == UINT64_MAX || next <= now.mono_cycles)
            cancel = DSP54_PA09_CANCEL_TIME_OVERFLOW;
        if (result.status == DSP54_RF_PROBE_RX_CLOSED)
            cancel = DSP54_PA09_CANCEL_RX_CLOSED;
    }
    /* Publish the consumed deadline and current attempt's result before
     * advancing. Busy/unready means a missed slot, never a deferred retry. */
    dsp54_trace_pa09(ctx, DSP54_PA09_PROBE_RESULT, now, host_cycle,
        DSP54_RF_COUNTER_OK, result);
    if (cancel != DSP54_PA09_CANCEL_NONE) {
        dsp54_bridge_pa09_probe_cancel(ctx, now, host_cycle, cancel);
        return;
    }
    ctx->pa09_compare.inflight = 0u;
    if (ctx->pa09_compare.phase_queued)
        ctx->pa09_compare.phase_deferred = 0u;
    else
        dsp54_bridge_pa09_probe_phase_clear(&ctx->pa09_compare);
    if (ctx->pa09_compare.mode == DSP54_PA09_PROBE_CADENCE) {
        ctx->pa09_compare.deadline_rtc_mono = next;
        ctx->pa09_compare.pending = 1u;
    }
}
