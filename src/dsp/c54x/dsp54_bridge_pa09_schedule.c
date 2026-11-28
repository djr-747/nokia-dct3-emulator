#include "dsp54_bridge_rf_edge.h"
#include "mad2/cobba.h"   /* CobbaRfOwner/RX assignment (TCH-retune bridge) */

#include "dsp54_bridge_diag.h"
#include "dsp54_rf_schedule_trace.h"
#include "dsp54_rf_edge_contract.h"
#include "dsp54_rf_monitor_bridge.h"
#include "dsp54_bridge_prelude.h"
#include "dsp/host/dsp54_synth_trace.h"
#include "dsp54_rf_synth.h"
#include "dsp54_bridge_synth.h"
#include "dsp54_descriptor_oracle.h"
#include "gsm/radio/clocks.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "hw/cobba/cobba_rf_phase_contract.h"
#include "hw/cobba/cobba_rf_fcch.h"
#include "harness/diagnostics/dsp54_diag_edge_io.h"
#include "harness/diagnostics/dsp54_rf_signal_join.h"
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static void pa09_probe_trace(Dsp54BridgeCtx *ctx,
    Dsp54Pa09ProbeEventKind kind, Dsp54MachineStamp now, uint64_t host_cycle,
    Dsp54RfCounterStatus status, Dsp54RfProducerResult result)
{
    Dsp54Pa09ProbeEvent event = { 0 };
    const Dsp54RfCounter *counter = &ctx->rf_frame_counter.counter;
    event.kind = kind;
    event.host_cycle = host_cycle;
    event.rtc_mono = now.mono_cycles;
    event.dsp_steps = now.dsp_steps;
    event.generation = ctx->pa09_compare.generation;
    event.deadline_rtc_mono = ctx->pa09_compare.deadline_rtc_mono;
    event.target = ctx->pa09_compare.target;
    event.mode = ctx->pa09_compare.mode;
    event.opportunity_index = ctx->pa09_compare.opportunity_index;
    event.skipped_opportunities = ctx->pa09_compare.skipped_opportunities;
    event.cancel_reason = ctx->pa09_compare.cancel_reason;
    event.period = counter->configured ? (uint32_t)counter->top + 1u : 0u;
    event.phase_valid = dsp54_bridge_rf_counter_read(
        &ctx->rf_frame_counter, now.mono_cycles, &event.phase) == DSP54_RF_COUNTER_OK;
    if (dsp54_diag_pa09_probe_context_enabled()) {
        event.writer_pc = dsp54_diag_pc();
        event.resident_mode = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u;
        event.resident_desc = g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u;
        {
            CobbaRfContractState rf;
            memset(&rf, 0, sizeof rf);
            dsp54_diag_rf_contract_state(&rf);
            event.air_fn = rf.frame;
            event.air_pos = rf.pos;
            event.air_burst = rf.burst;
            event.fifo_count = rf.fifo_count;
            event.rx_enabled = (uint8_t)rf.rx_enabled;
        }
    }
    event.counter_status = (uint8_t)status;
    event.result_status = result.status;
    event.produced_words = result.produced_words;
    event.fifo_generation = result.fifo_generation;
    event.irq_requested = result.irq_requested;
    dsp54_diag_pa09_probe_observe(&event);
}

void dsp54_bridge_pa09_probe_configure(Dsp54BridgeCtx *ctx,
                                       Dsp54RfTopology topology)
{
    if (!ctx)
        return;
    ctx->pa09_compare.mode =
        topology == DSP54_RF_TOPOLOGY_HAGAR &&
        ctx->rf_frame_counter.counter.valid
            ? DSP54_PA09_PROBE_CADENCE : DSP54_PA09_PROBE_DISABLED;
}

int dsp54_bridge_pa09_scheduler_owned(const Dsp54BridgeCtx *ctx)
{
    return ctx && ctx->pa09_compare.mode == DSP54_PA09_PROBE_CADENCE &&
           ctx->tick_svc.radio.rf_topology == DSP54_RF_TOPOLOGY_HAGAR &&
           ctx->rf_frame_counter.counter.valid;
}


static Dsp54RfCounterStatus pa09_probe_deadline(Dsp54BridgeCtx *ctx,
                                               Dsp54MachineStamp now)
{
    /* PROVISIONAL physical capture-comparator encoding: allow a negative
     * full-word phase within one counter cycle. Query a local copy so the
     * raw PA09 target and live P0F compare/delivery state remain untouched. */
    Dsp54BridgeRfCounter query = ctx->rf_frame_counter;
    uint64_t deadline;
    Dsp54RfCounterStatus status;
    query.compare = ctx->pa09_compare.target;
    query.compare_valid = 1u;
    status = dsp54_bridge_rf_counter_signed_phase_deadline(&query, now.mono_cycles,
        DSP54_RF_COUNTER_INCLUDE_CURRENT, &deadline);
    if (status == DSP54_RF_COUNTER_OK) {
        /* Equality includes the current QS. Do not move time backwards
         * when the host is already inside that QS. */
        ctx->pa09_compare.deadline_rtc_mono = deadline < now.mono_cycles
            ? now.mono_cycles : deadline;
    }
    ctx->pa09_compare.pending = status == DSP54_RF_COUNTER_OK;
    return status;
}

Dsp54RfCounterStatus dsp54_bridge_pa09_probe_arm(Dsp54BridgeCtx *ctx,
    uint16_t target, Dsp54MachineStamp now, uint64_t host_cycle)
{
    Dsp54RfCounterStatus status;
    if (!dsp54_bridge_pa09_scheduler_owned(ctx))
        return DSP54_RF_COUNTER_DISABLED;
    if (ctx->pa09_compare.pending)
        pa09_probe_trace(ctx, DSP54_PA09_PROBE_REPLACE, now, host_cycle,
            DSP54_RF_COUNTER_OK, (Dsp54RfProducerResult){ 0 });
    ctx->pa09_compare.pending = 0u;
    ctx->pa09_compare.inflight = 0u;
    ctx->pa09_compare.opportunity_index = 0u;
    ctx->pa09_compare.skipped_opportunities = 0u;
    ctx->pa09_compare.cancel_reason = DSP54_PA09_CANCEL_NONE;
    dsp54_bridge_pa09_probe_phase_clear(&ctx->pa09_compare);
    ctx->pa09_compare.target = target;
    ctx->pa09_compare.deadline_rtc_mono = 0u;
    if (ctx->pa09_compare.generation == UINT64_MAX)
        status = DSP54_RF_COUNTER_TIME_OVERFLOW;
    else {
        ++ctx->pa09_compare.generation;
        status = pa09_probe_deadline(ctx, now);
    }
    pa09_probe_trace(ctx, status == DSP54_RF_COUNTER_OK
        ? DSP54_PA09_PROBE_ARM : DSP54_PA09_PROBE_REJECT, now, host_cycle,
        status, (Dsp54RfProducerResult){ 0 });
    return status;
}

void dsp54_bridge_pa09_probe_counter_reprogrammed(Dsp54BridgeCtx *ctx,
    Dsp54MachineStamp now, uint64_t host_cycle)
{
    Dsp54RfCounterStatus status;
    if (!ctx || ctx->pa09_compare.mode == DSP54_PA09_PROBE_DISABLED ||
        !ctx->pa09_compare.pending)
        return;
    /* A guest counter load/top write rephases the grid, not its clock.
     * Keep attempt/missed counts within this same PA09 generation. */
    status = pa09_probe_deadline(ctx, now);
    if (status != DSP54_RF_COUNTER_OK)
        ctx->pa09_compare.cancel_reason = DSP54_PA09_CANCEL_COUNTER_INVALID;
    pa09_probe_trace(ctx, status == DSP54_RF_COUNTER_OK
        ? DSP54_PA09_PROBE_REPROGRAM : DSP54_PA09_PROBE_REJECT, now, host_cycle,
        status, (Dsp54RfProducerResult){ 0 });
}

void dsp54_bridge_pa09_probe_cancel(Dsp54BridgeCtx *ctx,
    Dsp54MachineStamp now, uint64_t host_cycle, Dsp54Pa09ProbeCancelReason reason)
{
    if (!ctx || (!ctx->pa09_compare.pending && !ctx->pa09_compare.inflight))
        return;
    ctx->pa09_compare.cancel_reason = reason;
    pa09_probe_trace(ctx, DSP54_PA09_PROBE_CANCEL, now, host_cycle,
        DSP54_RF_COUNTER_OK, (Dsp54RfProducerResult){ 0 });
    ctx->pa09_compare.pending = 0u;
    ctx->pa09_compare.inflight = 0u;
    dsp54_bridge_pa09_probe_phase_clear(&ctx->pa09_compare);
}

int dsp54_bridge_pa09_probe_take_due(Dsp54BridgeCtx *ctx,
    Dsp54MachineStamp now, uint64_t host_cycle)
{
    if (!dsp54_bridge_pa09_scheduler_owned(ctx) ||
        !ctx->pa09_compare.pending || ctx->pa09_compare.inflight ||
        now.mono_cycles < ctx->pa09_compare.deadline_rtc_mono)
        return 0;
    if (ctx->pa09_compare.opportunity_index == UINT64_MAX) {
        dsp54_bridge_pa09_probe_cancel(ctx, now, host_cycle,
            DSP54_PA09_CANCEL_TIME_OVERFLOW);
        return 0;
    }
    ctx->pa09_compare.pending = 0u;
    ctx->pa09_compare.inflight = 1u;
    ++ctx->pa09_compare.opportunity_index;
    pa09_probe_trace(ctx, DSP54_PA09_PROBE_DUE, now, host_cycle,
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
        /* Continue the 32-QS PA09 compare grid after equality. Use the shared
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
    pa09_probe_trace(ctx, DSP54_PA09_PROBE_RESULT, now, host_cycle,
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
