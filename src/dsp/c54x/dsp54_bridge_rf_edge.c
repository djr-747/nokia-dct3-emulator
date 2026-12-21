#include "dsp54_bridge_rf_edge.h"

#include "dsp54_bridge_diag.h"
#include "dsp54_rf_schedule_trace.h"
#include "dsp54_rf_edge_contract.h"
#include "dsp54_rf_monitor_bridge.h"
#include "dsp54_bridge_prelude.h"
#include "dsp/host/dsp54_synth_trace.h"
#include "dsp54_rf_synth.h"
#include "dsp54_bridge_synth.h"
#include "dsp54_descriptor_oracle.h"
#include "mad2/cobba.h"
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

/* P30 is the retained output-control word, not an opcode enumeration.
 * Native ROM6 uses 0x0100 during ordinary receiver programming, 0x00B4/
 * 0x00C0 during TCH entry, and the live table walker at 0x1AEF also emits
 * 0x53DC from [0x25F4].  The following 0xAE36 path deliberately updates
 * only P31/P32/P04, so that value remains the control for the later
 * 4546/4400 transfer.  Zero is the one proven semantic discriminator: it
 * disables serial shifting.  Every nonzero control clocks a complete tuple;
 * payload decoding below independently decides whether it has a modeled RF
 * effect.  Do not turn newly observed bit patterns into an allowlist. */

static uint64_t unknown_p04_observations;

static unsigned g_pa09_origin_lifecycle_trace_emitted;
static unsigned g_pa09_acquisition_trace_emitted;

static const char *pa09_origin_lifecycle_reason_name(
    Dsp54Pa09OriginLifecycleReason reason)
{
    switch (reason) {
    case DSP54_PA09_ORIGIN_LIFECYCLE_REOPEN: return "reopen";
    case DSP54_PA09_ORIGIN_LIFECYCLE_CLOSE: return "p03-close";
    case DSP54_PA09_ORIGIN_LIFECYCLE_EXPLICIT_INVALIDATE:
        return "explicit-invalidate";
    case DSP54_PA09_ORIGIN_LIFECYCLE_DRAIN_WRAP: return "drain-wrap";
    case DSP54_PA09_ORIGIN_LIFECYCLE_DRAIN_COMPLETE:
        return "drain-complete";
    case DSP54_PA09_ORIGIN_LIFECYCLE_BLOCK_PROVENANCE:
        return "block-provenance";
    case DSP54_PA09_ORIGIN_LIFECYCLE_BLOCK_CAPTURE: return "block-capture";
    case DSP54_PA09_ORIGIN_LIFECYCLE_BLOCK_DIAGNOSTIC:
        return "block-diagnostic";
    case DSP54_PA09_ORIGIN_LIFECYCLE_FIFO_ACCOUNTING:
        return "fifo-accounting";
    case DSP54_PA09_ORIGIN_LIFECYCLE_SOURCE_OVERFLOW:
        return "source-overflow";
    case DSP54_PA09_ORIGIN_LIFECYCLE_OWNER_IDENTITY: return "owner-identity";
    case DSP54_PA09_ORIGIN_LIFECYCLE_COUNTER_IDENTITY:
        return "counter-identity";
    case DSP54_PA09_ORIGIN_LIFECYCLE_STREAM_IDENTITY:
        return "stream-identity";
    case DSP54_PA09_ORIGIN_LIFECYCLE_RESET_IDENTITY: return "reset-identity";
    case DSP54_PA09_ORIGIN_LIFECYCLE_ARFCN_IDENTITY: return "arfcn-identity";
    case DSP54_PA09_ORIGIN_LIFECYCLE_NO_PERIOD: return "no-period";
    case DSP54_PA09_ORIGIN_LIFECYCLE_SOURCE_CONTINUITY:
        return "source-continuity";
    case DSP54_PA09_ORIGIN_LIFECYCLE_GENERATION_CONTINUITY:
        return "generation-continuity";
    case DSP54_PA09_ORIGIN_LIFECYCLE_PHASE_REQUEST_IDENTITY:
        return "phase-request-identity";
    case DSP54_PA09_ORIGIN_LIFECYCLE_CAPTURE_SERVICE_IDENTITY:
        return "capture-service-identity";
    case DSP54_PA09_ORIGIN_LIFECYCLE_LIVE_EDGE_ADMISSION:
        return "live-edge-admission";
    case DSP54_PA09_ORIGIN_LIFECYCLE_TARGET: return "target";
    case DSP54_PA09_ORIGIN_LIFECYCLE_EXPIRY: return "expiry";
    case DSP54_PA09_ORIGIN_LIFECYCLE_OVERRUN: return "overrun";
    case DSP54_PA09_ORIGIN_LIFECYCLE_P03_SERVICE_FAILURE:
        return "p03-service-failure";
    case DSP54_PA09_ORIGIN_LIFECYCLE_PA09_SERVICE_FAILURE:
        return "pa09-service-failure";
    case DSP54_PA09_ORIGIN_LIFECYCLE_DIAGNOSTIC_CLAIM:
        return "diagnostic-claim";
    case DSP54_PA09_ORIGIN_LIFECYCLE_HIDDEN_FEED_FAILURE:
        return "hidden-feed-failure";
    }
    return NULL;
}
void dsp54_bridge_pa09_origin_lifecycle_trace(
    const Dsp54Pa09CompareState *state,
    Dsp54Pa09OriginLifecycleReason reason)
{
    const Dsp54DiagEdgeConfig *config;
    Dsp54DiagEdgeEvent event = {
        .kind = DSP54_DIAG_EDGE_PA09_ORIGIN_LIFECYCLE,
    };
    const char *reason_name;

    if (!state || (!state->acquisition_origin_valid &&
                   state->live_edge_state == DSP54_PA09_LIVE_EDGE_NONE))
        return;
    config = dsp54_diag_edge_config();
    if (!config->pa09_origin_lifecycle_trace_on ||
        g_pa09_origin_lifecycle_trace_emitted >=
            config->pa09_origin_lifecycle_trace_max)
        return;
    reason_name = pa09_origin_lifecycle_reason_name(reason);
    if (!reason_name)
        abort();
    event.data.pa09_origin_lifecycle.seq =
        ++g_pa09_origin_lifecycle_trace_emitted;
    event.data.pa09_origin_lifecycle.reason = reason_name;
    event.data.pa09_origin_lifecycle.origin_qs = state->acquisition_origin_qs;
    event.data.pa09_origin_lifecycle.pending = state->acquisition_origin_pending;
    event.data.pa09_origin_lifecycle.valid = state->acquisition_origin_valid;
    event.data.pa09_origin_lifecycle.complete = state->acquisition_complete;
    event.data.pa09_origin_lifecycle.invalid = state->acquisition_invalid;
    event.data.pa09_origin_lifecycle.words = state->acquisition_words;
    event.data.pa09_origin_lifecycle.acquisition_generation =
        state->acquisition_generation;
    event.data.pa09_origin_lifecycle.last_source_qs =
        state->acquisition_last_source_qs;
    event.data.pa09_origin_lifecycle.last_block_generation =
        state->acquisition_last_block_generation;
    event.data.pa09_origin_lifecycle.live_edge = state->live_edge_state;
    event.data.pa09_origin_lifecycle.owner_epoch = state->acquisition_owner_epoch;
    event.data.pa09_origin_lifecycle.counter_epoch =
        state->acquisition_counter_epoch;
    event.data.pa09_origin_lifecycle.stream_epoch =
        state->acquisition_stream_epoch;
    event.data.pa09_origin_lifecycle.detector_generation =
        state->acquisition_detector_generation;
    event.data.pa09_origin_lifecycle.arfcn = state->acquisition_arfcn;
    dsp54_diag_edge_emit(&event);
}

#if defined(DSP54_TEST_HOOKS)
void dsp54_bridge_pa09_origin_lifecycle_trace_test_reset(void)
{
    g_pa09_origin_lifecycle_trace_emitted = 0u;
    g_pa09_acquisition_trace_emitted = 0u;
    dsp54_diag_edge_config_reset();
}
const char *dsp54_bridge_pa09_origin_lifecycle_reason_name_test(
    Dsp54Pa09OriginLifecycleReason reason)
{
    return pa09_origin_lifecycle_reason_name(reason);
}
#endif

void dsp54_bridge_pa09_acquisition_trace(
    const Dsp54Pa09CompareState *state, const char *event_name,
    uint16_t count, uint64_t first_qs, uint64_t last_qs,
    int classifier_result, uint32_t classifier_offset,
    uint16_t confidence_q15, uint16_t margin_q15,
    uint8_t orientation, uint8_t sample_phase,
    uint32_t reject_mask, uint16_t fifo_before, uint16_t fifo_after)
{
    const Dsp54DiagEdgeConfig *config;
    Dsp54DiagEdgeEvent event = {
        .kind = DSP54_DIAG_EDGE_PA09_ACQUISITION,
    };

    if (!state || !event_name)
        return;
    config = dsp54_diag_edge_config();
    if (!config->pa09_origin_lifecycle_trace_on ||
        g_pa09_acquisition_trace_emitted >=
            config->pa09_origin_lifecycle_trace_max)
        return;
    event.data.pa09_acquisition.seq = ++g_pa09_acquisition_trace_emitted;
    event.data.pa09_acquisition.event = event_name;
    event.data.pa09_acquisition.origin_qs = state->acquisition_origin_qs;
    event.data.pa09_acquisition.first_qs = first_qs;
    event.data.pa09_acquisition.last_qs = last_qs;
    event.data.pa09_acquisition.owner_epoch = state->acquisition_owner_epoch;
    event.data.pa09_acquisition.counter_epoch =
        state->acquisition_counter_epoch;
    event.data.pa09_acquisition.stream_epoch =
        state->acquisition_stream_epoch;
    event.data.pa09_acquisition.detector_generation =
        state->acquisition_detector_generation;
    event.data.pa09_acquisition.last_block_generation =
        state->acquisition_last_block_generation;
    event.data.pa09_acquisition.arfcn = state->acquisition_arfcn;
    event.data.pa09_acquisition.count = count;
    event.data.pa09_acquisition.classifier_result = classifier_result;
    event.data.pa09_acquisition.classifier_offset = classifier_offset;
    event.data.pa09_acquisition.confidence_q15 = confidence_q15;
    event.data.pa09_acquisition.margin_q15 = margin_q15;
    event.data.pa09_acquisition.orientation = orientation;
    event.data.pa09_acquisition.sample_phase = sample_phase;
    event.data.pa09_acquisition.reject_mask = reject_mask;
    event.data.pa09_acquisition.fifo_before = fifo_before;
    event.data.pa09_acquisition.fifo_after = fifo_after;
    event.data.pa09_acquisition.replay_active =
        state->acquisition_replay_active;
    event.data.pa09_acquisition.replay_offset =
        state->acquisition_replay_offset;
    dsp54_diag_edge_emit(&event);
}

int dsp54_bridge_timed_output_selected(const Dsp54BridgeCtx *ctx)
{
    return ctx && dsp54_bridge_rf_counter_selected(
        ctx->selected_image_protocol, ctx->selected_image_protocol_valid);
}

static void timed_output_fault(Dsp54BridgeCtx *ctx,
                               const Dsp54BridgeTimedOutputEvent *pending,
                               Dsp54TimedOutputFault reason,
                               uint64_t host_cycle,
                               Dsp54MachineStamp now)
{
    Dsp54SynthTraceEvent event;

    memset(&event, 0, sizeof event);
    event.kind = DSP54_SYNTH_TRACE_TIMED_OUTPUT_FAULT;
    event.fault = (uint8_t)reason;
    event.dsp_steps = now.dsp_steps;
    event.target = pending->target;
    event.p30 = pending->p30;
    event.p31 = pending->p31;
    event.p32 = pending->p32;
    event.valid_mask = pending->valid_mask;
    event.host_cycle = host_cycle;
    event.rtc_mono = now.mono_cycles;
    event.deadline_rtc_mono = pending->deadline_rtc_mono;
    event.generation = pending->generation;
    dsp54_synth_trace_emit(&event);
    (void)ctx;
    dsp54_rf_edge_fault_terminate();
}

static void timed_output_schedule_fault(Dsp54BridgeCtx *ctx,
                                        uint8_t schedule_status,
                                        uint64_t host_cycle,
                                        Dsp54MachineStamp now)
{
    Dsp54BridgeTimedOutputEvent pending = { 0 };
    Dsp54SynthTraceEvent event;

    if (ctx) {
        pending.target = ctx->timed_output.target;
        pending.deadline_rtc_mono = ctx->timed_output.deadline_rtc_mono;
        pending.generation = ctx->timed_output.generation;
        pending.valid_mask = ctx->timed_output.pending_valid_mask;
        pending.p30 = ctx->timed_output.pending_p30;
        pending.p31 = ctx->timed_output.pending_p31;
        pending.p32 = ctx->timed_output.pending_p32;
    }
    memset(&event, 0, sizeof event);
    event.kind = DSP54_SYNTH_TRACE_TIMED_OUTPUT_FAULT;
    event.fault = (uint8_t)DSP54_TIMED_OUTPUT_FAULT_SCHEDULE;
    event.schedule_status = schedule_status;
    event.dsp_steps = now.dsp_steps;
    event.target = pending.target;
    event.p30 = pending.p30;
    event.p31 = pending.p31;
    event.p32 = pending.p32;
    event.valid_mask = pending.valid_mask;
    event.host_cycle = host_cycle;
    event.rtc_mono = now.mono_cycles;
    event.deadline_rtc_mono = pending.deadline_rtc_mono;
    event.generation = pending.generation;
    dsp54_synth_trace_emit(&event);
    dsp54_rf_edge_fault_terminate();
}

static int timed_output_schedule_is_expected(
    const Dsp54BridgeTimedOutput *state,
    Dsp54BridgeTimedOutputStatus result)
{
    if (result == DSP54_TIMED_OUTPUT_OK ||
        result == DSP54_TIMED_OUTPUT_NO_PENDING)
        return 1;
    return state && result == DSP54_TIMED_OUTPUT_UNMATCHABLE &&
        (state->schedule_status == (uint8_t)DSP54_RF_COUNTER_NO_MATCH ||
         state->schedule_status == (uint8_t)DSP54_RF_COUNTER_UNLOADED ||
         state->schedule_status == (uint8_t)DSP54_RF_COUNTER_OUT_OF_RANGE ||
         state->schedule_status == (uint8_t)DSP54_RF_COUNTER_DISABLED);
}

static void timed_output_deliver(Dsp54BridgeCtx *ctx,
                                 const Dsp54BridgeTimedOutputEvent *pending,
                                 uint64_t host_cycle,
                                 Dsp54MachineStamp now)
{
    Dsp54Rom6SynthResult resolution = { 0 };
    Dsp54SynthTraceEvent event = { 0 };
    int synth_command;

    if (pending->valid_mask != DSP54_TIMED_OUTPUT_TUPLE_VALID) {
        timed_output_fault(ctx, pending, DSP54_TIMED_OUTPUT_FAULT_INCOMPLETE,
                           host_cycle, now);
        return;
    }
    event.target = pending->target;
    event.p30 = pending->p30;
    event.p31 = pending->p31;
    event.p32 = pending->p32;
    event.valid_mask = pending->valid_mask;
    event.deadline_rtc_mono = pending->deadline_rtc_mono;
    event.rtc_mono = now.mono_cycles;
    event.host_cycle = host_cycle;
    event.dsp_steps = now.dsp_steps;
    event.generation = pending->generation;
    event.value = DSP54_SYNTH_RF_EFFECT_NONE;
    if (pending->p30 == 0u) {
        /* Provisional physical control model: the compare has been consumed
         * by take_due, but serial shifting is disabled regardless of payload.
         * No chip register write or serial-completion request follows. */
        event.kind = DSP54_SYNTH_TRACE_TIMED_OUTPUT_NO_SHIFT;
        dsp54_rf_synth_trace_resolution(ctx, &event);
        dsp54_synth_trace_emit(&event);
        return;
    }
    /* UNFAITHFULL E2 transport experiment: every complete 0100 tuple is
     * consumed at the modeled compare expiry and posts one 1000 request.
     * Payload interpretation is separate: opaque words supply no RF effect;
     * recognized delivered PLL/configuration updates resolve the chip state. */
    synth_command = dsp54_rf_synth_timed_output_apply(
        ctx, pending->p30, pending->p31, pending->p32, &resolution);
    if (synth_command < 0) {
        timed_output_fault(ctx, pending, DSP54_TIMED_OUTPUT_FAULT_BOARD_SINK,
                           host_cycle, now);
        return;
    }
    event.kind = DSP54_SYNTH_TRACE_TIMED_OUTPUT_TRANSFER;
    if (synth_command > 0) {
        const int summa = dsp54_bridge_summa_selected(ctx);
        if (!summa && pending->p32 == 0x6000u) {
            event.value = DSP54_SYNTH_RF_EFFECT_PLL_MODE_RX_HOLD;
        } else if (!summa && pending->p32 == 0x4680u) {
            Dsp54Rom6GainPhase phase =
                dsp54_rf_synth_rom6_gain_phase(&ctx->sem.synth.rom6);
            if (phase == DSP54_ROM6_GAIN_ORDINAL)
                event.value = DSP54_SYNTH_RF_EFFECT_RX_GAIN;
            else if (phase == DSP54_ROM6_GAIN_COMPANION ||
                     phase == DSP54_ROM6_GAIN_SETUP)
                event.value = DSP54_SYNTH_RF_EFFECT_RX_GAIN_HOLD;
        } else if (resolution.status == DSP54_ROM6_SYNTH_RESOLVED)
            event.value = DSP54_SYNTH_RF_EFFECT_RX_TUNE;
        else if (resolution.status == DSP54_ROM6_SYNTH_NO_MATCH)
            event.value = DSP54_SYNTH_RF_EFFECT_NO_MATCH;
    }
    dsp54_rf_synth_trace_resolution(ctx, &event);
    dsp54_synth_trace_emit(&event);
    dsp54_bridge_requests_timed_output_complete(ctx, now);
}

void dsp54_bridge_timed_output_service(Dsp54BridgeCtx *ctx,
                                      Dsp54MachineStamp now,
                                      uint64_t host_cycle)
{
    Dsp54BridgeTimedOutputEvent pending;

    if (!dsp54_bridge_timed_output_selected(ctx))
        return;
    if (dsp54_bridge_timed_output_take_due(&ctx->timed_output,
                                           now.mono_cycles, &pending))
        timed_output_deliver(ctx, &pending, host_cycle, now);
}

int dsp54_bridge_timed_output_port_write(Dsp54BridgeCtx *ctx,
                                         uint16_t port, uint16_t value,
                                         Dsp54MachineStamp now,
                                         uint64_t host_cycle)
{
    Dsp54BridgeTimedOutputStatus result;

    if (!dsp54_bridge_timed_output_selected(ctx))
        return 0;
    if (port != 0x0Du && port != 0x0Eu && port != 0x04u &&
        port != 0x30u && port != 0x31u && port != 0x32u)
        return 0;

    /* Equal-time writes deliver the old programmed event before replacing
     * its target or any member of the retained raw command tuple. */
    dsp54_bridge_timed_output_service(ctx, now, host_cycle);
    if (port != 0x04u) {
        Dsp54BridgeTimedOutput *output = &ctx->timed_output;
        if (!dsp54_bridge_timed_output_stage(output, port, value))
            return 0;
        /* NSE-8 programs P04 once during a scan, then writes successive
         * 23-bit transfers. A complete word reuses that compare. P32
         * never tunes the receiver ahead of the programmed edge. */
        if (port != 0x32u || !dsp54_bridge_summa_selected(ctx) ||
            output->staged_p30 != DSP54_SUMMA_SERIAL_23 ||
            output->staged_valid_mask != DSP54_TIMED_OUTPUT_TUPLE_VALID ||
            !output->target_valid)
            return 1;
        value = output->target;
    }
    result = dsp54_bridge_timed_output_program(
        &ctx->timed_output, &ctx->rf_frame_counter.counter, now.mono_cycles, value);
    if (!timed_output_schedule_is_expected(&ctx->timed_output, result)) {
        uint8_t status = result == DSP54_TIMED_OUTPUT_UNMATCHABLE
            ? ctx->timed_output.schedule_status : (uint8_t)result;
        timed_output_schedule_fault(ctx, status, host_cycle, now);
    }
    /* Include-current equality may make the target due immediately. */
    dsp54_bridge_timed_output_service(ctx, now, host_cycle);
    return port != 0x04u;
}

void dsp54_bridge_timed_output_counter_reprogrammed(Dsp54BridgeCtx *ctx,
                                                    Dsp54MachineStamp now,
                                                    uint64_t host_cycle)
{
    Dsp54BridgeTimedOutputStatus result;

    if (!dsp54_bridge_timed_output_selected(ctx))
        return;
    dsp54_bridge_timed_output_service(ctx, now, host_cycle);
    result = dsp54_bridge_timed_output_counter_changed(
        &ctx->timed_output, &ctx->rf_frame_counter.counter,
        now.mono_cycles);
    if (!timed_output_schedule_is_expected(&ctx->timed_output, result)) {
        uint8_t status = result == DSP54_TIMED_OUTPUT_UNMATCHABLE
            ? ctx->timed_output.schedule_status : (uint8_t)result;
        timed_output_schedule_fault(ctx, status, host_cycle, now);
    }
    dsp54_bridge_timed_output_service(ctx, now, host_cycle);
}

Dsp54RfScheduleSnapshot dsp54_bridge_rf_schedule_snapshot(
    const Dsp54BridgeCtx *bc)
{
    Dsp54RfScheduleSnapshot snapshot = { 0u, 0u, 0u, 0u };
    if (!bc)
        return snapshot;
    snapshot.active_deadline = bc->rf_block_next;
    snapshot.retained_deadline = bc->rf_block_retained_next;
    snapshot.rf_block_generation = bc->rf_block_generation;
    snapshot.retained_valid = bc->rf_block_retained_valid ? 1u : 0u;
    return snapshot;
}

void dsp54_bridge_rf_block_deadline_set(Dsp54BridgeCtx *bc,
                                        uint64_t deadline)
{
    if (bc)
        bc->rf_block_next = deadline;
}

int dsp54_bridge_rf_block_deadline_advance_due(
    Dsp54BridgeCtx *bc, uint64_t rtc_now, Dsp54RfBlockService service,
    Dsp54RfBlockAdvance *advance)
{
    uint64_t period, deadline, events;
    Dsp54RfScheduleReason reason;

    if (!bc || !advance)
        return 0;
    *advance = (Dsp54RfBlockAdvance){ 0 };
    switch (service) {
    case DSP54_RF_BLOCK_SERVICE_TICK:
        reason = DSP54_RF_SCHEDULE_REASON_BLOCK_ADVANCE;
        break;
    case DSP54_RF_BLOCK_SERVICE_ASYNC:
        reason = DSP54_RF_SCHEDULE_REASON_ASYNC_CATCHUP;
        break;
    default:
        return 0;
    }

    deadline = bc->rf_block_next;
    if (!deadline || rtc_now < deadline)
        return 0;

    /* Snapshot after the due check but before advancing so the caller can
     * publish the same before -> generation -> trace ordering as before. */
    advance->before = dsp54_bridge_rf_schedule_snapshot(bc);

    period = 32u * (uint64_t)
        (bc->slottimer_scale > 0 ? bc->slottimer_scale : 12);
    events = 1u + (rtc_now - deadline) / period;
    advance->reason = reason;
    advance->deadline = deadline;
    advance->events = events;
    advance->elapsed_qs = events * 32u;
    dsp54_bridge_rf_block_deadline_set(
        bc, deadline + events * period);
    return 1;
}

Dsp54RfScheduleFifoSnapshot dsp54_bridge_rf_schedule_fifo_snapshot(
    const Dsp54BridgeCtx *bc, uint32_t fifo_count,
    uint32_t fifo_generation, int fifo_valid)
{
    Dsp54RfScheduleFifoSnapshot snapshot = { 0 };
    snapshot.schedule = dsp54_bridge_rf_schedule_snapshot(bc);
    if (fifo_valid) {
        snapshot.fifo_count = fifo_count;
        snapshot.fifo_generation = fifo_generation;
        snapshot.valid = 1u;
    }
    return snapshot;
}

void dsp54_bridge_rf_schedule_emit(Dsp54BridgeCtx *bc,
                                   Dsp54RfScheduleEvent event)
{
    if (event.state_valid && !bc)
        return;
    if (event.state_valid)
        event.after = dsp54_bridge_rf_schedule_snapshot(bc);
    else {
        event.state_valid = 0u;
        event.before = (Dsp54RfScheduleSnapshot){ 0u, 0u, 0u, 0u };
        event.after = (Dsp54RfScheduleSnapshot){ 0u, 0u, 0u, 0u };
    }
    dsp54_rf_schedule_trace_emit(&event);
}

void dsp54_bridge_rf_schedule_edge(
    Dsp54BridgeCtx *bc, Dsp54RfScheduleReason reason,
    Dsp54RfScheduleSnapshot before, uint64_t host_cycle, uint64_t rtc_mono,
    uint64_t dsp_steps, uint64_t consumed_deadline,
    uint64_t consumed_events, int consumed_valid)
{
    Dsp54RfScheduleEvent event = {
        .kind = DSP54_RF_SCHEDULE_EVENT_EDGE,
        .reason = reason,
        .before = before,
        .host_cycle = host_cycle,
        .rtc_mono = rtc_mono,
        .dsp_steps = dsp_steps,
        .consumed_deadline = consumed_deadline,
        .consumed_events = consumed_events,
        .timestamp_valid = 1u,
        .consumed_valid = consumed_valid ? 1u : 0u,
        .state_valid = 1u,
        /* The reason records the branch the scheduler just took. The helper
         * leaves producer and bookkeeping reasons explicitly unclassified. */
        .timing_profile = dsp54_rf_timing_profile_for_reason(reason),
    };
    dsp54_bridge_rf_schedule_emit(bc, event);
}

static void schedule_fifo_event(
    Dsp54BridgeCtx *bc, Dsp54RfScheduleReason reason,
    Dsp54RfScheduleSnapshot before,
    uint64_t host_cycle, uint64_t rtc_mono, uint64_t dsp_steps,
    uint32_t fifo_id, uint32_t fifo_count_before,
    uint32_t fifo_count_after, uint32_t fifo_generation_before,
    uint32_t fifo_generation_after, uint64_t consumed_deadline,
    uint64_t consumed_events, int consumed_valid, int fifo_valid,
    int fifo_generation_valid, Dsp54RfProducerTrigger trigger,
    Dsp54RfProducerMode mode, Dsp54RfWindowReason window_reason,
    int producer_valid, Dsp54RfRxBlockGateVector producer_gates)
{
    Dsp54RfScheduleEvent event = {
        .kind = DSP54_RF_SCHEDULE_EVENT_EDGE,
        .reason = reason,
        .before = before,
        .host_cycle = host_cycle,
        .rtc_mono = rtc_mono,
        .dsp_steps = dsp_steps,
        .consumed_deadline = consumed_deadline,
        .consumed_events = consumed_events,
        .timestamp_valid = 1u,
        .consumed_valid = consumed_valid ? 1u : 0u,
        .state_valid = 1u,
    };
    if (fifo_valid) {
        event.fifo_valid = 1u;
        event.fifo_id = fifo_id;
        event.fifo_count_before = fifo_count_before;
        event.fifo_count_after = fifo_count_after;
    }
    if (fifo_valid && fifo_generation_valid) {
        event.fifo_generation_valid = 1u;
        event.fifo_generation_before = fifo_generation_before;
        event.fifo_generation_after = fifo_generation_after;
    }
    if (producer_valid) {
        event.producer_valid = 1u;
        event.producer_trigger = trigger;
        event.producer_mode = mode;
        event.producer_window_reason = window_reason;
        event.producer_gates_valid = 1u;
        event.producer_gates = producer_gates;
    }
    dsp54_bridge_rf_schedule_emit(bc, event);
}

void dsp54_bridge_rf_schedule_fifo(
    Dsp54BridgeCtx *bc, Dsp54RfScheduleReason reason,
    Dsp54RfScheduleSnapshot before,
    uint64_t host_cycle, uint64_t rtc_mono, uint64_t dsp_steps,
    uint32_t fifo_id, uint32_t fifo_count_before,
    uint32_t fifo_count_after, uint32_t fifo_generation_before,
    uint32_t fifo_generation_after, uint64_t consumed_deadline,
    uint64_t consumed_events, int consumed_valid, int fifo_valid,
    int fifo_generation_valid)
{
    schedule_fifo_event(bc, reason, before, host_cycle, rtc_mono, dsp_steps,
        fifo_id, fifo_count_before, fifo_count_after, fifo_generation_before,
        fifo_generation_after, consumed_deadline, consumed_events,
        consumed_valid, fifo_valid, fifo_generation_valid,
        DSP54_RF_PRODUCER_TRIGGER_UNKNOWN, DSP54_RF_PRODUCER_MODE_UNKNOWN,
        DSP54_RF_WINDOW_UNKNOWN, 0, (Dsp54RfRxBlockGateVector){ 0 });
}

void dsp54_bridge_rf_schedule_fifo_producer(
    Dsp54BridgeCtx *bc, Dsp54RfScheduleReason reason,
    Dsp54RfScheduleFifoSnapshot before, uint32_t fifo_count_after,
    uint32_t fifo_generation_after,
    uint64_t host_cycle, uint64_t rtc_mono, uint64_t dsp_steps,
    uint64_t consumed_deadline, uint64_t consumed_events, int consumed_valid,
    Dsp54RfProducerTrigger trigger, Dsp54RfProducerMode mode,
    Dsp54RfWindowReason window_reason,
    Dsp54RfRxBlockGateVector producer_gates)
{
    if (!bc || !before.valid)
        return;
    schedule_fifo_event(bc, reason, before.schedule, host_cycle, rtc_mono,
        dsp_steps, fifo_generation_after, before.fifo_count, fifo_count_after,
        before.fifo_generation, fifo_generation_after, consumed_deadline,
        consumed_events, consumed_valid, 1, 1, trigger, mode, window_reason,
        1, producer_gates);
}

void dsp54_bridge_rf_schedule_boundary(
    Dsp54BridgeCtx *bc, Dsp54RfScheduleEventKind kind,
    Dsp54RfScheduleReason reason)
{
    Dsp54RfScheduleEvent event = {
        .kind = kind,
        .reason = reason,
        .host_cycle = bc ? bc->sem.host_cycle : 0u,
        .rtc_mono = bc ? bc->tick_svc.clock.rtc_mono : 0u,
        .dsp_steps = bc ? bc->tick_svc.clock.dsp_steps : 0u,
        .timestamp_valid = bc ? 1u : 0u,
        .state_valid = 0u,
    };
    dsp54_bridge_rf_schedule_emit(bc, event);
}

static int dsp54_bridge_rf_edge_preflight_impl(
                                   Dsp54BridgeCtx *bridge,
                                   const DspRadioPort *radio, DspClock clock,
                                   uint16_t old_value, uint16_t new_value,
                                   Dsp54RfEdgeEntry entry,
                                   int exact_pc_available, uint16_t exact_pc)
{
    Dsp54RfProtocol protocol = radio
        ? (Dsp54RfProtocol)radio->dsp_image_protocol
        : DSP54_RF_PROTOCOL_UNKNOWN;
    Dsp54RfP04Outcome outcome;
    Dsp54MachineStamp now = { clock.rtc_mono, clock.dsp_steps };
    Dsp54RfEdgeTraceEvent fault;
    const char *trigger;
    int unknown;

    /* The selected-image edge guard applies only to real co-sim. HLE keeps
     * its historical path; unknown P04 outcomes are observed and dispatched
     * through the normal port handler for every protocol. */
    if (!bridge || !bridge->cosim_active)
        return 0;
    if (dsp54_bridge_timed_output_selected(bridge))
        return 0;
    outcome = dsp54_rf_p04_outcome(protocol, new_value);
    unknown = outcome == DSP54_RF_P04_UNKNOWN;
    if (outcome == DSP54_RF_P04_HANDLED ||
        outcome == DSP54_RF_P04_MODELED_PASS_THROUGH)
        return 0;
    fault = (Dsp54RfEdgeTraceEvent){
        .kind = outcome == DSP54_RF_P04_UNSUPPORTED
              ? DSP54_RF_EDGE_FAULT_UNSUPPORTED : DSP54_RF_EDGE_FAULT_UNKNOWN,
        .context_available = g_bc != NULL,
        .image_id = radio ? radio->dsp_image_id : 0u,
        .synth_model = radio ? radio->rf_synth_model : 0u,
        .rf_topology = radio ? radio->rf_topology : 0u,
        .image_error = radio ? radio->dsp_image_error : 0u,
        .protocol = (uint8_t)protocol,
        .port = 0x04u, .old_value = old_value, .new_value = new_value,
        .host_cycle = g_host_cycle,
        .mono_cycle = now.mono_cycles, .dsp_steps = now.dsp_steps,
        .continue_after_emit = (uint8_t)unknown,
        .observation_ordinal = unknown
            ? ++unknown_p04_observations : 0u,
    };
    if (exact_pc_available) {
        fault.pc_status = DSP54_RF_EDGE_PC_AVAILABLE;
        fault.dsp_pc = exact_pc;
    } else {
        fault.pc_status = dsp54_rf_edge_private_pc_status(
            bridge && bridge->dsp != NULL, &fault.dsp_pc);
    }
    dsp54_rf_edge_fault_emit(&fault);
    if (unknown)
        return 0;
    if (g_bc) {
        if (entry == DSP54_RF_EDGE_TICK && new_value == 0x0032u)
            trigger = "rf-edge-p04-0032-tick";
        else if (new_value == 0x0032u)
            trigger = "rf-edge-p04-0032-unsupported";
        else
            trigger = entry == DSP54_RF_EDGE_TICK
                    ? "rf-edge-p04-unsupported-tick"
                    : "rf-edge-p04-unsupported";
        ctsi_unknown_profile_halt(now, trigger, new_value);
    } else
        dsp54_rf_edge_fault_terminate();
    return 1;
}

int dsp54_bridge_rf_edge_preflight(Dsp54BridgeCtx *bridge,
                                   const DspRadioPort *radio, DspClock clock,
                                   uint16_t old_value, uint16_t new_value,
                                   Dsp54RfEdgeEntry entry)
{
    return dsp54_bridge_rf_edge_preflight_impl(
        bridge, radio, clock, old_value, new_value, entry, 0, 0u);
}

int dsp54_bridge_rf_edge_preflight_with_pc(
    Dsp54BridgeCtx *bridge, const DspRadioPort *radio, DspClock clock,
    uint16_t old_value, uint16_t new_value, Dsp54RfEdgeEntry entry,
    uint16_t pc)
{
    return dsp54_bridge_rf_edge_preflight_impl(
        bridge, radio, clock, old_value, new_value, entry, 1, pc);
}

static void c54x_port_write_impl(void *opaque, uint16_t pa, uint16_t val,
                                 int exact_pc_available, uint16_t pc)
{
    if (pa >= 0x0100u)
        return;

    Dsp54BridgeCtx *bridge =
        dsp54_rf_monitor_bridge_from_opaque(opaque, NULL);

    if (pa == 0x04u && !dsp54_bridge_timed_output_selected(bridge)) {
        int handled = exact_pc_available
            ? dsp54_bridge_rf_edge_preflight_with_pc(
                  bridge, bridge ? &bridge->tick_svc.radio : NULL,
                  bridge ? bridge->tick_svc.clock : (DspClock){ 0u, 0u },
                  bridge ? bridge->port4_latch : 0u, val,
                  DSP54_RF_EDGE_PORT_WRITE, pc)
            : dsp54_bridge_rf_edge_preflight(
                  bridge, bridge ? &bridge->tick_svc.radio : NULL,
                  bridge ? bridge->tick_svc.clock : (DspClock){ 0u, 0u },
                  bridge ? bridge->port4_latch : 0u, val,
                  DSP54_RF_EDGE_PORT_WRITE);
        if (handled)
            return;
    }
    dsp54_bridge_port_write_dispatch(opaque, bridge, pa, val,
                                     exact_pc_available, pc);
}

void c54x_port_write(void *opaque, uint16_t pa, uint16_t val)
{
    c54x_port_write_impl(opaque, pa, val, 0, 0u);
}

void c54x_port_write_with_pc(void *opaque, uint16_t pa, uint16_t val,
                             uint16_t pc)
{
    c54x_port_write_impl(opaque, pa, val, 1, pc);
}

/* P03 RX transitions own the optional shared RF block deadline. */
static int rx_admission_trace_late(void)
{
    static int init;
    static int enabled;
    static uint64_t after;
    if (!init) {
        const char *e = getenv("DSP54_RX_ADMISSION_TRACE");
        const char *a = getenv("DSP54_RX_ADMISSION_TRACE_AFTER");
        enabled = e && *e;
        after = a && *a ? strtoull(a, NULL, 0) : 0u;
        init = 1;
    }
    return enabled && g_host_cycle >= after;
}

void dsp54_bridge_rf_edge_p03_transition(
    Dsp54BridgeCtx *bc,
    DspClock svc_clk,
    Dsp54MachineStamp now,
    DspRadioPort svc_radio,
    uint16_t old_rxstream)
{
    if (dsp54_bridge_timed_output_selected(bc))
        return;
    Dsp54RfScheduleSnapshot rf_before;
    uint64_t block_period = 32u * (uint64_t)
        (g_slottimer_scale > 0 ? g_slottimer_scale : 12);
    bc->rf_early_common_slot = 0u;
    if (!old_rxstream && g_rxstream_on) {
        uint64_t arm_now = bc ? svc_clk.rtc_mono : 0u;
        int immediate_profile =
            ctsi_rx_immediate_block_profile_active();
        bc->rf_block_irq_owner = immediate_profile && g_port4_latch == 0x0834u;
        if (!immediate_profile) {
            /* P04=0032 measurement windows stay on the shared
             * CTSI compare.  A later P04 write cannot change this
             * decision without a new P03 transaction. */
            rf_before = dsp54_bridge_rf_schedule_snapshot(bc);
            dsp54_bridge_rf_block_deadline_set(bc, 0u);
            dsp54_bridge_rf_schedule_edge(bc,
                DSP54_RF_SCHEDULE_REASON_P03_RESET, rf_before, g_host_cycle,
                arm_now, now.dsp_steps, 0u, 0u, 0);
        } else if (g_hot_env.ctsi_rx_block_retain_phase && g_dsp &&
            dsp54_diag_data_peek(g_dsp, 0x194Cu) == 0x0050u &&
            g_rf_block_retained_valid) {
            uint64_t retained = g_rf_block_retained_next;
            if (retained <= arm_now) {
                uint64_t elapsed = arm_now - retained;
                uint64_t steps = 1u + elapsed / block_period;
                retained += steps * block_period;
            }
            rf_before = dsp54_bridge_rf_schedule_snapshot(bc);
            dsp54_bridge_rf_block_deadline_set(bc, retained);
            g_rf_block_retained_valid = 0;
            dsp54_bridge_rf_schedule_edge(bc,
                DSP54_RF_SCHEDULE_REASON_P03_RETAINED_RESTORE, rf_before,
                g_host_cycle, arm_now, now.dsp_steps, 0u, 0u, 0);
            fprintf(stderr,
                    "[dsp54] RF-BLOCK-RETAIN-ARM host=%llu "
                    "rtc=%llu deadline=%llu period_qs=32\n",
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)arm_now,
                    (unsigned long long)g_rf_block_next);
        } else {
            rf_before = dsp54_bridge_rf_schedule_snapshot(bc);
            dsp54_bridge_rf_block_deadline_set(bc, arm_now + block_period);
            dsp54_bridge_rf_schedule_edge(bc,
                DSP54_RF_SCHEDULE_REASON_P03_DEFAULT_ARM, rf_before,
                g_host_cycle, arm_now, now.dsp_steps, 0u, 0u, 0);
        }
        if (immediate_profile &&
            (g_hot_env.ctsi_rx_block_align32 ||
             g_hot_env.ctsi_rx_block_counter_align32) && bc && g_dsp &&
            dsp54_diag_data_peek(g_dsp, 0x194Cu) == 0x0050u) {
            uint64_t scale = g_slottimer_scale > 0
                           ? (uint64_t)g_slottimer_scale : 12u;
            int64_t local_qs;
            if (g_hot_env.ctsi_rx_block_counter_align32 &&
                g_hot_env.ctsi_counter_block &&
                g_ctsi_counter_block.valid) {
                local_qs = (int64_t)dsp54_ctsi_counter_value(
                    g_bc, now);
            } else {
                local_qs = ctsi_shared_counter_enabled()
                         ? ctsi_shared_local_qs(now)
                         : (int64_t)(arm_now / scale) +
                           g_ctsi_epoch.phase_bias_qs;
            }
            int64_t phase = local_qs % 32;
            uint32_t to_boundary;
            if (phase < 0)
                phase += 32;
            to_boundary = 32u - (uint32_t)phase;
            if (!to_boundary)
                to_boundary = 32u;
            /* A hardware 32-qs compare is on the local CTSI
             * tick grid.  The normal p03+32 arm above is kept
             * as the default; this opt-in instead enables the
             * next grid edge without consulting BTS time. */
            rf_before = dsp54_bridge_rf_schedule_snapshot(bc);
            dsp54_bridge_rf_block_deadline_set(
                bc, (arm_now / scale + to_boundary) * scale);
            dsp54_bridge_rf_schedule_edge(bc,
                DSP54_RF_SCHEDULE_REASON_P03_ALIGN, rf_before, g_host_cycle,
                arm_now, now.dsp_steps, 0u, 0u, 0);
            fprintf(stderr,
                    "[dsp54] RF-BLOCK-ALIGN32 host=%llu local_qs=%lld "
                    "phase=%u to_boundary=%u deadline=%llu\n",
                    (unsigned long long)g_host_cycle,
                    (long long)local_qs, (unsigned)phase,
                    (unsigned)to_boundary,
                    (unsigned long long)g_rf_block_next);
        }
        rf_before = dsp54_bridge_rf_schedule_snapshot(bc);
        /* Align an early arm with the selected receive window. */
        CobbaRfOwner owner = cobba_rf_owner_from_state(svc_radio.rf);
        if (g_rf_block_next && immediate_profile && owner.radio &&
            (owner.radio->rx_assignment.valid || g_port4_latch == 0x0834u)) {
            Dsp54RfP04Result profile = dsp54_rf_p04_result_for_topology(
                (Dsp54RfProtocol)svc_radio.dsp_image_protocol, g_port4_latch,
                (Dsp54RfTopology)svc_radio.rf_topology);
            uint64_t begin = 0u;
            uint64_t streaming_slot = 0u;
            uint64_t ready = cobba_rf_capture_ready_cycle(&owner,
                profile.capture_geometry, g_slottimer_deadline, &begin, &streaming_slot);
            if (arm_now < begin && ready > g_rf_block_next) {
                dsp54_bridge_rf_block_deadline_set(bc, ready);
                if (!owner.radio->rx_assignment.valid)
                    bc->rf_early_common_slot = streaming_slot;
            }
        }
        ++g_rf_block_generation;
        dsp54_bridge_rf_schedule_edge(bc,
            DSP54_RF_SCHEDULE_REASON_P03_GENERATION_COMMIT, rf_before,
            g_host_cycle, arm_now, now.dsp_steps, 0u, 0u, 0);
        if (g_log || rx_admission_trace_late())
            fprintf(stderr,
                    "[dsp54] RF-BLOCK-ARM gen=%u host=%llu rtc=%llu "
                    "deadline=%llu period_qs=32 mode=%04x desc=%04x "
                    "active_p0f=%04x phasebank=%u p04=%04x "
                    "frame_next=%llu p0f_deadline=%llu "
                    "framelen=%04x epoch_stage=%u\n",
                    g_rf_block_generation,
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)svc_clk.rtc_mono,
                    (unsigned long long)g_rf_block_next,
                    g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u,
                    g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u,
                    g_bc->ctsi_port0f_active_value,
                    (unsigned)g_bc->ctsi_port0f_active_phasebank,
                    g_port4_latch,
                    (unsigned long long)g_frame_tick_next,
                    (unsigned long long)g_slottimer_deadline,
                    g_slottimer_framelen,
                    (unsigned)g_bc->fcch_epoch_stage);
    } else if (old_rxstream && !g_rxstream_on) {
        if (g_log || rx_admission_trace_late())
            fprintf(stderr,
                    "[dsp54] RF-BLOCK-DISARM gen=%u host=%llu rtc=%llu "
                    "deadline=%llu mode=%04x desc=%04x\n",
                    g_rf_block_generation,
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)svc_clk.rtc_mono,
                    (unsigned long long)g_rf_block_next,
                    g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u,
                    g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u);
        if (g_hot_env.ctsi_rx_block_retain_phase && g_dsp &&
            dsp54_diag_data_peek(g_dsp, 0x194Cu) == 0x0050u &&
            g_rf_block_next) {
            rf_before = dsp54_bridge_rf_schedule_snapshot(bc);
            g_rf_block_retained_next = g_rf_block_next;
            g_rf_block_retained_valid = 1;
            dsp54_bridge_rf_schedule_edge(bc,
                DSP54_RF_SCHEDULE_REASON_P03_DISARM, rf_before, g_host_cycle,
                svc_clk.rtc_mono, now.dsp_steps, 0u, 0u, 0);
            fprintf(stderr,
                    "[dsp54] RF-BLOCK-RETAIN-DISARM host=%llu "
                    "rtc=%llu retained=%llu\n",
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)svc_clk.rtc_mono,
                    (unsigned long long)g_rf_block_retained_next);
        }
        rf_before = dsp54_bridge_rf_schedule_snapshot(bc);
        dsp54_bridge_rf_block_deadline_set(bc, 0u);
        dsp54_bridge_rf_schedule_edge(bc,
            DSP54_RF_SCHEDULE_REASON_P03_DISARM, rf_before, g_host_cycle,
            svc_clk.rtc_mono, now.dsp_steps, 0u, 0u, 0);
    }
}
