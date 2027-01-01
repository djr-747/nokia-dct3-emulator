#include "dsp54_bridge_rf_edge.h"
#include "dsp54_bridge_ports_internal.h"

#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_port_trace.h"
#include "dsp54_rf_schedule_trace.h"
#include "dsp54_rf_edge_contract.h"
#include "dsp54_rf_monitor_bridge.h"
#include "dsp54_bridge_prelude.h"
#include "dsp/host/dsp54_synth_trace.h"
#include "dsp54_rf_synth.h"
#include "dsp54_bridge_synth.h"
#include "dsp54_bridge_requests.h"
#include "dsp54_descriptor_oracle.h"
#include "mad2/cobba.h"
#include "gsm/radio/clocks.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "hw/cobba/cobba_rf_phase_contract.h"
#include "hw/cobba/cobba_rf_fcch.h"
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

int dsp54_bridge_plussa_output_selected(const Dsp54BridgeCtx *ctx)
{
    return ctx && ctx->tick_svc.radio.rf_timed_divider &&
        ctx->tick_svc.radio.rf_topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU &&
        dsp54_bridge_rom4_selected(ctx->selected_image_protocol,
                                    ctx->selected_image_protocol_valid);
}

int dsp54_bridge_timed_output_selected(const Dsp54BridgeCtx *ctx)
{
    /* Timed synth outputs are distinct from the shared frame timer. */
    return ctx && ctx->selected_image_protocol_valid &&
        (ctx->selected_image_protocol == DSP54_RF_PROTOCOL_ROM5 ||
         ctx->selected_image_protocol == DSP54_RF_PROTOCOL_ROM6);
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
    /* The bench observes PA1 alone. Keep chip delivery
     * separate from completion reporting, including for opaque words. */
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
    /* Provisional on HAGAR. All cold NSM-3 M1 pairs left PA1.12 clear.
     * Stock firmware raises P0C.5 after the first P04 and can lower it
     * before the last compare. The reset pin is not a return signal.
     * See docs/board-profiles.md for the missing hardware discriminator. */
    if (ctx->tick_svc.radio.rf_topology != DSP54_RF_TOPOLOGY_HAGAR ||
        pending->p0c5)
        dsp54_bridge_requests_timed_output_complete(ctx, now);
}

void dsp54_bridge_timed_output_service(Dsp54BridgeCtx *ctx,
                                      Dsp54MachineStamp now,
                                      uint64_t host_cycle)
{
    Dsp54BridgeTimedOutputEvent pending;

    const bool plussa = dsp54_bridge_plussa_output_selected(ctx);
    if (!plussa && !dsp54_bridge_timed_output_selected(ctx))
        return;
    if (!dsp54_bridge_timed_output_take_due(&ctx->timed_output,
                                            now.mono_cycles, &pending))
        return;
    if (plussa) {
        /* A zero P30 clocks a normal PLUSSA transfer. The completion
         * request advances the DSP's command queue even for setup words. */
        const unsigned pair = DSP54_TIMED_OUTPUT_P31_VALID | DSP54_TIMED_OUTPUT_P32_VALID;
        if ((pending.valid_mask & pair) == pair)
            dsp54_rf_synth_plussa_deliver(ctx, pending.target, pending.p31, pending.p32);
        dsp54_bridge_requests_timed_output_complete(ctx, now);
    } else {
        timed_output_deliver(ctx, &pending, host_cycle, now);
    }
}

static void timed_output_observe_p0c(Dsp54BridgeCtx *ctx, uint16_t value)
{
    if (ctx->tick_svc.radio.rf_topology == DSP54_RF_TOPOLOGY_HAGAR &&
        ctx->timed_output.pending && (value & 0x0020u))
        ctx->timed_output.pending_p0c5 = 1u;
}

int dsp54_bridge_timed_output_port_write(Dsp54BridgeCtx *ctx,
                                         uint16_t port, uint16_t value,
                                         Dsp54MachineStamp now,
                                         uint64_t host_cycle)
{
    Dsp54BridgeTimedOutputStatus result;

    if (!dsp54_timed_output_port(port))
        return 0;
    if (dsp54_bridge_plussa_output_selected(ctx)) {
        /* NME-3 masks P01.12 during the direct power sweep. There is no
         * P04 per pair then. A masked P04 still latches a capture profile
         * and leaves any previously queued transfer in flight. */
        if (port != 0x30u && (ctx->requests.mask & DSP54_REQUEST_OUTPUT_COMPLETE_BIT))
            return 0;
    } else if (!dsp54_bridge_timed_output_selected(ctx)) {
        return 0;
    }
    if (port == 0x0Cu) {
        /* Sample the new level only after the old compare at equality. */
        if (ctx->tick_svc.radio.rf_topology == DSP54_RF_TOPOLOGY_HAGAR) {
            dsp54_bridge_timed_output_service(ctx, now, host_cycle);
            timed_output_observe_p0c(ctx, value);
        }
        return 0; /* the regular port handler owns the latch */
    }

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
    timed_output_observe_p0c(ctx, ctx->port0c_latch);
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
    Dsp54RfScheduleSnapshot snapshot = { 0 };
    if (!bc)
        return snapshot;
    snapshot.active_deadline = bc->rf_block_next;
    snapshot.rf_block_generation = bc->rf_block_generation;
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

    period = 32u * GSM_QS_PER_MCU_CYCLE;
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
    else
        event.before = event.after = (Dsp54RfScheduleSnapshot){ 0 };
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

static inline __attribute__((always_inline))
void c54x_port_write_impl(void *opaque, uint16_t pa, uint16_t val,
                          int exact_pc_available, uint16_t pc, bool observed)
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
    if (observed)
        dsp54_bridge_port_write_observed(opaque, bridge, pa, val, exact_pc_available, pc);
    else
        dsp54_bridge_port_write_dispatch(opaque, bridge, pa, val, exact_pc_available, pc);
}

void c54x_port_write(void *opaque, uint16_t pa, uint16_t val)
{
    /* Direct, legacy injections have no issuing PC. Keep diagnostics
     * available to fixtures without installing this path on the core. */
    c54x_port_write_impl(opaque, pa, val, 0, 0u, true);
}

void c54x_port_write_with_pc(void *opaque, uint16_t pa, uint16_t val,
                             uint16_t pc)
{
    c54x_port_write_impl(opaque, pa, val, 1, pc, false);
}

void dsp54_observed_port_write(void *opaque, uint16_t pa, uint16_t val, uint16_t pc)
{
    c54x_port_write_impl(opaque, pa, val, 1, pc, true);
}

/* A receive window can open before a new slot is readable.
 * Wait for the selected bank without consuming the previous one. */
static uint64_t capture_deadline(const Dsp54BridgeCtx *bc, CobbaRfOwner *owner,
                                 uint64_t now, uint64_t deadline)
{
    const DspRadioPort *radio = &bc->tick_svc.radio;
    /* The P04 receive bank works with either synthesiser interface.
     * The first paging burst may use 0299, followed by three on 0834. */
    if (!deadline || !owner->radio ||
        (!owner->radio->rx_assignment.valid && bc->port4_latch != 0x0834u &&
         !(bc->port4_latch == 0x0299u &&
           radio->rf_topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU &&
           radio->dsp_image_protocol == DSP54_RF_PROTOCOL_ROM4)))
        return deadline;
    const GsmRadioCaptureGeometry geometry = dsp54_rf_p04_geometry(
        radio->dsp_image_protocol, bc->port4_latch, radio->rf_topology,
        owner->bts_locked && *owner->bts_locked && !owner->radio->rx_assignment.valid);
    uint64_t begin = 0;
    uint64_t ready = cobba_rf_capture_ready_cycle(owner, geometry,
        bc->rf_frame_counter.fine_deadline, &begin, NULL);
    return now < begin && ready > deadline ? ready : deadline;
}

/* On boards without a separate timed output port, P03 also starts
 * the receive clock. A stored P09 target replaces the P03 timer where
 * the hardware has a comparator. */
static void p03_clock(Dsp54BridgeCtx *bc, CobbaRfOwner *owner, Dsp54MachineStamp now,
                      bool opening, bool pa09)
{
    const bool hunt = opening && ctsi_rx_deferred_block_profile_active();
    if (hunt)
        bc->rx.epoch = FCCH_EPOCH_REFINEMENT;
    if (pa09) {
        Dsp54Pa09CompareState *pa = &bc->pa09_compare;
        if (opening && dsp54_bridge_pa09_probe_arm(bc, pa->target, now,
                bc->sem.host_cycle) == DSP54_RF_COUNTER_OK)
            pa->deadline_rtc_mono = capture_deadline(
                bc, owner, now.mono_cycles, pa->deadline_rtc_mono);
        return;
    }
    Dsp54RfScheduleSnapshot rf_before;
    const bool trace = g_log || (g_hot_env.rx_admission_trace &&
                                  g_host_cycle >= g_hot_env.rx_admission_trace_after);
    uint64_t block_period = 32u * GSM_QS_PER_MCU_CYCLE;
    if (opening) {
        uint64_t arm_now = now.mono_cycles;
        /* A parked frame compare cannot start the hunt. The P03 edge
         * enables the sample clock even while both targets are parked. */
        int immediate_profile = hunt || ctsi_rx_immediate_block_profile_active();
        /* Only the finite gain and serving bursts keep INT0 after
         * P03 closes. Initial and deferred hunts need frame IRQs. */
        const bool rom4 = dsp54_bridge_rom4_selected(
            bc->selected_image_protocol, bc->selected_image_protocol_valid);
        bc->rf_block_irq_owner = immediate_profile &&
            (g_port4_latch == 0x0834u || (rom4 && g_port4_latch == 0x0299u));
        if (!immediate_profile) {
            /* P04=0032 measurement windows stay on the shared
             * CTSI compare.  A later P04 write cannot change this
             * decision without a new P03 transaction. */
            rf_before = dsp54_bridge_rf_schedule_snapshot(bc);
            dsp54_bridge_rf_block_deadline_set(bc, 0u);
            dsp54_bridge_rf_schedule_edge(bc,
                DSP54_RF_SCHEDULE_REASON_P03_RESET, rf_before, g_host_cycle,
                arm_now, now.dsp_steps, 0u, 0u, 0);
        } else {
            rf_before = dsp54_bridge_rf_schedule_snapshot(bc);
            dsp54_bridge_rf_block_deadline_set(bc, arm_now + block_period);
            dsp54_bridge_rf_schedule_edge(bc,
                DSP54_RF_SCHEDULE_REASON_P03_DEFAULT_ARM, rf_before,
                g_host_cycle, arm_now, now.dsp_steps, 0u, 0u, 0);
        }
        rf_before = dsp54_bridge_rf_schedule_snapshot(bc);
        if (immediate_profile && g_rf_block_next) {
            uint64_t deadline = capture_deadline(bc, owner, arm_now, g_rf_block_next);
            if (deadline != g_rf_block_next)
                dsp54_bridge_rf_block_deadline_set(bc, deadline);
        }
        ++g_rf_block_generation;
        dsp54_bridge_rf_schedule_edge(bc,
            DSP54_RF_SCHEDULE_REASON_P03_GENERATION_COMMIT, rf_before,
            g_host_cycle, arm_now, now.dsp_steps, 0u, 0u, 0);
        if (trace)
            fprintf(stderr,
                    "[dsp54] RF-BLOCK-ARM gen=%u host=%llu rtc=%llu "
                    "deadline=%llu period_qs=32 mode=%04x desc=%04x "
                    "active_p0f=%04x phasebank=%u p04=%04x "
                    "frame_next=%llu p0f_deadline=%llu "
                    "framelen=%04x epoch_stage=%u\n",
                    g_rf_block_generation,
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)now.mono_cycles,
                    (unsigned long long)g_rf_block_next,
                    g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u,
                    g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u,
                    g_bc->rf_frame_counter.compare,
                    (unsigned)g_bc->rx.compare_selected,
                    g_port4_latch,
                    (unsigned long long)g_frame_tick_next,
                    (unsigned long long)g_bc->rf_frame_counter.fine_deadline,
                    g_bc->rf_frame_counter.counter.top,
                    (unsigned)g_bc->rx.epoch);
    } else {
        if (trace)
            fprintf(stderr,
                    "[dsp54] RF-BLOCK-DISARM gen=%u host=%llu rtc=%llu "
                    "deadline=%llu mode=%04x desc=%04x\n",
                    g_rf_block_generation,
                    (unsigned long long)g_host_cycle,
                    (unsigned long long)now.mono_cycles,
                    (unsigned long long)g_rf_block_next,
                    g_dsp ? dsp54_diag_data_peek(g_dsp, 0x00ACu) : 0u,
                    g_dsp ? dsp54_diag_data_peek(g_dsp, 0x194Cu) : 0u);
        rf_before = dsp54_bridge_rf_schedule_snapshot(bc);
        dsp54_bridge_rf_block_deadline_set(bc, 0u);
        dsp54_bridge_rf_schedule_edge(bc,
            DSP54_RF_SCHEDULE_REASON_P03_DISARM, rf_before, g_host_cycle,
            now.mono_cycles, now.dsp_steps, 0u, 0u, 0);
    }
}

/* Keep the acquisition replay separate from the physical block clock.
 * Neither the timed interface nor the early P09 receiver uses it. */
static bool acquisition_replay(const Dsp54BridgeCtx *bc)
{
    return bc->tick_svc.radio.rf_topology != DSP54_RF_TOPOLOGY_PLUSSA_CRFU &&
           !dsp54_bridge_requests_selected(bc);
}

/* The ROM5 and ROM6 timed-output path hands acquisition to the radio
 * once. A stable frame alone is insufficient. Before the first access
 * burst, a scan lock can expire while the receiver is still searching. */
void dsp54_bridge_rf_frame_top(Dsp54BridgeCtx *bc, CobbaRfOwner *owner,
                               Dsp54MachineStamp now, uint16_t value)
{
    if (!owner->radio || value != GSM_QS_PER_FRAME - 1u ||
        bc->acquisition_committed ||
        !dsp54_acquisition_frame(&bc->acquisition, now.mono_cycles))
        return;
    if (!cobba_rf_enabled(owner) || !owner->bts_locked || *owner->bts_locked ||
        !owner->bts || !owner->bts->rach.request_count)
        return;

    cobba_rf_align_sch(owner);
    cobba_meas_join_update(bc, owner->handset ? owner->handset->synth_arfcn : 0u);
    cobba_rf_ctsi_sync_consume(owner);
    bc->acquisition_committed = 1u;
}

void dsp54_bridge_rf_write_p09(Dsp54BridgeCtx *bc, CobbaRfOwner *owner,
                               Dsp54MachineStamp now, uint16_t value)
{
    Dsp54RfTopology topology = bc->tick_svc.radio.rf_topology;
    if (bc->pa09_compare.mode == DSP54_PA09_PROBE_DISABLED)
        dsp54_bridge_pa09_probe_configure(bc, topology);
    if (!dsp54_bridge_pa09_scheduler_owned(bc))
        return;
    if (topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU && !bc->sem.rxstream_on) {
        bc->pa09_compare.target = value;
        return;
    }
    if (acquisition_replay(bc))
        dsp54_bridge_pa09_probe_guest_arm(bc, owner, bc->sem.rxstream_on != 0u);
    (void)dsp54_bridge_pa09_probe_arm(bc, value, now, bc->sem.host_cycle);
}

/* P03 gates the DSP readout. It does not restart the air clock.
 * Preserve the peripheral level on every write, but only change the
 * capture, schedule or interrupt on a real transition. */
bool dsp54_bridge_rf_write_p03(Dsp54BridgeCtx *bc, CobbaRfOwner *owner,
                               Dsp54MachineStamp now, uint16_t value)
{
    const bool open = (value & 1u) != 0u;
    if (open == bc->sem.rxstream_on) {
        cobba_rf_set_rx_enabled(owner, open);
        return false;
    }
    bc->sem.rxstream_on = open;
    const bool pa09 = dsp54_bridge_pa09_scheduler_owned(bc);
    if (open) {
        bc->rx.frame_hold = 0u;
        if (pa09)
            cobba_rf_discard_closed_capture(owner);
    } else if (pa09) {
        dsp54_bridge_pa09_probe_cancel(bc, now, bc->sem.host_cycle,
                                       DSP54_PA09_CANCEL_RX_CLOSED);
    }
    cobba_rf_set_rx_enabled(owner, open);
    if (open)
        cobba_rf_traffic_service_note(owner);
    bool replay_irq = false;
    if (acquisition_replay(bc)) {
        if (open)
            dsp54_bridge_pa09_probe_acquisition_open(bc, owner);
        else
            replay_irq = dsp54_bridge_pa09_probe_acquisition_close(bc);
    }
    bc->sem.rf_capture_readout_armed = 0u;
    if (open) {
        rf_capture_p03_assigned_handoff(now, owner);
    } else {
        cobba_rf_latched_capture_setup_invalidate(owner);
        bc->rx.capture_step = 0u;
    }
    rf_capture_lifecycle_emit(now, owner, open ? "p03-arm" : "p03-disarm",
                              open ? "rx-enable" : "rx-disable");
    if (!dsp54_bridge_timed_output_selected(bc))
        p03_clock(bc, owner, now, open, pa09);
    if (open) {
        rf_window_begin();
        return false;
    }

    /* NSE-3 retains the last flag when the receive window closes. */
    const bool retain = pa09 && bc->tick_svc.radio.rf_topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU;
    const bool clear = bc->dsp && !retain;
    if (clear) {
        dsp54_interrupt_clear(bc->dsp, 16);
        if (replay_irq)
            dsp54_bridge_interrupt(bc, 16);
    }
    rf_window_end();
    return clear;
}
