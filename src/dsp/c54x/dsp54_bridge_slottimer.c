#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_hot_env.h"
#include "dsp54_bridge_ports_internal.h"
#include "dsp54_bridge_tx_monitor.h"
#include "dsp54_rf_edge_contract.h"
#include "dsp/host/dsp54_rf_edge_trace.h"

#include <stdio.h>

uint64_t dsp54_bridge_slot_deadline(const Dsp54BridgeCtx *bridge)
{
    const Dsp54BridgeRfCounter *state = &bridge->rf_frame_counter;
    if (!dsp54_bridge_rf_counter_selected(bridge->selected_image_protocol,
                                          bridge->selected_image_protocol_valid))
        return UINT64_MAX;
    uint64_t fine = state->compare_armed ? state->fine_deadline : UINT64_MAX;
    if (state->load_deadline && state->load_deadline < fine)
        fine = state->load_deadline;
    return state->coarse_deadline && state->coarse_deadline < fine
        ? state->coarse_deadline : fine;
}

/* The four port clocks constrain both ordinary and quiet grants.
 * After servicing a compare, ignore that edge until it is rearmed.
 * The serial controller can still request service at the same stamp. */
uint64_t dsp54_bridge_port_deadline(const Dsp54BridgeCtx *bridge, uint64_t first_compare)
{
    const Dsp54Pa09CompareState *pa09 = &bridge->pa09_compare;
    uint64_t due = dsp54_bridge_timed_output_deadline(&bridge->timed_output);
    if (due < first_compare)
        due = UINT64_MAX;
    if (pa09->pending && pa09->deadline_rtc_mono >= first_compare &&
        pa09->deadline_rtc_mono < due)
        due = pa09->deadline_rtc_mono;
    uint64_t slot = dsp54_bridge_slot_deadline(bridge);
    if (slot >= first_compare && slot < due)
        due = slot;
    uint64_t serial = dsp54_accessory_deadline(&bridge->accessory);
    return serial < due ? serial : due;
}

/* P0D runs before timer programming on all three measured parts.
 * Use machine power-on as the phase origin. HOLD does not reload it. */
void dsp54_bridge_counter_power_on(Dsp54BridgeCtx *ctx, uint64_t rtc_mono)
{
    if (!ctx || !dsp54_bridge_rf_counter_selected(ctx->selected_image_protocol,
                                                   ctx->selected_image_protocol_valid))
        return;
    Dsp54BridgeRfCounter *state = &ctx->rf_frame_counter;
    dsp54_bridge_rf_counter_write_top(state, 0x3fffu, rtc_mono);
    dsp54_bridge_rf_counter_write_load(state, 0u, rtc_mono);
    dsp54_bridge_rf_counter_write_compare(state, 0x3fffu);
    dsp54_bridge_counter_schedule(
        ctx, (Dsp54MachineStamp){rtc_mono, ctx->tick_svc.clock.dsp_steps},
        DSP54_RF_COUNTER_INCLUDE_CURRENT, DSP54_RF_COUNTER_OP_SCHEDULE,
        state->compare);
}

/* Three hardware latches share INT1. PA2 gates the sampled line,
 * independently of PA1 W1C and the DSP core IFR. */
static void assert_requests(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                            uint16_t bits)
{
    uint16_t before = dsp54_bridge_requests_assert(bridge, now, bits);
    dsp54_bridge_trace_pa1(bridge, now, DSP54_RF_COUNTER_P01_CAUSE_TIMER_ASSERT,
                           before, bits, NULL);
    cmdlevel_eval();
}

static int coarse_equal(const Dsp54BridgeRfCounter *state, uint64_t cycles)
{
    uint16_t count;
    return dsp54_rf_counter_read_rollovers(
               &state->counter, cycles / GSM_QS_PER_MCU_CYCLE, &count)
               == DSP54_RF_COUNTER_OK && count == state->coarse_compare;
}

/* No second clock. The next P12 edge is a whole number of carries
 * from the current P0D, even if the fine compare is unreachable. */
static void schedule_coarse(Dsp54BridgeRfCounter *state, uint64_t cycles)
{
    uint64_t tick;
    state->coarse_deadline =
        dsp54_rf_counter_next_coarse(&state->counter,
            cycles / GSM_QS_PER_MCU_CYCLE, state->coarse_compare, &tick)
            == DSP54_RF_COUNTER_OK && tick <= UINT64_MAX / GSM_QS_PER_MCU_CYCLE
        ? tick * GSM_QS_PER_MCU_CYCLE : 0u;
}

void dsp54_bridge_coarse_write(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                                uint16_t port, uint16_t value)
{
    Dsp54BridgeRfCounter *state = &bridge->rf_frame_counter;
    dsp54_bridge_slottimer_service(bridge, now);
    const int was_equal = coarse_equal(state, now.mono_cycles);
    value &= 0x01ffu;
    if (port == 0x12u)
        state->coarse_compare = value;
    else if (dsp54_rf_counter_write_coarse(&state->counter,
                 now.mono_cycles / GSM_QS_PER_MCU_CYCLE, port == 0x11u, value)
                 != DSP54_RF_COUNTER_OK)
        return;
    schedule_coarse(state, now.mono_cycles);
    if (!was_equal && coarse_equal(state, now.mono_cycles)) {
        uint16_t fine;
        uint16_t bits = DSP54_REQUEST_COARSE;
        if (state->compare_armed && dsp54_bridge_rf_counter_read(
                state, now.mono_cycles, &fine) == DSP54_RF_COUNTER_OK &&
                fine == state->compare)
            bits |= DSP54_REQUEST_PAIRED;
        assert_requests(bridge, now, bits);
    }
}

Dsp54BridgeRfCounterStamp dsp54_bridge_counter_stamp(
    const Dsp54BridgeCtx *bridge, Dsp54MachineStamp now)
{
    Dsp54BridgeRfCounterStamp stamp = { 0 };

    if (!bridge)
        return stamp;
    stamp.selected_protocol = bridge->selected_image_protocol;
    stamp.selected_protocol_valid = bridge->selected_image_protocol_valid;
    stamp.active_armed = bridge->rf_frame_counter.compare_armed;
    stamp.rtc_mono = now.mono_cycles;
    stamp.host_cycle = bridge->sem.host_cycle;
    stamp.dsp_steps = now.dsp_steps;
    stamp.active_deadline = bridge->rf_frame_counter.fine_deadline;
    return stamp;
}

/* Programming and expiry replace the same absolute deadline. */
static void schedule_counter(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
    Dsp54RfCounterEqualityPolicy policy, Dsp54RfCounterOp operation,
    uint16_t value, uint64_t earliest)
{
    Dsp54BridgeRfCounter *state = &bridge->rf_frame_counter;
    uint64_t deadline = 0u;
    hot_env_lazy();
    if (bridge->sem.rf_runtime)
        bridge->sem.rf_runtime->tail_until = 0;
    Dsp54RfCounterStatus status = dsp54_bridge_rf_counter_deadline(
        state, earliest, policy, &deadline);
    state->compare_armed = status == DSP54_RF_COUNTER_OK;
    state->fine_deadline = state->compare_armed ? deadline : 0u;
    if (operation != DSP54_RF_COUNTER_OP_COMPARE)
        schedule_coarse(state, now.mono_cycles);

    Dsp54BridgeRfCounterStamp stamp = dsp54_bridge_counter_stamp(bridge, now);
    dsp54_bridge_rf_counter_trace(
        state, stamp, DSP54_RF_COUNTER_EVENT_SCHEDULE, operation,
        g_hot_env.ctsi_port0f_trace, value,
        operation == DSP54_RF_COUNTER_OP_REARM ? status : DSP54_RF_COUNTER_OK);
    if (status == DSP54_RF_COUNTER_TIME_OVERFLOW ||
        status == DSP54_RF_COUNTER_TIME_REWOUND ||
        status == DSP54_RF_COUNTER_INVALID_ARGUMENT)
        dsp54_bridge_rf_counter_trace(state, stamp,
            DSP54_RF_COUNTER_EVENT_REARM_ERROR, operation, 0, value, status);
}

void dsp54_bridge_counter_schedule(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
    Dsp54RfCounterEqualityPolicy policy, Dsp54RfCounterOp operation,
    uint16_t value)
{
    schedule_counter(bridge, now, policy, operation, value, now.mono_cycles);
}

static void apply_load(Dsp54BridgeCtx *ctx, Dsp54MachineStamp now,
                       Dsp54RfCounterEqualityPolicy policy, uint16_t value)
{
    Dsp54BridgeRfCounter *state = &ctx->rf_frame_counter;
    Dsp54RfCounterStatus status = dsp54_bridge_rf_counter_write_load(
        state, value, now.mono_cycles);
    if (status != DSP54_RF_COUNTER_OK) {
        dsp54_bridge_rf_counter_reject(state, dsp54_bridge_counter_stamp(ctx, now),
                                        DSP54_RF_COUNTER_OP_LOAD, value, status);
        return;
    }
    if (dsp54_bridge_rf_counter_selected(ctx->selected_image_protocol,
                                         ctx->selected_image_protocol_valid)) {
        dsp54_bridge_counter_schedule(ctx, now, policy, DSP54_RF_COUNTER_OP_LOAD, value);
        dsp54_bridge_timed_output_counter_reprogrammed(ctx, now, ctx->sem.host_cycle);
    }
    if (dsp54_bridge_pa09_scheduler_owned(ctx))
        dsp54_bridge_pa09_probe_counter_reprogrammed(ctx, now, ctx->sem.host_cycle);
}

void dsp54_bridge_phase_write(Dsp54BridgeCtx *ctx, Dsp54MachineStamp now,
                               Dsp54RfCounterEqualityPolicy policy, uint16_t value)
{
    uint64_t transfer;
    if (!dsp54_bridge_phase_cycle(ctx, true, &transfer)) {
        apply_load(ctx, now, policy, value);
        return;
    }
    /* The 6110 can return the old count across multiple PORTRs. Use
     * the first fine edge after two reference clocks of settling. The
     * interval is a model within the rx_load and rx_ramp observations,
     * not a measurement of the synchroniser circuit. */
    if (transfer > UINT64_MAX - GSM_QS_PER_MCU_CYCLE - 2u) {
        dsp54_bridge_rf_counter_reject(&ctx->rf_frame_counter,
            dsp54_bridge_counter_stamp(ctx, now), DSP54_RF_COUNTER_OP_LOAD,
            value, DSP54_RF_COUNTER_TIME_OVERFLOW);
        return;
    }
    uint64_t ready = transfer + 2u;
    ctx->rf_frame_counter.load_word = value;
    ctx->rf_frame_counter.load_deadline =
        ready + GSM_QS_PER_MCU_CYCLE - ready % GSM_QS_PER_MCU_CYCLE;
}

uint16_t dsp54_bridge_phase_read(const Dsp54BridgeCtx *ctx, uint64_t rtc)
{
    const Dsp54BridgeRfCounter *state = &ctx->rf_frame_counter;
    uint64_t sample;
    if (!dsp54_bridge_phase_cycle(ctx, false, &sample))
        sample = rtc;
    uint16_t count = 0;
    if (state->load_deadline && sample >= state->load_deadline) {
        Dsp54RfCounter projected = state->counter;
        /* A read may complete after the next counter edge. Project
         * that read without bringing forward the interrupt or BTS. */
        if (dsp54_rf_counter_load(&projected, state->load_word,
                state->load_deadline / GSM_QS_PER_MCU_CYCLE) == DSP54_RF_COUNTER_OK)
            dsp54_rf_counter_read(&projected, sample / GSM_QS_PER_MCU_CYCLE, &count);
    } else {
        dsp54_bridge_rf_counter_read(state, sample, &count);
    }
    return count;
}

static Dsp54RfCounterEqualityPolicy counter_write_policy(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now)
{
    /* A compare write can replace a match before post-slice service. */
    dsp54_bridge_slottimer_service(bridge, now);

    /* Once the match has been delivered, schedule only a future match. */
    uint64_t last = bridge->rf_frame_counter.last_match_plus_one;
    return last && now.mono_cycles - (last - 1u) < GSM_QS_PER_MCU_CYCLE
        ? DSP54_RF_COUNTER_STRICTLY_FUTURE
        : DSP54_RF_COUNTER_INCLUDE_CURRENT;
}

/* ROM4 can commit P29 one frame before SCH, with P0F still ahead in
 * the current frame. Load the running counter now, but qualify the
 * first fine compare against the same burst as the FIFO. Coarse
 * carries and the register trace still use the actual load stamp. */
void ctsi_counter_acquire(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                          uint16_t phase, uint64_t first_block)
{
    Dsp54RfCounterEqualityPolicy policy = counter_write_policy(bridge, now);
    if (dsp54_bridge_rf_counter_write_load(&bridge->rf_frame_counter, phase,
                                            now.mono_cycles) != DSP54_RF_COUNTER_OK)
        return;
    if (first_block > now.mono_cycles)
        policy = DSP54_RF_COUNTER_INCLUDE_CURRENT;
    else
        first_block = now.mono_cycles;
    schedule_counter(bridge, now, policy, DSP54_RF_COUNTER_OP_LOAD, phase, first_block);
}

static void c54x_complete_rach_tx(Dsp54BridgeCtx *bridge,
                                  uint16_t active_p0f,
                                  uint64_t release_deadline)
{
    const DspRadioPort *radio = &bridge->tick_svc.radio;
    uint64_t request_cycle = 0u;
    int p27_release = dsp54_tx_release(dsp54_tx_port(bridge), active_p0f, &request_cycle);
    if (!p27_release)
        return;
    Dsp54RfRachTxOrigin origin = dsp54_rf_rach_tx_origin(
        (Dsp54RfProtocol)bridge->selected_image_protocol,
        bridge->selected_image_protocol_valid,
        (Dsp54RfTopology)radio->rf_topology,
        request_cycle, release_deadline);

    if (p27_release > 0 && origin.kind == DSP54_RF_RACH_TX_ORIGIN_UNMODELED) {
        Dsp54RfEdgeTraceEvent fault = {
            .kind = DSP54_RF_EDGE_FAULT_UNSUPPORTED,
            .context_available = 1u,
            .image_id = radio->dsp_image_id,
            .synth_model = radio->rf_synth_model,
            .rf_topology = radio->rf_topology,
            .image_error = radio->dsp_image_error,
            .protocol = bridge->selected_image_protocol,
            .port = 0x0fu, .new_value = active_p0f,
            .host_cycle = g_host_cycle,
            .mono_cycle = bridge->tick_svc.clock.rtc_mono,
            .dsp_steps = bridge->tick_svc.clock.dsp_steps,
        };
        fault.pc_status = dsp54_rf_edge_private_pc_status(
            bridge->dsp != NULL, &fault.dsp_pc);
        dsp54_rf_edge_fault_emit(&fault);
        dsp54_rf_edge_fault_terminate();
        return;
    }

    if (g_hot_env.rach_tx_timing_trace) {
        DspRadioReceiver rx;
        bool radio_on = dsp_radio_read_receiver(radio, &rx) && rx.on;
        uint64_t frame_next = ctsi_sch_frame_next(bridge, release_deadline);
        fprintf(stderr,
                "[dsp54] RACH-TX-TIMING release=%llu "
                "request=%llu service=%llu epoch_valid=%u "
                "rel=%d radio_on=%u "
                "sch_origin=%llu epoch_next=%llu "
                "anchor_gen=%llu\n",
                (unsigned long long)release_deadline,
                (unsigned long long)request_cycle,
                (unsigned long long)g_host_cycle,
                (unsigned)(bridge->sch_frame_origin != 0u),
                p27_release, radio_on ? 1u : 0u,
                (unsigned long long)bridge->sch_frame_origin,
                (unsigned long long)frame_next,
                (unsigned long long)g_rf_sync_generation);
    }
    Dsp54RachTiming timing = {
        .request = request_cycle,
        .release = release_deadline,
        .air_start = origin.air_start_cycle,
        .report = origin.report_edge == DSP54_RF_RACH_REPORT_REQUEST_EDGE
            ? request_cycle : origin.air_start_cycle,
    };
    (void)dsp54_bridge_rach_tx(bridge, bridge->dsp, radio, p27_release,
                               bridge->p27_tx.words, timing);
}

/* A pending phase load must leave the old count readable up to its
 * edge. Port and post-slice service handle the remainder of this grant. */
void dsp54_bridge_slot_enter(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now)
{
    uint64_t load = bridge->rf_frame_counter.load_deadline;
    if (load && load > bridge->sem.dsp_advanced_cycle && load <= now.mono_cycles)
        now.mono_cycles = load - 1u;
    dsp54_bridge_slottimer_service(bridge, now);
}

/* A compare can mature during the grant that replaces it. Consume
 * that deadline exactly once before publishing the new target. */
static void service_due_slot(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now)
{
    Dsp54BridgeRfCounter *state = &bridge->rf_frame_counter;
    if (state->load_deadline && state->load_deadline <= now.mono_cycles) {
        Dsp54MachineStamp edge = {state->load_deadline, now.dsp_steps};
        state->load_deadline = 0;
        apply_load(bridge, edge, DSP54_RF_COUNTER_INCLUDE_CURRENT, state->load_word);
        if (dsp54_bridge_slot_deadline(bridge) > now.mono_cycles)
            return;
    }
    const uint64_t deadline = state->fine_deadline;
    const uint16_t target = state->compare;
    const int coarse_due = state->coarse_deadline &&
                           state->coarse_deadline <= now.mono_cycles;
    uint16_t bits = coarse_due ? DSP54_REQUEST_COARSE : 0u;
    if (!state->compare_armed || deadline > now.mono_cycles) {
        schedule_coarse(state, now.mono_cycles);
        assert_requests(bridge, now, bits);
        return;
    }
    bits |= DSP54_REQUEST_TIMER;
    /* A long grant may span both the carry and the later fine edge. */
    if (coarse_equal(state, deadline) ||
        (coarse_due && now.mono_cycles - state->coarse_deadline >=
                           target * (uint64_t)GSM_QS_PER_MCU_CYCLE))
        bits |= DSP54_REQUEST_PAIRED;
    dsp54_bridge_rf_counter_trace(
        &bridge->rf_frame_counter, dsp54_bridge_counter_stamp(bridge, now),
        DSP54_RF_COUNTER_EVENT_EXPIRY, DSP54_RF_COUNTER_OP_EXPIRY,
        g_hot_env.ctsi_port0f_trace, target, DSP54_RF_COUNTER_OK);
    c54x_complete_rach_tx(bridge, target, deadline);

    if (dsp54_bridge_rom4_selected(bridge->selected_image_protocol,
                                   bridge->selected_image_protocol_valid)) {
        /* Closing P03.0 consumes the capture latch. A queued return to
         * the serving carrier still holds P03.8 across the fine compare. */
        const Dsp54BridgeTimedOutput *out = &bridge->timed_output;
        uint16_t profile = bridge->port4_latch;
        if (!profile && out->pending && out->deadline_valid &&
            dsp54_bridge_plussa_output_selected(bridge))
            profile = out->target;
        g_port3_latch = ctsi_p03_compare_completion(
            g_port3_latch, target, bridge->rx.compare_selected, profile,
            (Dsp54RfTopology)bridge->tick_svc.radio.rf_topology);
    }
    dsp54_bridge_counter_schedule(
        bridge, now, DSP54_RF_COUNTER_STRICTLY_FUTURE,
        DSP54_RF_COUNTER_OP_REARM, target);
    state->last_match_plus_one = deadline + 1u;
    ++state->fine_matches;
    assert_requests(bridge, now, bits);
}


void dsp54_bridge_slottimer_service(Dsp54BridgeCtx *bridge,
                                    Dsp54MachineStamp now)
{
    if (!bridge || !bridge->dsp_run)
        return;
    if (bridge->timed_output.pending && dsp54_bridge_plussa_output_selected(bridge))
        dsp54_bridge_timed_output_service(bridge, now, bridge->sem.host_cycle);
    if (dsp54_bridge_slot_deadline(bridge) <= now.mono_cycles)
        service_due_slot(bridge, now);
}

/* A bound image selects the P0F arm word. Unsupported protocols
 * cannot inherit the request timing of the last attached handset. */
void dsp54_bridge_tx_compare(Dsp54BridgeCtx *ctx, uint16_t value, uint64_t write_cycle)
{
    uint8_t protocol = ctx->selected_image_protocol;
    uint8_t valid = ctx->selected_image_protocol_valid;
    uint16_t arm = dsp54_bridge_rom4_selected(protocol, valid) ? 0x0612u :
                   dsp54_bridge_rf_counter_selected(protocol, valid) ? 0x0604u : 0u;
    dsp54_tx_compare(dsp54_tx_port(ctx), value, write_cycle, arm);
}

static void write_top(Dsp54BridgeCtx *ctx, Dsp54MachineStamp now,
                      Dsp54RfCounterEqualityPolicy policy, uint16_t value)
{
    Dsp54BridgeRfCounter *timer = &ctx->rf_frame_counter;
    const bool scheduled = dsp54_bridge_pa09_scheduler_owned(ctx);
    const uint32_t epoch = timer->counter.epoch_generation;
    Dsp54RfCounterStatus status =
        dsp54_bridge_rf_counter_write_top(timer, value, now.mono_cycles);
    if (status != DSP54_RF_COUNTER_OK) {
        dsp54_bridge_rf_counter_reject(timer, dsp54_bridge_counter_stamp(ctx, now),
                                      DSP54_RF_COUNTER_OP_TOP, value, status);
        return;
    }
    dsp54_bridge_counter_schedule(ctx, now, policy, DSP54_RF_COUNTER_OP_TOP, value);
    dsp54_bridge_timed_output_counter_reprogrammed(ctx, now, ctx->sem.host_cycle);
    if (scheduled && epoch != timer->counter.epoch_generation)
        dsp54_bridge_pa09_probe_counter_reprogrammed(ctx, now, ctx->sem.host_cycle);
}

uint16_t dsp54_bridge_timer_write(Dsp54BridgeCtx *ctx, struct CobbaRfOwner *owner,
                                  Dsp54MachineStamp now, uint16_t pa, uint16_t value)
{
    const bool selected = dsp54_bridge_rf_counter_selected(
        ctx->selected_image_protocol, ctx->selected_image_protocol_valid);
    if (pa >= 0x10u) {
        if (selected)
            dsp54_bridge_coarse_write(ctx, now, pa, value);
        return value;
    }

    /* The load, inclusive top and absolute compare share a 14-bit bus.
     * Deliver an already due edge before replacing the programmed word.
     * P09 alone does not establish that the image owns this interface. */
    Dsp54RfCounterEqualityPolicy policy = DSP54_RF_COUNTER_INCLUDE_CURRENT;
    if (selected) {
        value &= 0x3FFFu;
        policy = counter_write_policy(ctx, now);
    }
    if (pa == 0x0Du && selected) {
        dsp54_bridge_phase_write(ctx, now, policy, value);
    } else if (pa == 0x0Eu) {
        if (dsp54_bridge_timed_output_selected(ctx))
            dsp54_bridge_rf_frame_top(ctx, owner, now, value);
        if (selected)
            write_top(ctx, now, policy, value);
    } else if (pa == 0x0Fu) {
        dsp54_bridge_tx_compare(ctx, value, now.mono_cycles);
        ++ctx->sem.ctsi_port0f_generation;
        if (selected) {
            dsp54_bridge_rf_counter_write_compare(&ctx->rf_frame_counter, value);
            if (dsp54_bridge_rom4_selected(ctx->selected_image_protocol,
                                           ctx->selected_image_protocol_valid))
                ctx->rx.compare_selected = ctx->rx.capture_selected && value &&
                                            value <= ctx->rf_frame_counter.counter.top;
            dsp54_bridge_counter_schedule(ctx, now, policy, DSP54_RF_COUNTER_OP_COMPARE, value);
        }
    }
    return value;
}
