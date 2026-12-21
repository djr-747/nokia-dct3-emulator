#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_hot_env.h"
#include "dsp54_bridge_ports_internal.h"
#include "dsp54_bridge_tx_monitor.h"
#include "dsp54_rf_edge_contract.h"
#include "dsp/host/dsp54_rf_edge_trace.h"
#include "mad2/cobba.h"

#include <stdio.h>

uint64_t dsp54_bridge_slot_deadline(const Dsp54BridgeCtx *bridge)
{
    const Dsp54BridgeRfCounter *state = &bridge->rf_frame_counter;
    if (!dsp54_bridge_rf_counter_selected(bridge->selected_image_protocol,
                                          bridge->selected_image_protocol_valid))
        return UINT64_MAX;
    uint64_t fine = state->compare_armed ? state->fine_deadline : UINT64_MAX;
    return state->coarse_deadline && state->coarse_deadline < fine
        ? state->coarse_deadline : fine;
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
void dsp54_bridge_counter_schedule(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
    Dsp54RfCounterEqualityPolicy policy, Dsp54RfCounterOp operation,
    uint16_t value)
{
    Dsp54BridgeRfCounter *state = &bridge->rf_frame_counter;
    uint64_t deadline = 0u;
    hot_env_lazy();
    if (bridge->sem.rf_runtime)
        bridge->sem.rf_runtime->tail_until = 0;
    Dsp54RfCounterStatus status = dsp54_bridge_rf_counter_deadline(
        state, now.mono_cycles, policy, &deadline);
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

static void c54x_complete_rach_tx(Dsp54BridgeCtx *bridge,
                                  uint16_t active_p0f,
                                  uint64_t release_deadline)
{
    const DspRadioPort *radio = &bridge->tick_svc.radio;
    uint64_t request_cycle = 0u;
    int p27_release = dsp54_p27_tx_release(bridge, active_p0f, &request_cycle);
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

    if (p27_release != 0 && g_hot_env.rach_tx_timing_trace) {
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
                p27_release, radio->rf && radio->rf->radio.on ? 1u : 0u,
                (unsigned long long)bridge->sch_frame_origin,
                (unsigned long long)frame_next,
                (unsigned long long)g_rf_sync_generation);
    }
    uint64_t report_cycle = origin.report_edge ==
                                DSP54_RF_RACH_REPORT_REQUEST_EDGE
                            ? request_cycle : origin.air_start_cycle;
    (void)dsp54_bridge_rach_tx_current_with_report(
        bridge, bridge->dsp, radio, p27_release,
        radio->rf ? radio->rf->bts_locked : 0,
        radio->rf ? radio->rf->bts_lock_fn : 0u,
        radio->rf ? radio->rf->bts_lock_read : 0u,
        bridge->p27_tx.words, request_cycle, release_deadline,
        origin.air_start_cycle, report_cycle);
}

/* A compare can mature during the grant that replaces it. Consume
 * that deadline exactly once before publishing the new target. */
void dsp54_bridge_slottimer_service(Dsp54BridgeCtx *bridge,
                                    Dsp54MachineStamp now)
{
    if (!bridge || !bridge->dsp_run ||
        dsp54_bridge_slot_deadline(bridge) > now.mono_cycles)
        return;
    Dsp54BridgeRfCounter *state = &bridge->rf_frame_counter;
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
                                   bridge->selected_image_protocol_valid))
        g_port3_latch = ctsi_p03_compare_completion(
            g_port3_latch, target, bridge->ctsi_rx_compare_selected);
    dsp54_bridge_counter_schedule(
        bridge, now, DSP54_RF_COUNTER_STRICTLY_FUTURE,
        DSP54_RF_COUNTER_OP_REARM, target);
    state->last_match_plus_one = deadline + 1u;
    ++state->fine_matches;
    assert_requests(bridge, now, bits);
}

Dsp54RfCounterEqualityPolicy dsp54_bridge_counter_write_policy(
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
