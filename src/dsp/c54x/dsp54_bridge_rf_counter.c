#include "dsp54_bridge_rf_counter.h"

#include "gsm/radio/clocks.h"
#include <string.h>

void dsp54_bridge_rf_counter_init(Dsp54BridgeRfCounter *state)
{
    uint32_t old_epoch;
    uint64_t old_timing_generation;

    if (!state)
        return;
    old_epoch = state->counter.epoch_generation;
    old_timing_generation = state->timing_generation;
    dsp54_rf_counter_init(&state->counter);
    if (old_epoch)
        state->counter.epoch_generation =
            old_epoch == UINT32_MAX ? 1u : old_epoch + 1u;
    state->compare = 0u;
    state->compare_valid = 0u;
    state->compare_armed = 0u;
    state->timing_generation = old_timing_generation == UINT64_MAX
        ? 1u : old_timing_generation + 1u;
    if (!old_timing_generation)
        state->timing_generation = 1u;
    state->trace_n = 0u;
    state->rejected_write_n = 0u;
    state->unbound_read_n = 0u;
    state->epoch_scale = 0u;
    state->frame_anchor_epoch = 0u;
}

void dsp54_bridge_rf_counter_note_scale(Dsp54BridgeRfCounter *state,
                                        uint32_t scale)
{
    if (!state || !scale)
        return;
    if (state->epoch_scale && state->epoch_scale != scale) {
        state->frame_anchor_epoch = 0u;
        uint32_t epoch = state->counter.epoch_generation;
        state->counter.epoch_generation =
            epoch == UINT32_MAX ? 1u : epoch + 1u;
    }
    state->epoch_scale = scale;
}

int dsp54_bridge_rf_counter_selected(uint8_t protocol, uint8_t protocol_valid)
{
    /* ROM5 and ROM6 issue the same startup sequence: inclusive PA0E
     * terminal 4999, inactive PA0F compare 15000 and timed PA04 outputs. */
    return protocol_valid != 0u &&
           (protocol == DSP54_RF_PROTOCOL_ROM5 ||
            protocol == DSP54_RF_PROTOCOL_ROM6);
}

int dsp54_bridge_rf_counter_legacy_selected(uint8_t protocol,
                                           uint8_t protocol_valid)
{
    return protocol_valid != 0u &&
           protocol == (uint8_t)DSP54_RF_PROTOCOL_ROM4;
}

/* PA0E is an inclusive terminal. A one-tick trim of a running frame
 * preserves the interleaver across both the correction and its removal.
 * Scans and a terminal below the current count break that continuity. */
static uint32_t frame_anchor_after_top(const Dsp54RfCounter *before,
                                       uint32_t anchor, uint32_t top,
                                       uint64_t rtc_mono)
{
    const uint32_t nominal = GSM_QS_PER_FRAME - 1u;
    const int trim = before->top == nominal &&
                     (top == nominal - 1u || top == nominal + 1u);
    const int restore = anchor && top == nominal;
    uint16_t count;
    if ((!trim && !restore) ||
        dsp54_rf_counter_read(before, rtc_mono / GSM_QS_PER_MCU_CYCLE,
                              &count) != DSP54_RF_COUNTER_OK ||
        count > before->top || count > top)
        return 0u;
    return anchor ? anchor : before->epoch_generation;
}

Dsp54RfCounterStatus dsp54_bridge_rf_counter_write_top(
    Dsp54BridgeRfCounter *state, uint32_t top, uint64_t rtc_mono)
{
    if (!state)
        return DSP54_RF_COUNTER_INVALID_ARGUMENT;
    const Dsp54RfCounter before = state->counter;
    Dsp54RfCounterStatus status = dsp54_rf_counter_configure(
        &state->counter, top,
        rtc_mono / (uint64_t)GSM_QS_PER_MCU_CYCLE);
    if (status == DSP54_RF_COUNTER_OK) {
        if (before.top != top)
            state->frame_anchor_epoch = frame_anchor_after_top(
                &before, state->frame_anchor_epoch, top, rtc_mono);
        state->timing_generation = state->timing_generation == UINT64_MAX
            ? 1u : state->timing_generation + 1u;
    }
    return status;
}

Dsp54RfCounterStatus dsp54_bridge_rf_counter_write_load(
    Dsp54BridgeRfCounter *state, uint32_t count, uint64_t rtc_mono)
{
    if (!state)
        return DSP54_RF_COUNTER_INVALID_ARGUMENT;
    const uint32_t epoch = state->counter.epoch_generation;
    Dsp54RfCounterStatus status = dsp54_rf_counter_load(
        &state->counter, count,
        rtc_mono / (uint64_t)GSM_QS_PER_MCU_CYCLE);
    if (state->counter.epoch_generation != epoch)
        state->frame_anchor_epoch = 0u;
    if (status == DSP54_RF_COUNTER_OK)
        state->timing_generation = state->timing_generation == UINT64_MAX
            ? 1u : state->timing_generation + 1u;
    return status;
}

void dsp54_bridge_rf_counter_write_compare(Dsp54BridgeRfCounter *state,
                                           uint16_t compare)
{
    if (!state)
        return;
    state->compare = compare;
    state->compare_valid = 1u;
    state->timing_generation = state->timing_generation == UINT64_MAX
        ? 1u : state->timing_generation + 1u;
}

Dsp54RfCounterStatus dsp54_bridge_rf_counter_read(
    const Dsp54BridgeRfCounter *state, uint64_t rtc_mono, uint16_t *count)
{
    if (!state)
        return DSP54_RF_COUNTER_INVALID_ARGUMENT;
    return dsp54_rf_counter_read(
        &state->counter, rtc_mono / (uint64_t)GSM_QS_PER_MCU_CYCLE, count);
}

static Dsp54RfCounterStatus counter_deadline(
    const Dsp54RfCounter *counter, uint16_t target, uint64_t rtc_mono,
    Dsp54RfCounterEqualityPolicy policy, uint64_t *deadline_rtc_mono,
    int signed_phase)
{
    uint64_t deadline_tick;
    Dsp54RfCounterStatus status;

    if (!counter || !deadline_rtc_mono)
        return DSP54_RF_COUNTER_INVALID_ARGUMENT;
    status = (signed_phase
        ? dsp54_rf_counter_next_signed_phase_equality_tick
        : dsp54_rf_counter_next_equality_tick)(
        counter,
        rtc_mono / (uint64_t)GSM_QS_PER_MCU_CYCLE,
        target, policy, &deadline_tick);
    if (status != DSP54_RF_COUNTER_OK)
        return status;
    if (deadline_tick > UINT64_MAX / (uint64_t)GSM_QS_PER_MCU_CYCLE)
        return DSP54_RF_COUNTER_TIME_OVERFLOW;
    *deadline_rtc_mono =
        deadline_tick * (uint64_t)GSM_QS_PER_MCU_CYCLE;
    return DSP54_RF_COUNTER_OK;
}

Dsp54RfCounterStatus dsp54_bridge_rf_counter_deadline(
    const Dsp54BridgeRfCounter *state, uint64_t rtc_mono,
    Dsp54RfCounterEqualityPolicy policy, uint64_t *deadline_rtc_mono)
{
    if (!state || !deadline_rtc_mono)
        return DSP54_RF_COUNTER_INVALID_ARGUMENT;
    if (!state->compare_valid)
        return DSP54_RF_COUNTER_NO_MATCH;
    return counter_deadline(&state->counter, state->compare, rtc_mono,
                             policy, deadline_rtc_mono, 0);
}

Dsp54RfCounterStatus dsp54_rf_counter_capture_deadline(
    const Dsp54RfCounter *counter, uint16_t target, uint64_t rtc_mono,
    Dsp54RfCounterEqualityPolicy policy, uint64_t *deadline_rtc_mono)
{
    return counter_deadline(counter, target, rtc_mono, policy, deadline_rtc_mono, 1);
}

static void emit_counter_event(
    Dsp54BridgeRfCounter *state, Dsp54BridgeRfCounterStamp stamp,
    Dsp54RfCounterEventKind kind, Dsp54RfCounterOp operation,
    int trace_enabled, uint16_t port_value, Dsp54RfCounterStatus port_status,
    Dsp54RfCounterP01Cause p01_cause, uint32_t p01_cell_addr,
    uint16_t p01_old,
    uint16_t p01_input, uint16_t p01_effective,
    const Dsp54RfCounterRequestDetail *request_detail)
{
    Dsp54RfCounterStatus read_status, match_status;
    uint16_t count = 0u;
    uint64_t candidate_deadline = 0u;
    Dsp54RfCounterEvent event;

    if (!state || (!trace_enabled && kind != DSP54_RF_COUNTER_EVENT_REJECTED &&
                    kind != DSP54_RF_COUNTER_EVENT_UNBOUND &&
                    kind != DSP54_RF_COUNTER_EVENT_REARM_ERROR))
        return;
    if (trace_enabled &&
        !dsp54_diag_rf_counter_trace_window_open(stamp.dsp_steps))
        return;
    /* The shared diagnostic formatter owns the env-configured quota. Keep
     * this context-local counter as a saturating statistic, not a second cap. */
    if (trace_enabled && state->trace_n != UINT16_MAX)
        ++state->trace_n;

    memset(&event, 0, sizeof event);
    read_status = dsp54_bridge_rf_counter_read(state, stamp.rtc_mono,
                                                &count);
    match_status = dsp54_bridge_rf_counter_deadline(
        state, stamp.rtc_mono, DSP54_RF_COUNTER_INCLUDE_CURRENT,
        &candidate_deadline);
    event.kind = kind;
    event.op = operation;
    event.selected_protocol = stamp.selected_protocol;
    event.selected_protocol_valid = stamp.selected_protocol_valid;
    event.timestamp_valid = 1u;
    event.rtc_mono = stamp.rtc_mono;
    event.host_cycle = stamp.host_cycle;
    event.dsp_steps = stamp.dsp_steps;
    event.port_value = port_value;
    event.port_status = (uint16_t)port_status;
    event.port_valid = kind != DSP54_RF_COUNTER_EVENT_P01;
    event.count = count;
    event.count_valid = read_status == DSP54_RF_COUNTER_OK;
    event.read_status = (uint16_t)read_status;
    event.top = state->counter.top;
    event.configured = state->counter.configured;
    event.loaded = state->counter.valid;
    event.target = state->compare;
    event.target_valid = state->compare_valid;
    event.match_status = (uint16_t)match_status;
    event.candidate_deadline = candidate_deadline;
    event.candidate_armed = (uint8_t)(
        match_status == DSP54_RF_COUNTER_OK && stamp.timer_enabled);
    event.active_deadline = stamp.active_deadline;
    event.active_armed = stamp.active_armed;
    if (kind == DSP54_RF_COUNTER_EVENT_P01) {
        event.op = DSP54_RF_COUNTER_OP_UNKNOWN;
        event.p01_valid = 1u;
        event.p01_cause = p01_cause;
        event.p01_cell_addr = p01_cell_addr;
        event.p01_old = p01_old;
        event.p01_input = p01_input;
        event.p01_effective = p01_effective;
        if (request_detail) {
            event.p01_request_detail_valid = 1u;
            event.p01_mask = request_detail->mask;
            event.p01_mask_valid = request_detail->mask_valid;
            event.p01_fiq_ack_valid = request_detail->fiq_ack_valid;
            event.p01_fiq_written_mask = request_detail->fiq_written_mask;
            event.p01_fiq_cleared_mask = request_detail->fiq_cleared_mask;
        }
    }
    dsp54_diag_rf_counter_trace_observe(&event);
}

void dsp54_bridge_rf_counter_trace(
    Dsp54BridgeRfCounter *state, Dsp54BridgeRfCounterStamp stamp,
    Dsp54RfCounterEventKind kind, Dsp54RfCounterOp operation,
    int trace_enabled, uint16_t write_value,
    Dsp54RfCounterStatus write_status)
{
    emit_counter_event(state, stamp, kind, operation, trace_enabled,
                       write_value, write_status,
                       DSP54_RF_COUNTER_P01_CAUSE_NONE, 0u, 0u, 0u,
                       0u, NULL);
}

void dsp54_bridge_rf_counter_trace_p01(
    Dsp54BridgeRfCounter *state, Dsp54BridgeRfCounterStamp stamp,
    Dsp54RfCounterP01Cause cause, uint32_t cell_addr, uint16_t old_value,
    uint16_t input_value, uint16_t effective_value, int trace_enabled,
    const Dsp54RfCounterRequestDetail *request_detail)
{
    if (cause <= DSP54_RF_COUNTER_P01_CAUSE_NONE ||
        cause > DSP54_RF_COUNTER_P01_CAUSE_OUTPUT_TRANSFER_COMPLETE)
        return;
    emit_counter_event(state, stamp, DSP54_RF_COUNTER_EVENT_P01,
                       DSP54_RF_COUNTER_OP_UNKNOWN, trace_enabled, 0u,
                       DSP54_RF_COUNTER_OK, cause, cell_addr, old_value,
                       input_value, effective_value, request_detail);
}

Dsp54RfCounterStatus dsp54_bridge_rf_counter_schedule(
    Dsp54BridgeRfCounter *state, Dsp54BridgeRfCounterStamp stamp,
    Dsp54RfCounterEqualityPolicy policy,
    int trace_enabled, Dsp54RfCounterOp operation,
    uint16_t write_value, Dsp54RfCounterStatus write_status,
    Dsp54BridgeRfCounterSchedule *schedule)
{
    Dsp54RfCounterStatus status;
    uint64_t deadline = 0u;

    if (!state || !schedule)
        return DSP54_RF_COUNTER_INVALID_ARGUMENT;
    if (write_status != DSP54_RF_COUNTER_OK)
        return write_status;

    /* ROM6 silicon compares the raw unsigned P0F word: with top31,
     * targets30/31 request INT1, whereas FFFF never matches. PA09's
     * provisional phase encoding is a separate query and is unchanged. */
    status = dsp54_bridge_rf_counter_deadline(
        state, stamp.rtc_mono, policy, &deadline);
    state->compare_armed = (uint8_t)(
        status == DSP54_RF_COUNTER_OK && stamp.timer_enabled != 0u);
    schedule->p0e_armed = 0u;
    schedule->compare_armed = state->compare_armed;
    schedule->deadline_rtc_mono = state->compare_armed ? deadline : 0u;
    schedule->slottimer_qs = 0u;
    schedule->match_status = status;
    if (state->compare_armed && deadline > stamp.rtc_mono) {
        uint64_t delta = deadline - stamp.rtc_mono;
        uint64_t qs = delta / (uint64_t)GSM_QS_PER_MCU_CYCLE;
        if (delta % (uint64_t)GSM_QS_PER_MCU_CYCLE)
            ++qs;
        schedule->slottimer_qs = qs > UINT32_MAX ? UINT32_MAX
                                                  : (uint32_t)qs;
    }
    stamp.active_deadline = schedule->deadline_rtc_mono;
    stamp.active_armed = state->compare_armed;
    dsp54_bridge_rf_counter_trace(
        state, stamp, DSP54_RF_COUNTER_EVENT_SCHEDULE, operation,
        trace_enabled, write_value, write_status);
    if (status == DSP54_RF_COUNTER_TIME_OVERFLOW ||
        status == DSP54_RF_COUNTER_INVALID_ARGUMENT)
        dsp54_bridge_rf_counter_trace(
            state, stamp, DSP54_RF_COUNTER_EVENT_REARM_ERROR,
            DSP54_RF_COUNTER_OP_SCHEDULE, 0, write_value, status);
    return status;
}

void dsp54_bridge_rf_counter_reject(
    Dsp54BridgeRfCounter *state, Dsp54BridgeRfCounterStamp stamp,
    Dsp54RfCounterOp operation, uint16_t value,
    Dsp54RfCounterStatus status)
{
    if (!state || state->rejected_write_n >= 16u)
        return;
    ++state->rejected_write_n;
    emit_counter_event(state, stamp, DSP54_RF_COUNTER_EVENT_REJECTED,
                       operation, 0, value, status,
                       DSP54_RF_COUNTER_P01_CAUSE_NONE, 0u, 0u, 0u,
                       0u, NULL);
}

void dsp54_bridge_rf_counter_unbound_read(
    Dsp54BridgeRfCounter *state, Dsp54BridgeRfCounterStamp stamp)
{
    if (!state || state->unbound_read_n >= 4u)
        return;
    ++state->unbound_read_n;
    emit_counter_event(state, stamp, DSP54_RF_COUNTER_EVENT_UNBOUND,
                       DSP54_RF_COUNTER_OP_READ, 0, 0u,
                       DSP54_RF_COUNTER_UNLOADED,
                       DSP54_RF_COUNTER_P01_CAUSE_NONE, 0u, 0u, 0u,
                       0u, NULL);
}
