#include "dsp54_bridge_timed_output.h"

#include "gsm/radio/clocks.h"

#include <limits.h>
#include <string.h>

/* This branch tests a one-shot absolute compare and include-current equality.
 * Keep those assumptions explicit here; the arithmetic primitive itself is
 * neutral and does not select either policy. */
#define ROM6_P04_EQUALITY_POLICY DSP54_RF_COUNTER_INCLUDE_CURRENT

void dsp54_bridge_timed_output_init(Dsp54BridgeTimedOutput *state)
{
    if (state)
        memset(state, 0, sizeof *state);
}

int dsp54_bridge_timed_output_stage(Dsp54BridgeTimedOutput *state,
                                    uint16_t port, uint16_t value)
{
    if (!state)
        return 0;
    switch (port) {
    case 0x30u:
        state->staged_p30 = value;
        state->staged_valid_mask |= DSP54_TIMED_OUTPUT_P30_VALID;
        return 1;
    case 0x31u:
        state->staged_p31 = value;
        state->staged_valid_mask |= DSP54_TIMED_OUTPUT_P31_VALID;
        return 1;
    case 0x32u:
        state->staged_p32 = value;
        state->staged_valid_mask |= DSP54_TIMED_OUTPUT_P32_VALID;
        return 1;
    default:
        return 0;
    }
}

static Dsp54BridgeTimedOutputStatus timed_output_deadline_update(
    Dsp54BridgeTimedOutput *state, const Dsp54RfCounter *counter,
    uint64_t rtc_mono)
{
    uint64_t tick = 0u;
    Dsp54RfCounterStatus status;

    if (!state || !counter)
        return DSP54_TIMED_OUTPUT_INVALID_ARGUMENT;
    state->deadline_valid = 0u;
    state->deadline_rtc_mono = 0u;
    if (!state->pending || !state->target_valid) {
        state->schedule_status = (uint8_t)DSP54_RF_COUNTER_NO_MATCH;
        return DSP54_TIMED_OUTPUT_NO_PENDING;
    }
    status = dsp54_rf_counter_next_equality_tick(
        counter,
        rtc_mono / (uint64_t)GSM_QS_PER_MCU_CYCLE,
        state->target, ROM6_P04_EQUALITY_POLICY, &tick);
    state->schedule_status = (uint8_t)status;
    if (status != DSP54_RF_COUNTER_OK)
        return DSP54_TIMED_OUTPUT_UNMATCHABLE;
    if (tick > UINT64_MAX / (uint64_t)GSM_QS_PER_MCU_CYCLE) {
        state->schedule_status =
            (uint8_t)DSP54_RF_COUNTER_TIME_OVERFLOW;
        return DSP54_TIMED_OUTPUT_UNMATCHABLE;
    }
    state->deadline_rtc_mono =
        tick * (uint64_t)GSM_QS_PER_MCU_CYCLE;
    state->deadline_valid = 1u;
    return DSP54_TIMED_OUTPUT_OK;
}

Dsp54BridgeTimedOutputStatus dsp54_bridge_timed_output_program(
    Dsp54BridgeTimedOutput *state,
    const Dsp54RfCounter *counter,
    uint64_t rtc_mono, uint16_t target)
{
    uint64_t next_generation;

    if (!state || !counter)
        return DSP54_TIMED_OUTPUT_INVALID_ARGUMENT;
    if (state->generation == UINT64_MAX)
        return DSP54_TIMED_OUTPUT_GENERATION_OVERFLOW;

    next_generation = state->generation + 1u;
    state->target = target;
    state->target_valid = 1u;
    state->generation = next_generation;
    state->pending_valid_mask = state->staged_valid_mask;
    state->pending_p30 = state->staged_p30;
    state->pending_p31 = state->staged_p31;
    state->pending_p32 = state->staged_p32;
    /* P30/P31/P32 are modeled as retained hardware latches. A P04 write
     * snapshots their current values, including an incomplete tuple, without
     * consuming or implicitly invalidating the latches. */
    state->pending = 1u;
    state->pending_p0c5 = 0u;
    state->deadline_valid = 0u;
    state->deadline_rtc_mono = 0u;
    return timed_output_deadline_update(state, counter, rtc_mono);
}

Dsp54BridgeTimedOutputStatus dsp54_bridge_timed_output_counter_changed(
    Dsp54BridgeTimedOutput *state,
    const Dsp54RfCounter *counter, uint64_t rtc_mono)
{
    return timed_output_deadline_update(state, counter, rtc_mono);
}

int dsp54_bridge_timed_output_take_due(
    Dsp54BridgeTimedOutput *state, uint64_t rtc_mono,
    Dsp54BridgeTimedOutputEvent *event)
{
    if (!state || !event || !state->pending || !state->deadline_valid ||
        rtc_mono < state->deadline_rtc_mono)
        return 0;
    *event = (Dsp54BridgeTimedOutputEvent){
        .target = state->target,
        .p30 = state->pending_p30,
        .p31 = state->pending_p31,
        .p32 = state->pending_p32,
        .valid_mask = state->pending_valid_mask,
        .p0c5 = state->pending_p0c5,
        .deadline_rtc_mono = state->deadline_rtc_mono,
        .delivery_rtc_mono = rtc_mono,
        .generation = state->generation,
    };
    /* One-shot branch hypothesis: consume one immutable captured tuple. */
    state->pending = 0u;
    state->pending_p0c5 = 0u;
    state->deadline_valid = 0u;
    return 1;
}
