#ifndef DSP54_BRIDGE_TIMED_OUTPUT_H
#define DSP54_BRIDGE_TIMED_OUTPUT_H

#include <stdbool.h>
#include <stdint.h>

#include "dsp54_rf_counter.h"

enum {
    DSP54_TIMED_OUTPUT_P30_VALID = 1u << 0,
    DSP54_TIMED_OUTPUT_P31_VALID = 1u << 1,
    DSP54_TIMED_OUTPUT_P32_VALID = 1u << 2,
    DSP54_TIMED_OUTPUT_TUPLE_VALID = DSP54_TIMED_OUTPUT_P30_VALID |
                                     DSP54_TIMED_OUTPUT_P31_VALID |
                                     DSP54_TIMED_OUTPUT_P32_VALID,
};

/* Explicit ROM6 branch hypothesis: P30/P31/P32 are retained hardware
 * latches. Every P04 snapshots their current values/validity into one
 * immutable output program. This is a testable transport model, not a
 * verified HAGAR contract. */
typedef struct Dsp54BridgeTimedOutput {
    uint16_t staged_p30;
    uint16_t staged_p31;
    uint16_t staged_p32;
    uint8_t staged_valid_mask;

    uint16_t target;
    uint8_t target_valid;
    uint8_t pending;
    uint8_t pending_valid_mask;
    uint16_t pending_p30;
    uint16_t pending_p31;
    uint16_t pending_p32;
    uint64_t deadline_rtc_mono;
    uint64_t generation;
    uint8_t deadline_valid;
    uint8_t schedule_status;
    uint8_t pending_p0c5; /* observed high since this compare was armed */
    uint8_t reserved[5];
} Dsp54BridgeTimedOutput;

/* Only these external writes can deliver or replace a timed output. */
static inline bool dsp54_timed_output_port(uint16_t pa)
{
    return pa == 0x04u || (pa >= 0x0Cu && pa <= 0x0Eu) ||
           (pa >= 0x30u && pa <= 0x32u);
}

static inline uint64_t dsp54_bridge_timed_output_deadline(
    const Dsp54BridgeTimedOutput *state)
{
    return state->pending && state->deadline_valid
        ? state->deadline_rtc_mono : UINT64_MAX;
}

typedef enum Dsp54BridgeTimedOutputStatus {
    DSP54_TIMED_OUTPUT_OK = 0,
    DSP54_TIMED_OUTPUT_NO_PENDING,
    DSP54_TIMED_OUTPUT_UNMATCHABLE,
    DSP54_TIMED_OUTPUT_GENERATION_OVERFLOW,
    DSP54_TIMED_OUTPUT_INVALID_ARGUMENT,
} Dsp54BridgeTimedOutputStatus;

typedef struct Dsp54BridgeTimedOutputEvent {
    uint16_t target;
    uint16_t p30;
    uint16_t p31;
    uint16_t p32;
    uint8_t valid_mask;
    uint8_t p0c5;
    uint64_t deadline_rtc_mono;
    uint64_t delivery_rtc_mono;
    uint64_t generation;
} Dsp54BridgeTimedOutputEvent;

void dsp54_bridge_timed_output_init(Dsp54BridgeTimedOutput *state);
int dsp54_bridge_timed_output_stage(Dsp54BridgeTimedOutput *state,
                                    uint16_t port, uint16_t value);
Dsp54BridgeTimedOutputStatus dsp54_bridge_timed_output_program(
    Dsp54BridgeTimedOutput *state,
    const Dsp54RfCounter *counter,
    uint64_t rtc_mono, uint16_t target);
Dsp54BridgeTimedOutputStatus dsp54_bridge_timed_output_counter_changed(
    Dsp54BridgeTimedOutput *state,
    const Dsp54RfCounter *counter, uint64_t rtc_mono);
int dsp54_bridge_timed_output_take_due(
    Dsp54BridgeTimedOutput *state, uint64_t rtc_mono,
    Dsp54BridgeTimedOutputEvent *event);

#endif /* DSP54_BRIDGE_TIMED_OUTPUT_H */
