#ifndef DSP54_RF_COUNTER_H
#define DSP54_RF_COUNTER_H

#include <stdint.h>

/* A programmed inclusive top creates a counter with period top + 1.  The
 * counter has no implicit reset or clock source: a top write only programs
 * the modulus, and a separate load establishes the phase. */
typedef struct Dsp54RfCounter {
    uint16_t top;
    uint16_t loaded_count;
    /* P10 advances only on P0D carries. P11 is its inclusive top. */
    uint16_t loaded_rollovers;
    uint16_t coarse_top;
    uint64_t anchor_tick;
    /* Stable identity of the current handset-local timing epoch; unlike
     * anchor_tick this does not change on ordinary phase-preserving loads. */
    uint32_t epoch_generation;
    uint8_t configured;
    uint8_t valid;
} Dsp54RfCounter;

typedef enum Dsp54RfCounterStatus {
    DSP54_RF_COUNTER_OK = 0,
    DSP54_RF_COUNTER_INVALID_ARGUMENT,
    DSP54_RF_COUNTER_DISABLED,
    DSP54_RF_COUNTER_UNLOADED,
    DSP54_RF_COUNTER_OUT_OF_RANGE,
    DSP54_RF_COUNTER_TIME_REWOUND,
    DSP54_RF_COUNTER_TIME_OVERFLOW,
    DSP54_RF_COUNTER_NO_MATCH,
} Dsp54RfCounterStatus;

/* The policy is deliberately supplied by the caller.  This primitive does
 * not choose whether a compare at the current count is eligible. */
typedef enum Dsp54RfCounterEqualityPolicy {
    DSP54_RF_COUNTER_INCLUDE_CURRENT = 0,
    DSP54_RF_COUNTER_STRICTLY_FUTURE,
} Dsp54RfCounterEqualityPolicy;

void dsp54_rf_counter_init(Dsp54RfCounter *counter);

/* top is accepted as a wide value so a malformed write above UINT16_MAX is
 * rejected without truncation.  An initial or unloaded top write leaves the
 * counter invalid until dsp54_rf_counter_load is called.  A live reprogram
 * samples the current count at now and re-anchors it there. If that count
 * exceeds the new top, restart at zero and count one coarse rollover.
 * A backwards timestamp is rejected unchanged. */
Dsp54RfCounterStatus dsp54_rf_counter_configure(Dsp54RfCounter *counter,
                                                uint32_t top,
                                                uint64_t now);

Dsp54RfCounterStatus dsp54_rf_counter_disable(Dsp54RfCounter *counter);

/* count is wide so values above UINT16_MAX are rejected without truncation.
 * A load above top is visible until the next counter tick. That tick
 * restarts at zero with the coarse count held. */
Dsp54RfCounterStatus dsp54_rf_counter_load(Dsp54RfCounter *counter,
                                            uint32_t count,
                                            uint64_t now);

Dsp54RfCounterStatus dsp54_rf_counter_read(const Dsp54RfCounter *counter,
                                           uint64_t now,
                                           uint16_t *count);

Dsp54RfCounterStatus dsp54_rf_counter_read_rollovers(
    const Dsp54RfCounter *counter, uint64_t now, uint16_t *rollovers);

/* P10/P11 writes retain the fine count and its next tick. */
Dsp54RfCounterStatus dsp54_rf_counter_write_coarse(
    Dsp54RfCounter *counter, uint64_t now, int top, uint16_t value);

/* Next rising coarse equality, irrespective of the fine compare. */
Dsp54RfCounterStatus dsp54_rf_counter_next_coarse(
    const Dsp54RfCounter *counter, uint64_t now, uint16_t target, uint64_t *tick);

/* Return the absolute monotonic tick at which target is next equal to the
 * derived counter. This query has no IRQ, one-shot, or re-arm side effect.
 * The target is unsigned: any target above top returns NO_MATCH. */
Dsp54RfCounterStatus dsp54_rf_counter_next_equality_tick(
    const Dsp54RfCounter *counter,
    uint64_t now,
    uint16_t target,
    Dsp54RfCounterEqualityPolicy policy,
    uint64_t *tick);

/* Explicit PROVISIONAL / INFERRED phase encoding for the PA09 capture comparator:
 * preserve targets in [0, top]; an out-of-range negative 16-bit phase in
 * [-period, -1] maps to period + signed_phase. Positive out-of-range targets
 * and larger negative offsets return NO_MATCH. No raw state is rewritten. */
Dsp54RfCounterStatus dsp54_rf_counter_next_signed_phase_equality_tick(
    const Dsp54RfCounter *counter,
    uint64_t now,
    uint16_t target,
    Dsp54RfCounterEqualityPolicy policy,
    uint64_t *tick);

#endif /* DSP54_RF_COUNTER_H */
