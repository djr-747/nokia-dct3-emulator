#include "dsp54_rf_counter.h"

static uint64_t counter_period(const Dsp54RfCounter *counter)
{
    /* Keep the addition wide: UINT16_MAX has a period of 65536. */
    return (uint64_t)counter->top + UINT64_C(1);
}

static uint32_t counter_next_epoch(uint32_t generation)
{
    return generation == UINT32_MAX ? 1u : generation + 1u;
}

static int counter_same_phase(const Dsp54RfCounter *counter,
                              uint16_t old_count, uint16_t new_count)
{
    uint64_t period;
    uint64_t forward;
    uint64_t backward;

    if (!counter)
        return 0;
    period = counter_period(counter);
    if (!period)
        return 0;
    forward = ((uint64_t)new_count + period - old_count) % period;
    backward = ((uint64_t)old_count + period - new_count) % period;
    /* Permit the one counter tick at which a hardware P0D write can be
     * sampled; larger jumps are a discontinuous rephase. */
    return forward <= 1u || backward <= 1u;
}

static Dsp54RfCounterStatus counter_derived_count(
    const Dsp54RfCounter *counter, uint64_t now, uint16_t *count)
{
    uint64_t elapsed;
    uint64_t phase;
    uint64_t period;

    if (!counter || !count)
        return DSP54_RF_COUNTER_INVALID_ARGUMENT;
    if (!counter->configured)
        return DSP54_RF_COUNTER_DISABLED;
    if (!counter->valid)
        return DSP54_RF_COUNTER_UNLOADED;
    if (now < counter->anchor_tick)
        return DSP54_RF_COUNTER_TIME_REWOUND;

    elapsed = now - counter->anchor_tick;
    phase = counter->loaded_count;
    if (phase > counter->top) {
        /* Board probe B08 observed the raw PA0D load before correction. */
        if (!elapsed) {
            *count = (uint16_t)phase;
            return DSP54_RF_COUNTER_OK;
        }
        --elapsed;
        phase = 0u;
    }
    period = counter_period(counter);
    phase += elapsed % period;
    *count = (uint16_t)(phase >= period ? phase - period : phase);
    return DSP54_RF_COUNTER_OK;
}

void dsp54_rf_counter_init(Dsp54RfCounter *counter)
{
    if (!counter)
        return;
    counter->top = 0u;
    counter->loaded_count = 0u;
    counter->loaded_rollovers = 0u;
    counter->anchor_tick = 0u;
    /* Callers may pass an uninitialized object; the bridge wrapper preserves
     * an existing epoch across reset/re-init when that identity is known. */
    counter->epoch_generation = 1u;
    counter->configured = 0u;
    counter->valid = 0u;
}

Dsp54RfCounterStatus dsp54_rf_counter_configure(Dsp54RfCounter *counter,
                                                uint32_t top,
                                                uint64_t now)
{
    uint16_t current;
    uint16_t rollovers;
    uint16_t old_top;
    uint8_t old_configured;
    Dsp54RfCounterStatus status;

    if (!counter)
        return DSP54_RF_COUNTER_INVALID_ARGUMENT;
    if (top > (uint32_t)UINT16_MAX)
        return DSP54_RF_COUNTER_OUT_OF_RANGE;
    old_top = counter->top;
    old_configured = counter->configured;

    /* Validate a live reprogram completely before changing any field. */
    if (counter->configured && counter->valid) {
        status = counter_derived_count(counter, now, &current);
        if (status != DSP54_RF_COUNTER_OK)
            return status;
        status = dsp54_rf_counter_read_rollovers(counter, now, &rollovers);
        if (status != DSP54_RF_COUNTER_OK)
            return status;
        /* ROM6 silicon accepts a reduced top below the live count. Its
         * post-write state is zero with one coarse rollover, rather than
         * a rejected write or a modulo fold of the old count. */
        if ((uint32_t)current > top && top != old_top) {
            current = 0u;
            rollovers = (uint16_t)((rollovers + 1u) & 0x1ffu);
        }

        counter->top = (uint16_t)top;
        counter->loaded_count = current;
        counter->loaded_rollovers = rollovers;
        counter->anchor_tick = now;
        if (old_top != (uint16_t)top)
            counter->epoch_generation = counter_next_epoch(
                counter->epoch_generation ? counter->epoch_generation : 1u);
        counter->valid = 1u;
        return DSP54_RF_COUNTER_OK;
    }

    /* Programming an unconfigured or unloaded counter never invents phase. */
    counter->top = (uint16_t)top;
    counter->loaded_count = 0u;
    counter->loaded_rollovers = 0u;
    counter->anchor_tick = 0u;
    counter->configured = 1u;
    counter->valid = 0u;
    if (old_configured && old_top != (uint16_t)top)
        counter->epoch_generation = counter_next_epoch(
            counter->epoch_generation ? counter->epoch_generation : 1u);
    return DSP54_RF_COUNTER_OK;
}

Dsp54RfCounterStatus dsp54_rf_counter_disable(Dsp54RfCounter *counter)
{
    if (!counter)
        return DSP54_RF_COUNTER_INVALID_ARGUMENT;

    counter->top = 0u;
    counter->loaded_count = 0u;
    counter->loaded_rollovers = 0u;
    counter->anchor_tick = 0u;
    counter->epoch_generation = counter_next_epoch(
        counter->epoch_generation ? counter->epoch_generation : 1u);
    counter->configured = 0u;
    counter->valid = 0u;
    return DSP54_RF_COUNTER_OK;
}

Dsp54RfCounterStatus dsp54_rf_counter_load(Dsp54RfCounter *counter,
                                            uint32_t count,
                                            uint64_t now)
{
    uint16_t current;
    uint16_t rollovers;
    Dsp54RfCounterStatus status;

    if (!counter)
        return DSP54_RF_COUNTER_INVALID_ARGUMENT;
    if (!counter->configured)
        return DSP54_RF_COUNTER_DISABLED;
    if (count > (uint32_t)UINT16_MAX)
        return DSP54_RF_COUNTER_OUT_OF_RANGE;
    if (counter->valid && now < counter->anchor_tick)
        return DSP54_RF_COUNTER_TIME_REWOUND;
    rollovers = counter->loaded_rollovers;
    if (counter->valid) {
        status = counter_derived_count(counter, now, &current);
        if (status != DSP54_RF_COUNTER_OK)
            return status;
        status = dsp54_rf_counter_read_rollovers(counter, now, &rollovers);
        if (status != DSP54_RF_COUNTER_OK)
            return status;
        if (current > counter->top || count > counter->top ||
            !counter_same_phase(counter, current, (uint16_t)count))
            counter->epoch_generation = counter_next_epoch(
                counter->epoch_generation ? counter->epoch_generation : 1u);
    }

    counter->loaded_count = (uint16_t)count;
    counter->loaded_rollovers = rollovers;
    counter->anchor_tick = now;
    counter->valid = 1u;
    return DSP54_RF_COUNTER_OK;
}

Dsp54RfCounterStatus dsp54_rf_counter_read(const Dsp54RfCounter *counter,
                                           uint64_t now,
                                           uint16_t *count)
{
    return counter_derived_count(counter, now, count);
}

Dsp54RfCounterStatus dsp54_rf_counter_read_rollovers(
    const Dsp54RfCounter *counter, uint64_t now, uint16_t *rollovers)
{
    uint16_t fine;
    uint64_t elapsed, period, carries;
    uint16_t start;
    Dsp54RfCounterStatus status;

    if (!rollovers)
        return DSP54_RF_COUNTER_INVALID_ARGUMENT;
    status = counter_derived_count(counter, now, &fine);
    if (status != DSP54_RF_COUNTER_OK)
        return status;
    elapsed = now - counter->anchor_tick;
    period = counter_period(counter);
    start = counter->loaded_count;
    if (start > counter->top) {
        /* The correction edge is separate from an ordinary fine wrap. */
        elapsed -= elapsed != 0u;
        start = 0u;
    }
    /* Reduce before adding so even UINT64_MAX elapsed cannot overflow. */
    carries = (elapsed / period) & 0x1ffu;
    carries += ((uint64_t)start + elapsed % period) / period;
    *rollovers = (uint16_t)((counter->loaded_rollovers + carries) & 0x1ffu);
    return DSP54_RF_COUNTER_OK;
}

static Dsp54RfCounterStatus counter_next_equality_tick(
    const Dsp54RfCounter *counter,
    uint64_t now,
    uint16_t target,
    Dsp54RfCounterEqualityPolicy policy,
    uint64_t *tick,
    int signed_phase)
{
    uint16_t current;
    uint64_t period;
    uint64_t phase = target;
    uint64_t delta;
    Dsp54RfCounterStatus status;

    if (!tick)
        return DSP54_RF_COUNTER_INVALID_ARGUMENT;
    if (policy != DSP54_RF_COUNTER_INCLUDE_CURRENT &&
        policy != DSP54_RF_COUNTER_STRICTLY_FUTURE)
        return DSP54_RF_COUNTER_INVALID_ARGUMENT;

    status = counter_derived_count(counter, now, &current);
    if (status != DSP54_RF_COUNTER_OK)
        return status;
    period = counter_period(counter);
    if ((uint32_t)target > (uint32_t)counter->top) {
        uint64_t magnitude = (uint64_t)UINT16_MAX + 1u - target;

        /* PROVISIONAL / INFERRED physical phase representation: a negative
         * full-word phase within one cycle wraps into the configured cycle.
         * Keep ordinary in-range targets and the raw programmed word intact;
         * positive parking values and larger negative offsets cannot match. */
        if (!signed_phase || target <= INT16_MAX || magnitude > period)
            return DSP54_RF_COUNTER_NO_MATCH;
        phase = period - magnitude;
    }
    if (current > counter->top)
        delta = 1u + phase;
    else if (phase >= current)
        delta = phase - (uint64_t)current;
    else
        delta = period - (uint64_t)current + phase;

    if (policy == DSP54_RF_COUNTER_STRICTLY_FUTURE && delta == 0u)
        delta = period;
    if (delta > UINT64_MAX - now)
        return DSP54_RF_COUNTER_TIME_OVERFLOW;

    *tick = now + delta;
    return DSP54_RF_COUNTER_OK;
}

Dsp54RfCounterStatus dsp54_rf_counter_next_equality_tick(
    const Dsp54RfCounter *counter,
    uint64_t now,
    uint16_t target,
    Dsp54RfCounterEqualityPolicy policy,
    uint64_t *tick)
{
    return counter_next_equality_tick(counter, now, target, policy, tick, 0);
}

Dsp54RfCounterStatus dsp54_rf_counter_next_signed_phase_equality_tick(
    const Dsp54RfCounter *counter,
    uint64_t now,
    uint16_t target,
    Dsp54RfCounterEqualityPolicy policy,
    uint64_t *tick)
{
    return counter_next_equality_tick(counter, now, target, policy, tick, 1);
}
