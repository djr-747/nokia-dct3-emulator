/* RF speaker-interference mixer implementation.
 * Owns only deterministic fixed-point signal state for RfInterference;
 * must not access emulator clocks, RF/DSP internals, environment, I/O, or
 * mutable process-global state. */

#include "host/rf_interference.h"

#include <limits.h>
#include <string.h>

/* The pickup is modelled as rectified RF power, followed by the slow
 * capacitor/transformer response of a nearby speaker input.  GSM's roughly
 * 577-us active slots and 4.615-ms frame cadence are supplied by the caller;
 * this module deliberately does not invent or retime RF events. */
#define RF_INTERFERENCE_ATTACK_US   500u
#define RF_INTERFERENCE_RELEASE_US 1200u
#define RF_INTERFERENCE_COUPLING_US 8000u
#define RF_INTERFERENCE_CUTOFF_HZ   3500u
#define Q15_ONE                     32767u

static uint16_t coefficient(uint32_t rate, uint32_t tau_us)
{
    uint64_t samples;
    uint64_t value;

    if (!rate || !tau_us)
        return (uint16_t)Q15_ONE;
    samples = ((uint64_t)rate * tau_us + 999999u) / 1000000u;
    if (samples < 1u)
        samples = 1u;
    value = ((uint64_t)Q15_ONE + samples / 2u) / samples;
    if (value > Q15_ONE)
        value = Q15_ONE;
    if (value == 0u)
        value = 1u;
    return (uint16_t)value;
}

static uint16_t lowpass_coefficient(uint32_t rate)
{
    uint64_t value;

    if (!rate)
        return 0u;
    value = ((uint64_t)2u * RF_INTERFERENCE_CUTOFF_HZ * 32768u) / rate;
    if (value > Q15_ONE)
        value = Q15_ONE;
    if (value < 1u)
        value = 1u;
    return (uint16_t)value;
}

static void configure_rate(RfInterference *rf, uint32_t rate)
{
    if (rf->sample_rate_hz == rate)
        return;
    rf->sample_rate_hz = rate;
    rf->attack_q15 = coefficient(rate, RF_INTERFERENCE_ATTACK_US);
    rf->release_q15 = coefficient(rate, RF_INTERFERENCE_RELEASE_US);
    rf->coupling_q15 = coefficient(rate, RF_INTERFERENCE_COUPLING_US);
    rf->filter_q15 = lowpass_coefficient(rate);
}

void rf_interference_init(RfInterference *rf, uint16_t strength)
{
    if (!rf)
        return;
    memset(rf, 0, sizeof *rf);
    rf->strength = strength > (uint16_t)INT16_MAX
                 ? (uint16_t)INT16_MAX : strength;
}

void rf_interference_reset(RfInterference *rf)
{
    uint16_t strength;

    if (!rf)
        return;
    strength = rf->strength;
    memset(rf, 0, sizeof *rf);
    rf->strength = strength;
}

void rf_interference_set_strength(RfInterference *rf, uint16_t strength)
{
    if (!rf)
        return;
    rf->strength = strength > (uint16_t)INT16_MAX
                 ? (uint16_t)INT16_MAX : strength;
    if (!rf->strength)
        rf_interference_reset(rf);
}

int16_t rf_interference_mix(RfInterference *rf, int16_t pcm,
                            int tx_burst_active, uint32_t sample_rate_hz)
{
    int32_t target, delta, ac_q15, output, contribution;

    if (!rf || !rf->strength || !sample_rate_hz)
        return pcm;
    configure_rate(rf, sample_rate_hz);

    target = tx_burst_active ? (int32_t)Q15_ONE : 0;
    if (target > rf->envelope_q15) {
        delta = ((target - rf->envelope_q15) * rf->attack_q15) >> 15;
        if (!delta)
            delta = 1;
        rf->envelope_q15 += delta;
    } else if (target < rf->envelope_q15) {
        delta = ((rf->envelope_q15 - target) * rf->release_q15) >> 15;
        if (!delta)
            delta = 1;
        rf->envelope_q15 -= delta;
    }
    if (rf->envelope_q15 < 0)
        rf->envelope_q15 = 0;
    if (rf->envelope_q15 > (int32_t)Q15_ONE)
        rf->envelope_q15 = (int32_t)Q15_ONE;

    /* AC coupling subtracts a much slower copy of the rectified power.  A
     * fresh burst therefore rises positive, while the held baseline makes a
     * lone burst's release audibly negative instead of disappearing at zero. */
    delta = (rf->envelope_q15 - rf->baseline_q15) * rf->coupling_q15;
    rf->baseline_q15 += delta >> 15;
    if (rf->baseline_q15 < 0)
        rf->baseline_q15 = 0;
    if (rf->baseline_q15 > (int32_t)Q15_ONE)
        rf->baseline_q15 = (int32_t)Q15_ONE;
    ac_q15 = rf->envelope_q15 - rf->baseline_q15;

    /* Model the speaker/input bandwidth with a one-pole fixed-point filter.
     * No carrier or phase is invented: every non-zero sample is driven by the
     * caller's real TX activity or by the deterministic release tail. */
    delta = (ac_q15 - rf->filtered_q15) * rf->filter_q15;
    rf->filtered_q15 += delta >> 15;
    contribution = (rf->filtered_q15 * (int32_t)rf->strength) >> 15;
    output = (int32_t)pcm + contribution;
    if (output > INT16_MAX)
        output = INT16_MAX;
    else if (output < INT16_MIN)
        output = INT16_MIN;
    return (int16_t)output;
}
