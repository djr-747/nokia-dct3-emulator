#include "gsm/l1/gsm_gmsk.h"

#include <limits.h>

enum {
    GSM_GMSK_PULSE_TAPS = 9,
    GSM_GMSK_TRELLIS_STATES = 16,
    GSM_GMSK_FUTURE_BITS = 2,
    GSM_GMSK_MAX_STEPS = GSM_GMSK_MAX_BITS + GSM_GMSK_FUTURE_BITS
};

/* Q15 samples of the normalized BT=0.3 Gaussian impulse at half-symbol
 * spacing, centered on tap 4. Sum is exactly 32768. This is intentionally a
 * compact Gaussian frequency-pulse model, not the downlink's two-pulse
 * Laurent approximation. */
static const int16_t g_gaussian_q15[GSM_GMSK_PULSE_TAPS] = {
    1, 46, 1141, 7797, 14798, 7797, 1141, 46, 1
};

/* Quarter-wave sine table at 1/64-quarter-turn spacing. Linear interpolation
 * makes the phase lookup deterministic without libm or target-specific FP. */
static const int16_t g_sine_quarter_q15[65] = {
    0, 804, 1608, 2410, 3212, 4011, 4808, 5602,
    6393, 7179, 7962, 8739, 9512, 10278, 11039, 11793,
    12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530,
    18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
    23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790,
    27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956,
    30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971,
    32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757,
    32767
};

static int16_t quarter_sine_q15(uint32_t phase_quarter)
{
    const uint32_t quarter_turn = 0x40000000u;
    uint64_t scaled;
    unsigned index;
    uint32_t fraction;
    int32_t a, b;

    if (phase_quarter >= quarter_turn)
        return g_sine_quarter_q15[64];

    scaled = (uint64_t)phase_quarter * 64u;
    index = (unsigned)(scaled >> 30);
    fraction = (uint32_t)(scaled & (quarter_turn - 1u));
    a = g_sine_quarter_q15[index];
    b = g_sine_quarter_q15[index + 1u];
    return (int16_t)(a + (int32_t)(((int64_t)(b - a) * fraction) >> 30));
}

static void phase_sincos_q15(uint32_t turns_q32, int16_t *sine, int16_t *cosine)
{
    const uint32_t quarter_turn = 0x40000000u;
    uint32_t fraction = turns_q32 & (quarter_turn - 1u);

    switch (turns_q32 >> 30) {
    case 0:
        *sine = quarter_sine_q15(fraction);
        *cosine = quarter_sine_q15(quarter_turn - fraction);
        break;
    case 1:
        *sine = quarter_sine_q15(quarter_turn - fraction);
        *cosine = (int16_t)-quarter_sine_q15(fraction);
        break;
    case 2:
        *sine = (int16_t)-quarter_sine_q15(fraction);
        *cosine = (int16_t)-quarter_sine_q15(quarter_turn - fraction);
        break;
    default:
        *sine = (int16_t)-quarter_sine_q15(quarter_turn - fraction);
        *cosine = quarter_sine_q15(fraction);
        break;
    }
}

static int32_t bit_sign_q15(uint8_t bit)
{
    return (bit & 1u) ? 32768 : -32768;
}

static int32_t shaped_frequency_q15(const uint8_t *bits, size_t bit_count,
                                    int sample_index)
{
    int32_t sum = 0;

    for (int tap = 0; tap < GSM_GMSK_PULSE_TAPS; tap++) {
        int source_sample = sample_index + tap - 4;
        int32_t sign = -32768;
        if (source_sample >= 0 && (size_t)source_sample < bit_count * 2u)
            sign = bit_sign_q15(bits[(unsigned)source_sample / 2u]);
        sum += (int32_t)g_gaussian_q15[tap] * sign;
    }
    /* The tap sum is exactly 32768, so this preserves +/-unity exactly. */
    return sum / 32768;
}

static int16_t scale_envelope_q15(int16_t sample, uint16_t envelope_q15)
{
    int32_t product = (int32_t)sample * (int32_t)envelope_q15;
    int32_t scaled = product / 32768;
    if (scaled > INT16_MAX) scaled = INT16_MAX;
    else if (scaled < INT16_MIN) scaled = INT16_MIN;
    return (int16_t)scaled;
}

int gsm_gmsk_modulate_2sps_offset(
    const uint8_t *bits, size_t bit_count, unsigned half_sample_offset,
    uint32_t initial_phase_turns_q32, const uint16_t *envelope_q15,
    const uint32_t *phase_offset_turns_q32, int16_t out_iq[][2])
{
    uint32_t phase = initial_phase_turns_q32;
    size_t sample_count;

    if (!bits || !out_iq || bit_count == 0u || bit_count > GSM_GMSK_MAX_BITS ||
        half_sample_offset > 1u)
        return -1;
    sample_count = bit_count * GSM_GMSK_SAMPLES_PER_SYMBOL;

    for (size_t n = 0; n < sample_count; n++) {
        int32_t frequency = shaped_frequency_q15(bits, bit_count, (int)n);
        int16_t sine, cosine;
        uint16_t envelope = envelope_q15 ? envelope_q15[n] : 32768u;
        uint32_t phase_sample = phase +
            (half_sample_offset
                 ? (uint32_t)((int64_t)frequency * 8192)
                 : 0u) +
            (phase_offset_turns_q32 ? phase_offset_turns_q32[n] : 0u);

        phase_sincos_q15(phase_sample, &sine, &cosine);
        out_iq[n][0] = scale_envelope_q15(cosine, envelope);
        out_iq[n][1] = scale_envelope_q15(sine, envelope);

        /* h=1/2: a full-strength input changes phase by pi/4 per half-symbol.
         * A negative frequency increment wraps naturally in the turn counter. */
        phase += (uint32_t)((int64_t)frequency * 16384);
    }
    return 0;
}

int gsm_gmsk_modulate_2sps(const uint8_t *bits, size_t bit_count,
                           uint32_t initial_phase_turns_q32,
                           const uint16_t *envelope_q15,
                           const uint32_t *phase_offset_turns_q32,
                           int16_t out_iq[][2])
{
    return gsm_gmsk_modulate_2sps_offset(
        bits, bit_count, 0u, initial_phase_turns_q32, envelope_q15,
        phase_offset_turns_q32, out_iq);
}

int gsm_gmsk_serial_sample_at_qs(
    const int16_t in_iq[][2], size_t pair_count,
    uint64_t start_absolute_qs, uint64_t absolute_qs,
    int16_t *out_sample)
{
    uint64_t offset_qs;
    uint64_t pair_index;
    unsigned half_sample_offset = (unsigned)(start_absolute_qs & 1u);

    if (!out_sample || !in_iq || !pair_count)
        return -1;
    if ((uint64_t)pair_count >
        (UINT64_MAX - half_sample_offset) / 2u)
        return -1;
    *out_sample = 0;
    if (absolute_qs < start_absolute_qs)
        return 0;
    offset_qs = absolute_qs - start_absolute_qs;
    if (offset_qs >= (uint64_t)pair_count * 2u + half_sample_offset)
        return 0;
    if (offset_qs < half_sample_offset)
        return 1;
    pair_index = (offset_qs - half_sample_offset) / 2u;
    if (pair_index >= pair_count)
        return 0;
    *out_sample = in_iq[pair_index][absolute_qs & 1u];
    return 1;
}

static int32_t pattern_frequency_q15(uint8_t state, uint8_t newest_bit,
                                     int sample_index)
{
    int32_t sum = 0;

    for (int tap = 0; tap < GSM_GMSK_PULSE_TAPS; tap++) {
        int source_sample = sample_index + tap - 4;
        int symbol = source_sample >= 0 ? source_sample / 2 : -1;
        int relative = symbol - (sample_index / 2 - 2);
        uint8_t bit = 0u;

        if (relative >= 0 && relative < 4)
            bit = (uint8_t)((state >> (3 - relative)) & 1u);
        else if (relative == 4)
            bit = newest_bit;

        sum += (int32_t)g_gaussian_q15[tap] * bit_sign_q15(bit);
    }
    return sum / 32768;
}

/* A1: the observed IQ dot/cross products and the phase-offset delta
 * depend only on the sample, not on the trellis branch. They were
 * recomputed for every candidate branch (up to 32 per step); compute
 * them once per sample transition and reuse across branches. */
typedef struct {
    int64_t dot;
    int64_t cross;
    uint32_t phase_delta;
} BranchObservation;

static void branch_observation(const int16_t in_iq[][2], size_t sample,
                               const uint32_t *phase_offset_turns_q32,
                               BranchObservation *obs)
{
    obs->dot = (int64_t)in_iq[sample][0] * in_iq[sample + 1u][0] +
               (int64_t)in_iq[sample][1] * in_iq[sample + 1u][1];
    obs->cross = (int64_t)in_iq[sample][0] * in_iq[sample + 1u][1] -
                 (int64_t)in_iq[sample][1] * in_iq[sample + 1u][0];
    obs->phase_delta = phase_offset_turns_q32
        ? phase_offset_turns_q32[sample + 1u] - phase_offset_turns_q32[sample]
        : 0u;
}

static int64_t branch_metric_q15(const BranchObservation *obs,
                                 int32_t frequency)
{
    uint32_t phase_step = (uint32_t)((int64_t)frequency * 16384) +
                          obs->phase_delta;
    int16_t sine, cosine;

    phase_sincos_q15(phase_step, &sine, &cosine);
    return (obs->dot * cosine + obs->cross * sine) / 32768;
}

/* A1: for sample_index >= 8 the nine-tap Gaussian sum depends only on
 * (state, newest bit, sample parity) — the tap window no longer
 * touches the sequence boundary. A per-call table (representative
 * indices 200/201) replaces the per-branch tap loop; boundary indices
 * keep the direct computation. Proven exact for indices [8, 2000). */
typedef int32_t PatternTable[GSM_GMSK_TRELLIS_STATES][2][2];

static void pattern_table_build(PatternTable table)
{
    for (unsigned state = 0; state < GSM_GMSK_TRELLIS_STATES; state++)
        for (unsigned bit = 0; bit < 2u; bit++)
            for (unsigned parity = 0; parity < 2u; parity++)
                table[state][bit][parity] =
                    pattern_frequency_q15((uint8_t)state, (uint8_t)bit,
                                          200 + (int)parity);
}

static int32_t pattern_frequency_fast(const PatternTable table,
                                      uint8_t state, uint8_t bit,
                                      int sample_index)
{
    if (sample_index < 8)
        return pattern_frequency_q15(state, bit, sample_index);
    return table[state & 15u][bit & 1u][sample_index & 1];
}

static int32_t observed_frequency_q15(const PatternTable table,
                                      uint8_t state, uint8_t bit,
                                      int sample_index,
                                      unsigned half_sample_offset)
{
    int32_t frequency = pattern_frequency_fast(table, state, bit,
                                               sample_index);

    if (half_sample_offset) {
        int32_t next = pattern_frequency_fast(table, state, bit,
                                              sample_index + 1);
        frequency = (frequency + next) / 2;
    }
    return frequency;
}

static int signal_energy_valid(const int16_t in_iq[][2], size_t bit_count)
{
    const size_t sample_count = bit_count * GSM_GMSK_SAMPLES_PER_SYMBOL;
    uint64_t energy = 0u;

    for (size_t sample = 0; sample < sample_count; sample++) {
        int64_t i = in_iq[sample][0];
        int64_t q = in_iq[sample][1];
        energy += (uint64_t)(i * i) + (uint64_t)(q * q);
    }

    return energy >= (uint64_t)GSM_GMSK_MIN_AVERAGE_IQ_POWER * sample_count;
}

int gsm_gmsk_demodulate_2sps_offset(
    const int16_t in_iq[][2], size_t bit_count,
    const uint8_t *known_bits, const uint8_t *known_mask,
    const uint32_t *phase_offset_turns_q32, unsigned half_sample_offset,
    uint8_t *out_bits)
{
    int64_t previous[GSM_GMSK_TRELLIS_STATES];
    int64_t current[GSM_GMSK_TRELLIS_STATES];
    PatternTable pattern_table;
    uint8_t traceback[GSM_GMSK_MAX_STEPS][GSM_GMSK_TRELLIS_STATES];
    size_t steps;
    unsigned best_state = 0u;

    if (!in_iq || !out_bits || bit_count == 0u || bit_count > GSM_GMSK_MAX_BITS ||
        half_sample_offset > 1u ||
        (known_mask && !known_bits))
        return GSM_GMSK_DEMOD_BAD_ARGUMENT;

    /* Bound the trellis to active int16-scale input. The accumulated energy
     * uses uint64_t and is bounded by 2*32768^2*2*GSM_GMSK_MAX_BITS. */
    if (!signal_energy_valid(in_iq, bit_count))
        return GSM_GMSK_DEMOD_LOW_SIGNAL;

    steps = bit_count + GSM_GMSK_FUTURE_BITS;
    for (unsigned state = 0; state < GSM_GMSK_TRELLIS_STATES; state++)
        previous[state] = INT64_MIN / 4;
    previous[0] = 0;

    pattern_table_build(pattern_table);
    for (size_t step = 0; step < steps; step++) {
        BranchObservation obs0, obs1;
        if (step >= GSM_GMSK_FUTURE_BITS) {
            size_t symbol = step - GSM_GMSK_FUTURE_BITS;
            branch_observation(in_iq, 2u * symbol,
                               phase_offset_turns_q32, &obs0);
            if (symbol + 1u < bit_count)
                branch_observation(in_iq, 2u * symbol + 1u,
                                   phase_offset_turns_q32, &obs1);
        }
        for (unsigned state = 0; state < GSM_GMSK_TRELLIS_STATES; state++)
            current[state] = INT64_MIN / 4;

        for (unsigned state = 0; state < GSM_GMSK_TRELLIS_STATES; state++) {
            if (previous[state] <= INT64_MIN / 8)
                continue;

            unsigned first_bit = 0u;
            unsigned last_bit = 1u;
            if (step >= bit_count) {
                /* Fixed zero-bit future context for the symmetric pulse. */
                last_bit = 0u;
            } else if (known_mask && known_mask[step]) {
                first_bit = last_bit = known_bits[step] & 1u;
            }

            for (unsigned bit = first_bit; bit <= last_bit; bit++) {
                unsigned next_state = ((state << 1) | bit) & 15u;
                int64_t score = previous[state];
                if (step >= GSM_GMSK_FUTURE_BITS) {
                    size_t symbol = step - GSM_GMSK_FUTURE_BITS;
                    int sample_index = (int)(2u * symbol);
                    int32_t f0 = observed_frequency_q15(
                        pattern_table, (uint8_t)state, (uint8_t)bit,
                        sample_index, half_sample_offset);
                    int32_t f1 = observed_frequency_q15(
                        pattern_table, (uint8_t)state, (uint8_t)bit,
                        sample_index + 1, half_sample_offset);
                    score += branch_metric_q15(&obs0, f0);
                    if (symbol + 1u < bit_count)
                        score += branch_metric_q15(&obs1, f1);
                }
                if (score > current[next_state]) {
                    current[next_state] = score;
                    traceback[step][next_state] = (uint8_t)state;
                }
            }
        }

        for (unsigned state = 0; state < GSM_GMSK_TRELLIS_STATES; state++)
            previous[state] = current[state];
    }

    for (unsigned state = 1; state < GSM_GMSK_TRELLIS_STATES; state++) {
        if (previous[state] > previous[best_state])
            best_state = state;
    }

    for (size_t step = steps; step-- > 0u;) {
        unsigned state = best_state;
        if (step < bit_count)
            out_bits[step] = (uint8_t)(state & 1u);
        best_state = traceback[step][state];
    }
    return 0;
}

int gsm_gmsk_demodulate_2sps(const int16_t in_iq[][2], size_t bit_count,
                             const uint8_t *known_bits,
                             const uint8_t *known_mask,
                             const uint32_t *phase_offset_turns_q32,
                             uint8_t *out_bits)
{
    return gsm_gmsk_demodulate_2sps_offset(
        in_iq, bit_count, known_bits, known_mask, phase_offset_turns_q32, 0u,
        out_bits);
}
