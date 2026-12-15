#include "machine/dsp_boot_rom4_mode3.h"

#include "gsm/l1/gsm_dl.h"
#include "machine/dsp_boot_rom4_sch.h"
#include "machine/dsp_boot_rx_filter.h"
#include <string.h>

enum {
    FIR_FIRST = 20, IQ_PAIRS = 152, TRAINING_SPLIT = 176,
    TAP_WORDS = 10, TRAINING_BITS = 16, TRAINING_PAIRS = 9,
    MATCHED_WORDS = 142, EQUALIZER_WORDS = 146, EQUALIZER_STATES = 16,
    DECODE_STEPS = 232, HALF_BURST = GSM_UL_LANE_BITS / 2
};

static int64_t floor_shift(int64_t value, unsigned shift)
{
    const int64_t divisor = (int64_t)1 << shift;
    return value >= 0 ? value / divisor : -((-value + divisor - 1) / divisor);
}

static int16_t signed_word(int64_t value)
{
    const uint16_t word = (uint16_t)value;
    return word < 0x8000u ? (int16_t)word : (int16_t)((int32_t)word - 65536);
}

static int32_t magnitude(int32_t value)
{
    return value < 0 ? -value : value;
}

/* The DSP uses restoring division with a zero quotient bit on equality. */
static int32_t divide_q15(int32_t value, uint32_t divisor)
{
    const int64_t magnitude_q15 = (int64_t)magnitude(value) * 32768;
    const int32_t quotient = magnitude_q15 ? (int32_t)((magnitude_q15 - 1) / divisor) : 0;
    return value < 0 ? -quotient : quotient;
}

static void correlate(const int16_t *iq, const uint8_t *training, unsigned phase, int16_t out[2])
{
    int32_t sum[2] = {0};
    for (unsigned i = 0; i < TRAINING_BITS; ++i) {
        const int sign = training[(phase + i) % TRAINING_BITS] ? -1 : 1;
        sum[0] += sign * iq[2 * i];
        sum[1] += sign * iq[2 * i + 1];
    }
    out[0] = signed_word(sum[0]);
    out[1] = signed_word(sum[1]);
}

static unsigned channel_taps(const int16_t *iq, const uint8_t *training,
                             int16_t taps[TAP_WORDS])
{
    uint64_t energy[TRAINING_PAIRS];
    for (unsigned i = 0; i < TRAINING_PAIRS; ++i) {
        int16_t pair[2];
        correlate(iq + 136, training, 9u - i, pair);
        energy[i] = (uint64_t)((int64_t)pair[0] * pair[0] + (int64_t)pair[1] * pair[1]);
    }

    uint64_t peak = 0;
    int alignment = 0;
    for (unsigned i = 0; i < 5; ++i) {
        uint64_t window = 0;
        for (unsigned j = 0; j < 5; ++j)
            window += energy[i + j];
        if (window > peak) {
            peak = window;
            alignment = (int)i - 1;
        }
    }

    int32_t cutoff[2] = {0};
    for (unsigned i = 0; i < TAP_WORDS / 2; ++i) {
        int16_t early[2], late[2];
        correlate(iq + 140 + 2 * alignment, training, 10u - i, early);
        correlate(iq + 128 + 2 * alignment, training, 4u - i, late);
        for (unsigned lane = 0; lane < 2; ++lane) {
            const int16_t tap = signed_word(floor_shift((int32_t)early[lane] + late[lane], 1));
            taps[2 * i + lane] = tap;
            if (magnitude(tap) > cutoff[lane])
                cutoff[lane] = magnitude(tap);
        }
    }

    for (unsigned i = 0; i < TAP_WORDS; ++i)
        if (magnitude(taps[i]) < cutoff[i % 2] / 4)
            taps[i] = 0;
    return (unsigned)(alignment + 1);
}

static bool matched_filter(const int16_t *iq, const int16_t taps[TAP_WORDS],
                           unsigned start, int16_t inputs[EQUALIZER_WORDS],
                           int16_t channel[DSP_BOOT_ROM4_SCH_CHANNEL_TERMS])
{
    uint64_t power = 0;
    int64_t correlation[4] = {0};
    for (unsigned i = 0; i < TAP_WORDS; ++i) {
        power += (uint64_t)((int32_t)taps[i] * taps[i]);
        for (unsigned j = 0; j < 4 && i + 2 * (j + 1) < TAP_WORDS; ++j)
            correlation[j] += (int32_t)taps[i] * taps[i + 2 * (j + 1)];
    }
    if (!power)
        return false;

    unsigned shift = 0;
    while (power > 32767u) {
        power >>= 1;
        ++shift;
    }
    for (unsigned i = 0; i < DSP_BOOT_ROM4_SCH_CHANNEL_TERMS; ++i) {
        int64_t cost = correlation[0];
        for (unsigned j = 1; j < 4; ++j)
            cost += i & (8u >> j) ? -correlation[j] : correlation[j];
        const int32_t term = (int32_t)floor_shift(cost, shift + 4);
        channel[i] = signed_word(floor_shift(divide_q15(term, (uint32_t)power), 2));
    }
    int16_t filter[TAP_WORDS];
    for (unsigned i = 0; i < TAP_WORDS; ++i)
        filter[i] = signed_word(divide_q15(taps[i], (uint32_t)power));
    for (unsigned i = 0; i < MATCHED_WORDS; ++i) {
        int64_t total = 0;
        for (unsigned j = 0; j < TAP_WORDS; ++j)
            total += (int32_t)filter[j] * iq[start + 2 * i + j];
        inputs[i] = signed_word(floor_shift(total, shift + 2));
    }
    for (unsigned i = MATCHED_WORDS; i < EQUALIZER_WORDS; ++i)
        inputs[i] = 100;
    return true;
}

static int32_t max_metric(int32_t a, int32_t b)
{
    return a > b ? a : b;
}

bool dsp_boot_rom4_mode3_burst(
    const int16_t latched[DSP_BOOT_ROM4_MODE3_LATCHED_WORDS],
    unsigned tsc, const int16_t dc[2], uint8_t soft[GSM_UL_LANE_BITS])
{
    int16_t filtered[2 * (IQ_PAIRS + 1)] = {0};
    for (unsigned i = 0; i < IQ_PAIRS; ++i)
        for (unsigned lane = 0; lane < 2; ++lane)
            filtered[2 * i + lane] = signed_word(
                dsp_boot_rx_filter(latched + FIR_FIRST + 4 * i, 12, lane) - dc[lane]);
    int16_t iq[2 * IQ_PAIRS];
    dsp_boot_rom4_derotate(filtered, 0, 0, 0, IQ_PAIRS, iq);

    const uint8_t clear[GSM_UL_LANE_BITS] = {0};
    uint8_t training_burst[148];
    gsm_normal_burst(clear, tsc, training_burst);
    const uint8_t *training = training_burst + 61;
    int16_t search[2 * IQ_PAIRS];
    memcpy(search, iq, TRAINING_SPLIT * sizeof *search);
    memcpy(search + TRAINING_SPLIT, filtered + TRAINING_SPLIT,
           (2 * IQ_PAIRS - TRAINING_SPLIT) * sizeof *search);
    int16_t taps[TAP_WORDS];
    const unsigned start = 2 + 2 * channel_taps(search, training, taps);
    int16_t symbols[EQUALIZER_WORDS], channel[DSP_BOOT_ROM4_SCH_CHANNEL_TERMS];
    if (!matched_filter(iq, taps, start, symbols, channel))
        return false;
    int16_t equalized[EQUALIZER_WORDS];
    dsp_boot_rom4_equalize_symbols(symbols, EQUALIZER_WORDS, channel, equalized);
    const int16_t *metrics = equalized + EQUALIZER_WORDS - MATCHED_WORDS;

    int32_t denominator = 0;
    for (unsigned i = 0; i < 26; ++i)
        denominator += training[i % TRAINING_BITS] ? -metrics[58 + i] : metrics[58 + i];
    const int32_t scale = (divide_q15(26, (uint32_t)max_metric(53, denominator)) * 30720) >> 15;
    for (unsigned i = 0; i < GSM_UL_LANE_BITS; ++i) {
        const int32_t symbol = metrics[i + (i >= HALF_BURST ? 28 : 0)];
        const int32_t value = (magnitude(symbol) * scale) >> 12;
        const unsigned quantized = value > 7 ? 7u : (unsigned)value;
        soft[i] = (uint8_t)(symbol < 0 ? 15u - quantized : quantized);
    }
    return true;
}

void dsp_boot_rom4_mode3_decode(
    const uint8_t soft[GSM_UL_LANES][GSM_UL_LANE_BITS],
    const uint16_t weights[GSM_UL_LANES], uint8_t payload[GSM_UL_L2_BYTES])
{
    int16_t input[2 * DECODE_STEPS];
    for (unsigned lane = 0; lane < GSM_UL_LANES; ++lane) {
        for (unsigned half = 0; half < 2; ++half) {
            for (unsigned i = 0; i < HALF_BURST; ++i) {
                const unsigned index =
                    (HALF_BURST * (lane + half * GSM_UL_LANES) + 64 * i) % GSM_UL_CODED_BITS;
                const int32_t nibble = soft[lane][2 * i + half];
                const int32_t metric = nibble >= 8 ? nibble - 16 : nibble;
                input[index] = (int16_t)floor_shift((2 * metric + 1) * (int32_t)weights[index % 4], 13);
            }
        }
    }
    for (unsigned i = GSM_UL_CODED_BITS; i < 2 * DECODE_STEPS; ++i)
        input[i] = 127;

    int16_t paths[2][EQUALIZER_STATES];
    paths[0][0] = 0;
    for (unsigned i = 1; i < EQUALIZER_STATES; ++i)
        paths[0][i] = -512;
    uint16_t survivors[DECODE_STEPS];
    for (unsigned i = 0; i < DECODE_STEPS; ++i) {
        const int16_t *prev = paths[i % 2];
        int16_t *next = paths[1 - i % 2];
        const int32_t x = input[2 * i], y = input[2 * i + 1];
        uint16_t choices = 0;
        for (unsigned j = 0; j < EQUALIZER_STATES / 2; ++j) {
            const int32_t branch = j < 4 ? x + y : x - y;
            const int32_t term = j % 2 ? -branch : branch;
            const int16_t high_plus = signed_word(prev[2 * j] + term);
            const int16_t low_plus = signed_word(prev[2 * j + 1] - term);
            const int16_t high_minus = signed_word(prev[2 * j] - term);
            const int16_t low_minus = signed_word(prev[2 * j + 1] + term);
            choices = (uint16_t)((choices << 2) | ((high_plus <= low_plus) << 1) |
                                 (high_minus <= low_minus));
            next[j] = (int16_t)max_metric(high_plus, low_plus);
            next[j + EQUALIZER_STATES / 2] = (int16_t)max_metric(high_minus, low_minus);
        }
        survivors[i] = choices;
    }

    memset(payload, 0, GSM_UL_L2_BYTES);
    unsigned state = 0;
    for (unsigned i = DECODE_STEPS; i-- > 4;) {
        const unsigned selector = state == 15 ? 15 : (2 * state) % 15;
        const unsigned bit = (survivors[i] >> (15 - selector)) & 1u;
        state = ((state << 1) | bit) & 15u;
        const unsigned index = i - 4;
        if (index < GSM_UL_L2_BYTES * 8)
            payload[index / 8] |= (uint8_t)(bit << (index % 8));
    }
}
