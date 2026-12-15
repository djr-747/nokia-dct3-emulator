#include "machine/dsp_rom6_voice_features.h"

#include <limits.h>

#include "machine/dsp_rom6_voice_feature_tables.h"

enum { VOICE_BANDS = 22, MAGNITUDE_BINS = DSP_ROM6_VOICE_SPECTRUM / 2 };

static int64_t shift(int64_t value, int bits)
{
    return bits >= 0 ? value * (INT64_C(1) << bits) : value >> -bits;
}

int dsp_rom6_voice_normalization(int64_t value)
{
    if (!value)
        return 0;
    uint64_t magnitude = (uint64_t)(value >= 0 ? value : ~value);
    int exponent = 31;
    while (magnitude) {
        magnitude >>= 1;
        --exponent;
    }
    return exponent;
}

static int32_t saturate32(int64_t value)
{
    if (value > INT32_MAX)
        return INT32_MAX;
    if (value < INT32_MIN)
        return INT32_MIN;
    return (int32_t)value;
}

static int32_t rounded_high(int64_t value)
{
    return (int32_t)((value + 32768) >> 16);
}

/* Evaluate the stock polynomial and its parity-dependent correction on a
 * normalized Q15 power measurement. Preserve the conditional replacement
 * values, which can differ from a mathematical integer square root. */
int32_t dsp_rom6_voice_sqrt_mantissa(int32_t mantissa, int exponent)
{
    if (!mantissa)
        return 0;
    const int32_t input = mantissa ^ 0x4000;
    int32_t polynomial = rounded_high(2 * 7366 * input - INT64_C(16886) * 65536);
    polynomial = rounded_high(2 * polynomial * input + INT64_C(20663) * 65536);
    polynomial = rounded_high(2 * polynomial * input - INT64_C(22912) * 65536);
    polynomial = rounded_high(2 * polynomial * input + INT64_C(13563) * 65536);
    const int64_t root = (int64_t)polynomial * input + INT64_C(32768) * input +
                         INT64_C(23171) * 65536 + 4096;
    int32_t result;
    if (exponent & 1) {
        const int32_t candidate = rounded_high(2 * INT64_C(23171) * (root >> 16));
        const int64_t error = 2 * (int64_t)candidate * candidate -
                              (int64_t)mantissa * 32768 - 2 * 23171;
        result = error < 0 ? 23171 : candidate - 1;
    } else {
        const int32_t candidate = saturate32(root) >> 16;
        const int64_t error = 2 * (int64_t)candidate * candidate -
                              (int64_t)mantissa * 65536 - 2 * input;
        result = error <= 0 ? input : candidate - 1;
    }
    return result;
}

static int16_t magnitude_bin(int32_t real, int32_t imag)
{
    const int32_t power = saturate32(2 * ((int64_t)real * real + (int64_t)imag * imag));
    const int exponent = dsp_rom6_voice_normalization(power);
    const int32_t mantissa = saturate32(shift(power, exponent) + 32768) >> 16;
    const int32_t root = dsp_rom6_voice_sqrt_mantissa(mantissa, exponent);
    return (int16_t)rounded_high(shift(root, 16 + ((1 - exponent) >> 1)));
}

/* Fixed-point rational log approximation. The quotient rounds after the
 * 16-bit restoring divide, at the same boundary as the resident DSP. */
static int16_t compress_log(int64_t weighted, int exponent_bias, int precision)
{
    const int exponent = dsp_rom6_voice_normalization(weighted);
    const int32_t mantissa = saturate32(shift(weighted, exponent) + 32768) >> 16;
    const int32_t squared = rounded_high(2 * (int64_t)mantissa * mantissa);
    const int64_t denominator = INT64_C(32764) * 8192 +
        2 * INT64_C(23343) * mantissa + 2 * INT64_C(8192) * squared;
    const int denominator_exponent = dsp_rom6_voice_normalization(denominator);
    const int32_t normalized = saturate32(shift(denominator, denominator_exponent) + 32768) >> 16;
    /* Restore-division compares strictly greater, including on equality. */
    const int32_t quotient = ((1073741824 - 1) / normalized + 1) >> 1;
    const int32_t reciprocal = quotient > INT16_MAX ? INT16_MAX : quotient;
    const int32_t numerator = rounded_high(-INT64_C(19862) * 131072 +
        4 * INT64_C(31536) * squared - 2 * INT64_C(23347) * mantissa);
    const int64_t fraction = shift(2 * (int64_t)numerator * reciprocal, denominator_exponent);
    const int64_t combined = fraction + (exponent_bias - exponent) * INT64_C(2147483648);
    const int final_exponent = dsp_rom6_voice_normalization(combined);
    const int32_t log = saturate32(shift(combined, final_exponent) + 32768) >> 16;
    return (int16_t)(((shift(log, precision - final_exponent) + 16384) * 2) >> 16);
}

int16_t dsp_rom6_voice_log_energy(int32_t energy)
{
    return compress_log(energy < 16 ? 16 : energy, 11, 4);
}

uint8_t dsp_rom6_voice_quantize(int32_t adjusted, int32_t mantissa, int power)
{
    const int exponent = dsp_rom6_voice_normalization(adjusted);
    const int16_t normalized = (int16_t)rounded_high(shift(adjusted, exponent));
    const int64_t product = 2 * (int64_t)normalized * mantissa;
    const int product_exponent = dsp_rom6_voice_normalization(product);
    const int residual = power + 31 - exponent - product_exponent;
    int64_t scaled = 128;
    if (residual >= 0 && product) {
        const int16_t norm = (int16_t)rounded_high(shift(product, product_exponent));
        scaled += (shift(norm, residual - 14) + 1) >> 1;
    }
    if (scaled < 0)
        return 0;
    if (scaled > 255)
        return 255;
    return (uint8_t)scaled;
}

int16_t dsp_rom6_voice_preemphasis(int16_t current, int16_t previous)
{
    const int64_t filtered = INT64_C(65536) * current - 2 * INT64_C(32113) * previous;
    /* The DSP stores the high word with overflow saturation enabled. */
    return (int16_t)(saturate32(filtered + 32768) >> 16);
}

void dsp_rom6_voice_features(const int16_t samples[DSP_ROM6_VOICE_WINDOW],
                             uint8_t features[DSP_ROM6_VOICE_FEATURES])
{
    int16_t spectrum[DSP_ROM6_VOICE_SPECTRUM];
    int16_t magnitude[MAGNITUDE_BINS];
    int16_t log_band[VOICE_BANDS];
    dsp_rom6_voice_spectrum(samples, spectrum);
    for (unsigned bin = 0; bin < MAGNITUDE_BINS; ++bin)
        magnitude[bin] = magnitude_bin(spectrum[2 * bin], spectrum[2 * bin + 1]);
    for (unsigned band = 0; band < VOICE_BANDS; ++band) {
        int64_t weighted = 0;
        const uint16_t *weights = band_weights + bands[band].weight_offset;
        for (unsigned i = 0; i < bands[band].count; ++i)
            weighted += 2 * (int64_t)magnitude[bands[band].first_bin + i] * weights[i];
        log_band[band] = compress_log(weighted, 6, 11);
    }
    for (unsigned feature = 0; feature < DSP_ROM6_VOICE_FEATURES; ++feature) {
        int64_t sum = 0;
        for (unsigned band = 0; band < VOICE_BANDS; ++band)
            sum += (int32_t)log_band[band] * dct[feature][band];
        features[feature] = dsp_rom6_voice_quantize(
            rounded_high(sum >> 1) - quantization[feature].offset,
            quantization[feature].mantissa, quantization[feature].exponent);
    }
}
