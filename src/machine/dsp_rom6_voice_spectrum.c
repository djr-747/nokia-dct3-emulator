#include "machine/dsp_rom6_voice_spectrum.h"

#include <stddef.h>

/* The symmetric 240-point Hamming window is rounded at scale 32767.
 * The quarter-sine table is rounded at scale 32768, excluding endpoints. */
static const int16_t window[DSP_ROM6_VOICE_WINDOW / 2] = {
     2621,  2627,  2642,  2668,  2705,  2751,  2808,  2876,
     2953,  3041,  3139,  3247,  3365,  3493,  3631,  3778,
     3935,  4102,  4278,  4463,  4657,  4861,  5073,  5294,
     5523,  5761,  6007,  6262,  6524,  6794,  7071,  7356,
     7648,  7947,  8252,  8564,  8883,  9207,  9538,  9874,
    10215, 10562, 10913, 11269, 11630, 11995, 12364, 12736,
    13112, 13491, 13873, 14257, 14644, 15033, 15424, 15817,
    16211, 16605, 17001, 17397, 17793, 18189, 18585, 18980,
    19375, 19768, 20160, 20550, 20938, 21324, 21707, 22087,
    22465, 22839, 23210, 23577, 23939, 24298, 24652, 25001,
    25345, 25683, 26017, 26344, 26666, 26981, 27290, 27592,
    27887, 28176, 28457, 28730, 28997, 29255, 29505, 29747,
    29981, 30206, 30423, 30631, 30829, 31019, 31200, 31371,
    31533, 31685, 31828, 31960, 32083, 32196, 32299, 32392,
    32475, 32547, 32610, 32662, 32703, 32734, 32755, 32766,
};

static const int16_t quarter_sine[63] = {
      804,  1608,  2411,  3212,  4011,  4808,  5602,  6393,
     7180,  7962,  8740,  9512, 10279, 11039, 11793, 12540,
    13279, 14010, 14733, 15447, 16151, 16846, 17531, 18205,
    18868, 19520, 20160, 20788, 21403, 22006, 22595, 23170,
    23732, 24279, 24812, 25330, 25833, 26320, 26791, 27246,
    27684, 28106, 28511, 28899, 29269, 29622, 29957, 30274,
    30572, 30853, 31114, 31357, 31581, 31786, 31972, 32138,
    32286, 32413, 32522, 32610, 32679, 32729, 32758,
};

static unsigned reverse_bin(unsigned pair)
{
    unsigned reversed = 0;
    for (unsigned bit = 0; bit < 7; ++bit) {
        reversed = reversed * 2 + (pair & 1u);
        pair >>= 1;
    }
    return 2 * reversed;
}

static void radix_four(int16_t *block)
{
    const int32_t even_real = block[0] + block[2];
    const int32_t odd_real = block[4] + block[6];
    const int32_t even_imag = (block[1] + block[3]) >> 2;
    const int32_t odd_imag = (block[5] + block[7]) >> 2;
    const int32_t even_real_diff = (block[0] - block[2]) >> 2;
    const int32_t even_imag_diff = (block[1] - block[3]) >> 2;
    const int32_t odd_real_diff = (block[4] - block[6]) >> 2;
    const int32_t odd_imag_diff = block[5] - block[7];
    block[0] = (int16_t)((even_real + odd_real) >> 2);
    block[1] = (int16_t)(even_imag + odd_imag);
    block[2] = (int16_t)(even_real_diff + (odd_imag_diff >> 2));
    block[3] = (int16_t)(even_imag_diff - odd_real_diff);
    block[4] = (int16_t)((even_real - odd_real) >> 2);
    block[5] = (int16_t)(even_imag - odd_imag);
    block[6] = (int16_t)(even_real_diff + (-odd_imag_diff >> 2));
    block[7] = (int16_t)(even_imag_diff + odd_real_diff);
}

static int32_t sine(unsigned angle, unsigned quarter)
{
    if (angle == 0 || angle == 128)
        return 0;
    if (angle == 64)
        return (int32_t)quarter;
    return quarter_sine[angle < 64 ? angle - 1 : 127 - angle];
}

static void radix_two(int16_t *data, unsigned size)
{
    const unsigned stride = DSP_ROM6_VOICE_SPECTRUM / size;
    const unsigned quarter = size == 8 ? 32768 : 32767;
    for (unsigned k = 0; k < size / 2; ++k) {
        const unsigned angle = k * stride;
        const int32_t imag = sine(angle, quarter);
        const int32_t real = angle < 64 ? sine(64 + angle, 32768) : -sine(angle - 64, 32768);
        for (unsigned i = 2 * k; i < DSP_ROM6_VOICE_SPECTRUM; i += 2 * size) {
            const unsigned j = i + size;
            const int64_t rotated_real = (int64_t)real * data[j] + (int64_t)imag * data[j + 1];
            const int64_t rotated_imag = (int64_t)real * data[j + 1] - (int64_t)imag * data[j];
            const int64_t direct_real = (int64_t)data[i] * 32768;
            const int64_t direct_imag = (int64_t)data[i + 1] * 32768;
            data[i] = (int16_t)((direct_real + rotated_real) >> 16);
            data[i + 1] = (int16_t)((direct_imag + rotated_imag) >> 16);
            data[j] = (int16_t)((direct_real - rotated_real) >> 16);
            data[j + 1] = (int16_t)((direct_imag - rotated_imag) >> 16);
        }
    }
}

static void real_bins(int16_t *data)
{
    const int32_t dc = data[0];
    const int32_t nyquist = data[1];
    data[0] = (int16_t)(8 * (dc + nyquist));
    data[1] = (int16_t)(8 * (dc - nyquist));
    data[128] = (int16_t)(8 * data[128]);
    data[129] = (int16_t)(8 * data[129]);
    for (unsigned k = 1; k < 64; ++k) {
        const unsigned i = 2 * k;
        const unsigned j = DSP_ROM6_VOICE_SPECTRUM - i;
        const int64_t a = data[i], b = data[i + 1], c = data[j], d = data[j + 1];
        const int32_t sine_k = quarter_sine[k - 1];
        const int32_t cosine_k = quarter_sine[63 - k];
        const int64_t real_sum = 4 * (a + c);
        const int64_t imag_diff = 4 * (d - b);
        const int64_t real_rot = 8 * ((d + b) * cosine_k - (a - c) * sine_k);
        const int64_t imag_rot = 8 * ((a - c) * cosine_k + (d + b) * sine_k);
        data[i] = (int16_t)(real_sum + ((real_rot + 32768) >> 16));
        data[i + 1] = (int16_t)(imag_diff + ((imag_rot + 32768) >> 16));
        data[j] = (int16_t)(real_sum + ((-real_rot + 32768) >> 16));
        data[j + 1] = (int16_t)(-imag_diff + ((imag_rot + 32768) >> 16));
    }
}

void dsp_rom6_voice_spectrum(const int16_t samples[DSP_ROM6_VOICE_WINDOW],
                             int16_t spectrum[DSP_ROM6_VOICE_SPECTRUM])
{
    for (unsigned i = 0; i < DSP_ROM6_VOICE_SPECTRUM; i += 2) {
        const unsigned dest = reverse_bin(i / 2);
        spectrum[dest] = 0;
        spectrum[dest + 1] = 0;
        if (i >= DSP_ROM6_VOICE_WINDOW)
            continue;
        for (unsigned part = 0; part < 2; ++part) {
            const unsigned sample = i + part;
            const size_t coefficient = sample < DSP_ROM6_VOICE_WINDOW / 2
                ? sample : DSP_ROM6_VOICE_WINDOW - 1 - sample;
            spectrum[dest + part] = (int16_t)((window[coefficient] * samples[sample] + 16384) >> 15);
        }
    }
    for (unsigned i = 0; i < DSP_ROM6_VOICE_SPECTRUM; i += 8)
        radix_four(spectrum + i);
    for (unsigned size = 8; size <= 128; size *= 2)
        radix_two(spectrum, size);
    real_bins(spectrum);
}
