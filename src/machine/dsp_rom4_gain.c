#include "dsp_rom4_gain.h"

#include "machine/dsp_boot_mdi.h"
#include "../../third_party/gsm610/dct3_gsm_fr.h"

#include <limits.h>

uint32_t dsp_rom4_gain_power(uint32_t prior, int16_t sample, uint16_t attack,
                             uint16_t decay)
{
    /* The DSP retains the positive Q31 square at input -32768. */
    const int64_t square = 2 * (int64_t)sample * sample;
    const int64_t delta = (int64_t)prior - square;
    const int64_t weight = delta <= 0 ? attack : decay;
    /* The ROM multiplies the signed high half and low Q15 fraction
     * separately, truncating the latter before combining them. */
    const int64_t correction = 2 * weight * (delta >> 16)
        + ((2 * weight * ((delta >> 1) & 0x7fff)) >> 15);
    const int64_t result = square + correction;
    return (uint32_t)(result < 0 ? -result : result);
}

unsigned dsp_rom4_gain_exponent(uint32_t power)
{
    /* EXP normalizes the signed Q31 body after OR with 0x8000. */
    const unsigned leading = __builtin_clz(power | UINT32_C(0x8000));
    return leading ? leading - 1u : 0u;
}

int16_t dsp_rom4_gain_sample(uint32_t power, unsigned exponent,
                            int16_t base, int16_t slope, int16_t scale,
                            int16_t sample)
{
    const uint32_t normalized = power >= 0x8000u ? power << exponent : 0u;
    const int32_t fraction = (normalized >> 16) & 0x3fffu;
    const int32_t gain = (int32_t)(((int64_t)base * 65536 + 2 * fraction * slope) >> 16);
    const int32_t product = (int32_t)((2 * (int64_t)gain * sample) >> 16);
    const int32_t output = (int32_t)((16 * (int64_t)product * scale) >> 16);
    const uint16_t word = (uint16_t)output;
    return word <= INT16_MAX ? (int16_t)word : (int16_t)((int32_t)word - 65536);
}

void dsp_rom4_gain_step(DspRom4GainSelection *selection, uint32_t level,
                        const uint32_t *thresholds, unsigned threshold_count)
{
    /* The control loop measures the microphone and moves one gain step
     * after 50 downlink frames. PC 0x9757 resets before PC 0x9760 counts. */
    if (selection->frames == 50u) {
        unsigned target = 0;
        while (target < threshold_count && level > thresholds[target])
            ++target;
        if (selection->index < target)
            ++selection->index;
        else if (selection->index > target)
            --selection->index;
        selection->frames = 0;
    }
    ++selection->frames;
}

uint16_t dsp_rom4_gain_curve_address(bool handsfree, unsigned volume, unsigned index)
{
    /* ROM4 DROM B4D9..B4EE. Each DARAM curve holds its 16 base words
     * followed by 16 slope words. */
    static const uint16_t ordinary[5] = {0x22d7, 0x22f7, 0x2317, 0x2337, 0x2357};
    static const uint16_t handsfree_2[5] = {0x2357, 0x22d7, 0x22f7, 0x2317, 0x2377};
    static const uint16_t handsfree_3_4[5] = {0x2377, 0x2357, 0x22d7, 0x22f7, 0x2397};
    static const uint16_t handsfree_5_plus[5] = {0x2397, 0x2377, 0x2357, 0x22d7, 0x1da0};
    if (index >= 5u)
        return 0;
    if (!handsfree || volume < 2u)
        return ordinary[index];
    if (volume == 2u)
        return handsfree_2[index];
    if (volume < 5u)
        return handsfree_3_4[index];
    return handsfree_5_plus[index];
}

uint16_t dsp_rom4_gain_scale_address(bool handsfree, unsigned volume, unsigned index)
{
    if (!handsfree || volume < 2u)
        return (uint16_t)(0x22d2u + index);
    if (volume == 2u)
        return (uint16_t)(0x23b7u + index);
    if (volume < 5u)
        return (uint16_t)(0x23bbu + index);
    return (uint16_t)(0x23bfu + index);
}

static uint16_t overlay_word(const uint16_t *overlay, unsigned address)
{
    return overlay[address - BOOT_MDI_OVERLAY_BASE];
}

void dsp_rom4_speech_gain_start(DspRom4SpeechGain *gain)
{
    gain->receive_power = 0;
    gain->microphone_power = 0x62d9u << 2;
    gain->selection = (DspRom4GainSelection){ .index = 1 };
    gain->postfilter = (DspRom4Postfilter){0};
}

void dsp_rom4_speech_gain_configure(DspRom4SpeechGain *gain, uint16_t control,
                                   uint16_t route_and_volume, bool traffic)
{
    gain->control = control;
    gain->volume = (uint8_t)route_and_volume;
    if (traffic && gain->route != (uint8_t)(route_and_volume >> 8)) {
        gain->route = (uint8_t)(route_and_volume >> 8);
        gain->postfilter = (DspRom4Postfilter){0};
    }
}

static bool receive_gain_enabled(const DspRom4SpeechGain *gain)
{
    return ((gain->control & 0x0400u) && (gain->route & 2u)) ||
           ((gain->control & 0x0020u) && (gain->route & 1u));
}

void dsp_rom4_speech_gain_microphone(DspRom4SpeechGain *gain, const int16_t *pcm)
{
    if (!receive_gain_enabled(gain))
        return;
    /* Feed the stock slow power recurrence from the available codec
     * block. The stock VAD-selected paths require separate qualification. */
    const uint16_t weight = gain->route & 2u ? 0x7ff8u : 0x7ffeu;
    for (unsigned i = 0; i < GSM_FR_PCM_SAMPLES; ++i)
        gain->microphone_power = dsp_rom4_gain_power(gain->microphone_power,
                                                    pcm[i], weight, weight);
}

void dsp_rom4_speech_gain_receive(DspRom4SpeechGain *gain, const uint16_t *overlay,
                                 int16_t *pcm)
{
    if (!receive_gain_enabled(gain))
        return;
    const bool handsfree = (gain->route & 2u) != 0;
    uint32_t thresholds[4];
    for (unsigned i = 0; i < 4u; ++i) {
        const unsigned address = 0x22cau + 2u * i;
        thresholds[i] = ((uint32_t)overlay_word(overlay, address) << 16) |
                        overlay_word(overlay, address + 1u);
    }
    dsp_rom4_gain_step(&gain->selection, gain->microphone_power, thresholds,
                       handsfree ? 3u : 4u);
    const unsigned curve = dsp_rom4_gain_curve_address(handsfree, gain->volume,
                                                        gain->selection.index);
    if (curve < BOOT_MDI_OVERLAY_BASE)
        return;
    const unsigned scalar = dsp_rom4_gain_scale_address(handsfree, gain->volume,
                                                         gain->selection.index);
    const int16_t scale = (int16_t)overlay_word(overlay, scalar);
    const uint16_t attack = handsfree ? 0x24acu : 0x63afu;
    for (unsigned i = 0; i < GSM_FR_PCM_SAMPLES; ++i) {
        const uint32_t power = dsp_rom4_gain_power(gain->receive_power, pcm[i],
                                                   attack, 0x7f34u);
        gain->receive_power = power;
        const unsigned exponent = dsp_rom4_gain_exponent(power);
        const int16_t base = (int16_t)overlay_word(overlay, curve + exponent);
        const int16_t slope = (int16_t)overlay_word(overlay, curve + 16u + exponent);
        pcm[i] = dsp_rom4_gain_sample(power, exponent, base, slope, scale, pcm[i]);
    }
}

bool dsp_rom4_speech_gain_valid(const DspRom4SpeechGain *gain)
{
    return gain->selection.index < 5u && gain->selection.frames <= 50u &&
           gain->receive_power <= INT32_MAX && gain->microphone_power <= INT32_MAX;
}

static int32_t saturate_q31(int64_t value)
{
    if (value > INT32_MAX)
        return INT32_MAX;
    if (value < INT32_MIN)
        return INT32_MIN;
    return (int32_t)value;
}

static int64_t dot_q15(int64_t first, int64_t second, int16_t c0, int16_t c1)
{
    const int64_t high = 2 * ((first >> 16) * c0 + (second >> 16) * c1);
    const int64_t low = 2 * ((first & 0xffff) * c0 + (second & 0xffff) * c1);
    return high + (low >> 16);
}

static int32_t postfilter_fold(int64_t first, int64_t second, int16_t c0, int16_t c1,
                               int64_t rounding)
{
    const int64_t difference = first - second;
    /* MPYU uses an unsigned coefficient for each low-word product. */
    const int64_t correction = 2 * (difference >> 16) * c0 +
        ((2 * (difference & 0xffff) * (uint16_t)c0) >> 16);
    const int64_t mixed = saturate_q31(((first + second) >> 4) - correction);
    return saturate_q31(256 * (mixed >> 16) * c1 +
                        ((2 * (mixed & 0xffff) * (uint16_t)c1) >> 9) + rounding);
}

int16_t dsp_rom4_speech_gain_present(DspRom4SpeechGain *gain, const uint16_t *overlay,
                                    int16_t sample)
{
    if (!(gain->control & 0x0200u))
        return sample;
    DspRom4Postfilter *filter = &gain->postfilter;
    const int16_t a0 = (int16_t)overlay_word(overlay, 0x229fu);
    const int16_t a1 = (int16_t)overlay_word(overlay, 0x22a0u);
    const int16_t b0 = (int16_t)overlay_word(overlay, 0x22a1u);
    const int16_t b1 = (int16_t)overlay_word(overlay, 0x22a2u);
    const int16_t first_mix = (int16_t)overlay_word(overlay, 0x22a3u);
    const int16_t first_gain = (int16_t)overlay_word(overlay, 0x22a4u);
    const unsigned second_mix_address = (overlay_word(overlay, 0x2293u) & 1u)
        ? 0x22a5u : 0x22a7u;
    const int16_t second_mix = (int16_t)overlay_word(overlay, second_mix_address);
    const int16_t second_gain = (int16_t)overlay_word(overlay, second_mix_address + 1u);
    const int64_t input = (int64_t)sample * 65536;
    /* ROM4 B503 runs two feedback sections at the codec sample rate.
     * Preserve the split-product truncation and each intermediate SAT. */
    const int32_t first = saturate_q31((int64_t)filter->input_older * 65536 +
        4 * ((int64_t)sample * a0 + (int64_t)filter->input_previous * a1) -
        2 * dot_q15(filter->first_older, filter->first_previous, a0, a1));
    const int32_t mixed = postfilter_fold(first, input, first_mix, first_gain, 0);
    const int32_t second = saturate_q31(2 * (
        ((int64_t)filter->mixed_older >> 1) +
        dot_q15(mixed, filter->mixed_previous, b0, b1) -
        dot_q15(filter->second_older, filter->second_previous, b0, b1)));
    const int32_t output = postfilter_fold(second, mixed, second_mix, second_gain, 0x8000);
    filter->input_older = filter->input_previous;
    filter->input_previous = sample;
    filter->first_older = filter->first_previous;
    filter->first_previous = first;
    filter->mixed_older = filter->mixed_previous;
    filter->mixed_previous = mixed;
    filter->second_older = filter->second_previous;
    filter->second_previous = second;
    return (int16_t)(output >> 16);
}
