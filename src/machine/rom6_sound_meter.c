#include "rom6_sound_meter.h"

#include "machine/dsp_boot_power_log.h"

enum {
    FILTER_FEEDBACK = 4337,
    FILTER_SHAPE = 2578,
    FILTER_GAIN = 2048,
};

static int32_t saturate_s32(int64_t value)
{
    if (value < INT32_MIN)
        return INT32_MIN;
    if (value > INT32_MAX)
        return INT32_MAX;
    return (int32_t)value;
}

/* The ADC interrupt's DC blocker stores its unrounded Q16 output. */
int16_t dsp_rom6_sound_meter_remove_dc(DspRom6SoundMeterFilter *filter, int16_t adc)
{
    const int32_t delta = (int32_t)adc - filter->previous_adc;
    const int64_t output = (int64_t)filter->dc - (filter->dc >> 10) + (int64_t)delta * 65536;
    filter->dc = saturate_s32(output);
    filter->previous_adc = adc;
    return (int16_t)(saturate_s32((int64_t)filter->dc + 32768) >> 16);
}

/* Q15 fractional microphone filter used before the stock 6250 meter
 * copies the samples into blocks. Keep the two rounding stages separate. */
int16_t dsp_rom6_sound_meter_filter(DspRom6SoundMeterFilter *filter, int16_t sample)
{
    const int64_t previous = filter->feedback;
    const int64_t feedback =
        ((uint16_t)previous * (int64_t)(2 * FILTER_FEEDBACK) >> 16) +
        (previous >> 16) * (2 * FILTER_FEEDBACK);
    const int64_t filtered =
        (((int64_t)filter->previous_sample * 32768 + sample * (2 * FILTER_FEEDBACK)) >> 2)
        - feedback;
    filter->feedback = (int32_t)(filtered * 2);
    filter->previous_sample = sample;

    const int64_t input = (int64_t)sample * 16384;
    const int64_t difference = filter->feedback - input;
    const int64_t shaped = ((filter->feedback + input) >> 4) -
        (difference >> 16) * (2 * FILTER_SHAPE) -
        ((uint16_t)difference * (int64_t)(2 * FILTER_SHAPE) >> 16);
    const int64_t output = (64 + (shaped >> 16) * (2 * FILTER_GAIN)) * 512 +
        ((uint16_t)shaped * (int64_t)(2 * FILTER_GAIN) >> 7);
    return (int16_t)(saturate_s32(output) >> 16);
}

void dsp_rom6_sound_meter_add(DspRom6SoundMeterPower *window, int16_t filtered)
{
    const int32_t sample = filtered;
    window->sum_squares += (uint32_t)(sample * sample) >> 6;
    ++window->samples;
}

uint8_t dsp_rom6_sound_meter_finish(DspRom6SoundMeterPower *window)
{
    const uint64_t squares = window->sum_squares;
    const uint32_t samples = window->samples;
    *window = (DspRom6SoundMeterPower){0};
    if (!samples)
        return 47;

    return (uint8_t)(47u + (dsp_boot_log_power_q16(squares / samples) >> 22));
}
