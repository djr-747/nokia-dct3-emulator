#pragma once

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

enum {
    MU4_CODEC_LINE_LEFT, MU4_CODEC_LINE_RIGHT, MU4_CODEC_HEADPHONE_LEFT,
    MU4_CODEC_HEADPHONE_RIGHT, MU4_CODEC_ANALOG, MU4_CODEC_DIGITAL,
    MU4_CODEC_POWER, MU4_CODEC_INTERFACE, MU4_CODEC_RATE, MU4_CODEC_ACTIVE,
    MU4_CODEC_RESET = 15,
    MU4_CODEC_LINE_MUTE = 0x080, MU4_CODEC_UPDATE_PAIR = 0x100,
    MU4_CODEC_BYPASS = 0x08, MU4_CODEC_DAC_SELECT = 0x10, MU4_CODEC_MIC_SELECT = 0x04,
    MU4_CODEC_DAC_MUTE = 0x08,
    MU4_CODEC_LINE_OFF = 0x01, MU4_CODEC_ADC_OFF = 0x04, MU4_CODEC_DAC_OFF = 0x08,
    MU4_CODEC_OUTPUT_OFF = 0x10, MU4_CODEC_OFF = 0x80,
};

typedef struct Mu4Codec {
    uint16_t regs[10];
    double line_gain[2], headphone_gain[2];
} Mu4Codec;

static inline void mu4_codec_reset(Mu4Codec *codec)
{
    *codec = (Mu4Codec){
        .regs = {0x097, 0x097, 0x0f9, 0x0f9, 0x00a, 0x008, 0x007, 0x00a, 0, 0},
        .headphone_gain = {1.0, 1.0},
    };
}

static inline void mu4_codec_write(Mu4Codec *codec, uint16_t word)
{
    const unsigned reg = word >> 9;
    const unsigned value = word & 0x1ffu;
    if (reg == MU4_CODEC_RESET) {
        mu4_codec_reset(codec);
        return;
    }
    if (reg >= sizeof codec->regs / sizeof *codec->regs)
        return;
    codec->regs[reg] = (uint16_t)value;
    if (reg > MU4_CODEC_HEADPHONE_RIGHT)
        return;
    const bool line = reg <= MU4_CODEC_LINE_RIGHT;
    const unsigned level = value & (line ? 0x1fu : 0x7fu);
    const bool mute = line ? (value & MU4_CODEC_LINE_MUTE) != 0 : level <= 0x30u;
    const double db = line ? ((int)level - 0x17) * 1.5 : (int)level - 0x79;
    double *gains = line ? codec->line_gain : codec->headphone_gain;
    gains[reg & 1u] = mute ? 0.0 : pow(10.0, db / 20.0);
    if (value & MU4_CODEC_UPDATE_PAIR) {
        codec->regs[reg ^ 1u] = (uint16_t)(value & ~MU4_CODEC_UPDATE_PAIR);
        gains[(reg & 1u) ^ 1u] = gains[reg & 1u];
    }
}

static inline int16_t mu4_codec_clip(double sample)
{
    if (sample > INT16_MAX)
        return INT16_MAX;
    if (sample < INT16_MIN)
        return INT16_MIN;
    return (int16_t)sample;
}

static inline int16_t mu4_codec_adc(const Mu4Codec *codec, unsigned channel, int16_t line)
{
    if (!(codec->regs[MU4_CODEC_ACTIVE] & 1u) ||
        (codec->regs[MU4_CODEC_POWER] & (MU4_CODEC_OFF | MU4_CODEC_ADC_OFF | MU4_CODEC_LINE_OFF)) ||
        (codec->regs[MU4_CODEC_ANALOG] & MU4_CODEC_MIC_SELECT))
        return 0;
    return mu4_codec_clip(line * codec->line_gain[channel]);
}

static inline int16_t mu4_codec_headphone(const Mu4Codec *codec, unsigned channel,
                                         int16_t line, int16_t dac)
{
    const unsigned power = codec->regs[MU4_CODEC_POWER];
    const unsigned analog = codec->regs[MU4_CODEC_ANALOG];
    if (power & (MU4_CODEC_OFF | MU4_CODEC_OUTPUT_OFF))
        return 0;
    double sample = 0;
    if ((analog & MU4_CODEC_BYPASS) && !(power & MU4_CODEC_LINE_OFF))
        sample += line * codec->line_gain[channel];
    if ((analog & MU4_CODEC_DAC_SELECT) && !(power & MU4_CODEC_DAC_OFF) &&
        !(codec->regs[MU4_CODEC_DIGITAL] & MU4_CODEC_DAC_MUTE) &&
        (codec->regs[MU4_CODEC_ACTIVE] & 1u))
        sample += dac;
    return mu4_codec_clip(sample * codec->headphone_gain[channel]);
}
