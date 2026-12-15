#ifndef DCT3_DSP_BOOT_TONE_H
#define DCT3_DSP_BOOT_TONE_H

#include <stdbool.h>
#include <stdint.h>

enum { DSP_BOOT_TONE_FRAME_RTC = 1625, DSP_BOOT_TONE_ENVELOPE_MAX = 40 };

static inline uint64_t dsp_boot_codec_next_edge(uint64_t rtc)
{
    return rtc + DSP_BOOT_TONE_FRAME_RTC - rtc % DSP_BOOT_TONE_FRAME_RTC;
}

typedef struct DspBootToneCommand {
    uint64_t rtc;
    uint16_t gate, amplitude, frequency[2];
} DspBootToneCommand;

/* Kept with the event DSP snapshot. Phase is in turns modulo 2^32. */
typedef struct DspBootTone {
    uint64_t next_frame;
    uint32_t phase[2];
    uint16_t frequency[2], amplitude, held_word;
    uint8_t envelope, sustained;
} DspBootTone;

static inline void dsp_boot_tone_command(DspBootTone *tone, DspBootToneCommand cmd)
{
    /* The DSP tests bit 0 to run the tone. The 5110i uses 0003/0002
     * for start/release, where the 5110 uses 00E1/00E0. Idle has no
     * oscillator frequency, even when the enable bit remains set. */
    const bool enabled = (cmd.gate & 1u) && cmd.amplitude && cmd.frequency[0];
    if (!enabled) {
        tone->sustained = 0u;
        return;
    }
    if (!tone->sustained || tone->frequency[0] != cmd.frequency[0] ||
        tone->frequency[1] != cmd.frequency[1]) {
        tone->phase[0] = tone->phase[1] = 0;
        tone->envelope = 0;
    }
    tone->frequency[0] = cmd.frequency[0];
    tone->frequency[1] = cmd.frequency[1];
    tone->amplitude = cmd.amplitude > 0x7fffu ? 0x7fffu : cmd.amplitude;
    tone->sustained = 1u;
    if (!tone->next_frame)
        tone->next_frame = dsp_boot_codec_next_edge(cmd.rtc);
}

/* Integer sine approximation on a half turn. The oscillator runs on codec
 * samples, so the mapping of quarter-Hz mailbox units is independent of RTC
 * and host scheduling. */
static inline int32_t dsp_boot_tone_sine(uint32_t phase)
{
    const int32_t half = (int32_t)((phase >> 16) & 0x7fffu);
    const int32_t product = half * (32768 - half);
    const int32_t sine = (int32_t)((16 * (int64_t)product * 32767) /
                                  (5 * INT64_C(32768) * 32768 - 4 * (int64_t)product));
    return phase & UINT32_C(0x80000000) ? -sine : sine;
}

static inline uint16_t dsp_boot_tone_frame(DspBootTone *tone)
{
    const uint16_t held = tone->held_word;
    if (tone->sustained) {
        if (tone->envelope < DSP_BOOT_TONE_ENVELOPE_MAX)
            ++tone->envelope;
    } else if (tone->envelope) {
        --tone->envelope;
    } else {
        tone->next_frame = 0;
        tone->held_word = 0;
        return held;
    }
    int32_t wave = 0;
    for (unsigned i = 0; i < 2u; ++i) {
        const unsigned qhz = tone->frequency[i];
        if (qhz) {
            tone->phase[i] += (uint32_t)(((uint64_t)qhz << 32) / 32000u);
            wave += dsp_boot_tone_sine(tone->phase[i]);
        }
    }
    const int32_t gain = tone->frequency[1] ? 1536 : 2048;
    const int32_t sample = (int32_t)((int64_t)wave * gain * tone->amplitude * tone->envelope /
        (INT64_C(32768) * 32768 * DSP_BOOT_TONE_ENVELOPE_MAX));
    tone->held_word = (uint16_t)sample;
    tone->next_frame += DSP_BOOT_TONE_FRAME_RTC;
    return held;
}

#endif
