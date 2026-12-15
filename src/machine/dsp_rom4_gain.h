#ifndef DCT3_DSP_ROM4_GAIN_H
#define DCT3_DSP_ROM4_GAIN_H

#include <stdbool.h>
#include <stdint.h>

uint32_t dsp_rom4_gain_power(uint32_t prior, int16_t sample, uint16_t attack,
                             uint16_t decay);
unsigned dsp_rom4_gain_exponent(uint32_t power);
int16_t dsp_rom4_gain_sample(uint32_t power, unsigned exponent,
                            int16_t base, int16_t slope, int16_t scale,
                            int16_t sample);

typedef struct {
    uint8_t index;
    uint8_t frames;
} DspRom4GainSelection;

void dsp_rom4_gain_step(DspRom4GainSelection *selection, uint32_t level,
                        const uint32_t *thresholds, unsigned threshold_count);
uint16_t dsp_rom4_gain_curve_address(bool handsfree, unsigned volume, unsigned index);
uint16_t dsp_rom4_gain_scale_address(bool handsfree, unsigned volume, unsigned index);

typedef struct {
    int32_t first_older;
    int32_t first_previous;
    int32_t mixed_older;
    int32_t mixed_previous;
    int32_t second_older;
    int32_t second_previous;
    int16_t input_older;
    int16_t input_previous;
} DspRom4Postfilter;

typedef struct {
    uint32_t receive_power;
    uint32_t microphone_power;
    uint16_t control;
    uint8_t route;
    uint8_t volume;
    DspRom4GainSelection selection;
    DspRom4Postfilter postfilter;
} DspRom4SpeechGain;

void dsp_rom4_speech_gain_start(DspRom4SpeechGain *gain);
void dsp_rom4_speech_gain_configure(DspRom4SpeechGain *gain, uint16_t control,
                                   uint16_t route_and_volume, bool traffic);
void dsp_rom4_speech_gain_microphone(DspRom4SpeechGain *gain, const int16_t *pcm);
void dsp_rom4_speech_gain_receive(DspRom4SpeechGain *gain, const uint16_t *overlay,
                                 int16_t *pcm);
int16_t dsp_rom4_speech_gain_present(DspRom4SpeechGain *gain, const uint16_t *overlay,
                                    int16_t sample);
bool dsp_rom4_speech_gain_valid(const DspRom4SpeechGain *gain);

#endif
