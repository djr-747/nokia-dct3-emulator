#ifndef DCT3_DSP_ROM6_VOICE_FEATURES_H
#define DCT3_DSP_ROM6_VOICE_FEATURES_H

#include "machine/dsp_rom6_voice_spectrum.h"

enum { DSP_ROM6_VOICE_FEATURES = 12 };

/* The resident DSP keeps 240 samples and replaces 80 of them per analysis
 * frame. Apply the codec pre-emphasis before inserting a new sample. */
int16_t dsp_rom6_voice_preemphasis(int16_t current, int16_t previous);
int16_t dsp_rom6_voice_log_energy(int32_t energy);
int dsp_rom6_voice_normalization(int64_t value);
int32_t dsp_rom6_voice_sqrt_mantissa(int32_t mantissa, int exponent);
uint8_t dsp_rom6_voice_quantize(int32_t adjusted, int32_t mantissa, int power);
void dsp_rom6_voice_features(const int16_t samples[DSP_ROM6_VOICE_WINDOW],
                             uint8_t features[DSP_ROM6_VOICE_FEATURES]);

#endif
