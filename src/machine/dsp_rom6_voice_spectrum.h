#ifndef DCT3_DSP_ROM6_VOICE_SPECTRUM_H
#define DCT3_DSP_ROM6_VOICE_SPECTRUM_H

#include <stdint.h>

enum { DSP_ROM6_VOICE_WINDOW = 240, DSP_ROM6_VOICE_SPECTRUM = 256 };

/* Samples are chronological pre-emphasized codec input. Output uses the
 * ROM6 layout: DC and Nyquist in the first pair, then complex bins 1–127. */
void dsp_rom6_voice_spectrum(const int16_t samples[DSP_ROM6_VOICE_WINDOW],
                             int16_t spectrum[DSP_ROM6_VOICE_SPECTRUM]);

#endif
