#ifndef DCT3_DSP_HLE_TONE_H
#define DCT3_DSP_HLE_TONE_H

#include "dsp/host/dsp_services.h"

// The ROM4 and ROM6 HLE backends report the active tone to the PCM mixer.
// C54x produces its own codec samples and leaves DspOps.hle_tone unset.
int dsp_hle_tone(const DspHostServices* svc, int* f1_hz, int* f2_hz);

#endif
