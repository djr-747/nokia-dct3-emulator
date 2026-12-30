#include "dsp/hle/tone.h"
#include "dsp/host/dsp_hpi.h"

int dsp_hle_tone(const DspHostServices* svc, int* f1_hz, int* f2_hz) {
    if (!svc || !svc->mem.base) return 0;
    uint32_t amp_a = DCT3_TONE_AMP  & svc->mem.mask;
    if (((svc->mem.base[amp_a] << 8) | svc->mem.base[(amp_a + 1) & svc->mem.mask]) == 0) return 0;  // amplitude gate
    uint32_t o1 = DCT3_TONE_OSC1 & svc->mem.mask, o2 = DCT3_TONE_OSC2 & svc->mem.mask;
    int f1 = (int)(((svc->mem.base[o1] << 8) | svc->mem.base[(o1 + 1) & svc->mem.mask])) >> 2;       // reg is 1/4 Hz
    if (f1 <= 0) return 0;
    int f2 = (int)(((svc->mem.base[o2] << 8) | svc->mem.base[(o2 + 1) & svc->mem.mask])) >> 2;
    *f1_hz = f1;
    *f2_hz = (f2 > 0) ? f2 : 0;
    return 1;
}
