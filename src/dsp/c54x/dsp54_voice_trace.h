#ifndef DSP54_VOICE_TRACE_H
#define DSP54_VOICE_TRACE_H

#include <stdint.h>

struct Dsp54;

/* Optional native codec trace at vec20 and port 0x21. */
void dsp54_diag_voice_frame(struct Dsp54 *dsp, uint64_t rtc_mono,
                            uint64_t dsp_steps,
                            unsigned long long deadline,
                            uint16_t frame_word);
void dsp54_diag_voice_dac(uint64_t rtc_mono, uint64_t dsp_steps,
                          uint16_t value);

#endif
