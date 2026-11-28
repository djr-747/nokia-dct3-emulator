#ifndef DSP54_VOICE_TRACE_H
#define DSP54_VOICE_TRACE_H

#include <stdint.h>

struct Dsp54;
struct CobbaRadio;

/* Bounded, raw-only observer for native codec bring-up. It records CONFIG at
 * the validated native op02 seam, FRAME immediately before vec20, and DAC at
 * port-0x21 writes. It does not classify readiness or TCH state, and remains
 * inert unless DSP54_VOICE_TRACE is set. */
void dsp54_diag_voice_config(struct CobbaRadio *radio, uint64_t rtc_mono,
                             uint64_t dsp_steps, const uint8_t *payload,
                             unsigned length);
void dsp54_diag_voice_frame(struct Dsp54 *dsp, uint64_t rtc_mono,
                            uint64_t dsp_steps,
                            unsigned long long deadline,
                            unsigned long long frame_seq);
void dsp54_diag_voice_dac(uint64_t rtc_mono, uint64_t dsp_steps,
                          uint16_t value);

#endif
