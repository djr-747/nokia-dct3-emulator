#ifndef DSP54_PAY5110_H
#define DSP54_PAY5110_H

#include <stdint.h>

struct Dsp54;

void dsp54_pay5110_apply(struct Dsp54 *dsp, uint8_t op, uint8_t len,
                         uint8_t tail, unsigned ring_words);

/* Resolve knob text to (enabled, op-selector). Numeric nonzero enables all
 * ops (selector 0); the "3C"/"0D" names enable just that op. Anything else,
 * including "0", disables. */
void dsp54_pay5110_resolve(const char *env, int *enabled_out, int *op_out);

#endif
