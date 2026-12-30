/* Optional host inputs sampled while powering the DSP-facing COBBA. */
#ifndef DSP54_COBBA_INPUTS_H
#define DSP54_COBBA_INPUTS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t value;
    bool present;
} Dsp54CobbaInput;

typedef struct {
    Dsp54CobbaInput serial[16];
    Dsp54CobbaInput agc, status, meas_a, meas_b, iq;
    int parallel;
} Dsp54CobbaInputs;

Dsp54CobbaInputs dsp54_cobba_inputs(int default_parallel);

#endif
