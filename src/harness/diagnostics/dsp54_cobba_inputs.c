#include "dsp/host/dsp54_cobba_inputs.h"
#include <stdio.h>
#include <stdlib.h>

static Dsp54CobbaInput read_input(const char *key)
{
    const char *value = getenv(key);
    if (!value || !*value)
        return (Dsp54CobbaInput){0};
    return (Dsp54CobbaInput){ .present = true, .value = (uint16_t)strtol(value, NULL, 0) };
}

Dsp54CobbaInputs dsp54_cobba_inputs(int default_parallel)
{
    const char *parallel = getenv("DSP54_COBBAPAR");
    Dsp54CobbaInputs inputs = {
        .parallel = parallel && *parallel ? atoi(parallel) : default_parallel,
        .agc = read_input("DSP54_COBBA_AGC"),
        .status = read_input("DSP54_COBBA_STATUS"),
        .meas_a = read_input("DSP54_COBBA_MEASA"),
        .meas_b = read_input("DSP54_COBBA_MEASB"),
        .iq = read_input("DSP54_COBBA_IQ")
    };
    for (unsigned i = 0; i < sizeof inputs.serial / sizeof inputs.serial[0]; ++i) {
        char key[32];
        snprintf(key, sizeof key, "DSP54_COBBA_REG%u", i);
        inputs.serial[i] = read_input(key);
    }
    return inputs;
}
