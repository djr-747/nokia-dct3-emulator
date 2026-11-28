#ifndef DCT3_HARNESS_DSP_MACHINE_INIT_H
#define DCT3_HARNESS_DSP_MACHINE_INIT_H

#include "machine/machine.h"

Dsp54ImageResolveError dsp54_machine_init_from_env(Dct3Machine *machine,
                                 const ModelProfile *profile);

#endif
