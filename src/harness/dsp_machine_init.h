#ifndef DCT3_HARNESS_DSP_MACHINE_INIT_H
#define DCT3_HARNESS_DSP_MACHINE_INIT_H

#include "machine/machine.h"

/* Resolve explicit images first, then derive non-overridden defaults from
 * the selected hardware. Keep both results for the life of the handset. */
const char *dsp54_resolve_board_from_env(const ModelProfile *product,
                                         Dct3BoardRequest request,
                                         ModelProfile *board,
                                         Dsp54ImageRequest *image);

Dsp54ImageResolveError dsp54_machine_init_from_env(Dct3Machine *machine,
                                 const ModelProfile *profile);

#endif
