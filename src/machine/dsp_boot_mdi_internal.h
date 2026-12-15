#ifndef DCT3_DSP_BOOT_MDI_INTERNAL_H
#define DCT3_DSP_BOOT_MDI_INTERNAL_H

#include "machine/dsp_boot_mdi.h"
#include "models/model.h"

#if DCT3_HAS_C54X
static inline uint16_t ring_word(const uint16_t *shared, unsigned head, unsigned offset)
{
    return shared[(head + offset) % BOOT_MDI_SEND_TAIL];
}
#endif

#endif
