#ifndef DCT3_DSP_COLD_BOOT_H
#define DCT3_DSP_COLD_BOOT_H

#include <stdint.h>

struct Dct3Machine;

/* Attach the cold loader at the native composition edge before the first
 * MCU instruction. The ROM4 trailer comes from the selected DROM image. */
int machine_attach_dsp_cold_boot(struct Dct3Machine *mach, unsigned version,
                                 const uint16_t rom4_trailer[2]);
int machine_attach_selected_dsp_cold_boot(struct Dct3Machine *mach);
/* For the pinned stock profiles when both GSM DSP image files are absent. */
int machine_attach_profile_dsp_cold_boot(struct Dct3Machine *mach);

#endif
