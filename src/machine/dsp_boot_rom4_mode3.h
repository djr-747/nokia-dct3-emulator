#ifndef DCT3_DSP_BOOT_ROM4_MODE3_H
#define DCT3_DSP_BOOT_ROM4_MODE3_H

#include "gsm/l1/gsm_ul.h"

#include <stdbool.h>
#include <stdint.h>

enum {
    DSP_BOOT_ROM4_MODE3_WINDOW_LEAD = 96,
    DSP_BOOT_ROM4_MODE3_AIR_START = 24,
    DSP_BOOT_ROM4_MODE3_LATCHED_WORDS = 640,
};

bool dsp_boot_rom4_mode3_burst(
    const int16_t latched[DSP_BOOT_ROM4_MODE3_LATCHED_WORDS],
    unsigned tsc, const int16_t dc[2], uint8_t soft[GSM_UL_LANE_BITS]);

void dsp_boot_rom4_mode3_decode(
    const uint8_t soft[GSM_UL_LANES][GSM_UL_LANE_BITS],
    const uint16_t weights[GSM_UL_LANES], uint8_t payload[GSM_UL_L2_BYTES]);

#endif
