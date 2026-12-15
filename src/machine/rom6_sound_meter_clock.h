#ifndef DCT3_ROM6_SOUND_METER_CLOCK_H
#define DCT3_ROM6_SOUND_METER_CLOCK_H

#include <stdint.h>

#include "gsm/radio/clocks.h"

enum {
    DSP_ROM6_SOUND_METER_FRAME_RTC = GSM_QS_PER_FRAME * GSM_QS_PER_MCU_CYCLE,
    DSP_ROM6_SOUND_METER_SLOT_RTC = 31000,
};

static inline uint64_t dsp_rom6_sound_meter_slot(uint64_t rtc, uint32_t phase)
{
    const uint32_t frame = DSP_ROM6_SOUND_METER_FRAME_RTC;
    return rtc + (phase + frame - rtc % frame) % frame;
}

#endif
