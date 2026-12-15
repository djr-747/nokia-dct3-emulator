#ifndef DCT3_DSP_BOOT_ROM4_SCAN_STATE_H
#define DCT3_DSP_BOOT_ROM4_SCAN_STATE_H

#include <stdint.h>

enum {
    DSP_BOOT_ROM4_GSM900_CHANNELS = 124,
    ROM4_DCS_SCAN_FIRST = 512,
    ROM4_DCS_SWEEP_CHANNELS = 374,
    ROM4_MANUAL_DCS_START_GAIN = 51,
    ROM4_MANUAL_DCS_TARGET_GAIN = 36,
};

typedef struct DspBootRom4Power {
    int16_t history[16];
    uint32_t energy;
    uint16_t arfcn;
    uint16_t raw_level;
    uint16_t mapped_level;
    uint8_t gain;
    uint8_t blocks;
} DspBootRom4Power;

typedef struct DspBootRom4ManualSweep {
    DspBootRom4Power power;
    uint64_t deadline;
    union {
        uint64_t early_rtc;
        uint64_t post_sweep_rtc;
    };
    int16_t sum[DSP_BOOT_ROM4_GSM900_CHANNELS];
    uint16_t observations;
    uint8_t phase;
    uint8_t displaced;
    uint8_t post_sweep_phase;
    uint8_t post_sweep_blocks;
    uint8_t dcs;
    uint8_t pending_dcs;
} DspBootRom4ManualSweep;

static inline unsigned rom4_manual_channels(const DspBootRom4ManualSweep *sweep)
{
    return sweep->dcs ? ROM4_DCS_SWEEP_CHANNELS : DSP_BOOT_ROM4_GSM900_CHANNELS;
}

#endif
