#ifndef DCT3_DSP_BOOT_ROM6_SWEEP_H
#define DCT3_DSP_BOOT_ROM6_SWEEP_H

#include "machine/dsp_boot_radio.h"

typedef enum Rom6SweepPhase {
    ROM6_SWEEP_IDLE,
    ROM6_SWEEP_PLL,
    ROM6_SWEEP_OPEN,
    ROM6_SWEEP_PATH,
    ROM6_SWEEP_GAIN,
    ROM6_SWEEP_CAPTURE,
    ROM6_SWEEP_PROBE_GAIN,
    ROM6_SWEEP_LEVEL_GAIN,
    ROM6_SWEEP_CLOSE,
    ROM6_SWEEP_RESTORE_PLL,
    ROM6_SWEEP_RESTORE_PATH,
    ROM6_SWEEP_REPORT,
    ROM6_SWEEP_DONE,
    ROM6_SWEEP_PREAMBLE,
    ROM6_SWEEP_STOP,
    ROM6_SWEEP_STOP_PATH,
} Rom6SweepPhase;

/* ROM6 survey plans. A 0x57 request interleaves measurements with the
 * serving cell. The band still determines the set of ARFCNs to visit. */
enum {
    ROM6_SWEEP_PASSES = 5,
    ROM6_GSM900_SWEEP_CHANNELS = 174,
    /* ROM6 0x55 mode 0x0114 ends during its eighteenth GSM sweep. */
    ROM6_GSM900_SWEEP_FULL_PASSES = 17,
    ROM6_GSM900_SWEEP_FINAL_CHANNELS = 16,
    ROM6_PCS_SWEEP_PASSES = 8,
    ROM6_PCS_SWEEP_CHANNELS = 299,
    ROM6_MANUAL_SWEEP_PASSES = 3,
    ROM6_SWEEP_GSM_COUNT = 125,
    ROM6_SWEEP_DCS_END = ROM6_SWEEP_GSM_COUNT + 374,
    ROM6_SWEEP_REPORT_PAGES = DSP_BOOT_ROM6_SWEEP_CHANNELS / DSP_BOOT_SWEEP_REPORT_ENTRIES,
};

static inline bool rom6_pcs_carrier(const DspBootRadio *radio, uint16_t channel)
{
    return radio->rom6_profile.high_base == DSP54_HAGAR_PCS_BASE &&
           channel >= 512u && channel < 512u + ROM6_PCS_SWEEP_CHANNELS;
}

static inline bool rom6_serving_sweep(DspBootRom6SweepMode mode)
{
    return mode == BOOT_ROM6_SWEEP_SERVING || mode == BOOT_ROM6_SWEEP_SERVING_PCS ||
           mode == BOOT_ROM6_SWEEP_SERVING_GSM900;
}

static inline bool rom6_gsm900_sweep(DspBootRom6SweepMode mode)
{
    return mode == BOOT_ROM6_SWEEP_GSM900 || mode == BOOT_ROM6_SWEEP_SERVING_GSM900;
}

static inline unsigned rom6_sweep_channel_count(const DspBootRom6Sweep *sweep)
{
    if (rom6_gsm900_sweep(sweep->mode))
        return ROM6_GSM900_SWEEP_CHANNELS;
    return dsp_boot_rom6_pcs_sweep(sweep->mode) ? ROM6_PCS_SWEEP_CHANNELS : DSP_BOOT_ROM6_SWEEP_CHANNELS;
}

static inline unsigned rom6_sweep_pass_count(const DspBootRom6Sweep *sweep)
{
    if (sweep->mode == BOOT_ROM6_SWEEP_GSM900)
        return ROM6_GSM900_SWEEP_FULL_PASSES + 1;
    if (sweep->mode == BOOT_ROM6_SWEEP_SERVING_GSM900)
        return 0x14u; /* Requested passes. The serving scan can be stopped early by 0x0f. */
    return dsp_boot_rom6_pcs_sweep(sweep->mode) ? ROM6_PCS_SWEEP_PASSES
        : (sweep->mode == BOOT_ROM6_SWEEP_MANUAL) ? ROM6_MANUAL_SWEEP_PASSES : ROM6_SWEEP_PASSES;
}

static inline bool rom6_sweep_uses_serving_clock(DspBootRom6SweepMode mode)
{
    return mode == BOOT_ROM6_SWEEP_MANUAL || rom6_serving_sweep(mode);
}

static inline uint16_t rom6_sweep_channel(const DspBootRom6Sweep *sweep, unsigned index)
{
    if (dsp_boot_rom6_pcs_sweep(sweep->mode))
        return (uint16_t)(512u + index);
    if (index < ROM6_SWEEP_GSM_COUNT)
        return (uint16_t)index;
    if (rom6_gsm900_sweep(sweep->mode))
        return (uint16_t)(975u + index - ROM6_SWEEP_GSM_COUNT);
    if (rom6_sweep_uses_serving_clock(sweep->mode)) {
        const unsigned egsm_end = DSP_BOOT_ROM6_SWEEP_CHANNELS - 374u;
        return index < egsm_end ? (uint16_t)(975u + index - ROM6_SWEEP_GSM_COUNT)
                               : (uint16_t)(512u + index - egsm_end);
    }
    if (index < ROM6_SWEEP_DCS_END)
        return (uint16_t)(512u + index - ROM6_SWEEP_GSM_COUNT);
    return (uint16_t)(975u + index - ROM6_SWEEP_DCS_END);
}

#endif
