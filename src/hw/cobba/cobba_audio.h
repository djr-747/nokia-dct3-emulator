#ifndef DCT3_COBBA_AUDIO_H
#define DCT3_COBBA_AUDIO_H

#include <stdint.h>

/* COBBA's serial audio words contain signed payload bits12..0, with sign
 * extension in15..13. See NSE-1 System Module (03/98) p3-32 and NHM-5NX
 * System Module (09/00) Fig16. This is independent of the 12-bit parallel
 * RFI/control bus. Host PCM uses the full signed-16 range on both sides. */
static inline uint16_t cobba_audio_adc_word(int16_t sample)
{
    return (uint16_t)(int16_t)(sample / 8);
}

static inline int16_t cobba_audio_dac_sample(uint16_t word)
{
    int32_t sample = word & 0x1fffu;
    if (sample & 0x1000)
        sample -= 0x2000;
    return (int16_t)(sample * 8);
}

/* NHM-5NX Fig23: EAR has a fixed 6 dB driver after its attenuator.
 * Host 0 dBFS is maximum EAR output (driver on, zero attenuation), so
 * its full-scale reference includes that same gain. This preserves every
 * DAC code without a host clipping stage; it is not an acoustic calibration. */
#define COBBA_AUDIO_EAR_DRIVER_DB 6
#define COBBA_AUDIO_EAR_HOST_FS_DB COBBA_AUDIO_EAR_DRIVER_DB
static inline int cobba_audio_ear_gain_db(uint16_t reg9)
{
    return COBBA_AUDIO_EAR_DRIVER_DB - 2 * (int)(reg9 & 15u);
}

/* EAR attenuator: sixteen 2 dB steps, 0..-30 dB (NME-3 Fig8).
 * Firmware Volume writes identify reg9[3:0], increasing with attenuation; see
 * for the encoding evidence/limits.
 * Normalized Q15 = round(32768 * 10^((gain_db - HOST_FS_DB)/20)).
 * The fixed driver and host reference cancel, leaving -2*code dB. */
static inline int16_t cobba_audio_ear_sample(int16_t sample, uint16_t reg9)
{
    static const uint16_t gain[16] = {
        32768, 26029, 20675, 16423, 13045, 10362, 8231, 6538,
        5193, 4125, 3277, 2603, 2068, 1642, 1305, 1036
    };
    int32_t product = (int32_t)sample * gain[reg9 & 15u];
    /* Symmetric nearest rounding; attenuation cannot overflow host S16. */
    return (int16_t)((product + (product < 0 ? -16384 : 16384)) / 32768);
}

#endif
