#ifndef DCT3_COBBA_AUDIO_H
#define DCT3_COBBA_AUDIO_H

#include <stdint.h>

/* Janette COBBA audio control bits and board-specific PData drives. */
enum {
    COBBA_AUDIO_MBIAS = 1u << 0,
    COBBA_AUDIO_HF = 1u << 2,
    COBBA_AUDIO_EAR = 1u << 3,
    COBBA_AUDIO_AUX_2V1 = 1u << 5,
    COBBA_AUDIO_AUX_1V5 = 1u << 8,
    NHM5_AUXOUT_PULLDOWN = 1u << 2,
    NHM5_MIC2_BIAS = 1u << 3,
    GENIO_JANETTE_MIC2_BIAS = 1u << 1,
    GENIO_JANETTE_AUXOUT_PULLDOWN = 1u << 2,
    NSE5_HFU1_UNMUTE = 1u << 2,
    NSE8_PPH1_UNMUTE = 1u << 4,
};

static inline int cobba_audio_auxout_on(uint16_t control)
{
    return (control & (COBBA_AUDIO_AUX_2V1 | COBBA_AUDIO_AUX_1V5)) != 0;
}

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

/* The 8-bit serial mode uses G.711 A-law. The C54x consumes a
 * sign-extended byte on the buffered receive register. */
static inline uint16_t cobba_audio_alaw_word(int16_t sample)
{
    unsigned magnitude = sample < 0 ? (unsigned)(-1 - (int32_t)sample) : (unsigned)sample;
    unsigned segment = magnitude >= 256u;
    while (magnitude >= 512u) {
        magnitude >>= 1;
        ++segment;
    }
    uint16_t code = (uint16_t)(((segment << 4) | ((magnitude >> 4) & 15u)) ^
                              (sample < 0 ? 0x55u : 0xd5u));
    return code & 0x80u ? (uint16_t)(code | 0xff00u) : code;
}

static inline int16_t cobba_audio_alaw_sample(uint16_t word)
{
    const unsigned code = (word & 0xffu) ^ 0x55u;
    const unsigned segment = (code >> 4) & 7u;
    const int mantissa = (int)(code & 15u) << 4;
    const int magnitude = segment ? (mantissa + 0x108) << (segment - 1u) : mantissa + 8;
    return (int16_t)(code & 0x80u ? magnitude : -magnitude);
}

/* The ROM6 COBBA sequences for the 3310 and 6250 enable the analog
 * microphone on reg8 bit 0. Keypad audio can clock the serial RX
 * without enabling this input. */
static inline int cobba_audio_rom6_mic_enabled(uint16_t reg8)
{
    return (reg8 & 0x0001u) != 0;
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

/* ROM6's speech path writes inverted serial samples. Apply the image's
 * polarity at presentation, leaving the physical DAC word intact. */
static inline int16_t cobba_audio_present_sample(uint16_t word, uint16_t reg9,
                                                 int invert)
{
    int16_t sample = cobba_audio_dac_sample(word);
    if (invert)
        sample = sample == INT16_MIN ? INT16_MAX : (int16_t)-sample;
    return cobba_audio_ear_sample(sample, reg9);
}

#endif
