#ifndef DCT3_DSP_BOOT_POWER_LOG_H
#define DCT3_DSP_BOOT_POWER_LOG_H

#include <stdint.h>

/* Integer DSP log in Q16 of 1/64 dB. The normalized power retains six bits. */
static inline uint32_t dsp_boot_log_power_q16(uint64_t mantissa)
{
    /* floor(640 * log10(mantissa)), mantissa 1..63. Zero is the quiet bin.
     * Integer lookup keeps the result reproducible across host FP libraries. */
    static const uint16_t log_mantissa[] = {
           0,    0,  192,  305,  385,  447,  498,  540,
         577,  610,  640,  666,  690,  712,  733,  752,
         770,  787,  803,  818,  832,  846,  859,  871,
         883,  894,  905,  916,  926,  935,  945,  954,
         963,  971,  980,  988,  996, 1003, 1011, 1018,
        1025, 1032, 1038, 1045, 1051, 1058, 1064, 1070,
        1075, 1081, 1087, 1092, 1098, 1103, 1108, 1113,
        1118, 1123, 1128, 1133, 1138, 1142, 1147, 1151,
    };
    unsigned exponent = 0;
    while (mantissa >= 64u) {
        mantissa >>= 1;
        ++exponent;
    }
    return ((uint32_t)log_mantissa[mantissa] << 16) + (1541u * exponent << 13);
}

#endif
