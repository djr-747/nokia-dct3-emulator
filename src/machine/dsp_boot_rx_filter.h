#ifndef DCT3_DSP_BOOT_RX_FILTER_H
#define DCT3_DSP_BOOT_RX_FILTER_H

#include <stdint.h>

/* Both profiles decimate the interleaved receive lanes by two. Head is
 * the index of the first word of the four just written to the ring. */
static inline int32_t dsp_boot_rx_filter(const int16_t history[16], unsigned head,
                                         unsigned lane)
{
    static const int16_t taps[8] = {
        903, 4515, 10966, 16384, 16384, 10966, 4515, 903,
    };
    int64_t sum = 32768;
    for (unsigned tap = 0; tap < 8; ++tap) {
        const unsigned sample = (head + 4 + 2 * tap + lane) & 15u;
        sum += taps[tap] * history[sample];
    }
    /* The MACR high word rounds halfway toward positive infinity. */
    return (sum - (sum < 0 ? 65535 : 0)) / 65536;
}

#endif
