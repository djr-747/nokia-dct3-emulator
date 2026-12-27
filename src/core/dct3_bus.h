/* Fitted MAD2 bus intervals, in nominal 13 MHz periods. Each row is
 * valid only at the complete observed BusC value. The halfword costs
 * also describe the two beats of a word on the external bus. */
#ifndef DCT3_BUS_TIMING_H
#define DCT3_BUS_TIMING_H
#include <stdint.h>

typedef struct Dct3BusTiming {
    uint32_t control;
    uint32_t reset_control; /* observed before the station exchange */
    uint8_t sram8, sram16;
    uint8_t hpi16, nor16;
    uint8_t io8;         /* successive bytes on the peripheral bus */
    uint8_t nor_fetch16; /* zero when no matching code loop was measured */
    uint8_t gensio25;    /* serial period at CFG=25h, zero if uncalibrated */
} Dct3BusTiming;

#define DCT3_BUSC 0x40000u

static inline int dct3_bus_matches(const Dct3BusTiming *timing,
                                   const uint8_t *ram, uint32_t mask)
{
    if (!timing || !ram || mask < DCT3_BUSC + 3u) return 0;
    const uint8_t *p = ram + DCT3_BUSC;
    return timing->control == ((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 |
                               (uint32_t)p[2] << 8 | p[3]);
}

#endif
