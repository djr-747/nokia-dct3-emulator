#ifndef DCT3_CORE_CLOCK_H
#define DCT3_CORE_CLOCK_H

#include <stdint.h>

/* ARMRun keeps a signed clock. At an event boundary the core subtracts
 * one slice, retaining any cycles by which the instruction ran past it. */
#define DCT3_EVENT_SLICE INT32_C(0x20000000)

/* Consecutive samples of the same clock can straddle one rebase. */
static inline uint32_t dct3_elapsed_cycles(uint32_t before, uint32_t after)
{
    uint32_t delta = after - before;
    if (after < before)
        delta += DCT3_EVENT_SLICE;
    return delta;
}

#endif
