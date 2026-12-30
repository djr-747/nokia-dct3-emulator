#ifndef GSM_L1_SOFTBIT_H
#define GSM_L1_SOFTBIT_H

#include <stdint.h>

/* Positive samples favour zero and negative samples favour one. An
 * erasure contributes no cost. Promote before negating INT8_MIN. */
static inline unsigned gsm_softbit_cost(int8_t sample, unsigned expected)
{
    int value = sample;
    if (expected == 0u)
        return value < 0 ? (unsigned)-value : 0u;
    return value > 0 ? (unsigned)value : 0u;
}

#endif
