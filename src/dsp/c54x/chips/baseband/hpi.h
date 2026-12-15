#ifndef DCT3_MAD2_DSP_HPI_H
#define DCT3_MAD2_DSP_HPI_H

#include <stdbool.h>
#include <stdint.h>

/* The host has priority. A store at boundary B contends with a DSP
 * access at B-1 or B. Group all stores at B and retain just that decision
 * across the next CPU grant. Monotonic time makes a touch history unnecessary. */
typedef struct {
    uint64_t last_plus_one, boundary;
    uint32_t stores, waits;
    bool collision;
} Mad2Hpi;

static inline void mad2_hpi_dsp_access(Mad2Hpi *hpi, uint64_t now)
{
    hpi->last_plus_one = now + 1;
    if (hpi->stores && hpi->boundary == now)
        hpi->collision = true;
}

static inline void mad2_hpi_resolve(Mad2Hpi *hpi, uint64_t now)
{
    if (hpi->stores && hpi->boundary < now) {
        if (hpi->collision)
            hpi->waits += hpi->stores;
        hpi->stores = 0;
    }
}

static inline void mad2_hpi_host_access(Mad2Hpi *hpi, uint64_t now)
{
    mad2_hpi_resolve(hpi, now);
    if (!hpi->stores) {
        hpi->boundary = now;
        hpi->collision = hpi->last_plus_one && hpi->last_plus_one - now <= 1;
    }
    ++hpi->stores;
}

static inline unsigned mad2_hpi_take(Mad2Hpi *hpi, unsigned budget)
{
    unsigned taken = hpi->waits < budget ? hpi->waits : budget;
    hpi->waits -= taken;
    return taken;
}

#endif
