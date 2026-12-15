#ifndef DCT3_DSP54_DEVICE_INTERNAL_H
#define DCT3_DSP54_DEVICE_INTERNAL_H

#include "dsp54_device.h"
#include "chips/baseband/mad2_dsp.h"
#include "gsm/radio/radio_owner.h"

/* Owned by the native bridge. Only chip state crosses a save boundary. */
struct Dsp54 {
    Mad2Dsp chip;
    C54Stop stop;
    bool clocked, running;
    uint16_t (*read)(void *, uint16_t);
    void (*write)(void *, uint16_t, uint16_t, uint16_t);
    void *opaque;
    CobbaRfOwner tick_rf_owner;
    bool quiet_ring_sample_valid, quiet_full_sample_current;
    uint8_t image_id[20];
    uint16_t rom[];
};

static inline void dsp54_invalidate_ring(Dsp54 *d)
{
    d->quiet_ring_sample_valid = false;
    d->quiet_full_sample_current = false;
}

/* An idle-only clock grant needs a complete ring sample. A CPU polling
 * DARAM can also report quiet clocks, but cannot use this grant. */
static inline bool dsp54_idle_sample_current(const Dsp54 *d)
{
    return d->chip.cpu.idle && d->quiet_full_sample_current;
}

#endif
