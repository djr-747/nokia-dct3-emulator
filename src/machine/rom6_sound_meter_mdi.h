#ifndef DCT3_ROM6_SOUND_METER_MDI_H
#define DCT3_ROM6_SOUND_METER_MDI_H

#include <stdbool.h>

#include "dsp/mdi/mdi.h"
#include "machine/dsp_boot_mdi.h"

/* The 6250 consumes a meter stop independently of the later codec restore. */
static inline bool dsp_rom6_sound_meter_consume_stop(bool active, uint16_t *shared)
{
    const uint16_t head = shared[BOOT_MDI_SEND_HEAD];
    const uint16_t tail = shared[BOOT_MDI_SEND_TAIL];
    if (!active || head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < 2u ||
        shared[head] != mdi_frame_word(0x53, 2))
        return false;

    const unsigned payload = (head + 1u) % BOOT_MDI_SEND_TAIL;
    if (shared[payload] != 0x0209u)
        return false;

    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((payload + 1u) % BOOT_MDI_SEND_TAIL);
    return true;
}

#endif
