/* MCU cycle domain shared by the handset and standalone boot bus. */
#ifndef HW_MAD2_CLOCKS_H
#define HW_MAD2_CLOCKS_H

#include <stdint.h>
#include "gsm/radio/clocks.h"

#define DCT3_ARM_HZ GSM_MCU_HZ
#define MAD2_ACTIVITY_PERIOD (DCT3_ARM_HZ / 100u)
#define MAD2_PULSE (32ull * GSM_QS_PER_MCU_CYCLE)
#define MAD2_SLEEP_STEP (32u * MAD2_PULSE)
#define MAD2_SLEEP_PERIOD (32768u * MAD2_SLEEP_STEP)

/* The device owns its absolute cycle. A new earlier edge must wake the
 * scheduler. A cancelled or deferred edge can leave an early wake, where
 * the scheduler checks the current device state before delivering it.
 * A zero cache forces a scan at the next instruction boundary. */
typedef struct {
    uint64_t next;
} PeripheralClock;

/* A transport can request service at cycle zero. Optional device
 * compares instead use zero to mean that the timer is stopped. */
static inline void peripheral_limit(PeripheralClock *clock, uint64_t boundary)
{
    if (boundary < clock->next)
        clock->next = boundary;
}

static inline void peripheral_schedule(PeripheralClock *clock, uint64_t cycle)
{
    if (cycle)
        peripheral_limit(clock, cycle);
}

#endif
