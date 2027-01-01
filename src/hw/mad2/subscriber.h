/* Transient view of the SIM used by paging, the local cell and message
 * observers. Both readers retain their own media and protocol state. */
#ifndef HW_MAD2_SUBSCRIBER_H
#define HW_MAD2_SUBSCRIBER_H

#include "hw/mbus/mbus.h"
#include "hw/sim/sim.h"

typedef struct {
    const SimCard *card;
    const char *imsi;
    uint8_t mnc_digits;
} SimSubscription;

static inline SimSubscription sim_subscription(const SimState *radio, const MbusState *bus)
{
#ifdef DCT3_NME3
    const Rte2hjReader *r = &bus->handset.reader;
    if (r->present && r->selected)
        return (SimSubscription){&r->card, r->imsi, r->mnc_digits};
#else
    (void)bus;
#endif
    return (SimSubscription){&radio->card, radio->imsi, radio->mnc_digits};
}
#endif
