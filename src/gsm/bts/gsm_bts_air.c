#include "gsm/bts/gsm_bts_air.h"

void gsm_air_event_init(GsmAirEvent *ev, GsmAirDirection direction,
                        GsmAirChannel channel, uint32_t fn, uint8_t tn,
                        uint32_t epoch) {
    if (!ev)
        return;
    ev->direction = direction;
    ev->channel = channel;
    ev->fn = fn;
    ev->tn = tn;
    ev->epoch = epoch;
}

int gsm_air_event_current(const GsmBtsState *st, const GsmAirEvent *ev) {
    if (!st || !ev)
        return 0;
    return gsm_bts_event_current(st, ev->epoch);
}
