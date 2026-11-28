#include "gsm/bts/gsm_bts_clock.h"

void gsm_bts_clock_init(GsmBtsClock *clock) {
    if (!clock)
        return;
    clock->cycle = 0u;
    clock->qs = 0u;
}

uint64_t gsm_bts_clock_qs_for_cycle(uint64_t cycle) {
    return cycle / 12u;
}

int gsm_bts_clock_advance(GsmBtsClock *clock, uint64_t cycle) {
    uint64_t qs;
    if (!clock)
        return 0;
    if (cycle < clock->cycle)
        return 0;
    clock->cycle = cycle;
    qs = gsm_bts_clock_qs_for_cycle(cycle);
    if (qs == clock->qs)
        return 0;
    clock->qs = qs;
    return 1;
}
