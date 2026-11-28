// BTS master air clock kernel (refactor Phase 7.5, part 1: component).
//
// Pins monotonic advance, quarter-symbol granularity (12 master cycles),
// same-QS suppression, and the pure cycle/12 derivation the RF master
// service must preserve when it adopts this kernel (field migration next).

#include <assert.h>
#include <stdio.h>

#include "gsm/bts/gsm_bts_clock.h"

int main(void) {
    GsmBtsClock c;

    gsm_bts_clock_init(&c);
    assert(c.cycle == 0u && c.qs == 0u);
    assert(gsm_bts_clock_qs_for_cycle(0u) == 0u);
    assert(gsm_bts_clock_qs_for_cycle(11u) == 0u);
    assert(gsm_bts_clock_qs_for_cycle(12u) == 1u);
    assert(gsm_bts_clock_qs_for_cycle(5000u * 12u) == 5000u);

    /* First advance from zero always moves (cycle and qs). */
    assert(gsm_bts_clock_advance(&c, 12u) != 0);
    assert(c.cycle == 12u && c.qs == 1u);

    /* Same quarter-symbol: stored cycle updates, no advance reported. */
    assert(gsm_bts_clock_advance(&c, 13u) == 0);
    assert(c.cycle == 13u && c.qs == 1u);
    assert(gsm_bts_clock_advance(&c, 23u) == 0);
    assert(c.cycle == 23u && c.qs == 1u);
    assert(gsm_bts_clock_advance(&c, 24u) != 0);
    assert(c.cycle == 24u && c.qs == 2u);

    /* Older cycles are ignored entirely. */
    assert(gsm_bts_clock_advance(&c, 10u) == 0);
    assert(c.cycle == 24u && c.qs == 2u);

    /* NULL safety. */
    gsm_bts_clock_init(0);
    assert(gsm_bts_clock_advance(0, 100u) == 0);

    printf("gsm_bts_clock: OK\n");
    return 0;
}
