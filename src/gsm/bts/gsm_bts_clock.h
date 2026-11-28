#ifndef GSM_BTS_CLOCK_H
#define GSM_BTS_CLOCK_H

/* BTS master air clock (refactor Phase 7.5). Pure protocol component:
 * stdint-only, no hardware/DSP/env/host-I/O/global dependencies.
 * The 13 MHz master cycle advances monotonically; the quarter-symbol is
 * cycle/12. advance() reports whether the quarter-symbol moved so service
 * dispatch (which lives with the RF runtime, not here) can skip repeat
 * work inside one 12-cycle interval. No consumers yet (field migration
 * follows); the unit test pins the kernel the RF path must preserve. */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct GsmBtsClock {
    uint64_t cycle;
    uint64_t qs;
} GsmBtsClock;

void gsm_bts_clock_init(GsmBtsClock *clock);

/* Pure derivation: quarter-symbols for a master cycle. */
uint64_t gsm_bts_clock_qs_for_cycle(uint64_t cycle);

/* Advance to cycle (ignored when older than the stored cycle).
 * Returns nonzero iff the quarter-symbol advanced. */
int gsm_bts_clock_advance(GsmBtsClock *clock, uint64_t cycle);

#ifdef __cplusplus
}
#endif

#endif /* GSM_BTS_CLOCK_H */
