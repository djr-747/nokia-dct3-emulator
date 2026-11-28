#ifndef DCT3_SECCODE_H
#define DCT3_SECCODE_H

#include <stdint.h>
struct DCT3Core;

// Synchronously call a Thumb firmware function fn(r0,r1,r2) on a BOOTED, idle core and
// return r0. Saves/restores caller registers (PC returns naturally via LR). Runs at
// most max_steps instructions; returns 0 if it never returns within the budget.
uint32_t seccode_call_sync(struct DCT3Core* c, uint32_t fn,
                           uint32_t r0, uint32_t r1, uint32_t r2, long max_steps);

#endif
