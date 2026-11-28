/* Fixed-rate RF pickup presentation queue.
 * This is a host presentation boundary only: no emulator state or clock is
 * read here, and a full/empty queue never blocks its producer or consumer. */
#include "host/rf_sideband_queue.h"

#include <limits.h>
#include <stdatomic.h>

#define QUEUE_MASK (RF_SIDEBAND_QUEUE_SIZE - 1u)

static int16_t g_queue[RF_SIDEBAND_QUEUE_SIZE];
static _Atomic unsigned g_head;
static _Atomic unsigned g_tail;

int rf_sideband_queue_push(int16_t sample)
{
    unsigned head = atomic_load_explicit(&g_head, memory_order_relaxed);
    unsigned tail = atomic_load_explicit(&g_tail, memory_order_acquire);
    if ((unsigned)(head - tail) >= RF_SIDEBAND_QUEUE_SIZE - 1u)
        return 0;
    g_queue[head & QUEUE_MASK] = sample;
    atomic_store_explicit(&g_head, head + 1u, memory_order_release);
    return 1;
}

int rf_sideband_queue_pop(int16_t *sample)
{
    unsigned tail;
    unsigned head;
    if (!sample)
        return 0;
    tail = atomic_load_explicit(&g_tail, memory_order_relaxed);
    head = atomic_load_explicit(&g_head, memory_order_acquire);
    if (tail == head)
        return 0;
    *sample = g_queue[tail & QUEUE_MASK];
    atomic_store_explicit(&g_tail, tail + 1u, memory_order_release);
    return 1;
}

void rf_sideband_queue_reset(void)
{
    unsigned head = atomic_load_explicit(&g_head, memory_order_acquire);
    /* Called at a host source epoch boundary while the GUI audio callback is
     * locked; publishing tail is therefore sufficient and preserves any
     * producer samples emitted after the reset point. */
    atomic_store_explicit(&g_tail, head, memory_order_release);
}

void rf_sideband_queue_mix(int16_t *out, unsigned count)
{
    if (!out)
        return;
    for (unsigned i = 0u; i < count; ++i) {
        int16_t side;
        int32_t mixed;
        if (!rf_sideband_queue_pop(&side))
            continue;
        mixed = (int32_t)out[i] + side;
        if (mixed > INT16_MAX)
            mixed = INT16_MAX;
        else if (mixed < INT16_MIN)
            mixed = INT16_MIN;
        out[i] = (int16_t)mixed;
    }
}
