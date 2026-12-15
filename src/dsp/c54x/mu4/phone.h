#pragma once

#include "board.h"
#include "codec.h"

#include <stdatomic.h>
#include <stdint.h>

/* J301 XEARP reaches both poles of U602 through C614 (1 uF)
 * and R603 (1.8 kOhm). The handset writes 8 kHz samples, while
 * U101 clocks the selected analog input at the AIC23 frame rate.
 * One producer and one consumer. A 64 ms FIFO covers a full 24 ms
 * worker grant and the sample on either side of the boundary. */
enum { MU4_XEAR_FRAMES = 512 };

typedef struct {
    uint64_t rtc;
    int16_t sample;
} Mu4XearFrame;

typedef struct {
    Mu4XearFrame frames[MU4_XEAR_FRAMES];
    _Atomic unsigned head, tail;
    Mu4XearFrame last;
    int16_t previous;
    uint32_t interval;
    double dc;
} Mu4Xear;

static inline void mu4_xear_init(Mu4Xear *wire, uint32_t rtc_hz)
{
    atomic_init(&wire->head, 0);
    atomic_init(&wire->tail, 0);
    wire->interval = rtc_hz >= 8000 ? rtc_hz / 8000u : 1u;
}

static inline void mu4_xear_write(Mu4Xear *wire, uint64_t rtc, int16_t sample)
{
    const unsigned head = atomic_load_explicit(&wire->head, memory_order_relaxed);
    const unsigned tail = atomic_load_explicit(&wire->tail, memory_order_acquire);
    if (head - tail == MU4_XEAR_FRAMES)
        return;
    wire->frames[head % MU4_XEAR_FRAMES] = (Mu4XearFrame){rtc, sample};
    atomic_store_explicit(&wire->head, head + 1u, memory_order_release);
}

static inline int16_t mu4_xear_read(Mu4Xear *wire, uint64_t rtc)
{
    const unsigned head = atomic_load_explicit(&wire->head, memory_order_acquire);
    const unsigned start = atomic_load_explicit(&wire->tail, memory_order_relaxed);
    unsigned tail = start;
    while (tail != head) {
        const Mu4XearFrame next = wire->frames[tail % MU4_XEAR_FRAMES];
        if (next.rtc >= rtc)
            break;
        wire->previous = next.rtc - wire->last.rtc <= 2u * wire->interval
            ? wire->last.sample : 0;
        wire->last = next;
        ++tail;
    }
    if (tail != start)
        atomic_store_explicit(&wire->tail, tail, memory_order_release);

    /* Interpolate the last complete interval. No future handset sample
     * is required, even when both devices reach the same RTC edge. */
    const uint64_t age = rtc - wire->last.rtc;
    if (age >= 2u * wire->interval) {
        wire->dc = 0;
        return 0;
    }
    double input = wire->last.sample;
    if (age < wire->interval)
        input = wire->previous + (input - wire->previous) * age / wire->interval;
    /* First-order AC coupling. Ignore loading by U602 and U601. */
    wire->dc += (input - wire->dc) / (1.0 + 0.0018 * MU4_AUDIO_SAMPLE_HZ);
    return mu4_codec_clip(input - wire->dc);
}
