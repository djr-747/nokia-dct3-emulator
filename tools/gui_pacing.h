#ifndef DCT3_GUI_PACING_H
#define DCT3_GUI_PACING_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint64_t guest;
    uint32_t wall;
    int64_t balance;
    bool started;
} GuiPacer;

/* Signed balance in 13 MHz RTC ticks. Charge the previous sleep at the
 * next presentation, including any oversleep. A slow sequence of frames
 * can catch up, but a host pause must not start a burst of playback. */
static inline uint32_t gui_pacer_delay(GuiPacer *p, uint64_t guest, uint32_t wall)
{
    const int64_t ticks_ms = 13000;
    uint32_t elapsed = wall - p->wall;
    if (!p->started || guest < p->guest || elapsed > 500u) {
        *p = (GuiPacer){ .guest = guest, .wall = wall, .started = true };
        return 0;
    }
    uint64_t delta = guest - p->guest;
    p->guest = guest;
    p->wall = wall;
    /* Bound catch-up to one second after sustained overload. Large clock
     * jumps also need a bounded sleep, even on a replay discontinuity. */
    const int64_t limit = 1000 * ticks_ms;
    p->balance += (int64_t)(delta > (uint64_t)limit ? (uint64_t)limit : delta) -
                  elapsed * ticks_ms;
    if (p->balance < -limit) p->balance = -limit;
    if (p->balance > limit) p->balance = limit;
    if (p->balance <= ticks_ms) return 0;
    if (p->balance >= 250 * ticks_ms) return 250;
    return (uint32_t)(p->balance / ticks_ms);
}

#endif
