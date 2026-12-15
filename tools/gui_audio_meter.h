#ifndef DCT3_GUI_AUDIO_METER_H
#define DCT3_GUI_AUDIO_METER_H

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* One producer publishes samples. Only presentation owns the held level. */
typedef struct GuiAudioMeter {
    _Atomic unsigned peak;
    unsigned held_peak;
    uint32_t held_at_ms;
} GuiAudioMeter;

static inline unsigned gui_audio_meter_peak(const int16_t *samples, size_t count)
{
    unsigned peak = 0u;
    for (size_t i = 0u; i < count; ++i) {
        int value = samples[i];
        unsigned magnitude = (unsigned)(value < 0 ? -value : value);
        if (magnitude > peak) peak = magnitude;
    }
    return peak;
}

/* Publish each source independently, applying the host gain once to the
 * peak. No input buffers or presentation samples are modified here. */
static inline void gui_audio_meter_publish(GuiAudioMeter *meter, unsigned peak, double gain)
{
    double level = peak * gain;
    peak = level >= 32768.0 ? 32768u : (unsigned)(level + 0.5);
    unsigned old = atomic_load_explicit(&meter->peak, memory_order_relaxed);
    while (old < peak && !atomic_compare_exchange_weak_explicit(
               &meter->peak, &old, peak, memory_order_relaxed, memory_order_relaxed)) {}
}

static inline void gui_audio_meter_push(GuiAudioMeter *meter,
                                        const int16_t *samples, size_t count)
{
    gui_audio_meter_publish(meter, gui_audio_meter_peak(samples, count), 1.0);
}

static inline unsigned gui_audio_meter_take(GuiAudioMeter *meter)
{
    return atomic_exchange_explicit(&meter->peak, 0u, memory_order_relaxed);
}

static inline unsigned gui_audio_meter_level(GuiAudioMeter *meter, uint32_t now_ms,
                                            bool active)
{
    enum { HOLD_MS = 96, RELEASE_MS = 240 };
    const unsigned peak = gui_audio_meter_take(meter);
    if (!active) {
        meter->held_peak = 0;
        return 0;
    }
    const uint32_t age = now_ms - meter->held_at_ms;
    unsigned level = meter->held_peak;
    if (age >= HOLD_MS + RELEASE_MS)
        level = 0;
    else if (age > HOLD_MS)
        level = level * (HOLD_MS + RELEASE_MS - age) / RELEASE_MS;
    if (peak > level) {
        meter->held_peak = peak;
        meter->held_at_ms = now_ms;
        return peak;
    }
    return level;
}

#endif
