#ifndef DCT3_GUI_AUDIO_METER_H
#define DCT3_GUI_AUDIO_METER_H

#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>

/* Host-only callback -> presentation peak hold. One producer per meter;
 * the GUI takes the peak once per rendered interval. No machine state. */
typedef struct GuiAudioMeter {
    _Atomic unsigned peak;
} GuiAudioMeter;

static inline void gui_audio_meter_push(GuiAudioMeter *meter,
                                        const int16_t *samples, size_t count)
{
    unsigned peak = 0u;
    for (size_t i = 0u; i < count; ++i) {
        int value = samples[i];
        unsigned magnitude = (unsigned)(value < 0 ? -value : value);
        if (magnitude > peak) peak = magnitude;
    }
    unsigned old = atomic_load_explicit(&meter->peak, memory_order_relaxed);
    while (old < peak && !atomic_compare_exchange_weak_explicit(
               &meter->peak, &old, peak, memory_order_relaxed, memory_order_relaxed)) {}
}

static inline unsigned gui_audio_meter_take(GuiAudioMeter *meter)
{
    return atomic_exchange_explicit(&meter->peak, 0u, memory_order_relaxed);
}

#endif
