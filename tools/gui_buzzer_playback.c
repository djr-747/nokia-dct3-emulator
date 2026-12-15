#include "gui_buzzer_playback.h"
#include <limits.h>

void gui_buzzer_playback_reset(GuiBuzzerPlayback *p, uint64_t cycle)
{
    atomic_store_explicit(&p->write, 0, memory_order_relaxed);
    atomic_store_explicit(&p->read, 0, memory_order_relaxed);
    atomic_store_explicit(&p->completed, cycle, memory_order_relaxed);
    atomic_store_explicit(&p->overflow, 0, memory_order_relaxed);
    atomic_store_explicit(&p->muted, 0, memory_order_relaxed);
    p->producer_cycle = p->cursor = cycle;
    p->remainder = p->divider = p->enabled = 0;
    buzzer_voice_reset(&p->voice);
}

int gui_buzzer_playback_push(GuiBuzzerPlayback *p, BuzzerControl control)
{
    uint64_t write = atomic_load_explicit(&p->write, memory_order_relaxed);
    uint64_t read = atomic_load_explicit(&p->read, memory_order_acquire);
    if (control.cycle < p->producer_cycle || write-read >= GUI_BUZZER_CONTROL_CAP) {
        atomic_store_explicit(&p->overflow, 1, memory_order_release);
        return 0;
    }
    p->controls[write % GUI_BUZZER_CONTROL_CAP] = control;
    p->producer_cycle = control.cycle;
    atomic_store_explicit(&p->write, write+1, memory_order_release);
    return 1;
}

void gui_buzzer_playback_commit(GuiBuzzerPlayback *p, uint64_t cycle, int muted)
{
    atomic_store_explicit(&p->muted, muted != 0, memory_order_release);
    atomic_store_explicit(&p->completed, cycle, memory_order_release);
}

int gui_buzzer_playback_overflow(const GuiBuzzerPlayback *p)
{
    return atomic_load_explicit(&p->overflow, memory_order_acquire) != 0;
}

void gui_buzzer_playback_align(GuiBuzzerPlayback *p, uint64_t cycle)
{
    if (!cycle || atomic_load_explicit(&p->muted, memory_order_acquire))
        return;
    const uint64_t done = atomic_load_explicit(&p->completed, memory_order_acquire);
    /* Only place the next block. Never replay a consumed control or
     * restart the exciter when the stereo resampler changes its rate. */
    p->cursor = cycle < done ? cycle : done;
    p->remainder = 0;
}

static void advance_silent(GuiBuzzerPlayback *p, uint64_t done, unsigned count)
{
    if (p->cursor >= done || !count) return;
    const uint64_t rate = BUZZER_OUTPUT_HZ, clock = 13000000u;
    uint64_t steps = count;
    uint64_t phase = p->remainder + steps * (clock % rate);
    uint64_t distance = done - p->cursor;
    uint64_t advance = steps * (clock / rate) + phase / rate;
    if (advance >= distance) {
        /* Only steps up to the completed frontier update the remainder in
         * the scalar loop. Here distance <= one bounded callback's advance. */
        steps = (distance * rate - p->remainder + clock - 1u) / clock;
        phase = p->remainder + steps * (clock % rate);
        p->cursor = done;
    } else {
        p->cursor += advance;
    }
    p->remainder = (unsigned)(phase % rate);
}

unsigned gui_buzzer_playback_mix(GuiBuzzerPlayback *p, int16_t *out, unsigned count)
{
    if (!out || gui_buzzer_playback_overflow(p) ||
        atomic_load_explicit(&p->muted, memory_order_acquire))
        return 0;
    uint64_t done = atomic_load_explicit(&p->completed, memory_order_acquire);
    uint64_t read = atomic_load_explicit(&p->read, memory_order_relaxed);
    uint64_t write = atomic_load_explicit(&p->write, memory_order_acquire);
    if (read == write && (!p->enabled || p->divider < 542u) &&
        !p->voice.envelope && !p->voice.tail) {
        advance_silent(p, done, count);
        return 0;
    }
    unsigned peak = 0;
    for (unsigned i = 0; i < count; ++i) {
        while (read != write) {
            BuzzerControl control = p->controls[read % GUI_BUZZER_CONTROL_CAP];
            if (control.cycle > p->cursor || control.cycle >= done)
                break;
            p->divider = control.divider;
            p->enabled = control.enabled;
            ++read;
        }
        int32_t tone = buzzer_voice_sample(&p->voice, p->divider, p->enabled);
        unsigned level = (unsigned)(tone < 0 ? -tone : tone);
        if (level > peak) peak = level;
        int32_t sum = out[i] + tone;
        if (sum > INT16_MAX) sum = INT16_MAX;
        if (sum < INT16_MIN) sum = INT16_MIN;
        out[i] = (int16_t)sum;
        /* Holding the parameter at a completed-time frontier stretches a
         * slow-emulator note without interrupting or retuning the oscillator.
         * Explicit GUI pause is separate and mutes above. */
        if (p->cursor < done) {
            p->remainder += 13000000u % BUZZER_OUTPUT_HZ;
            uint64_t next = p->cursor + 13000000u / BUZZER_OUTPUT_HZ;
            if (p->remainder >= BUZZER_OUTPUT_HZ) {
                ++next;
                p->remainder -= BUZZER_OUTPUT_HZ;
            }
            p->cursor = next < done ? next : done;
        }
    }
    atomic_store_explicit(&p->read, read, memory_order_release);
    return peak;
}
