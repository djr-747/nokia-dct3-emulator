#include "gui_audio_timeline.h"

enum { ARM_HZ = 13000000, BUZZ_RATE = 48000, BUZZ_AMPLITUDE = 8000 };

void gui_audio_timeline_reset(GuiAudioTimeline *t, uint64_t cycle)
{
    atomic_store_explicit(&t->codec_write, 0, memory_order_relaxed);
    atomic_store_explicit(&t->codec_read, 0, memory_order_relaxed);
    atomic_store_explicit(&t->codec_done, cycle, memory_order_relaxed);
    atomic_store_explicit(&t->buzz_write, 0, memory_order_relaxed);
    atomic_store_explicit(&t->buzz_read, 0, memory_order_relaxed);
    atomic_store_explicit(&t->buzz_done, cycle, memory_order_relaxed);
    t->next_cycle = cycle;
    t->next_remainder = 0;
    t->rate = BUZZ_RATE;
    t->square_phase = 0;
    t->filter_first = 0;
    t->filter_second = 0;
    t->envelope = 0;
    t->divider = 0;
    t->ringing_divider = 0;
    t->enabled = 0;
    t->codec_seen = 0;
    t->external_buzzer = 0;
}

int gui_audio_timeline_codec(GuiAudioTimeline *t, GuiTimelineCodec sample)
{
    const uint64_t write = atomic_load_explicit(&t->codec_write, memory_order_relaxed);
    const uint64_t read = atomic_load_explicit(&t->codec_read, memory_order_acquire);
    if (write - read >= GUI_TIMELINE_CODEC_CAP || !sample.rate ||
        sample.rate > ARM_HZ)
        return 0;
    t->codec[write % GUI_TIMELINE_CODEC_CAP] = sample;
    atomic_store_explicit(&t->codec_write, write + 1, memory_order_release);
    return 1;
}

int gui_audio_timeline_buzz(GuiAudioTimeline *t, GuiTimelineBuzz change)
{
    const uint64_t write = atomic_load_explicit(&t->buzz_write, memory_order_relaxed);
    const uint64_t read = atomic_load_explicit(&t->buzz_read, memory_order_acquire);
    if (write - read >= GUI_TIMELINE_BUZZ_CAP)
        return 0;
    t->buzz[write % GUI_TIMELINE_BUZZ_CAP] = change;
    atomic_store_explicit(&t->buzz_write, write + 1, memory_order_release);
    return 1;
}

void gui_audio_timeline_commit_codec(GuiAudioTimeline *t, uint64_t cycle)
{
    atomic_store_explicit(&t->codec_done, cycle, memory_order_release);
}

void gui_audio_timeline_commit_buzz(GuiAudioTimeline *t, uint64_t cycle)
{
    atomic_store_explicit(&t->buzz_done, cycle, memory_order_release);
}

static int32_t buzzer_sample(GuiAudioTimeline *t)
{
    const unsigned on = t->enabled && t->divider;
    const unsigned slew = t->codec_seen ? 24 : 4;
    const int32_t lowpass = t->codec_seen ? 192 : 96;
    unsigned divider = t->divider;
    if (on) {
        t->ringing_divider = t->divider;
        t->envelope += slew;
        if (t->envelope > 256)
            t->envelope = 256;
    } else {
        t->envelope -= t->envelope < slew ? t->envelope : slew;
        /* At the original 48 kHz cadence, let the last pitch ring out. */
        divider = t->codec_seen || !t->envelope ? 0 : t->ringing_divider;
    }
    int32_t square = 0;
    if (divider) {
        t->square_phase += (uint32_t)(((uint64_t)(ARM_HZ / divider) << 16) / t->rate);
        square = t->square_phase & 0x8000u ? -BUZZ_AMPLITUDE : BUZZ_AMPLITUDE;
    }
    t->filter_first += (lowpass * (square - t->filter_first)) >> 8;
    t->filter_second += (lowpass * (t->filter_first - t->filter_second)) >> 8;
    return (t->filter_second * (int32_t)t->envelope) >> 8;
}

int gui_audio_timeline_sample(GuiAudioTimeline *t, int16_t *sample,
                              uint32_t *rate, int *codec_seen)
{
    const uint64_t codec_done = atomic_load_explicit(&t->codec_done, memory_order_acquire);
    const uint64_t buzz_done = atomic_load_explicit(&t->buzz_done, memory_order_acquire);
    const uint64_t done = codec_done < buzz_done ? codec_done : buzz_done;
    const uint64_t codec_write = atomic_load_explicit(&t->codec_write, memory_order_acquire);
    const uint64_t codec_read = atomic_load_explicit(&t->codec_read, memory_order_relaxed);
    uint64_t cycle = t->next_cycle;
    int32_t sum = 0;
    int use_codec = 0;
    GuiTimelineCodec codec;
    if (codec_read != codec_write) {
        codec = t->codec[codec_read % GUI_TIMELINE_CODEC_CAP];
        use_codec = codec.cycle <= cycle;
        if (use_codec)
            cycle = codec.cycle;
    }
    if (cycle >= done)
        return 0;
    if (use_codec) {
        t->codec_seen = 1;
        t->rate = codec.rate;
        t->next_remainder = 0;
        sum = codec.sample;
        atomic_store_explicit(&t->codec_read, codec_read + 1, memory_order_release);
    }

    const uint64_t buzz_write = atomic_load_explicit(&t->buzz_write, memory_order_acquire);
    uint64_t buzz_read = atomic_load_explicit(&t->buzz_read, memory_order_relaxed);
    while (buzz_read != buzz_write) {
        const GuiTimelineBuzz change = t->buzz[buzz_read % GUI_TIMELINE_BUZZ_CAP];
        if (change.cycle > cycle)
            break;
        t->enabled = change.enabled;
        t->divider = change.divider;
        ++buzz_read;
    }
    atomic_store_explicit(&t->buzz_read, buzz_read, memory_order_release);

    if (!t->external_buzzer)
        sum += buzzer_sample(t);
    if (sum > INT16_MAX)
        sum = INT16_MAX;
    if (sum < INT16_MIN)
        sum = INT16_MIN;
    *sample = (int16_t)sum;
    *rate = t->rate;
    *codec_seen = t->codec_seen;
    t->next_remainder += ARM_HZ % t->rate;
    t->next_cycle = cycle + ARM_HZ / t->rate;
    if (t->next_remainder >= t->rate) {
        ++t->next_cycle;
        t->next_remainder -= t->rate;
    }
    return 1;
}
