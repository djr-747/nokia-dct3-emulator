#include "gui_audio_playback.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

enum { WINDOW = GUI_PLAYBACK_WINDOW, HOP = GUI_PLAYBACK_HOP,
       SEARCH = GUI_PLAYBACK_SEARCH, MINIMUM = WINDOW + SEARCH,
       FIFO_MASK = GUI_PLAYBACK_FIFO - 1 };

_Static_assert((GUI_PLAYBACK_RESAMPLE_HISTORY & (GUI_PLAYBACK_RESAMPLE_HISTORY-1)) == 0,
               "Resampler history must be a power of two");
_Static_assert(GUI_PLAYBACK_RESAMPLE_HISTORY >= GUI_PLAYBACK_RESAMPLE_TAPS,
               "Resampler history must retain the complete kernel");
_Static_assert((GUI_STEREO_CAPACITY & (GUI_STEREO_CAPACITY - 1)) == 0,
               "Stereo cursor wrap requires a power-of-two capacity");

static uint32_t larger(uint32_t a, uint32_t b) { return a > b ? a : b; }
static uint32_t smaller(uint32_t a, uint32_t b) { return a < b ? a : b; }

void gui_stereo_queue_push(GuiStereoQueue *q, uint64_t cycle, int16_t left, int16_t right)
{
    const uint32_t head = atomic_load_explicit(&q->head, memory_order_relaxed);
    const uint32_t tail = atomic_load_explicit(&q->tail, memory_order_acquire);
    if (head - tail == GUI_STEREO_CAPACITY)
        return;
    int16_t *frame = q->ring[head % GUI_STEREO_CAPACITY];
    q->cycle[head % GUI_STEREO_CAPACITY] = cycle;
    frame[0] = left;
    frame[1] = right;
    atomic_store_explicit(&q->head, head + 1u, memory_order_release);
}

static int stereo_ready(const GuiStereoPlayback *p, uint32_t available, uint32_t rate)
{
    return p->primed || available >= rate * 80u / 1000u;
}

uint64_t gui_stereo_queue_cycle(const GuiStereoQueue *q, uint32_t input_rate)
{
    const uint32_t head = atomic_load_explicit(&q->head, memory_order_acquire);
    const uint32_t tail = atomic_load_explicit(&q->tail, memory_order_relaxed);
    if (head - tail < 2u || !stereo_ready(&q->playback, head - tail, input_rate))
        return 0;
    return q->cycle[tail % GUI_STEREO_CAPACITY];
}

void gui_stereo_queue_mix(GuiStereoQueue *q, uint32_t input_rate, uint32_t device_rate,
                          int16_t *out, uint32_t frames)
{
    const uint32_t head = atomic_load_explicit(&q->head, memory_order_acquire);
    uint32_t tail = atomic_load_explicit(&q->tail, memory_order_relaxed);
    tail = gui_audio_stereo_mix(&q->playback, q->ring, head, tail,
                                input_rate, device_rate, out, frames);
    atomic_store_explicit(&q->tail, tail, memory_order_release);
}

void gui_stereo_queue_discard(GuiStereoQueue *q)
{
    const uint32_t head = atomic_load_explicit(&q->head, memory_order_acquire);
    q->playback = (GuiStereoPlayback){0};
    atomic_store_explicit(&q->tail, head, memory_order_release);
}

uint32_t gui_audio_stereo_mix(GuiStereoPlayback *p, const int16_t ring[][2],
                              uint32_t head, uint32_t tail, uint32_t input_rate,
                              uint32_t device_rate, int16_t *out, uint32_t frames)
{
    p->peak[0] = p->peak[1] = 0;
    const uint32_t available = head - tail;
    if (!input_rate || !device_rate || !stereo_ready(p, available, input_rate))
        return tail;
    p->primed = 1;

    /* Keep the short-play reserve for the first 30 seconds. For long
     * songs add one millisecond per second up to 290 ms. This covers
     * a 250 ms producer delay plus callback and source block jitter.
     * Count consumed source frames so pausing cannot build up credit. */
    enum { SHORT_MS = 180, LONG_MS = 290, SHORT_SECONDS = 30 };
    const uint32_t ramp_start = input_rate * SHORT_SECONDS;
    const uint32_t ramp_end = ramp_start + input_rate * (LONG_MS - SHORT_MS);
    const uint32_t extra = p->played > ramp_start ? (p->played - ramp_start) / 1000u : 0u;
    const uint32_t target = input_rate * SHORT_MS / 1000u + extra;
    const uint32_t before = tail;

    /* The wall-clock pacer and SDL device are independent. Average fill
     * over several callbacks to ignore grant jitter. Correct a persistent
     * difference over roughly one second, bounded to 1/64 of nominal.
     * Only the host resampler changes rate. */
    const int32_t error = (int32_t)available - (int32_t)target;
    p->fill_error += (error - p->fill_error) / 8;
    const int32_t limit = (int32_t)(input_rate / 64u);
    int32_t correction = p->fill_error;
    if (correction < -limit) correction = -limit;
    if (correction > limit) correction = limit;
    const uint32_t step = (uint32_t)((int32_t)input_rate + correction);

    for (uint32_t i = 0; i < frames; ++i) {
        if (head - tail < 2u) {
            /* Only re-prime after a whole callback without input. A short
             * block at a key edge can resume at the very next callback. */
            p->phase = 0;
            if (!i)
                *p = (GuiStereoPlayback){0};
            return head;
        }
        const int16_t *a = ring[tail % GUI_STEREO_CAPACITY];
        const int16_t *b = ring[(tail + 1u) % GUI_STEREO_CAPACITY];
        for (unsigned ch = 0; ch < 2; ++ch) {
            int delta = b[ch] - a[ch];
            int jack = a[ch] + (int)((int64_t)delta * p->phase / device_rate);
            unsigned level = (unsigned)abs(jack);
            if (level > p->peak[ch]) p->peak[ch] = level;
            int sample = out[2u * i + ch] + jack;
            if (sample < INT16_MIN) sample = INT16_MIN;
            if (sample > INT16_MAX) sample = INT16_MAX;
            out[2u * i + ch] = (int16_t)sample;
        }
        p->phase += step;
        while (p->phase >= device_rate && tail != head) {
            p->phase -= device_rate;
            ++tail;
        }
    }
    p->played = smaller(p->played + (tail - before), ramp_end);
    return tail;
}

double gui_audio_playback_gain_parse(const char *decibels)
{
    char *end;
    if (!decibels || !*decibels) return 1.0;
    double db = strtod(decibels, &end);
    if (end == decibels || *end || !isfinite(db) || db < -60 || db > 24)
        return 1.0;
    return pow(10.0, db/20.0);
}

void gui_audio_playback_gain(int16_t *samples, uint32_t count, double factor)
{
    if (factor == 1.0) return;
    for (uint32_t i = 0; i < count; ++i) {
        double value = samples[i]*factor;
        if (value >= 32767) samples[i] = 32767;
        else if (value <= -32768) samples[i] = -32768;
        else samples[i] = (int16_t)(value+(value < 0 ? -.5 : .5));
    }
}

/* Reconstruct codec PCM before presenting it at the host clock. Linear
 * interpolation alone rolls off the speech band and leaves images above
 * the codec Nyquist frequency. A causal fractional-delay low-pass keeps
 * this host-only operation separate from WSOLA and the physical DSP.
 * At 8kHz the 34-sample delay is 4.25ms. Adjacent phase kernels are blended
 * so the phase table does not quantize the output clock. */
static double bessel_i0(double x)
{
    double term = 1, sum = 1;
    for (unsigned k = 1; k < 32; ++k) {
        term *= x*x/(4.0*k*k);
        sum += term;
        if (term < sum*1e-16) break;
    }
    return sum;
}

static void prepare_resampler(GuiAudioPlayback *p)
{
    enum { TAPS = GUI_PLAYBACK_RESAMPLE_TAPS, PHASES = GUI_PLAYBACK_RESAMPLE_PHASES };
    const double pi = 3.14159265358979323846, beta = 7.85726;
    const double half = (TAPS-1)*.5, denominator = bessel_i0(beta);
    double window[TAPS];
    for (unsigned k = 0; k < TAPS; ++k) {
        double x = (k-half)/half;
        window[k] = bessel_i0(beta*sqrt(fmax(0,1-x*x)))/denominator;
    }
    for (unsigned phase = 0; phase <= PHASES; ++phase) {
        double sum = 0;
        for (unsigned k = 0; k < TAPS; ++k) {
            double x = k+(double)phase/PHASES-half;
            double value = (x == 0 ? 1 : sin(pi*x)/(pi*x))*window[k];
            p->resample_kernel[phase][k] = (float)value;
            sum += value;
        }
        for (unsigned k = 0; k < TAPS; ++k)
            p->resample_kernel[phase][k] /= (float)sum;
    }
    p->resample_ready = 1;
}

static int16_t reconstructed_sample(GuiAudioPlayback *p, int16_t current)
{
    double position = p->phase*GUI_PLAYBACK_RESAMPLE_PHASES;
    unsigned phase = (unsigned)position;
    if (phase >= GUI_PLAYBACK_RESAMPLE_PHASES)
        phase = GUI_PLAYBACK_RESAMPLE_PHASES-1;
    float fraction = (float)(position-phase), value = 0;
    for (unsigned k = 0; k < GUI_PLAYBACK_RESAMPLE_TAPS; ++k) {
        float a = p->resample_kernel[phase][k];
        float coefficient = a+(p->resample_kernel[phase+1][k]-a)*fraction;
        int16_t sample = k ? p->resample_history[
            (p->resample_head-k)&(GUI_PLAYBACK_RESAMPLE_HISTORY-1)] : current;
        value += sample*coefficient;
    }
    if (value > 32767) value = 32767;
    if (value < -32768) value = -32768;
    return (int16_t)value;
}

void gui_audio_playback_reset(GuiAudioPlayback *p, uint32_t anchor)
{
    memset(p, 0, sizeof *p);
    p->analysis = p->retained = p->last_head = anchor;
    p->producer_ratio = 1.0;
}

static void restart_rate(GuiAudioPlayback *p)
{
    p->observed = 0;
    p->rate_samples = p->rate_produced = p->previous_count = 0;
    p->peak_delta = p->previous_peak = 0;
    p->producer_ratio = 1.0;
    p->rate_window = larger(1u, (uint32_t)(p->device_rate / 4.0));
    p->target = p->base_target;
}

static void configure(GuiAudioPlayback *p, uint32_t capacity,
                       double input_rate, double device_rate)
{
    if (p->input_rate == input_rate && p->device_rate == device_rate)
        return;
    p->input_rate = input_rate;
    p->device_rate = device_rate;
    p->base_target = (uint32_t)(input_rate * GUI_PLAYBACK_BASE_MS / 1000.0 + .999999);
    p->base_target = smaller(capacity - 1u, larger(MINIMUM + 2u * HOP, p->base_target));
    p->maximum_target = (uint32_t)(input_rate * GUI_PLAYBACK_MAX_MS / 1000.0 + .999999);
    p->maximum_target = smaller(capacity - 1u, larger(p->base_target, p->maximum_target));
    restart_rate(p);
}

/* Sample counts provide the callback's clock. A 250ms initial estimate
 * protects startup; subsequent 1s windows distinguish a sustained deficit
 * from ordinary producer bursts. All fields have one consumer owner. */
static void observe(GuiAudioPlayback *p, uint32_t head, uint32_t count)
{
    uint32_t delta = head - p->last_head;
    p->last_head = head;
    p->produced_total += delta;
    if (p->waiting && !delta)
        return;
    p->waiting = 0;
    p->peak_delta = larger(p->peak_delta, delta);
    uint32_t wanted = smaller(p->maximum_target,
        larger(p->base_target, delta + MINIMUM));
    p->target = larger(p->target, wanted);
    if (!p->observed) {
        p->previous_count = count;
        p->observed = 1;
        return;
    }
    p->rate_samples += p->previous_count;
    p->previous_count = count;
    p->rate_produced += delta;
    if (p->rate_samples < p->rate_window)
        return;
    p->producer_ratio = p->rate_produced /
        (p->rate_samples * p->input_rate / p->device_rate);
    if (p->producer_ratio < .125) p->producer_ratio = .125;
    if (p->producer_ratio > 2.0) p->producer_ratio = 2.0;
    p->previous_peak = p->peak_delta;
    wanted = smaller(p->maximum_target,
        larger(p->base_target, p->peak_delta + MINIMUM));
    if (p->target > wanted)
        p->target -= smaller(p->target - wanted, HOP);
    p->rate_samples = p->rate_produced = p->peak_delta = 0;
    p->rate_window = larger(1u, (uint32_t)p->device_rate);
}

static double stretch(const GuiAudioPlayback *p, uint32_t fill)
{
    double alpha;
    if (p->producer_ratio >= .9 && p->producer_ratio <= 1.1) {
        uint32_t quantum = (uint32_t)(p->previous_count * p->input_rate /
                                      p->device_rate + .999999);
        uint32_t low = p->target > quantum + HOP ? p->target - quantum - HOP : 0;
        low = larger(low, MINIMUM + 2u * HOP);
        uint32_t burst = larger(quantum, larger(p->peak_delta, p->previous_peak));
        uint32_t high = p->target + burst;
        /* Do not time-warp realtime speech to chase normal fill sawtooth. */
        alpha = 1.0;
        if (fill < low) alpha += 4.0 * (low - fill) / (low - MINIMUM);
        else if (fill > high) alpha = 1.0 / (1.0 + (double)(fill - high) / p->target);
    } else {
        alpha = (1.0 / p->producer_ratio) *
                (1.0 + 1.5 * ((double)p->target - fill) / p->target);
    }
    if (alpha < .5) alpha = .5;
    if (alpha > 8.0) alpha = 8.0;
    return alpha;
}

/* Positive normalized correlation removes the raw-dot-product preference
 * for louder segments. Reference energy is constant across candidates,
 * so dot^2 / candidate_energy gives the same ordering without a sqrt.
 * The nominal position wins ties, including silent/periodic windows. */
static double score(const GuiAudioPlayback *p, const int16_t *ring,
                     uint32_t mask, uint32_t start)
{
    double dot = 0, power = 0;
    for (unsigned k = 0; k < HOP; ++k) {
        double value = ring[(start + k) & mask];
        dot += value * p->reference[k];
        power += value * value;
    }
    return dot > 0 && power > 0 ? dot * dot / power : 0;
}

static int frame(GuiAudioPlayback *p, const int16_t *ring,
                  uint32_t capacity, uint32_t head)
{
    uint32_t fill = head - p->analysis;
    if (fill < MINIMUM || fill > capacity)
        return 0;
    uint32_t best = p->analysis, mask = capacity - 1u;
    if (p->have_reference) {
        uint32_t valid = p->produced_total < capacity ? (uint32_t)p->produced_total : capacity;
        double best_score = score(p, ring, mask, best);
        for (int offset = -SEARCH; offset <= SEARCH; ++offset) {
            uint32_t candidate = p->analysis + (uint32_t)offset;
            uint32_t available = head - candidate;
            /* Both halves must be published and within this source epoch's
             * retained ring window, even across the uint32 cursor wrap. */
            if (!offset || available < WINDOW || available > valid)
                continue;
            double value = score(p, ring, mask, candidate);
            double epsilon = (best_score > 1 ? best_score : 1) * 1e-12;
            if (value > best_score + epsilon) {
                best_score = value;
                best = candidate;
            }
        }
    }
    for (unsigned k = 0; k < HOP; ++k) {
        float value = p->overlap[k] + ring[(best + k) & mask] * p->window[k];
        int sample = (int)value;
        if (sample > 32767) sample = 32767;
        if (sample < -32768) sample = -32768;
        p->fifo[p->fifo_head++ & FIFO_MASK] = (int16_t)sample;
        p->overlap[k] = ring[(best + HOP + k) & mask] * p->window[HOP + k];
        p->reference[k] = ring[(best + HOP + k) & mask];
    }
    p->have_reference = 1;
    p->analysis_fraction += HOP / stretch(p, fill);
    uint32_t advance = (uint32_t)p->analysis_fraction;
    p->analysis_fraction -= advance;
    p->analysis += advance;
    return 1;
}

uint32_t gui_audio_playback_render(GuiAudioPlayback *p,
    const int16_t *ring, uint32_t capacity, uint32_t head,
    double input_rate, double device_rate, int16_t *out, uint32_t count,
    GuiAudioPlaybackMetrics *metrics)
{
    GuiAudioPlaybackMetrics m = {0};
    if (metrics) *metrics = m;
    if (!p || !out || !count) return p ? p->retained : 0;
    if (!ring || capacity <= MINIMUM + 2u * HOP || (capacity & (capacity - 1u)) ||
        !(input_rate > 0 && input_rate <= 1000000) ||
        !(device_rate > 0 && device_rate <= 1000000)) {
        memset(out, 0, count * sizeof *out);
        return p->retained;
    }
    configure(p, capacity, input_rate, device_rate);
    if (input_rate < device_rate && !p->resample_ready)
        prepare_resampler(p);
    observe(p, head, count);
    if (!p->window_ready) {
        for (unsigned k = 0; k < WINDOW; ++k) {
            p->window[k] = k < HOP ? (float)k/HOP : (float)(WINDOW-k)/HOP;
        }
        p->window_ready = 1;
    }
    if (!p->primed) {
        if (head - p->analysis >= p->target) p->primed = 1;
        else {
            memset(out, 0, count * sizeof *out);
            m.preprime_samples = count;
            if (metrics) *metrics = m;
            return p->retained;
        }
    }
    double ratio = input_rate / device_rate;
    for (uint32_t i = 0; i < count; ++i) {
        while (p->fifo_head - p->fifo_tail < 2u)
            if (!frame(p, ring, capacity, head)) break;
        if (p->fifo_head - p->fifo_tail >= 2u) {
            int16_t a = p->fifo[p->fifo_tail & FIFO_MASK];
            int16_t b = p->fifo[(p->fifo_tail + 1u) & FIFO_MASK];
            int sample = input_rate < device_rate ? reconstructed_sample(p, a) :
                         a + (int)((b - a) * p->phase);
            p->last_sample = (int16_t)sample;
            out[i] = p->last_sample;
            p->phase += ratio;
            while (p->phase >= 1.0 && p->fifo_head - p->fifo_tail >= 2u) {
                p->phase -= 1.0;
                p->resample_history[p->resample_head++ &
                    (GUI_PLAYBACK_RESAMPLE_HISTORY-1)] = p->fifo[p->fifo_tail & FIFO_MASK];
                ++p->fifo_tail;
            }
        } else {
            p->last_sample = (int16_t)(p->last_sample * 31 / 32);
            out[i] = p->last_sample;
            ++m.underrun_samples;
            if (head != p->analysis) ++m.nonempty_underrun_samples;
            if (!p->last_sample) {
                uint32_t rest = count - i - 1u;
                memset(out + i + 1u, 0, rest * sizeof *out);
                m.underrun_samples += rest;
                if (head != p->analysis) m.nonempty_underrun_samples += rest;
                /* After a complete fade, discard the unframed old suffix
                 * and its search history too. A resumed silent source must
                 * not briefly replay pre-pause speech. */
                gui_audio_playback_reset(p, head);
                p->waiting = 1;
                break;
            }
        }
    }
    if (metrics) *metrics = m;
    /* Search may still use up to SEARCH samples before the analysis cursor.
     * Retain that history until the next callback, including when a full ring
     * lets the producer immediately reuse every released slot. At a fresh
     * epoch there is no preceding history to retain. */
    uint32_t unread = head - p->analysis;
    uint64_t history = p->produced_total > unread ? p->produced_total - unread : 0;
    uint32_t lookbehind = history < SEARCH ? (uint32_t)history : SEARCH;
    p->retained = p->analysis - lookbehind;
    return p->retained;
}
