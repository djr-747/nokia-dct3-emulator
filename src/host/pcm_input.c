#include "pcm_input.h"

#include <limits.h>
#include <math.h>
#include <string.h>

_Static_assert((PCM_INPUT_FILTER_CAPACITY & (PCM_INPUT_FILTER_CAPACITY-1u)) == 0,
               "PCM input history capacity must be a power of two");

/* Kaiser-windowed sinc. Coefficients are prepared once; the sample path
 * uses bounded integer dot products only. At48k->8k,409 taps add4.25ms of
 * group delay, preserve the voice band through3.4kHz and reject aliases.
 * The bounded kernel also low-passes other downsampling ratios. */
static double pcm_input_i0(double x)
{
    double term = 1.0, sum = 1.0;
    for (unsigned k = 1; k < 32; ++k) {
        term *= x * x / (4.0 * k * k);
        sum += term;
        if (term < sum * 1e-16)
            break;
    }
    return sum;
}

static void pcm_input_filter_configure(PcmInputAdapter *a)
{
    if (a->source_rate_hz <= a->target_rate_hz)
        return;
    const double pi = 3.14159265358979323846, beta = 7.85726;
    double ratio = (double)a->source_rate_hz / a->target_rate_hz;
    double cutoff = 0.4625 / ratio;
    unsigned half = (unsigned)fmin(ceil(34.0 * ratio),
                                  (PCM_INPUT_FILTER_CAPACITY-1u)/2u);
    a->filter_taps = 2u * half + 1u;
    double denominator = pcm_input_i0(beta);
    double coefficients[PCM_INPUT_FILTER_CAPACITY], sum = 0.0;
    for (unsigned i = 0; i < a->filter_taps; ++i) {
        double offset = (double)i - half;
        double position = offset / half;
        double sinc = offset == 0.0 ? 2.0 * cutoff :
                      sin(2.0 * pi * cutoff * offset) / (pi * offset);
        double window = pcm_input_i0(beta * sqrt(fmax(0.0, 1.0-position*position))) /
                        denominator;
        coefficients[i] = sinc * window;
        sum += coefficients[i];
    }
    int64_t total = 0;
    for (unsigned i = 0; i < a->filter_taps; ++i) {
        a->filter[i] = (int32_t)llround(coefficients[i] / sum * 1073741824.0);
        total += a->filter[i];
    }
    a->filter[half] += (int32_t)(1073741824ll - total); /* exact unity DC */
}

static void pcm_input_history_advance(PcmInputAdapter *a, uint64_t count)
{
    if (!a->filter_taps || !count)
        return;
    uint64_t first = count > PCM_INPUT_FILTER_CAPACITY ?
                     count - PCM_INPUT_FILTER_CAPACITY : 0;
    for (uint64_t i = first; i < count; ++i) {
        a->history[a->history_head] =
            a->storage[(a->read_sequence + i) % a->capacity];
        a->history_head = (a->history_head + 1u) & (PCM_INPUT_FILTER_CAPACITY-1u);
        if (a->history_count < PCM_INPUT_FILTER_CAPACITY)
            ++a->history_count;
    }
}

static int32_t pcm_input_filtered(const PcmInputAdapter *a, unsigned ahead)
{
    int64_t sum = 0;
    unsigned direct = ahead < a->filter_taps ? ahead + 1u : a->filter_taps;
    for (unsigned k = 0; k < direct; ++k)
        sum += (int64_t)a->storage[(a->read_sequence + ahead-k) % a->capacity] * a->filter[k];
    unsigned history = a->filter_taps - direct;
    if (history > a->history_count)
        history = a->history_count;
    /* Split at the history ring's wrap, retaining coefficient/accumulation
     * order. Each dot product now has contiguous inputs and no per-tap
     * frontier branch; unavailable initial history still contributes zero. */
    unsigned first = history < a->history_head ? history : a->history_head;
    for (unsigned k = 0; k < first; ++k)
        sum += (int64_t)a->history[a->history_head-1u-k] * a->filter[direct+k];
    for (unsigned k = first; k < history; ++k)
        sum += (int64_t)a->history[PCM_INPUT_FILTER_CAPACITY-1u-(k-first)] * a->filter[direct+k];
    /* Symmetric rounding without shifting a negative signed value. Keep
     * filter headroom until interpolation; the final S16 conversion clips. */
    return (int32_t)(sum >= 0 ? (sum + (1ll<<29)) / (1ll<<30) :
                              -((-sum + (1ll<<29)) / (1ll<<30)));
}

static uint32_t pcm_input_hash(uint32_t hash, int16_t sample)
{
    uint16_t value = (uint16_t)sample;
    hash ^= (uint8_t)value;
    hash *= 16777619u;
    hash ^= (uint8_t)(value >> 8);
    hash *= 16777619u;
    return hash;
}

static void pcm_input_note_output(PcmInputAdapter *a, int16_t sample)
{
    const int32_t value = sample;
    const uint16_t magnitude = (uint16_t)(value < 0 ? -value : value);
    ++a->metrics.output_samples;
    if (sample)
        ++a->metrics.nonzero_samples;
    if (magnitude > a->metrics.peak)
        a->metrics.peak = magnitude;
    a->metrics.hash = pcm_input_hash(a->metrics.hash, sample);
}

int pcm_input_configure(PcmInputAdapter *a, int16_t *storage,
                        size_t capacity, uint32_t source_rate_hz,
                        uint32_t target_rate_hz,
                        uint32_t max_latency_samples)
{
    uint64_t step;

    if (!a)
        return 0;
    memset(a, 0, sizeof *a);
    if (!storage || capacity < 4u || !source_rate_hz || !target_rate_hz)
        return 0;
    step = ((uint64_t)source_rate_hz << 32) / target_rate_hz;
    if (!step)
        return 0;
    a->storage = storage;
    a->capacity = capacity;
    a->source_rate_hz = source_rate_hz;
    a->target_rate_hz = target_rate_hz;
    a->max_latency_samples =
        max_latency_samples < capacity ? max_latency_samples : (uint32_t)capacity;
    a->step_q32 = step;
    a->metrics.hash = 2166136261u;
    pcm_input_filter_configure(a);
    return 1;
}

size_t pcm_input_push(PcmInputAdapter *a, const int16_t *samples, size_t count)
{
    size_t pushed = 0;

    if (!a || !a->storage || !samples)
        return 0;
    while (pushed < count) {
        if (a->write_sequence - a->read_sequence >= a->capacity) {
            /* Live capture must stay current rather than blocking the emulator
             * behind stale wall-clock speech. Finite replay sizes its storage
             * to avoid this path. */
            pcm_input_history_advance(a, 1u);
            ++a->read_sequence;
            a->phase_q32 = 0;
            ++a->metrics.overflow_drops;
        }
        a->storage[a->write_sequence % a->capacity] = samples[pushed++];
        ++a->write_sequence;
        ++a->metrics.pushed_samples;
    }
    return pushed;
}

int pcm_input_next(PcmInputAdapter *a, int16_t *sample)
{
    uint64_t available;
    uint64_t phase_after;
    uint64_t advance;
    uint64_t fraction;
    int32_t first, second, value;

    if (!a || !a->storage || !sample)
        return 0;
    available = a->write_sequence - a->read_sequence;
    if (a->max_latency_samples && available > a->max_latency_samples) {
        uint64_t drop = available - a->max_latency_samples;
        pcm_input_history_advance(a, drop);
        a->read_sequence += drop;
        a->phase_q32 = 0;
        a->metrics.latency_drops += drop;
        available -= drop;
    }
    phase_after = a->phase_q32 + a->step_q32;
    advance = phase_after >> 32;
    if (available < 2u || available < advance) {
        ++a->metrics.underflows;
        return 0;
    }

    fraction = a->phase_q32 & UINT32_MAX;
    if (a->filter_taps) {
        first = pcm_input_filtered(a, 0);
        second = fraction ? pcm_input_filtered(a, 1) : first;
    } else {
        first = a->storage[a->read_sequence % a->capacity];
        second = a->storage[(a->read_sequence + 1u) % a->capacity];
    }
    value = first + (int32_t)(((int64_t)(second - first) *
                               (int64_t)fraction) >> 32);
    if (value > INT16_MAX)
        value = INT16_MAX;
    if (value < INT16_MIN)
        value = INT16_MIN;
    *sample = (int16_t)value;
    a->phase_q32 = phase_after & UINT32_MAX;
    pcm_input_history_advance(a, advance);
    a->read_sequence += advance;
    pcm_input_note_output(a, *sample);
    return 1;
}

int pcm_input_recording_sample(PcmInputAdapter *a, uint64_t index,
                               int16_t *sample)
{
    if (!a || !a->storage || !sample || a->source_rate_hz != a->target_rate_hz ||
        a->max_latency_samples || a->write_sequence > a->capacity)
        return 0;
    if (index >= a->write_sequence) {
        ++a->metrics.underflows;
        return 0;
    }
    *sample = a->storage[index];
    pcm_input_note_output(a, *sample);
    return 1;
}

size_t pcm_input_buffered(const PcmInputAdapter *a)
{
    return a && a->storage
        ? (size_t)(a->write_sequence - a->read_sequence) : 0u;
}

void pcm_input_metrics(const PcmInputAdapter *a, PcmInputMetrics *out)
{
    if (a && out)
        *out = a->metrics;
}
