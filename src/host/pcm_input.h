#ifndef DCT3_PCM_INPUT_H
#define DCT3_PCM_INPUT_H

#include <stddef.h>
#include <stdint.h>

#define PCM_INPUT_FILTER_CAPACITY 2048u

typedef struct {
    uint64_t pushed_samples;
    uint64_t output_samples;
    uint64_t underflows;
    uint64_t overflow_drops;
    uint64_t latency_drops;
    uint64_t nonzero_samples;
    uint16_t peak;
    uint32_t hash;
} PcmInputMetrics;

/* Host PCM -> codec PCM adapter. The caller owns `storage` and serializes
 * producer/consumer calls when they run on different threads. Source samples
 * are mono signed-16 PCM. Downsampling first applies a causal low-pass FIR;
 * linear interpolation selects the target phase. Equal-rate input is exact.
 * max_latency_samples=0 preserves a finite recording without sample drops;
 * a nonzero value drops only old buffered source samples to keep live capture
 * bounded when co-simulation runs slower than wall clock. */
typedef struct {
    int16_t *storage;
    size_t capacity;
    uint64_t write_sequence;
    uint64_t read_sequence;
    uint64_t phase_q32;
    uint64_t step_q32;
    uint32_t source_rate_hz;
    uint32_t target_rate_hz;
    uint32_t max_latency_samples;
    unsigned filter_taps;
    unsigned history_head;
    unsigned history_count;
    int32_t filter[PCM_INPUT_FILTER_CAPACITY]; /* Q30; configured once */
    int16_t history[PCM_INPUT_FILTER_CAPACITY];
    PcmInputMetrics metrics;
} PcmInputAdapter;

int pcm_input_configure(PcmInputAdapter *adapter, int16_t *storage,
                        size_t capacity, uint32_t source_rate_hz,
                        uint32_t target_rate_hz,
                        uint32_t max_latency_samples);
size_t pcm_input_push(PcmInputAdapter *adapter, const int16_t *samples,
                      size_t count);
int pcm_input_next(PcmInputAdapter *adapter, int16_t *sample);
/* Read an absolute sample from a finite, equal-rate recording preloaded
 * without overflow. Skipping or revisiting an index leaves its data intact. */
int pcm_input_recording_sample(PcmInputAdapter *adapter, uint64_t index,
                               int16_t *sample);
size_t pcm_input_buffered(const PcmInputAdapter *adapter);
void pcm_input_metrics(const PcmInputAdapter *adapter, PcmInputMetrics *out);

#endif
