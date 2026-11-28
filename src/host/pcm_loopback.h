#ifndef PCM_LOOPBACK_H
#define PCM_LOOPBACK_H

#include <stdint.h>
#include <stddef.h>

#define PCM_LOOPBACK_MAX_SAMPLES 256u

typedef enum {
    PCM_LOOPBACK_SOURCE_TONE = 0,
    PCM_LOOPBACK_SOURCE_VECTOR = 1
} PcmLoopbackSource;

typedef struct {
    uint32_t sample_rate_hz;
    uint32_t tone_hz;
    int16_t amplitude;
    uint16_t frame_samples;
    const int16_t *vector;
    uint16_t vector_samples;
    PcmLoopbackSource source;
    uint8_t enabled;
} PcmLoopbackConfig;

typedef struct {
    uint64_t produced_frames;
    uint64_t consumed_samples;
    uint64_t gate_denials;
    uint64_t underflow_count;
    uint64_t overflow_count;
    uint64_t sum_square;
    uint64_t sum_abs;
    uint16_t peak;
    uint64_t zero_crossings;
    uint32_t frame_index;
    uint32_t epoch;
    uint32_t hash;
} PcmLoopbackMetrics;

typedef struct {
    PcmLoopbackConfig config;
    /* Owned vector samples; configure() copies caller data here. */
    int16_t vector_storage[PCM_LOOPBACK_MAX_SAMPLES];
    uint32_t phase;
    uint32_t phase_step;
    uint16_t vector_pos;
    int16_t previous_sample;
    uint8_t have_previous;
    PcmLoopbackMetrics metrics;
} PcmLoopback;

int pcm_loopback_configure(PcmLoopback *p, const PcmLoopbackConfig *config);
void pcm_loopback_reset(PcmLoopback *p);
int pcm_loopback_next(PcmLoopback *p, int16_t *out, size_t capacity,
                      int native_voice_ready, int native_tch_ready,
                      int codec_active, uint32_t *source_sequence);
void pcm_loopback_snapshot(const PcmLoopback *p, PcmLoopbackMetrics *out);

#endif
