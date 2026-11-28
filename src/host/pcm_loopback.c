#include "pcm_loopback.h"

#include <string.h>

static const int16_t sine64[64] = {
    0,3212,6393,9512,12539,15446,18204,20787,23170,25329,27245,28898,
    30273,31356,32137,32609,32767,32609,32137,31356,30273,28898,27245,
    25329,23170,20787,18204,15446,12539,9512,6393,3212,0,-3212,-6393,
    -9512,-12539,-15446,-18204,-20787,-23170,-25329,-27245,-28898,-30273,
    -31356,-32137,-32609,-32767,-32609,-32137,-31356,-30273,-28898,-27245,
    -25329,-23170,-20787,-18204,-15446,-12539,-9512,-6393,-3212
};

static uint32_t fnv1a_sample(uint32_t h, int16_t sample)
{
    uint16_t u = (uint16_t)sample;
    h ^= (uint8_t)(u & 0xffu); h *= 16777619u;
    h ^= (uint8_t)(u >> 8); h *= 16777619u;
    return h;
}

static int valid_config(const PcmLoopbackConfig *c)
{
    if (!c || c->frame_samples == 0 || c->frame_samples > PCM_LOOPBACK_MAX_SAMPLES)
        return 0;
    if (c->source == PCM_LOOPBACK_SOURCE_TONE) {
        if (c->sample_rate_hz == 0 || c->tone_hz == 0 || c->tone_hz >= c->sample_rate_hz)
            return 0;
    } else if (c->source == PCM_LOOPBACK_SOURCE_VECTOR) {
        if (!c->vector || c->vector_samples == 0 || c->vector_samples > PCM_LOOPBACK_MAX_SAMPLES)
            return 0;
    } else return 0;
    return 1;
}

int pcm_loopback_configure(PcmLoopback *p, const PcmLoopbackConfig *config)
{
    if (!p || !valid_config(config)) {
        if (p) memset(p, 0, sizeof *p);
        return 0;
    }
    memset(p, 0, sizeof *p);
    p->config = *config;
    if (config->source == PCM_LOOPBACK_SOURCE_VECTOR) {
        memcpy(p->vector_storage, config->vector,
               config->vector_samples * sizeof *config->vector);
        p->config.vector = p->vector_storage;
    } else {
        p->config.vector = NULL;
    }
    /* Q32 phase accumulator; integer division is deliberate and deterministic. */
    if (config->source == PCM_LOOPBACK_SOURCE_TONE)
        p->phase_step = (uint32_t)(((uint64_t)config->tone_hz << 32) / config->sample_rate_hz);
    p->metrics.hash = 2166136261u;
    p->metrics.epoch = 1u;
    return 1;
}

void pcm_loopback_reset(PcmLoopback *p)
{
    PcmLoopbackConfig c;
    int16_t vector_copy[PCM_LOOPBACK_MAX_SAMPLES];
    uint32_t epoch;
    if (!p) return;
    c = p->config;
    if (c.source == PCM_LOOPBACK_SOURCE_VECTOR && c.vector &&
        c.vector_samples <= PCM_LOOPBACK_MAX_SAMPLES)
        memcpy(vector_copy, c.vector, c.vector_samples * sizeof *vector_copy);
    epoch = p->metrics.epoch + 1u;
    memset(p, 0, sizeof *p);
    if (!valid_config(&c)) {
        p->metrics.hash = 2166136261u;
        p->metrics.epoch = epoch ? epoch : 1u;
        return;
    }
    if (c.source == PCM_LOOPBACK_SOURCE_VECTOR) {
        /* c.vector points into p before memset; copy was retained in storage only
         * when the configuration is valid, so restore from the cleared object's
         * saved samples is not possible. Rebuild the owned pointer below. */
        p->config = c;
        memcpy(p->vector_storage, vector_copy,
               c.vector_samples * sizeof *vector_copy);
        p->config.vector = p->vector_storage;
    } else {
        p->config = c;
        p->config.vector = NULL;
    }
    if (c.source == PCM_LOOPBACK_SOURCE_TONE)
        p->phase_step = (uint32_t)(((uint64_t)c.tone_hz << 32) / c.sample_rate_hz);
    p->metrics.hash = 2166136261u;
    p->metrics.epoch = epoch ? epoch : 1u;
}

int pcm_loopback_next(PcmLoopback *p, int16_t *out, size_t capacity,
                      int native_voice_ready, int native_tch_ready,
                      int codec_active, uint32_t *source_sequence)
{
    size_t i;
    if (p && capacity > PCM_LOOPBACK_MAX_SAMPLES) {
        p->metrics.overflow_count++;
        return 0;
    }
    if (!p || !out || capacity < p->config.frame_samples) {
        if (p) p->metrics.underflow_count++;
        return 0;
    }
    if (!p->config.enabled || !native_voice_ready || !native_tch_ready || !codec_active) {
        memset(out, 0, p->config.frame_samples * sizeof *out);
        if (p) p->metrics.gate_denials++;
        return 0;
    }
    if (source_sequence) *source_sequence = p->metrics.epoch ^ p->metrics.frame_index;
    for (i = 0; i < p->config.frame_samples; ++i) {
        int16_t s;
        if (p->config.source == PCM_LOOPBACK_SOURCE_VECTOR) {
            s = p->config.vector[p->vector_pos++];
            if (p->vector_pos == p->config.vector_samples) p->vector_pos = 0;
        } else {
            int32_t raw = sine64[p->phase >> 26];
            s = (int16_t)((raw * p->config.amplitude) / 32767);
            p->phase += p->phase_step;
        }
        out[i] = s;
        p->metrics.hash = fnv1a_sample(p->metrics.hash, s);
        p->metrics.sum_abs += (uint64_t)(s < 0 ? -(int32_t)s : s);
        p->metrics.sum_square += (uint64_t)((int32_t)s * (int32_t)s);
        if ((uint16_t)(s < 0 ? -(int32_t)s : s) > p->metrics.peak)
            p->metrics.peak = (uint16_t)(s < 0 ? -(int32_t)s : s);
        if (p->have_previous && ((p->previous_sample < 0 && s >= 0) ||
                                 (p->previous_sample >= 0 && s < 0)))
            p->metrics.zero_crossings++;
        p->previous_sample = s; p->have_previous = 1;
    }
    p->metrics.produced_frames++;
    p->metrics.consumed_samples += p->config.frame_samples;
    p->metrics.frame_index++;
    return 1;
}

void pcm_loopback_snapshot(const PcmLoopback *p, PcmLoopbackMetrics *out)
{
    if (p && out) *out = p->metrics;
}
