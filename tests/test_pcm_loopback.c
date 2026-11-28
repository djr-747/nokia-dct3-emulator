#include "host/pcm_loopback.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static PcmLoopbackConfig tone(int enabled)
{
    PcmLoopbackConfig c = { 8000, 440, 12000, 32, NULL, 0,
                            PCM_LOOPBACK_SOURCE_TONE, (uint8_t)enabled };
    return c;
}

static void test_gate_and_disabled(void)
{
    PcmLoopback p; int16_t out[32]; PcmLoopbackMetrics m;
    PcmLoopbackConfig c = tone(0);
    assert(pcm_loopback_configure(&p, &c) == 1);
    memset(out, 7, sizeof out);
    assert(!pcm_loopback_next(&p, out, 32, 1, 1, 1, NULL));
    for (unsigned i = 0; i < 32; ++i) assert(out[i] == 0);
    pcm_loopback_snapshot(&p, &m); assert(m.gate_denials == 1 && m.consumed_samples == 0);
    p.config.enabled = 1;
    assert(!pcm_loopback_next(&p, out, 32, 1, 0, 1, NULL));
    pcm_loopback_snapshot(&p, &m); assert(m.gate_denials == 2 && m.produced_frames == 0);
}

static void test_vector_and_hash(void)
{
    static const int16_t v[] = { 1, -2, 300, -400 };
    PcmLoopbackConfig c = { 8000, 0, 0, 4, v, 4, PCM_LOOPBACK_SOURCE_VECTOR, 1 };
    PcmLoopback p; int16_t out[4]; PcmLoopbackMetrics m; uint32_t seq;
    assert(pcm_loopback_configure(&p, &c));
    assert(pcm_loopback_next(&p, out, 4, 1, 1, 1, &seq));
    assert(!memcmp(out, v, sizeof v)); assert(seq != 0);
    assert(v[0] == 1 && v[3] == -400);
    pcm_loopback_snapshot(&p, &m);
    assert(m.produced_frames == 1 && m.consumed_samples == 4 && m.hash != 2166136261u);
    assert(m.peak == 400 && m.sum_abs == 703 && m.zero_crossings == 3);
}

static void test_vector_ownership_and_safe_reset(void)
{
    int16_t v[] = { 7, -8, 9, -10 };
    PcmLoopbackConfig c = { 8000, 0, 0, 4, v, 4, PCM_LOOPBACK_SOURCE_VECTOR, 1 };
    PcmLoopback p; int16_t out[4]; PcmLoopbackMetrics before, after;
    assert(pcm_loopback_configure(&p, &c));
    v[0] = 30000; v[1] = 30000; v[2] = 30000; v[3] = 30000;
    assert(pcm_loopback_next(&p, out, 4, 1, 1, 1, NULL));
    assert(out[0] == 7 && out[1] == -8 && out[2] == 9 && out[3] == -10);
    pcm_loopback_snapshot(&p, &before);
    pcm_loopback_reset(&p);
    assert(pcm_loopback_next(&p, out, 4, 1, 1, 1, NULL));
    assert(out[0] == 7 && out[1] == -8 && out[2] == 9 && out[3] == -10);
    pcm_loopback_snapshot(&p, &after); assert(after.hash != 2166136261u);
    (void)before;

    memset(&p, 0, sizeof p);
    pcm_loopback_reset(&p);
    assert(!pcm_loopback_next(&p, out, 4, 1, 1, 1, NULL));
}

static void test_tone_repeatability_and_bounds(void)
{
    PcmLoopback a, b; PcmLoopbackConfig c = tone(1); int16_t x[32], y[32];
    PcmLoopbackMetrics m;
    assert(pcm_loopback_configure(&a, &c) && pcm_loopback_configure(&b, &c));
    assert(pcm_loopback_next(&a, x, 32, 1, 1, 1, NULL));
    assert(pcm_loopback_next(&b, y, 32, 1, 1, 1, NULL)); assert(!memcmp(x, y, sizeof x));
    pcm_loopback_reset(&a); assert(pcm_loopback_next(&a, y, 32, 1, 1, 1, NULL)); assert(!memcmp(x, y, sizeof x));
    assert(!pcm_loopback_next(&a, y, 8, 1, 1, 1, NULL)); pcm_loopback_snapshot(&a, &m); assert(m.underflow_count == 1);
    assert(!pcm_loopback_next(&a, y, PCM_LOOPBACK_MAX_SAMPLES + 1u, 1, 1, 1, NULL));
    pcm_loopback_snapshot(&a, &m); assert(m.overflow_count == 1);
    assert(m.sum_square > 0 && m.peak > 0);
}

static void test_invalid_fail_closed(void)
{
    PcmLoopback p;
    PcmLoopbackConfig c = tone(1); c.sample_rate_hz = 0;
    assert(!pcm_loopback_configure(&p, &c));
    c = tone(1); c.tone_hz = c.sample_rate_hz;
    assert(!pcm_loopback_configure(&p, &c));
    c = tone(1); c.frame_samples = PCM_LOOPBACK_MAX_SAMPLES + 1u;
    assert(!pcm_loopback_configure(&p, &c));
}

int main(void)
{
    test_gate_and_disabled(); test_vector_and_hash();
    test_tone_repeatability_and_bounds(); test_invalid_fail_closed();
    test_vector_ownership_and_safe_reset();
    puts("pcm loopback tests: ok"); return 0;
}
