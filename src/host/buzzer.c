/* Ringer acoustic approximation calibrated against the supplied LockChime
 * recording. The narrow excitation and resonances describe the audible
 * transducer/case response; they do not claim a decoded BUZ_V duty contract.
 * for reference hash and limitations.
 * Fixed-point coefficients and phase keep rendering independent of libm. */
#include "host/buzzer.h"

#include <limits.h>
#include <string.h>

enum { SIGNAL_Q = 12, COEFFICIENT_Q = 29, EDGE_Q = 20,
       EXCITATION = 4000, TAIL_SAMPLES = BUZZER_OUTPUT_HZ / 10 };

/* 48-kHz high-pass/high-pass/low-pass sections. The coefficients are an
 * acoustic fit, not MAD2 clock constants. Each row is b0,b1,b2,a1,a2 in Q29. */
static const int32_t response[3][5] = {
    {531075895, -1062151790, 531075895, -1061194193, 526238475},
    {479423846,  -958847692, 479423846,  -913477907, 467346565},
    { 80110195,   160220390,  80110195,  -634366417, 417936285}
};

void buzzer_voice_reset(BuzzerVoice *v)
{
    memset(v, 0, sizeof *v);
}

/* Polynomial edge integration avoids folding the discontinuous excitation
 * directly into the audible band. Return a Q20 correction at either edge. */
static int32_t integrated_edge(uint32_t phase, uint32_t increment)
{
    const int64_t one = (int64_t)1 << EDGE_Q;
    int64_t t;
    if (phase < increment) {
        t = (int64_t)phase * one / increment;
        return (int32_t)(2*t - ((t*t) >> EDGE_Q) - one);
    }
    if (phase > 0u - increment) {
        t = ((int64_t)phase - ((int64_t)1 << 32)) * one / increment;
        return (int32_t)(((t*t) >> EDGE_Q) + 2*t + one);
    }
    return 0;
}

int16_t buzzer_voice_sample(BuzzerVoice *v, uint16_t divider, int enabled)
{
    /* This exciter width is a fitted acoustic parameter. BUZ_V continues to
     * be stored faithfully; its electrical transfer function is unproven. */
    const uint32_t width = 456511756u;
    /* Do not fold an unrepresentable ultrasonic fundamental into audible
     * output. This condition does not change the hardware register state. */
    int on = enabled && divider >= 542u;
    int64_t signal = 0;
    if (on && divider != v->divider) {
        v->increment = (uint32_t)(((uint64_t)13000000 << 32) /
                                  ((uint64_t)divider * BUZZER_OUTPUT_HZ));
        v->divider = divider;
    }
    if (on) {
        v->envelope = v->envelope < 252u ? v->envelope + 4u : 256u;
        v->tail = TAIL_SAMPLES;
    } else {
        v->envelope = v->envelope > 4u ? v->envelope - 4u : 0u;
        if (!v->envelope && !v->tail)
            return 0;
        if (v->tail)
            --v->tail;
    }
    if (v->envelope && v->increment) {
        uint32_t phase = v->phase;
        int32_t wave = phase < width ? 1 << EDGE_Q : -(1 << EDGE_Q);
        wave += integrated_edge(phase, v->increment);
        wave -= integrated_edge(phase - width, v->increment);
        wave += (1 << EDGE_Q) - (int32_t)(width >> (31 - EDGE_Q));
        signal = ((int64_t)wave * EXCITATION * v->envelope) >> (EDGE_Q + 8 - SIGNAL_Q);
        v->phase += v->increment;
    }
    for (unsigned stage = 0; stage < 3; ++stage) {
        const int32_t *c = response[stage];
        int32_t *h = v->history[stage];
        int64_t next = (int64_t)c[0]*signal + (int64_t)c[1]*h[0] +
                       (int64_t)c[2]*h[1] - (int64_t)c[3]*h[2] -
                       (int64_t)c[4]*h[3];
        next >>= COEFFICIENT_Q;
        if (next > (1 << 28)) next = 1 << 28;
        if (next < -(1 << 28)) next = -(1 << 28);
        h[1] = h[0]; h[0] = (int32_t)signal;
        h[3] = h[2]; h[2] = (int32_t)next;
        signal = next;
    }
    if (!on && !v->envelope && !v->tail)
        memset(v->history, 0, sizeof v->history);
    signal >>= SIGNAL_Q;
    if (signal > INT16_MAX) return INT16_MAX;
    if (signal < INT16_MIN) return INT16_MIN;
    return (int16_t)signal;
}
