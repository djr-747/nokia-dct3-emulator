/* RF speaker-interference tests.
 * Owns executable behavioural coverage for the host-side RF interference
 * mixer; must not depend on the emulator, BTS clock, DSP, or environment. */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "host/rf_interference.h"
#include "host/rf_sideband_queue.h"

static void test_disabled_passthrough(void)
{
    RfInterference rf;

    rf_interference_init(&rf, 0u);
    for (unsigned i = 0; i < 100u; ++i)
        assert(rf_interference_mix(&rf, (int16_t)(-30000 + i * 601u),
                                   1, 8000u) == (int16_t)(-30000 + i * 601u));
}

static void test_idle_silence(void)
{
    RfInterference rf;

    rf_interference_init(&rf, 12000u);
    for (unsigned i = 0; i < 1000u; ++i)
        assert(rf_interference_mix(&rf, 0, 0, 8000u) == 0);
}

static void test_bounded_and_saturating(void)
{
    RfInterference rf;

    rf_interference_init(&rf, 32767u);
    for (unsigned i = 0; i < 256u; ++i) {
        (void)rf_interference_mix(&rf, 32767, 1, 8000u);
        (void)rf_interference_mix(&rf, -32768, 1, 8000u);
    }
    /* A positive interference phase must eventually clip a positive input. */
    rf_interference_reset(&rf);
    for (unsigned i = 0; i < 256u; ++i)
        if (rf_interference_mix(&rf, 32767, 1, 8000u) == 32767)
            return;
    assert(!"maximum configured interference never exercised saturation");
}

static void test_deterministic_burst_and_ringdown(void)
{
    RfInterference a, b;
    int saw_nonzero = 0, saw_ring = 0;
    int16_t tail[64];

    rf_interference_init(&a, 14000u);
    rf_interference_init(&b, 14000u);
    for (unsigned i = 0; i < 64u; ++i) {
        int active = i < 8u;
        int16_t x = rf_interference_mix(&a, 0, active, 8000u);
        int16_t y = rf_interference_mix(&b, 0, active, 8000u);
        assert(x == y);
        if (x != 0) saw_nonzero = 1;
        tail[i] = x;
    }
    for (unsigned i = 8u; i < 64u; ++i)
        if (tail[i] != 0) saw_ring = 1;
    assert(saw_nonzero);
    assert(saw_ring);
}

static void test_rectified_burst_and_ac_coupled_decay(void)
{
    RfInterference rf;
    int saw_pulse = 0, saw_negative_decay = 0;
    const unsigned rate = 48000u;
    const unsigned burst_samples = (rate * 577u) / 1000000u;

    rf_interference_init(&rf, 10000u);
    for (unsigned i = 0; i < burst_samples; ++i) {
        int16_t sample = rf_interference_mix(&rf, 0, 1, rate);
        /* Nearby-speaker pickup rectifies the RF power envelope; it does not
         * invent an unrelated audio-frequency carrier inside a burst. */
        assert(sample >= 0);
        if (sample > 1000)
            saw_pulse = 1;
    }
    for (unsigned i = 0; i < rate / 50u; ++i) {
        int16_t sample = rf_interference_mix(&rf, 0, 0, rate);
        if (sample < 0)
            saw_negative_decay = 1;
    }
    assert(saw_pulse);
    assert(saw_negative_decay);
}

static void test_single_rach_slot_is_audible_at_codec_rate(void)
{
    RfInterference rf;
    int peak = 0, negative_tail = 0;
    const unsigned rate = 8000u;
    const unsigned burst_samples = (rate * 577u + 999999u) / 1000000u;

    rf_interference_init(&rf, 2600u);
    for (unsigned i = 0; i < burst_samples; ++i) {
        int sample = rf_interference_mix(&rf, 0, 1, rate);
        if (sample > peak)
            peak = sample;
    }
    for (unsigned i = 0; i < rate / 50u; ++i)
        if (rf_interference_mix(&rf, 0, 0, rate) < 0)
            negative_tail = 1;
    assert(peak >= 1000);
    assert(negative_tail);
}

static void test_burst_train_energy_requires_activity(void)
{
    RfInterference idle, active;
    uint64_t idle_energy = 0, active_energy = 0;
    /* 217 Hz GSM frame cadence at 48 kHz: one 577 us burst per 4.615 ms. */
    const unsigned rate = 48000u;
    const unsigned frame_samples = rate / 217u;
    const unsigned burst_samples = (rate * 577u) / 1000000u;

    rf_interference_init(&idle, 18000u);
    rf_interference_init(&active, 18000u);
    for (unsigned n = 0; n < frame_samples * 8u; ++n) {
        unsigned in_frame = n % frame_samples;
        int16_t x = rf_interference_mix(&idle, 0, 0, rate);
        int16_t y = rf_interference_mix(&active, 0,
                                        in_frame < burst_samples, rate);
        idle_energy += (uint64_t)(x < 0 ? -(int32_t)x : x);
        active_energy += (uint64_t)(y < 0 ? -(int32_t)y : y);
    }
    assert(idle_energy == 0u);
    assert(active_energy != 0u);
}

static void test_sideband_queue_mix_and_reset(void)
{
    int16_t out[3] = {32760, -32760, 7};

    rf_sideband_queue_reset();
    assert(rf_sideband_queue_push(100));
    assert(rf_sideband_queue_push(-100));
    rf_sideband_queue_mix(out, 3u);
    assert(out[0] == 32767);
    assert(out[1] == -32768);
    assert(out[2] == 7);
    assert(rf_sideband_queue_push(1234));
    rf_sideband_queue_reset();
    assert(!rf_sideband_queue_pop(&out[0]));
}

int main(void)
{
    test_disabled_passthrough();
    test_idle_silence();
    test_bounded_and_saturating();
    test_deterministic_burst_and_ringdown();
    test_rectified_burst_and_ac_coupled_decay();
    test_single_rach_slot_is_audible_at_codec_rate();
    test_burst_train_energy_requires_activity();
    test_sideband_queue_mix_and_reset();
    puts("rf_interference: PASS");
    return 0;
}
