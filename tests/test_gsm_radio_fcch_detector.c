#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "gsm/radio/gsm_radio_fcch_detector.h"

static const int32_t unit_q15[16][2] = {
    { 32767, 0}, { 30273, 12539}, { 23170, 23170},
    { 12539, 30273}, { 0, 32767}, {-12539, 30273},
    {-23170, 23170}, {-30273, 12539}, {-32767, 0},
    {-30273, -12539}, {-23170, -23170}, {-12539, -30273},
    { 0, -32767}, { 12539, -30273}, { 23170, -23170},
    { 30273, -12539}
};

static int phase_mod16(int phase)
{
    phase %= 16;
    return phase < 0 ? phase + 16 : phase;
}

static GsmRadioFcchDetectorConfig config(void)
{
    GsmRadioFcchDetectorConfig value;
    memset(&value, 0, sizeof value);
    value.expected_phase_step_q4 = 2;
    value.phase_tolerance_q4 = 1;
    value.min_energy = 1000000u;
    value.required_steps = 16u;
    return value;
}

static unsigned feed(GsmRadioFcchDetector *detector, int step,
                     unsigned samples, uint64_t start,
                     GsmRadioFcchObservation *observation)
{
    unsigned found = 0u;
    int phase = 0;
    for (unsigned n = 0u; n < samples; ++n) {
        GsmRadioFcchDetectorSample sample = {
            unit_q15[phase_mod16(phase)][0],
            unit_q15[phase_mod16(phase)][1],
            start + 2u * n, 1u
        };
        found += (unsigned)gsm_radio_fcch_detector_push(
            detector, &sample, observation);
        phase += step;
    }
    return found;
}

static void test_acceptance_and_lifecycle(void)
{
    GsmRadioFcchDetector detector;
    GsmRadioFcchObservation observation;
    GsmRadioFcchDetectorConfig cfg = config();

    gsm_radio_fcch_detector_init(&detector, &cfg);
    assert(feed(&detector, 2, 40u, 1000u, &observation) == 1u);
    assert(observation.first_air_qs == 1000u);
    assert(observation.phase_residual_q4 == 0);
    assert(observation.confidence == 16u);
    assert(feed(&detector, 2, 8u, 1100u, &observation) == 0u);
    gsm_radio_fcch_detector_reset(&detector);
    assert(feed(&detector, 3, 17u, 2000u, &observation) == 1u);
    assert(observation.phase_residual_q4 > 0);
}

static void test_invalid_and_gap_reset(void)
{
    GsmRadioFcchDetector detector;
    GsmRadioFcchObservation observation;
    GsmRadioFcchDetectorConfig cfg = config();
    gsm_radio_fcch_detector_init(&detector, &cfg);

    assert(feed(&detector, 2, 8u, 3000u, &observation) == 0u);
    {
        GsmRadioFcchDetectorSample gap = { 32767, 0, 3020u, 1u };
        assert(!gsm_radio_fcch_detector_push(&detector, &gap, &observation));
    }
    assert(feed(&detector, 2, 17u, 4000u, &observation) == 1u);
    {
        GsmRadioFcchDetectorSample invalid = { 0, 0, 5000u, 0u };
        assert(!gsm_radio_fcch_detector_push(&detector, &invalid,
                                             &observation));
    }
    assert(feed(&detector, 2, 17u, 6000u, &observation) == 1u);
}

static void test_rejection_and_bounds(void)
{
    GsmRadioFcchDetector detector;
    GsmRadioFcchObservation observation;
    GsmRadioFcchDetectorConfig cfg = config();
    gsm_radio_fcch_detector_init(&detector, &cfg);

    assert(feed(&detector, 2, 16u, 7000u, &observation) == 0u);
    for (unsigned n = 0u; n < 32u; ++n) {
        GsmRadioFcchDetectorSample idle = { 0, 0, 8000u + 2u * n, 1u };
        assert(!gsm_radio_fcch_detector_push(&detector, &idle, &observation));
    }
    {
        GsmRadioFcchDetectorSample out_of_range = { 32768, 0, 9000u, 1u };
        assert(!gsm_radio_fcch_detector_push(&detector, &out_of_range,
                                             &observation));
    }
}

int main(void)
{
    test_acceptance_and_lifecycle();
    test_invalid_and_gap_reset();
    test_rejection_and_bounds();
    puts("gsm radio FCCH detector contract passed");
    return 0;
}
