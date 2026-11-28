/* Pure signal-domain FCCH window recognizer; bridge code supplies samples. */

#include <limits.h>
#include <string.h>

#include "gsm_radio_fcch_detector.h"

/* cos/sin for 16 uniformly spaced phase bins, scaled by 32767. */
static const int32_t fcch_unit_q15[16][2] = {
    { 32767,      0}, { 30273,  12539}, { 23170,  23170},
    { 12539,  30273}, {     0,  32767}, {-12539,  30273},
    {-23170,  23170}, {-30273,  12539}, {-32767,      0},
    {-30273, -12539}, {-23170, -23170}, {-12539, -30273},
    {     0, -32767}, { 12539, -30273}, { 23170, -23170},
    { 30273, -12539}
};

static int32_t fcch_phase_mod16(int32_t phase)
{
    phase %= 16;
    if (phase < 0)
        phase += 16;
    return phase;
}

static int32_t fcch_phase_signed16(int32_t phase)
{
    phase = fcch_phase_mod16(phase);
    return phase > 8 ? phase - 16 : phase;
}

static int32_t fcch_phase_nearest_q4(int64_t dot, int64_t cross)
{
    int best = 0;
    int64_t best_score = INT64_MIN;

    for (int phase = 0; phase < 16; ++phase) {
        int64_t score = dot * fcch_unit_q15[phase][0] +
                        cross * fcch_unit_q15[phase][1];
        if (score > best_score) {
            best_score = score;
            best = phase;
        }
    }
    return best;
}

static void fcch_detector_disarm(GsmRadioFcchDetector *detector)
{
    detector->have_previous = 0u;
    detector->first_air_qs = 0u;
    detector->residual_sum_q4 = 0;
    detector->valid_steps = 0u;
}

static void fcch_detector_seed(
    GsmRadioFcchDetector *detector,
    const GsmRadioFcchDetectorSample *sample)
{
    detector->previous_i = sample->i;
    detector->previous_q = sample->q;
    detector->previous_air_qs = sample->air_qs;
    detector->first_air_qs = sample->air_qs;
    detector->have_previous = 1u;
}

void gsm_radio_fcch_detector_init(
    GsmRadioFcchDetector *detector,
    const GsmRadioFcchDetectorConfig *config)
{
    if (!detector)
        return;
    memset(detector, 0, sizeof *detector);
    if (config)
        detector->config = *config;
}

void gsm_radio_fcch_detector_reset(GsmRadioFcchDetector *detector)
{
    if (!detector)
        return;
    detector->reported = 0u;
    fcch_detector_disarm(detector);
}

int gsm_radio_fcch_detector_push(
    GsmRadioFcchDetector *detector,
    const GsmRadioFcchDetectorSample *sample,
    GsmRadioFcchObservation *observation)
{
    const GsmRadioFcchDetectorConfig *config;
    uint64_t energy;
    int64_t dot, cross;
    int32_t observed_step;
    int32_t residual;

    if (!detector || !sample || !observation)
        return 0;
    config = &detector->config;
    if (!sample->eligible || config->required_steps == 0u ||
        config->phase_tolerance_q4 < 0 || config->phase_tolerance_q4 > 8 ||
        config->min_energy == 0u || sample->i < INT16_MIN ||
        sample->i > INT16_MAX || sample->q < INT16_MIN ||
        sample->q > INT16_MAX) {
        detector->reported = 0u;
        fcch_detector_disarm(detector);
        return 0;
    }
    energy = (uint64_t)((int64_t)sample->i * sample->i) +
             (uint64_t)((int64_t)sample->q * sample->q);
    if (energy < config->min_energy) {
        detector->reported = 0u;
        fcch_detector_disarm(detector);
        return 0;
    }
    if (!detector->have_previous) {
        detector->reported = 0u;
        fcch_detector_seed(detector, sample);
        return 0;
    }
    if (detector->previous_air_qs > UINT64_MAX - 2u ||
        sample->air_qs != detector->previous_air_qs + 2u) {
        detector->reported = 0u;
        fcch_detector_disarm(detector);
        fcch_detector_seed(detector, sample);
        return 0;
    }
    dot = (int64_t)detector->previous_i * sample->i +
          (int64_t)detector->previous_q * sample->q;
    cross = (int64_t)detector->previous_i * sample->q -
            (int64_t)detector->previous_q * sample->i;
    observed_step = fcch_phase_nearest_q4(dot, cross);
    residual = fcch_phase_signed16(observed_step -
                                   config->expected_phase_step_q4);
    detector->previous_i = sample->i;
    detector->previous_q = sample->q;
    detector->previous_air_qs = sample->air_qs;
    if (residual < -config->phase_tolerance_q4 ||
        residual > config->phase_tolerance_q4) {
        detector->reported = 0u;
        fcch_detector_disarm(detector);
        fcch_detector_seed(detector, sample);
        return 0;
    }
    if (detector->reported)
        return 0;
    detector->residual_sum_q4 += residual;
    ++detector->valid_steps;
    if (detector->valid_steps < config->required_steps)
        return 0;
    observation->first_air_qs = detector->first_air_qs;
    observation->phase_residual_q4 =
        detector->residual_sum_q4 / (int32_t)detector->valid_steps;
    observation->confidence = detector->valid_steps;
    detector->reported = 1u;
    return 1;
}
