/* Pure signal-domain FCCH window recognizer.
 *
 * The detector has no radio, counter, or capture state.  The bridge supplies
 * canonical signed I/Q pairs and their monotonically spaced air coordinate.
 */
#ifndef GSM_RADIO_FCCH_DETECTOR_H
#define GSM_RADIO_FCCH_DETECTOR_H

#include <stdint.h>

typedef struct GsmRadioFcchDetectorConfig {
    /* Phase units are sixteenths of a turn per complex sample. */
    int32_t expected_phase_step_q4;
    int32_t phase_tolerance_q4;
    uint64_t min_energy;
    uint16_t required_steps;
} GsmRadioFcchDetectorConfig;

typedef struct GsmRadioFcchDetectorSample {
    int32_t i;
    int32_t q;
    uint64_t air_qs;
    uint8_t eligible;
} GsmRadioFcchDetectorSample;

typedef struct GsmRadioFcchObservation {
    uint64_t first_air_qs;
    int32_t phase_residual_q4;
    uint16_t confidence;
} GsmRadioFcchObservation;

typedef struct GsmRadioFcchDetector {
    GsmRadioFcchDetectorConfig config;
    int32_t previous_i;
    int32_t previous_q;
    uint64_t previous_air_qs;
    uint64_t first_air_qs;
    int32_t residual_sum_q4;
    uint16_t valid_steps;
    uint8_t have_previous;
    uint8_t reported;
} GsmRadioFcchDetector;

void gsm_radio_fcch_detector_init(
    GsmRadioFcchDetector *detector,
    const GsmRadioFcchDetectorConfig *config);

void gsm_radio_fcch_detector_reset(GsmRadioFcchDetector *detector);

/* Returns nonzero exactly when this sample completes a recognized window. */
int gsm_radio_fcch_detector_push(
    GsmRadioFcchDetector *detector,
    const GsmRadioFcchDetectorSample *sample,
    GsmRadioFcchObservation *observation);

#endif
