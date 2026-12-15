#ifndef DCT3_DSP_BOOT_ROM4_CANDIDATE_H
#define DCT3_DSP_BOOT_ROM4_CANDIDATE_H

#include "gsm/radio/gsm_radio_fcch_detector.h"
#include "machine/dsp_boot_rom4_fcch.h"

enum { DSP_BOOT_ROM4_CANDIDATE_COUNT = 40 };

typedef struct DspBootRom4CandidateBlock {
    uint16_t samples[32];
    uint64_t first_qs;
    uint8_t first_is_q;
} DspBootRom4CandidateBlock;

typedef struct DspBootRom4Candidates {
    DspBootRom4CandidateEstimator estimator;
    uint64_t deadline;
    uint64_t batch_rtc;
    uint64_t first_batch_rtc;
    uint32_t start_frame;
    uint32_t report_frame;
    uint16_t channels[DSP_BOOT_ROM4_CANDIDATE_COUNT];
    int16_t history[16];
    int16_t dc[2];
    uint16_t batch_end;
    uint8_t cursor;
    uint8_t phase;
    uint8_t batches;
    uint8_t completion_pending;
    uint16_t tone_correction;
    uint8_t qualify_tone;
    uint8_t tone_confirmed;
} DspBootRom4Candidates;

typedef struct DspBootRom4CandidateTone {
    GsmRadioFcchDetector detector;
    uint64_t pending_i_qs;
    int16_t pending_i;
    uint8_t have_pending_i;
} DspBootRom4CandidateTone;

struct DspBootRadio;
struct DspBootRadioAction;
bool dsp_boot_rom4_candidates_start(struct DspBootRadio *radio, uint64_t rtc,
                                    const uint16_t channels[DSP_BOOT_ROM4_CANDIDATE_COUNT]);
struct DspBootRadioAction dsp_boot_rom4_candidates_advance(struct DspBootRadio *radio,
                                                           uint64_t rtc);
void dsp_boot_rom4_candidates_samples(struct DspBootRadio *radio, uint64_t rtc,
                                      const int16_t filtered[DSP_BOOT_ROM4_FCCH_FILTERED_WORDS]);
void dsp_boot_rom4_candidates_observe(struct DspBootRadio *radio,
                                     DspBootRom4CandidateTone *tone,
                                     const DspBootRom4CandidateBlock *block);
bool dsp_boot_rom4_candidates_report(const struct DspBootRadio *radio, uint8_t report[10]);
void dsp_boot_rom4_candidates_posted(struct DspBootRadio *radio, uint64_t rtc);
bool dsp_boot_rom4_candidates_valid(const struct DspBootRadio *radio);

#endif
