#include "machine/dsp_boot_radio.h"

#if DCT3_HAS_C54X
#include "gsm/l1/gsm_pch.h"
#include "machine/dsp_boot_radio_internal.h"

enum {
    OPEN_PHASE_RTC = 43956,
    BATCH_PHASE_RTC = 14500,
    FIRST_BLOCK_RTC = 394,
    FILTER_PRIME_BLOCKS = 7,
    CAPTURE_HANDOFF_BLOCK = 5,
    PAGE_SCAN_GUARD_FRAMES = 6,
    MAX_BATCHES = 13,
    FIRST_BATCH_SCORES = 0xb0 - 0x12,
    BATCH_SCORES = 0xb0 - 0x14,
    CLOSE_DELAY_RTC = 24,
    REPORT_DELAY_RTC = 144,
    OFFSET_BIAS = 0x0dd2
};

enum { IDLE, OPEN, RECEIVE, CLOSE, REPORT, CAPTURE_SETUP };

static uint64_t frame_edge_after(uint64_t origin, uint64_t rtc)
{
    return rtc + FRAME_RTC - (rtc - origin) % FRAME_RTC;
}

static uint32_t local_frame(const DspBootRadio *radio, uint64_t rtc)
{
    return (radio->rom4_clock_frame + (rtc - radio->rom4_clock_rtc) / FRAME_RTC) %
           GSM_FN_MODULUS;
}

static void schedule(DspBootRadio *radio, uint64_t rtc, unsigned setup_frames)
{
    DspBootRom4Candidates *scan = &radio->rom4_candidates;
    if (scan->cursor == DSP_BOOT_ROM4_CANDIDATE_COUNT || scan->channels[scan->cursor] == UINT16_MAX) {
        scan->phase = IDLE;
        scan->deadline = 0;
        return;
    }
    const uint64_t origin = radio->rom4_clock_rtc;
    uint64_t open = frame_edge_after(origin, rtc) + setup_frames * FRAME_RTC + OPEN_PHASE_RTC;
    /* The resident idle scheduler resumes acquisition six frames
     * after the paging phase in each broadcast multiframe. */
    const unsigned phase = local_frame(radio, open) % ROM4_FRAMES_PER_MULTIFRAME;
    const unsigned first = GSM_PCH_CCCH_BLOCK_STARTS[radio->paging_block] +
                           PAGE_SCAN_GUARD_FRAMES;
    if (phase < first)
        open += (uint64_t)(first - phase) * FRAME_RTC;
    scan->phase = CAPTURE_SETUP;
    scan->deadline = open - OPEN_PHASE_RTC - ROM4_BCCH_SETUP_LEAD;
}

bool dsp_boot_rom4_candidates_start(DspBootRadio *radio, uint64_t rtc,
                                    const uint16_t channels[DSP_BOOT_ROM4_CANDIDATE_COUNT])
{
    DspBootRom4Candidates *scan = &radio->rom4_candidates;
    if (!dsp_boot_radio_rom4_idle(radio) || radio->rom4_manual.phase ||
        radio->rom4_neighbour_sch.phase || radio->rom4_neighbour_bcch.phase ||
        scan->phase != IDLE || scan->completion_pending || !radio->rom4_clock_rtc ||
        channels[0] == UINT16_MAX)
        return false;
    for (unsigned i = 0; i < DSP_BOOT_ROM4_CANDIDATE_COUNT; ++i) {
        /* ARFCN zero is measured on dual-band firmware. The terminator is
         * 0xffff, as in the shared MDI candidate-list decoder. */
        if (channels[i] != UINT16_MAX && channels[i] > DSP_BOOT_ROM4_GSM900_CHANNELS)
            return false;
    }
    for (unsigned i = 0; i < DSP_BOOT_ROM4_CANDIDATE_COUNT; ++i)
        scan->channels[i] = channels[i];
    scan->cursor = 0;
    schedule(radio, rtc, 3);
    return true;
}

DspBootRadioAction dsp_boot_rom4_candidates_advance(DspBootRadio *radio, uint64_t rtc)
{
    DspBootRom4Candidates *scan = &radio->rom4_candidates;
    DspBootRadioAction action = { .rtc = rtc };
    switch (scan->phase) {
    case CAPTURE_SETUP:
        /* P04 latches the completed receive bank ahead of the frame edge. */
        scan->phase = OPEN;
        scan->deadline += ROM4_BCCH_SETUP_LEAD + OPEN_PHASE_RTC;
        action.op = DSP_BOOT_RADIO_ROM4_CAPTURE_SETUP;
        action.capture_port4 = 0x0834u;
        action.effect = (DspRadioRxEffect){
            .kind = DSP_RADIO_RX_TUNE,
            .channel = scan->channels[scan->cursor],
        };
        break;
    case OPEN:
        scan->estimator = (DspBootRom4CandidateEstimator){0};
        scan->qualify_tone = 0;
        scan->tone_confirmed = 0;
        scan->tone_correction = 0;
        for (unsigned i = 0; i < sizeof scan->history / sizeof scan->history[0]; ++i)
            scan->history[i] = 0;
        scan->batch_rtc = rtc + BATCH_PHASE_RTC;
        scan->first_batch_rtc = scan->batch_rtc;
        scan->batch_end = FIRST_BATCH_SCORES;
        scan->batches = 0;
        scan->start_frame = local_frame(radio, rtc);
        scan->phase = RECEIVE;
        scan->deadline = rtc + FIRST_BLOCK_RTC;
        radio->open = 1;
        action.op = DSP_BOOT_RADIO_OPEN;
        break;
    case RECEIVE:
        scan->deadline = rtc + BLOCK_RTC;
        action.op = DSP_BOOT_RADIO_ROM4_CANDIDATE_BLOCK;
        /* The resident's terminal P29 write arms the bank after five
         * blocks. The shared read path supplies the intervening underrun. */
        action.rom4_capture_handoff = rtc == scan->first_batch_rtc - BATCH_PHASE_RTC +
                                             FIRST_BLOCK_RTC + CAPTURE_HANDOFF_BLOCK * BLOCK_RTC;
        break;
    case CLOSE:
        scan->phase = REPORT;
        scan->deadline = rtc + REPORT_DELAY_RTC;
        radio->open = 0;
        action.op = DSP_BOOT_RADIO_CLOSE;
        action.effect = (DspRadioRxEffect){
            .kind = DSP_RADIO_RX_TUNE,
            .channel = radio->rom4_fcch.channel,
        };
        break;
    case REPORT:
    case IDLE:
        scan->deadline = 0;
        break;
    }
    return action;
}

void dsp_boot_rom4_candidates_observe(DspBootRadio *radio,
                                      DspBootRom4CandidateTone *tone,
                                      const DspBootRom4CandidateBlock *block)
{
    DspBootRom4Candidates *scan = &radio->rom4_candidates;
    if (!scan->qualify_tone) {
        const GsmRadioFcchDetectorConfig config = { 2, 1, 1u, 64u };
        *tone = (DspBootRom4CandidateTone){0};
        gsm_radio_fcch_detector_init(&tone->detector, &config);
        scan->qualify_tone = true;
    }
    if (scan->tone_confirmed)
        return;
    if (block->first_qs == UINT64_MAX) {
        tone->have_pending_i = false;
        gsm_radio_fcch_detector_reset(&tone->detector);
        return;
    }
    for (unsigned word = 0; word < DSP_BOOT_RX_WORDS; ++word) {
        const uint64_t qs = block->first_qs + word;
        const uint16_t raw = block->samples[word];
        const int16_t value = (int16_t)(raw < 0x8000u ? raw : (int32_t)raw - 65536);
        if ((word + block->first_is_q) % 2u == 0u) {
            tone->pending_i = value;
            tone->pending_i_qs = qs;
            tone->have_pending_i = true;
            continue;
        }
        if (!tone->have_pending_i || tone->pending_i_qs + 1u != qs)
            continue;
        tone->have_pending_i = false;
        const GsmRadioFcchDetectorSample sample = {tone->pending_i, value, tone->pending_i_qs, 1u};
        GsmRadioFcchObservation observation;
        if (!gsm_radio_fcch_detector_push(&tone->detector, &sample, &observation))
            continue;
        const uint64_t origin_rtc = scan->first_batch_rtc - BATCH_PHASE_RTC - OPEN_PHASE_RTC;
        const uint64_t origin_qs = origin_rtc / GSM_QS_PER_MCU_CYCLE;
        /* The detector timestamps I. The serial receiver has the first
         * complete pair on Q. Use that edge relative to the slot compare
         * or a tone starting at the boundary lands in the prior frame. */
        const uint64_t pair_qs = observation.first_air_qs + 1u;
        if (pair_qs >= origin_qs && pair_qs - origin_qs <= UINT16_MAX) {
            scan->tone_correction = (uint16_t)(pair_qs - origin_qs);
            scan->tone_confirmed = true;
            return;
        }
    }
}

void dsp_boot_rom4_candidates_samples(DspBootRadio *radio, uint64_t rtc,
                                      const int16_t filtered[DSP_BOOT_ROM4_FCCH_FILTERED_WORDS])
{
    DspBootRom4Candidates *scan = &radio->rom4_candidates;
    DspBootRom4CandidateEstimator *estimator = &scan->estimator;
    const uint64_t first_measurement = scan->first_batch_rtc - BATCH_PHASE_RTC +
                                       FIRST_BLOCK_RTC + FILTER_PRIME_BLOCKS * BLOCK_RTC;
    if (rtc < first_measurement)
        return;
    const int16_t dc_i = (int16_t)((scan->dc[0] + 32776) / 16 - 2048);
    const int16_t dc_q = (int16_t)((scan->dc[1] + 32776) / 16 - 2048);
    dsp_boot_rom4_candidate_push(estimator, dsp_boot_rom4_fcch_measure(filtered, dc_i, dc_q));
    if (rtc < scan->batch_rtc)
        return;
    while (estimator->block_index < scan->batch_end && dsp_boot_rom4_candidate_consume(estimator))
        ;
    if (estimator->block_index < scan->batch_end)
        return;

    ++scan->batches;
    const bool acquired = scan->qualify_tone ? scan->tone_confirmed : estimator->saw_signal;
    if ((acquired && !estimator->quiet_remaining) || scan->batches == MAX_BATCHES) {
        scan->phase = CLOSE;
        scan->deadline = rtc + CLOSE_DELAY_RTC;
        scan->report_frame = local_frame(radio, rtc);
    } else {
        scan->batch_end += BATCH_SCORES;
        scan->batch_rtc = scan->first_batch_rtc + (scan->batches + 1u) * FRAME_RTC;
    }
}

bool dsp_boot_rom4_candidates_report(const DspBootRadio *radio, uint8_t report[10])
{
    const DspBootRom4Candidates *scan = &radio->rom4_candidates;
    if (scan->phase != REPORT || scan->deadline)
        return false;
    const DspBootRom4CandidateEstimator *estimator = &scan->estimator;
    const bool found = scan->qualify_tone ? scan->tone_confirmed
        : estimator->saw_signal && estimator->above_threshold < 500u;
    const uint16_t correction = scan->tone_confirmed ? scan->tone_correction
        : (uint16_t)((estimator->peak_index << 5) + OFFSET_BIAS);
    const uint32_t frame = scan->start_frame;
    const uint16_t channel = scan->channels[scan->cursor];
    const unsigned age = (scan->report_frame + GSM_FN_MODULUS - frame) % GSM_FN_MODULUS;
    report[0] = !found;
    report[1] = (uint8_t)(frame >> 16);
    report[2] = (uint8_t)(frame >> 8);
    report[3] = (uint8_t)frame;
    report[4] = (uint8_t)(channel >> 8);
    report[5] = (uint8_t)channel;
    report[6] = (uint8_t)(correction >> 8);
    report[7] = (uint8_t)correction;
    report[8] = 0;
    report[9] = age <= 27u;
    return true;
}

#ifdef DSP54_TEST_HOOKS
bool dsp_boot_rom4_candidate_timing_contract_test(void)
{
    /* One eighth-turn per complex sample. The first complete pair falls
     * on a frame edge. An earlier power peak must not set the FCCH time. */
    const int16_t wave[] = {3252,0, 2300,2300, 0,3252, -2300,2300,
                            -3252,0, -2300,-2300, 0,-3252, 2300,-2300};
    const uint64_t origin = 100u * GSM_QS_PER_FRAME + 1u;
    DspBootRadio radio = {0};
    DspBootRom4Candidates *c = &radio.rom4_candidates;
    c->phase = REPORT;
    c->channels[0] = 1;
    c->estimator.peak_index = 991;
    c->estimator.saw_signal = 1;
    c->first_batch_rtc = origin * GSM_QS_PER_MCU_CYCLE + BATCH_PHASE_RTC + OPEN_PHASE_RTC;
    DspBootRom4CandidateTone tone = {0};
    DspBootRom4CandidateBlock block = { .first_qs = UINT64_MAX };
    uint8_t report[10];
    dsp_boot_rom4_candidates_observe(&radio, &tone, &block);
    if (!dsp_boot_rom4_candidates_report(&radio, report) || report[0] != 1u)
        return false;
    block.first_qs = origin + 8u * GSM_QS_PER_FRAME - 1u;
    for (unsigned i = 0; i < DSP_BOOT_RX_WORDS; ++i)
        block.samples[i] = (uint16_t)wave[i % 16u];
    for (unsigned n = 0; n < 5; ++n) {
        dsp_boot_rom4_candidates_observe(&radio, &tone, &block);
        block.first_qs += DSP_BOOT_RX_WORDS;
    }
    return dsp_boot_rom4_candidates_report(&radio, report) && !report[0] &&
           ((unsigned)report[6] * 256u + report[7]) == 8u * GSM_QS_PER_FRAME;
}
#endif

void dsp_boot_rom4_candidates_posted(DspBootRadio *radio, uint64_t rtc)
{
    radio->rom4_candidates.qualify_tone = 0;
    radio->rom4_candidates.tone_confirmed = 0;
    radio->rom4_candidates.tone_correction = 0;
    ++radio->rom4_candidates.cursor;
    schedule(radio, rtc, 2);
    radio->rom4_candidates.completion_pending = radio->rom4_candidates.phase == IDLE;
}

bool dsp_boot_rom4_candidates_valid(const DspBootRadio *radio)
{
    const DspBootRom4Candidates *scan = &radio->rom4_candidates;
    const DspBootRom4CandidateEstimator *estimator = &scan->estimator;
    return scan->phase <= CAPTURE_SETUP && scan->cursor <= DSP_BOOT_ROM4_CANDIDATE_COUNT &&
           (!scan->phase || scan->cursor < DSP_BOOT_ROM4_CANDIDATE_COUNT) &&
           (!scan->phase || dsp_boot_radio_rom4_idle(radio)) &&
           (scan->phase == REPORT || !!scan->deadline == !!scan->phase) &&
           scan->start_frame < GSM_FN_MODULUS && scan->report_frame < GSM_FN_MODULUS &&
           scan->batches <= MAX_BATCHES && scan->completion_pending <= 1 &&
           (!scan->completion_pending || scan->phase == IDLE) &&
           scan->qualify_tone <= 1u && scan->tone_confirmed <= scan->qualify_tone &&
           (!scan->qualify_tone || scan->phase) &&
           (scan->tone_confirmed || !scan->tone_correction) &&
           estimator->read < DSP_BOOT_ROM4_FCCH_RX_BLOCKS &&
           estimator->write < DSP_BOOT_ROM4_FCCH_RX_BLOCKS &&
           estimator->power_old < DSP_BOOT_ROM4_FCCH_RX_BLOCKS &&
           estimator->lag_head < DSP_BOOT_FCCH_METRIC_BLOCKS &&
           estimator->primed <= DSP_BOOT_FCCH_METRIC_BLOCKS + 1u &&
           estimator->saw_signal <= 1;
}
#endif
