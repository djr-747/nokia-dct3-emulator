#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* TMPDIR-aware tmpfile replacement: same repo idiom as dsp54_test_tmpfile
 * in tests/dsp54_bridge_test_common.h. Bare tmpfile() pins /tmp, where
 * quota (EDQUOT) silently shortens captures into content-mismatch failures.
 * Try $TMPDIR, then worktree-local tmp/, then /tmp. */
static FILE *fcch_tmpfile(void)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    char path[1024];
    unsigned i;
    int fd = -1;

    if (tmpdir && *tmpdir &&
        snprintf(path, sizeof path, "%s/fcch-XXXXXX",
                 tmpdir) < (int)sizeof path)
        fd = mkstemp(path);
    for (i = 0u; fd < 0 && i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, sizeof path, "%s/fcch-XXXXXX",
                     fixed_dirs[i]) < (int)sizeof path)
            fd = mkstemp(path);
    }
    if (fd < 0)
        return NULL;
    if (unlink(path) != 0) {
        close(fd);
        return NULL;
    }
    {
        FILE *f = fdopen(fd, "w+");
        if (!f)
            close(fd);
        return f;
    }
}

#include "hw/cobba/cobba.h"
#include "hw/cobba/cobba_rf_fcch.h"

static CobbaRfSampleResult sample_make(uint64_t qs, char lane,
                                       int16_t value, uint16_t arfcn,
                                       uint32_t block, uint32_t epoch)
{
    CobbaRfSampleResult sample;

    memset(&sample, 0, sizeof sample);
    sample.source_qs = qs;
    sample.source_block = block;
    sample.capture_epoch = epoch;
    sample.capture_index = UINT32_MAX;
    sample.source_arfcn = arfcn;
    sample.arfcn = arfcn;
    sample.value = (uint16_t)value;
    sample.status = COBBA_RF_SAMPLE_STATUS_PROVENANCE |
                    COBBA_RF_SAMPLE_STATUS_FIFO;
    sample.reason = COBBA_RF_SAMPLE_REASON_FIFO;
    sample.source = COBBA_RF_SAMPLE_SOURCE_FIFO;
    sample.burst = 'F';
    sample.lane = lane;
    return sample;
}

static void test_eligibility_first_failure_reasons(void)
{
    CobbaRfSampleResult sample = sample_make(100u, 'I', 1000, 1u, 3u, 4u);

    assert(cobba_rf_fcch_sample_eligibility_reason(&sample) ==
           COBBA_RF_FCCH_ELIGIBILITY_NONE);
    assert(strcmp(cobba_rf_fcch_eligibility_reason_name(
                      COBBA_RF_FCCH_ELIGIBILITY_NONE), "none") == 0);

    sample.status = COBBA_RF_SAMPLE_STATUS_FIFO;
    sample.status |= COBBA_RF_SAMPLE_STATUS_RX_CLOSED;
    assert(cobba_rf_fcch_sample_eligibility_reason(&sample) ==
           COBBA_RF_FCCH_ELIGIBILITY_PROVENANCE);
    sample.status = COBBA_RF_SAMPLE_STATUS_PROVENANCE |
                    COBBA_RF_SAMPLE_STATUS_RX_CLOSED;
    assert(cobba_rf_fcch_sample_eligibility_reason(&sample) ==
           COBBA_RF_FCCH_ELIGIBILITY_RX_CLOSED);

    sample.status = COBBA_RF_SAMPLE_STATUS_PROVENANCE |
                    COBBA_RF_SAMPLE_STATUS_UNDERRUN;
    assert(cobba_rf_fcch_sample_eligibility_reason(&sample) ==
           COBBA_RF_FCCH_ELIGIBILITY_UNDERRUN);

    sample.status = COBBA_RF_SAMPLE_STATUS_PROVENANCE |
                    COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC;
    sample.source = COBBA_RF_SAMPLE_SOURCE_DIAGNOSTIC;
    assert(cobba_rf_fcch_sample_eligibility_reason(&sample) ==
           COBBA_RF_FCCH_ELIGIBILITY_DIAGNOSTIC_OR_DIRECT);
    sample.status = COBBA_RF_SAMPLE_STATUS_PROVENANCE |
                    COBBA_RF_SAMPLE_STATUS_DIRECT;
    sample.source = COBBA_RF_SAMPLE_SOURCE_DIRECT;
    assert(cobba_rf_fcch_sample_eligibility_reason(&sample) ==
           COBBA_RF_FCCH_ELIGIBILITY_DIAGNOSTIC_OR_DIRECT);

    sample = sample_make(100u, 'I', 1000, 1u, 3u, 4u);
    sample.status |= COBBA_RF_SAMPLE_STATUS_FIFO_DROP;
    assert(cobba_rf_fcch_sample_eligibility_reason(&sample) ==
           COBBA_RF_FCCH_ELIGIBILITY_DROP_OR_GAP);

    sample = sample_make(UINT64_MAX, 'I', 1000, 1u, 3u, 4u);
    assert(cobba_rf_fcch_sample_eligibility_reason(&sample) ==
           COBBA_RF_FCCH_ELIGIBILITY_MISSING_QS);
    sample = sample_make(0u, 'I', 1000, 1u, 3u, 4u);
    sample.burst = 'P';
    assert(cobba_rf_fcch_sample_eligibility_reason(&sample) ==
           COBBA_RF_FCCH_ELIGIBILITY_MISSING_QS);

    sample = sample_make(100u, 'I', 1000, 1u, 3u, 4u);
    sample.source_arfcn = 1024u;
    assert(cobba_rf_fcch_sample_eligibility_reason(&sample) ==
           COBBA_RF_FCCH_ELIGIBILITY_INVALID_ARFCN);
    sample.source_arfcn = 2u;
    assert(cobba_rf_fcch_sample_eligibility_reason(&sample) ==
           COBBA_RF_FCCH_ELIGIBILITY_INVALID_ARFCN);

    sample.source_arfcn = 1u;
    sample.lane = 'X';
    assert(cobba_rf_fcch_sample_eligibility_reason(&sample) ==
           COBBA_RF_FCCH_ELIGIBILITY_NON_IQ);
    assert(strcmp(cobba_rf_fcch_eligibility_reason_name(
                      COBBA_RF_FCCH_ELIGIBILITY_NON_IQ), "non-iq") == 0);
}

static int physical_span_covers(const CobbaRadioAcquisition *acquisition,
                                uint64_t first, uint64_t last,
                                uint64_t owner, uint32_t counter,
                                uint32_t stream, uint64_t reset,
                                uint16_t arfcn)
{
    return cobba_rf_physical_consumption_covers(
        acquisition, first, last, owner, counter, stream, reset, arfcn,
        COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO);
}

static void test_physical_consumption_contiguous_coverage(void)
{
    CobbaRadioAcquisition acquisition = { 0 };
    CobbaRadioFcchSignal *signal = &acquisition.fcch_signal;
    CobbaRfSampleResult sample;

    signal->owner_epoch = 7u;
    signal->counter_epoch = 11u;
    signal->detector_ready = 1u;
    acquisition.fcch_reset_generation = 13u;
    for (uint64_t qs = 100u; qs <= 105u; ++qs) {
        sample = sample_make(qs, (qs & 1u) ? 'Q' : 'I', 1000, 42u,
                             (uint32_t)(qs / 32u), 1u);
        cobba_rf_physical_consumption_observe(&acquisition, &sample);
    }
    assert(physical_span_covers(&acquisition, 100u, 105u, 7u, 11u, 11u,
                                13u, 42u));
    assert(physical_span_covers(&acquisition, 102u, 104u, 7u, 11u, 11u,
                                13u, 42u));
    assert(!physical_span_covers(&acquisition, 99u, 105u, 7u, 11u, 11u,
                                 13u, 42u));
    assert(!physical_span_covers(&acquisition, 100u, 106u, 7u, 11u, 11u,
                                 13u, 42u));
    assert(!physical_span_covers(&acquisition, 100u, 105u, 8u, 11u, 11u,
                                 13u, 42u));

    /* A source-coordinate gap retires the old interval and restarts at the
     * first new physical read. */
    sample = sample_make(107u, 'Q', 1000, 42u, 4u, 1u);
    cobba_rf_physical_consumption_observe(&acquisition, &sample);
    assert(!physical_span_covers(&acquisition, 100u, 105u, 7u, 11u, 11u,
                                 13u, 42u));
    assert(physical_span_covers(&acquisition, 107u, 107u, 7u, 11u, 11u,
                                13u, 42u));

    signal->counter_epoch = 12u;
    sample = sample_make(108u, 'I', 1000, 42u, 4u, 1u);
    cobba_rf_physical_consumption_observe(&acquisition, &sample);
    assert(!physical_span_covers(&acquisition, 107u, 108u, 7u, 11u, 11u,
                                 13u, 42u));
    assert(physical_span_covers(&acquisition, 108u, 108u, 7u, 12u, 12u,
                                13u, 42u));

    /* Capture replay and explicit source-gap records are not physical FIFO
     * consumption, and clear the prior span rather than extending it. */
    sample = sample_make(109u, 'Q', 1000, 42u, 4u, 1u);
    sample.source = COBBA_RF_SAMPLE_SOURCE_CAPTURE;
    sample.status |= COBBA_RF_SAMPLE_STATUS_CAPTURE;
    cobba_rf_physical_consumption_observe(&acquisition, &sample);
    assert(!physical_span_covers(&acquisition, 108u, 108u, 7u, 12u, 12u,
                                 13u, 42u));
    sample = sample_make(110u, 'I', 1000, 42u, 4u, 1u);
    sample.status |= COBBA_RF_SAMPLE_STATUS_CAPTURE;
    cobba_rf_physical_consumption_observe(&acquisition, &sample);
    assert(!physical_span_covers(&acquisition, 110u, 110u, 7u, 12u, 12u,
                                 13u, 42u));
    sample = sample_make(111u, 'I', 1000, 42u, 4u, 1u);
    sample.status |= COBBA_RF_SAMPLE_STATUS_SOURCE_GAP;
    cobba_rf_physical_consumption_observe(&acquisition, &sample);
    assert(!physical_span_covers(&acquisition, 110u, 110u, 7u, 12u, 12u,
                                 13u, 42u));
}

static void feed_fcch_continuous_at(
    CobbaRadioAcquisition *acquisition, uint64_t start_qs, uint16_t arfcn,
    uint32_t block, uint32_t epoch, uint32_t dropped,
    unsigned pair_count, unsigned phase_base,
    const CobbaRfFcchTraceCoordinate *coordinate)
{
    static const int16_t cosine[16] = {
        1000, 923, 707, 383, 0, -383, -707, -923,
        -1000, -923, -707, -383, 0, 383, 707, 923
    };
    static const int16_t sine[16] = {
        0, 383, 707, 923, 1000, 923, 707, 383,
        0, -383, -707, -923, -1000, -923, -707, -383
    };

    for (unsigned k = 0; k < pair_count; ++k) {
        int phase = (int)((2u * (phase_base + k)) & 15u);
        CobbaRfSampleResult i = sample_make(
            start_qs + 2u * k, 'I', cosine[phase], arfcn,
            block + (2u * k) / 32u, epoch);
        CobbaRfSampleResult q = sample_make(
            start_qs + 2u * k + 1u, 'Q', sine[phase], arfcn,
            block + (2u * k + 1u) / 32u, epoch);
        i.fifo_dropped = dropped;
        q.fifo_dropped = dropped;
        if (coordinate) {
            CobbaRfFcchTraceCoordinate i_coordinate = *coordinate;
            CobbaRfFcchTraceCoordinate q_coordinate = *coordinate;
            i_coordinate.air_qs = i.source_qs;
            q_coordinate.air_qs = q.source_qs;
            cobba_rf_fcch_feed_at(acquisition, &i, epoch, block,
                                  &i_coordinate);
            cobba_rf_fcch_feed_at(acquisition, &q, epoch, block,
                                  &q_coordinate);
        } else {
            cobba_rf_fcch_feed(acquisition, &i, epoch, block);
            cobba_rf_fcch_feed(acquisition, &q, epoch, block);
        }
    }
}

static void feed_fcch_at(
    CobbaRadioAcquisition *acquisition, uint64_t start_qs, uint16_t arfcn,
    uint32_t block, uint32_t epoch, uint32_t dropped,
    const CobbaRfFcchTraceCoordinate *coordinate)
{
    feed_fcch_continuous_at(acquisition, start_qs, arfcn, block, epoch,
                            dropped, 65u, 0u, coordinate);
}

static void feed_fcch(CobbaRadioAcquisition *acquisition,
                      uint64_t start_qs, uint16_t arfcn,
                      uint32_t block, uint32_t epoch, uint32_t dropped)
{
    feed_fcch_at(acquisition, start_qs, arfcn, block, epoch, dropped, NULL);
}

static void test_acquisition_reset_trace_coordinate(void)
{
    CobbaRadioAcquisition acquisition;
    CobbaRfFcchTraceCoordinate initial = {
        .host_cycle = 100u,
        .mono_cycles = 99u,
        .dsp_steps = 12u,
        .air_qs = 900u,
    };
    CobbaRfFcchTraceCoordinate reset = {
        .host_cycle = 950u,
        .mono_cycles = 949u,
        .dsp_steps = 123u,
        .air_qs = 5000u,
    };
    FILE *capture;
    int saved_stderr;
    char line[2048];
    int saw_reset = 0;
    int saw_candidate = 0;
    CobbaRfFcchTraceCoordinate candidate = {
        .host_cycle = 960u,
        .mono_cycles = 959u,
        .dsp_steps = 124u,
        .air_qs = 0u,
    };

    memset(&acquisition, 0, sizeof acquisition);
    acquisition.rpf = 5000;
    assert(setenv("DSP54_PRIVATE_OBS", "1", 1) == 0);
    assert(setenv("DSP54_FCCH_PHASE_TRACE", "1", 1) == 0);
    assert(setenv("DSP54_FCCH_PHASE_TRACE_AFTER", "900", 1) == 0);
    assert(setenv("DSP54_FCCH_PHASE_TRACE_UNTIL", "1000", 1) == 0);
    assert(setenv("DSP54_FCCH_PHASE_TRACE_MAX", "32", 1) == 0);

    capture = fcch_tmpfile();
    saved_stderr = capture ? dup(fileno(stderr)) : -1;
    assert(capture != NULL);
    assert(saved_stderr >= 0);
    assert(dup2(fileno(capture), fileno(stderr)) >= 0);

    /* The first reset is outside the late host window and must not emit. */
    cobba_rf_fcch_reset_at(&acquisition, &initial);
    assert(acquisition.fcch_reset_generation == 1u);
    feed_fcch(&acquisition, 1000u, 1u, 7u, 2u, 0u);
    assert(acquisition.fcch_signal.candidate_valid);
    assert(acquisition.fcch_reset_generation == 1u);

    /* The trace carries the live reset coordinate and the candidate identity
     * before the state is cleared; reset semantics remain a full retirement. */
    cobba_rf_fcch_reset_at(&acquisition, &reset);
    assert(acquisition.fcch_reset_generation == 2u);
    assert(!acquisition.fcch_signal.candidate_valid);
    assert(!acquisition.fcch_signal.anchor_valid);
    assert(cobba_rf_fcch_stream_epoch(&acquisition) == 2u);
    feed_fcch_at(&acquisition, 2000u, 1u, 7u, 2u, 0u, &candidate);
    assert(acquisition.fcch_reset_generation == 2u);
    fflush(stderr);
    assert(dup2(saved_stderr, fileno(stderr)) >= 0);
    close(saved_stderr);
    rewind(capture);
    while (fgets(line, sizeof line, capture) != NULL) {
        if (strstr(line, "event=detector-reset host=950") &&
            strstr(line, "mono=949 dsp=123 qs=1000 window=5000") &&
            strstr(line, "owner=1 counter=1 stream=1 arfcn=0001") &&
            strstr(line, "valid=1 physical=1 disposition=none failure=none reason=acquisition-reset"))
            saw_reset = 1;
        if (strstr(line, "event=candidate host=960") &&
            strstr(line, "mono=959 dsp=124 qs=2000 window=2129") &&
            strstr(line, "owner=2 counter=2 stream=2 arfcn=0001") &&
            strstr(line, "valid=1 physical=1 disposition=none failure=none reason=detector-candidate"))
            saw_candidate = 1;
    }
    fclose(capture);
    unsetenv("DSP54_PRIVATE_OBS");
    unsetenv("DSP54_FCCH_PHASE_TRACE");
    unsetenv("DSP54_FCCH_PHASE_TRACE_AFTER");
    unsetenv("DSP54_FCCH_PHASE_TRACE_UNTIL");
    unsetenv("DSP54_FCCH_PHASE_TRACE_MAX");

    assert(saw_reset);
    assert(saw_candidate);
    assert(acquisition.fcch_signal.candidate_valid);
    assert(!acquisition.fcch_signal.anchor_valid);
    assert(cobba_rf_fcch_stream_epoch(&acquisition) == 2u);
}

static void test_hidden_physical_block_feeds_once(void)
{
    CobbaRadioAcquisition acquisition = { 0 };
    CobbaRfSampleResult samples[32];
    uint64_t last_qs;

    for (unsigned i = 0; i < 32u; ++i)
        samples[i] = sample_make(1000u + i, (i & 1u) ? 'Q' : 'I',
                                 (int16_t)(i * 17u), 23u, 4u, 8u);
    assert(cobba_rf_fcch_feed_hidden_block(
        &acquisition, samples, 32u, 8u, 4u, NULL));
    assert(acquisition.fcch_signal.last_sample_valid);
    assert(acquisition.fcch_signal.last_sample_qs == 1031u);
    assert(acquisition.fcch_signal.hidden_feed_mask == UINT32_MAX);
    last_qs = acquisition.fcch_signal.last_sample_qs;
    /* The consumer sees the same original P27 record, but detector state is
     * not advanced a second time. */
    cobba_rf_fcch_feed(&acquisition, &samples[0], 8u, 4u);
    assert(acquisition.fcch_signal.last_sample_qs == last_qs);
    assert(acquisition.fcch_signal.hidden_feed_mask == (UINT32_MAX & ~1u));

    samples[31].source_arfcn++;
    cobba_rf_fcch_feed(&acquisition, &samples[31], 8u, 4u);
    assert(acquisition.fcch_signal.hidden_feed_mask == 0u);
    assert(!cobba_rf_fcch_feed_hidden_block(
        &acquisition, samples, 32u, 8u, 4u, NULL));
}

static void test_hidden_discard_requires_exact_identity(void)
{
    CobbaRadioAcquisition acquisition = { 0 };
    CobbaRfSampleResult samples[32];
    CobbaRadioFcchSignal *signal = &acquisition.fcch_signal;

    for (unsigned i = 0; i < 32u; ++i)
        samples[i] = sample_make(2000u + i, (i & 1u) ? 'Q' : 'I',
                                 (int16_t)(i * 13u), 7u, 20u, 9u);
    assert(cobba_rf_fcch_feed_hidden_block(
        &acquisition, samples, 32u, 9u, 20u, NULL));
    assert(!cobba_rf_fcch_retire_hidden_block(
        &acquisition, 2000u, 32u, 9u, 21u, signal->owner_epoch,
        signal->counter_epoch, 7u, COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO));
    assert(signal->hidden_feed_mask == UINT32_MAX);
    assert(cobba_rf_fcch_retire_hidden_block(
        &acquisition, 2000u, 32u, 9u, 20u, signal->owner_epoch,
        signal->counter_epoch, 7u, COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO));
    assert(signal->hidden_feed_mask == 0u);

    for (unsigned i = 0; i < 32u; ++i)
        samples[i] = sample_make(2032u + i, (i & 1u) ? 'Q' : 'I',
                                 (int16_t)(i * 11u), 7u, 21u, 9u);
    assert(cobba_rf_fcch_feed_hidden_block(
        &acquisition, samples, 32u, 9u, 21u, NULL));
    assert(signal->hidden_feed_first_qs == 2032u);
    assert(signal->hidden_feed_mask == UINT32_MAX);
}

static void test_fcch_reset_generation_wraps_nonzero(void)
{
    CobbaRadioAcquisition acquisition;

    memset(&acquisition, 0, sizeof acquisition);
    acquisition.fcch_reset_generation = UINT64_MAX;
    cobba_rf_fcch_reset(&acquisition);
    assert(acquisition.fcch_reset_generation == 1u);
    cobba_rf_fcch_tune_reset_at(&acquisition, NULL);
    assert(acquisition.fcch_reset_generation == 2u);
}

static void feed_quiet_range(CobbaRadioAcquisition *acquisition,
                             uint64_t first_qs, uint64_t end_qs,
                             uint64_t base_qs, uint16_t arfcn,
                             uint32_t base_block, uint32_t epoch)
{
    for (uint64_t qs = first_qs; qs < end_qs; ++qs) {
        char lane = ((qs - base_qs) & 1u) ? 'Q' : 'I';
        CobbaRfSampleResult sample = sample_make(
            qs, lane, lane == 'I' ? 1000 : 0, arfcn,
            base_block + (uint32_t)((qs - base_qs) / 32u), epoch);
        cobba_rf_fcch_feed(acquisition, &sample, epoch,
                           sample.source_block);
    }
}

static void feed_ineligible(CobbaRadioAcquisition *acquisition,
                            uint64_t qs, uint16_t arfcn,
                            uint32_t block, uint32_t epoch)
{
    CobbaRfSampleResult sample = sample_make(qs, 'I', 1000, arfcn,
                                             block, epoch);

    sample.source = COBBA_RF_SAMPLE_SOURCE_DIAGNOSTIC;
    sample.status = COBBA_RF_SAMPLE_STATUS_PROVENANCE |
                    COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC;
    sample.reason = COBBA_RF_SAMPLE_REASON_DISABLED;
    cobba_rf_fcch_feed(acquisition, &sample, epoch, block);
}

static void establish_anchor(CobbaRadioAcquisition *acquisition)
{
    memset(acquisition, 0, sizeof *acquisition);
    acquisition->rpf = 5000;
    cobba_rf_fcch_reset(acquisition);
    feed_fcch(acquisition, 1000u, 1u, 7u, 2u, 0u);
    feed_quiet_range(acquisition, 1130u, 51000u, 1000u, 1u, 7u, 2u);
    feed_fcch(acquisition, 51000u, 1u, 1569u, 2u, 0u);
    assert(acquisition->fcch_signal.anchor_valid);
}

static void establish_anchor_at(CobbaRadioAcquisition *acquisition,
                                uint64_t first_qs, uint16_t arfcn,
                                uint32_t epoch)
{
    uint64_t second_qs = first_qs + 50000u;
    uint32_t first_block = 7u;
    uint32_t second_block = first_block +
                            (uint32_t)((second_qs - first_qs) / 32u);

    memset(acquisition, 0, sizeof *acquisition);
    acquisition->rpf = 5000;
    cobba_rf_fcch_reset(acquisition);
    feed_fcch(acquisition, first_qs, arfcn, first_block, epoch, 0u);
    feed_quiet_range(acquisition, first_qs + 130u, second_qs,
                     first_qs, arfcn, first_block, epoch);
    feed_fcch(acquisition, second_qs, arfcn, second_block, epoch, 0u);
    assert(acquisition->fcch_signal.anchor_valid);
    assert(acquisition->fcch_signal.lattice_period_qs == 50000u);
}

static CobbaRfOwner owner_make(GsmBtsState *bts, CobbaRadio *radio,
                               CobbaHandset *handset,
                               CobbaObserverState *observer, int *bts_on,
                               uint32_t *phase_qs, uint64_t *emit_qs)
{
    CobbaRfOwner owner;

    memset(&owner, 0, sizeof owner);
    owner.bts = bts;
    owner.radio = radio;
    owner.handset = handset;
    owner.observer = observer;
    owner.bts_on = bts_on;
    owner.bts_phase_qs = phase_qs;
    owner.bts_emit_qs = emit_qs;
    return owner;
}

static void test_production_anchor_and_lattice(void)
{
    CobbaRadioAcquisition acquisition;

    memset(&acquisition, 0, sizeof acquisition);
    acquisition.rpf = 5000;
    cobba_rf_fcch_reset(&acquisition);
    /* The first physical detection is only a candidate.  It crosses several
     * normal 32-word blocks without being mistaken for a FIFO discontinuity. */
    feed_fcch(&acquisition, 1000u, 1u, 7u, 2u, 0u);
    assert(!acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.candidate_valid);
    assert(acquisition.fcch_signal.candidate_qs == 1000u);
    assert(acquisition.fcch_signal.candidate_residual_qs == 1000);
    assert(acquisition.fcch_signal.candidate_phase_residual_q4 == 0);

    /* The intervening physical words are present but non-FCCH.  They keep
     * qS/block continuity real while the pure detector rejects their phase. */
    feed_quiet_range(&acquisition, 1130u, 51000u, 1000u, 1u, 7u, 2u);

    /* A second continuous physical detection publishes the measured period. */
    feed_fcch(&acquisition, 51000u, 1u, 1569u, 2u, 0u);
    assert(acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.anchor_qs == 51000u);
    assert(acquisition.fcch_signal.lattice_period_qs == 50000u);
    assert(acquisition.fcch_signal.anchor_residual_qs == 1000);
    assert(acquisition.fcch_signal.anchor_phase_residual_q4 == 0);
    assert(acquisition.fcch_signal.owner_epoch == 1u);
    assert(acquisition.fcch_signal.anchor_owner_epoch == 1u);
    assert(acquisition.fcch_signal.anchor_counter_epoch == 1u);
    assert(acquisition.fcch_signal.anchor_stream_epoch == 1u);
    assert(cobba_rf_fcch_stream_epoch(&acquisition) == 1u);
    assert(acquisition.fcch_signal.last_sample_source_block > 1u);
}

static void test_one_observation_per_tone_episode(void)
{
    CobbaRadioAcquisition acquisition;

    memset(&acquisition, 0, sizeof acquisition);
    acquisition.rpf = 5000;
    cobba_rf_fcch_reset(&acquisition);

    /* One continuous tone spans four detector-sized windows.  The first
     * observation is the only candidate for the episode; +130/+260/+390 qS
     * are not allowed to overwrite its edge. */
    for (unsigned window = 0u; window < 4u; ++window) {
        uint64_t start_qs = 7445000u + 130u * window;
        uint32_t block = 52088u + 4u * window;
        feed_fcch_continuous_at(&acquisition, start_qs, 1u, block, 2u, 0u,
                                65u, 65u * window, NULL);
        assert(acquisition.fcch_signal.candidate_valid);
        assert(!acquisition.fcch_signal.anchor_valid);
        assert(acquisition.fcch_signal.candidate_qs == 7445000u);
    }

    /* A signal break lets the detector re-arm; the next physical FCCH edge
     * is 50,000 qS later and completes the measured lattice. */
    feed_fcch(&acquisition, 7495000u, 1u, 53650u, 2u, 0u);
    assert(acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.anchor_qs == 7495000u);
    assert(acquisition.fcch_signal.lattice_period_qs == 50000u);
    assert(acquisition.fcch_signal.candidate_qs == 7495000u);
}

static void test_source_and_continuity_invalidation(void)
{
    CobbaRadioAcquisition acquisition;
    CobbaRfSampleResult sample;

    memset(&acquisition, 0, sizeof acquisition);
    cobba_rf_fcch_reset(&acquisition);
    sample = sample_make(100u, 'I', 1000, 1u, 3u, 4u);
    sample.source = COBBA_RF_SAMPLE_SOURCE_DIRECT;
    sample.status = COBBA_RF_SAMPLE_STATUS_PROVENANCE |
                    COBBA_RF_SAMPLE_STATUS_DIRECT;
    cobba_rf_fcch_feed(&acquisition, &sample, 4u, 3u);
    assert(!acquisition.fcch_signal.pending_valid);
    assert(!acquisition.fcch_signal.anchor_valid);

    /* A scan word is provenance-tagged but untimed (P/qS=0), so it cannot
     * seed the production detector. */
    sample = sample_make(0u, 'I', 1000, 1u, 3u, 4u);
    sample.burst = 'P';
    cobba_rf_fcch_feed(&acquisition, &sample, 4u, 3u);
    assert(!acquisition.fcch_signal.pending_valid);
    assert(!acquisition.fcch_signal.anchor_valid);

    sample = sample_make(100u, 'I', 1000, 1u, 3u, 4u);
    cobba_rf_fcch_feed(&acquisition, &sample, 4u, 3u);
    sample = sample_make(102u, 'Q', 0, 1u, 3u, 4u);
    cobba_rf_fcch_feed(&acquisition, &sample, 4u, 3u);
    assert(acquisition.fcch_signal.pending_valid);
    assert(acquisition.fcch_signal.pending_lane == 'Q');

    sample = sample_make(200u, 'I', 1000, 1u, 3u, 4u);
    cobba_rf_fcch_feed(&acquisition, &sample, 4u, 3u);
    sample = sample_make(201u, 'Q', 0, 2u, 3u, 4u);
    cobba_rf_fcch_feed(&acquisition, &sample, 4u, 3u);
    assert(acquisition.fcch_signal.pending_valid);
    assert(acquisition.fcch_signal.pending_lane == 'Q');
    assert(acquisition.fcch_signal.anchor_arfcn == 0xFFFFu);
}

static void test_positional_residual_reseeds_candidate(void)
{
    CobbaRadioAcquisition acquisition;

    memset(&acquisition, 0, sizeof acquisition);
    acquisition.rpf = 5000;
    cobba_rf_fcch_reset(&acquisition);
    feed_fcch(&acquisition, 1000u, 1u, 7u, 4u, 0u);
    assert(acquisition.fcch_signal.candidate_valid);
    assert(acquisition.fcch_signal.candidate_residual_qs == 1000);

    /* Keep the source physically continuous, but move the second detector
     * result to a different frame-origin residual.  It must reseed rather
     * than publish a period from incompatible positional evidence. */
    feed_quiet_range(&acquisition, 1130u, 51500u, 1000u, 1u, 7u, 4u);
    feed_fcch(&acquisition, 51500u, 1u, 1585u, 4u, 0u);
    assert(!acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.candidate_valid);
    assert(acquisition.fcch_signal.candidate_qs == 51500u);
    assert(acquisition.fcch_signal.candidate_residual_qs == 1500);
    assert(acquisition.fcch_signal.lattice_period_qs == 0u);
}

static void test_period_conflict_isolation_and_multiples(void)
{
    CobbaRadioAcquisition acquisition;
    CobbaRfSampleResult rebind;

    /* One non-multiple edge is staged, not allowed to erase the trusted
     * lattice; a later old-lattice edge (two periods from the anchor) clears
     * that staged conflict. */
    establish_anchor(&acquisition);
    feed_quiet_range(&acquisition, 51130u, 102000u, 51000u, 1u,
                     1569u, 2u);
    feed_fcch(&acquisition, 102000u, 1u, 3162u, 2u, 0u);
    assert(acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.anchor_qs == 51000u);
    assert(acquisition.fcch_signal.lattice_period_qs == 50000u);
    assert(acquisition.fcch_signal.conflict_valid);
    assert(acquisition.fcch_signal.conflict_qs == 102000u);

    feed_quiet_range(&acquisition, 102130u, 151000u, 102000u, 1u,
                     3162u, 2u);
    feed_fcch(&acquisition, 151000u, 1u, 4693u, 2u, 0u);
    assert(acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.anchor_qs == 151000u);
    assert(acquisition.fcch_signal.lattice_period_qs == 50000u);
    assert(!acquisition.fcch_signal.conflict_valid);

    /* A three-period observation is also a phase-consistent missed
     * detection; the measured period remains unchanged. */
    establish_anchor(&acquisition);
    feed_quiet_range(&acquisition, 51130u, 201000u, 51000u, 1u,
                     1569u, 2u);
    feed_fcch(&acquisition, 201000u, 1u, 6250u, 2u, 0u);
    assert(acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.anchor_qs == 201000u);
    assert(acquisition.fcch_signal.lattice_period_qs == 50000u);
    assert(!acquisition.fcch_signal.conflict_valid);

    /* A transport/source rebind clears an incomplete replacement and the
     * trusted lattice through the existing authoritative invalidation path. */
    establish_anchor(&acquisition);
    feed_quiet_range(&acquisition, 51130u, 102000u, 51000u, 1u,
                     1569u, 2u);
    feed_fcch(&acquisition, 102000u, 1u, 3162u, 2u, 0u);
    assert(acquisition.fcch_signal.conflict_valid);
    rebind = sample_make(102130u, 'I', 1000, 2u, 3166u, 2u);
    cobba_rf_fcch_feed(&acquisition, &rebind, 2u, 3166u);
    assert(!acquisition.fcch_signal.conflict_valid);
    assert(!acquisition.fcch_signal.anchor_valid);

    /* A confidence mismatch cannot promote a new period. */
    establish_anchor(&acquisition);
    feed_quiet_range(&acquisition, 51130u, 102000u, 51000u, 1u,
                     1569u, 2u);
    feed_fcch(&acquisition, 102000u, 1u, 3162u, 2u, 0u);
    assert(acquisition.fcch_signal.conflict_valid);
    acquisition.fcch_signal.conflict_confidence = UINT32_MAX;
    feed_quiet_range(&acquisition, 102130u, 142000u, 102000u, 1u,
                     3162u, 2u);
    feed_fcch(&acquisition, 142000u, 1u, 4412u, 2u, 0u);
    assert(!acquisition.fcch_signal.conflict_valid);
    assert(acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.lattice_period_qs == 50000u);

    /* Delivery gaps and explicit acquisition reset clear only the staged
     * replacement before it can be promoted. */
    establish_anchor(&acquisition);
    feed_quiet_range(&acquisition, 51130u, 102000u, 51000u, 1u,
                     1569u, 2u);
    feed_fcch(&acquisition, 102000u, 1u, 3162u, 2u, 0u);
    assert(acquisition.fcch_signal.conflict_valid);
    feed_ineligible(&acquisition, 102130u, 1u, 3166u, 2u);
    assert(!acquisition.fcch_signal.conflict_valid);
    cobba_rf_fcch_reset(&acquisition);
    assert(!acquisition.fcch_signal.conflict_valid);
    assert(!acquisition.fcch_signal.anchor_valid);
}

static void test_period_conflict_requires_equal_intervals(void)
{
    CobbaRadioAcquisition acquisition;

    establish_anchor(&acquisition);

    /* A->B is a 55k conflicting interval.  B->C is 110k, so it is not an
     * independently matching 55k interval and must remain untrusted. */
    feed_quiet_range(&acquisition, 51130u, 106000u, 51000u, 1u,
                     1569u, 2u);
    feed_fcch(&acquisition, 106000u, 1u, 3287u, 2u, 0u);
    assert(acquisition.fcch_signal.anchor_qs == 51000u);
    assert(acquisition.fcch_signal.lattice_period_qs == 50000u);
    assert(acquisition.fcch_signal.conflict_valid);
    assert(acquisition.fcch_signal.conflict_qs == 106000u);
    assert(acquisition.fcch_signal.conflict_period_qs == 55000u);

    feed_quiet_range(&acquisition, 106130u, 216000u, 106000u, 1u,
                     3287u, 2u);
    feed_fcch(&acquisition, 216000u, 1u, 6724u, 2u, 0u);
    assert(acquisition.fcch_signal.anchor_qs == 51000u);
    assert(acquisition.fcch_signal.lattice_period_qs == 50000u);
    assert(acquisition.fcch_signal.conflict_valid);
    assert(acquisition.fcch_signal.conflict_qs == 216000u);
    assert(acquisition.fcch_signal.conflict_period_qs == 110000u);

    /* A subsequent 55k mismatch restages the candidate; the next equal
     * 55k interval then provides the required independent confirmation. */
    feed_quiet_range(&acquisition, 216130u, 271000u, 216000u, 1u,
                     6724u, 2u);
    feed_fcch(&acquisition, 271000u, 1u, 8442u, 2u, 0u);
    assert(acquisition.fcch_signal.anchor_qs == 51000u);
    assert(acquisition.fcch_signal.lattice_period_qs == 50000u);
    assert(acquisition.fcch_signal.conflict_qs == 271000u);
    assert(acquisition.fcch_signal.conflict_period_qs == 55000u);

    feed_quiet_range(&acquisition, 271130u, 326000u, 271000u, 1u,
                     8442u, 2u);
    feed_fcch(&acquisition, 326000u, 1u, 10160u, 2u, 0u);
    assert(acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.anchor_qs == 326000u);
    assert(acquisition.fcch_signal.lattice_period_qs == 55000u);
    assert(!acquisition.fcch_signal.conflict_valid);
}

static void test_candidate_survives_delivery_gaps(void)
{
    CobbaRadioAcquisition acquisition;
    uint32_t stream_epoch;

    memset(&acquisition, 0, sizeof acquisition);
    acquisition.rpf = 5000;
    cobba_rf_fcch_reset(&acquisition);
    feed_fcch(&acquisition, 1000u, 1u, 7u, 4u, 0u);
    assert(acquisition.fcch_signal.candidate_valid);
    stream_epoch = cobba_rf_fcch_stream_epoch(&acquisition);

    /* Repeated diagnostic/ineligible delivery is a run reset, not a new
     * acquisition.  It must not synthesize qS continuity or exhaust trace
     * rows while the candidate waits for a clean physical FCCH. */
    for (unsigned n = 0u; n < 10000u; ++n)
        feed_ineligible(&acquisition, 2000u + n, 1u, 100u + n, 4u);
    assert(acquisition.fcch_signal.candidate_valid);
    assert(acquisition.fcch_signal.candidate_qs == 1000u);
    assert(!acquisition.fcch_signal.anchor_valid);
    assert(cobba_rf_fcch_stream_epoch(&acquisition) == stream_epoch);
    assert(!acquisition.fcch_signal.pending_valid);
    assert(!acquisition.fcch_signal.last_sample_valid);

    /* The clean run starts at its own first I word; only the preserved
     * candidate may pair with the later detector result. */
    feed_fcch(&acquisition, 51000u, 1u, 1569u, 4u, 0u);
    assert(acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.anchor_qs == 51000u);
    assert(acquisition.fcch_signal.lattice_period_qs == 50000u);
    assert(cobba_rf_fcch_stream_epoch(&acquisition) == stream_epoch);
}

static void test_retune_and_drop_invalidate_period_candidate(void)
{
    CobbaRadioAcquisition acquisition;
    CobbaRfSampleResult sample;
    uint32_t stream_epoch;

    memset(&acquisition, 0, sizeof acquisition);
    acquisition.rpf = 5000;
    cobba_rf_fcch_reset(&acquisition);
    feed_fcch(&acquisition, 1000u, 1u, 7u, 4u, 0u);
    assert(acquisition.fcch_signal.candidate_valid);
    assert(!acquisition.fcch_signal.anchor_valid);

    /* A retune starts a new counter/provenance run; it cannot complete the
     * previous ARFCN's pending period. */
    feed_fcch(&acquisition, 51000u, 2u, 12u, 4u, 0u);
    assert(acquisition.fcch_signal.candidate_valid);
    assert(acquisition.fcch_signal.candidate_arfcn == 2u);
    assert(!acquisition.fcch_signal.anchor_valid);
    stream_epoch = cobba_rf_fcch_stream_epoch(&acquisition);
    assert(stream_epoch >= 2u);

    /* A FIFO drop resets only delivery continuity; the candidate and stable
     * stream epoch remain eligible for a later clean physical FCCH. */
    sample = sample_make(51230u, 'I', 1000, 2u, 16u, 4u);
    sample.fifo_dropped = 1u;
    cobba_rf_fcch_feed(&acquisition, &sample, 4u, 16u);
    assert(acquisition.fcch_signal.candidate_valid);
    assert(acquisition.fcch_signal.candidate_qs == 51000u);
    assert(!acquisition.fcch_signal.anchor_valid);
    assert(cobba_rf_fcch_stream_epoch(&acquisition) == stream_epoch);

    feed_fcch(&acquisition, 101000u, 2u, 2800u, 4u, 1u);
    assert(acquisition.fcch_signal.candidate_valid);
    assert(acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.lattice_period_qs == 50000u);
    assert(acquisition.fcch_signal.last_sample_qs == 101129u);

    /* An authoritative air-coordinate rollback is a true rebind and retires
     * both the candidate and the confirmed lattice. */
    sample = sample_make(90000u, 'I', 1000, 2u, 3000u, 4u);
    sample.fifo_dropped = 1u;
    cobba_rf_fcch_feed(&acquisition, &sample, 4u, 3000u);
    assert(!acquisition.fcch_signal.candidate_valid);
    assert(!acquisition.fcch_signal.anchor_valid);
    assert(cobba_rf_fcch_stream_epoch(&acquisition) != stream_epoch);

    /* An explicit acquisition reset is the full retirement boundary. */
    cobba_rf_fcch_reset(&acquisition);
    assert(!acquisition.fcch_signal.candidate_valid);
    assert(!acquisition.fcch_signal.anchor_valid);
    assert(cobba_rf_fcch_stream_epoch(&acquisition) != stream_epoch);
}

static void test_tune_holdover_and_multi_period_projection(void)
{
    CobbaRadioAcquisition acquisition;
    GsmBtsState bts;
    CobbaRadio radio;
    CobbaHandset handset;
    CobbaObserverState observer;
    CobbaRfOwner owner;
    CobbaRfFcchPhaseAnchor anchor;
    CobbaRfPhaseRequest request;
    CobbaRfPhaseProjection projection;
    CobbaRfFcchPhaseQueryFailure failure;
    CobbaRfSampleResult sample;
    CobbaRfFcchTraceCoordinate coordinate = { 0 };
    uint64_t emit_qs = 0u;
    uint32_t phase_qs = 0u;
    int bts_on = 1;
    uint32_t old_stream;
    uint64_t reset_generation;

    establish_anchor_at(&acquisition, 4706u, 1u, 9u);
    reset_generation = acquisition.fcch_reset_generation;
    assert(reset_generation != 0u);
    old_stream = cobba_rf_fcch_stream_epoch(&acquisition);
    cobba_rf_fcch_tune_reset_at(&acquisition, &coordinate);
    assert(acquisition.fcch_reset_generation == reset_generation + 1u);
    assert(!acquisition.fcch_signal.anchor_valid);
    assert(!acquisition.fcch_signal.candidate_valid);
    assert(acquisition.fcch_signal.holdover_valid);
    assert(acquisition.fcch_signal.holdover_anchor_qs == 54706u);
    assert(acquisition.fcch_signal.holdover_period_qs == 50000u);
    assert(acquisition.fcch_signal.holdover_arfcn == 1u);
    assert(acquisition.fcch_signal.holdover_source ==
           COBBA_RF_SAMPLE_SOURCE_FIFO);
    assert(acquisition.fcch_signal.holdover_last_source_qs == 54835u);
    assert(acquisition.fcch_signal.holdover_validation_owner_epoch == 0u);
    assert(acquisition.fcch_signal.holdover_validation_counter_epoch == 0u);
    assert(cobba_rf_fcch_stream_epoch(&acquisition) != old_stream);

    memset(&bts, 0, sizeof bts);
    memset(&radio, 0, sizeof radio);
    memset(&handset, 0, sizeof handset);
    memset(&observer, 0, sizeof observer);
    radio.acquisition = acquisition;
    bts.clock.qs = 100000u;
    owner = owner_make(&bts, &radio, &handset, &observer, &bts_on,
                       &phase_qs, &emit_qs);

    /* A scan/return query for another channel cannot consume holdover, but
     * the held physical lattice remains available for the eventual return. */
    assert(!cobba_rf_fcch_phase_query_ex(
        &owner, 104706u, 2u, &anchor, &request, &projection, &failure));
    assert(failure == COBBA_RF_FCCH_PHASE_QUERY_FAILURE_IDENTITY_EPOCH);
    assert(acquisition.fcch_signal.holdover_valid);
    /* A tuner reset preserves measured evidence but not its current-return
     * validation.  No query may consume it before a new physical sample. */
    assert(!cobba_rf_fcch_phase_query(&owner, 104706u, 1u, &anchor,
                                      &request, &projection));
    sample = sample_make(60000u, 'I', 1000, 1u, 2000u, 9u);
    cobba_rf_fcch_feed(&radio.acquisition, &sample, 9u, 2000u);
    assert(radio.acquisition.fcch_signal.holdover_validation_owner_epoch ==
           radio.acquisition.fcch_signal.owner_epoch);
    assert(radio.acquisition.fcch_signal.holdover_validation_counter_epoch ==
           radio.acquisition.fcch_signal.counter_epoch);
    assert(cobba_rf_fcch_phase_query(&owner, 104706u, 1u, &anchor,
                                     &request, &projection));
    assert(projection.valid);
    assert(projection.projected_qs == 104706u);
    assert(projection.delta_qs == 0);
    assert(anchor.fcch_period_qs == 50000u);
    assert(anchor.valid_until_qs == UINT64_MAX);
    assert(!cobba_rf_fcch_phase_query_ex(
        &owner, 104706u, 2u, &anchor, &request, &projection, &failure));
    assert(failure == COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_ARFCN);

    /* Retuning the active acquisition again does not destroy the same
     * physical lattice; rolling multiple measured periods remains valid. */
    cobba_rf_fcch_tune_reset_at(&radio.acquisition, &coordinate);
    assert(radio.acquisition.fcch_reset_generation == reset_generation + 2u);
    owner.radio = &radio;
    assert(!cobba_rf_fcch_phase_query(&owner, 204706u, 1u, &anchor,
                                      &request, &projection));
    sample = sample_make(160000u, 'I', 1000, 1u, 5000u, 9u);
    cobba_rf_fcch_feed(&radio.acquisition, &sample, 9u, 5000u);
    assert(cobba_rf_fcch_phase_query(&owner, 204706u, 1u, &anchor,
                                     &request, &projection));
    assert(projection.valid);
    assert(projection.projected_qs == 204706u);
    assert(projection.delta_qs == 0);
    cobba_rf_fcch_reset(&radio.acquisition);
    assert(!cobba_rf_fcch_phase_query_ex(
        &owner, 304706u, 1u, &anchor, &request, &projection, &failure));
    assert(failure ==
           COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NO_ANCHOR_HOLDOVER);
}

static void test_holdover_source_type_switch(void)
{
    CobbaRadioAcquisition acquisition;
    CobbaRfSampleResult sample;
    CobbaRfFcchTraceCoordinate coordinate = { 0 };

    establish_anchor_at(&acquisition, 4706u, 1u, 16u);
    cobba_rf_fcch_tune_reset_at(&acquisition, &coordinate);
    sample = sample_make(60000u, 'I', 1000, 1u, 2000u, 16u);
    sample.source = COBBA_RF_SAMPLE_SOURCE_CAPTURE;
    sample.status = COBBA_RF_SAMPLE_STATUS_PROVENANCE |
                    COBBA_RF_SAMPLE_STATUS_CAPTURE;
    cobba_rf_fcch_feed(&acquisition, &sample, 16u, 2000u);
    assert(!acquisition.fcch_signal.holdover_valid);
    assert(acquisition.fcch_signal.holdover_validation_owner_epoch == 0u);
    assert(acquisition.fcch_signal.holdover_validation_counter_epoch == 0u);
}

static void test_holdover_survives_isolated_conflict(void)
{
    CobbaRadioAcquisition acquisition;
    CobbaRfFcchTraceCoordinate coordinate = { 0 };

    establish_anchor_at(&acquisition, 4706u, 1u, 17u);
    cobba_rf_fcch_tune_reset_at(&acquisition, &coordinate);
    feed_fcch(&acquisition, 100000u, 1u, 4000u, 17u, 0u);
    assert(!acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.holdover_valid);
    assert(acquisition.fcch_signal.holdover_period_qs == 50000u);
    assert(acquisition.fcch_signal.conflict_valid);

    /* The next edge is the old held lattice, despite the isolated late
     * candidate.  It restores the old period and drops only the conflict. */
    feed_quiet_range(&acquisition, 100130u, 104706u, 100000u, 1u,
                     4000u, 17u);
    feed_fcch(&acquisition, 104706u, 1u, 4147u, 17u, 0u);
    assert(acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.anchor_qs == 104706u);
    assert(acquisition.fcch_signal.lattice_period_qs == 50000u);
    assert(acquisition.fcch_signal.holdover_valid);
    assert(acquisition.fcch_signal.holdover_period_qs == 50000u);
    assert(!acquisition.fcch_signal.conflict_valid);
}

static void test_holdover_invalidation_boundaries(void)
{
    CobbaRadioAcquisition acquisition;
    CobbaRfSampleResult sample;
    CobbaRfFcchTraceCoordinate coordinate = { 0 };

    /* A physical source rebind retires holdover immediately. */
    establish_anchor_at(&acquisition, 4706u, 1u, 10u);
    cobba_rf_fcch_tune_reset_at(&acquisition, &coordinate);
    sample = sample_make(60000u, 'I', 1000, 2u, 2000u, 10u);
    cobba_rf_fcch_feed(&acquisition, &sample, 10u, 2000u);
    assert(!acquisition.fcch_signal.holdover_valid);

    /* A source-coordinate rollback is equally authoritative, even when the
     * ARFCN and FIFO source type still match. */
    establish_anchor_at(&acquisition, 4706u, 1u, 11u);
    cobba_rf_fcch_tune_reset_at(&acquisition, &coordinate);
    sample = sample_make(50000u, 'I', 1000, 1u, 2000u, 11u);
    cobba_rf_fcch_feed(&acquisition, &sample, 11u, 2000u);
    assert(!acquisition.fcch_signal.holdover_valid);

    /* A single conflicting interval is insufficient to replace the cached
     * lattice.  The second matching edge below confirms the new period. */
    establish_anchor_at(&acquisition, 4706u, 1u, 12u);
    cobba_rf_fcch_tune_reset_at(&acquisition, &coordinate);
    feed_fcch(&acquisition, 109706u, 1u, 4303u, 12u, 0u);
    assert(!acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.holdover_valid);
    assert(acquisition.fcch_signal.holdover_period_qs == 50000u);
    assert(acquisition.fcch_signal.conflict_valid);
    feed_quiet_range(&acquisition, 109836u, 164706u, 109706u, 1u,
                     4303u, 12u);
    feed_fcch(&acquisition, 164706u, 1u, 6021u, 12u, 0u);
    assert(acquisition.fcch_signal.anchor_valid);
    assert(acquisition.fcch_signal.lattice_period_qs == 55000u);
    assert(acquisition.fcch_signal.holdover_valid);
    assert(acquisition.fcch_signal.holdover_period_qs == 55000u);

    /* Only the explicit global/source reset retires the held record without
     * needing a new physical sample. */
    establish_anchor_at(&acquisition, 4706u, 1u, 13u);
    cobba_rf_fcch_tune_reset_at(&acquisition, &coordinate);
    assert(acquisition.fcch_signal.holdover_valid);
    cobba_rf_fcch_reset(&acquisition);
    assert(!acquisition.fcch_signal.holdover_valid);

    /* Epoch wrap cannot preserve evidence under a reused identity. */
    establish_anchor_at(&acquisition, 4706u, 1u, 14u);
    acquisition.fcch_signal.owner_epoch = UINT64_MAX;
    cobba_rf_fcch_tune_reset_at(&acquisition, &coordinate);
    assert(!acquisition.fcch_signal.holdover_valid);
    establish_anchor_at(&acquisition, 4706u, 1u, 15u);
    acquisition.fcch_signal.counter_epoch = UINT32_MAX;
    cobba_rf_fcch_tune_reset_at(&acquisition, &coordinate);
    assert(!acquisition.fcch_signal.holdover_valid);
}

static void test_holdover_producer_validation(void)
{
    CobbaRadioAcquisition acquisition;
    GsmBtsState bts;
    CobbaRadio radio;
    CobbaHandset handset;
    CobbaObserverState observer;
    CobbaRfOwner owner;
    CobbaRfFcchPhaseAnchor anchor;
    CobbaRfPhaseRequest request;
    CobbaRfPhaseProjection projection;
    uint64_t emit_qs = 0u;
    uint32_t phase_qs = 0u;
    int bts_on = 1;
    uint64_t owner_epoch;
    uint32_t counter_epoch;
    uint32_t fifo_count_before;
    uint64_t clock_before;

    establish_anchor(&acquisition);
    cobba_rf_fcch_tune_reset_at(&acquisition, NULL);
    owner_epoch = acquisition.fcch_signal.owner_epoch;
    counter_epoch = acquisition.fcch_signal.counter_epoch;

    memset(&bts, 0, sizeof bts);
    memset(&radio, 0, sizeof radio);
    memset(&handset, 0, sizeof handset);
    memset(&observer, 0, sizeof observer);
    radio.acquisition = acquisition;
    bts.clock.qs = 90000u;
    owner = owner_make(&bts, &radio, &handset, &observer, &bts_on,
                       &phase_qs, &emit_qs);
    fifo_count_before = handset.fifo_count;
    clock_before = bts.clock.qs;

    /* The producer's first complete block is the new P03 origin.  It is
     * later than the retained physical floor but remains unconsumed, so the
     * phase request at word zero is still valid. */
    assert(cobba_rf_fcch_validate_physical_source(
        &radio.acquisition, COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO, 1u,
        8219706u, owner_epoch, counter_epoch));
    assert(radio.acquisition.fcch_signal.holdover_validation_owner_epoch ==
           owner_epoch);
    assert(radio.acquisition.fcch_signal.holdover_validation_counter_epoch ==
           counter_epoch);
    assert(cobba_rf_fcch_phase_query(&owner, 8219706u, 1u, &anchor,
                                     &request, &projection));
    assert(projection.valid);
    assert(handset.fifo_count == fifo_count_before);
    assert(bts.clock.qs == clock_before);

    /* Each rejected provenance identity retires the held lattice.  Rebuild a
     * fresh holdover between cases so the checks are independent. */
    for (unsigned kind = 0u; kind < 8u; ++kind) {
        CobbaRadioAcquisition wrong;
        uint64_t wrong_owner;
        uint32_t wrong_counter;
        uint64_t source_qs;
        uint16_t source_arfcn = 1u;
        CobbaRfFcchPhysicalSource source =
            COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO;

        establish_anchor(&wrong);
        cobba_rf_fcch_tune_reset_at(&wrong, NULL);
        wrong_owner = wrong.fcch_signal.owner_epoch;
        wrong_counter = wrong.fcch_signal.counter_epoch;
        source_qs = wrong.fcch_signal.holdover_last_source_qs + 32u;
        if (kind == 0u)
            source_qs = wrong.fcch_signal.holdover_last_source_qs;
        else if (kind == 1u)
            source_qs = wrong.fcch_signal.holdover_last_source_qs - 1u;
        else if (kind == 2u)
            source = COBBA_RF_FCCH_PHYSICAL_SOURCE_CAPTURE;
        else if (kind == 3u)
            source_arfcn = 2u;
        else if (kind == 4u)
            wrong_owner += 1u;
        else if (kind == 5u)
            source_qs = UINT64_MAX - 30u;
        else if (kind == 6u)
            wrong_owner = UINT64_MAX;
        else
            wrong_counter = UINT32_MAX;
        assert(!cobba_rf_fcch_validate_physical_source(
            &wrong, source, source_arfcn, source_qs,
            wrong_owner, kind == 4u ? wrong_counter + 1u : wrong_counter));
        assert(!wrong.fcch_signal.holdover_valid);
    }
}

static void test_source_window_is_production_only(void)
{
    GsmBtsState bts;
    CobbaRadio radio;
    CobbaHandset handset;
    CobbaObserverState observer;
    CobbaRfOwner owner;
    uint64_t emit_qs = 900u;
    uint64_t window_qs;
    uint64_t current_qs;
    uint32_t phase_qs = 3u;
    int bts_on = 1;

    memset(&bts, 0, sizeof bts);
    memset(&radio, 0, sizeof radio);
    memset(&handset, 0, sizeof handset);
    memset(&observer, 0, sizeof observer);
    bts.clock.qs = 1000u;
    owner = owner_make(&bts, &radio, &handset, &observer, &bts_on,
                       &phase_qs, &emit_qs);

    /* start=968; phase 3 would expose Q at 971, so the normal producer backs
     * up to 967 and the physical 32-word window begins at air qS 970. */
    assert(cobba_rf_fcch_source_window_qs(&owner, 32u, &window_qs,
                                          &current_qs));
    assert(current_qs == 1003u);
    assert(window_qs == 970u);

    /* The query is invariant to observer/source-contiguous state. */
    observer.source_contig_on = 1;
    handset.source_seeded = 1;
    radio.acquisition.sch_capture_armed = 0;
    emit_qs = 900u;
    assert(cobba_rf_fcch_source_window_qs(&owner, 32u, &window_qs,
                                          &current_qs));
    assert(window_qs == 970u);

    /* Once that diagnostic mode would preserve the seeded lagging cursor,
     * production phase math refuses to predict a different source. */
    radio.acquisition.sch_capture_armed = 1;
    assert(!cobba_rf_fcch_source_window_qs(&owner, 32u, &window_qs,
                                           &current_qs));

    radio.acquisition.sch_capture_armed = 0;
    radio.capture_active = 1;
    assert(!cobba_rf_fcch_source_window_qs(&owner, 32u, &window_qs,
                                           &current_qs));
}

static void test_phase_query_epoch_and_expiry(void)
{
    GsmBtsState bts;
    CobbaRadio radio;
    CobbaHandset handset;
    CobbaObserverState observer;
    CobbaRfOwner owner;
    CobbaRfFcchPhaseAnchor anchor;
    CobbaRfPhaseRequest request;
    CobbaRfPhaseProjection projection;
    CobbaRfSampleResult gap;
    uint64_t emit_qs = 900u;
    uint32_t phase_qs = 3u;
    int bts_on = 1;

    memset(&bts, 0, sizeof bts);
    memset(&radio, 0, sizeof radio);
    memset(&handset, 0, sizeof handset);
    memset(&observer, 0, sizeof observer);
    bts.clock.qs = 1000u;
    establish_anchor(&radio.acquisition);
    {
        uint32_t stream_epoch = cobba_rf_fcch_stream_epoch(
            &radio.acquisition);
        uint64_t reset_generation =
            radio.acquisition.fcch_reset_generation;
        uint64_t anchor_qs = radio.acquisition.fcch_signal.anchor_qs;
        uint64_t period_qs = radio.acquisition.fcch_signal.lattice_period_qs;

        /* A monotonic FIFO-drop/capture-epoch handoff is a transport gap,
         * not an acquisition rebind.  The first word reports the drop and
         * the following word proves the new capture epoch can resume without
         * retiring the confirmed lattice. */
        gap = sample_make(60000u, 'I', 1000, 1u, 2000u, 3u);
        gap.fifo_dropped = 1u;
        cobba_rf_fcch_feed(&radio.acquisition, &gap, 3u, 2000u);
        gap = sample_make(60001u, 'Q', 0, 1u, 2000u, 3u);
        gap.fifo_dropped = 1u;
        cobba_rf_fcch_feed(&radio.acquisition, &gap, 3u, 2000u);
        assert(radio.acquisition.fcch_signal.anchor_valid);
        assert(radio.acquisition.fcch_signal.anchor_qs == anchor_qs);
        assert(radio.acquisition.fcch_signal.lattice_period_qs == period_qs);
        assert(cobba_rf_fcch_stream_epoch(&radio.acquisition) == stream_epoch);
        assert(radio.acquisition.fcch_reset_generation == reset_generation);

        /* Receiver-off/diagnostic delivery gaps reset only the current run;
         * the already confirmed lattice remains queryable. */
        for (unsigned n = 0u; n < 64u; ++n)
            feed_ineligible(&radio.acquisition, 60000u + n, 1u,
                            2000u + n, 2u);
        assert(radio.acquisition.fcch_signal.anchor_valid);
        assert(radio.acquisition.fcch_signal.anchor_qs == anchor_qs);
        assert(radio.acquisition.fcch_signal.lattice_period_qs == period_qs);
        assert(cobba_rf_fcch_stream_epoch(&radio.acquisition) == stream_epoch);
        assert(radio.acquisition.fcch_reset_generation == reset_generation);
    }
    owner = owner_make(&bts, &radio, &handset, &observer, &bts_on,
                       &phase_qs, &emit_qs);

    assert(cobba_rf_fcch_phase_query(&owner, 51000u, 1u, &anchor,
                                     &request, &projection));
    assert(projection.valid);
    assert(anchor.stream_epoch ==
           cobba_rf_fcch_stream_epoch(&radio.acquisition));
    assert(anchor.fcch_period_qs == 50000u);
    assert(anchor.residual_qs == 1000);
    /* The production adapter retains exactly two measured periods. */
    assert(anchor.valid_until_qs == 151000u);

    radio.capture_active = 1;
    assert(!cobba_rf_fcch_phase_query(&owner, 51000u, 1u, &anchor,
                                      &request, &projection));
    radio.capture_active = 0;

    observer.source_contig_on = 1;
    handset.source_seeded = 1;
    radio.acquisition.sch_capture_armed = 1;
    assert(!cobba_rf_fcch_phase_query(&owner, 51000u, 1u, &anchor,
                                      &request, &projection));
    radio.acquisition.sch_capture_armed = 0;

    assert(!cobba_rf_fcch_phase_query(&owner, 151001u, 1u, &anchor,
                                      &request, &projection));
    assert(projection.status == COBBA_RF_PHASE_STALE);

    /* Reset retires the stable stream epoch and therefore the anchor. */
    cobba_rf_fcch_reset(&radio.acquisition);
    assert(!radio.acquisition.fcch_signal.anchor_valid);
    assert(!cobba_rf_fcch_phase_query(&owner, 51000u, 1u, &anchor,
                                      &request, &projection));
}

static void test_phase_query_failure_reason_table(void)
{
    enum Case {
        CASE_INPUT, CASE_SOURCE_UNAVAILABLE, CASE_NO_ANCHOR, CASE_EPOCH,
        CASE_ARFCN, CASE_SOURCE_FLOOR, CASE_PERIOD, CASE_OVERFLOW,
        CASE_PROJECTION, CASE_VALIDITY
    };
    static const struct {
        enum Case scenario;
        CobbaRfFcchPhaseQueryFailure expected;
    } cases[] = {
        { CASE_INPUT, COBBA_RF_FCCH_PHASE_QUERY_FAILURE_INPUT },
        { CASE_SOURCE_UNAVAILABLE,
          COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_UNAVAILABLE },
        { CASE_NO_ANCHOR, COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NO_ANCHOR_HOLDOVER },
        { CASE_EPOCH, COBBA_RF_FCCH_PHASE_QUERY_FAILURE_IDENTITY_EPOCH },
        { CASE_ARFCN, COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_ARFCN },
        { CASE_SOURCE_FLOOR,
          COBBA_RF_FCCH_PHASE_QUERY_FAILURE_REQUEST_SOURCE_FLOOR },
        { CASE_PERIOD, COBBA_RF_FCCH_PHASE_QUERY_FAILURE_PERIOD },
        { CASE_OVERFLOW, COBBA_RF_FCCH_PHASE_QUERY_FAILURE_OVERFLOW },
        { CASE_PROJECTION, COBBA_RF_FCCH_PHASE_QUERY_FAILURE_PROJECTION },
        { CASE_VALIDITY, COBBA_RF_FCCH_PHASE_QUERY_FAILURE_VALIDITY_EXPIRY },
    };

    for (unsigned i = 0u; i < sizeof cases / sizeof cases[0]; ++i) {
        CobbaRadioAcquisition acquisition;
        GsmBtsState bts = { 0 };
        CobbaRadio radio = { 0 };
        CobbaHandset handset = { 0 };
        CobbaObserverState observer = { 0 };
        CobbaRfOwner owner;
        CobbaRfFcchPhaseAnchor anchor;
        CobbaRfPhaseRequest request;
        CobbaRfPhaseProjection projection;
        CobbaRfFcchPhaseQueryFailure failure =
            COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NONE;
        uint64_t emit_qs = 0u;
        uint32_t phase_qs = 0u;
        int bts_on = 1;
        uint64_t request_qs = 104706u;
        uint16_t request_arfcn = 1u;

        establish_anchor_at(&acquisition, 4706u, 1u, 9u);
        radio.acquisition = acquisition;
        owner = owner_make(&bts, &radio, &handset, &observer, &bts_on,
                           &phase_qs, &emit_qs);
        switch (cases[i].scenario) {
        case CASE_INPUT:
            break;
        case CASE_SOURCE_UNAVAILABLE:
            radio.capture_active = 1u;
            break;
        case CASE_NO_ANCHOR:
            cobba_rf_fcch_reset(&radio.acquisition);
            break;
        case CASE_EPOCH:
            cobba_rf_fcch_tune_reset_at(&radio.acquisition, NULL);
            break;
        case CASE_ARFCN:
            request_arfcn = 2u;
            break;
        case CASE_SOURCE_FLOOR:
        case CASE_PERIOD:
            cobba_rf_fcch_tune_reset_at(&radio.acquisition, NULL);
            {
                CobbaRfSampleResult sample =
                    sample_make(60000u, 'I', 1000, 1u, 9u, 2000u);
                cobba_rf_fcch_feed(&radio.acquisition, &sample, 9u, 2000u);
            }
            if (cases[i].scenario == CASE_SOURCE_FLOOR)
                request_qs = 60000u;
            else
                radio.acquisition.fcch_signal.holdover_period_qs = 0u;
            break;
        case CASE_OVERFLOW:
            radio.acquisition.fcch_signal.anchor_qs = UINT64_MAX - 100u;
            radio.acquisition.fcch_signal.lattice_period_qs = 100u;
            break;
        case CASE_PROJECTION:
            radio.acquisition.fcch_signal.anchor_confidence = 0u;
            break;
        case CASE_VALIDITY:
            request_qs = 154707u;
            break;
        }
        {
            int query_ok;
            if (cases[i].scenario == CASE_INPUT)
                query_ok = cobba_rf_fcch_phase_query_ex(
                NULL, request_qs, request_arfcn, &anchor, &request,
                &projection, &failure);
            else
                query_ok = cobba_rf_fcch_phase_query_ex(
                &owner, request_qs, request_arfcn, &anchor, &request,
                &projection, &failure);
            assert(!query_ok);
        }
        assert(failure == cases[i].expected);
        assert(strcmp(cobba_rf_fcch_phase_query_failure_name(failure),
                      "unknown") != 0);
    }
}

int main(void)
{
    test_acquisition_reset_trace_coordinate();
    test_hidden_physical_block_feeds_once();
    test_hidden_discard_requires_exact_identity();
    test_fcch_reset_generation_wraps_nonzero();
    test_eligibility_first_failure_reasons();
    test_physical_consumption_contiguous_coverage();
    test_production_anchor_and_lattice();
    test_one_observation_per_tone_episode();
    test_source_and_continuity_invalidation();
    test_positional_residual_reseeds_candidate();
    test_period_conflict_isolation_and_multiples();
    test_period_conflict_requires_equal_intervals();
    test_candidate_survives_delivery_gaps();
    test_retune_and_drop_invalidate_period_candidate();
    test_tune_holdover_and_multi_period_projection();
    test_holdover_source_type_switch();
    test_holdover_producer_validation();
    test_holdover_survives_isolated_conflict();
    test_holdover_invalidation_boundaries();
    test_source_window_is_production_only();
    test_phase_query_epoch_and_expiry();
    test_phase_query_failure_reason_table();
    return 0;
}
