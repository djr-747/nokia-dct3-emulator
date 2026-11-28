#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* TMPDIR-aware tmpfile replacement: same repo idiom as dsp54_test_tmpfile
 * in tests/dsp54_bridge_test_common.h. Bare tmpfile() pins /tmp, where
 * quota (EDQUOT) silently shortens captures into content-mismatch failures.
 * Try $TMPDIR, then worktree-local tmp/, then /tmp. */
static FILE *rf_join_tmpfile(void)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    char path[1024];
    unsigned i;
    int fd = -1;

    if (tmpdir && *tmpdir &&
        snprintf(path, sizeof path, "%s/rf-join-XXXXXX",
                 tmpdir) < (int)sizeof path)
        fd = mkstemp(path);
    for (i = 0u; fd < 0 && i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, sizeof path, "%s/rf-join-XXXXXX",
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
#include <sys/wait.h>

#include "harness/diagnostics/dsp54_rf_signal_join.h"

static unsigned failures;

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
        ++failures; \
    } \
} while (0)

static Dsp54RfSignalJoinRequest request_base(void)
{
    Dsp54RfSignalJoinRequest request = {
        .owner_epoch = 9u,
        .counter_epoch = 4u,
        .fifo_generation = 17u,
        .request_mono = 1000u,
        .request_host_cycle = 150u,
        .requested_arfcn = 0x123u,
        .kind = DSP54_RF_SIGNAL_JOIN_REQUEST_PA09_COMPARE,
    };
    return request;
}

static Dsp54RfSignalJoinProducer producer_base(void)
{
    Dsp54RfSignalJoinProducer producer = {
        .owner_epoch = 9u,
        .counter_epoch = 4u,
        .fifo_generation = 17u,
        .source_qs = 4999u,
        .source_arfcn = 0x123u,
        .read_arfcn = 0x123u,
        .source_fn = 3u,
        .source_pos = 4999u,
        .producer_mono = 1004u,
        .lane = 'I',
        .physical = 1u,
    };
    return producer;
}

static Dsp54RfSignalJoinSample sample_base(uint64_t qs, char lane)
{
    Dsp54RfSignalJoinSample sample = {
        .owner_epoch = 9u,
        .counter_epoch = 4u,
        .fifo_generation = 17u,
        .source_qs = qs,
        .source_arfcn = 0x123u,
        .read_arfcn = 0x123u,
        .source_fn = 3u + (uint32_t)(qs / 5000u),
        .source_pos = (uint32_t)(qs % 5000u),
        .lane = lane,
        .physical = 1u,
    };
    return sample;
}

static void test_exact_and_frame_boundary(void)
{
    Dsp54RfSignalJoin join;
    Dsp54RfSignalJoinRequest request = request_base();
    Dsp54RfSignalJoinProducer producer = producer_base();
    Dsp54RfSignalJoinSample sample;
    Dsp54RfSignalJoinResult result;

    dsp54_rf_signal_join_init(&join);
    result = dsp54_rf_signal_join_request(&join, &request);
    CHECK(result.valid);
    result = dsp54_rf_signal_join_producer(&join, &producer);
    CHECK(result.valid);
    /* Crossing 5000-qS is valid: qS is an absolute source coordinate, not a
     * modulo-frame cursor. */
    sample = sample_base(4999u, 'I');
    result = dsp54_rf_signal_join_sample(&join, &sample);
    CHECK(result.valid);
    sample = sample_base(5000u, 'Q');
    result = dsp54_rf_signal_join_sample(&join, &sample);
    CHECK(result.valid);
    sample = sample_base(5001u, 'I');
    result = dsp54_rf_signal_join_sample(&join, &sample);
    CHECK(result.valid);
    CHECK(result.projection.sample_count == 3u);
    CHECK(result.projection.first_source_qs == 4999u);
    CHECK(result.projection.last_source_qs == 5001u);
    CHECK(result.projection.first_lane == 'I');
    CHECK(result.projection.last_lane == 'I');
    CHECK(result.projection.request.request_mono == 1000u);
    CHECK(result.projection.producer.producer_mono == 1004u);
}

static void test_inclusive_host_cycle_window(void)
{
    CHECK(dsp54_rf_signal_join_in_window(0u, NULL, NULL));
    CHECK(dsp54_rf_signal_join_in_window(100u, "100", "200"));
    CHECK(dsp54_rf_signal_join_in_window(150u, "100", "200"));
    CHECK(dsp54_rf_signal_join_in_window(200u, "100", "200"));
    CHECK(!dsp54_rf_signal_join_in_window(99u, "100", "200"));
    CHECK(!dsp54_rf_signal_join_in_window(201u, "100", "200"));
    CHECK(dsp54_rf_signal_join_in_window(0x100u, "0x100", NULL));

    /* Explicit malformed or contradictory bounds fail closed. */
    CHECK(!dsp54_rf_signal_join_in_window(150u, "bad", "200"));
    CHECK(!dsp54_rf_signal_join_in_window(150u, "100", "200x"));
    CHECK(!dsp54_rf_signal_join_in_window(150u, "200", "100"));
    CHECK(!dsp54_rf_signal_join_in_window(150u, "-1", NULL));
    CHECK(!dsp54_rf_signal_join_in_window(150u, "", NULL));
    CHECK(!dsp54_rf_signal_join_in_window(150u, " 100", NULL));
}

static void test_fcch_eligibility_host_cycle_window(void)
{
    CHECK(dsp54_rf_signal_join_fcch_eligibility_in_window(
        0u, NULL, NULL));
    CHECK(dsp54_rf_signal_join_fcch_eligibility_in_window(
        100u, "100", "200"));
    CHECK(dsp54_rf_signal_join_fcch_eligibility_in_window(
        200u, "100", "200"));
    CHECK(!dsp54_rf_signal_join_fcch_eligibility_in_window(
        99u, "100", "200"));
    CHECK(!dsp54_rf_signal_join_fcch_eligibility_in_window(
        201u, "100", "200"));
    CHECK(!dsp54_rf_signal_join_fcch_eligibility_in_window(
        150u, "bad", "200"));
    CHECK(!dsp54_rf_signal_join_fcch_eligibility_in_window(
        150u, "200", "100"));
}

static void test_fcch_phase_trace_configuration(void)
{
    unsetenv("DSP54_PRIVATE_OBS");
    unsetenv("DSP54_FCCH_PHASE_TRACE");
    unsetenv("DSP54_FCCH_PHASE_TRACE_AFTER");
    unsetenv("DSP54_FCCH_PHASE_TRACE_UNTIL");
    unsetenv("DSP54_FCCH_PHASE_TRACE_MAX");
    unsetenv("DSP54_FCCH_PHASE_TRACE_KINDS");
    CHECK(setenv("DSP54_PRIVATE_OBS", "1", 1) == 0);
    CHECK(setenv("DSP54_FCCH_PHASE_TRACE", "1", 1) == 0);
    CHECK(setenv("DSP54_FCCH_PHASE_TRACE_AFTER", "100", 1) == 0);
    CHECK(setenv("DSP54_FCCH_PHASE_TRACE_UNTIL", "200", 1) == 0);
    CHECK(setenv("DSP54_FCCH_PHASE_TRACE_MAX", "7", 1) == 0);
    dsp54_rf_signal_join_fcch_phase_trace_prepare();
    CHECK(dsp54_rf_signal_join_fcch_phase_trace_enabled());
    CHECK(!dsp54_rf_signal_join_fcch_phase_trace_admitted(99u));
    CHECK(dsp54_rf_signal_join_fcch_phase_trace_admitted(100u));
    CHECK(dsp54_rf_signal_join_fcch_phase_trace_admitted(200u));
    CHECK(!dsp54_rf_signal_join_fcch_phase_trace_admitted(201u));
    CHECK(dsp54_rf_signal_join_fcch_phase_trace_in_window(
        200u, "100", "200"));
    CHECK(!dsp54_rf_signal_join_fcch_phase_trace_in_window(
        201u, "100", "200"));
}

static int fcch_phase_trace_filter_child(const char *kinds,
                                         int expect_enabled,
                                         const char *expected_event)
{
    Dsp54FcchPhaseTraceEvent event = { 0 };
    FILE *capture = rf_join_tmpfile();
    int saved_stderr;
    unsigned phase_lines = 0u;
    int saw_expected = 0;
    char line[1024];

    if (!capture)
        return 1;
    saved_stderr = dup(fileno(stderr));
    if (saved_stderr < 0) {
        fclose(capture);
        return 1;
    }
    if (setenv("DSP54_PRIVATE_OBS", "1", 1) != 0 ||
        setenv("DSP54_FCCH_PHASE_TRACE", "1", 1) != 0 ||
        setenv("DSP54_FCCH_PHASE_TRACE_KINDS", kinds, 1) != 0 ||
        dup2(fileno(capture), fileno(stderr)) < 0)
        return 1;
    dsp54_rf_signal_join_fcch_phase_trace_prepare();
    if (dsp54_rf_signal_join_fcch_phase_trace_enabled() != expect_enabled)
        return 1;

    event.host_cycle = 150u;
    event.kind = DSP54_FCCH_PHASE_TRACE_PA09_QUERY;
    event.reason = "query";
    dsp54_rf_signal_join_fcch_phase_trace_observe(&event);
    event.kind = DSP54_FCCH_PHASE_TRACE_ANCHOR_PUBLISHED;
    event.reason = "published";
    dsp54_rf_signal_join_fcch_phase_trace_observe(&event);
    fflush(stderr);
    if (dup2(saved_stderr, fileno(stderr)) < 0)
        return 1;
    close(saved_stderr);
    rewind(capture);
    while (fgets(line, sizeof line, capture) != NULL) {
        if (strstr(line, "FCCH-PHASE-TRACE")) {
            ++phase_lines;
            if (expected_event && strstr(line, expected_event))
                saw_expected = 1;
        }
    }
    fclose(capture);
    return phase_lines != (expected_event ? 1u : 0u) ||
           (expected_event && !saw_expected);
}

static void test_fcch_phase_trace_kind_filter(void)
{
    pid_t child;
    int status;

    /* Isolate the process-cached observer configuration for each case. */
    child = fork();
    CHECK(child >= 0);
    if (child == 0)
        _exit(fcch_phase_trace_filter_child(
            "anchor-published,origin-latch,detector-reset,"
            "anchor-invalidated,pa09-stage,pa09-commit",
            1, "event=anchor-published"));
    if (child < 0)
        return;
    CHECK(waitpid(child, &status, 0) == child);
    CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);

    child = fork();
    CHECK(child >= 0);
    if (child == 0)
        _exit(fcch_phase_trace_filter_child("anchor-published,", 0, NULL));
    if (child < 0)
        return;
    CHECK(waitpid(child, &status, 0) == child);
    CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}

static void test_fcch_phase_trace_query_dedup(void)
{
    Dsp54FcchPhaseTraceEvent event = { 0 };
    FILE *capture;
    int saved_stderr;
    unsigned lines = 0u;
    char line[1024];
    unsigned n;

    capture = rf_join_tmpfile();
    saved_stderr = capture ? dup(fileno(stderr)) : -1;
    CHECK(capture != NULL);
    CHECK(saved_stderr >= 0);
    if (!capture || saved_stderr < 0) {
        if (capture)
            fclose(capture);
        if (saved_stderr >= 0)
            close(saved_stderr);
        return;
    }
    CHECK(dup2(fileno(capture), fileno(stderr)) >= 0);

    event.kind = DSP54_FCCH_PHASE_TRACE_PA09_QUERY;
    event.host_cycle = 150u;
    event.status = -2;
    event.request_qs = 500u;
    event.origin_qs = 0u;
    event.origin_valid = 0u;
    event.source_window_qs = 700u;
    event.projected_qs = 710u;
    event.target_qs = 710u;
    event.fifo_first_qs = 700u;
    event.fifo_last_qs = 731u;
    event.fifo_generation = 9u;
    event.request_identity_valid = 0u;
    event.live_owner_epoch = 21u;
    event.live_counter_epoch = 22u;
    event.live_stream_epoch = 23u;
    event.live_arfcn = 24u;
    event.disposition = DSP54_FCCH_PHASE_DISPOSITION_REJECTED;
    event.failure_reason = "no-anchor-holdover";
    event.reason = "projection-rejected";
    for (n = 0u; n < 10000u; ++n) {
        event.qs = 1000u + n;
        event.window_qs = n;
        dsp54_rf_signal_join_fcch_phase_trace_observe(&event);
    }
    event.projected_qs = 711u;
    event.target_qs = 711u;
    event.request_identity_valid = 1u;
    event.request_owner_epoch = 11u;
    event.request_counter_epoch = 12u;
    event.request_stream_epoch = 13u;
    event.request_arfcn = 14u;
    dsp54_rf_signal_join_fcch_phase_trace_observe(&event);

    event.kind = DSP54_FCCH_PHASE_TRACE_DEFER_ARM;
    event.request_qs = 550u;
    event.origin_qs = 0u;
    event.origin_valid = 0u;
    event.source_window_qs = 700u;
    event.target_qs = 710u;
    event.disposition = DSP54_FCCH_PHASE_DISPOSITION_DEFERRED;
    event.reason = "queued-request";
    dsp54_rf_signal_join_fcch_phase_trace_observe(&event);

    event.kind = DSP54_FCCH_PHASE_TRACE_DETECTOR_RESET;
    event.owner_epoch = 1u;
    event.counter_epoch = 1u;
    event.stream_epoch = 1u;
    event.arfcn = 1u;
    event.status = 0;
    event.valid = 0u;
    event.physical = 0u;
    event.reason = "sample-ineligible";
    for (n = 0u; n < 10000u; ++n) {
        event.qs = n;
        event.window_qs = n + 1u;
        dsp54_rf_signal_join_fcch_phase_trace_observe(&event);
    }

    memset(&event, 0, sizeof event);
    event.kind = DSP54_FCCH_PHASE_TRACE_CANDIDATE;
    event.host_cycle = 150u;
    event.qs = 1000u;
    event.owner_epoch = 1u;
    event.counter_epoch = 1u;
    event.arfcn = 1u;
    event.confidence = 64u;
    event.valid = 1u;
    event.physical = 1u;
    event.reason = "detector-candidate";
    dsp54_rf_signal_join_fcch_phase_trace_observe(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_FCCH_PHASE_TRACE_ANCHOR_PUBLISHED;
    event.host_cycle = 150u;
    event.qs = 51000u;
    event.period_qs = 50000u;
    event.residual_qs = 1000;
    event.owner_epoch = 1u;
    event.counter_epoch = 1u;
    event.stream_epoch = 1u;
    event.arfcn = 1u;
    event.confidence = 64u;
    event.valid = 1u;
    event.physical = 1u;
    event.reason = "two-anchor-lattice";
    dsp54_rf_signal_join_fcch_phase_trace_observe(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_FCCH_PHASE_TRACE_ORIGIN_LATCH;
    event.host_cycle = 150u;
    event.mono_cycles = 6u;
    event.dsp_steps = 7u;
    event.origin_qs = 7000u;
    event.origin_valid = 1u;
    event.source_window_qs = 6800u;
    event.source_window_valid = 1u;
    event.fifo_first_qs = 7000u;
    event.fifo_last_qs = 7031u;
    event.fifo_generation = 8u;
    event.bts_clock_qs = 6000u;
    event.bts_phase_qs = 100u;
    event.bts_emit_qs = 6700u;
    event.source_current_qs = 6100u;
    event.acquisition_generation = 3u;
    event.detector_generation = 4u;
    event.block_physical = 1u;
    event.fifo_count_after = 32u;
    event.reason = "physical-origin-accepted";
    dsp54_rf_signal_join_fcch_phase_trace_observe(&event);

    fflush(stderr);
    CHECK(dup2(saved_stderr, fileno(stderr)) >= 0);
    close(saved_stderr);
    rewind(capture);
    while (fgets(line, sizeof line, capture) != NULL)
    {
        if (lines == 0u) {
            CHECK(strstr(line, "request=500 origin=0 source_window=700") != NULL);
            CHECK(strstr(line, "projected=710 target=710 old_target=0 fifo_qs=700..731 fifo_gen=9") != NULL);
            CHECK(strstr(line, "request_id_valid=0 request_id=0/0/0/0000 origin_valid=0") != NULL);
            CHECK(strstr(line, "live_id=21/22/23/0018") != NULL);
            CHECK(strstr(line, "disposition=rejected failure=no-anchor-holdover") != NULL);
        } else if (lines == 1u) {
            CHECK(strstr(line, "request_id_valid=1 request_id=11/12/13/000e") != NULL);
        } else if (lines == 2u) {
            CHECK(strstr(line, "event=defer-arm") != NULL);
            CHECK(strstr(line, "request=550 origin=0 source_window=700") != NULL);
            CHECK(strstr(line, "origin_valid=0") != NULL);
            CHECK(strstr(line, "request_id_valid=1 request_id=11/12/13/000e") != NULL);
        } else if (lines == 6u) {
            CHECK(strstr(line, "event=origin-latch host=150 mono=6 dsp=7") != NULL);
            CHECK(strstr(line, "origin=7000 source_window=6800") != NULL);
            CHECK(strstr(line, "bts_clock=6000 bts_phase=100 bts_emit=6700 source_current=6100") != NULL);
            CHECK(strstr(line, "acq_gen=3 detector_gen=4") != NULL);
        }
        ++lines;
    }
    CHECK(lines == 7u);
    fclose(capture);
}

static void test_fcch_eligibility_trace_dedup(void)
{
    Dsp54FcchEligibilityEvent event = { 0 };
    FILE *capture;
    int saved_stderr;
    unsigned lines = 0u;
    char line[1024];
    unsigned n;

    unsetenv("DSP54_PRIVATE_OBS");
    unsetenv("DSP54_FCCH_ELIGIBILITY_TRACE");
    unsetenv("DSP54_FCCH_ELIGIBILITY_TRACE_AFTER");
    unsetenv("DSP54_FCCH_ELIGIBILITY_TRACE_UNTIL");
    unsetenv("DSP54_FCCH_ELIGIBILITY_TRACE_MAX");
    CHECK(setenv("DSP54_PRIVATE_OBS", "1", 1) == 0);
    CHECK(setenv("DSP54_FCCH_ELIGIBILITY_TRACE", "1", 1) == 0);
    CHECK(setenv("DSP54_FCCH_ELIGIBILITY_TRACE_AFTER", "100", 1) == 0);
    CHECK(setenv("DSP54_FCCH_ELIGIBILITY_TRACE_UNTIL", "200", 1) == 0);
    CHECK(setenv("DSP54_FCCH_ELIGIBILITY_TRACE_MAX", "2", 1) == 0);
    CHECK(dsp54_rf_signal_join_fcch_eligibility_trace_enabled());

    capture = rf_join_tmpfile();
    saved_stderr = capture ? dup(fileno(stderr)) : -1;
    CHECK(capture != NULL);
    CHECK(saved_stderr >= 0);
    if (!capture || saved_stderr < 0) {
        if (capture)
            fclose(capture);
        if (saved_stderr >= 0)
            close(saved_stderr);
        return;
    }
    CHECK(dup2(fileno(capture), fileno(stderr)) >= 0);

    event.reason = "provenance";
    event.owner_epoch = 1u;
    event.counter_epoch = 2u;
    event.capture_epoch = 3u;
    event.fifo_generation = 4u;
    event.arfcn = 1u;
    event.source_arfcn = 0xFFFFu;
    event.source_qs = UINT64_MAX;
    event.status = 1u;
    event.source = 0u;
    event.burst = '-';
    event.lane = '-';
    for (n = 0u; n < 10000u; ++n) {
        event.host_cycle = 99u;
        event.source_qs = n;
        dsp54_rf_signal_join_fcch_eligibility_observe(&event);
    }

    /* Admission is before dedupe/cap: the late in-window row is still the
     * first emitted row despite the large out-of-window burst. */
    event.host_cycle = 150u;
    dsp54_rf_signal_join_fcch_eligibility_observe(&event);
    event.reason = "invalid/mismatched-arfcn";
    event.source_arfcn = 2u;
    event.host_cycle = 201u;
    dsp54_rf_signal_join_fcch_eligibility_observe(&event);
    event.host_cycle = 160u;
    dsp54_rf_signal_join_fcch_eligibility_observe(&event);
    event.reason = "non-iq";
    event.lane = 'X';
    event.host_cycle = 180u;
    dsp54_rf_signal_join_fcch_eligibility_observe(&event);

    fflush(stderr);
    CHECK(dup2(saved_stderr, fileno(stderr)) >= 0);
    close(saved_stderr);
    rewind(capture);
    while (fgets(line, sizeof line, capture) != NULL)
        ++lines;
    CHECK(lines == 2u);
    fclose(capture);
}

/* Contract for native/headless capture: the request, chronological producer
 * event, and consumed P27 words join without a GUI monitor or sample-ring
 * callback.  This is intentionally a pure join object, matching the
 * dedicated sidecar used by the native bridge. */
static void test_headless_request_producer_p27_contract(void)
{
    Dsp54RfSignalJoin join;
    Dsp54RfSignalJoinRequest request = request_base();
    Dsp54RfSignalJoinProducer producer = producer_base();
    Dsp54RfSignalJoinSample sample;
    Dsp54RfSignalJoinResult result;
    unsigned n;

    dsp54_rf_signal_join_init(&join);
    CHECK(dsp54_rf_signal_join_request(&join, &request).valid);
    CHECK(dsp54_rf_signal_join_producer(&join, &producer).valid);
    /* The first word is at the end of one frame and the remaining 31 words
     * wrap modulo position to zero.  The absolute qS/source order must keep
     * 4999 as the first word; a FIFO scan sorted by source_pos would choose
     * the wrong zero-position word instead. */
    for (n = 0u; n < 32u; ++n) {
        uint64_t qs = 4999u + n;

        sample = sample_base(qs, (n & 1u) ? 'Q' : 'I');
        result = dsp54_rf_signal_join_sample(&join, &sample);
        CHECK(result.valid);
    }
    CHECK(result.projection.sample_count == 32u);
    CHECK(result.projection.first_source_qs == 4999u);
    CHECK(result.projection.first_source_pos == 4999u);
    CHECK(result.projection.last_source_qs == 5030u);
    CHECK(result.projection.last_source_pos == 30u);

    /* A diagnostic/scan sample is not a physical P27 word and must poison
     * the transaction instead of silently extending the prior window. */
    dsp54_rf_signal_join_init(&join);
    CHECK(dsp54_rf_signal_join_request(&join, &request).valid);
    CHECK(dsp54_rf_signal_join_producer(&join, &producer).valid);
    sample = sample_base(4999u, 'I');
    sample.physical = 0u;
    result = dsp54_rf_signal_join_sample(&join, &sample);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_NONPHYSICAL);
}

static void test_key_and_arfcn_mismatch(void)
{
    Dsp54RfSignalJoin join;
    Dsp54RfSignalJoinProducer producer = producer_base();
    Dsp54RfSignalJoinResult result;
    Dsp54RfSignalJoinRequest request = request_base();

    dsp54_rf_signal_join_init(&join);
    CHECK(dsp54_rf_signal_join_request(&join, &request).valid);
    producer.source_arfcn = 0x124u;
    result = dsp54_rf_signal_join_producer(&join, &producer);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_ARFCN);
    {
        Dsp54RfSignalJoinSample sample = sample_base(4999u, 'I');
        result = dsp54_rf_signal_join_sample(&join, &sample);
        CHECK(!result.valid);
        CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_ARFCN);
    }

    producer = producer_base();
    producer.read_arfcn = 0x124u;
    CHECK(dsp54_rf_signal_join_request(&join, &request).valid);
    result = dsp54_rf_signal_join_producer(&join, &producer);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_ARFCN);

    producer = producer_base();
    CHECK(dsp54_rf_signal_join_request(&join, &request).valid);
    producer.owner_epoch++;
    result = dsp54_rf_signal_join_producer(&join, &producer);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_OWNER_EPOCH);

    producer = producer_base();
    CHECK(dsp54_rf_signal_join_request(&join, &request).valid);
    producer.counter_epoch++;
    result = dsp54_rf_signal_join_producer(&join, &producer);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_COUNTER_EPOCH);

    producer = producer_base();
    CHECK(dsp54_rf_signal_join_request(&join, &request).valid);
    producer.fifo_generation++;
    result = dsp54_rf_signal_join_producer(&join, &producer);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_FIFO_GENERATION);
}

static void test_qs_lane_and_sample_key_gaps(void)
{
    Dsp54RfSignalJoin join;
    Dsp54RfSignalJoinProducer producer = producer_base();
    Dsp54RfSignalJoinSample sample;
    Dsp54RfSignalJoinResult result;
    Dsp54RfSignalJoinRequest request = request_base();

    dsp54_rf_signal_join_init(&join);
    CHECK(dsp54_rf_signal_join_request(&join, &request).valid);
    CHECK(dsp54_rf_signal_join_producer(&join, &producer).valid);
    sample = sample_base(4999u, 'I');
    CHECK(dsp54_rf_signal_join_sample(&join, &sample).valid);
    sample = sample_base(5001u, 'Q');
    result = dsp54_rf_signal_join_sample(&join, &sample);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_SOURCE_QS);
    /* A discontinuity poisons the current transaction.  Even a later,
     * apparently well-ordered sample remains invalid until a new request. */
    sample = sample_base(5002u, 'I');
    result = dsp54_rf_signal_join_sample(&join, &sample);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_SOURCE_QS);

    CHECK(dsp54_rf_signal_join_request(&join, &request).valid);
    CHECK(dsp54_rf_signal_join_producer(&join, &producer).valid);
    sample = sample_base(4999u, 'I');
    CHECK(dsp54_rf_signal_join_sample(&join, &sample).valid);

    dsp54_rf_signal_join_init(&join);
    CHECK(dsp54_rf_signal_join_request(&join, &request).valid);
    CHECK(dsp54_rf_signal_join_producer(&join, &producer).valid);
    sample = sample_base(4999u, 'Q');
    result = dsp54_rf_signal_join_sample(&join, &sample);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_LANE);

    dsp54_rf_signal_join_init(&join);
    CHECK(dsp54_rf_signal_join_request(&join, &request).valid);
    CHECK(dsp54_rf_signal_join_producer(&join, &producer).valid);
    {
        Dsp54RfSignalJoinSample sample = sample_base(4999u, 'I');
        sample.fifo_generation++;
        result = dsp54_rf_signal_join_sample(&join, &sample);
    }
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_SAMPLE_KEY);
}

static void test_zero_keys_are_reserved(void)
{
    Dsp54RfSignalJoin join;
    Dsp54RfSignalJoinRequest request = request_base();
    Dsp54RfSignalJoinResult result;

    request.owner_epoch = 0u;
    dsp54_rf_signal_join_init(&join);
    result = dsp54_rf_signal_join_request(&join, &request);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_REQUEST_KEY);

    request = request_base();
    request.counter_epoch = 0u;
    dsp54_rf_signal_join_init(&join);
    result = dsp54_rf_signal_join_request(&join, &request);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_REQUEST_KEY);

    request = request_base();
    request.fifo_generation = 0u;
    dsp54_rf_signal_join_init(&join);
    result = dsp54_rf_signal_join_request(&join, &request);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_REQUEST_KEY);
}

static void test_fifo_drop_and_nonphysical(void)
{
    Dsp54RfSignalJoin join;
    Dsp54RfSignalJoinProducer producer = producer_base();
    Dsp54RfSignalJoinSample sample;
    Dsp54RfSignalJoinResult result;
    Dsp54RfSignalJoinRequest request = request_base();

    dsp54_rf_signal_join_init(&join);
    CHECK(dsp54_rf_signal_join_request(&join, &request).valid);
    producer.fifo_dropped = 1u;
    result = dsp54_rf_signal_join_producer(&join, &producer);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_FIFO_DROP);

    dsp54_rf_signal_join_init(&join);
    CHECK(dsp54_rf_signal_join_request(&join, &request).valid);
    producer = producer_base();
    producer.physical = 0u;
    result = dsp54_rf_signal_join_producer(&join, &producer);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_NONPHYSICAL);

    dsp54_rf_signal_join_init(&join);
    CHECK(dsp54_rf_signal_join_request(&join, &request).valid);
    producer = producer_base();
    CHECK(dsp54_rf_signal_join_producer(&join, &producer).valid);
    sample = sample_base(4999u, 'I');
    sample.fifo_underrun = 1u;
    result = dsp54_rf_signal_join_sample(&join, &sample);
    CHECK(!result.valid);
    CHECK(result.invalid == DSP54_RF_SIGNAL_JOIN_INVALID_FIFO_DROP);
}

static void test_inputs_are_observation_only(void)
{
    Dsp54RfSignalJoin join;
    Dsp54RfSignalJoinRequest request = request_base();
    Dsp54RfSignalJoinProducer producer = producer_base();
    Dsp54RfSignalJoinSample sample = sample_base(4999u, 'I');
    Dsp54RfSignalJoinRequest request_before = request;
    Dsp54RfSignalJoinProducer producer_before = producer;
    Dsp54RfSignalJoinSample sample_before = sample;

    dsp54_rf_signal_join_init(&join);
    (void)dsp54_rf_signal_join_request(&join, &request);
    (void)dsp54_rf_signal_join_producer(&join, &producer);
    (void)dsp54_rf_signal_join_sample(&join, &sample);
    CHECK(memcmp(&request, &request_before, sizeof request) == 0);
    CHECK(memcmp(&producer, &producer_before, sizeof producer) == 0);
    CHECK(memcmp(&sample, &sample_before, sizeof sample) == 0);
}

int main(void)
{
    test_inclusive_host_cycle_window();
    test_fcch_eligibility_host_cycle_window();
    test_fcch_phase_trace_kind_filter();
    test_fcch_phase_trace_configuration();
    test_fcch_phase_trace_query_dedup();
    test_fcch_eligibility_trace_dedup();
    test_exact_and_frame_boundary();
    test_headless_request_producer_p27_contract();
    test_key_and_arfcn_mismatch();
    test_qs_lane_and_sample_key_gaps();
    test_fifo_drop_and_nonphysical();
    test_zero_keys_are_reserved();
    test_inputs_are_observation_only();
    if (failures) {
        fprintf(stderr, "dsp54 RF signal join tests: %u failures\n", failures);
        return 1;
    }
    puts("dsp54 RF signal join tests: PASS");
    return 0;
}
