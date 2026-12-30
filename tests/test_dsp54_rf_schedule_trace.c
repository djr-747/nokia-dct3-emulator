/* Focused host-ledger tests for completeness, boundaries, and truncation. */
#define _POSIX_C_SOURCE 200809L

#include "dsp/host/dsp54_rf_schedule_trace.h"
#include "models/dsp54_model_contract.h"

#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

extern void dsp54_diag_rf_schedule_trace_observe(
    const Dsp54RfScheduleEvent *event);
typedef void (*Scenario)(void);
static unsigned g_capture_index;

static int set_trace_environment(const char *after, const char *until,
                                 const char *quota, const char *site_filter,
                                 const char *trigger_filter)
{
    if (setenv("DSP54_RF_SCHEDULE_TRACE", "1", 1) != 0 ||
        setenv("DSP54_RF_SCHEDULE_TRACE_MAX", quota, 1) != 0)
        return 0;
    if (after) {
        if (setenv("DSP54_RF_SCHEDULE_TRACE_AFTER", after, 1) != 0)
            return 0;
    } else if (unsetenv("DSP54_RF_SCHEDULE_TRACE_AFTER") != 0) {
        return 0;
    }
    if (until) {
        if (setenv("DSP54_RF_SCHEDULE_TRACE_UNTIL", until, 1) != 0)
            return 0;
    } else if (unsetenv("DSP54_RF_SCHEDULE_TRACE_UNTIL") != 0) {
        return 0;
    }
    if (site_filter) {
        if (setenv("DSP54_RF_SCHEDULE_TRACE_SITE", site_filter, 1) != 0)
            return 0;
    } else if (unsetenv("DSP54_RF_SCHEDULE_TRACE_SITE") != 0) {
        return 0;
    }
    if (trigger_filter) {
        if (setenv("DSP54_RF_SCHEDULE_TRACE_TRIGGER", trigger_filter, 1) != 0)
            return 0;
    } else if (unsetenv("DSP54_RF_SCHEDULE_TRACE_TRIGGER") != 0) {
        return 0;
    }
    return 1;
}

static void run_capture_selected(
    Scenario scenario, const char *after, const char *until,
    const char *quota, const char *site_filter, const char *trigger_filter,
    char *output, size_t output_size)
{
    int pipefd[2];
    pid_t child;
    int status;
    size_t used = 0u;
    int overflow = 0;
    char scratch[1024];
    ssize_t count;
    unsigned capture_index = ++g_capture_index;

    assert(output_size > 0u);
    assert(pipe(pipefd) == 0);
    child = fork();
    assert(child >= 0);
    if (child == 0) {
        close(pipefd[0]);
        if (dup2(pipefd[1], STDERR_FILENO) < 0 ||
            close(pipefd[1]) != 0 ||
            !set_trace_environment(after, until, quota, site_filter,
                                   trigger_filter))
            _exit(90);
        scenario();
        /* Run the ledger's normal-exit finalizer before closing the pipe. */
        exit(0);
    }

    close(pipefd[1]);
    for (;;) {
        count = read(pipefd[0], scratch, sizeof scratch);
        if (count == 0)
            break;
        if (count < 0) {
            if (errno == EINTR)
                continue;
            assert(0 && "reading trace capture pipe failed");
        }
        if (used + (size_t)count >= output_size) {
            size_t copy = output_size - used - 1u;
            memcpy(output + used, scratch, copy);
            used += copy;
            overflow = 1;
        } else {
            memcpy(output + used, scratch, (size_t)count);
            used += (size_t)count;
        }
    }
    close(pipefd[0]);
    while (waitpid(child, &status, 0) < 0) {
        if (errno == EINTR)
            continue;
        assert(0 && "waiting for trace capture child failed");
    }
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
        size_t diagnostic_len = used < output_size ? used : output_size - 1u;
        output[diagnostic_len] = '\0';
        fprintf(stderr,
                "trace capture #%u child failed (status=%d):\n%s",
                capture_index, status, output);
        abort();
    }
    assert(!overflow);
    output[used] = '\0';
}

static void run_capture(Scenario scenario, const char *after, const char *until,
                        const char *quota, char *output, size_t output_size)
{
    run_capture_selected(scenario, after, until, quota, NULL, NULL, output,
                         output_size);
}

static void expect_pa09_configuration_fault(Scenario scenario,
                                             const char *reason)
{
    int pipefd[2];
    pid_t child;
    int status;
    char output[1024];
    size_t used = 0u;
    ssize_t count;

    assert(pipe(pipefd) == 0);
    child = fork();
    assert(child >= 0);
    if (child == 0) {
        close(pipefd[0]);
        if (dup2(pipefd[1], STDERR_FILENO) < 0 || close(pipefd[1]) != 0)
            _exit(90);
        scenario();
        _exit(0);
    }
    close(pipefd[1]);
    while ((count = read(pipefd[0], output + used,
                         sizeof output - used - 1u)) != 0) {
        if (count < 0) {
            if (errno == EINTR)
                continue;
            assert(0 && "reading expected PA09 fault failed");
        }
        used += (size_t)count;
        assert(used < sizeof output - 1u);
    }
    close(pipefd[0]);
    while (waitpid(child, &status, 0) < 0) {
        if (errno == EINTR)
            continue;
        assert(0 && "waiting for expected PA09 fault failed");
    }
    output[used] = '\0';
    assert(WIFEXITED(status) && WEXITSTATUS(status) != 0);
    assert(strstr(output, reason) != NULL);
}

static void observe_pa09(Dsp54Pa09TraceSelection *selection,
                         const Dsp54Pa09ProbeEvent *event)
{
    if (dsp54_diag_pa09_probe_admit(selection, event))
        dsp54_diag_pa09_probe_emit(selection, event);
}

static void check_pa09_target(void)
{
    Dsp54Pa09TraceSelection a = {0}, b = {0};
    Dsp54Pa09ProbeEvent event = {
        .kind = DSP54_PA09_PROBE_ARM,
        .mode = DSP54_PA09_PROBE_CADENCE,
        .generation = 7u,
    };
    assert(setenv("DSP54_PA09_TRACE_ALL", "0", 1) == 0);
    assert(unsetenv("DSP54_PA09_TRACE_TARGET") == 0);
    Dsp54Pa09TraceSelection off = {0};
    assert(!dsp54_diag_pa09_probe_admit(&off, &event));
    assert(off.retired && !off.emitted);

    /* Target zero is valid. Two receivers can have the same generation. */
    assert(setenv("DSP54_PA09_TRACE_TARGET", "0", 1) == 0);
    event.target = 1u;
    assert(!dsp54_diag_pa09_probe_admit(&a, &event));
    event.target = 0u;
    assert(dsp54_diag_pa09_probe_admit(&a, &event));
    assert(dsp54_diag_pa09_probe_admit(&b, &event));
    event.kind = DSP54_PA09_PROBE_DUE;
    ++event.generation;
    assert(!dsp54_diag_pa09_probe_admit(&a, &event));
    --event.generation;
    assert(dsp54_diag_pa09_probe_admit(&a, &event));
    assert(!dsp54_diag_pa09_probe_admit(&a, &event));
    event.kind = DSP54_PA09_PROBE_RESULT;
    event.result_status = DSP54_RF_PROBE_FIFO_BUSY;
    assert(dsp54_diag_pa09_probe_admit(&a, &event));
    assert(!dsp54_diag_pa09_probe_admit(&a, &event));
    event.result_status = DSP54_RF_PROBE_PRODUCED;
    event.produced_words = 32u;
    for (unsigned i = 0; i < 4; ++i)
        assert(dsp54_diag_pa09_probe_admit(&a, &event) == (i < 3u));
    event.kind = DSP54_PA09_PROBE_REPROGRAM;
    assert(dsp54_diag_pa09_probe_admit(&a, &event));
    assert(!dsp54_diag_pa09_probe_admit(&a, &event));
    event.kind = DSP54_PA09_PROBE_CANCEL;
    assert(dsp54_diag_pa09_probe_admit(&a, &event));
    assert(a.retired && a.emitted == 8u);
    assert(a.omitted_events == 4u && a.omitted_misses == 1u);
    assert(!b.retired && b.emitted == 1u && !b.omitted_events);
    event.kind = DSP54_PA09_PROBE_DUE;
    assert(!dsp54_diag_pa09_probe_admit(&a, &event));
    assert(dsp54_diag_pa09_probe_admit(&b, &event));
    assert(unsetenv("DSP54_PA09_TRACE_ALL") == 0);
    assert(unsetenv("DSP54_PA09_TRACE_TARGET") == 0);
}

static void pa09_all_events_scenario(void)
{
    Dsp54Pa09ProbeEvent event = {0};

    Dsp54Pa09TraceSelection selection = {0};
    event.kind = DSP54_PA09_PROBE_ARM;
    event.mode = DSP54_PA09_PROBE_CADENCE;
    event.target = 0x1201u;
    event.phase = 0x0456u;
    event.writer_pc = 0x5A9Cu;
    event.resident_mode = 2u;
    event.resident_desc = 0x0080u;
    event.air_fn = 1643u;
    event.air_pos = 4706u;
    event.air_burst = 'S';
    event.rx_enabled = 1u;
    event.fifo_count = 32u;
    event.host_cycle = 99u;
    observe_pa09(&selection, &event);
    event.host_cycle = 100u;
    observe_pa09(&selection, &event);
    event.host_cycle = 101u;
    observe_pa09(&selection, &event);
    event.host_cycle = 102u;
    observe_pa09(&selection, &event);
}

static void pa09_zero_until_scenario(void)
{
    Dsp54Pa09ProbeEvent event = {0};

    Dsp54Pa09TraceSelection selection = {0};
    event.kind = DSP54_PA09_PROBE_ARM;
    event.mode = DSP54_PA09_PROBE_CADENCE;
    event.host_cycle = 0u;
    observe_pa09(&selection, &event);
    event.host_cycle = 1u;
    observe_pa09(&selection, &event);
}

static void check_pa09_zero_until_range(void)
{
    char output[4096];

    assert(setenv("DSP54_PA09_TRACE_ALL", "1", 1) == 0);
    assert(unsetenv("DSP54_PA09_TRACE_TARGET") == 0);
    assert(unsetenv("DSP54_PA09_TRACE_AFTER_HOST") == 0);
    assert(setenv("DSP54_PA09_TRACE_UNTIL_HOST", "0", 1) == 0);
    assert(setenv("DSP54_PA09_TRACE_MAX", "8", 1) == 0);
    run_capture(pa09_zero_until_scenario, NULL, NULL, "1", output,
                sizeof output);
    assert(strstr(output, "host=0 ") != NULL);
    assert(strstr(output, "host=1 ") == NULL);

    assert(setenv("DSP54_PA09_TRACE_AFTER_HOST", "1", 1) == 0);
    expect_pa09_configuration_fault(pa09_zero_until_scenario,
                                    "trace-host-range-invalid");
    assert(unsetenv("DSP54_PA09_TRACE_ALL") == 0);
    assert(unsetenv("DSP54_PA09_TRACE_AFTER_HOST") == 0);
    assert(unsetenv("DSP54_PA09_TRACE_UNTIL_HOST") == 0);
    assert(unsetenv("DSP54_PA09_TRACE_MAX") == 0);
}

static void check_pa09_all_events_range_and_cap(void)
{
    char output[4096];

    assert(setenv("DSP54_PA09_TRACE_ALL", "1", 1) == 0);
    assert(unsetenv("DSP54_PA09_TRACE_TARGET") == 0);
    assert(setenv("DSP54_PA09_TRACE_AFTER_HOST", "100", 1) == 0);
    assert(setenv("DSP54_PA09_TRACE_UNTIL_HOST", "101", 1) == 0);
    assert(setenv("DSP54_PA09_TRACE_MAX", "2", 1) == 0);
    run_capture(pa09_all_events_scenario, NULL, NULL, "1", output,
                sizeof output);
    assert(strstr(output, "host=99 ") == NULL);
    assert(strstr(output, "host=100 ") != NULL);
    assert(strstr(output, "host=101 ") != NULL);
    assert(strstr(output, "host=102 ") == NULL);
    assert(strstr(output, "mode=cadence opportunity=") != NULL);
    assert(strstr(output, "pc=5a9c resident_mode=0002 desc=0080") != NULL);
    assert(strstr(output, "air=1643/4706/S rx=1 fifo_count=32") != NULL);
    assert(strstr(output, "resident_mode=") != NULL);
    /* The probe mode and resident DSP mode have distinct, unambiguous keys. */
    assert(strstr(output, " mode=0002 ") == NULL);

    assert(unsetenv("DSP54_PA09_TRACE_AFTER_HOST") == 0);
    assert(unsetenv("DSP54_PA09_TRACE_UNTIL_HOST") == 0);
    assert(setenv("DSP54_PA09_TRACE_MAX", "1", 1) == 0);
    run_capture(pa09_all_events_scenario, NULL, NULL, "1", output,
                sizeof output);
    assert(strstr(output, "host=99 ") != NULL);
    assert(strstr(output, "host=100 ") == NULL);
    assert(strstr(output, "PA09-COMPARE-TRACE event=") != NULL);
    assert(strstr(strstr(output, "PA09-COMPARE-TRACE event=") + 1,
                  "PA09-COMPARE-TRACE event=") == NULL);

    assert(unsetenv("DSP54_PA09_TRACE_ALL") == 0);
    assert(unsetenv("DSP54_PA09_TRACE_MAX") == 0);
}

static void quota_and_malformed_scenario(void)
{
    Dsp54RfScheduleEvent event = {0};

    event.kind = DSP54_RF_SCHEDULE_EVENT_RESET;
    event.reason = DSP54_RF_SCHEDULE_REASON_RESET;
    event.dsp_steps = 5u;
    event.timestamp_valid = 1u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_FCCH_SEED;
    event.before.rf_block_generation = 0u;
    event.after.rf_block_generation = 1u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.consumed_valid = 1u;
    event.dsp_steps = 10u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_FIFO_CONSUMER;
    event.before.rf_block_generation = 1u;
    event.after.rf_block_generation = 1u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.consumed_valid = 1u;
    event.fifo_valid = 1u;
    event.fifo_id = 77u;
    event.fifo_count_before = 4u;
    event.fifo_count_after = 3u;
    event.dsp_steps = 11u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    /* A lifecycle reason cannot be smuggled onto an ordinary EDGE. The
     * dropped malformed record must still make the final summary incomplete. */
    memset(&event, 0, sizeof event);
    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_RESET;
    event.before.rf_block_generation = 1u;
    event.after.rf_block_generation = 1u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.dsp_steps = 12u;
    dsp54_diag_rf_schedule_trace_observe(&event);
}

static void complete_finite_range_scenario(void)
{
    Dsp54RfScheduleEvent event = {0};

    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_FCCH_SEED;
    event.before.rf_block_generation = 0u;
    event.after.rf_block_generation = 1u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.dsp_steps = 10u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    event.reason = DSP54_RF_SCHEDULE_REASON_P03_GENERATION_COMMIT;
    event.before.rf_block_generation = 1u;
    event.after.rf_block_generation = 2u;
    event.dsp_steps = 15u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    /* Empty/underrun consumer events have no FIFO identity or source word. */
    memset(&event, 0, sizeof event);
    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_FIFO_CONSUMER;
    event.before.rf_block_generation = 2u;
    event.after.rf_block_generation = 2u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.dsp_steps = 16u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    /* A source word can be consumed without FIFO provenance. */
    memset(&event, 0, sizeof event);
    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_FIFO_CONSUMER;
    event.before.rf_block_generation = 2u;
    event.after.rf_block_generation = 2u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.consumed_valid = 1u;
    event.consumed_deadline = 42u;
    event.consumed_events = 1u;
    event.dsp_steps = 17u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    /* The first post-range observation proves the finite interval closed. */
    memset(&event, 0, sizeof event);
    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_BLOCK_ADVANCE;
    event.before.rf_block_generation = 2u;
    event.after.rf_block_generation = 3u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.dsp_steps = 21u;
    dsp54_diag_rf_schedule_trace_observe(&event);
}

static void p04_deferred_arm_scenario(void)
{
    Dsp54RfScheduleEvent event = {0};

    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_P04_DEFERRED_ARM;
    event.before.active_deadline = 0u;
    event.after.active_deadline = 12u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.rtc_mono = 0u;
    event.dsp_steps = 14u;
    event.timing_profile = dsp54_rf_timing_profile_for_reason(event.reason);
    dsp54_diag_rf_schedule_trace_observe(&event);
}

static void selected_profile_scenario(void)
{
    static const Dsp54RfScheduleReason reasons[] = {
        DSP54_RF_SCHEDULE_REASON_P03_DEFAULT_ARM,
        DSP54_RF_SCHEDULE_REASON_P03_GENERATION_COMMIT,
        DSP54_RF_SCHEDULE_REASON_P04_DEFERRED_ARM,
    };
    size_t i;

    for (i = 0u; i < sizeof reasons / sizeof reasons[0]; ++i) {
        Dsp54RfScheduleEvent event = {0};

        event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
        event.reason = reasons[i];
        event.state_valid = 1u;
        event.timestamp_valid = 1u;
        event.dsp_steps = 14u + i;
        event.timing_profile = dsp54_rf_timing_profile_for_reason(
            event.reason);
        dsp54_diag_rf_schedule_trace_observe(&event);
    }
}

static void check_selected_timing_profile(void)
{
    char output[8192];
    const char *immediate;
    const char *commit;
    const char *deferred;

    /* Generation commit is bookkeeping and carries no selected profile. */
    assert(dsp54_rf_timing_profile_for_reason(
               DSP54_RF_SCHEDULE_REASON_P03_RESET) ==
           DSP54_RF_TIMING_PROFILE_UNKNOWN);
    assert(DSP54_RF_SCHEDULE_REASON_P03_DEFAULT_ARM == 5);
    assert(DSP54_RF_TIMING_PROFILE_DEFERRED == 5);
    assert(dsp54_rf_timing_profile_for_reason(
               DSP54_RF_SCHEDULE_REASON_P03_DEFAULT_ARM) ==
           DSP54_RF_TIMING_PROFILE_IMMEDIATE);
    assert(dsp54_rf_timing_profile_for_reason(
               DSP54_RF_SCHEDULE_REASON_P04_DEFERRED_ARM) ==
           DSP54_RF_TIMING_PROFILE_DEFERRED);
    assert(dsp54_rf_timing_profile_for_reason(
               DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER) ==
           DSP54_RF_TIMING_PROFILE_UNKNOWN);

    run_capture(selected_profile_scenario, "10", "20", "8", output,
                sizeof output);
    immediate = strstr(output, "site=p03-default-arm");
    commit = strstr(output, "site=p03-generation-commit");
    deferred = strstr(output, "site=p04-deferred-arm");
    assert(immediate && commit && deferred);
    assert(immediate < commit && commit < deferred);
    assert(strstr(output, "timing_profile=immediate") != NULL);
    assert(strstr(output, "timing_profile=deferred") != NULL);
    assert(strstr(output, "timing_profile=unknown") != NULL);
}

static void check_p04_deferred_arm_reason(void)
{
    char output[4096];

    run_capture(p04_deferred_arm_scenario, "10", "20", "2", output,
                sizeof output);
    assert(strstr(output,
                  "RF-SCHEDULE edge seq=2 epoch=1 site=p04-deferred-arm")
           != NULL);
    assert(strstr(output, "active=0->12") != NULL);
    assert(strstr(output, "consumed=unavailable") != NULL);
}

static void malformed_producer_scenario(void)
{
    Dsp54RfScheduleEvent event = {0};

    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER;
    event.before.rf_block_generation = 0u;
    event.after.rf_block_generation = 1u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.fifo_generation_valid = 1u;
    event.fifo_generation_before = 10u;
    event.fifo_generation_after = 11u;
    event.dsp_steps = 10u;
    /* A producer cannot omit its FIFO identity even with generation data. */
    dsp54_diag_rf_schedule_trace_observe(&event);
}

static Dsp54RfScheduleEvent valid_producer_event(void)
{
    Dsp54RfScheduleEvent event = {0};

    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER;
    event.before.rf_block_generation = 4u;
    event.after.rf_block_generation = 5u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.fifo_valid = 1u;
    event.fifo_id = 99u;
    event.fifo_count_before = 0u;
    event.fifo_count_after = 32u;
    event.fifo_generation_valid = 1u;
    event.fifo_generation_before = 98u;
    event.fifo_generation_after = 99u;
    event.producer_valid = 1u;
    event.producer_trigger = DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE;
    event.producer_mode = DSP54_RF_PRODUCER_MODE_TIMED_AIR;
    event.producer_window_reason = DSP54_RF_WINDOW_P03_BLOCK;
    event.producer_gates_valid = 1u;
    event.producer_gates = (Dsp54RfRxBlockGateVector){
        .rx_enabled = 1u,
        .rf_enabled = 1u,
        .short_profile = 1u,
        .p04_scan_profile = 1u,
        .p29_pending = 1u,
        .local_epoch_valid = 1u,
        .deadline_armed = 1u,
        .active = 1u,
        .due = 1u,
    };
    event.dsp_steps = 10u;
    return event;
}

static void filtered_site_range_scenario(void)
{
    Dsp54RfScheduleEvent event = {0};

    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_FCCH_SEED;
    event.before.rf_block_generation = 0u;
    event.after.rf_block_generation = 1u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.dsp_steps = 10u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    event.reason = DSP54_RF_SCHEDULE_REASON_DEFERRED_P0F_START;
    event.before.rf_block_generation = 1u;
    event.after.rf_block_generation = 2u;
    event.dsp_steps = 11u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    event.reason = DSP54_RF_SCHEDULE_REASON_P04_DEFERRED_ARM;
    event.before.rf_block_generation = 2u;
    event.after.rf_block_generation = 3u;
    event.dsp_steps = 12u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    /* This nonmatching site is outside the selected DSP-step range. */
    event.reason = DSP54_RF_SCHEDULE_REASON_DEFERRED_P0F_START;
    event.before.rf_block_generation = 3u;
    event.after.rf_block_generation = 4u;
    event.dsp_steps = 21u;
    dsp54_diag_rf_schedule_trace_observe(&event);
}

static void filtered_combined_cap_scenario(void)
{
    Dsp54RfScheduleEvent event = {0};

    /* A nonmatching site must not consume the one-row quota. */
    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_DEFERRED_P0F_START;
    event.before.rf_block_generation = 4u;
    event.after.rf_block_generation = 5u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.dsp_steps = 9u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    event = valid_producer_event();
    event.before.rf_block_generation = 5u;
    event.after.rf_block_generation = 6u;
    event.dsp_steps = 10u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    /* Same site, wrong trigger: AND selection excludes it. */
    event.before.rf_block_generation = 6u;
    event.after.rf_block_generation = 7u;
    event.fifo_generation_before = 99u;
    event.fifo_generation_after = 100u;
    event.producer_trigger = DSP54_RF_PRODUCER_TRIGGER_FRAME_EDGE;
    event.dsp_steps = 11u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    /* Matching site and trigger after quota: count as one selected drop. */
    event.before.rf_block_generation = 7u;
    event.after.rf_block_generation = 8u;
    event.fifo_generation_before = 100u;
    event.fifo_generation_after = 101u;
    event.producer_trigger = DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE;
    event.dsp_steps = 12u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    /* A later wrong trigger does not increase selected drops. */
    event.before.rf_block_generation = 8u;
    event.after.rf_block_generation = 9u;
    event.fifo_generation_before = 101u;
    event.fifo_generation_after = 102u;
    event.producer_trigger = DSP54_RF_PRODUCER_TRIGGER_FRAME_EDGE;
    event.dsp_steps = 13u;
    dsp54_diag_rf_schedule_trace_observe(&event);
}

static void filtered_incomplete_event_scenario(void)
{
    Dsp54RfScheduleEvent event = {0};

    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_DEFERRED_P0F_START;
    event.before.rf_block_generation = 0u;
    event.after.rf_block_generation = 1u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.dsp_steps = 10u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    /* Filtered out by site, but still semantically malformed and wrapped. */
    event.reason = DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER;
    event.before.rf_block_generation = 1u;
    event.after.rf_block_generation = 0u;
    event.fifo_valid = 0u;
    event.producer_valid = 0u;
    event.dsp_steps = 11u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    event.reason = DSP54_RF_SCHEDULE_REASON_BLOCK_ADVANCE;
    event.before.rf_block_generation = 0u;
    event.after.rf_block_generation = 1u;
    event.dsp_steps = 21u;
    dsp54_diag_rf_schedule_trace_observe(&event);
}

static void filtered_boundary_scenario(void)
{
    Dsp54RfScheduleEvent event = valid_producer_event();

    event.before.rf_block_generation = 0u;
    event.after.rf_block_generation = 1u;
    event.fifo_generation_before = 0u;
    event.fifo_generation_after = 1u;
    event.dsp_steps = 10u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RF_SCHEDULE_EVENT_RESET;
    event.reason = DSP54_RF_SCHEDULE_REASON_RESET;
    event.timestamp_valid = 1u;
    event.dsp_steps = 20u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    event = valid_producer_event();
    event.before.rf_block_generation = 0u;
    event.after.rf_block_generation = 1u;
    event.fifo_generation_before = 0u;
    event.fifo_generation_after = 1u;
    event.dsp_steps = 25u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RF_SCHEDULE_EVENT_RESTORE;
    event.reason = DSP54_RF_SCHEDULE_REASON_RESTORE;
    event.timestamp_valid = 1u;
    event.dsp_steps = 30u;
    dsp54_diag_rf_schedule_trace_observe(&event);
}

static void valid_producer_scenario(void)
{
    Dsp54RfScheduleEvent event = valid_producer_event();

    dsp54_diag_rf_schedule_trace_observe(&event);
}

static void inconsistent_producer_gate_scenario(void)
{
    Dsp54RfScheduleEvent event = valid_producer_event();

    event.producer_gates.active = 0u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    event = valid_producer_event();
    event.before.rf_block_generation = 5u;
    event.after.rf_block_generation = 6u;
    event.fifo_generation_before = 99u;
    event.fifo_generation_after = 100u;
    event.dsp_steps = 11u;
    event.producer_gates.deadline_armed = 0u;
    event.producer_gates.active = 0u;
    event.producer_gates.due = 1u;
    dsp54_diag_rf_schedule_trace_observe(&event);
}

static void trace_off_producer_scenario(void)
{
    assert(unsetenv("DSP54_RF_SCHEDULE_TRACE") == 0);
    valid_producer_scenario();
}

static void out_of_range_boundary_scenario(void)
{
    Dsp54RfScheduleEvent event = {0};

    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_FCCH_SEED;
    event.before.rf_block_generation = 5u;
    event.after.rf_block_generation = 6u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.dsp_steps = 11u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    /* Out-of-range RESET closes this epoch without joining its state to the
     * post-reset schedule generation, whose counter starts over below. */
    memset(&event, 0, sizeof event);
    event.kind = DSP54_RF_SCHEDULE_EVENT_RESET;
    event.reason = DSP54_RF_SCHEDULE_REASON_RESET;
    event.timestamp_valid = 1u;
    event.dsp_steps = 21u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
    event.reason = DSP54_RF_SCHEDULE_REASON_BLOCK_ADVANCE;
    event.before.rf_block_generation = 0u;
    event.after.rf_block_generation = 1u;
    event.state_valid = 1u;
    event.timestamp_valid = 1u;
    event.dsp_steps = 12u;
    dsp54_diag_rf_schedule_trace_observe(&event);

    /* RESTORE is also outside the selected interval and closes independently. */
    memset(&event, 0, sizeof event);
    event.kind = DSP54_RF_SCHEDULE_EVENT_RESTORE;
    event.reason = DSP54_RF_SCHEDULE_REASON_RESTORE;
    event.timestamp_valid = 1u;
    event.dsp_steps = 21u;
    dsp54_diag_rf_schedule_trace_observe(&event);
}

static void check_quota_and_malformed_capture(void)
{
    char output[8192];
    char reset_line[512];
    const char *reset;
    const char *reset_end;
    size_t reset_length;

    run_capture(quota_and_malformed_scenario, NULL, NULL, "2", output,
                sizeof output);
    assert(strstr(output, "RF-SCHEDULE begin seq=1 epoch=1") != NULL);
    reset = strstr(output, "RF-SCHEDULE reset seq=2 epoch=1 site=reset");
    assert(reset != NULL);
    reset_end = strchr(reset, '\n');
    assert(reset_end != NULL);
    reset_length = (size_t)(reset_end - reset);
    assert(reset_length < sizeof reset_line);
    memcpy(reset_line, reset, reset_length);
    reset_line[reset_length] = '\0';
    assert(strstr(reset_line, "state=unavailable rf_block_gen=unknown")
           != NULL);
    assert(strstr(reset_line, "consumed=unavailable") != NULL);
    assert(strstr(reset_line, "active=") == NULL);
    assert(strstr(reset_line, "consumed_deadline=") == NULL);
    assert(strstr(output, "RF-SCHEDULE edge seq=5 epoch=2 site=fcch-seed")
           != NULL);
    assert(strstr(output,
                  "RF-SCHEDULE overflow seq=6 epoch=2 site=fifo-consumer")
           != NULL);
    assert(strstr(output, "fifo=77:4->3") != NULL);
    assert(strstr(output, "RF-SCHEDULE end seq=7 epoch=2 "
                         "reason=process-exit emitted=2 dropped=2 "
                         "complete=0 truncated=1 counter_wrap=0 "
                         "generation_wrap=0 generation_unknown=0 "
                         "state_unknown=0 semantic_unknown=1") != NULL);
}

static void check_complete_finite_range(void)
{
    char output[8192];

    run_capture(complete_finite_range_scenario, "10", "20", "4", output,
                sizeof output);
    assert(strstr(output, "RF-SCHEDULE begin seq=1 epoch=1 "
                         "dsp_range=10..20 quota=4") != NULL);
    assert(strstr(output,
                  "filter_site=all filter_trigger=all "
                  "count_scope=selector_matches") != NULL);
    assert(strstr(output, "RF-SCHEDULE edge seq=2 epoch=1 site=fcch-seed")
           != NULL);
    assert(strstr(output,
                  "RF-SCHEDULE edge seq=3 epoch=1 "
                  "site=p03-generation-commit") != NULL);
    assert(strstr(output, "RF-SCHEDULE edge seq=4 epoch=1 "
                         "site=fifo-consumer") != NULL);
    assert(strstr(output, "consumed=unavailable fifo=unavailable") != NULL);
    assert(strstr(output, "RF-SCHEDULE edge seq=5 epoch=1 "
                         "site=fifo-consumer") != NULL);
    assert(strstr(output, "consumed_deadline=42 consumed_events=1 "
                         "fifo=unavailable") != NULL);
    assert(strstr(output, "RF-SCHEDULE end seq=6 epoch=1 reason=range "
                         "emitted=4 dropped=0 complete=1 truncated=0 "
                         "counter_wrap=0 generation_wrap=0 "
                         "generation_unknown=0 state_unknown=0 "
                         "semantic_unknown=0") != NULL);
    assert(strstr(output, "reason=process-exit") == NULL);
}

static void check_malformed_producer(void)
{
    char output[8192];

    run_capture(malformed_producer_scenario, "10", "20", "4", output,
                sizeof output);
    assert(strstr(output, "RF-SCHEDULE edge seq=2 epoch=1 "
                         "site=fifo-producer") != NULL);
    assert(strstr(output, "fifo=unavailable") != NULL);
    assert(strstr(output, "RF-SCHEDULE end seq=3 epoch=1 "
                         "reason=process-exit emitted=1 dropped=0 "
                         "complete=0 truncated=0 counter_wrap=0 "
                         "generation_wrap=0 generation_unknown=0 "
                         "state_unknown=0 semantic_unknown=1") != NULL);
}

static void check_valid_producer(void)
{
    char output[8192];

    run_capture(valid_producer_scenario, "10", "20", "4", output,
                sizeof output);
    assert(strstr(output, "RF-SCHEDULE edge seq=2 epoch=1 "
                         "site=fifo-producer") != NULL);
    assert(strstr(output, "fifo=99:0->32 fifo_gen=98->99 "
                         "producer_trigger=p03-deadline "
                         "producer_mode=timed-air "
                         "window_reason=p03-block") != NULL);
    assert(strstr(output,
                  "rx_gate=rx:1 rf:1 "
                  "short_profile:1 p04_scan:1 p29_pending:1 "
                  "local_epoch:1 deadline_armed:1 active:1 due:1") != NULL);
    /* Overlapping descriptive gate predicates do not select a producer's
     * profile without an actual decision reason. */
    assert(strstr(output, "timing_profile=unknown") != NULL);
    assert(strstr(output, "RF-SCHEDULE end seq=3 epoch=1 "
                         "reason=process-exit emitted=1 dropped=0 "
                         "complete=0 truncated=0 counter_wrap=0 "
                         "generation_wrap=0 generation_unknown=0 "
                         "state_unknown=0 semantic_unknown=0") != NULL);
}

static void check_site_selector_and_range(void)
{
    char output[8192];

    run_capture_selected(filtered_site_range_scenario, "10", "20", "4",
                         "deferred-p0f-start", NULL, output,
                         sizeof output);
    assert(strstr(output,
                  "RF-SCHEDULE begin seq=1 epoch=1 "
                  "dsp_range=10..20 quota=4 emitted=0 dropped=0 "
                  "filter_site=deferred-p0f-start filter_trigger=all "
                  "count_scope=selector_matches") != NULL);
    assert(strstr(output, "RF-SCHEDULE edge seq=2 epoch=1 "
                         "site=deferred-p0f-start") != NULL);
    assert(strstr(output, "RF-SCHEDULE edge seq=2 epoch=1 "
                         "site=fcch-seed") == NULL);
    assert(strstr(output, "site=p04-deferred-arm") == NULL);
    assert(strstr(output,
                  "RF-SCHEDULE end seq=3 epoch=1 reason=range "
                  "emitted=1 dropped=0 complete=1 truncated=0 "
                  "counter_wrap=0 generation_wrap=0 generation_unknown=0 "
                  "state_unknown=0 semantic_unknown=0 "
                  "filter_site=deferred-p0f-start filter_trigger=all "
                  "count_scope=selector_matches") != NULL);
}

static void check_combined_selectors_and_quota(void)
{
    char output[8192];

    run_capture_selected(filtered_combined_cap_scenario, NULL, NULL, "1",
                         "fifo-producer", "p03-deadline", output,
                         sizeof output);
    assert(strstr(output,
                  "RF-SCHEDULE begin seq=1 epoch=1 "
                  "dsp_range=0..18446744073709551615 quota=1 "
                  "emitted=0 dropped=0 filter_site=fifo-producer "
                  "filter_trigger=p03-deadline "
                  "count_scope=selector_matches") != NULL);
    assert(strstr(output, "RF-SCHEDULE edge seq=2 epoch=1 "
                         "site=fifo-producer") != NULL);
    assert(strstr(output, "producer_trigger=p03-deadline") != NULL);
    assert(strstr(output, "producer_trigger=frame-edge") == NULL);
    assert(strstr(output, "site=deferred-p0f-start") == NULL);
    assert(strstr(output, "RF-SCHEDULE overflow seq=3 epoch=1 "
                         "site=fifo-producer") != NULL);
    assert(strstr(output, "RF-SCHEDULE end seq=4 epoch=1 "
                         "reason=process-exit emitted=1 dropped=1 "
                         "complete=0 truncated=1 counter_wrap=0 "
                         "generation_wrap=0 generation_unknown=0 "
                         "state_unknown=0 semantic_unknown=0 "
                         "filter_site=fifo-producer "
                         "filter_trigger=p03-deadline "
                         "count_scope=selector_matches") != NULL);
}

static void check_filtered_events_preserve_completeness(void)
{
    char output[8192];

    run_capture_selected(filtered_incomplete_event_scenario, "10", "20",
                         "4", "deferred-p0f-start", NULL, output,
                         sizeof output);
    assert(strstr(output, "RF-SCHEDULE edge seq=2 epoch=1 "
                         "site=deferred-p0f-start") != NULL);
    assert(strstr(output, "site=fifo-producer") == NULL);
    assert(strstr(output,
                  "RF-SCHEDULE end seq=3 epoch=1 reason=range "
                  "emitted=1 dropped=0 complete=0 truncated=0 "
                  "counter_wrap=0 generation_wrap=1 generation_unknown=1 "
                  "state_unknown=0 semantic_unknown=1 "
                  "filter_site=deferred-p0f-start filter_trigger=all "
                  "count_scope=selector_matches") != NULL);
}

static void check_filtered_boundaries_close_epochs(void)
{
    char output[8192];

    run_capture_selected(filtered_boundary_scenario, "10", "40", "4",
                         "fifo-producer", NULL, output, sizeof output);
    assert(strstr(output, "RF-SCHEDULE edge seq=2 epoch=1 "
                         "site=fifo-producer") != NULL);
    assert(strstr(output,
                  "RF-SCHEDULE end seq=3 epoch=1 reason=reset "
                  "emitted=1 dropped=0 complete=1 truncated=0 "
                  "counter_wrap=0 generation_wrap=0 generation_unknown=0 "
                  "state_unknown=0 semantic_unknown=0 "
                  "filter_site=fifo-producer filter_trigger=all "
                  "count_scope=selector_matches") != NULL);
    assert(strstr(output, "RF-SCHEDULE begin seq=4 epoch=2") != NULL);
    assert(strstr(output, "RF-SCHEDULE edge seq=5 epoch=2 "
                         "site=fifo-producer") != NULL);
    assert(strstr(output,
                  "RF-SCHEDULE end seq=6 epoch=2 reason=restore "
                  "emitted=2 dropped=0 complete=1 truncated=0 "
                  "counter_wrap=0 generation_wrap=0 generation_unknown=0 "
                  "state_unknown=0 semantic_unknown=0 "
                  "filter_site=fifo-producer filter_trigger=all "
                  "count_scope=selector_matches") != NULL);
    assert(strstr(output, "RF-SCHEDULE reset seq=") == NULL);
    assert(strstr(output, "RF-SCHEDULE restore seq=") == NULL);
}

static void check_trace_off_producer(void)
{
    char output[8192];

    run_capture_selected(trace_off_producer_scenario, NULL, NULL, "4",
                         "fifo-producer", "p03-deadline", output,
                         sizeof output);
    assert(output[0] == '\0');
}

static void check_inconsistent_producer_gates(void)
{
    char output[8192];

    run_capture(inconsistent_producer_gate_scenario, "10", "20", "4",
                output, sizeof output);
    assert(strstr(output, "RF-SCHEDULE edge seq=2 epoch=1 "
                         "site=fifo-producer") != NULL);
    assert(strstr(output,
                  "rx_gate=rx:1 rf:1 "
                  "short_profile:1 p04_scan:1 p29_pending:1 "
                  "local_epoch:1 deadline_armed:1 active:0 due:1") != NULL);
    assert(strstr(output,
                  "rx_gate=rx:1 rf:1 "
                  "short_profile:1 p04_scan:1 p29_pending:1 "
                  "local_epoch:1 deadline_armed:0 active:0 due:1") != NULL);
    assert(strstr(output, "RF-SCHEDULE edge seq=3 epoch=1 "
                         "site=fifo-producer") != NULL);
    assert(strstr(output, "RF-SCHEDULE end seq=4 epoch=1 "
                         "reason=process-exit emitted=2 dropped=0 "
                         "complete=0 truncated=0 counter_wrap=0 "
                         "generation_wrap=0 generation_unknown=0 "
                         "state_unknown=0 semantic_unknown=1") != NULL);
}

static void check_out_of_range_boundaries(void)
{
    char output[8192];

    run_capture(out_of_range_boundary_scenario, "10", "20", "4", output,
                sizeof output);
    assert(strstr(output, "RF-SCHEDULE end seq=3 epoch=1 reason=reset "
                         "emitted=1 dropped=0 complete=1 truncated=0 "
                         "counter_wrap=0 generation_wrap=0 "
                         "generation_unknown=0 state_unknown=0 "
                         "semantic_unknown=0") != NULL);
    assert(strstr(output, "RF-SCHEDULE begin seq=4 epoch=2") != NULL);
    assert(strstr(output, "RF-SCHEDULE edge seq=5 epoch=2 "
                         "site=block-advance") != NULL);
    assert(strstr(output, "RF-SCHEDULE end seq=6 epoch=2 reason=restore "
                         "emitted=2 dropped=0 complete=1 truncated=0 "
                         "counter_wrap=0 generation_wrap=0 "
                         "generation_unknown=0 state_unknown=0 "
                         "semantic_unknown=0") != NULL);
    assert(strstr(output, "RF-SCHEDULE reset ") == NULL);
    assert(strstr(output, "RF-SCHEDULE restore ") == NULL);
}

static void p01_after_quota_scenario(void)
{
    Dsp54RfCounterEvent event = {0};

    event.kind = DSP54_RF_COUNTER_EVENT_P01;
    event.op = DSP54_RF_COUNTER_OP_UNKNOWN;
    event.selected_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    event.selected_protocol_valid = 1u;
    event.timestamp_valid = 1u;
    event.host_cycle = 500u;
    event.rtc_mono = 1200u;
    event.p01_valid = 1u;
    event.p01_cause = DSP54_RF_COUNTER_P01_CAUSE_API_PAYLOAD_WRITE;
    event.p01_cell_addr = 0x000100A8u;
    event.p01_old = 0x8000u;
    event.p01_input = 0x8008u;
    event.p01_effective = 0x8008u;
    event.dsp_steps = 99u;
    dsp54_diag_rf_counter_trace_observe(&event);

    event.p01_cause = DSP54_RF_COUNTER_P01_CAUSE_TIMER_ASSERT;
    event.p01_old = 0x8000u;
    event.p01_input = 0x8008u;
    event.p01_effective = 0x8008u;
    event.dsp_steps = 100u;
    dsp54_diag_rf_counter_trace_observe(&event);

    event.p01_cause = DSP54_RF_COUNTER_P01_CAUSE_DSP_PA1_ACK;
    event.p01_old = 0x8008u;
    event.p01_input = 0x001Cu;
    event.p01_effective = 0x8000u;
    event.dsp_steps = 101u;
    dsp54_diag_rf_counter_trace_observe(&event);
}

static void request_fault_scenario(void)
{
    Dsp54RfRequestFault event = {0};

    event.selected_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    event.selected_protocol_valid = 1u;
    event.rtc_mono = 1200u;
    event.dsp_steps = 100u;
    event.reason = DSP54_RF_REQUEST_FAULT_MASK_UNINITIALIZED;
    dsp54_diag_rf_request_fault(&event);

    event.reason = DSP54_RF_REQUEST_FAULT_UNSUPPORTED_SOURCE;
    event.pending = 0x0008u;
    event.source_bits = 0x0022u;
    event.rtc_mono = 1212u;
    event.dsp_steps = 101u;
    dsp54_diag_rf_request_fault(&event);
}

static void api_payload_scenario(void)
{
    Dsp54RfCounterEvent event = {0};

    event.kind = DSP54_RF_COUNTER_EVENT_P01;
    event.op = DSP54_RF_COUNTER_OP_UNKNOWN;
    event.selected_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    event.selected_protocol_valid = 1u;
    event.timestamp_valid = 1u;
    event.host_cycle = 500u;
    event.rtc_mono = 1200u;
    event.dsp_steps = 100u;
    event.p01_valid = 1u;
    event.p01_cause = DSP54_RF_COUNTER_P01_CAUSE_API_PAYLOAD_WRITE;
    event.p01_cell_addr = 0x000100A8u;
    event.p01_old = 0x8000u;
    event.p01_input = 0x8008u;
    event.p01_effective = 0x8008u;
    dsp54_diag_rf_counter_trace_observe(&event);
}

static void request_ack_scenario(void)
{
    Dsp54RfCounterEvent event = {0};

    event.kind = DSP54_RF_COUNTER_EVENT_P01;
    event.op = DSP54_RF_COUNTER_OP_UNKNOWN;
    event.selected_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    event.selected_protocol_valid = 1u;
    event.timestamp_valid = 1u;
    event.host_cycle = 500u;
    event.rtc_mono = 1200u;
    event.dsp_steps = 100u;
    event.p01_valid = 1u;
    event.p01_cause = DSP54_RF_COUNTER_P01_CAUSE_DSP_PA1_ACK;
    event.p01_old = 0x0008u;
    event.p01_input = 0x001Cu;
    event.p01_effective = 0u;
    dsp54_diag_rf_counter_trace_observe(&event);
}

static void both_trace_channels_scenario(void)
{
    valid_producer_scenario();
    p01_after_quota_scenario();
}

static void check_trace_numbers(void)
{
    static const char *const bad[] = {
        "+1", "-0", " 1", "\t1", "1 ", "08", "1x", "18446744073709551616"
    };
    char output[8192];

    assert(setenv("DSP54_CTSI_PORT0FTRACE", "1", 1) == 0);
    assert(setenv("DSP54_CTSI_PORT0FTRACE_MAX", "1", 1) == 0);
    assert(setenv("DSP54_CTSI_PORT0FTRACE_AFTER", "0144", 1) == 0);
    run_capture(both_trace_channels_scenario, "0xA", "024", "4", output,
                sizeof output);
    assert(strstr(output, "RF-SCHEDULE edge") != NULL);
    assert(strstr(output, "CTSI-PA1-REQUEST #1 cause=timer-assert") != NULL);

    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; ++i) {
        assert(setenv("DSP54_CTSI_PORT0FTRACE_AFTER", bad[i], 1) == 0);
        run_capture(both_trace_channels_scenario, bad[i], "20", "4", output,
                    sizeof output);
        assert(output[0] == '\0');
    }
}

static void check_counter_p01_after_window(void)
{
    char output[4096];

    assert(setenv("DSP54_CTSI_PORT0FTRACE", "1", 1) == 0);
    assert(setenv("DSP54_CTSI_PORT0FTRACE_AFTER", "100", 1) == 0);
    assert(setenv("DSP54_CTSI_PORT0FTRACE_MAX", "1", 1) == 0);
    run_capture(p01_after_quota_scenario, NULL, NULL, "2", output,
                sizeof output);
    assert(strstr(output,
                  "CTSI-PA1-REQUEST #1 cause=timer-assert owner=peripheral proto=4/1 rtc=1200 host=500 dsp=100") != NULL);
    assert(strstr(output, "request_old=8000 request_input=8008 request_effective=8008") != NULL);
    assert(strstr(output, "CTSI-PA1-REQUEST #2") == NULL);
}

static void check_request_fault_reasons(void)
{
    char output[4096];

    run_capture(request_fault_scenario, NULL, NULL, "2", output,
                sizeof output);
    assert(strstr(output,
                  "CTSI-REQUEST-FAULT reason=pa2-mask-uninitialized proto=4/1 pending=0000 source=0000 rtc=1200 dsp=100") != NULL);
    assert(strstr(output,
                  "CTSI-REQUEST-FAULT reason=unsupported-source proto=4/1 pending=0008 source=0022 rtc=1212 dsp=101") != NULL);
}

static void check_api_payload_label(void)
{
    char output[4096];

    assert(setenv("DSP54_CTSI_PORT0FTRACE", "1", 1) == 0);
    assert(setenv("DSP54_CTSI_PORT0FTRACE_AFTER", "100", 1) == 0);
    assert(setenv("DSP54_CTSI_PORT0FTRACE_MAX", "1", 1) == 0);
    run_capture(api_payload_scenario, NULL, NULL, "2", output,
                sizeof output);
    assert(strstr(output,
                  "CTSI-API-PAYLOAD #1 cause=api-payload-write proto=4/1 rtc=1200 host=500 dsp=100") != NULL);
    assert(strstr(output,
                  "payload_addr=100a8 payload_old=8000 payload_input=8008 payload_effective=8008") != NULL);
    assert(strstr(output, "CTSI-PA1-REQUEST #1") == NULL);
}

static void check_request_ack_label(void)
{
    char output[4096];

    assert(setenv("DSP54_CTSI_PORT0FTRACE", "1", 1) == 0);
    assert(setenv("DSP54_CTSI_PORT0FTRACE_AFTER", "100", 1) == 0);
    assert(setenv("DSP54_CTSI_PORT0FTRACE_MAX", "1", 1) == 0);
    run_capture(request_ack_scenario, NULL, NULL, "2", output,
                sizeof output);
    assert(strstr(output,
                  "CTSI-PA1-REQUEST #1 cause=dsp-pa1-ack owner=peripheral proto=4/1 rtc=1200 host=500 dsp=100") != NULL);
    assert(strstr(output,
                  "request_old=0008 request_input=001c request_effective=0000") != NULL);
    assert(strstr(output, "p1_cell=") == NULL);
}

static void mcu_fiq_ack_strobe_scenario(void)
{
    Dsp54RfCounterEvent event = {0};

    event.kind = DSP54_RF_COUNTER_EVENT_P01;
    event.op = DSP54_RF_COUNTER_OP_UNKNOWN;
    event.selected_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    event.selected_protocol_valid = 1u;
    event.timestamp_valid = 1u;
    event.host_cycle = 500u;
    event.rtc_mono = 1200u;
    event.dsp_steps = 100u;
    event.p01_valid = 1u;
    event.p01_cause = DSP54_RF_COUNTER_P01_CAUSE_MCU_FIQ_ACK_STROBE;
    event.p01_old = 0x0000u;
    event.p01_input = 0x0002u;
    event.p01_effective = 0x0002u;
    event.p01_request_detail_valid = 1u;
    event.p01_mask = 0xFFF5u;
    event.p01_mask_valid = 1u;
    event.p01_fiq_ack_valid = 1u;
    event.p01_fiq_written_mask = 0x02u;
    event.p01_fiq_cleared_mask = 0x00u;
    dsp54_diag_rf_counter_trace_observe(&event);
}

static void dsp_pa1_ack_scenario(void)
{
    Dsp54RfCounterEvent event = {0};

    event.kind = DSP54_RF_COUNTER_EVENT_P01;
    event.op = DSP54_RF_COUNTER_OP_UNKNOWN;
    event.selected_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    event.selected_protocol_valid = 1u;
    event.timestamp_valid = 1u;
    event.host_cycle = 500u;
    event.rtc_mono = 1200u;
    event.dsp_steps = 100u;
    event.p01_valid = 1u;
    event.p01_cause = DSP54_RF_COUNTER_P01_CAUSE_DSP_PA1_ACK;
    event.p01_old = 0x0000u;
    event.p01_input = 0x0002u;
    event.p01_effective = 0x0000u;
    event.p01_request_detail_valid = 1u;
    event.p01_mask = 0xFFF5u;
    event.p01_mask_valid = 1u;
    dsp54_diag_rf_counter_trace_observe(&event);
}

static void check_reciprocal_request_trace_details(void)
{
    char output[4096];

    assert(setenv("DSP54_CTSI_PORT0FTRACE", "1", 1) == 0);
    assert(setenv("DSP54_CTSI_PORT0FTRACE_AFTER", "100", 1) == 0);
    assert(setenv("DSP54_CTSI_PORT0FTRACE_MAX", "2", 1) == 0);
    run_capture(mcu_fiq_ack_strobe_scenario, NULL, NULL, "2", output,
                sizeof output);
    assert(strstr(output,
                  "CTSI-PA1-REQUEST #1 cause=mcu-fiq-ack-strobe owner=peripheral proto=4/1 rtc=1200 host=500 dsp=100") != NULL);
    assert(strstr(output,
                  "request_old=0000 request_input=0002 request_effective=0002 request_mask=fff5/1 fiq_written=02 fiq_cleared=00") != NULL);
    run_capture(dsp_pa1_ack_scenario, NULL, NULL, "2", output,
                sizeof output);
    assert(strstr(output,
                  "CTSI-PA1-REQUEST #1 cause=dsp-pa1-ack owner=peripheral proto=4/1 rtc=1200 host=500 dsp=100") != NULL);
    assert(strstr(output,
                  "request_old=0000 request_input=0002 request_effective=0000 request_mask=fff5/1") != NULL);
    assert(strstr(output, "p1_cell=") == NULL);
}

int main(void)
{
    check_quota_and_malformed_capture();
    check_complete_finite_range();
    check_selected_timing_profile();
    check_p04_deferred_arm_reason();
    check_malformed_producer();
    check_valid_producer();
    check_site_selector_and_range();
    check_combined_selectors_and_quota();
    check_filtered_events_preserve_completeness();
    check_filtered_boundaries_close_epochs();
    check_trace_off_producer();
    check_inconsistent_producer_gates();
    check_out_of_range_boundaries();
    check_trace_numbers();
    check_counter_p01_after_window();
    check_request_fault_reasons();
    check_api_payload_label();
    check_request_ack_label();
    check_reciprocal_request_trace_details();
    check_pa09_all_events_range_and_cap();
    check_pa09_zero_until_range();
    check_pa09_target();
    assert(setenv("DSP54_PA09_TRACE_TARGET", "65536", 1) == 0);
    expect_pa09_configuration_fault(pa09_zero_until_scenario,
                                    "trace-target-must-be-uint16");
    assert(unsetenv("DSP54_PA09_TRACE_TARGET") == 0);
    assert(setenv("DSP54_PA09_TRACE_MAX", "0", 1) == 0);
    expect_pa09_configuration_fault(pa09_zero_until_scenario,
                                    "trace-max-invalid");
    assert(unsetenv("DSP54_PA09_TRACE_MAX") == 0);
    return 0;
}
