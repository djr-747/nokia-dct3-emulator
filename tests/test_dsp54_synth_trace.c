/* Focused exact-output test for the typed unsupported-synth formatter. */
#define _POSIX_C_SOURCE 200809L

#include "dsp/host/dsp54_synth_trace.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

/* TMPDIR-aware tmpfile replacement: same repo idiom as dsp54_test_tmpfile
 * in tests/dsp54_bridge_test_common.h. Bare tmpfile() pins /tmp, where
 * quota (EDQUOT) silently shortens captures into content-mismatch failures.
 * Try $TMPDIR, then worktree-local tmp/, then /tmp. */
static FILE *synth_trace_tmpfile(void)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    char path[1024];
    unsigned i;
    int fd = -1;

    if (tmpdir && *tmpdir &&
        snprintf(path, sizeof path, "%s/synth-trace-XXXXXX",
                 tmpdir) < (int)sizeof path)
        fd = mkstemp(path);
    for (i = 0u; fd < 0 && i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, sizeof path, "%s/synth-trace-XXXXXX",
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

static void check_timed_output_policy(const char *setting, int query_first)
{
    int expect_routine_record = setting != NULL;
    int pipefd[2];
    pid_t child;
    char actual[2048];
    size_t length = 0;
    int status;
    Dsp54SynthTraceEvent transfer = {
        .kind = DSP54_SYNTH_TRACE_TIMED_OUTPUT_TRANSFER,
        .target = 0x1234u,
        .p30 = 0x0100u,
        .p31 = 0x4567u,
        .p32 = 0x89ABu,
    };
    Dsp54SynthTraceEvent no_shift = {
        .kind = DSP54_SYNTH_TRACE_TIMED_OUTPUT_NO_SHIFT,
        .target = 0x2345u,
    };
    Dsp54SynthTraceEvent fault = {
        .kind = DSP54_SYNTH_TRACE_TIMED_OUTPUT_FAULT,
        .fault = DSP54_TIMED_OUTPUT_FAULT_SCHEDULE,
        .schedule_status = 7u,
    };

    assert(pipe(pipefd) == 0);
    child = fork();
    assert(child >= 0);
    if (child == 0) {
        close(pipefd[0]);
        assert(dup2(pipefd[1], STDERR_FILENO) >= 0);
        close(pipefd[1]);
        if (setting)
            assert(setenv("DSP54_SYNTHTRACE", setting, 1) == 0);
        else
            assert(unsetenv("DSP54_SYNTHTRACE") == 0);
        /* Either the bridge or the formatter may ask first. Both should
         * keep the initial choice even if the environment changes. */
        if (query_first)
            assert(dsp54_synth_trace_routine_enabled() == expect_routine_record);
        else
            dsp54_synth_trace_emit(&transfer);
        if (setting)
            assert(unsetenv("DSP54_SYNTHTRACE") == 0);
        else
            assert(setenv("DSP54_SYNTHTRACE", "1", 1) == 0);
        assert(dsp54_synth_trace_routine_enabled() == expect_routine_record);
        if (query_first)
            dsp54_synth_trace_emit(&transfer);
        dsp54_synth_trace_emit(&no_shift);
        dsp54_synth_trace_emit(&fault);
        assert(fflush(stderr) == 0);
        _exit(0);
    }

    close(pipefd[1]);
    while (length < sizeof actual - 1u) {
        ssize_t count = read(pipefd[0], actual + length,
                             sizeof actual - 1u - length);
        if (count <= 0)
            break;
        length += (size_t)count;
    }
    close(pipefd[0]);
    assert(waitpid(child, &status, 0) == child);
    assert(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    actual[length] = '\0';
    assert((strstr(actual, "EXPERIMENTAL-TIMED-OUTPUT-TRANSFER") != NULL) ==
           expect_routine_record);
    assert((strstr(actual, "TIMED-OUTPUT-NO-SHIFT") != NULL) ==
           expect_routine_record);
    assert(strstr(actual, "RF-TIMED-OUTPUT-FAULT reason=5") != NULL);
}

int main(void)
{
    static const char expected[] =
        "[synth] UNSUPPORTED P31<=ABCD pc=0123 dsp=123456\n"
        "[synth] UNSUPPORTED pair lo=0102 hi=0030 p0c=0010 pc=4567 dsp=99\n";
    Dsp54SynthTraceEvent p31 = {
        .kind = DSP54_SYNTH_TRACE_UNSUPPORTED_P31,
        .dsp_steps = 123456u,
        .value = 0xABCDu,
        .pc = 0x0123u,
    };
    Dsp54SynthTraceEvent pair = {
        .kind = DSP54_SYNTH_TRACE_UNSUPPORTED_PAIR,
        .dsp_steps = 99u,
        .lo = 0x0102u,
        .hi = 0x0030u,
        .p0c = 0x0010u,
        .pc = 0x4567u,
    };
    FILE *capture = synth_trace_tmpfile();
    char actual[sizeof expected];
    size_t length;
    int saved_stderr;

    assert(capture != NULL);
    saved_stderr = dup(STDERR_FILENO);
    assert(saved_stderr >= 0);
    assert(fflush(stderr) == 0);
    assert(dup2(fileno(capture), STDERR_FILENO) >= 0);

    dsp54_synth_trace_emit(&p31);
    dsp54_synth_trace_emit(&pair);

    assert(fflush(stderr) == 0);
    assert(dup2(saved_stderr, STDERR_FILENO) >= 0);
    close(saved_stderr);

    assert(fseek(capture, 0, SEEK_SET) == 0);
    length = fread(actual, 1u, sizeof actual - 1u, capture);
    actual[length] = '\0';
    assert(ferror(capture) == 0);
    fclose(capture);
    assert(length == sizeof expected - 1u);
    assert(memcmp(actual, expected, sizeof expected - 1u) == 0);

    for (int first = 0; first <= 1; ++first) {
        check_timed_output_policy(NULL, first);
        check_timed_output_policy("1", first);
        check_timed_output_policy("0", first);
        check_timed_output_policy("", first);
    }

    puts("test_dsp54_synth_trace: OK");
    return 0;
}
