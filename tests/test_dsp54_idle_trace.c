#define _POSIX_C_SOURCE 200809L
#include "calypso_c54x_corepcwhen_diag.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static int failures;

static void check(int ok, const char *message)
{
    if (!ok) {
        fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}

/* TMPDIR-aware tmpfile replacement: same repo idiom as dsp54_test_tmpfile
 * in tests/dsp54_bridge_test_common.h. Bare tmpfile() pins /tmp, where
 * quota (EDQUOT) silently shortens captures into content-mismatch failures.
 * Try $TMPDIR, then worktree-local tmp/, then /tmp. */
static FILE *idle_trace_tmpfile(void)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    char path[1024];
    unsigned i;
    int fd = -1;

    if (tmpdir && *tmpdir &&
        snprintf(path, sizeof path, "%s/idle-trace-XXXXXX",
                 tmpdir) < (int)sizeof path)
        fd = mkstemp(path);
    for (i = 0u; fd < 0 && i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, sizeof path, "%s/idle-trace-XXXXXX",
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

static size_t capture_idle_trace(const C54xState *state, int repeats,
                                 char *output, size_t capacity)
{
    FILE *capture = idle_trace_tmpfile();
    int saved_stderr;
    size_t length;

    if (!capture)
        return 0u;
    fflush(stderr);
    saved_stderr = dup(STDERR_FILENO);
    if (saved_stderr < 0 || dup2(fileno(capture), STDERR_FILENO) < 0) {
        if (saved_stderr >= 0)
            close(saved_stderr);
        fclose(capture);
        return 0u;
    }
    for (int i = 0; i < repeats; ++i)
        c54x_idle_trace_emit(state);
    fflush(stderr);
    (void)dup2(saved_stderr, STDERR_FILENO);
    close(saved_stderr);

    rewind(capture);
    length = fread(output, 1u, capacity - 1u, capture);
    output[length] = '\0';
    fclose(capture);
    return length;
}

int main(void)
{
    static const uint16_t cells[] = {
        0x04FAu, 0x0866u, 0x2639u, 0x263Au,
        0x2F01u, 0x2F02u, 0x2F03u, 0x2F04u, 0x2F05u, 0x2F06u
    };
    C54xState *state = calloc(1u, sizeof *state);
    C54xState *before = malloc(sizeof *before);
    char output[8192];

    if (!state || !before) {
        fprintf(stderr, "FAIL: allocation\n");
        free(state);
        free(before);
        return 1;
    }
    state->pc = 0x4C95u;
    state->ar[2] = 0x1234u;
    state->ar[3] = 0x2345u;
    state->sp = 0x3456u;
    state->st0 = 0x4567u;
    state->st1 = 0x5678u;
    state->pmst = 0x6789u;
    state->imr = 0x789Au;
    state->ifr = 0x89ABu;
    state->ifr_unknown = 0x9ABCu;
    for (unsigned i = 0; i < sizeof cells / sizeof cells[0]; ++i)
        state->data[cells[i]] = (uint16_t)(0xA000u + i);
    memcpy(before, state, sizeof *state);

    (void)unsetenv("DSP54_IDLETRACE");
    (void)unsetenv("DSP54_IDLETRACE_PC");
    c54x_idle_trace_configure();
    check(capture_idle_trace(state, 1, output, sizeof output) == 0u,
          "disabled observer is silent by default");
    check(memcmp(state, before, sizeof *state) == 0,
          "disabled observer does not mutate C54x state");

    if (setenv("DSP54_IDLETRACE", "1", 1) != 0) {
        fprintf(stderr, "FAIL: setenv\n");
        ++failures;
    }
    c54x_idle_trace_configure();
    size_t output_len = capture_idle_trace(state, 40, output, sizeof output);
    check(output_len > 0u, "enabled observer emits a snapshot");
    check(strstr(output, "pc=4c95 ar2=1234 ar3=2345 sp=3456") != NULL,
          "snapshot contains PC, AR2/AR3, and SP");
    check(strstr(output, "st0=4567 st1=5678 pmst=6789 imr=789a ifr=89ab") != NULL,
          "snapshot contains status and interrupt registers");
    check(strstr(output, "04fa=a000 0866=a001 2639=a002 263a=a003") != NULL &&
          strstr(output, "2f01=a004 2f02=a005 2f03=a006 2f04=a007 2f05=a008 2f06=a009") != NULL,
          "snapshot contains requested DARAM cells");
    unsigned lines = 0u;
    for (const char *p = output; *p; ++p)
        if (*p == '\n')
            ++lines;
    check(lines == 32u, "repeated IDLE snapshots are capped at 32");
    check(memcmp(state, before, sizeof *state) == 0,
          "enabled observer does not mutate C54x state");

    check(setenv("DSP54_IDLETRACE_PC", "0x3509", 1) == 0,
          "set PC filter environment");
    c54x_idle_trace_configure();
    check(capture_idle_trace(state, 1, output, sizeof output) == 0u,
          "non-matching IDLE PC is silent");
    check(memcmp(state, before, sizeof *state) == 0,
          "non-matching PC filter does not mutate C54x state");

    state->pc = 0x3509u;
    memcpy(before, state, sizeof *state);
    c54x_idle_trace_configure();
    size_t matching_len = capture_idle_trace(state, 1, output, sizeof output);
    check(matching_len > 0u && strstr(output, "pc=3509") != NULL,
          "matching PC filter emits the requested IDLE snapshot");
    check(memcmp(state, before, sizeof *state) == 0,
          "matching PC filter does not mutate C54x state");

    free(before);
    free(state);
    if (failures) {
        fprintf(stderr, "dsp54 idle trace: %d failure(s)\n", failures);
        return 1;
    }
    puts("dsp54 idle trace: PASS");
    return 0;
}
