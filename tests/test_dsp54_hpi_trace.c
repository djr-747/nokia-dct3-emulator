/* Focused exact-output test for the typed HPI diagnostic formatter. */
#define _POSIX_C_SOURCE 200809L

#include "dsp/host/dsp_hpi_trace.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* TMPDIR-aware tmpfile replacement: same repo idiom as dsp54_test_tmpfile
 * in tests/dsp54_bridge_test_common.h. Bare tmpfile() pins /tmp, where
 * quota (EDQUOT) silently shortens captures into exact-output mismatches.
 * Try $TMPDIR, then worktree-local tmp/, then /tmp. */
static FILE *hpi_trace_tmpfile(void)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    char path[1024];
    unsigned i;
    int fd = -1;

    if (tmpdir && *tmpdir &&
        snprintf(path, sizeof path, "%s/hpi-trace-XXXXXX",
                 tmpdir) < (int)sizeof path)
        fd = mkstemp(path);
    for (i = 0u; fd < 0 && i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, sizeof path, "%s/hpi-trace-XXXXXX",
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

int main(void)
{
    static const char expected[] =
        "[motch-hpi] host=100 tail=50->5d n=13 w0=3412 op=12 len=52 "
        "words=1000 1001 1002 1003 1004 1005 1006 1007 1008 1009 100a 100b...\n";
    DspHpiTraceEvent event = {0};
    FILE *capture = hpi_trace_tmpfile();
    char actual[sizeof expected];
    size_t length;
    int saved_stderr;

    assert(capture != NULL);
    saved_stderr = dup(STDERR_FILENO);
    assert(saved_stderr >= 0);
    assert(fflush(stderr) == 0);
    assert(dup2(fileno(capture), STDERR_FILENO) >= 0);

    event.kind = DSP_HPI_TRACE_MOTCH_HPI;
    event.host_cycle = 100u;
    event.tail_old = 0x50u;
    event.tail_new = 0x5Du;
    event.delta = 13u;
    event.word_count = 12u;
    event.first_word = 0x3412u;
    event.op = 0x12u;
    event.length = 52u;
    event.truncated = 1u;
    for (unsigned i = 0; i < event.word_count; ++i)
        event.words[i] = (uint16_t)(0x1000u + i);
    dsp_hpi_trace_emit(&event);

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

    puts("test_dsp54_hpi_trace: OK");
    return 0;
}
