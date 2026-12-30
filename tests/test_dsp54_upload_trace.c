/* Focused exact-output test for the typed C54x HPI write observers. */
#define _POSIX_C_SOURCE 200809L

#include "dsp/host/dsp54_upload_trace.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* TMPDIR-aware tmpfile replacement: same repo idiom as dsp54_test_tmpfile
 * in tests/dsp54_bridge_test_common.h. Bare tmpfile() pins /tmp, where
 * quota (EDQUOT) silently shortens captures into exact-output mismatches.
 * Try $TMPDIR, then worktree-local tmp/, then /tmp. */
static FILE *upload_trace_tmpfile(void)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    char path[1024];
    unsigned i;
    int fd = -1;

    if (tmpdir && *tmpdir &&
        snprintf(path, sizeof path, "%s/upload-trace-XXXXXX",
                 tmpdir) < (int)sizeof path)
        fd = mkstemp(path);
    for (i = 0u; fd < 0 && i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, sizeof path, "%s/upload-trace-XXXXXX",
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
        "[dsp54] CELLWATCH-MCU [0x0812] <- 0x3333 mcu_pc=0x123456 @10k\n";
    Dsp54UploadTraceEvent event = {0};
    FILE *capture = upload_trace_tmpfile();
    char actual[sizeof expected];
    size_t length;
    int saved_stderr;

    assert(capture != NULL);
    saved_stderr = dup(STDERR_FILENO);
    assert(saved_stderr >= 0);
    assert(fflush(stderr) == 0);
    assert(dup2(fileno(capture), STDERR_FILENO) >= 0);

    assert(setenv("DSP54_CELLWATCH", "0812:0x813", 1) == 0);
    assert(dsp54_upload_trace_requested());
    assert(!dsp54_upload_trace_take(0x811u));
    assert(!dsp54_upload_trace_take(0x814u));
    assert(dsp54_upload_trace_take(0x812u));
    for (unsigned i = 1; i < 200000u; ++i)
        assert(dsp54_upload_trace_take(0x813u));
    assert(!dsp54_upload_trace_take(0x812u));

    event.dsp_steps = 10000u;
    event.word_index = 0x812u;
    event.value = 0x3333u;
    event.mcu_pc = 0x123456u;
    dsp54_upload_trace_emit(&event);

    assert(fflush(stderr) == 0);
    assert(dup2(saved_stderr, STDERR_FILENO) >= 0);
    close(saved_stderr);

    assert(fseek(capture, 0, SEEK_SET) == 0);
    length = fread(actual, 1u, sizeof actual, capture);
    assert(length == sizeof expected - 1u);
    actual[length] = '\0';
    assert(ferror(capture) == 0);
    fclose(capture);
    assert(memcmp(actual, expected, sizeof expected - 1u) == 0);

    puts("test_dsp54_upload_trace: OK");
    return 0;
}
