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
        "[dsp54] HPI write FIRST-TOUCH word 0x123 (mcu 0x10000) = 0xABCD @dsp_steps=12k\n"
        "[dsp54] CMDLOG #3 MDISND_TAIL word 0x52 (mcu 0x100A4) = 0x0042 @dsp_steps=45k\n"
        "[dsp54] HDRLOG #4 reply=0xAAAA @7k hdr[7B..7F]=0001 0002 0003 0004 0005 | low: 100=0010 126=0011 500=0012 580=0013 700=0014 | run: 926=0020 D00=0021 D80=0022 F00=0023\n"
        "[dsp54] HOMELOG: MCU->home k=0x500 (DSP 0x0D00) = 0x1111 @dsp_steps=8k\n"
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

    event.kind = DSP54_UPLOAD_TRACE_FIRST_TOUCH;
    event.dsp_steps = 12000u;
    event.word_index = 0x123u;
    event.addr = 0x10000u;
    event.value = 0xABCDu;
    dsp54_upload_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_UPLOAD_TRACE_CMDLOG;
    event.dsp_steps = 45000u;
    event.ordinal = 3u;
    event.word_index = 0x52u;
    event.addr = 0x100A4u;
    event.value = 0x0042u;
    dsp54_upload_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_UPLOAD_TRACE_HDRLOG;
    event.dsp_steps = 7000u;
    event.ordinal = 4u;
    event.value = 0xAAAAu;
    event.trigger_reply = 1u;
    for (unsigned i = 0; i < DSP54_UPLOAD_TRACE_HEADER_WORDS; ++i)
        event.header[i] = (uint16_t)(i + 1u);
    for (unsigned i = 0; i < DSP54_UPLOAD_TRACE_LOW_WORDS; ++i)
        event.low[i] = (uint16_t)(0x10u + i);
    for (unsigned i = 0; i < DSP54_UPLOAD_TRACE_RUN_WORDS; ++i)
        event.run[i] = (uint16_t)(0x20u + i);
    dsp54_upload_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_UPLOAD_TRACE_HOMELOG;
    event.dsp_steps = 8000u;
    event.word_index = 0x500u;
    event.value = 0x1111u;
    dsp54_upload_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_UPLOAD_TRACE_CELLWATCH;
    event.dsp_steps = 10000u;
    event.word_index = 0x812u;
    event.value = 0x3333u;
    event.mcu_pc = 0x123456u;
    dsp54_upload_trace_emit(&event);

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

    puts("test_dsp54_upload_trace: OK");
    return 0;
}
