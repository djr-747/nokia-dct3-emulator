/* Focused exact-output test for typed C54x reset/upload/injection diagnostics. */
#define _POSIX_C_SOURCE 200809L

#include "dsp/host/dsp54_reset_trace.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* TMPDIR-aware tmpfile replacement: same repo idiom as dsp54_test_tmpfile
 * in tests/dsp54_bridge_test_common.h. Bare tmpfile() pins /tmp, where
 * quota (EDQUOT) silently shortens captures into exact-output mismatches.
 * Try $TMPDIR, then worktree-local tmp/, then /tmp. */
static FILE *reset_trace_tmpfile(void)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    char path[1024];
    unsigned i;
    int fd = -1;

    if (tmpdir && *tmpdir &&
        snprintf(path, sizeof path, "%s/reset-trace-XXXXXX",
                 tmpdir) < (int)sizeof path)
        fd = mkstemp(path);
    for (i = 0u; fd < 0 && i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, sizeof path, "%s/reset-trace-XXXXXX",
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
        "[dsp54] DSPRESETCTRL 0x20002 <= 0x0001 (size 2) @dsp_steps=12k\n"
        "[dsp54] DSPRST: WARM BOOT (release #2) -> 0xFF80, "
        "CPU reset + DARAM PRESERVED @dsp_steps=34k\n"
        "[dsp54] WARNING: loader1 NOT uploaded by the MCU "
        "(DSP[0xF00]=0x1234, expected 0xF7BB) — the DSP will not boot. "
        "Check the HPI bulk-upload window mapping "
        "(ModelProfile.dsp_hpi_alias_base) for this model.\n"
        "[dsp54] loader1 present from MCU STM upload "
        "(DSP[0xF00]=0xF7BB) — faithful\n"
        "[dsp54] DSPRST: DSP RELEASED (0x20002 bit0=1) "
        "-> reset vec 0xFF80 @dsp_steps=45k\n"
        "[dsp54] DSPRST: DSP HELD in reset (0x20002 bit0=0) "
        "@dsp_steps=46k\n"
        "[dsp54] MDISND-INJECT invalid or over-capacity spec; disarmed\n"
        "[dsp54] MDISND-INJECT #3 rejected tail=4 head=5 ring_words=64 "
        "record_words=12 (requires empty ring + one spare word)\n"
        "[dsp54] MDISND-INJECT #4 rejected invalid payload length 7\n"
        "[dsp54] MDISND-INJECT #5 origin=inject op=E5 len=6 "
        "tail 10->14 ring_words=64 @host=123456\n";
    Dsp54ResetTraceEvent event = {0};
    FILE *capture = reset_trace_tmpfile();
    char actual[sizeof expected];
    size_t length;
    int saved_stderr;

    assert(capture != NULL);
    saved_stderr = dup(STDERR_FILENO);
    assert(saved_stderr >= 0);
    assert(fflush(stderr) == 0);
    assert(dup2(fileno(capture), STDERR_FILENO) >= 0);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RESET_TRACE_RESET_CTRL;
    event.dsp_steps = 12000u;
    event.addr = 0x20002u;
    event.value = 1u;
    event.size = 2;
    dsp54_reset_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RESET_TRACE_WARM_BOOT;
    event.dsp_steps = 34000u;
    event.release_count = 2;
    event.warm_pc = 0xFF80u;
    dsp54_reset_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RESET_TRACE_LOADER_MISSING;
    event.dsp_word = 0x1234u;
    dsp54_reset_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RESET_TRACE_LOADER_PRESENT;
    dsp54_reset_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RESET_TRACE_RELEASED;
    event.dsp_steps = 45000u;
    dsp54_reset_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RESET_TRACE_HELD;
    event.dsp_steps = 46000u;
    dsp54_reset_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RESET_TRACE_INJECT_INVALID;
    dsp54_reset_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RESET_TRACE_INJECT_REJECT_FULL;
    event.record_index = 3u;
    event.tail = 4u;
    event.head = 5u;
    event.ring_words = 64u;
    event.record_words = 12u;
    dsp54_reset_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RESET_TRACE_INJECT_REJECT_PAYLOAD;
    event.record_index = 4u;
    event.payload_length = 7u;
    dsp54_reset_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RESET_TRACE_INJECT_ORIGIN;
    event.record_index = 5u;
    event.op = 0xE5u;
    event.payload_length = 6u;
    event.tail = 10u;
    event.new_tail = 14u;
    event.ring_words = 64u;
    event.host_cycle = 123456u;
    dsp54_reset_trace_emit(&event);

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

    puts("test_dsp54_reset_trace: OK");
    return 0;
}
