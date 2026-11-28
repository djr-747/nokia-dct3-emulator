/* Focused exact-output test for the typed C54x lifecycle formatter. */
#define _POSIX_C_SOURCE 200809L

#include "dsp/host/dsp54_lifecycle_trace.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* TMPDIR-aware tmpfile replacement: same repo idiom as dsp54_test_tmpfile
 * in tests/dsp54_bridge_test_common.h. Bare tmpfile() pins /tmp, where
 * quota (EDQUOT) silently shortens captures into content-mismatch failures.
 * Try $TMPDIR, then worktree-local tmp/, then /tmp. */
static FILE *lifecycle_tmpfile(void)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    char path[1024];
    unsigned i;
    int fd = -1;

    if (tmpdir && *tmpdir &&
        snprintf(path, sizeof path, "%s/lifecycle-XXXXXX",
                 tmpdir) < (int)sizeof path)
        fd = mkstemp(path);
    for (i = 0u; fd < 0 && i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, sizeof path, "%s/lifecycle-XXXXXX",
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
        "[dsp54] image selection rejected: unknown for '/tmp/override.bin'\n"
        "[dsp54] image selection rejected: missing for profile default\n"
        "[dsp54] selected image '/tmp/missing.bin' is unavailable\n"
        "[dsp54] image '/tmp/bad.bin' geometry mismatch: 123 bytes\n"
        "[dsp54] DROM '/tmp/bad-drom.txt' rejected: malformed loaded=7 expected=16384\n"
        "[dsp54] selected DROM '/tmp/rom6-drom.txt' loaded=20480 expected=20480\n"
        "[dsp54] HPI-OBSERVE armed\n"
        "[dsp54] DSPHALT armed: freeze at PC=0x1234 hit #7\n"
        "[dsp54] DSPHALTSP armed: freeze when SP < 0x00F0\n"
        "[dsp54] UNIDARAM: OVLY window [0x800,0x2800) is a single shared store\n"
        "[dsp54] TIMER: on-chip timer armed (TINT vec 19, period (PRD+1)*(TDDR+1) insns)\n"
        "[dsp54] loaded /fw.bin (456 bytes) image=rom4 protocol=4 cosim=1 ratio=2 intvec=25\n"
        "[dsp54] warmup 1000 insns -> pc=0xABCD INTM=1 idle=0x3 INT2en=1\n";
    Dsp54LifecycleTraceEvent event = {0};
    FILE *capture = lifecycle_tmpfile();
    char actual[sizeof expected];
    size_t length;
    int saved_stderr;

    assert(capture != NULL);
    saved_stderr = dup(STDERR_FILENO);
    assert(saved_stderr >= 0);
    assert(fflush(stderr) == 0);
    assert(dup2(fileno(capture), STDERR_FILENO) >= 0);

    event.kind = DSP54_LIFECYCLE_TRACE_IMAGE_REJECTED_OVERRIDE;
    event.text = "unknown";
    event.path = "/tmp/override.bin";
    dsp54_lifecycle_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_LIFECYCLE_TRACE_IMAGE_REJECTED_DEFAULT;
    event.text = "missing";
    dsp54_lifecycle_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_LIFECYCLE_TRACE_IMAGE_UNAVAILABLE;
    event.path = "/tmp/missing.bin";
    dsp54_lifecycle_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_LIFECYCLE_TRACE_IMAGE_GEOMETRY_MISMATCH;
    event.bytes = 123u;
    event.path = "/tmp/bad.bin";
    dsp54_lifecycle_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_LIFECYCLE_TRACE_DROM_REJECTED;
    event.path = "/tmp/bad-drom.txt";
    event.drom_error = DSP54_DROM_LOAD_MALFORMED;
    event.drom_loaded_words = 7u;
    event.drom_expected_words = 16384u;
    dsp54_lifecycle_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_LIFECYCLE_TRACE_DROM_LOADED;
    event.path = "/tmp/rom6-drom.txt";
    event.drom_error = DSP54_DROM_LOAD_OK;
    event.drom_loaded_words = 20480u;
    event.drom_expected_words = 20480u;
    dsp54_lifecycle_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_LIFECYCLE_TRACE_HPI_OBSERVE_ARMED;
    dsp54_lifecycle_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_LIFECYCLE_TRACE_DSPHALT_ARMED;
    event.pc = 0x1234u;
    event.count = 7u;
    dsp54_lifecycle_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_LIFECYCLE_TRACE_DSPHALTSP_ARMED;
    event.pc = 0x00F0u;
    dsp54_lifecycle_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_LIFECYCLE_TRACE_UNIDARAM_ARMED;
    dsp54_lifecycle_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_LIFECYCLE_TRACE_TIMER_ARMED;
    dsp54_lifecycle_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_LIFECYCLE_TRACE_IMAGE_LOADED;
    event.bytes = 456u;
    event.protocol = 4u;
    event.cosim = 1;
    event.ratio = 2;
    event.intvec = 25;
    event.path = "/fw.bin";
    event.image = "rom4";
    dsp54_lifecycle_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_LIFECYCLE_TRACE_WARMUP;
    event.warmup = 1000;
    event.status_pc = 0xABCDu;
    event.status_intm = 1u;
    event.status_idle = 3u;
    event.status_int2en = 1u;
    dsp54_lifecycle_trace_emit(&event);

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

    puts("test_dsp54_lifecycle_trace: OK");
    return 0;
}
