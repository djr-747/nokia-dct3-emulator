/* Focused exact-output test for the C54x HPI end-of-run report formatter. */
#define _POSIX_C_SOURCE 200809L

#include "dsp/host/dsp54_hpi_report_trace.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* TMPDIR-aware tmpfile replacement: same repo idiom as dsp54_test_tmpfile
 * in tests/dsp54_bridge_test_common.h. Bare tmpfile() pins /tmp, where
 * quota (EDQUOT) silently shortens captures into exact-output mismatches.
 * Try $TMPDIR, then worktree-local tmp/, then /tmp. */
static FILE *hpi_report_tmpfile(void)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    char path[1024];
    unsigned i;
    int fd = -1;

    if (tmpdir && *tmpdir &&
        snprintf(path, sizeof path, "%s/hpi-report-XXXXXX",
                 tmpdir) < (int)sizeof path)
        fd = mkstemp(path);
    for (i = 0u; fd < 0 && i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, sizeof path, "%s/hpi-report-XXXXXX",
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
        "[dsp54] HPI-OBSERVE true=7 (prev=3 next=4) nonconf=8 unresolved=2 unknown=9 dropped=10 discarded=11\n"
        "[dsp54] HPI-OBSERVE dsp_cycles=100 dsp_touches=200 touch_cycles=25 duty=0.2500 sup_recorded=12 exact_applied=13 exact_pending=14\n"
        "[dsp54] HPI-OBSERVE origin-exact: host_true=15 internal_true=16 (exact_all=17 sup=18 stalls_host_only=19)\n"
        "[dsp54] HPI-OBSERVE bucket host[131072..262143]: true=20 sup=21\n"
        "[dsp54] HPI-OBSERVE buckets: all zero\n"
        "[dsp54] HPI-OBSERVE touch #3: dsp[0x08AA] r=22 w=23\n";
    Dsp54HpiReportTraceEvent event = {0};
    FILE *capture = hpi_report_tmpfile();
    char actual[sizeof expected];
    size_t length;
    int saved_stderr;

    assert(capture != NULL);
    saved_stderr = dup(STDERR_FILENO);
    assert(saved_stderr >= 0);
    assert(fflush(stderr) == 0);
    assert(dup2(fileno(capture), STDERR_FILENO) >= 0);

    event.kind = DSP54_HPI_REPORT_TRACE_SUMMARY;
    event.true_total = 7u;
    event.true_prev = 3u;
    event.true_next = 4u;
    event.nonconf = 8u;
    event.unresolved = 2u;
    event.unknown = 9u;
    event.dropped = 10u;
    event.discarded = 11u;
    dsp54_hpi_report_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_HPI_REPORT_TRACE_CYCLES;
    event.dsp_cycles = 100u;
    event.dsp_touches = 200u;
    event.touch_cycles = 25u;
    event.sup_recorded = 12u;
    event.exact_applied = 13u;
    event.exact_pending = 14u;
    dsp54_hpi_report_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_HPI_REPORT_TRACE_ORIGIN;
    event.host_true = 15u;
    event.internal_true = 16u;
    event.exact_all = 17u;
    event.sup = 18u;
    event.stalls_host_only = 19u;
    dsp54_hpi_report_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_HPI_REPORT_TRACE_BUCKET;
    event.bucket_lo = 131072u;
    event.bucket_hi = 262143u;
    event.bucket_true = 20u;
    event.bucket_sup = 21u;
    dsp54_hpi_report_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_HPI_REPORT_TRACE_BUCKETS_EMPTY;
    dsp54_hpi_report_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_HPI_REPORT_TRACE_TOUCH;
    event.touch_rank = 3u;
    event.touch_addr = 0x08AAu;
    event.touch_reads = 22u;
    event.touch_writes = 23u;
    dsp54_hpi_report_trace_emit(&event);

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

    puts("test_dsp54_hpi_report_trace: OK");
    return 0;
}
