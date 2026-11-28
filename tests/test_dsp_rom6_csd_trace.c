/* Focused exact-output test for the typed ROM6 CSD diagnostic formatter. */
#define _POSIX_C_SOURCE 200809L

#include "dsp/host/dsp_rom6_csd_trace.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* TMPDIR-aware tmpfile replacement: same repo idiom as dsp54_test_tmpfile
 * in tests/dsp54_bridge_test_common.h. Bare tmpfile() pins /tmp, where
 * quota (EDQUOT) silently shortens captures into content-mismatch failures.
 * Try $TMPDIR, then worktree-local tmp/, then /tmp. */
static FILE *rom6_csd_tmpfile(void)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    char path[1024];
    unsigned i;
    int fd = -1;

    if (tmpdir && *tmpdir &&
        snprintf(path, sizeof path, "%s/rom6-csd-XXXXXX",
                 tmpdir) < (int)sizeof path)
        fd = mkstemp(path);
    for (i = 0u; fd < 0 && i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, sizeof path, "%s/rom6-csd-XXXXXX",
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

static void clear_event(DspRom6CsdTraceEvent *event,
                        DspRom6CsdTraceKind kind)
{
    memset(event, 0, sizeof *event);
    event->kind = kind;
}

int main(void)
{
    static const char expected[] =
        "[rom6] CSD: d2m RLP frame hdr=0x1234 vs=2 vr=3 est=1\n"
        "[rom6] CSD: ASSIGNMENT COMMAND -> TCH/F TN1 ARFCN 45 TSC 6 mode=0x03 (data 12.0k)\n"
        "[rom6] CSD: ASSIGNMENT COMPLETE (cause 0x00) — MS established on TCH @step=99\n"
        "[rom6] CSD: assignment done -> CONNECT on the traffic channel\n"
        "[rom6] CSD: ASSIGNMENT FAILURE (cause 0x6F) — MS stayed on the old channel\n"
        "[rom6] Ciphering-Mode-Complete -> MM connection active\n"
        "[rom6] CSD: duplicate SETUP on TI 0x81 (call already in state 2) — ignored, no handshake replay\n"
        "[rom6] CSD: CALL PROCEEDING confirms bearer (7 octets)\n"
        "[rom6] MO DATA(CSD) SETUP to 5551234 bearer=UDI/CSD-data (packet) -> PROCEEDING/ALERTING/CONNECT\n"
        "[rom6] MT CALL CONFIRMED received\n"
        "[rom6] MT CALL ALERTING received\n"
        "[rom6] MT CALL answered -> CONNECT ACKNOWLEDGE\n"
        "[rom6] CALL connected @step=1234\n"
        "[rom6] CSD: data path armed on logch=0xD9 — d2m 0x9C every 4 frames\n"
        "[rom6] CALL DISCONNECT -> RELEASE\n"
        "[rom6] CALL RELEASE COMPLETE -> channel release\n"
        "[rom6] MO SMS to 1234 text=\"hello\" -> CP/RP ACK\n";
    DspRom6CsdTraceEvent event;
    FILE *capture = rom6_csd_tmpfile();
    char actual[sizeof expected];
    size_t length;
    int saved_stderr;

    assert(capture != NULL);
    saved_stderr = dup(STDERR_FILENO);
    assert(saved_stderr >= 0);
    assert(fflush(stderr) == 0);
    assert(dup2(fileno(capture), STDERR_FILENO) >= 0);

    clear_event(&event, DSP_ROM6_CSD_TRACE_RLP_D2M);
    event.rlp_header = 0x1234u;
    event.rlp_vs = 2u;
    event.rlp_vr = 3u;
    event.rlp_established = 1u;
    dsp_rom6_csd_trace_emit(&event);

    clear_event(&event, DSP_ROM6_CSD_TRACE_ASSIGNMENT_COMMAND);
    event.timeslot = 1u;
    event.arfcn = 45u;
    event.tsc = 6u;
    event.mode = 0x03u;
    dsp_rom6_csd_trace_emit(&event);

    clear_event(&event, DSP_ROM6_CSD_TRACE_ASSIGNMENT_COMPLETE);
    event.cause = 0u;
    event.dsp_steps = 99u;
    dsp_rom6_csd_trace_emit(&event);
    clear_event(&event, DSP_ROM6_CSD_TRACE_ASSIGNMENT_DONE);
    dsp_rom6_csd_trace_emit(&event);

    clear_event(&event, DSP_ROM6_CSD_TRACE_ASSIGNMENT_FAILURE);
    event.cause = 0x6Fu;
    dsp_rom6_csd_trace_emit(&event);
    clear_event(&event, DSP_ROM6_CSD_TRACE_CIPHER_COMPLETE);
    dsp_rom6_csd_trace_emit(&event);

    clear_event(&event, DSP_ROM6_CSD_TRACE_DUPLICATE_SETUP);
    event.ti = 0x81u;
    event.call_state = 2u;
    dsp_rom6_csd_trace_emit(&event);
    clear_event(&event, DSP_ROM6_CSD_TRACE_CALL_PROCEEDING);
    event.bcap_len = 7u;
    dsp_rom6_csd_trace_emit(&event);

    clear_event(&event, DSP_ROM6_CSD_TRACE_MO_SETUP);
    event.bearer = DSP_ROM6_CSD_TRACE_BEARER_UDI;
    event.transfer_mode = 1u;
    strcpy(event.remote_number, "5551234");
    dsp_rom6_csd_trace_emit(&event);

    clear_event(&event, DSP_ROM6_CSD_TRACE_MT_CONFIRMED);
    dsp_rom6_csd_trace_emit(&event);
    clear_event(&event, DSP_ROM6_CSD_TRACE_MT_ALERTING);
    dsp_rom6_csd_trace_emit(&event);
    clear_event(&event, DSP_ROM6_CSD_TRACE_MT_ANSWERED);
    dsp_rom6_csd_trace_emit(&event);

    clear_event(&event, DSP_ROM6_CSD_TRACE_CALL_CONNECTED);
    event.dsp_steps = 1234u;
    dsp_rom6_csd_trace_emit(&event);
    clear_event(&event, DSP_ROM6_CSD_TRACE_DATA_ARMED);
    event.logch = 0xD9u;
    event.frames = 4u;
    dsp_rom6_csd_trace_emit(&event);
    clear_event(&event, DSP_ROM6_CSD_TRACE_CALL_DISCONNECT);
    dsp_rom6_csd_trace_emit(&event);
    clear_event(&event, DSP_ROM6_CSD_TRACE_CALL_RELEASE_COMPLETE);
    dsp_rom6_csd_trace_emit(&event);

    clear_event(&event, DSP_ROM6_CSD_TRACE_MO_SMS);
    strcpy(event.remote_number, "1234");
    strcpy(event.sms_text, "hello");
    dsp_rom6_csd_trace_emit(&event);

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

    puts("test_dsp_rom6_csd_trace: OK");
    return 0;
}
