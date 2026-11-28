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
        "[dsp54] WARM-BOOT block homes: 0xD80=0x0001(loader2?7726) "
        "0xD00=0x0002(IVT?FC00) 0x926=0x0003(sched) | "
        "bufA 0x900=0x0004 bufB 0xB00=0x0005\n"
        "[dsp54] F00DUMP (DSP 0xF00..0xF5F, true DARAM):\n"
        "  0x0F00: A000 A001 A002 A003 A004 A005 A006 A007\n"
        "  0x0F08: A008 A009 A00A A00B A00C A00D A00E A00F\n"
        "  0x0F10: A010 A011 A012 A013 A014 A015 A016 A017\n"
        "  0x0F18: A018 A019 A01A A01B A01C A01D A01E A01F\n"
        "  0x0F20: A020 A021 A022 A023 A024 A025 A026 A027\n"
        "  0x0F28: A028 A029 A02A A02B A02C A02D A02E A02F\n"
        "  0x0F30: A030 A031 A032 A033 A034 A035 A036 A037\n"
        "  0x0F38: A038 A039 A03A A03B A03C A03D A03E A03F\n"
        "  0x0F40: A040 A041 A042 A043 A044 A045 A046 A047\n"
        "  0x0F48: A048 A049 A04A A04B A04C A04D A04E A04F\n"
        "  0x0F50: A050 A051 A052 A053 A054 A055 A056 A057\n"
        "  0x0F58: A058 A059 A05A A05B A05C A05D A05E A05F\n"
        "[dsp54] F00DUMP also 0xD00..0xD0F (rehomed IVT?): "
        "B000 B001 B002 B003 B004 B005 B006 B007 "
        "B008 B009 B00A B00B B00C B00D B00E B00F\n"
        "[dsp54] DSPRST: WARM BOOT (release #2) -> 0xFF80, "
        "CPU reset + DARAM PRESERVED @dsp_steps=34k\n"
        "[dsp54] WARNING: loader1 NOT uploaded by the MCU "
        "(DSP[0xF00]=0x1234, expected 0xF7BB) — the DSP will not boot. "
        "Check the HPI bulk-upload window mapping "
        "(ModelProfile.dsp_hpi_alias_base) for this model.\n"
        "[dsp54] loader1 present from MCU STM upload "
        "(DSP[0xF00]=0xF7BB) — faithful\n"
        "[dsp54] RELEASE header api_ram[0x7B..0x81] = "
        "destA=1001 destB=1002 remHi=1003 remLo=1004 "
        "mbox0=1005 mbox1=1006 len=1007\n"
        "[dsp54] DSPRST: DSP RELEASED (0x20002 bit0=1) "
        "-> reset vec 0xFF80 @dsp_steps=45k\n"
        "[dsp54] DSPRST: DSP HELD in reset (0x20002 bit0=0) "
        "@dsp_steps=46k\n"
        "[dsp54] RING-DOORBELL(legacy) [0x20008] bit1 -> vec 18 "
        "@dsp_steps=47k\n"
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
    event.kind = DSP54_RESET_TRACE_WARM_HOMES;
    for (unsigned i = 0; i < DSP54_RESET_TRACE_WARM_HOME_WORDS; ++i)
        event.warm_homes[i] = (uint16_t)(i + 1u);
    dsp54_reset_trace_emit(&event);

    memset(&event, 0, sizeof event);
    event.kind = DSP54_RESET_TRACE_F00DUMP;
    for (unsigned i = 0; i < DSP54_RESET_TRACE_F00_WORDS; ++i)
        event.f00_words[i] = (uint16_t)(0xA000u + i);
    for (unsigned i = 0; i < DSP54_RESET_TRACE_IVT_WORDS; ++i)
        event.ivt_words[i] = (uint16_t)(0xB000u + i);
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
    event.kind = DSP54_RESET_TRACE_RELEASE_HEADER;
    for (unsigned i = 0; i < DSP54_RESET_TRACE_RELEASE_WORDS; ++i)
        event.release_header[i] = (uint16_t)(0x1001u + i);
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
    event.kind = DSP54_RESET_TRACE_RING_DOORBELL;
    event.dsp_steps = 47000u;
    event.intvec = 18;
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
