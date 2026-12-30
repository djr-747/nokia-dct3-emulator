#define _POSIX_C_SOURCE 200809L

#include "harness/diagnostics/dsp54_diag_edge_io.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static int failures;

#define CHECK(condition, description) do { \
    if (!(condition)) { \
        fprintf(stderr, "FAIL: %s\n", description); \
        ++failures; \
    } \
} while (0)

/* TMPDIR-aware tmpfile replacement: same repo idiom as dsp54_test_tmpfile
 * in tests/dsp54_bridge_test_common.h (which this minimal TU cannot include
 * without dragging machine/model headers). Bare tmpfile() pins /tmp, where
 * quota (EDQUOT) silently shortens captures into content-mismatch failures.
 * Try $TMPDIR, then worktree-local tmp/, then /tmp; only where the scratch
 * bytes land changes. */
static FILE *diag_edge_tmpfile(void)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    char path[1024];
    unsigned i;
    int fd = -1;

    if (tmpdir && *tmpdir &&
        snprintf(path, sizeof path, "%s/diag-edge-XXXXXX",
                 tmpdir) < (int)sizeof path)
        fd = mkstemp(path);
    for (i = 0u; fd < 0 && i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, sizeof path, "%s/diag-edge-XXXXXX",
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

static void clear_daramtrace_environment(void)
{
    unsetenv("DSP54_DARAMTRACE");
    unsetenv("DSP54_DARAMTRACE_MAX");
    unsetenv("DSP54_DARAMTRACE_AFTER");
    unsetenv("DSP54_DARAMTRACE_UNTIL");
}

static void clear_daramreadtrace_environment(void)
{
    unsetenv("DSP54_DARAMREADTRACE");
    unsetenv("DSP54_DARAMREADTRACE_PC");
    unsetenv("DSP54_DARAMREADTRACE_MAX");
    unsetenv("DSP54_DARAMREADTRACE_AFTER");
    unsetenv("DSP54_DARAMREADTRACE_UNTIL");
}

static void clear_cobba_producer_trace_environment(void)
{
    unsetenv("DSP54_COBBA_PRODUCER_TRACE");
    unsetenv("DSP54_COBBA_PRODUCER_TRACE_AFTER");
    unsetenv("DSP54_COBBA_PRODUCER_TRACE_UNTIL");
    unsetenv("DSP54_COBBA_PRODUCER_TRACE_MAX");
}

static size_t count_text(const char *text, const char *needle)
{
    size_t count = 0u;
    size_t needle_len = strlen(needle);
    while ((text = strstr(text, needle)) != NULL) {
        ++count;
        text += needle_len;
    }
    return count;
}

static void test_cobba_producer_trace_window_and_cap(void)
{
    const Dsp54DiagEdgeConfig *config;
    FILE *capture;
    int saved_stderr;
    char *output = calloc(1u, 256u * 1024u);

    CHECK(output != NULL, "allocate producer trace capture");
    if (!output)
        return;

    clear_cobba_producer_trace_environment();
    dsp54_diag_edge_config_reset();
    CHECK(!dsp54_diag_edge_config()->cobba_producer_trace_on,
          "producer-word trace defaults off");
    CHECK(setenv("DSP54_COBBA_PRODUCER_TRACE", "1", 1) == 0,
          "enable producer-word trace");
    CHECK(setenv("DSP54_COBBA_PRODUCER_TRACE_AFTER", "20", 1) == 0,
          "set malformed producer range lower bound");
    CHECK(setenv("DSP54_COBBA_PRODUCER_TRACE_UNTIL", "10", 1) == 0,
          "set reversed producer range upper bound");
    dsp54_diag_edge_config_reset();
    CHECK(!dsp54_diag_edge_config()->cobba_producer_trace_on,
          "reversed producer qS interval disables trace");

    setenv("DSP54_COBBA_PRODUCER_TRACE_AFTER", "bad", 1);
    setenv("DSP54_COBBA_PRODUCER_TRACE_UNTIL", "1991", 1);
    dsp54_diag_edge_config_reset();
    CHECK(!dsp54_diag_edge_config()->cobba_producer_trace_on,
          "malformed producer qS interval disables trace");

    setenv("DSP54_COBBA_PRODUCER_TRACE_AFTER", "1000", 1);
    setenv("DSP54_COBBA_PRODUCER_TRACE_UNTIL", "1991", 1);
    setenv("DSP54_COBBA_PRODUCER_TRACE_MAX", "992", 1);
    dsp54_diag_edge_config_reset();
    config = dsp54_diag_edge_config();
    CHECK(config->cobba_producer_trace_on &&
          config->cobba_producer_trace_gate.valid &&
          config->cobba_producer_trace_gate.after == 1000u &&
          config->cobba_producer_trace_gate.until == 1991u &&
          config->cobba_producer_trace_max == 992u,
          "producer trace admits a bounded explicit inclusive qS window");

    capture = diag_edge_tmpfile();
    saved_stderr = dup(STDERR_FILENO);
    CHECK(capture != NULL && saved_stderr >= 0,
          "create producer trace capture");
    if (!capture || saved_stderr < 0) {
        if (capture)
            fclose(capture);
        if (saved_stderr >= 0)
            close(saved_stderr);
        clear_cobba_producer_trace_environment();
        dsp54_diag_edge_config_reset();
        free(output);
        return;
    }
    CHECK(dup2(fileno(capture), STDERR_FILENO) >= 0,
          "redirect producer trace stderr");
    dsp54_diag_edge_cobba_producer_word(
        999u, 0xEEEEu, 'I', 'F', 1u, 30u, 7u, 9u, 0, 5u, 2u);
    for (uint32_t i = 0u; i < 992u; ++i)
        dsp54_diag_edge_cobba_producer_word(
            1000u + i, (uint16_t)(0x1000u + i),
            (i & 1u) ? 'Q' : 'I', 'S', 42u, 31u + i / 32u,
            7u, i, 0, i, 2u);
    dsp54_diag_edge_cobba_producer_word(
        1992u, 0xFFFFu, 'Q', 'F', 42u, 32u, 7u, 9u, 1, 5u, 2u);
    dsp54_diag_edge_cobba_producer_word(
        1000u, 0xAAAAu, 'I', 'S', 42u, 33u, 7u, 10u, 0, 6u, 2u);
    fflush(stderr);
    CHECK(dup2(saved_stderr, STDERR_FILENO) >= 0,
          "restore producer trace stderr");
    close(saved_stderr);
    rewind(capture);
    size_t used = fread(output, 1u, 256u * 1024u - 1u, capture);
    output[used] = '\0';
    CHECK(count_text(output, "[rf] COBBA-PRODUCER-WORD #") == 992u,
          "qS filtering occurs before cap and exactly the configured rows emit");
    CHECK(strstr(output,
          "#1 qs=1000 word=1000 lane=I burst=S arfcn=002a block=31 "
          "capture=7/0/0 fifo=0 dropped=2") != NULL,
          "producer trace serializes first IQ/provenance tuple");
    CHECK(strstr(output,
          "#992 qs=1991 word=13df lane=Q burst=S arfcn=002a block=61 "
          "capture=7/991/0 fifo=991 dropped=2") != NULL,
          "producer trace serializes final IQ/provenance tuple and cap");
    fclose(capture);
    clear_cobba_producer_trace_environment();
    dsp54_diag_edge_config_reset();
    free(output);
}

static void test_p29trace_step_window(void)
{
    const Dsp54DiagEdgeConfig *config;

    unsetenv("DSP54_P29TRACE_AFTER");
    unsetenv("DSP54_P29TRACE_UNTIL");
    dsp54_diag_edge_config_reset();
    CHECK(dsp54_diag_edge_p29trace_admit(0u) &&
          dsp54_diag_edge_p29trace_admit(UINT64_MAX),
          "absent P29 step bounds preserve unfiltered tracing");

    setenv("DSP54_P29TRACE_AFTER", "10", 1);
    setenv("DSP54_P29TRACE_UNTIL", "20", 1);
    dsp54_diag_edge_config_reset();
    config = dsp54_diag_edge_config();
    CHECK(config->p29trace_gate.valid &&
          dsp54_diag_edge_p29trace_admit(10u) &&
          dsp54_diag_edge_p29trace_admit(20u) &&
          !dsp54_diag_edge_p29trace_admit(9u) &&
          !dsp54_diag_edge_p29trace_admit(21u),
          "P29 step bounds admit inclusive endpoints only");

    setenv("DSP54_P29TRACE_AFTER", "21", 1);
    dsp54_diag_edge_config_reset();
    CHECK(!dsp54_diag_edge_config()->p29trace_gate.valid &&
          !dsp54_diag_edge_p29trace_admit(21u),
          "reversed P29 step bounds disable tracing safely");
    setenv("DSP54_P29TRACE_AFTER", "not-a-step", 1);
    dsp54_diag_edge_config_reset();
    CHECK(!dsp54_diag_edge_config()->p29trace_gate.valid &&
          !dsp54_diag_edge_p29trace_admit(0u),
          "malformed P29 step bound disables tracing safely");

    unsetenv("DSP54_P29TRACE_AFTER");
    unsetenv("DSP54_P29TRACE_UNTIL");
    dsp54_diag_edge_config_reset();
}

static void test_daramreadtrace_insn_gate_contract(void)
{
    const Dsp54DiagEdgeConfig *config;

    clear_daramreadtrace_environment();
    CHECK(setenv("DSP54_DARAMREADTRACE", "0x100,0x100", 1) == 0,
          "set DARAMREADTRACE selector");
    dsp54_diag_edge_config_reset();
    config = dsp54_diag_edge_config();
    CHECK(config->daramread_gate.valid &&
          !config->daramread_gate.has_after &&
          !config->daramread_gate.has_until,
          "absent DARAMREADTRACE instruction gates admit by default");
    CHECK(dsp54_diag_daramread_insn_admit(0u) &&
          dsp54_diag_daramread_insn_admit(UINT32_MAX),
          "absent DARAMREADTRACE gates do not restrict rows");

    setenv("DSP54_DARAMREADTRACE_AFTER", "0", 1);
    setenv("DSP54_DARAMREADTRACE_UNTIL", "0", 1);
    dsp54_diag_edge_config_reset();
    config = dsp54_diag_edge_config();
    CHECK(config->daramread_gate.valid &&
          config->daramread_gate.after == 0u &&
          config->daramread_gate.until == 0u,
          "zero instruction gate parses as a real bound");
    CHECK(dsp54_diag_daramread_insn_admit(0u) &&
          !dsp54_diag_daramread_insn_admit(1u),
          "zero instruction gate is inclusive");

    setenv("DSP54_DARAMREADTRACE_AFTER", "10", 1);
    setenv("DSP54_DARAMREADTRACE_UNTIL", "20", 1);
    setenv("DSP54_DARAMREADTRACE_MAX", "2", 1);
    dsp54_diag_edge_config_reset();
    config = dsp54_diag_edge_config();
    CHECK(dsp54_diag_daramread_insn_admit(9u) == 0 &&
          dsp54_diag_daramread_insn_admit(10u) &&
          dsp54_diag_daramread_insn_admit(20u) &&
          dsp54_diag_daramread_insn_admit(21u) == 0,
          "instruction gate admits both inclusive endpoints only");
    CHECK(config->daramread_max == 2u,
          "instruction gate leaves the existing read cap unchanged");
    CHECK(dsp54_diag_daramread_insn_admit(10u) && config->daramread_max == 2u,
          "gate admission does not consume or mutate the read cap");

    setenv("DSP54_DARAMREADTRACE_AFTER", "20", 1);
    setenv("DSP54_DARAMREADTRACE_UNTIL", "10", 1);
    dsp54_diag_edge_config_reset();
    config = dsp54_diag_edge_config();
    CHECK(!config->daramread_gate.valid &&
          !dsp54_diag_daramread_insn_admit(10u),
          "reversed instruction gate fails closed like DARAMTRACE");

    clear_daramreadtrace_environment();
    dsp54_diag_edge_config_reset();
}

static void test_daramreadtrace_emit_gate_contract(void)
{
    Dsp54DiagEdgeEvent event = {
        .kind = DSP54_DIAG_EDGE_DARAMREAD,
        .data.daramread = {
            .host = 1u, .rtc = 2u, .pc = 0x1234u,
            .addr = 0x0100u, .value = 0xCAFEu
        }
    };
    FILE *capture;
    int saved_stderr;
    char output[512] = {0};
    const Dsp54DiagEdgeConfig *config;

    clear_daramreadtrace_environment();
    setenv("DSP54_DARAMREADTRACE", "0x100,0x100", 1);
    setenv("DSP54_DARAMREADTRACE_AFTER", "10", 1);
    setenv("DSP54_DARAMREADTRACE_UNTIL", "20", 1);
    setenv("DSP54_DARAMREADTRACE_MAX", "2", 1);
    dsp54_diag_edge_config_reset();
    config = dsp54_diag_edge_config();
    capture = diag_edge_tmpfile();
    saved_stderr = dup(STDERR_FILENO);
    CHECK(capture != NULL && saved_stderr >= 0,
          "create DARAMREADTRACE gate capture");
    if (!capture || saved_stderr < 0) {
        if (capture)
            fclose(capture);
        if (saved_stderr >= 0)
            close(saved_stderr);
        clear_daramreadtrace_environment();
        dsp54_diag_edge_config_reset();
        return;
    }

    event.data.daramread.insn = 9u;
    CHECK(dup2(fileno(capture), STDERR_FILENO) >= 0,
          "redirect DARAMREADTRACE stderr");
    dsp54_diag_edge_emit(&event);
    event.data.daramread.insn = 10u;
    dsp54_diag_edge_emit(&event);
    fflush(stderr);
    CHECK(dup2(saved_stderr, STDERR_FILENO) >= 0,
          "restore DARAMREADTRACE stderr");
    close(saved_stderr);
    rewind(capture);
    CHECK(fread(output, 1u, sizeof output - 1u, capture) > 0u,
          "read DARAMREADTRACE gate output");
    CHECK(strstr(output, "dsp_insn=9") == NULL &&
          strstr(output, "dsp_insn=10") != NULL,
          "DARAMREADTRACE emits only admitted instruction rows");
    CHECK(config->daramread_max == 2u,
          "DARAMREADTRACE gate does not mutate its configured cap");
    fclose(capture);
    clear_daramreadtrace_environment();
    dsp54_diag_edge_config_reset();
}

static void test_store_trace_config(void)
{
    static const char *const invalid[] = {
        "0x80-0x90,",
        "0x80-0x90,,0xa0-0xb0",
        ",0x80-0x90",
        "0x80-0x90;;0xa0-0xb0",
        "1,2,3", "0x10-", "-1", "+1", "2,1", "0x10000", "0-0x10000",
        "0xffff-0xffff,2-1", "1-2,3-4x", "1-2;3",
        "0-1,2-3,4-5,6-7,8-9,10-11,12-13,14-15,16-17"
    };

    for (size_t i = 0u; i < sizeof invalid / sizeof invalid[0]; ++i) {
        clear_daramtrace_environment();
        CHECK(setenv("DSP54_DARAMTRACE", invalid[i], 1) == 0,
              "set malformed DARAMTRACE");
        dsp54_diag_edge_config_reset();
        const Dsp54DiagEdgeConfig *config = dsp54_diag_edge_config();
        CHECK(config->daramtrace_range_count == 0u,
              "malformed DARAMTRACE must discard partial ranges");
    }

    clear_daramtrace_environment();
    CHECK(setenv("DSP54_DARAMTRACE", "0x80-0x90;0xa0-0xb0", 1) == 0,
          "set valid DARAMTRACE");
    dsp54_diag_edge_config_reset();
    const Dsp54DiagEdgeConfig *config = dsp54_diag_edge_config();
    CHECK(config->daramtrace_max == 131072u, "multi-range output is bounded by default");
    CHECK(config->daramtrace_range_count == 2u,
          "valid multi-range selector retains both ranges");
    CHECK(config->daramtrace_ranges[0].lo == 0x80u &&
          config->daramtrace_ranges[1].hi == 0xb0u,
          "valid multi-range selector preserves endpoints");

    setenv("DSP54_DARAMTRACE", "0xffff", 1);
    dsp54_diag_edge_config_reset();
    config = dsp54_diag_edge_config();
    CHECK(config->daramtrace_range_count == 1u &&
          config->daramtrace_ranges[0].lo == UINT16_MAX &&
          config->daramtrace_ranges[0].hi == UINT16_MAX &&
          config->daramtrace_max == 131072u, "single word, same bounded default");
    setenv("DSP54_DARAMTRACE", "0,0xffff", 1);
    dsp54_diag_edge_config_reset();
    config = dsp54_diag_edge_config();
    CHECK(config->daramtrace_range_count == 1u &&
          config->daramtrace_ranges[0].lo == 0u &&
          config->daramtrace_ranges[0].hi == UINT16_MAX, "inclusive address pair");

    const char *const limits[] = {"", "0", "-1", "42bad", "18446744073709551616"};
    for (unsigned i = 0; i < sizeof limits / sizeof limits[0]; ++i) {
        setenv("DSP54_DARAMTRACE_MAX", limits[i], 1);
        dsp54_diag_edge_config_reset();
        CHECK(!dsp54_diag_edge_config()->daramtrace_range_count,
              "empty, zero or invalid cap disables store callbacks");
    }
    unsetenv("DSP54_DARAMTRACE_MAX");
    setenv("DSP54_DARAMTRACE_AFTER", "9", 1);
    setenv("DSP54_DARAMTRACE_UNTIL", "8", 1);
    dsp54_diag_edge_config_reset();
    CHECK(!dsp54_diag_edge_config()->daramtrace_range_count,
          "reversed host interval disables store callbacks");
    clear_daramtrace_environment();
    dsp54_diag_edge_config_reset();
}

static void test_store_output_width(void)
{
    Dsp54DiagEdgeEvent event = {
        .kind = DSP54_DIAG_EDGE_DARAMTRACE_RAW
    };
    FILE *capture = diag_edge_tmpfile();
    int saved_stderr = dup(STDERR_FILENO);
    char output[512] = {0};

    CHECK(capture != NULL, "create stderr capture file");
    CHECK(saved_stderr >= 0, "duplicate stderr descriptor");
    if (!capture || saved_stderr < 0) {
        if (capture)
            fclose(capture);
        if (saved_stderr >= 0)
            close(saved_stderr);
        return;
    }

    event.data.daramtrace.host = UINT64_C(4294967299);
    event.data.daramtrace.addr = 0x2627u;
    event.data.daramtrace.new_value = 0x0080u;
    fflush(stderr);
    CHECK(dup2(fileno(capture), STDERR_FILENO) >= 0,
          "redirect stderr to capture file");
    dsp54_diag_edge_emit(&event);
    fflush(stderr);
    CHECK(dup2(saved_stderr, STDERR_FILENO) >= 0,
          "restore stderr descriptor");
    close(saved_stderr);
    rewind(capture);
    CHECK(fgets(output, sizeof output, capture) != NULL,
          "read captured event output");
    CHECK(strstr(output, "host=4294967299 addr=2627 old=0000 new=0080") != NULL,
          "the generic store trace preserves long timestamps and the observed bit");
    fclose(capture);
}

int main(void)
{
    test_cobba_producer_trace_window_and_cap();
    test_p29trace_step_window();
    test_daramreadtrace_insn_gate_contract();
    test_daramreadtrace_emit_gate_contract();
    test_store_trace_config();
    test_store_output_width();
    if (failures) {
        fprintf(stderr, "dsp54 diag edge: %d failure(s)\n", failures);
        return 1;
    }
    puts("dsp54 diag edge: PASS");
    return 0;
}
