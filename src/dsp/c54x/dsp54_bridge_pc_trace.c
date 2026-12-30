/* The two PC probes observe the same pre-grant boundary. Keep their
 * status reads independent so the private observation audit still counts
 * each enabled probe. All reads use the diagnostic accessors. */
#include "dsp54_bridge_diag.h"

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
#include "dct3_dsp54.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { PCWHEN_CAPACITY = 8 };

typedef struct {
    uint64_t trace_at;
    int trace_left;
    uint64_t when_after;
    uint16_t pc[PCWHEN_CAPACITY];
    int hits[PCWHEN_CAPACITY];
    unsigned count;
    int limit;
} PcTrace;

static void pc_trace_configure(PcTrace *trace)
{
    const char *start = getenv("DSP54_PCTRACE");
    if (start && *start) {
        long step = strtol(start, NULL, 0);
        const char *length = getenv("DSP54_PCTRACEN");
        trace->trace_at = step > 0 ? (uint64_t)step : 0;
        trace->trace_left = length && *length ? atoi(length) : 400;
    }

    const char *selected = getenv("DSP54_PCWHEN");
    if (selected && *selected) {
        const char *after = getenv("DSP54_PCWHENAFTER");
        const char *max = getenv("DSP54_PCWHENMAX");
        trace->when_after = after && *after ? strtoull(after, NULL, 0) : 0;
        trace->limit = max && *max ? atoi(max) : 0;
        if (trace->limit <= 0)
            trace->limit = 16;

        /* Preserve the original list length and per-entry hit limits. */
        char list[64], *cursor;
        snprintf(list, sizeof list, "%s", selected);
        for (char *entry = strtok_r(list, ",", &cursor);
             entry && trace->count < PCWHEN_CAPACITY;
             entry = strtok_r(NULL, ",", &cursor))
            trace->pc[trace->count++] = (uint16_t)strtoul(entry, NULL, 0);
    }
}

static void pc_when_report(const Dsp54 *dsp, uint64_t steps, uint16_t pc, int hit)
{
    /* Keep the diagnostic address and its printed label together. */
    static const uint16_t addresses[] = {
        0x0284, 0x06AB, 0x06BC, 0x06D8, 0x06E3,
        0x1835, 0x1838, 0x091F, 0x1932, 0x1949,
        0x194A, 0x0000, 0x0001, 0x0002, 0x0003,
        0x0004, 0x0005, 0x0006, 0x0007, 0x00AA,
        0x00AB, 0x00AC, 0x00AD, 0x00AF, 0x0285,
        0x03FD, 0x0E12, 0x0E13, 0x0E14, 0x0E15,
        0x194B, 0x194C, 0x195C, 0x195D, 0x195E,
        0x195F, 0x1960, 0x1961, 0x1962, 0x1963,
    };
    enum { COUNT = sizeof addresses / sizeof addresses[0],
           WIDTH = sizeof(" 0000=0000") - 1 };
    char fields[COUNT * WIDTH + 1];
    for (unsigned i = 0; i < COUNT; ++i) {
        uint16_t value = dsp54_diag_data_peek(dsp, addresses[i]);
        if (snprintf(fields + i * WIDTH, WIDTH + 1, " %04X=%04X",
                     addresses[i], value) != WIDTH)
            return;
    }
    fprintf(stderr, "[pcwhen] PC=0x%04X hit #%d @dsp_steps=%lluk%s\n",
            pc, hit, (unsigned long long)(steps / 1000), fields);
}

void dsp54_diag_pre_step(const Dsp54 *dsp, uint64_t dsp_steps)
{
    static PcTrace trace;
    static int configured;
    if (!configured) {
        pc_trace_configure(&trace);
        configured = 1;
    }
    if (trace.trace_left > 0 && dsp_steps >= trace.trace_at) {
        Dsp54Status status;
        dsp54_diag_status(dsp, &status);
        fprintf(stderr, "%04X ", status.pc);
        if (--trace.trace_left == 0)
            fprintf(stderr, "\n[dsp54] PCTRACE done\n");
    }
    if (trace.count && dsp_steps >= trace.when_after) {
        Dsp54Status status;
        dsp54_diag_status(dsp, &status);
        for (unsigned i = 0; i < trace.count; ++i) {
            if (status.pc == trace.pc[i] && trace.hits[i] < trace.limit)
                pc_when_report(dsp, dsp_steps, status.pc, ++trace.hits[i]);
        }
    }
}
#endif
