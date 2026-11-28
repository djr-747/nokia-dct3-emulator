/* Bounded HPI diagnostic policy and exact historical formatters. */

#include "dsp/host/dsp_hpi_trace.h"

#include <stdio.h>
#include <stdlib.h>

int dsp_hpi_trace_motch_start(uint64_t *start_cycle)
{
    static int initialized;
    static int enabled;
    static uint64_t start;

    if (!initialized) {
        const char *value = getenv("MO_TCH_DIAG");
        initialized = 1;
        enabled = value && *value;
        start = enabled ? (uint64_t)strtoull(value, NULL, 0) : 0u;
    }
    if (start_cycle)
        *start_cycle = start;
    return enabled;
}

static void format_words(char *out, size_t size,
                         const DspHpiTraceEvent *event)
{
    size_t used = 0u;

    if (!size)
        return;
    out[0] = '\0';
    for (unsigned i = 0; i < event->word_count &&
         i < DSP_HPI_TRACE_MAX_WORDS; ++i) {
        int written = snprintf(out + used, size - used, "%04x%c",
                               (unsigned)event->words[i],
                               (i + 1u < event->word_count) ? ' ' : '\0');
        if (written < 0)
            return;
        used += (size_t)written;
        if (used >= size)
            return;
    }
}

static void emit_motch(const DspHpiTraceEvent *event)
{
    char words[12u * 5u + 1u];

    format_words(words, sizeof words, event);
    fprintf(stderr,
            "[motch-hpi] host=%llu tail=%02x->%02x n=%u w0=%04x "
            "op=%02X len=%u words=%s%s\n",
            (unsigned long long)event->host_cycle,
            (unsigned)event->tail_old, (unsigned)event->tail_new,
            (unsigned)event->delta, (unsigned)event->first_word,
            (unsigned)event->op, (unsigned)event->length, words,
            event->truncated ? "..." : "");
}

void dsp_hpi_trace_emit(const DspHpiTraceEvent *event)
{
    if (!event)
        return;
    switch (event->kind) {
        case DSP_HPI_TRACE_MOTCH_HPI:
            emit_motch(event);
            break;
    }
}
