/* Bounded MCU-to-DSP HPI address watch. The harness owns the budget. */
#include "dsp/host/dsp54_upload_trace.h"

#include <stdio.h>
#include <stdlib.h>

static struct {
    int configured;
    bool requested;
    unsigned first, last, remaining;
} watch;

bool dsp54_upload_trace_requested(void)
{
    if (!watch.configured) {
        const char *range = getenv("DSP54_CELLWATCH");
        watch.requested = range != NULL;
        if (range && sscanf(range, "%x:%x", &watch.first, &watch.last) == 2)
            watch.remaining = 200000u;
        watch.configured = 1;
    }
    return watch.requested;
}

bool dsp54_upload_trace_take(uint32_t word)
{
    if (!watch.configured)
        dsp54_upload_trace_requested();
    if (!watch.remaining || word < watch.first || word > watch.last)
        return false;
    --watch.remaining;
    return true;
}

void dsp54_upload_trace_emit(const Dsp54UploadTraceEvent *event)
{
    if (!event)
        return;
    fprintf(stderr,
            "[dsp54] CELLWATCH-MCU [0x%04X] <- 0x%04X "
            "mcu_pc=0x%06X @%lluk\n",
            (unsigned)event->word_index, (unsigned)event->value,
            (unsigned)event->mcu_pc,
            (unsigned long long)(event->dsp_steps / 1000u));
}
