/* Exact formatters for bounded C54x reset, upload and injection diagnostics. */

#include "dsp/host/dsp54_reset_trace.h"

#include <stdio.h>

static unsigned long long steps_k(uint64_t steps)
{
    return (unsigned long long)(steps / 1000u);
}

void dsp54_reset_trace_emit(const Dsp54ResetTraceEvent *event)
{
    if (!event)
        return;

    switch (event->kind) {
        case DSP54_RESET_TRACE_RESET_CTRL:
            fprintf(stderr,
                    "[dsp54] DSPRESETCTRL 0x%05X <= 0x%04X (size %d) "
                    "@dsp_steps=%lluk\n",
                    (unsigned)event->addr, (unsigned)event->value, event->size,
                    steps_k(event->dsp_steps));
            break;
        case DSP54_RESET_TRACE_WARM_BOOT:
            fprintf(stderr,
                    "[dsp54] DSPRST: WARM BOOT (release #%d) -> 0x%04X, "
                    "CPU reset + DARAM PRESERVED @dsp_steps=%lluk\n",
                    event->release_count, (unsigned)event->warm_pc,
                    steps_k(event->dsp_steps));
            break;
        case DSP54_RESET_TRACE_LOADER_MISSING:
            fprintf(stderr,
                    "[dsp54] WARNING: loader1 NOT uploaded by the MCU "
                    "(DSP[0xF00]=0x%04X, expected 0xF7BB) — the DSP will not boot. "
                    "Check the HPI bulk-upload window mapping "
                    "(ModelProfile.dsp_hpi_alias_base) for this model.\n",
                    (unsigned)event->dsp_word);
            break;
        case DSP54_RESET_TRACE_LOADER_PRESENT:
            fprintf(stderr,
                    "[dsp54] loader1 present from MCU STM upload "
                    "(DSP[0xF00]=0xF7BB) — faithful\n");
            break;
        case DSP54_RESET_TRACE_RELEASED:
            fprintf(stderr,
                    "[dsp54] DSPRST: DSP RELEASED (0x20002 bit0=1) "
                    "-> reset vec 0xFF80 @dsp_steps=%lluk\n",
                    steps_k(event->dsp_steps));
            break;
        case DSP54_RESET_TRACE_HELD:
            fprintf(stderr,
                    "[dsp54] DSPRST: DSP HELD in reset (0x20002 bit0=0) "
                    "@dsp_steps=%lluk\n",
                    steps_k(event->dsp_steps));
            break;
        case DSP54_RESET_TRACE_INJECT_INVALID:
            fprintf(stderr,
                    "[dsp54] MDISND-INJECT invalid or over-capacity spec; "
                    "disarmed\n");
            break;
        case DSP54_RESET_TRACE_INJECT_REJECT_FULL:
            fprintf(stderr,
                    "[dsp54] MDISND-INJECT #%u rejected tail=%u head=%u "
                    "ring_words=%u record_words=%u (requires empty ring + "
                    "one spare word)\n",
                    (unsigned)event->record_index, (unsigned)event->tail,
                    (unsigned)event->head, (unsigned)event->ring_words,
                    (unsigned)event->record_words);
            break;
        case DSP54_RESET_TRACE_INJECT_REJECT_PAYLOAD:
            fprintf(stderr,
                    "[dsp54] MDISND-INJECT #%u rejected invalid payload "
                    "length %u\n",
                    (unsigned)event->record_index,
                    (unsigned)event->payload_length);
            break;
        case DSP54_RESET_TRACE_INJECT_ORIGIN:
            fprintf(stderr,
                    "[dsp54] MDISND-INJECT #%u origin=inject op=%02X len=%u "
                    "tail %u->%u ring_words=%u @host=%llu\n",
                    (unsigned)event->record_index, (unsigned)event->op,
                    (unsigned)event->payload_length, (unsigned)event->tail,
                    (unsigned)event->new_tail, (unsigned)event->ring_words,
                    (unsigned long long)event->host_cycle);
            break;
    }
}
