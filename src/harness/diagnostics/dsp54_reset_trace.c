/* Exact formatters for bounded C54x reset, upload and injection diagnostics. */

#include "dsp/host/dsp54_reset_trace.h"

#include <stdio.h>

static unsigned long long steps_k(uint64_t steps)
{
    return (unsigned long long)(steps / 1000u);
}

static void emit_f00dump(const Dsp54ResetTraceEvent *event)
{
    fprintf(stderr, "[dsp54] F00DUMP (DSP 0xF00..0xF5F, true DARAM):");
    for (unsigned i = 0; i < DSP54_RESET_TRACE_F00_WORDS; ++i) {
        if ((i & 7u) == 0u)
            fprintf(stderr, "\n  0x%04X:", 0xF00u + i);
        fprintf(stderr, " %04X", (unsigned)event->f00_words[i]);
    }
    fprintf(stderr, "\n[dsp54] F00DUMP also 0xD00..0xD0F (rehomed IVT?):");
    for (unsigned i = 0; i < DSP54_RESET_TRACE_IVT_WORDS; ++i)
        fprintf(stderr, " %04X", (unsigned)event->ivt_words[i]);
    fprintf(stderr, "\n");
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
        case DSP54_RESET_TRACE_WARM_HOMES:
            fprintf(stderr,
                    "[dsp54] WARM-BOOT block homes: 0xD80=0x%04X(loader2?7726) "
                    "0xD00=0x%04X(IVT?FC00) 0x926=0x%04X(sched) | "
                    "bufA 0x900=0x%04X bufB 0xB00=0x%04X\n",
                    (unsigned)event->warm_homes[0],
                    (unsigned)event->warm_homes[1],
                    (unsigned)event->warm_homes[2],
                    (unsigned)event->warm_homes[3],
                    (unsigned)event->warm_homes[4]);
            break;
        case DSP54_RESET_TRACE_F00DUMP:
            emit_f00dump(event);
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
        case DSP54_RESET_TRACE_RELEASE_HEADER:
            fprintf(stderr,
                    "[dsp54] RELEASE header api_ram[0x7B..0x81] = "
                    "destA=%04X destB=%04X remHi=%04X remLo=%04X "
                    "mbox0=%04X mbox1=%04X len=%04X\n",
                    (unsigned)event->release_header[0],
                    (unsigned)event->release_header[1],
                    (unsigned)event->release_header[2],
                    (unsigned)event->release_header[3],
                    (unsigned)event->release_header[4],
                    (unsigned)event->release_header[5],
                    (unsigned)event->release_header[6]);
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
        case DSP54_RESET_TRACE_RING_DOORBELL:
            fprintf(stderr,
                    "[dsp54] RING-DOORBELL(legacy) [0x20008] bit1 -> vec %d "
                    "@dsp_steps=%lluk\n",
                    event->intvec, steps_k(event->dsp_steps));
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
