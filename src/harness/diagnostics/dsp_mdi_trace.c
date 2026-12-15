/* Exact, bounded formatter for the shared MDI transport observer. */

#include "dsp/host/dsp_mdi_trace.h"

#include <inttypes.h>
#include <stdio.h>

static const char *direction_name(DspMdiTraceDirection direction)
{
    switch (direction) {
        case DSP_MDI_TRACE_M2D: return "m2d";
        case DSP_MDI_TRACE_D2M: return "d2m";
    }
    return NULL;
}

static const char *ring_name(DspMdiTraceRing ring)
{
    switch (ring) {
        case DSP_MDI_TRACE_SND: return "snd";
        case DSP_MDI_TRACE_RCV: return "rcv";
    }
    return NULL;
}

static void emit_record(const DspMdiTraceEvent *event)
{
    const char *direction = direction_name(event->direction);
    const char *ring = ring_name(event->ring);
    char line[1024];
    int used;

    if (!direction || !ring)
        return;
    used = snprintf(line, sizeof(line),
                    "[mdi] %-5s %s %s op=%02X len=%-3u word=%-3u step=%llu mcu=%llu data=",
                    event->tag, direction, ring, event->op, event->length,
                    (unsigned)event->word,
                    (unsigned long long)event->dsp_steps,
                    (unsigned long long)event->mcu_steps);
    if (used < 0)
        used = 0;
    for (unsigned i = 0; i < event->data_len &&
         (size_t)used + 3u < sizeof(line); ++i) {
        used += snprintf(line + used, sizeof(line) - (size_t)used,
                         "%02X", event->data[i]);
    }
    used += snprintf(line + used, sizeof(line) - (size_t)used,
                     " %s\n", event->origin);
    if (used > (int)sizeof(line))
        used = (int)sizeof(line);
    fwrite(line, 1u, (size_t)used, stdout);
    fflush(stdout);
}

static void emit_consumed(const DspMdiTraceEvent *event)
{
    const char *direction = direction_name(event->direction);
    const char *ring = ring_name(event->ring);

    if (!direction || !ring)
        return;
    printf("[mdi] %-5s %s %s CONSUMED %u->%u step=%llu mcu=%llu %s\n",
           event->tag, direction, ring, (unsigned)event->from,
           (unsigned)event->to, (unsigned long long)event->dsp_steps,
           (unsigned long long)event->mcu_steps, event->origin);
}

void dsp_mdi_trace_emit(const DspMdiTraceEvent *event)
{
    if (!event)
        return;
    switch (event->kind) {
        case DSP_MDI_TRACE_RECORD:
            emit_record(event);
            break;
        case DSP_MDI_TRACE_CONSUMED:
            emit_consumed(event);
            break;
    }
}

void dsp_mdi_trace_unmodeled(unsigned rom, uint64_t rtc, unsigned opcode,
                             unsigned length, unsigned head, unsigned tail)
{
    fprintf(stderr, "[hle-dsp-v2] unmodeled MDI ROM%u rtc=%" PRIu64
                    " opcode=0x%02x length=%u head=%u tail=%u\n",
            rom, rtc, opcode, length, head, tail);
}

void dsp_mdi_trace_unmodeled_short(unsigned rom, uint64_t rtc, unsigned word,
                                  unsigned head, unsigned tail)
{
    fprintf(stderr, "[hle-dsp-v2] unmodeled ROM%u short command rtc=%" PRIu64
                    " word=0x%04x opcode=0x%02x length=2 head=%u tail=%u\n",
            rom, rtc, word, word & 0xffu, head, tail);
}

void dsp_mdi_trace_unmodeled_sch(const DspMdiTraceSchCapture *capture)
{
    fprintf(stderr, "[hle-dsp-v2] unmodeled ROM4 neighbour SCH %s rtc=%" PRIu64
            " frame=%u arfcn=%u words=%u timing=%04x measured=%u alignment=%u correction=%d\n",
            capture->incomplete ? "capture" : "equalizer", capture->rtc, capture->frame,
            capture->arfcn, capture->words, capture->timing, capture->measured,
            capture->alignment, capture->correction);
}
