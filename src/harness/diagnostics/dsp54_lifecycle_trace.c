/* Exact startup diagnostics formatter for the C54x lifecycle observer. */

#include "dsp/host/dsp54_lifecycle_trace.h"

#include <stdio.h>

static const char *text_or_empty(const char *text)
{
    return text ? text : "";
}

void dsp54_lifecycle_trace_emit(const Dsp54LifecycleTraceEvent *event)
{
    if (!event)
        return;

    switch (event->kind) {
        case DSP54_LIFECYCLE_TRACE_IMAGE_REJECTED_OVERRIDE:
            fprintf(stderr,
                    "[dsp54] image selection rejected: %s for '%s'\n",
                    text_or_empty(event->text), text_or_empty(event->path));
            break;
        case DSP54_LIFECYCLE_TRACE_IMAGE_REJECTED_DEFAULT:
            fprintf(stderr,
                    "[dsp54] image selection rejected: %s for profile default\n",
                    text_or_empty(event->text));
            break;
        case DSP54_LIFECYCLE_TRACE_IMAGE_UNAVAILABLE:
            fprintf(stderr, "[dsp54] selected image '%s' is unavailable\n",
                    text_or_empty(event->path));
            break;
        case DSP54_LIFECYCLE_TRACE_IMAGE_GEOMETRY_MISMATCH:
            fprintf(stderr,
                    "[dsp54] image '%s' geometry mismatch: %llu bytes\n",
                    text_or_empty(event->path),
                    (unsigned long long)event->bytes);
            break;
        case DSP54_LIFECYCLE_TRACE_HPI_OBSERVE_ARMED:
            fprintf(stderr, "[dsp54] HPI-OBSERVE armed\n");
            break;
        case DSP54_LIFECYCLE_TRACE_DSPHALT_ARMED:
            fprintf(stderr,
                    "[dsp54] DSPHALT armed: freeze at PC=0x%04X hit #%u\n",
                    (unsigned)(event->pc & 0xFFFFu),
                    (unsigned)event->count);
            break;
        case DSP54_LIFECYCLE_TRACE_DSPHALTSP_ARMED:
            fprintf(stderr,
                    "[dsp54] DSPHALTSP armed: freeze when SP < 0x%04X\n",
                    (unsigned)(event->pc & 0xFFFFu));
            break;
        case DSP54_LIFECYCLE_TRACE_UNIDARAM_ARMED:
            fprintf(stderr,
                    "[dsp54] UNIDARAM: OVLY window [0x800,0x2800) is a single shared store\n");
            break;
        case DSP54_LIFECYCLE_TRACE_TIMER_ARMED:
            fprintf(stderr,
                    "[dsp54] TIMER: on-chip timer armed (TINT vec 19, period (PRD+1)*(TDDR+1) insns)\n");
            break;
        case DSP54_LIFECYCLE_TRACE_FIXED_CLOCK:
            fprintf(stderr,
                    "[dsp54] fixed DSP/ARM ratio %d/%d overrides firmware CLKMD\n",
                    event->ratio, event->ratio_den);
            break;
        case DSP54_LIFECYCLE_TRACE_IMAGE_LOADED:
            fprintf(stderr,
                    "[dsp54] loaded %s (%llu bytes) image=%s protocol=%u "
                    "cosim=%d ratio=%d\n",
                    text_or_empty(event->path),
                    (unsigned long long)event->bytes,
                    text_or_empty(event->image),
                    (unsigned)event->protocol, event->cosim, event->ratio);
            break;
        case DSP54_LIFECYCLE_TRACE_WARMUP:
            fprintf(stderr,
                    "[dsp54] warmup %lld insns -> pc=0x%04X INTM=%d idle=0x%X "
                    "INT2en=%d\n",
                    (long long)event->warmup,
                    (unsigned)event->status_pc,
                    (int)event->status_intm,
                    (unsigned)event->status_idle,
                    (int)event->status_int2en);
            break;
        case DSP54_LIFECYCLE_TRACE_DROM_REJECTED:
            fprintf(stderr,
                    "[dsp54] DROM '%s' rejected: %s loaded=%u expected=%u\n",
                    text_or_empty(event->path),
                    dsp54_drom_load_error_name(event->drom_error),
                    (unsigned)event->drom_loaded_words,
                    (unsigned)event->drom_expected_words);
            break;
        case DSP54_LIFECYCLE_TRACE_DROM_LOADED:
            fprintf(stderr,
                    "[dsp54] selected DROM '%s' loaded=%u expected=%u\n",
                    text_or_empty(event->path),
                    (unsigned)event->drom_loaded_words,
                    (unsigned)event->drom_expected_words);
            break;
    }
}
