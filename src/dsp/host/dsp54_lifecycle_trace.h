#ifndef DSP_HOST_LIFECYCLE_TRACE_H
#define DSP_HOST_LIFECYCLE_TRACE_H

#include <stdint.h>

#include "dsp54_drom_contract.h"

/*
 * Backend-neutral startup diagnostics emitted by the C54x lifecycle bridge.
 *
 * The bridge keeps image selection, environment gates, file I/O and state
 * changes.  This port carries only scalar values plus borrowed immutable text
 * for the synchronous call; the formatter retains no event pointer, text
 * pointer, or bridge state after returning.
 */
typedef enum Dsp54LifecycleTraceKind {
    DSP54_LIFECYCLE_TRACE_IMAGE_REJECTED_OVERRIDE = 0,
    DSP54_LIFECYCLE_TRACE_IMAGE_REJECTED_DEFAULT,
    DSP54_LIFECYCLE_TRACE_IMAGE_UNAVAILABLE,
    DSP54_LIFECYCLE_TRACE_IMAGE_GEOMETRY_MISMATCH,
    DSP54_LIFECYCLE_TRACE_HPI_OBSERVE_ARMED,
    DSP54_LIFECYCLE_TRACE_DSPHALT_ARMED,
    DSP54_LIFECYCLE_TRACE_DSPHALTSP_ARMED,
    DSP54_LIFECYCLE_TRACE_UNIDARAM_ARMED,
    DSP54_LIFECYCLE_TRACE_TIMER_ARMED,
    DSP54_LIFECYCLE_TRACE_IMAGE_LOADED,
    DSP54_LIFECYCLE_TRACE_WARMUP,
    DSP54_LIFECYCLE_TRACE_DROM_REJECTED,
    DSP54_LIFECYCLE_TRACE_DROM_LOADED,
    DSP54_LIFECYCLE_TRACE_FIXED_CLOCK,
} Dsp54LifecycleTraceKind;

typedef struct Dsp54LifecycleTraceEvent {
    Dsp54LifecycleTraceKind kind;
    /* Borrowed immutable strings; emit is synchronous and must not retain. */
    const char *text;
    const char *path;
    const char *image;
    uint64_t bytes;
    uint32_t pc;
    uint32_t count;
    uint32_t protocol;
    /* Value-only DROM result and validation counts. */
    Dsp54DromLoadError drom_error;
    uint32_t drom_loaded_words;
    uint32_t drom_expected_words;
    int32_t cosim;
    int32_t ratio;
    int32_t ratio_den;
    int64_t warmup;
    uint16_t status_pc;
    uint8_t status_intm;
    uint8_t status_idle;
    uint8_t status_int2en;
} Dsp54LifecycleTraceEvent;

/* Format one startup event immediately; no event or borrowed text is retained. */
void dsp54_lifecycle_trace_emit(const Dsp54LifecycleTraceEvent *event);

#endif /* DSP_HOST_LIFECYCLE_TRACE_H */
