#ifndef DSP_HOST_DSP54_HPI_REPORT_TRACE_H
#define DSP_HOST_DSP54_HPI_REPORT_TRACE_H

#include <stdint.h>

/*
 * Backend-neutral value events for the C54x HPI end-of-run observer report.
 * The bridge owns the counters, bucket arithmetic, top-address selection and
 * process/observer gates.  It submits one fully populated scalar event at a
 * time; the formatter emits synchronously and retains no event or machine
 * state after returning.
 */
typedef enum Dsp54HpiReportTraceKind {
    DSP54_HPI_REPORT_TRACE_SUMMARY = 0,
    DSP54_HPI_REPORT_TRACE_CYCLES,
    DSP54_HPI_REPORT_TRACE_ORIGIN,
    DSP54_HPI_REPORT_TRACE_BUCKET,
    DSP54_HPI_REPORT_TRACE_BUCKETS_EMPTY,
    DSP54_HPI_REPORT_TRACE_TOUCH,
} Dsp54HpiReportTraceKind;

typedef struct Dsp54HpiReportTraceEvent {
    Dsp54HpiReportTraceKind kind;

    /* First summary line. */
    uint64_t true_total;
    uint64_t true_prev;
    uint64_t true_next;
    uint64_t nonconf;
    uint32_t unresolved;
    uint64_t unknown;
    uint64_t dropped;
    uint64_t discarded;

    /* Second summary line. */
    uint64_t dsp_cycles;
    uint64_t dsp_touches;
    uint64_t touch_cycles;
    uint64_t sup_recorded;
    uint64_t exact_applied;
    uint64_t exact_pending;

    /* Third summary line. */
    uint64_t host_true;
    uint64_t internal_true;
    uint64_t exact_all;
    uint64_t sup;
    uint64_t stalls_host_only;

    /* Bucket line. */
    uint64_t bucket_lo;
    uint64_t bucket_hi;
    uint64_t bucket_true;
    uint64_t bucket_sup;

    /* Top touched-address line. */
    uint32_t touch_rank;
    uint16_t touch_addr;
    uint64_t touch_reads;
    uint64_t touch_writes;
} Dsp54HpiReportTraceEvent;

/* Format one scalar event immediately; no event or machine state is retained. */
void dsp54_hpi_report_trace_emit(const Dsp54HpiReportTraceEvent *event);

#endif /* DSP_HOST_DSP54_HPI_REPORT_TRACE_H */
