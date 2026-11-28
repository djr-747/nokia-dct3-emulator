/* Exact formatter for the C54x HPI end-of-run observer report. */

#include "dsp/host/dsp54_hpi_report_trace.h"

#include <stdio.h>

void dsp54_hpi_report_trace_emit(const Dsp54HpiReportTraceEvent *event)
{
    if (!event)
        return;

    switch (event->kind) {
        case DSP54_HPI_REPORT_TRACE_SUMMARY:
            fprintf(stderr,
                    "[dsp54] HPI-OBSERVE true=%llu (prev=%llu next=%llu) nonconf=%llu "
                    "unresolved=%u unknown=%llu dropped=%llu discarded=%llu\n",
                    (unsigned long long)event->true_total,
                    (unsigned long long)event->true_prev,
                    (unsigned long long)event->true_next,
                    (unsigned long long)event->nonconf,
                    (unsigned)event->unresolved,
                    (unsigned long long)event->unknown,
                    (unsigned long long)event->dropped,
                    (unsigned long long)event->discarded);
            break;
        case DSP54_HPI_REPORT_TRACE_CYCLES:
            fprintf(stderr,
                    "[dsp54] HPI-OBSERVE dsp_cycles=%llu dsp_touches=%llu touch_cycles=%llu "
                    "duty=%.4f sup_recorded=%llu exact_applied=%llu exact_pending=%llu\n",
                    (unsigned long long)event->dsp_cycles,
                    (unsigned long long)event->dsp_touches,
                    (unsigned long long)event->touch_cycles,
                    event->dsp_cycles
                        ? (double)event->touch_cycles / (double)event->dsp_cycles
                        : 0.0,
                    (unsigned long long)event->sup_recorded,
                    (unsigned long long)event->exact_applied,
                    (unsigned long long)event->exact_pending);
            break;
        case DSP54_HPI_REPORT_TRACE_ORIGIN:
            fprintf(stderr,
                    "[dsp54] HPI-OBSERVE origin-exact: host_true=%llu internal_true=%llu "
                    "(exact_all=%llu sup=%llu stalls_host_only=%llu)\n",
                    (unsigned long long)event->host_true,
                    (unsigned long long)event->internal_true,
                    (unsigned long long)event->exact_all,
                    (unsigned long long)event->sup,
                    (unsigned long long)event->stalls_host_only);
            break;
        case DSP54_HPI_REPORT_TRACE_BUCKET:
            fprintf(stderr,
                    "[dsp54] HPI-OBSERVE bucket host[%llu..%llu]: true=%llu sup=%llu\n",
                    (unsigned long long)event->bucket_lo,
                    (unsigned long long)event->bucket_hi,
                    (unsigned long long)event->bucket_true,
                    (unsigned long long)event->bucket_sup);
            break;
        case DSP54_HPI_REPORT_TRACE_BUCKETS_EMPTY:
            fprintf(stderr, "[dsp54] HPI-OBSERVE buckets: all zero\n");
            break;
        case DSP54_HPI_REPORT_TRACE_TOUCH:
            fprintf(stderr,
                    "[dsp54] HPI-OBSERVE touch #%u: dsp[0x%04X] r=%llu w=%llu\n",
                    (unsigned)event->touch_rank,
                    (unsigned)event->touch_addr,
                    (unsigned long long)event->touch_reads,
                    (unsigned long long)event->touch_writes);
            break;
    }
}
