#ifndef DCT3_DSP_SYNC_STATS_H
#define DCT3_DSP_SYNC_STATS_H

#include <stdint.h>
#include <stdio.h>
#include "machine/dsp_domain_worker.h"

#include "machine/dsp_sync_observer.h"

#define DSP_SYNC_HISTOGRAM_BINS 32u
typedef struct DspSyncReasonStats {
    uint64_t requests, no_worker, waits, ready, spun, slept, condition_waits;
    uint64_t failures, wait_ns, pending_wait_ns, max_wait_ns, outstanding_max;
    uint64_t requested_max, gap_max;
    /* Bin 0 is zero; bin k>0 is [2^(k-1),2^k-1], last is saturated. */
    uint64_t issued_gap[DSP_SYNC_HISTOGRAM_BINS];
    uint64_t outstanding[DSP_SYNC_HISTOGRAM_BINS];
    uint64_t requested_ticks[DSP_SYNC_HISTOGRAM_BINS];
    uint64_t wait_duration_ns[DSP_SYNC_HISTOGRAM_BINS];
} DspSyncReasonStats;

#define DSP_SYNC_ACCESS_SLOTS 32768u
#define DSP_SYNC_ACCESS_REPORT 24u
typedef struct DspSyncAccessStats {
    uint32_t address;
    unsigned size, reason, used;
    uint64_t requests, waits, ready, spun, slept, wait_ns, pending_wait_ns, max_wait_ns;
} DspSyncAccessStats;

typedef struct DspSyncStats {
    DspSyncReasonStats reason[DSP_SYNC_REASON_COUNT];
    DspSyncAccessStats access[DSP_SYNC_ACCESS_SLOTS];
    uint64_t access_overflow, intervals;
    uint64_t previous_epoch, previous_issue;
    int have_previous;
} DspSyncStats;

void dsp_sync_stats_observe(void *opaque, const DspSyncEvent *event);
const char *dsp_sync_reason_name(DspSyncReason reason);
unsigned dsp_sync_histogram_bin(uint64_t value);

/* Summary/reset is main-owner only; it does not join or inspect the worker.
 * Includes bounded top-address rows and explicit table-overflow accounting. */
void dsp_sync_stats_report(DspSyncStats *stats, FILE *out, uint64_t rtc,
                            int final);

#endif
