#include "boot_trace_sync_stats.h"
#include "dsp_sync_stats.h"
#include "machine/machine.h"
#include "machine/dsp_domain.h"
#include <stdlib.h>
#include <stdio.h>

#define SYNC_REPORT_CYCLES UINT64_C(65000000)
struct BootTraceSyncStats {
    Dct3Machine *mach;
    DspSyncStats stats;
    uint64_t next_report, last_rtc;
};

static void boot_trace_sync_observe(void *opaque, const DspSyncEvent *event)
{
    BootTraceSyncStats *trace = opaque;
    uint64_t rtc = trace->mach->mad2.rtc_mono;
    dsp_sync_stats_observe(&trace->stats, event);
    if (rtc >= trace->next_report || rtc < trace->last_rtc) {
        dsp_sync_stats_report(&trace->stats, stderr, rtc, 0);
        trace->next_report = rtc + SYNC_REPORT_CYCLES;
    }
    trace->last_rtc = rtc;
}

int boot_trace_sync_stats_bind(Dct3Machine *mach,
                               BootTraceSyncStats **state, const char *enabled)
{
    if (!state || !mach) return 0;
    if (!enabled || !atoi(enabled)) return 1;
    if (!*state) {
        *state = calloc(1u, sizeof **state);
        if (!*state) return 0;
        (*state)->next_report = mach->mad2.rtc_mono + SYNC_REPORT_CYCLES;
        (*state)->last_rtc = mach->mad2.rtc_mono;
        fprintf(stderr, "[dsp-sync-stats] enabled diagnostic-only=1 "
                "period_cycles=%llu allocation_bytes=%zu\n",
                (unsigned long long)SYNC_REPORT_CYCLES, sizeof **state);
    }
    else {
        dsp_sync_stats_report(&(*state)->stats, stderr, (*state)->last_rtc, 0);
        (*state)->stats.have_previous = 0;
        (*state)->next_report = mach->mad2.rtc_mono + SYNC_REPORT_CYCLES;
        (*state)->last_rtc = mach->mad2.rtc_mono;
    }
    (*state)->mach = mach;
    return dsp_domain_set_sync_observer(mach, boot_trace_sync_observe, *state);
}

void boot_trace_sync_stats_finish(BootTraceSyncStats **state, uint64_t rtc)
{
    if (!state || !*state) return;
    /* The frontend has detached/joined the domain before this call. */
    dsp_sync_stats_report(&(*state)->stats, stderr, rtc, 1);
    free(*state);
    *state = NULL;
}
