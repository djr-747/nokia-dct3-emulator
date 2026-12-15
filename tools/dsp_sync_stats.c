#include "dsp_sync_stats.h"

#include <stddef.h>
#include <inttypes.h>
#include <string.h>

unsigned dsp_sync_histogram_bin(uint64_t value)
{
    unsigned bin = 0u;
    while (value && bin + 1u < DSP_SYNC_HISTOGRAM_BINS) {
        ++bin;
        value >>= 1;
    }
    return bin;
}

const char *dsp_sync_reason_name(DspSyncReason reason)
{
    static const char *const names[DSP_SYNC_REASON_COUNT] = {
        "unclassified", "bus-read", "bus-write", "window-limit", "exact-mode",
        "observer-exact", "unsafe-memory", "pcm-input", "legacy-service",
        "gui-presentation", "monitor-attach", "snapshot", "warm-reset",
        "shutdown", "execution-transfer", "backend-rebind", "service-configuration",
        "interrupt-poll"
    };
    return reason >= 0 && reason < DSP_SYNC_REASON_COUNT
        ? names[reason] : names[DSP_SYNC_UNCLASSIFIED];
}

static void access_observe(DspSyncStats *stats, const DspSyncEvent *event,
                             unsigned reason)
{
    uint32_t hash = event->address * UINT32_C(2654435761);
    hash ^= event->access_size * 131u + reason;
    for (unsigned probe = 0; probe < 64u; ++probe) {
        DspSyncAccessStats *row = &stats->access[(hash + probe) % DSP_SYNC_ACCESS_SLOTS];
        if (!row->used) {
            row->used = 1u;
            row->address = event->address;
            row->size = event->access_size;
            row->reason = reason;
        }
        if (row->address != event->address || row->size != event->access_size ||
            row->reason != reason) continue;
        ++row->requests;
        if (event->had_worker) {
            ++row->waits;
            row->ready += event->wait.ready_at_entry != 0;
            row->spun += !event->wait.ready_at_entry && !event->wait.condition_waits &&
                         event->wait.spin_polls != 0u;
            row->slept += event->wait.condition_waits != 0;
            row->wait_ns += event->wait_ns;
            if (!event->wait.ready_at_entry) row->pending_wait_ns += event->wait_ns;
            if (event->wait_ns > row->max_wait_ns) row->max_wait_ns = event->wait_ns;
        }
        return;
    }
    ++stats->access_overflow;
}

void dsp_sync_stats_observe(void *opaque, const DspSyncEvent *event)
{
    DspSyncStats *stats = opaque;
    DspSyncReasonStats *row;
    uint64_t outstanding, requested, gap = 0u;
    if (!stats || !event) return;
    unsigned reason = (unsigned)event->reason;
    if (reason >= DSP_SYNC_REASON_COUNT) reason = DSP_SYNC_UNCLASSIFIED;
    row = &stats->reason[reason];
    ++row->requests;
    if (event->has_access) access_observe(stats, event, reason);
    row->failures += event->result != 0;
    if (!event->had_worker) { ++row->no_worker; return; }
    ++row->waits;
    row->ready += event->wait.ready_at_entry != 0;
    row->spun += !event->wait.ready_at_entry && !event->wait.condition_waits &&
                 event->wait.spin_polls != 0u;
    row->slept += event->wait.condition_waits != 0;
    row->condition_waits += event->wait.condition_waits;
    row->wait_ns += event->wait_ns;
    if (!event->wait.ready_at_entry) row->pending_wait_ns += event->wait_ns;
    if (event->wait_ns > row->max_wait_ns) row->max_wait_ns = event->wait_ns;
    outstanding = event->issued > event->wait.completed_at_entry
        ? event->issued - event->wait.completed_at_entry : 0u;
    requested = event->wait.target > event->wait.completed_at_entry
        ? event->wait.target - event->wait.completed_at_entry : 0u;
    if (stats->have_previous && stats->previous_epoch == event->epoch &&
        event->issued >= stats->previous_issue)
        gap = event->issued - stats->previous_issue;
    ++row->issued_gap[dsp_sync_histogram_bin(gap)];
    ++row->outstanding[dsp_sync_histogram_bin(outstanding)];
    ++row->requested_ticks[dsp_sync_histogram_bin(requested)];
    ++row->wait_duration_ns[dsp_sync_histogram_bin(event->wait_ns)];
    if (outstanding > row->outstanding_max) row->outstanding_max = outstanding;
    if (requested > row->requested_max) row->requested_max = requested;
    if (gap > row->gap_max) row->gap_max = gap;
    stats->previous_epoch = event->epoch;
    stats->previous_issue = event->issued;
    stats->have_previous = 1;
}

/* Quantiles are histogram-bin upper bounds, capped by the observed maximum.
 * The saturation bin uses the actual maximum, never a fabricated bound. */
static uint64_t quantile_upper(const uint64_t *bins, unsigned pct,
                                uint64_t maximum)
{
    uint64_t total = 0u, cumulative = 0u;
    for (unsigned i = 0; i < DSP_SYNC_HISTOGRAM_BINS; ++i) total += bins[i];
    if (!total) return 0u;
    uint64_t rank = total / 100u * pct + (total % 100u * pct + 99u) / 100u;
    for (unsigned i = 0; i < DSP_SYNC_HISTOGRAM_BINS; ++i) {
        cumulative += bins[i];
        if (cumulative >= rank) {
            uint64_t upper = i + 1u == DSP_SYNC_HISTOGRAM_BINS
                ? maximum : (UINT64_C(1) << i) - 1u;
            return upper < maximum ? upper : maximum;
        }
    }
    return maximum;
}

void dsp_sync_stats_report(DspSyncStats *stats, FILE *out, uint64_t rtc,
                            int final)
{
    const DspSyncAccessStats *top[DSP_SYNC_ACCESS_REPORT] = {0};
    if (!stats || !out) return;
    fprintf(out, "[dsp-sync-stats] interval=%" PRIu64 " rtc=%" PRIu64
            " final=%d access_overflow=%" PRIu64
            " timing=wait-api-only quantiles=bin-upper diagnostic=1\n",
            stats->intervals, rtc, final, stats->access_overflow);
    for (unsigned i = 0; i < DSP_SYNC_REASON_COUNT; ++i) {
        const DspSyncReasonStats *r = &stats->reason[i];
        if (!r->requests) continue;
        fprintf(out, "[dsp-sync-reason] reason=%s requests=%" PRIu64
                " no_worker=%" PRIu64 " waits=%" PRIu64 " ready=%" PRIu64
                " spun=%" PRIu64 " slept=%" PRIu64 " condwaits=%" PRIu64
                " failures=%" PRIu64 " wait_ns=%" PRIu64 " pending_wait_ns=%" PRIu64 " max_wait_ns=%" PRIu64
                " wait_p50_le_ns=%" PRIu64 " wait_p95_le_ns=%" PRIu64
                " gap_p50_le=%" PRIu64 " gap_p95_le=%" PRIu64
                " outstanding_p95_le=%" PRIu64 " outstanding_max=%" PRIu64
                " requested_p95_le=%" PRIu64 " requested_max=%" PRIu64 "\n",
                dsp_sync_reason_name((DspSyncReason)i), r->requests, r->no_worker,
                r->waits, r->ready, r->spun, r->slept, r->condition_waits, r->failures,
                r->wait_ns, r->pending_wait_ns, r->max_wait_ns,
                quantile_upper(r->wait_duration_ns, 50u, r->max_wait_ns),
                quantile_upper(r->wait_duration_ns, 95u, r->max_wait_ns),
                quantile_upper(r->issued_gap, 50u, r->gap_max),
                quantile_upper(r->issued_gap, 95u, r->gap_max),
                quantile_upper(r->outstanding, 95u, r->outstanding_max), r->outstanding_max,
                quantile_upper(r->requested_ticks, 95u, r->requested_max), r->requested_max);
    }
    /* Bounded insertion ranking: no allocation or full-table log flood. */
    for (unsigned i = 0; i < DSP_SYNC_ACCESS_SLOTS; ++i) {
        const DspSyncAccessStats *r = &stats->access[i];
        if (!r->used) continue;
        for (unsigned j = 0; j < DSP_SYNC_ACCESS_REPORT; ++j) {
            if (top[j] && (top[j]->pending_wait_ns > r->pending_wait_ns ||
                (top[j]->pending_wait_ns == r->pending_wait_ns && top[j]->requests >= r->requests))) continue;
            for (unsigned k = DSP_SYNC_ACCESS_REPORT - 1u; k > j; --k) top[k] = top[k - 1u];
            top[j] = r;
            break;
        }
    }
    for (unsigned i = 0; i < DSP_SYNC_ACCESS_REPORT && top[i]; ++i) {
        const DspSyncAccessStats *r = top[i];
        fprintf(out, "[dsp-sync-access] rank=%u reason=%s address=0x%08" PRIX32
                " size=%u requests=%" PRIu64 " waits=%" PRIu64 " ready=%" PRIu64
                " spun=%" PRIu64 " slept=%" PRIu64 " wait_ns=%" PRIu64
                " pending_wait_ns=%" PRIu64 " max_wait_ns=%" PRIu64 "\n", i + 1u,
                dsp_sync_reason_name((DspSyncReason)r->reason), r->address, r->size,
                r->requests, r->waits, r->ready, r->spun, r->slept, r->wait_ns, r->pending_wait_ns, r->max_wait_ns);
    }
    uint64_t interval = stats->intervals + 1u;
    uint64_t previous_epoch = stats->previous_epoch, previous_issue = stats->previous_issue;
    int have_previous = stats->have_previous;
    memset(stats, 0, sizeof *stats);
    stats->intervals = interval;
    stats->previous_epoch = previous_epoch;
    stats->previous_issue = previous_issue;
    stats->have_previous = have_previous;
}
