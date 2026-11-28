/* HPI conflict observer: stamp resolution, counters and end-of-run report. */
#include "dct3_dsp54.h"
#include "dsp54_backend_internal.h"
#include "hw/arm/calypso/calypso_debug.h"
#include "dsp/host/dsp54_hpi_report_trace.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <unistd.h>

#define getenv cdbg_env

static Dsp54 *g_obs_report_dsp; /* observer autoreport target (NULL = none armed) */

/* HPI conflict OBSERVER = EXACT detector pipeline (see dct3_dsp54.h).
 * Every function below reads architectural state and writes only the
 * pipeline's own counters/buffers plus the stall pending count (the
 * exact record is the designed timing feedback); never memory or
 * registers. */

void dsp54_hpi_observe_enable(Dsp54 *d, int on)
{
    int was;
    if (!d)
        return;
    was = d->hpi_obs_on ? 1 : 0;
    on = on ? 1 : 0;
    if (on == was)
        return;              /* redundant arm/disarm: no-op, never resets live counts */
    if (on) {
        d->hpi_obs_pend_head = 0;
        d->hpi_obs_pend_count = 0;
        d->hpi_obs_true_total = 0;
        d->hpi_obs_true_host = 0;
        d->hpi_obs_true_internal = 0;
        d->hpi_obs_true_prev = 0;
        d->hpi_obs_true_next = 0;
        d->hpi_obs_nonconf = 0;
        d->hpi_obs_unknown = 0;
        d->hpi_obs_dropped = 0;
        d->hpi_obs_discarded = 0;
        d->hpi_obs_sup_recorded = 0;
        d->hpi_obs_sup_bucketed = 0;
        memset(d->hpi_obs_true_bkt, 0, sizeof d->hpi_obs_true_bkt);
        memset(d->hpi_obs_sup_bkt, 0, sizeof d->hpi_obs_sup_bkt);
    }
    d->hpi_obs_on = on;
    c54x_hpi_observe_enable(d->s, on);
}

/* W4 reporting subscription: counters/buckets/atexit advance only while
 * set. Record path (pending FIFO, stalls, ring touches) is unaffected and
 * always runs. No reset here: counters only advance while subscribed, so
 * enabling late starts clean. */
void dsp54_hpi_reporting_enable(Dsp54 *d, int on)
{
    if (!d)
        return;
    d->hpi_report_on = on ? 1 : 0;
    /* A2: detailed address/direction recording in the core follows
     * the reporting subscription; the timing record (stall detector)
     * runs regardless. */
    if (d->s)
        c54x_hpi_obs_detail_enable(d->s, on);
}

void dsp54_hpi_observe_drop(Dsp54 *d)
{
    if (!d || !d->hpi_obs_on)
        return;
    if (d->hpi_report_on)
        d->hpi_obs_discarded += d->hpi_obs_pend_count;
    d->hpi_obs_pend_head = 0;
    d->hpi_obs_pend_count = 0;
}

/* Bucket geometry: DSP54_HPI_OBS_SHIFT overrides the host-cycle
 * bit-shift (default DSP54_HPI_OBS_BUCKET_SHIFT).  Memoized once here so
 * the hot path never walks the environment. */
static unsigned hpi_obs_shift(void)
{
    static int shift = -1;
    if (shift < 0) {
        const char *e = getenv("DSP54_HPI_OBS_SHIFT");
        long v = (e && *e) ? strtol(e, NULL, 0) : (long)DSP54_HPI_OBS_BUCKET_SHIFT;
        if (v < 10 || v > 24)
            v = (long)DSP54_HPI_OBS_BUCKET_SHIFT;
        shift = (int)v;
    }
    return (unsigned)shift;
}

void dsp54_hpi_observe_slice_end(Dsp54 *d, uint64_t host_cycle)
{
    uint32_t now;
    uint64_t newly_true = 0;
    unsigned bi;
    int rep;
    if (!d || !d->hpi_obs_on || !d->s)
        return;
    /* W4: reporting counters/buckets advance only with a subscription.
     * Stall accounting (hpi_stall_pending++) below is unconditional. */
    rep = d->hpi_report_on;
    if (rep)
        d->hpi_obs_last_host = host_cycle;
    now = d->s->insn_count;
    /* Resolve every stamped write whose B-window is complete.  Pending
     * stamps are FIFO-nondecreasing (insn_count is monotonic), so stop at
     * the first B >= now: its B neighbor (insn B) has not executed yet.
     * TI SPRS039C HPI shared-access mode: "in case of conflict, the host
     * has access priority and the DSP device waits one cycle" — a
     * conflict is a host HPI access + DSP HPI-memory access in the SAME
     * DSP cycle, and the resynchronized host access can only coincide
     * with a DSP cycle adjacent to its landing boundary B, so TRUE iff
     * the DSP touched HPI RAM during insn B-1 or insn B. */
    while (d->hpi_obs_pend_count > 0) {
        uint32_t b = d->hpi_obs_pending[d->hpi_obs_pend_head & DSP54_HPI_OBS_PENDMASK];
        int t_prev, t_next;
        if (b >= now)
            break;
        t_prev = (b == 0) ? 0 : c54x_hpi_obs_touched(b - 1);
        t_next = c54x_hpi_obs_touched(b);
        if (t_prev < 0 || t_next < 0) {
            /* Unproven (evicted ring window): fail-closed toward no stall. */
            if (rep)
                d->hpi_obs_unknown++;
        } else if (t_prev || t_next) {
            /* ORIGIN split (same-domain stores never stall): HOST-origin
             * TRUE keeps the historic record (exactly 1 DSP wait cycle,
             * debited from the next tick's slice budget, lag <= 1 tick);
             * DSP-origin TRUE (a same-clock-domain store the DSP made
             * inside its own instruction — no async coincidence possible)
             * is counted only.  true_total/prev/next stay all-origins;
             * invariant: true_total == true_host + true_internal. */
            int is_host = d->hpi_obs_pending_origin[d->hpi_obs_pend_head &
                                                    DSP54_HPI_OBS_PENDMASK] !=
                          DSP54_HPI_ORIGIN_DSP;
            if (rep) {
                d->hpi_obs_true_total++;
                newly_true++;
            }
            /* EXACT detector stage 2 — record: TRUE => exactly 1 DSP wait
             * cycle, debited from the next tick's slice budget (lag <= 1
             * tick).  Non-conflicts and unknowns record nothing. Stall
             * accounting stays unconditional; only the reporting split
             * below is subscription-gated. */
            if (is_host) {
                if (rep)
                    d->hpi_obs_true_host++;
                d->hpi_stall_pending++;
            } else if (rep) {
                d->hpi_obs_true_internal++;
            }
            if (rep) {
                if (t_prev)
                    d->hpi_obs_true_prev++;
                if (t_next)
                    d->hpi_obs_true_next++;
            }
        } else if (rep) {
            d->hpi_obs_nonconf++;
        }
        d->hpi_obs_pend_head++;
        d->hpi_obs_pend_count--;
    }
    /* Timing distribution: attribute this tick's resolutions + newly
     * recorded superset writes to the current host-step bucket
     * (attribution lag <= 1 tick).  Saturate the last bucket so an
     * over-long run can never wrap into bucket 0.  Reporting-only: skip
     * the whole attribution (including the sup drain below) without a
     * subscription; the FIFO/stall state above already advanced. */
    if (!rep)
        return;
    bi = (unsigned)(host_cycle >> hpi_obs_shift());
    if (bi >= DSP54_HPI_OBS_NBUCKETS)
        bi = DSP54_HPI_OBS_NBUCKETS - 1u;
    d->hpi_obs_true_bkt[bi] += newly_true;
    d->hpi_obs_sup_bkt[bi] += d->hpi_obs_sup_recorded - d->hpi_obs_sup_bucketed;
    d->hpi_obs_sup_bucketed = d->hpi_obs_sup_recorded;
}

uint64_t dsp54_hpi_obs_true_total(const Dsp54 *d) { return (d && d->hpi_report_on) ? d->hpi_obs_true_total : 0; }
uint64_t dsp54_hpi_obs_true_host(const Dsp54 *d) { return (d && d->hpi_report_on) ? d->hpi_obs_true_host : 0; }
uint64_t dsp54_hpi_obs_true_internal(const Dsp54 *d) { return (d && d->hpi_report_on) ? d->hpi_obs_true_internal : 0; }
uint64_t dsp54_hpi_obs_true_prev(const Dsp54 *d) { return (d && d->hpi_report_on) ? d->hpi_obs_true_prev : 0; }
uint64_t dsp54_hpi_obs_true_next(const Dsp54 *d) { return (d && d->hpi_report_on) ? d->hpi_obs_true_next : 0; }
uint64_t dsp54_hpi_obs_nonconf(const Dsp54 *d) { return (d && d->hpi_report_on) ? d->hpi_obs_nonconf : 0; }
uint64_t dsp54_hpi_obs_pending(const Dsp54 *d) { return (d && d->hpi_report_on) ? d->hpi_obs_pend_count : 0; }
uint64_t dsp54_hpi_obs_unknown(const Dsp54 *d) { return (d && d->hpi_report_on) ? d->hpi_obs_unknown : 0; }
uint64_t dsp54_hpi_obs_dropped(const Dsp54 *d) { return (d && d->hpi_report_on) ? d->hpi_obs_dropped : 0; }
uint64_t dsp54_hpi_obs_discarded(const Dsp54 *d) { return (d && d->hpi_report_on) ? d->hpi_obs_discarded : 0; }
uint64_t dsp54_hpi_obs_sup_recorded(const Dsp54 *d) { return (d && d->hpi_report_on) ? d->hpi_obs_sup_recorded : 0; }
uint64_t dsp54_hpi_obs_touches(const Dsp54 *d)
{
    return (d && d->hpi_report_on) ? c54x_hpi_obs_touches_total() : 0;
}
uint64_t dsp54_hpi_obs_touch_cycles(const Dsp54 *d)
{
    return (d && d->hpi_report_on) ? c54x_hpi_obs_touch_cycles() : 0;
}
uint64_t dsp54_hpi_obs_true_bucket(const Dsp54 *d, unsigned i)
{
    return (d && d->hpi_report_on && i < DSP54_HPI_OBS_NBUCKETS) ? d->hpi_obs_true_bkt[i] : 0;
}
uint64_t dsp54_hpi_obs_sup_bucket(const Dsp54 *d, unsigned i)
{
    return (d && d->hpi_report_on && i < DSP54_HPI_OBS_NBUCKETS) ? d->hpi_obs_sup_bkt[i] : 0;
}

/* Exact end-of-run observer summary (prod path only: armed by
 * dsp54_hpi_observe_autoreport, which the bridge lifecycle calls only
 * under DSP54_HPI_OBSERVE=1).  Stderr only — stdout, the log trailer,
 * and the LCD are untouched.  Never registered when off, and the pid
 * guard keeps forked children (replay/checkpoint workers) silent. */
static pid_t g_obs_report_pid;
static void dsp54_hpi_obs_atexit(void)
{
    Dsp54 *d = g_obs_report_dsp;
    uint64_t dsp_cyc, touches, touch_cyc;
    unsigned i, shown;
    if (!d || !d->hpi_report_on || getpid() != g_obs_report_pid)
        return;
    /* Drain writes recorded after the last slice end into that slice's
     * bucket so the bucket column sums exactly to sup_recorded. */
    {
        unsigned lbi = (unsigned)(d->hpi_obs_last_host >> hpi_obs_shift());
        if (lbi >= DSP54_HPI_OBS_NBUCKETS)
            lbi = DSP54_HPI_OBS_NBUCKETS - 1u;
        d->hpi_obs_sup_bkt[lbi] += d->hpi_obs_sup_recorded - d->hpi_obs_sup_bucketed;
        d->hpi_obs_sup_bucketed = d->hpi_obs_sup_recorded;
    }
    dsp_cyc = d->s ? d->s->insn_count : 0u;
    touches = c54x_hpi_obs_touches_total();
    touch_cyc = c54x_hpi_obs_touch_cycles();
    {
        Dsp54HpiReportTraceEvent event = {0};
        event.kind = DSP54_HPI_REPORT_TRACE_SUMMARY;
        event.true_total = d->hpi_obs_true_total;
        event.true_prev = d->hpi_obs_true_prev;
        event.true_next = d->hpi_obs_true_next;
        event.nonconf = d->hpi_obs_nonconf;
        event.unresolved = d->hpi_obs_pend_count;
        event.unknown = d->hpi_obs_unknown;
        event.dropped = d->hpi_obs_dropped;
        event.discarded = d->hpi_obs_discarded;
        dsp54_hpi_report_trace_emit(&event);
    }
    {
        Dsp54HpiReportTraceEvent event = {0};
        event.kind = DSP54_HPI_REPORT_TRACE_CYCLES;
        event.dsp_cycles = dsp_cyc;
        event.dsp_touches = touches;
        event.touch_cycles = touch_cyc;
        event.sup_recorded = d->hpi_obs_sup_recorded;
        event.exact_applied = d->hpi_conflicts_total;
        event.exact_pending = d->hpi_stall_pending;
        dsp54_hpi_report_trace_emit(&event);
    }
    {
        Dsp54HpiReportTraceEvent event = {0};
        event.kind = DSP54_HPI_REPORT_TRACE_ORIGIN;
        event.host_true = d->hpi_obs_true_host;
        event.internal_true = d->hpi_obs_true_internal;
        event.exact_all = d->hpi_obs_true_total;
        event.sup = d->hpi_obs_sup_recorded;
        event.stalls_host_only = d->hpi_conflicts_total;
        dsp54_hpi_report_trace_emit(&event);
    }
    shown = 0;
    for (i = 0; i < DSP54_HPI_OBS_NBUCKETS; i++) {
        uint64_t t = d->hpi_obs_true_bkt[i], s = d->hpi_obs_sup_bkt[i];
        uint64_t lo, hi;
        if (!t && !s)
            continue;
        lo = (uint64_t)i << hpi_obs_shift();
        hi = lo + ((uint64_t)1 << hpi_obs_shift()) - 1u;
        {
            Dsp54HpiReportTraceEvent event = {0};
            event.kind = DSP54_HPI_REPORT_TRACE_BUCKET;
            event.bucket_lo = lo;
            event.bucket_hi = hi;
            event.bucket_true = t;
            event.bucket_sup = s;
            dsp54_hpi_report_trace_emit(&event);
        }
        shown++;
    }
    if (!shown) {
        Dsp54HpiReportTraceEvent event = {0};
        event.kind = DSP54_HPI_REPORT_TRACE_BUCKETS_EMPTY;
        dsp54_hpi_report_trace_emit(&event);
    }
    /* Top DSP-side touched addrs (full-run R/W mix — names the polling/
     * block-copy sites behind the TRUE count). */
    {
        unsigned top[12], n = 0, k, j;
        for (k = 0; k < 0x800u; k++) {
            uint64_t tot = c54x_hpi_obs_reads_at(k) + c54x_hpi_obs_writes_at(k);
            if (!tot)
                continue;
            for (j = 0; j < n; j++) {
                uint64_t jt = c54x_hpi_obs_reads_at(top[j]) + c54x_hpi_obs_writes_at(top[j]);
                if (tot > jt)
                    break;
            }
            if (j < 12) {
                unsigned m;
                if (n < 12)
                    n++;
                for (m = n - 1u; m > j; m--)
                    top[m] = top[m - 1u];
                top[j] = k;
            }
        }
        for (j = 0; j < n; j++) {
            Dsp54HpiReportTraceEvent event = {0};
            event.kind = DSP54_HPI_REPORT_TRACE_TOUCH;
            event.touch_rank = j + 1u;
            event.touch_addr = (uint16_t)(0x800u + top[j]);
            event.touch_reads = c54x_hpi_obs_reads_at(top[j]);
            event.touch_writes = c54x_hpi_obs_writes_at(top[j]);
            dsp54_hpi_report_trace_emit(&event);
        }
    }
}

void dsp54_hpi_observe_autoreport(Dsp54 *d)
{
    static int reg = 0;
    if (!d)
        return;
    g_obs_report_dsp = d;
    if (!reg) {
        reg = 1;
        g_obs_report_pid = getpid();
        atexit(dsp54_hpi_obs_atexit);
    }
}

/* Keep the atexit target from outliving its DSP instance. */
void dsp54_hpi_observe_forget(Dsp54 *d)
{
    if (d == g_obs_report_dsp)
        g_obs_report_dsp = NULL;
}

