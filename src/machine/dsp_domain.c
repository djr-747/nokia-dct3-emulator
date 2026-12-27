/* T1/T3: domain engine — inline body plus the threaded exact-grant
 * adapter behind the same handle. See dsp_domain.h. */

#include "machine/dsp_domain.h"
#include "machine/machine.h"
#include "machine/dsp_domain_runtime.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#if DCT3_HAS_C54X
#include "dsp/c54x/dsp54_bridge_tick.h"
#include "dsp/c54x/dsp54_bridge_diag.h"
#include "dsp/host/dsp_comm_trace.h"
#include "dsp/host/dsp_hpi.h"
#endif

void dsp_domain_init(DspDomain *dom, struct Dct3Machine *mach,
                     void *backend_ctx)
{
    if (!dom) return;
    dom->mach = mach;
    dom->backend_ctx = backend_ctx;
}

#include "machine/dsp_domain_window_probe.h"

/* Both schedulers use the same tick body and service order. The worker
 * also drains deferred inputs and publishes its completed frontier. */

/* --- Threaded adapter (T3): exact rendezvous grants --------------- */

#define DSP_DOMAIN_GRANT_CAP 16384u
#define DSP_DOMAIN_GRANT_MASK (DSP_DOMAIN_GRANT_CAP - 1u)

#define DSP_DOMAIN_CODEC_PCM_CAP 8192u
#define DSP_DOMAIN_CODEC_PCM_MASK (DSP_DOMAIN_CODEC_PCM_CAP - 1u)

/* T5b edge producers (worker thread). Pending-bit semantics make
 * coalescing identical to the direct path: the applied result is the
 * same pending set at the same admission point. A full queue is a
 * defined error (flagged; main aborts before a partial step), never
 * a silently dropped interrupt. */
static void domain_post_edge(DspDomainRun *run, unsigned line, int is_fiq)
{
    DspTransportMsg msg;
    memset(&msg, 0, sizeof msg);
    msg.kind = DSP_MSG_IRQ_EVENT;
    /* F1: the event belongs to the executing tick's captured guest
     * time, not the owner's live clock (which main keeps advancing). */
    msg.rtc_mono = run->services_base.clock.rtc_mono;
    msg.epoch = run->epoch;
    msg.len = 2;
    msg.payload[0] = (uint8_t)line;
    msg.payload[1] = (uint8_t)(is_fiq ? 1 : 0);
    if (!dsp_transport_try_push(&run->to_main, &msg))
        run->edge_overflow = 1;
}
static void domain_raise_irq(void *ctx, unsigned line)
{
    domain_post_edge(ctx, line, 0);
}
static void domain_raise_fiq(void *ctx, unsigned line)
{
    domain_post_edge(ctx, line, 1);
}

static void domain_apply_inputs(DspDomainRun *run, uint64_t through);

static void domain_apply_upload_writes(DspDomainRun *run, uint64_t completed)
{
#if DCT3_HAS_C54X
    if (!run->upload_writes)
        return;
    DspTransportMsg message;
    while (dsp_transport_try_pop_through(run->upload_writes, completed,
                                         &message)) {
        /* Applying a write from a previous owner would corrupt the bank. */
        if (message.epoch != run->epoch)
            abort();
        uint32_t address, value;
        memcpy(&address, message.payload, sizeof address);
        memcpy(&value, message.payload + 4, sizeof value);
        c54x_apply_upload_payload(run->ctx, address, message.payload[8], value);
    }
#else
    (void)run;
    (void)completed;
#endif
}

#if DCT3_HAS_C54X
static void domain_flush_quiet(DspDomainRun *run);
#endif

/* Reconcile the worker's counters before exposing any other grant. */
static void domain_release_issuer(DspDomainRun *run)
{
    if (!run->issuer_owns) return;
#if DCT3_HAS_C54X
    if (run->quiet_seq) domain_flush_quiet(run);
#endif
    /* At most one grant is held outside the ring. Write its stamp before
     * publication, keeping the completed prefix separate from that grant. */
    if (run->issued != run->issue_published)
        run->grant_rtc[run->issued & DSP_DOMAIN_GRANT_MASK] = run->issuer_stamp;
    dsp_domain_worker_end_issuer(run->worker, run->issue_published);
    run->issuer_owns = 0;
}

/* Capture the grant before publishing it or consuming it on the issuer. */
static uint64_t domain_record_grant(DspDomainRun *run)
{
    if (run->issuer_owns) {
        if (run->issued == run->issue_published) {
            run->issuer_stamp = run->mach->mad2.rtc_mono;
            return ++run->issued;
        }
        domain_release_issuer(run);
    }
    uint64_t seq = ++run->issued;
    if (run->grant_rtc)
        run->grant_rtc[seq & DSP_DOMAIN_GRANT_MASK] =
            run->mach->mad2.rtc_mono;
    return seq;
}

#if DCT3_HAS_C54X
static inline void domain_service_tick(DspDomain *dom, DspDomainRun *run,
                                       const DspTickServices *svc)
{
    /* F4b: functional domain service at the admission point — after
     * deferred inputs, before the native tick — on the executing
     * thread, with this tick's captured time/step count (owner-live
     * values inline, where execution is synchronous). */
    {
        DspDomainRun *srun = run ? run : dom->mach->domain_rt;
        if (srun && srun->service) {
            srun->service(srun->service_opaque, dom->mach,
                          svc->clock.rtc_mono, svc->clock.dsp_steps);
        }
    }
    dom->mach->mad2.dsp_steps++;
    c54x_native_tick_fast(dom->backend_ctx, svc);
    {
        DspDomainRun *srun = run ? run : dom->mach->domain_rt;
        if (srun && srun->after_tick_service)
            srun->after_tick_service(srun->after_tick_opaque, dom->mach,
                                    svc->clock.rtc_mono,
                                    svc->clock.dsp_steps + 1u);
    }
}

static inline void dsp_domain_execute_with_services(DspDomain *dom,
                                                    DspDomainRun *run,
                                                    const DspTickServices *svc)
{
    /* A worker consumes upload stores before doorbells, then publishes
     * the causal horizon before the completed step. */
    domain_apply_upload_writes(run, run->exec_seq - 1u);
    domain_apply_inputs(run, svc->clock.rtc_mono);
    domain_service_tick(dom, run, svc);
    __atomic_store_n(&run->frontier_rtc, svc->clock.rtc_mono, __ATOMIC_RELEASE);
    __atomic_store_n(&run->frontier, dom->mach->mad2.dsp_steps, __ATOMIC_RELEASE);
    if (wprobe_on()) wprobe_after(dom->mach);
}

/* Exact rendezvous uses the captured stamp. Keep this temporary view off
 * the stack when the worker already owns the parallel service view. */
static void __attribute__((noinline))
dsp_domain_execute_fallback(DspDomain *dom, DspDomainRun *run)
{
    DspTickServices svc = machine_dsp_tick_services_captured(
        dom->mach, run->services_base.clock.rtc_mono, run->services_base.clock.dsp_steps);
    svc.irq.raise_irq = domain_raise_irq;
    svc.irq.raise_fiq = domain_raise_fiq;
    svc.irq.ctx = run;
    dsp_domain_execute_with_services(dom, run, &svc);
}
#endif

static void dsp_domain_execute(DspDomain *dom, DspDomainRun *run)
{
#if DCT3_HAS_C54X
    /* The issuer composes the service view while parked. The executor
     * fills its pre-increment clock when it consumes a grant. Its IRQ
     * callbacks use that captured clock to timestamp edges. */
    if (run->services_valid) {
        dsp_domain_execute_with_services(dom, run, &run->services_base);
    } else {
        dsp_domain_execute_fallback(dom, run);
    }
#else
    (void)dom;
    (void)run;
#endif
}

static inline void domain_playback_commit(DspDomainRun *run)
{
    if (!run->codec_playback_commit) return;
    run->codec_playback_frontier = run->services_base.clock.rtc_mono;
    run->codec_playback_commit(run->codec_playback_frontier);
}

/* The startup delay hook runs on the ordinary callback path. */
static long delay_left = -1;
static long delay_us;

static void domain_worker_delay_init(void)
{
    if (delay_left >= 0) return;
    const char *value = getenv("DSP54_THREAD_DELAY_US");
    const char *ticks = getenv("DSP54_THREAD_DELAY_TICKS");
    delay_us = value ? atol(value) : 0;
    delay_left = delay_us > 0 ? (ticks ? atol(ticks) : 100000L) : 0;
}

/* Process up to `available` issued grants per callback. Exact ticks
 * keep their own stamps. A prefix can share a debit when the native
 * and service checks prove that no individual boundary has work.
 * The cap bounds stop and wait latency. */
#if DCT3_HAS_C54X
static uint64_t domain_worker_quiet_prefix(DspDomainRun *run, uint64_t count);
#endif

static uint64_t domain_run_tick(void *opaque, uint64_t available)
{
    DspDomainRun *run = opaque;
    DspDomain dom;
    uint64_t count = available < 32u ? available : 32u;
    uint64_t i = 0;
    dsp_domain_init(&dom, run->mach, run->ctx);
#if DCT3_HAS_C54X
    if (delay_left <= 0) i = domain_worker_quiet_prefix(run, count);
#endif
    for (; i < count; ++i) {
        if (delay_left > 0) {
            --delay_left;
            usleep((useconds_t)delay_us);
        }
        /* F1: ticks run in issue order, so the next sequence's captured
         * stamp is this tick's emulated time. Without a ring (should not
         * happen once the worker exists) fall back to the live clock. */
        ++run->exec_seq;
        run->services_base.clock.rtc_mono = run->grant_rtc
            ? run->grant_rtc[run->exec_seq & DSP_DOMAIN_GRANT_MASK]
            : run->mach->mad2.rtc_mono;
        run->services_base.clock.dsp_steps = run->frontier_base + run->exec_seq - 1u;
        dsp_domain_execute(&dom, run);
    }
    if (count) domain_playback_commit(run);
    return count;
}

void dsp_domain_tick_inline(DspDomain *dom)
{
    if (!dom || !dom->mach) return;
#if DCT3_HAS_C54X
    DspTickServices svc = machine_dsp_tick_services(dom->mach);
    domain_service_tick(dom, NULL, &svc);
    if (wprobe_on()) wprobe_after(dom->mach);
    DspDomainRun *run = dom->mach->domain_rt;
    if (run && run->codec_playback_commit &&
        dom->mach->mad2.rtc_mono - run->codec_playback_frontier >= 512u) {
        run->codec_playback_frontier = dom->mach->mad2.rtc_mono;
        run->codec_playback_commit(run->codec_playback_frontier);
    }
#endif
}

/* Knob cache: env is composition-time stable, read exactly once. */
static int exec_mode(void)
{
    static int mode = -2;
    if (mode == -2) {
        const char *v = getenv("DSP54_EXEC");
        mode = (!v || strcmp(v, "inline") == 0) ? 0
             : (strcmp(v, "threaded") == 0) ? 1 : -1;
    }
    return mode;
}

int dsp_domain_exec_mode(void)
{
    return exec_mode();
}

/* DSP54_THREAD_SCHED (T0-frozen): 0 exact, 1 parallel-requested,
 * -1 unknown. Until a window class is proven (T5 inventory), parallel
 * resolves to exact grants — the plan's sanctioned fallback. */
int dsp_domain_sched_mode(void)
{
    static int sched = -2;
    if (sched == -2) {
        const char *v = getenv("DSP54_THREAD_SCHED");
        sched = (!v || strcmp(v, "exact") == 0) ? 0
              : (strcmp(v, "parallel") == 0) ? 1 : -1;
    }
    return sched;
}

static void domain_drain_edges(DspDomain *dom, DspDomainRun *run);
static void domain_drain_codec_pcm(DspDomainRun *run);

/* Parallel window lag cap in ticks (DSP54_THREAD_WINDOW, default
 * 8192). 0 = sync every tick. Read once. */
static uint64_t thread_window(void)
{
    static long window = -1;
    if (window < 0) {
        const char *v = getenv("DSP54_THREAD_WINDOW");
        window = v ? atol(v) : 8192L;
        if (window < 0) window = 0;
    }
    return (uint64_t)window;
}

/* F5: flush batched issue publication so the worker can reach every
 * sequence a waiter is about to depend on. */
static void domain_issue_publish(DspDomainRun *run)
{
    if (!run || !run->worker) return;
    if (run->issue_published < run->issued) {
        domain_release_issuer(run);
        dsp_domain_worker_issue(run->worker, run->issued);
        run->issue_published = run->issued;
    }
}

#include "machine/dsp_domain_quiet.h"

static int domain_wait(DspDomainRun *run, uint64_t target,
                         DspSyncReason reason, int grant,
                         int has_access, uint32_t address, unsigned size)
{
    domain_release_issuer(run);
    if (!run->sync_observer)
        return grant ? dsp_domain_worker_grant(run->worker)
                     : dsp_domain_worker_wait(run->worker, target);
    DspSyncEvent event = { .reason = reason, .epoch = run->epoch,
        .issued = run->issued, .has_access = has_access,
        .address = address, .access_size = size, .had_worker = run->worker != NULL };
    return dsp_sync_observe_wait(run->worker, target, grant, &event,
                                 run->sync_observer, run->sync_observer_opaque);
}

static int domain_sync(Dct3Machine *mach, DspSyncReason reason,
                        int has_access, uint32_t address, unsigned size)
{
    DspDomainRun *run;
    DspDomain dom;
    if (!mach || !mach->domain_rt) return 0;
    run = mach->domain_rt;
    if (!run->worker) {
        if (run->sync_observer) {
            DspSyncEvent event = { .reason = reason, .epoch = run->epoch,
                .issued = run->issued, .has_access = has_access,
                .address = address, .access_size = size };
            run->sync_observer(run->sync_observer_opaque, &event);
        }
        return 0;
    }
    if (has_access || reason == DSP_SYNC_SNAPSHOT)
        domain_run_unpublished(run);
    /* When all grants have retired, only drains and service re-admission
     * remain. Sync statistics still record the wait through the full path. */
    if (!run->sync_observer) {
        uint64_t frontier = __atomic_load_n(&run->frontier,
                                            __ATOMIC_ACQUIRE);
        if (frontier - run->frontier_base >= run->issued) {
            domain_release_issuer(run);
            dsp_domain_init(&dom, mach, NULL);
            domain_drain_edges(&dom, run);
            domain_drain_codec_pcm(run);
            domain_apply_upload_writes(run, run->issued);
            if (reason == DSP_SYNC_SNAPSHOT)
                domain_apply_inputs(run, mach->mad2.rtc_mono);
            run->parallel_memory = DOMAIN_PARALLEL_RECHECK;
            run->services_valid = 0;
            return 0;
        }
    }
    domain_issue_publish(run);
    if (domain_wait(run, run->issued, reason, 0, has_access, address, size) != 0)
        return -1;
    dsp_domain_init(&dom, mach, NULL);
    domain_drain_edges(&dom, run);
    domain_drain_codec_pcm(run);
    domain_apply_upload_writes(run, run->issued);
    if (reason == DSP_SYNC_SNAPSHOT)
        domain_apply_inputs(run, mach->mad2.rtc_mono);
    /* The caller may now restore/reconfigure this same backend. Re-admit
     * actual settings before the next issue, while no work is in flight. */
    run->parallel_memory = DOMAIN_PARALLEL_RECHECK;
    run->services_valid = 0;
    return 0;
}

void dsp_domain_publish_issued(struct Dct3Machine *mach)
{
    if (mach) domain_issue_publish(mach->domain_rt);
}

int dsp_domain_sync(struct Dct3Machine *mach)
{
    return domain_sync(mach, DSP_SYNC_UNCLASSIFIED, 0, 0u, 0u);
}
int dsp_domain_sync_reason(struct Dct3Machine *mach, DspSyncReason reason)
{
    return domain_sync(mach, reason, 0, 0u, 0u);
}
int dsp_domain_sync_access(struct Dct3Machine *mach, DspSyncReason reason,
                           uint32_t address, unsigned size)
{
    int status = domain_sync(mach, reason, 1, address, size);
    if (!status && mach && mach->native_d2m.poll_enabled)
        machine_observe_joined_dsp_ring(mach);
    return status;
}

uint64_t dsp_domain_frontier(struct Dct3Machine *mach)
{
    DspDomainRun *run;
    if (!mach || !mach->domain_rt) return 0;
    run = mach->domain_rt;
    if (!run->worker) return 0;
    return __atomic_load_n(&run->frontier, __ATOMIC_ACQUIRE);
}

uint64_t dsp_domain_causal_horizon(struct Dct3Machine *mach)
{
    DspDomainRun *run;
    if (!mach) return 0;
    run = mach->domain_rt;
    if (!run || !run->worker) {
        /* Inline execution applies every event synchronously, so the
         * horizon is the owner's current emulated time. */
        return mach->mad2.rtc_mono;
    }
    return __atomic_load_n(&run->frontier_rtc, __ATOMIC_ACQUIRE);
}

void dsp_domain_preempt_poll(Dct3Machine *mach, int allow_fiq, int allow_irq,
                            int *fiq, int *irq)
{
#if DCT3_HAS_C54X
    DspDomainRun *run = mach->domain_rt;
    if (run && (run->issuer_owns ||
                (run->worker && run->threaded && dsp_domain_sched_mode() == 1))) {
        unsigned ctrl = mach->mad2.intctrl_gate ? mach->mad2.int_ctrl : 0u;
        unsigned enabled_fiq = (uint8_t)~mach->mad2.fiq_mask;
        unsigned active_fiq = mach->mad2.fiq_pending & enabled_fiq;
        unsigned active_irq = mach->mad2.irq_pending & (uint8_t)~mach->mad2.irq_mask;
        bool fiq_unmasked = allow_fiq && !(mach->mad2.intctrl_gate &&
            ctsi_fiq_blocked(ctrl, mach->mad2.fiq_enable_steps));
        /* A new DSP source can matter only if it can change which
         * interrupt this instruction sees. Priority scans can wait until
         * after the DSP prefix has published any new pending bits. */
        bool check_fiq = fiq_unmasked &&
            (((enabled_fiq & 1u) && !(active_fiq & 1u)) ||
             ((enabled_fiq & 2u) && !(active_fiq & 3u)));
        bool has_fiq = fiq_unmasked &&
            (active_fiq || (mach->mad2.fiq8_ctrl & 6u) == 2u);
        bool check_irq = allow_irq && !(ctrl & 8u) && !has_fiq &&
            !(mach->mad2.irq_mask & 16u) && !(active_irq & 31u);
        if (check_fiq || check_irq) {
            if (run->issuer_owns) {
                if (run->issued != run->issue_published && run->issued != run->quiet_seq &&
                    !domain_defer_quiet(run))
                    domain_run_issuer_grant(run, run->issuer_stamp);
            } else if (!domain_run_unpublished(run)) {
                domain_issue_publish(run);
                uint64_t frontier = __atomic_load_n(&run->frontier, __ATOMIC_ACQUIRE);
                if (frontier - run->frontier_base < run->issued &&
                    domain_wait(run, run->issued, DSP_SYNC_INTERRUPT_POLL, 0, 0, 0u, 0u) != 0)
                    abort();
            }
            DspDomain dom;
            dsp_domain_init(&dom, mach, NULL);
            domain_drain_edges(&dom, run);
            domain_drain_codec_pcm(run);
        }
    }
#else
    (void)allow_fiq;
    (void)allow_irq;
#endif
    mad2_preempt_poll(&mach->mad2, fiq, irq);
}

static int exec_threaded(void)
{
    return exec_mode() == 1;
}

static DspDomainRun *domain_control_ensure(Dct3Machine *mach)
{
    DspDomainRun *run;
    if (!mach) return NULL;
    run = mach->domain_rt;
    if (run) return run;
    run = calloc(1, sizeof *run);
    if (!run) return NULL;
    run->mach = mach;
    run->threaded = run->requested_threaded = exec_threaded();
    run->frontier = mach->mad2.dsp_steps;
    dsp_transport_init(&run->to_main);
    dsp_transport_init(&run->to_worker);
#if DCT3_HAS_C54X
    if (mach->dsp_composition == DSP_COMPOSITION_C54X &&
        (dsp54_cold_upload_trial_enabled() || dsp54_resident_hpi_trial_enabled()))
        run->upload_writes = calloc(1, sizeof *run->upload_writes);
#endif
    mach->domain_rt = run;
    return run;
}

static void domain_codec_queue_free(DspDomainRun *run)
{
    if (!run) return;
    free(run->codec_cycles);
    free(run->codec_rates);
    free(run->codec_samples);
    run->codec_cycles = NULL;
    run->codec_rates = NULL;
    run->codec_samples = NULL;
    run->codec_head = run->codec_tail = 0;
    run->codec_overflow = 0;
}

static int domain_worker_ensure(DspDomainRun *run)
{
    if (!run) return 0;
    if (run->worker) return 1;
    if (!run->codec_cycles) {
        run->codec_cycles = calloc(DSP_DOMAIN_CODEC_PCM_CAP,
                                   sizeof *run->codec_cycles);
        run->codec_rates = calloc(DSP_DOMAIN_CODEC_PCM_CAP,
                                  sizeof *run->codec_rates);
        run->codec_samples = calloc(DSP_DOMAIN_CODEC_PCM_CAP,
                                    sizeof *run->codec_samples);
        if (!run->codec_cycles || !run->codec_rates || !run->codec_samples) {
            domain_codec_queue_free(run);
            fprintf(stderr, "[dsp-domain] codec PCM queue allocation "
                            "failed; staying inline\n");
            return 0;
        }
    }
    /* F1: per-grant emulated-time stamps; written by the issuer before
     * the target is published, read by the worker when its sequence
     * comes up. Allocated with the worker so inline-only runs (which
     * execute live anyway) never pay for it. */
    if (!run->grant_rtc) {
        run->grant_rtc = calloc(DSP_DOMAIN_GRANT_CAP,
                                sizeof *run->grant_rtc);
        if (!run->grant_rtc) {
            fprintf(stderr, "[dsp-domain] grant stamp ring allocation "
                            "failed; staying inline\n");
            return 0;
        }
    }
    /* F2: the new worker is a new lifecycle generation. Bump before
     * creation so every message it produces or receives carries this
     * generation's identity (creation publishes run to the worker). */
    run->epoch++;
    domain_worker_delay_init();
    run->worker = dsp_domain_worker_create(domain_run_tick, run);
    if (run->worker) {
        /* New worker generation: restart window accounting from the
         * current global step count. */
        run->issued = 0;
        run->issue_published = 0;
        run->quiet_retry_at = 0;
        run->issuer_owns = 0;
        run->issuer_enabled = thread_window() && delay_left <= 0;
        run->parallel_memory = DOMAIN_PARALLEL_RECHECK;
        run->services_valid = 0;
        run->exec_seq = 0;
        run->frontier_rtc = 0;   /* new generation completed nothing */
        run->frontier_base = run->mach->mad2.dsp_steps;
        __atomic_store_n(&run->frontier, run->frontier_base,
                         __ATOMIC_RELEASE);
        return 1;
    }
    fprintf(stderr, "[dsp-domain] threaded worker creation failed; "
                    "staying inline\n");
    return 0;
}
#if DCT3_HAS_C54X
/* RECHECK is set only at creation or a fully completed join/grant. This
 * query never samples worker-owned configuration while callbacks run. */
static int domain_parallel_memory_safe(DspDomainRun *run)
{
    if (run->parallel_memory == DOMAIN_PARALLEL_RECHECK) {
        run->parallel_memory = c54x_parallel_memory_safe(run->ctx)
            ? DOMAIN_PARALLEL_ALLOWED : DOMAIN_PARALLEL_BLOCKED;
        if (run->parallel_memory == DOMAIN_PARALLEL_ALLOWED) {
            if (!run->services_valid) {
                run->services_base =
                    machine_dsp_tick_services_captured(run->mach, 0, 0);
                run->services_base.irq.raise_irq = domain_raise_irq;
                run->services_base.irq.raise_fiq = domain_raise_fiq;
                run->services_base.irq.ctx = run;
                run->services_valid = 1;
            }
        } else {
            run->services_valid = 0;
        }
    }
    return run->parallel_memory == DOMAIN_PARALLEL_ALLOWED;
}
#endif
static void domain_drain_codec_pcm(DspDomainRun *run)
{
    uint64_t head, tail;
    if (!run) return;
    if (run->codec_overflow) {
        fprintf(stderr, "[dsp-domain] codec PCM queue overflow; "
                        "halting\n");
        abort();
    }
    if (!run->codec_consumer || !run->codec_cycles) return;
    head = __atomic_load_n(&run->codec_head, __ATOMIC_RELAXED);
    tail = __atomic_load_n(&run->codec_tail, __ATOMIC_ACQUIRE);
    while (head < tail) {
        unsigned slot = (unsigned)(head & DSP_DOMAIN_CODEC_PCM_MASK);
        uint64_t cycle = run->codec_cycles[slot];
        uint32_t rate = run->codec_rates[slot];
        int16_t sample = run->codec_samples[slot];
        run->codec_consumer(run->codec_consumer_opaque, run->mach,
                            cycle, rate, sample);
        ++head;
        __atomic_store_n(&run->codec_head, head, __ATOMIC_RELEASE);
    }
}

void dsp_domain_set_codec_pcm_consumer(struct Dct3Machine *mach,
                                       DspDomainCodecPcmFn fn,
                                       void *opaque)
{
    DspDomainRun *run;
    if (!mach) return;
#if DCT3_HAS_C54X
    if (mach->dsp_composition != DSP_COMPOSITION_C54X) return;
    run = domain_control_ensure(mach);
    if (!run) return;
    if (run->codec_consumer != fn || run->codec_consumer_opaque != opaque)
        dsp_domain_materialize(mach);
    run->codec_consumer = fn;
    run->codec_consumer_opaque = opaque;
#else
    (void)fn;
    (void)opaque;
#endif
}

int dsp_domain_set_codec_playback(struct Dct3Machine *mach,
                                  DspDomainPlaybackSampleFn publish,
                                  DspDomainPlaybackCommitFn commit)
{
#if DCT3_HAS_C54X
    if (!mach || mach->dsp_composition != DSP_COMPOSITION_C54X ||
        !publish || !commit)
        return 0;
    DspDomainRun *run = domain_control_ensure(mach);
    if (!run)
        return 0;
    dsp_domain_materialize(mach);
    run->codec_playback_publish = publish;
    run->codec_playback_commit = commit;
    run->codec_playback_frontier = mach->mad2.rtc_mono;
    return 1;
#else
    (void)mach;
    (void)publish;
    (void)commit;
    return 0;
#endif
}

int dsp_domain_publish_codec_frame(struct Dct3Machine *mach,
                                   uint64_t cycle, uint32_t rate,
                                   uint32_t legacy_rate, int16_t sample)
{
#if DCT3_HAS_C54X
    DspDomainRun *run = mach ? mach->domain_rt : NULL;
    if (!run || !run->codec_playback_publish)
        return mach && dsp_domain_publish_codec_pcm(mach, mach->mad2.rtc_mono,
                                                   legacy_rate, sample) > 0;
    /* The first frame after a clock restart may be due on a closed
     * presentation cycle. Retire it on the first open cycle. */
    if (cycle < run->codec_playback_frontier)
        cycle = run->codec_playback_frontier;
    run->codec_playback_publish(cycle, rate, sample);
    return 1;
#else
    (void)mach; (void)cycle; (void)rate; (void)legacy_rate; (void)sample;
    return 0;
#endif
}

int dsp_domain_publish_codec_pcm(struct Dct3Machine *mach,
                                 uint64_t sample_cycle,
                                 uint32_t sample_rate_hz,
                                 int16_t sample)
{
    DspDomainRun *run;
    uint64_t head, tail;
    unsigned slot;
    if (!mach) return 0;
    run = mach->domain_rt;
    if (!run || !run->threaded || !run->worker || !run->codec_consumer ||
        !run->codec_cycles)
        return 0;
    tail = __atomic_load_n(&run->codec_tail, __ATOMIC_RELAXED);
    head = __atomic_load_n(&run->codec_head, __ATOMIC_ACQUIRE);
    if (tail - head >= DSP_DOMAIN_CODEC_PCM_CAP) {
        run->codec_overflow = 1;
        return -1;
    }
    slot = (unsigned)(tail & DSP_DOMAIN_CODEC_PCM_MASK);
    run->codec_cycles[slot] = sample_cycle;
    run->codec_rates[slot] = sample_rate_hz;
    run->codec_samples[slot] = sample;
    __atomic_store_n(&run->codec_tail, tail + 1u, __ATOMIC_RELEASE);
    return 1;
}

static void domain_drain_edges(DspDomain *dom, DspDomainRun *run)
{
    DspTransportMsg edge;
    if (run->edge_overflow) {
        fprintf(stderr, "[dsp-domain] IRQ edge queue "
                        "overflow; halting\n");
        abort();
    }
    /* F2: admit only edges due at the owner's current emulated time.
     * Edges are stamped with their producing tick's captured time and
     * queue in time order, so the first not-yet-due edge ends the
     * drain; it and everything behind it stay queued for a later
     * frontier. (Producers can only stamp the past, so in practice
     * this retains edges only while the owner clock is rewound by a
     * lifecycle event — exactly when early admission would be wrong.) */
    uint64_t now = dom->mach->mad2.rtc_mono;
    uint64_t stamp;
    while (dsp_transport_peek_head_stamp(&run->to_main, &stamp)) {
        if (stamp > now) break;
        if (!dsp_transport_try_pop(&run->to_main, &edge)) break;
        if (edge.kind != DSP_MSG_IRQ_EVENT) continue;
        if (edge.epoch != run->epoch) continue;   /* stale generation */
        if (edge.payload[1])
            mad2_raise_fiq(&dom->mach->mad2, edge.payload[0]);
        else
            mad2_raise_irq(&dom->mach->mad2, edge.payload[0]);
    }
}

static void domain_apply_request(DspDomain *dom, DspDomainRun *run)
{
    if (!run || !run->request_pending) return;
    run->request_pending = 0;
    if (run->requested_threaded == run->threaded) return;
    if (run->requested_threaded) {
        if (domain_worker_ensure(run))
            run->threaded = 1;
        else
            run->requested_threaded = run->threaded;
        return;
    }
    /* Switching off: let any windowed backlog complete (its ticks
     * were issued and must execute exactly once), drain residuals at
     * this same boundary, then join the worker. */
    domain_issue_publish(run);
    /* A failed wait leaves ownership indeterminate. */
    if (domain_wait(run, run->issued, DSP_SYNC_EXECUTION_TRANSFER,
                    0, 0, 0u, 0u) != 0)
        abort();
    domain_drain_edges(dom, run);
    domain_drain_codec_pcm(run);
    domain_apply_upload_writes(run, run->issued);
    /* The first inline grant must see doorbells already due on this
     * timeline, after their payloads. Future inputs keep the old epoch. */
    domain_apply_inputs(run, dom->mach->mad2.rtc_mono);
    dsp_domain_worker_destroy(run->worker);
    run->worker = NULL;
    run->threaded = 0;
    domain_codec_queue_free(run);
}

int dsp_domain_request_threaded(struct Dct3Machine *mach, int enabled)
{
    DspDomainRun *run;
    if (!mach) return 0;
#if DCT3_HAS_C54X
    if (mach->dsp_composition != DSP_COMPOSITION_C54X) return 0;
    run = domain_control_ensure(mach);
    if (!run) return 0;
    run->requested_threaded = enabled ? 1 : 0;
    run->request_pending = run->requested_threaded != run->threaded;
    return 1;
#else
    (void)enabled;
    return 0;
#endif
}

int dsp_domain_threaded(struct Dct3Machine *mach)
{
    DspDomainRun *run;
    if (!mach) return 0;
    run = mach->domain_rt;
    return run ? run->threaded : exec_threaded();
}

int dsp_domain_request_pending(struct Dct3Machine *mach)
{
    DspDomainRun *run;
    if (!mach) return 0;
    run = mach->domain_rt;
    return run ? run->request_pending : 0;
}

void dsp_domain_set_input_replay(struct Dct3Machine *mach,
                                 DspDomainInputReplayFn fn,
                                 void *opaque)
{
    DspDomainRun *run;
    if (!mach) return;
#if DCT3_HAS_C54X
    if (mach->dsp_composition != DSP_COMPOSITION_C54X) return;
    run = domain_control_ensure(mach);
    if (!run) return;
    if (run->input_replay != fn || run->input_replay_opaque != opaque)
        dsp_domain_materialize(mach);
    run->input_replay = fn;
    run->input_replay_opaque = opaque;
#else
    (void)fn;
    (void)opaque;
#endif
}

void dsp_domain_set_service(struct Dct3Machine *mach,
                            DspDomainServiceFn fn,
                            void *opaque)
{
    DspDomainRun *run;
    if (!mach) return;
#if DCT3_HAS_C54X
    if (mach->dsp_composition != DSP_COMPOSITION_C54X) return;
    run = domain_control_ensure(mach);
    if (!run) return;
    if (run->service != fn || run->service_opaque != opaque) {
        dsp_domain_materialize(mach);
        run->quiet_ready = NULL;
        run->quiet_offer = NULL;
        run->still_quiet = NULL;
    }
    run->service = fn;
    run->service_opaque = opaque;
#else
    (void)fn;
    (void)opaque;
#endif
}

int dsp_domain_set_sync_observer(struct Dct3Machine *mach,
                                  DspSyncObserverFn observer, void *opaque)
{
#if DCT3_HAS_C54X
    if (!mach || mach->dsp_composition != DSP_COMPOSITION_C54X ||
        dsp_domain_sync_reason(mach, DSP_SYNC_SERVICE_CONFIGURATION) != 0)
        return 0;
    DspDomainRun *run = domain_control_ensure(mach);
    if (!run) return 0;
    run->sync_observer = observer;
    run->sync_observer_opaque = opaque;
    return 1;
#else
    (void)mach; (void)observer; (void)opaque;
    return 0;
#endif
}

int dsp_domain_set_after_tick_service(struct Dct3Machine *mach,
                                      DspDomainServiceFn fn, void *opaque)
{
#if DCT3_HAS_C54X
    DspDomainRun *run;
    if (!mach || mach->dsp_composition != DSP_COMPOSITION_C54X ||
        dsp_domain_sync_reason(mach, DSP_SYNC_SERVICE_CONFIGURATION) != 0)
        return 0;
    run = domain_control_ensure(mach);
    if (!run) return 0;
    run->after_tick_service = fn;
    run->after_tick_opaque = opaque;
    return 1;
#else
    (void)mach; (void)fn; (void)opaque;
    return 0;
#endif
}

int dsp_domain_defer_input(struct Dct3Machine *mach, uint32_t addr,
                           int size, uint32_t value)
{
    DspDomainRun *run;
    DspTransportMsg msg;
    if (!mach) return 0;
    run = mach->domain_rt;
    if (!run || !run->threaded || !run->worker || !run->input_replay ||
        run->applying_inputs)
        return 0;
    dsp_domain_materialize(mach);
    memset(&msg, 0, sizeof msg);
    msg.kind = DSP_MSG_BUS_TRANSACTION;
    msg.rtc_mono = mach->mad2.rtc_mono;
    msg.epoch = run->epoch;
    msg.len = 9;
    memcpy(msg.payload + 0, &addr, 4);
    memcpy(msg.payload + 4, &value, 4);
    msg.payload[8] = (uint8_t)size;
    if (!dsp_transport_try_push(&run->to_worker, &msg)) {
        run->input_overflow = 1;
        return 1;   /* consumed; the tick boundary halts on overflow */
    }
    return 1;
}

int dsp_domain_try_queue_upload(struct Dct3Machine *mach, void *backend,
                                uint32_t address, int size, uint32_t value)
{
#if DCT3_HAS_C54X
    DspDomainRun *run = mach->domain_rt;
    if (!run || !run->upload_writes || run->ctx != backend ||
        !run->threaded || !run->worker ||
        run->parallel_memory != DOMAIN_PARALLEL_ALLOWED || !dsp_hpi_host_contains(address))
        return 0;
    if (run->quiet_seq) domain_flush_quiet(run);
    if (!c54x_cold_upload_payload(backend, address, size) &&
        !c54x_resident_send_payload(backend, address, size))
        return 0;
    DspTransportMsg msg = {
        .epoch = run->epoch,
        .rtc_mono = mach->mad2.rtc_mono,
        .after_grant = run->issued,
        .kind = DSP_MSG_BUS_TRANSACTION,
        .len = 9,
    };
    memcpy(msg.payload, &address, 4);
    memcpy(msg.payload + 4, &value, 4);
    msg.payload[8] = (uint8_t)size;
    return dsp_transport_try_push(run->upload_writes, &msg);
#else
    (void)mach;
    (void)backend;
    (void)address;
    (void)size;
    (void)value;
    return 0;
#endif
}

int dsp_domain_read_owned_hpi(struct Dct3Machine *mach, void *backend,
                              uint32_t address, int size, int interrupts_blocked,
                              uint32_t *out)
{
#if DCT3_HAS_C54X
    DspDomainRun *run = mach->domain_rt;
    if (!run || run->ctx != backend || !run->threaded || !run->worker ||
        run->parallel_memory != DOMAIN_PARALLEL_ALLOWED)
        return 0;
    if (!dsp_hpi_host_contains(address)) return 0;
    if (run->quiet_seq) domain_flush_quiet(run);
    const uint64_t frontier = __atomic_load_n(&run->frontier, __ATOMIC_ACQUIRE);
    const bool completed = frontier - run->frontier_base >= run->issued;
    if ((!completed && !interrupts_blocked) ||
        !c54x_resident_receive_payload(backend, address, size, out))
        return 0;
    if (completed) {
        DspDomain dom;
        dsp_domain_init(&dom, mach, NULL);
        domain_drain_edges(&dom, run);
        domain_drain_codec_pcm(run);
    }
    return 1;
#else
    (void)mach;
    (void)backend;
    (void)address;
    (void)size;
    (void)interrupts_blocked;
    (void)out;
    return 0;
#endif
}

static void domain_apply_inputs(DspDomainRun *run, uint64_t through)
{
    DspTransportMsg msg;
    if (!run || !run->input_replay) return;
    if (run->input_overflow) {
        fprintf(stderr, "[dsp-domain] deferred input queue overflow; "
                        "halting\n");
        abort();
    }
    run->applying_inputs = 1;
    /* F2: apply only inputs due at this tick's captured guest time.
     * Inputs queue in write-time order; the first future-stamped one
     * (possible when the worker lags the MCU's deposits) stays queued
     * until a tick whose frontier covers it. */
    uint64_t stamp;
    while (dsp_transport_peek_head_stamp(&run->to_worker, &stamp)) {
        uint32_t addr, value;
        if (stamp > through) break;
        if (!dsp_transport_try_pop(&run->to_worker, &msg)) break;
        if (msg.kind != DSP_MSG_BUS_TRANSACTION) continue;
        if (msg.epoch != run->epoch) continue;   /* stale generation */
        memcpy(&addr, msg.payload + 0, 4);
        memcpy(&value, msg.payload + 4, 4);
        run->input_replay(run->input_replay_opaque, addr,
                          (int)msg.payload[8], value);
    }
    run->applying_inputs = 0;
}

void dsp_domain_tick(DspDomain *dom)
{
    if (!dom || !dom->mach) return;
#if DCT3_HAS_C54X
    {
        DspDomainRun *run = dom->mach->domain_rt;
        /* The retained issuer holds a parked worker and an admitted
         * service view. One pending grant fits in its private stamp. */
        if (run && run->issuer_owns && !run->request_pending &&
            run->ctx == dom->backend_ctx &&
            (run->issued == run->issue_published || run->issued == run->quiet_seq)) {
            if (run->quiet_seq) domain_limit_quiet_window(run);
            run->issuer_stamp = dom->mach->mad2.rtc_mono;
            ++run->issued;
            domain_drain_edges(dom, run);
            domain_drain_codec_pcm(run);
            return;
        }
        if (!run) run = domain_control_ensure(dom->mach);
        if (run) domain_apply_request(dom, run);
        /* Park the worker before replacing its backend binding. */
        if (run && run->ctx != dom->backend_ctx) {
            if (dsp_domain_sync_reason(dom->mach, DSP_SYNC_BACKEND_REBIND) != 0) abort();
            run->ctx = dom->backend_ctx;
        }
        /* Observers that sample owner state require serialized grants. */
        if (run && run->threaded && dsp_domain_sched_mode() == 1 &&
            !dsp54_diag_initlog_enabled() && !wprobe_on() &&
            domain_worker_ensure(run) && domain_parallel_memory_safe(run)) {
            /* The worker completes grants in issue order. The issuer
             * drains outputs here and waits only at the window limit. */
            uint64_t seq = domain_record_grant(run);
            /* F5: publish the worker target in batches of 32 grants
             * (aligned with the worker's own kick cadence); the lag
             * wait below flushes only if its target is unpublished;
             * every full sync/lifecycle path flushes all issued work. */
            if (seq - run->issue_published >= 32u)
                domain_issue_publish(run);
            domain_drain_edges(dom, run);
            domain_drain_codec_pcm(run);
            if (!run->issuer_owns) {
                uint64_t frontier = __atomic_load_n(&run->frontier,
                                                    __ATOMIC_ACQUIRE);
                uint64_t completed = frontier - run->frontier_base;
                /* Cap outstanding issues so a pending tick's stamp
                 * slot can never be overwritten (ring of CAP slots;
                 * keep half in reserve for in-flight drains). */
                uint64_t window = thread_window();
                uint64_t cap = DSP_DOMAIN_GRANT_CAP / 2u;
                if (window > cap) window = cap;
                if (run->issued - completed > window) {
                    uint64_t needed = run->issued - window;
                    /* Published work owns its wakeup. Keep the batch
                     * intact when this older prefix is already visible. */
                    if (needed > run->issue_published)
                        domain_issue_publish(run);
                    if (domain_wait(run, needed, DSP_SYNC_WINDOW_LIMIT, 0, 0, 0u, 0u) != 0) {
                        fprintf(stderr, "[dsp-domain] threaded window "
                                        "wait failed; halting\n");
                        abort();
                    }
                    domain_drain_edges(dom, run);
                    domain_drain_codec_pcm(run);
                }
            }
            return;
        }
        if (run && run->threaded && domain_worker_ensure(run)) {
            if (run->issuer_owns) {
                domain_issue_publish(run);
                domain_release_issuer(run);
            }
            (void)domain_record_grant(run);
            DspSyncReason reason = DSP_SYNC_EXACT_MODE;
            if (run->sync_observer && dsp_domain_sched_mode() == 1)
                reason = dsp54_diag_initlog_enabled() || wprobe_on()
                    ? DSP_SYNC_OBSERVER_EXACT : DSP_SYNC_UNSAFE_MEMORY;
            if (domain_wait(run, run->issued, reason, 1, 0, 0u, 0u) == 0) {
                /* T5b: apply the tick's timestamped IRQ/FIQ edges at
                 * the same admission point inline uses (after the
                 * tick, before the next instruction). Pending-bit
                 * coalescing makes the applied set identical. */
                domain_drain_edges(dom, run);
                domain_drain_codec_pcm(run);
                run->parallel_memory = DOMAIN_PARALLEL_RECHECK;
                run->services_valid = 0;
                return;
            }
            /* A failed exact grant means the tick did not verifiably
             * run exactly once. Defined error state (plan §9): stop
             * loudly instead of continuing from a partial step. */
            fprintf(stderr, "[dsp-domain] threaded grant failed; "
                            "halting before a partial step\n");
            abort();
        }
    }
#endif
    dsp_domain_tick_inline(dom);
}

void dsp_domain_detach(struct Dct3Machine *mach)
{
    DspDomainRun *run;
    if (!mach || !mach->domain_rt) return;
    run = mach->domain_rt;
    if ((run->quiet_seq || dsp_transport_count(run->upload_writes)) &&
        dsp_domain_sync_reason(mach, DSP_SYNC_SHUTDOWN) != 0)
        abort();
    mach->domain_rt = NULL;
    domain_release_issuer(run);
    dsp_domain_worker_destroy(run->worker);
    domain_codec_queue_free(run);
    free(run->grant_rtc);
    free(run->upload_writes);
    free(run);
}
