/* T1/T3: domain engine — inline body plus the threaded exact-grant
 * adapter behind the same handle. See dsp_domain.h. */

#include "machine/dsp_domain.h"
#include "machine/machine.h"
#include "machine/dsp_domain_worker.h"
#include "machine/dsp_transport.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#if DCT3_HAS_C54X
#include "dsp/c54x/dsp54_bridge_tick.h"
#include "dsp/c54x/dsp54_bridge_diag.h"
#endif

void dsp_domain_init(DspDomain *dom, struct Dct3Machine *mach,
                     void *backend_ctx)
{
    if (!dom) return;
    dom->mach = mach;
    dom->backend_ctx = backend_ctx;
}

/* DSP54_WINDOW_PROBE measures quiet runs between MDI cursor changes and
 * IRQ/FIQ changes. Bus doorbell strobes are outside this measurement. */
#if DCT3_HAS_C54X
#include "dsp/mdi/mdi_trace.h"

typedef struct WindowProbe {
    int primed;
    MdiCursorSnapshot last;
    uint8_t last_irq, last_fiq;
    uint64_t quiet_run, max_quiet, ticks, crossings;
    uint64_t cause_snd, cause_rcv, cause_irq;
    uint64_t buckets[8];
} WindowProbe;
static WindowProbe g_wprobe;

static int wprobe_on(void)
{
    static int on = -1;
    if (on < 0) on = getenv("DSP54_WINDOW_PROBE") ? 1 : 0;
    return on;
}

static void wprobe_print(void)
{
    fprintf(stderr, "[window-probe] ticks=%llu crossings=%llu "
            "(snd=%llu rcv=%llu irq=%llu) max-quiet=%llu\n",
            (unsigned long long)g_wprobe.ticks,
            (unsigned long long)g_wprobe.crossings,
            (unsigned long long)g_wprobe.cause_snd,
            (unsigned long long)g_wprobe.cause_rcv,
            (unsigned long long)g_wprobe.cause_irq,
            (unsigned long long)g_wprobe.max_quiet);
    fprintf(stderr, "[window-probe] quiet-run buckets "
            "[1,2-9,10-99,100-999,1k-9.9k,10k-99k,100k-999k,1M+]: "
            "%llu %llu %llu %llu %llu %llu %llu %llu\n",
            (unsigned long long)g_wprobe.buckets[0],
            (unsigned long long)g_wprobe.buckets[1],
            (unsigned long long)g_wprobe.buckets[2],
            (unsigned long long)g_wprobe.buckets[3],
            (unsigned long long)g_wprobe.buckets[4],
            (unsigned long long)g_wprobe.buckets[5],
            (unsigned long long)g_wprobe.buckets[6],
            (unsigned long long)g_wprobe.buckets[7]);
}

static void wprobe_sample(Dct3Machine *mach, MdiCursorSnapshot *snap,
                          uint8_t *irq, uint8_t *fiq)
{
    mdi_trace_sample(&mach->mad2, snap, mdi_trace_peek_mem, NULL);
    *irq = mach->mad2.irq_pending;
    *fiq = mach->mad2.fiq_pending;
}

static void wprobe_after(Dct3Machine *mach)
{
    MdiCursorSnapshot snap;
    uint8_t irq, fiq;
    int snd, rcv, irqchg;
    wprobe_sample(mach, &snap, &irq, &fiq);
    ++g_wprobe.ticks;
    if (!g_wprobe.primed) {
        g_wprobe.primed = 1;
        g_wprobe.last = snap;
        g_wprobe.last_irq = irq;
        g_wprobe.last_fiq = fiq;
        atexit(wprobe_print);
        return;
    }
    snd = snap.valid && g_wprobe.last.valid &&
          (snap.snd_tail != g_wprobe.last.snd_tail ||
           snap.snd_head != g_wprobe.last.snd_head);
    rcv = snap.valid && g_wprobe.last.valid &&
          (snap.rcv_tail != g_wprobe.last.rcv_tail ||
           snap.rcv_head != g_wprobe.last.rcv_head);
    irqchg = (irq != g_wprobe.last_irq) || (fiq != g_wprobe.last_fiq);
    if (snd || rcv || irqchg) {
        uint64_t r = g_wprobe.quiet_run;
        int b = (r == 0) ? 0 : (r < 10) ? 1 : (r < 100) ? 2 :
                (r < 1000) ? 3 : (r < 10000) ? 4 : (r < 100000) ? 5 :
                (r < 1000000) ? 6 : 7;
        ++g_wprobe.buckets[b];
        if (r > g_wprobe.max_quiet) g_wprobe.max_quiet = r;
        g_wprobe.quiet_run = 0;
        ++g_wprobe.crossings;
        g_wprobe.cause_snd += (uint64_t)snd;
        g_wprobe.cause_rcv += (uint64_t)rcv;
        g_wprobe.cause_irq += (uint64_t)irqchg;
    } else {
        ++g_wprobe.quiet_run;
    }
    g_wprobe.last = snap;
    g_wprobe.last_irq = irq;
    g_wprobe.last_fiq = fiq;
}
#endif

/* The one tick body lives with the threaded-run section below:
 * dsp_domain_execute(dom, run) with run NULL on the inline path. */

/* --- Threaded adapter (T3): exact rendezvous grants --------------- */

/* Per-machine threaded runtime. Heap-owned; the machine holds only an
 * opaque pointer (Dct3Machine.domain_rt) that snapshots never copy and
 * warm-reboot/teardown detach explicitly. */
enum { DOMAIN_PARALLEL_RECHECK, DOMAIN_PARALLEL_BLOCKED,
       DOMAIN_PARALLEL_ALLOWED };

typedef struct DspDomainRun {
    Dct3Machine *mach;
    void *ctx;                 /* bound by main while worker is parked */
    DspDomainWorker *worker;
    /* Generation-stable bindings, read by both threads. Keep them
     * away from the issuer's and executor's per-tick writes below. */
    uint64_t *grant_rtc;
    uint64_t frontier_base;
    /* T7a: active and requested execution ownership. A frontend request
     * only records requested_threaded; dsp_domain_tick applies it at the
     * next common boundary, before that tick executes, so exactly one
     * executor owns the domain at any time. */
    int threaded;
    int requested_threaded;
    int request_pending;
    /* T5b: worker->main timestamped IRQ/FIQ edges. The worker never
     * mutates Mad2 interrupt state directly; main applies the edges
     * at grant completion, the same admission point as inline. */
    DspTransport to_main;
    int edge_overflow;
    /* T6: worker-owned codec PCM SPSC. The DSP worker is the only
     * producer; the main thread is the only consumer and drains after
     * each exact grant. This replaces the threaded path's previous
     * direct write into the frontend's unified PCM ring, whose other
     * producer is the main thread's buzzer renderer. */
    uint64_t *codec_cycles;
    uint32_t *codec_rates;
    int16_t *codec_samples;
    uint64_t codec_head;
    uint64_t codec_tail;
    int codec_overflow;
    DspDomainCodecPcmFn codec_consumer;
    void *codec_consumer_opaque;
    /* T5d-1: main->worker deferred publication writes (first class:
     * DSPIF doorbell strobes), applied by the worker at tick start
     * through the backend-registered replay callback. */
    DspTransport to_worker;
    DspDomainInputReplayFn input_replay;
    void *input_replay_opaque;
    /* F4b: functional peer/protocol/media service, invoked at the
     * tick admission point on the executing thread. */
    DspDomainServiceFn service;
    void *service_opaque;
    int applying_inputs;
    int input_overflow;
    /* Main updates the issue sequence every instruction. Do not share its
     * line with worker input/control writes or generation-stable services,
     * even when the allocation base is not cache-line aligned. */
    unsigned char control_issuer_guard[64];
    /* T5d-2: ticks issued by main in parallel mode (main-owned), and
     * the dsp_steps value when the current worker generation started.
     * Both lag accounting and worker targets are generation-relative;
     * dsp_domain_frontier() stays in global dsp_steps. */
    uint64_t issued;
    /* F5: highest issued sequence published to the worker target.
     * Publication is batched (every 32 grants); every wait/sync/
     * lifecycle path flushes first, so the worker never lacks work
     * a waiter depends on. */
    uint64_t issue_published;
    /* Main-owned parked configuration admission, never serialized. */
    uint64_t parallel_memory;
    /* F1: emulated time captured when each tick was issued, one slot
     * per issued sequence (ring; outstanding issues are capped below
     * the ring size, so a pending tick's stamp is never overwritten).
     * The worker executes with this immutable timeline instead of
     * reading the live owner clock, which main keeps advancing.
     * exec_seq/exec_rtc are worker-owned. */
    /* Separate main-owned issue accounting from worker-private tick
     * state even when calloc's base is not cache-line aligned. */
    /* Reuse a padding word without moving executor/progress fields. */
    unsigned char issuer_padding[56];
    uint64_t exec_seq;
    uint64_t exec_rtc;
    /* Pre-increment dsp_steps for the executing tick, derived from
     * the generation base + sequence (the worker is the only
     * dsp_steps writer during a generation). Lets the worker build
     * its services view without sampling owner-thread clock fields. */
    uint64_t exec_steps;
    unsigned char executor_padding[64];
    /* Causal horizon: guest stamp of the last completed tick,
     * release-published before the step frontier. Every worker event
     * stamped <= horizon is guaranteed queued and visible to the
     * owner; events after it may still be in flight. Barrier
     * narrowing (F3) must consult this, never timing evidence. */
    uint64_t frontier_rtc;
    /* Completed dsp_steps, published with the horizon after a tick.
     * Only this progress group needs per-tick cross-thread traffic. */
    uint64_t frontier;
    /* F2: lifecycle identity of the current worker generation.
     * Bumped every time a worker is created; queued edges/inputs carry
     * the epoch of the generation that produced/received them, and
     * consumers reject messages from a dead generation instead of
     * admitting stale interrupts or writes into the new one. */
    uint64_t epoch;
    /* Composed only while parked; the next issue publishes these bindings.
     * Keep worker reads away from the per-tick progress writes above. */
    unsigned char services_padding[64];
    uint64_t services_valid;
    DspTickServices services_base;
    /* Lifecycle-bound completion owner; append without moving hot fields. */
    DspDomainServiceFn after_tick_service;
    void *after_tick_opaque;
    DspSyncObserverFn sync_observer;
    void *sync_observer_opaque;
    DspDomainPlaybackSampleFn codec_playback_publish;
    DspDomainPlaybackCommitFn codec_playback_commit;
    uint64_t codec_playback_frontier;
} DspDomainRun;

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
    msg.rtc_mono = run->exec_rtc;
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

static void domain_apply_inputs(DspDomainRun *run);

/* F1: capture this tick's emulated time before its sequence becomes
 * visible to the worker. Returns the new issued sequence. The stamp
 * write precedes the target publication in dsp_domain_tick (release
 * store), so the executing worker always sees its stamp. */
static uint64_t domain_record_grant(DspDomainRun *run)
{
    uint64_t seq = ++run->issued;
    if (run->grant_rtc)
        run->grant_rtc[seq & DSP_DOMAIN_GRANT_MASK] =
            run->mach->mad2.rtc_mono;
    return seq;
}

#if DCT3_HAS_C54X
static inline void dsp_domain_execute_with_services(DspDomain *dom,
                                                    DspDomainRun *run,
                                                    const DspTickServices *svc)
{
    if (run) {
        /* T5d-1: deferred publication writes land at tick start, in
         * timestamp order, before any domain service of this tick. */
        domain_apply_inputs(run);
    }
    /* F4b: functional domain service at the admission point — after
     * deferred inputs, before the native tick — on the executing
     * thread, with this tick's captured time/step count (owner-live
     * values inline, where execution is synchronous). */
    {
        DspDomainRun *srun = run ? run : dom->mach->domain_rt;
        if (srun && srun->service) {
            uint64_t srtc = run ? run->exec_rtc
                                : dom->mach->mad2.rtc_mono;
            uint64_t ssteps = run ? run->exec_steps
                                  : dom->mach->mad2.dsp_steps;
            srun->service(srun->service_opaque, dom->mach, srtc, ssteps);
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
    if (run) {
        /* The tick's events are already queued (produced above), so
         * publish the causal horizon before the step frontier: any
         * reader that observes the frontier also observes a horizon
         * covering this tick's stamp. */
        __atomic_store_n(&run->frontier_rtc, run->exec_rtc,
                         __ATOMIC_RELEASE);
        __atomic_store_n(&run->frontier, dom->mach->mad2.dsp_steps,
                         __ATOMIC_RELEASE);
    }
    if (wprobe_on()) wprobe_after(dom->mach);
}

/* Inline and exact-threaded grants may need a fresh service view. Keep its
 * stack allocation in this path so the parked parallel view needs none. */
static void __attribute__((noinline))
dsp_domain_execute_fallback(DspDomain *dom, DspDomainRun *run)
{
    DspTickServices svc = (run && run->grant_rtc)
        ? machine_dsp_tick_services_captured(dom->mach, run->exec_rtc,
                                              run->exec_steps)
        : machine_dsp_tick_services(dom->mach);
    if (run) {
        svc.irq.raise_irq = domain_raise_irq;
        svc.irq.raise_fiq = domain_raise_fiq;
        svc.irq.ctx = run;
    }
    dsp_domain_execute_with_services(dom, run, &svc);
}
#endif

static void dsp_domain_execute(DspDomain *dom, DspDomainRun *run)
{
#if DCT3_HAS_C54X
    /* The issuer composes the service view while parked and publishes it
     * with the grants. Only the worker updates its captured clock until
     * the last grant publishes completion. This is the pre-increment
     * view, and its IRQ callbacks post timestamped edges to the owner. */
    if (run && run->grant_rtc && run->services_valid) {
        DspTickServices *svc = &run->services_base;
        svc->clock.rtc_mono = run->exec_rtc;
        svc->clock.dsp_steps = run->exec_steps;
        dsp_domain_execute_with_services(dom, run, svc);
    } else {
        dsp_domain_execute_fallback(dom, run);
    }
#else
    (void)dom;
    (void)run;
#endif
}

/* ATD3: process up to `available` issued grants per callback. Every
 * grant inside the batch keeps its exact per-tick semantics (captured
 * stamp, due-gated inputs, service hook, frontier publication); only
 * callback/loop/setup overhead is amortized. The batch is capped so
 * stop/wait latency stays bounded. */
static uint64_t domain_run_tick(void *opaque, uint64_t available)
{
    DspDomainRun *run = opaque;
    DspDomain dom;
    uint64_t count = available < 32u ? available : 32u;
    uint64_t i;
    /* T4 test hook: adversarial host delay inside the worker during the
     * first N ticks (startup exchanges). Host delay must not consume
     * guest time: main waits on the exact grant, so the guest outcome
     * has to stay identical — that identity is the T4 evidence. */
    static long delay_left = -1;
    static long delay_us = 0;
    if (delay_left < 0) {
        const char *v = getenv("DSP54_THREAD_DELAY_US");
        const char *n = getenv("DSP54_THREAD_DELAY_TICKS");
        delay_us = v ? atol(v) : 0;
        delay_left = n ? atol(n) : 100000L;
        if (delay_us <= 0) delay_left = 0;
    }
    dsp_domain_init(&dom, run->mach, run->ctx);
    for (i = 0; i < count; ++i) {
        if (delay_left > 0) {
            --delay_left;
            usleep((useconds_t)delay_us);
        }
        /* F1: ticks run in issue order, so the next sequence's captured
         * stamp is this tick's emulated time. Without a ring (should not
         * happen once the worker exists) fall back to the live clock. */
        ++run->exec_seq;
        run->exec_rtc = run->grant_rtc
            ? run->grant_rtc[run->exec_seq & DSP_DOMAIN_GRANT_MASK]
            : run->mach->mad2.rtc_mono;
        run->exec_steps = run->frontier_base + run->exec_seq - 1u;
        dsp_domain_execute(&dom, run);
    }
    if (run->codec_playback_commit && count) {
        run->codec_playback_frontier = run->exec_rtc;
        run->codec_playback_commit(run->codec_playback_frontier);
    }
    return count;
}

void dsp_domain_tick_inline(DspDomain *dom)
{
    if (!dom || !dom->mach) return;
    dsp_domain_execute(dom, NULL);
#if DCT3_HAS_C54X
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
        dsp_domain_worker_issue(run->worker, run->issued);
        run->issue_published = run->issued;
    }
}

static int domain_wait(DspDomainRun *run, uint64_t target,
                         DspSyncReason reason, int grant,
                         int has_access, uint32_t address, unsigned size)
{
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
    /* When all grants have retired, only drains and service re-admission
     * remain. Sync statistics still record the wait through the full path. */
    if (!run->sync_observer) {
        uint64_t frontier = __atomic_load_n(&run->frontier,
                                            __ATOMIC_ACQUIRE);
        if (frontier - run->frontier_base >= run->issued) {
            dsp_domain_init(&dom, mach, NULL);
            domain_drain_edges(&dom, run);
            domain_drain_codec_pcm(run);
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
    run->worker = dsp_domain_worker_create(domain_run_tick, run);
    if (run->worker) {
        /* New worker generation: restart window accounting from the
         * current global step count. */
        run->issued = 0;
        run->issue_published = 0;
        run->parallel_memory = DOMAIN_PARALLEL_RECHECK;
        run->services_valid = 0;
        run->exec_seq = 0;
        run->exec_rtc = 0;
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
    (void)domain_wait(run, run->issued, DSP_SYNC_EXECUTION_TRANSFER, 0, 0, 0u, 0u);
    domain_drain_edges(dom, run);
    domain_drain_codec_pcm(run);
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

static void domain_apply_inputs(DspDomainRun *run)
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
        if (stamp > run->exec_rtc) break;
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
        DspDomainRun *run = domain_control_ensure(dom->mach);
        if (run) domain_apply_request(dom, run);
        /* A backend binding is stable between lifecycle boundaries.
         * Rewriting the same pointer on every issue races the worker's
         * read and invalidates its binding cache line. A real change
         * parks the worker before replacing the binding. */
        if (run && run->ctx != dom->backend_ctx) {
            if (dsp_domain_sync_reason(dom->mach, DSP_SYNC_BACKEND_REBIND) != 0) abort();
            run->ctx = dom->backend_ctx;
        }
        /* These explicit observers sample owner-side pending/RAM state.
         * Keep their reference observation serialized; normal runs have
         * neither observer and retain parallel issue. */
        if (run && run->threaded && dsp_domain_sched_mode() == 1 &&
            !dsp54_diag_initlog_enabled() && !wprobe_on() &&
            domain_worker_ensure(run) && domain_parallel_memory_safe(run)) {
            /* T5d-2 windowed issue: the worker completes issued ticks
             * in order and never leads; main returns immediately and
             * only waits when the lag would exceed the window. Edges
             * and codec PCM drain opportunistically each call, and in
             * full whenever main syncs. Worker failure is a defined
             * halt, as in exact mode. */
            uint64_t seq = domain_record_grant(run);
            /* F5: publish the worker target in batches of 32 grants
             * (aligned with the worker's own kick cadence); the lag
             * wait below flushes only if its target is unpublished;
             * every full sync/lifecycle path flushes all issued work. */
            if (seq - run->issue_published >= 32u) {
                dsp_domain_worker_issue(run->worker, seq);
                run->issue_published = seq;
            }
            domain_drain_edges(dom, run);
            domain_drain_codec_pcm(run);
            {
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
    mach->domain_rt = NULL;
    dsp_domain_worker_destroy(run->worker);
    domain_codec_queue_free(run);
    free(run->grant_rtc);
    free(run);
}
