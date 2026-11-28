#include <pthread.h>
#include <sched.h>
#include <unistd.h>
/* Tick-service values must follow joined rebinding and retain worker IRQs. */
static void check_worker_tick_services(Dct3Machine *mach, uint64_t rtc)
{
    Dsp54BridgeCtx *bridge = mach->mad2.dsp_backend;
    DspTickServices live = machine_dsp_tick_services(mach);
    const DspTickServices *got = &bridge->tick_svc;
    CHECK(got->mem.base == live.mem.base);
    CHECK(got->mem.mask == live.mem.mask);
    CHECK(got->clock.rtc_mono == rtc);
    CHECK(got->clock.dsp_steps == mach->mad2.dsp_steps);
    CHECK(got->radio.rf == live.radio.rf);
    CHECK(got->radio.rf_synth_model == live.radio.rf_synth_model);
    CHECK(got->radio.dsp_image_id == live.radio.dsp_image_id);
    CHECK(got->radio.dsp_image_error == live.radio.dsp_image_error);
    CHECK(got->radio.dsp_image_protocol == live.radio.dsp_image_protocol);
    CHECK(got->radio.rf_topology == live.radio.rf_topology);
    CHECK(got->irq.ctx != NULL && got->irq.ctx != live.irq.ctx);
    CHECK(got->irq.raise_irq != NULL &&
          got->irq.raise_irq != live.irq.raise_irq);
    CHECK(got->irq.raise_fiq != NULL &&
          got->irq.raise_fiq != live.irq.raise_fiq);
}

typedef struct TickServiceEdgeProbe {
    unsigned count, bad;
    uint64_t rtc, steps;
} TickServiceEdgeProbe;

static void tick_service_edge(void *opaque, Dct3Machine *mach,
                               uint64_t rtc, uint64_t steps)
{
    TickServiceEdgeProbe *p = opaque;
    Dsp54BridgeCtx *bridge = mach->mad2.dsp_backend;
    ++p->count;
    p->rtc = rtc;
    p->steps = steps;
    if (!bridge->tick_svc.irq.ctx ||
        bridge->tick_svc.irq.ctx == &mach->mad2 ||
        !bridge->tick_svc.irq.raise_fiq) {
        p->bad = 1u;
        return; /* Never invoke a wrongly installed main callback here. */
    }
    bridge->tick_svc.irq.raise_fiq(bridge->tick_svc.irq.ctx, 1u);
}

typedef struct TickCompletionProbe {
    pthread_t owner;
    uint64_t base_steps, expected[128], seen[128];
    unsigned issued, count, bad, worker_seen, owner_seen;
} TickCompletionProbe;

static void tick_completion(void *opaque, Dct3Machine *mach,
                              uint64_t rtc, uint64_t steps)
{
    TickCompletionProbe *p = opaque;
    Dsp54BridgeCtx *bridge = mach->mad2.dsp_backend;
    unsigned slot = p->count++;
    if (slot >= 128u) { p->bad = 1u; return; }
    p->seen[slot] = rtc;
    if (steps != p->base_steps + slot + 1u ||
        mach->mad2.dsp_steps != steps ||
        bridge->tick_svc.clock.rtc_mono != rtc ||
        bridge->tick_svc.clock.dsp_steps != steps)
        p->bad = 1u;
    if (dsp_domain_threaded(mach)) {
        ++p->worker_seen;
        if (pthread_equal(p->owner, pthread_self()) ||
            dsp_domain_frontier(mach) >= steps)
            p->bad = 1u;
    } else {
        ++p->owner_seen;
        if (!pthread_equal(p->owner, pthread_self())) p->bad = 1u;
    }
}

static void test_after_tick_services(Dct3Machine *mach, DspDomain *dom)
{
    TickCompletionProbe p = {0};
    p.owner = pthread_self();
    p.base_steps = mach->mad2.dsp_steps;
    CHECK(dsp_domain_set_after_tick_service(mach, tick_completion, &p));
    for (unsigned phase = 0; phase < 3u; ++phase) {
        CHECK(dsp_domain_request_threaded(mach, phase != 1u));
        for (unsigned n = 0; n < 39u; ++n) {
            mach->mad2.rtc_mono += 3u + (n * 7u) % 13u;
            p.expected[p.issued++] = mach->mad2.rtc_mono;
            dsp_domain_tick(dom);
        }
        /* Re-registering at an unfinished window must join the old hook. */
        CHECK(dsp_domain_set_after_tick_service(mach, tick_completion, &p));
        CHECK(p.count == p.issued && !p.bad);
        for (unsigned n = 0; n < p.count; ++n)
            CHECK(p.seen[n] == p.expected[n]);
    }
    CHECK(p.worker_seen == 78u && p.owner_seen == 39u);
    mach->mad2.rtc_mono += 17u;
    p.expected[p.issued++] = mach->mad2.rtc_mono;
    dsp_domain_tick(dom);
    /* Clearing joins and services the unpublished tail before returning. */
    CHECK(dsp_domain_set_after_tick_service(mach, NULL, NULL));
    CHECK(p.count == p.issued && !p.bad);
    CHECK(p.seen[p.count - 1u] == p.expected[p.count - 1u]);
    unsigned done = p.count;
    mach->mad2.rtc_mono += 19u;
    dsp_domain_tick(dom);
    CHECK(dsp_domain_sync(mach) == 0);
    CHECK(p.count == done);
    puts("after-tick services: phase, captured time, frontier, transfer, clear PASS");
}

#include "test_dsp_sync_observer.h"

/* Hold the last tick until the issuer returns from its publish-only call.
 * The test alarm catches an accidental join before the release. */
static void hold_last_tick(void *opaque, Dct3Machine *mach,
                           uint64_t rtc, uint64_t steps)
{
    (void)mach; (void)rtc;
    if (steps == 33u)
        while (!__atomic_load_n((int *)opaque, __ATOMIC_ACQUIRE)) sched_yield();
}

typedef struct RingPollProbe {
    int entered, release, callbacks_preserved;
} RingPollProbe;

static void hold_during_ring_poll(void *opaque, Dct3Machine *mach,
                                  uint64_t rtc, uint64_t steps)
{
    RingPollProbe *p = opaque;
    Dsp54BridgeCtx *bridge = mach->mad2.dsp_backend;
    (void)rtc; (void)steps;
    if (p->entered) return;
    native_d2m_observer_invalidate_snapshot(mach);
    void *worker_irq = bridge->tick_svc.irq.ctx;
    __atomic_store_n(&p->entered, 1, __ATOMIC_RELEASE);
    while (!__atomic_load_n(&p->release, __ATOMIC_ACQUIRE)) sched_yield();
    p->callbacks_preserved = worker_irq && worker_irq != &mach->mad2 &&
                             bridge->tick_svc.irq.ctx == worker_irq;
}

static void test_parallel_native_ring_poll(Dct3Machine *mach, DspDomain *dom)
{
    RingPollProbe probe = {0};
    mach->native_d2m.poll_enabled = 1;
    CHECK(dsp_domain_set_after_tick_service(mach, hold_during_ring_poll, &probe));
    mach->mad2.rtc_mono += 3u;
    dsp_domain_tick(dom);
    dsp_domain_publish_issued(mach);
    while (!__atomic_load_n(&probe.entered, __ATOMIC_ACQUIRE)) sched_yield();
    /* The normal scheduler step runs with the observer subscribed while
     * the prior DSP grant still owns its clock and interrupt callbacks. */
    mad2_timers_tick(&mach->mad2, machine_active_dsp(mach), mach->mad2.rtc_last_cyc + 3u);
    __atomic_store_n(&probe.release, 1, __ATOMIC_RELEASE);
    CHECK(dsp_domain_set_after_tick_service(mach, NULL, NULL));
    CHECK(probe.callbacks_preserved);
}

static void test_worker_tick_services(void)
{
    Dct3Machine mach;
    DspDomain dom;
    Dsp54BridgeCtx *bridge;
    TickServiceEdgeProbe probe = {0};
    uint8_t *original, *replacement;
    uint64_t before;
    alarm(10);
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_EXEC", "threaded", 1);
    setenv("DSP54_THREAD_SCHED", "parallel", 1);
    setenv("DSP54_THREAD_WINDOW", "8192", 1);
    unsetenv("DSP54_INITLOG");
    unsetenv("DSP54_WINDOW_PROBE");
    unsetenv("DSP54_PORT1WADDR");
    unsetenv("DSP54_PORT2WADDR");
    machine_init(&mach, &model_3310);
    original = calloc(0x100000u, 1);
    replacement = calloc(0x200000u, 1);
    CHECK(original && replacement);
    if (!original || !replacement) return;
    mach.mad2.mem = original;
    mach.mad2.mem_mask = 0xFFFFFu;
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    bridge = mach.mad2.dsp_backend;
    CHECK(bridge && bridge->dsp);
    if (!bridge || !bridge->dsp) return;
    dsp_domain_init(&dom, &mach, bridge);
    int release_last_tick = 0;
    CHECK(dsp_domain_set_after_tick_service(&mach, hold_last_tick, &release_last_tick));
    for (unsigned n = 0; n < 33u; ++n) {
        mach.mad2.rtc_mono += 3u + n % 5u;
        dsp_domain_tick(&dom);
    }
    /* The 33rd tick is a partial batch. Publish without another MCU tick or
     * join and give the worker a bounded chance to retire exactly that tick. */
    CHECK(dsp_domain_frontier(&mach) < 33u);
    dsp_domain_publish_issued(&mach);
    __atomic_store_n(&release_last_tick, 1, __ATOMIC_RELEASE);
    for (unsigned n = 0; n < 1000u && dsp_domain_frontier(&mach) < 33u; ++n)
        usleep(1000);
    CHECK(dsp_domain_frontier(&mach) == 33u);
    CHECK(dsp_domain_causal_horizon(&mach) == mach.mad2.rtc_mono);
    CHECK(dsp_domain_sync(&mach) == 0);
    check_worker_tick_services(&mach, mach.mad2.rtc_mono);
    CHECK(dsp_domain_set_after_tick_service(&mach, NULL, NULL));
    /* A real owner-side device dispatch projects main IRQ callbacks. */
    (void)mad2_read(&mach, 0u, mach.mad2.fw.dsp_mbox0, 2, 0u);
    CHECK(bridge->tick_svc.irq.ctx == &mach.mad2);
    /* Rebind after that completed crossing, keeping the same backend. */
    mach.mad2.mem = replacement;
    mach.mad2.mem_mask = 0x1FFFFFu;
    for (unsigned n = 0; n < 35u; ++n) {
        mach.mad2.rtc_mono += 7u + n % 3u;
        dsp_domain_tick(&dom);
    }
    CHECK(dsp_domain_sync(&mach) == 0);
    check_worker_tick_services(&mach, mach.mad2.rtc_mono);
    CHECK(mach.mad2.dsp_steps == 68u);
    CHECK(dsp_domain_causal_horizon(&mach) == mach.mad2.rtc_mono);
    /* Repeat the main projection; the following worker tick must restore
     * queued IRQ ownership even if its binding/template did not change. */
    (void)mad2_read(&mach, 0u, mach.mad2.fw.dsp_mbox0, 2, 0u);
    CHECK(bridge->tick_svc.irq.ctx == &mach.mad2);
    mach.mad2.rtc_mono += 11u;
    dsp_domain_tick(&dom);
    CHECK(dsp_domain_sync(&mach) == 0);
    check_worker_tick_services(&mach, mach.mad2.rtc_mono);
    before = mach.mad2.dsp_steps;
    mach.mad2.fiq_pending = 0u;
    dsp_domain_set_service(&mach, tick_service_edge, &probe);
    mach.mad2.rtc_mono += 17u;
    dsp_domain_tick(&dom);
    CHECK(dsp_domain_sync(&mach) == 0);
    CHECK(probe.count == 1u && !probe.bad);
    CHECK(probe.rtc == mach.mad2.rtc_mono && probe.steps == before);
    CHECK(mach.mad2.fiq_pending == 2u);
    check_worker_tick_services(&mach, mach.mad2.rtc_mono);
    dsp_domain_set_service(&mach, NULL, NULL);
    /* Leave an unpublished grant for the ownership-transfer join. */
    mach.mad2.rtc_mono += 13u;
    dsp_domain_tick(&dom);
    CHECK(dsp_domain_request_threaded(&mach, 0));
    mach.mad2.rtc_mono += 19u;
    dsp_domain_tick(&dom);
    CHECK(!dsp_domain_threaded(&mach));
    CHECK(bridge->tick_svc.irq.ctx == &mach.mad2);
    mach.mad2.mem = original;
    mach.mad2.mem_mask = 0xFFFFFu;
    CHECK(dsp_domain_request_threaded(&mach, 1));
    mach.mad2.rtc_mono += 23u;
    dsp_domain_tick(&dom);
    CHECK(dsp_domain_sync(&mach) == 0);
    CHECK(dsp_domain_threaded(&mach));
    check_worker_tick_services(&mach, mach.mad2.rtc_mono);
    test_after_tick_services(&mach, &dom);
    test_sync_observer(&mach, &dom);
    test_parallel_native_ring_poll(&mach, &dom);
    dsp_domain_detach(&mach);
    free(original);
    free(replacement);
    alarm(0);
}
