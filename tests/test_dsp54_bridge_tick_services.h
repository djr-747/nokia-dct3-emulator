#include <pthread.h>
#include <sched.h>
#include <unistd.h>
#include "dsp/c54x/dsp54_bridge_tx_monitor.h"
#include "gsm/radio/gsm_radio_tx_wave.h"

/* Use the production callback with a complete P39 transaction. Only
 * the selected receiver may begin a transmit block. */
static void check_p39_receiver(Dsp54BridgeCtx *bridge, Dct3Machine *first,
                               Dct3Machine *second, Dct3Machine *selected)
{
    const uint16_t words[12] = {0};
    uint16_t readback[3];
    uint8_t parity[5];
    const uint64_t a = first->cobba_rf.radio.lanes.generation;
    const uint64_t b = second->cobba_rf.radio.lanes.generation;
    CHECK(mad2_dsp_c54x_p39_unit_transaction_with_cb(
        words, 12u, readback, parity, 0, bridge->p39.block_commit_cb,
        bridge->p39.block_commit_opaque));
    CHECK(first->cobba_rf.radio.lanes.generation == a + (selected == first));
    CHECK(second->cobba_rf.radio.lanes.generation == b + (selected == second));
}

/* The DSP may outlive a radio attachment. A missing service is distinct
 * from a present receiver whose power is off. */
static void check_tick_radio_rebind(Dct3Machine *first, Dct3Machine *second)
{
    Dsp54BridgeCtx *bridge = first->mad2.dsp_backend;
    DspTickServices svc = machine_dsp_tick_services(first);
    DspTickServices other = machine_dsp_tick_services(second);
    GsmRadioTxIqObserver observer = {0};
    dsp54_bridge_tx_iq_observer_bind(bridge, &observer);
    for (unsigned n = 1; n <= 4; ++n) {
        DspTickServices tick = svc;
        tick.clock.rtc_mono = n * 48u;
        if (n == 2)
            tick.radio = other.radio;
        if (n == 3)
            tick.radio = (DspRadioPort){0};
        dsp54_install_tick_services(bridge, &tick);
        c54x_tick(bridge, &tick);
        check_p39_receiver(bridge, first, second, n == 2 ? second : n == 3 ? NULL : first);
        CHECK(bridge->rach_service.tx_iq_observer == &observer);
        CHECK(first->cobba_rf.bts.clock.cycle == (n == 4 ? 192u : 48u));
        CHECK(second->cobba_rf.bts.clock.cycle == (n == 1 ? 0u : 96u));
        if (n == 3) {
            CHECK(!bridge->rach_service.bts && !bridge->rach_service.radio);
            /* Tracing an ordinary register read must tolerate the same gap. */
            CHECK(c54x_port_read(bridge, 0x03u) == bridge->port3_latch);
        } else {
            CobbaRfState *expected = n == 2 ? &second->cobba_rf : &first->cobba_rf;
            CHECK(bridge->rach_service.bts == &expected->bts);
            CHECK(bridge->rach_service.radio == &expected->radio);
            CHECK(bridge->rach_service.bts_locked == &expected->bts_locked);
            CHECK(bridge->rach_service.bts_lock_read == &expected->bts_lock_read);
        }
    }
    /* DSP HOLD resets the interface even while the receiver is absent.
     * The transient capture token stays with the detached hardware. */
    DspHostServices bus = machine_dsp_services(first);
    first->cobba_rf.radio.capture_setup_pending = 1;
    bus.radio = (DspRadioPort){0};
    (void)mad2_dsp_c54x.write(bridge, &bus, 0x00020002u, 1, 0u);
    CHECK(first->cobba_rf.radio.capture_setup_pending == 1);
    bus.radio = svc.radio;
    (void)mad2_dsp_c54x.write(bridge, &bus, 0x00020002u, 1, 0u);
    CHECK(first->cobba_rf.radio.capture_setup_pending == 0);
    dsp54_bridge_tx_iq_observer_bind(bridge, NULL);
    Dsp54 *core = bridge->dsp;
    dsp54_hpi_write(core, DSP_HPI_HOST_BASE, 0xa55au);
    bridge->release_count = 1;
    bridge->requests.pending = DSP54_REQUEST_TIMER;
    c54x_port_write(bridge, 2u, 0u);
    CHECK(bridge->accessory.serial.rx_started);
    const Dsp54BridgeBus bound = bridge->trace.policy.bus;
    CHECK(bound.read && bound.write);
    mad2_dsp_c54x_warm_reset(bridge, &other, (Dsp54MachineStamp){0}, 0u);
    check_p39_receiver(bridge, first, second, second);
    CHECK(bridge->dsp == core && bridge->release_count == 1);
    CHECK(bridge->trace.policy.bus.read == bound.read);
    CHECK(bridge->trace.policy.bus.write == bound.write);
    CHECK(bridge->requests.pending == DSP54_REQUEST_TIMER && !bridge->requests.mask);
    /* The PA2 latch survives. Starting RX requires an actual write,
     * even when firmware writes back exactly the retained mask. */
    CHECK(!bridge->accessory.serial.rx_started);
    c54x_port_write(bridge, 2u, bridge->requests.mask);
    CHECK(bridge->accessory.serial.rx_started);
    c54x_port_write(bridge, 2u, DSP54_ACCIF_P1_RX);
    CHECK(bridge->accessory.serial.rx_started);
    CHECK(dsp54_hpi_read(core, DSP_HPI_HOST_BASE) == 0xa55au);
    mad2_dsp_c54x_power_cycle(bridge, &svc, (Dsp54MachineStamp){0});
    CHECK(bridge->dsp == core && bridge->release_count == 0);
    CHECK(!bridge->accessory.serial.rx_started);
    CHECK(bridge->trace.policy.bus.read == bound.read);
    CHECK(bridge->trace.policy.bus.write == bound.write);
    CHECK(bridge->requests.mask_valid && bridge->requests.mask == 0x3fffu);
    CHECK(bridge->requests.pending == (DSP54_REQUEST_BIT10 | DSP54_REQUEST_TIMER | 1u));
    CHECK(dsp54_hpi_read(core, DSP_HPI_HOST_BASE) == 0u);
    check_p39_receiver(bridge, first, second, first);
    machine_dsp_backend_reset(first, mad2_active_dsp(&first->mad2));
    check_p39_receiver(bridge, first, second, first);
}

/* The last machine constructed can differ from the active C54x bridge. */
static void check_active_rf_observation(uint32_t sequence)
{
    CobbaRfContractState sample;
    dsp54_diag_rf_contract_state(&sample);
    CHECK(sample.transport_seq == sequence);
    CHECK(dsp54_diag_rf_transport_last_seq() == (sequence ? sequence : UINT32_MAX));

    CobbaRfOwner detached = {0};
    CobbaRfContractState absent;
    memset(&absent, 0xff, sizeof absent);
    bridge_rf_contract_peek(&detached, &absent);
    CHECK(!absent.frame && !absent.fifo_count && !absent.transport_seq);
}

static void check_snapshot_source(Dsp54BridgeCtx *source, Dsp54BridgeCtx *active,
                                  const void *expected, size_t len)
{
    const DspOps *ops = &mad2_dsp_c54x;
    CHECK(ops->snapshot_size(NULL) == 0);
    CHECK(!ops->snapshot_accepts_size(NULL, 0));
    CHECK(!ops->snapshot_accepts_size(NULL, len));
    CHECK(ops->snapshot_save(NULL, NULL, len) != 0);
    void *copy = calloc(1, len);
    CHECK(copy != NULL);
    if (!copy)
        return;

    /* The dispatcher already supplied the source bridge. Saving it must
     * neither consult the machine's backend slot nor activate that bridge. */
    struct Mad2 *owner = source->owner;
    source->owner = NULL;
    CHECK(ops->snapshot_size(source) == len);
    CHECK(ops->snapshot_accepts_size(source, len));
    CHECK(!ops->snapshot_accepts_size(source, len - 1));
    CHECK(ops->snapshot_save(source, copy, len) == 0);
    CHECK(!memcmp(copy, expected, len));
    CHECK(dsp54_bridge_active_ctx() == active);
    source->owner = owner;
    free(copy);
}

static void test_rf_observer_binding(int allow)
{
    Dct3Machine first, second;
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_EXEC", "inline", 1);
    setenv("DSP54_HOST_OBS", allow ? "1" : "0", 1);
    setenv("DSP54_P29TRACE", "1", 1);
    setenv("DSP54_P29TRACE_PA", "3", 1);
    setenv("DSP54_P29TRACE_MAX", "2", 1);
    setenv("DSP54_PRIVATE_OBS", "0", 1);

    if (machine_init(&first, &model_5110) != DSP54_IMAGE_RESOLVE_OK) {
        CHECK(0 && "first handset");
        return;
    }
    mad2_dsp_c54x_ensure_init(&first.mad2);
    Dsp54BridgeCtx *a = first.mad2.dsp_backend;
    first.cobba_rf.transport_last_seq = 17u;
    check_active_rf_observation(allow ? 17u : 0u);
    size_t len = mad2_dsp_c54x.snapshot_size(a);
    void *image = len ? malloc(len) : NULL;
    CHECK(image != NULL);
    if (image)
        CHECK(mad2_dsp_c54x.snapshot_save(a, image, len) == 0);

    if (machine_init(&second, &model_5110) == DSP54_IMAGE_RESOLVE_OK) {
        Dsp54BridgeCtx *b = second.mad2.dsp_backend;
        second.cobba_rf.transport_last_seq = 23u;
        check_active_rf_observation(allow ? 23u : 0u);
        dsp54_bridge_activate_ctx(a);
        check_active_rf_observation(allow ? 17u : 0u);
        dsp54_bridge_activate_ctx(b);
        check_active_rf_observation(allow ? 23u : 0u);
        if (image) {
            check_snapshot_source(a, b, image, len);
            DspHostServices svc = machine_dsp_services(&first);
            first.cobba_rf.transport_last_seq = 41u;
            CHECK(mad2_dsp_c54x.snapshot_load(a, image, len, &svc) == 0);
            CHECK(dsp54_bridge_active_ctx() == a);
            check_p39_receiver(a, &first, &second, &first);
            check_active_rf_observation(allow ? 41u : 0u);
        }
        check_tick_radio_rebind(&first, &second);
        mad2_dsp_backend_destroy(&second.mad2, mad2_active_dsp(&second.mad2));
        check_active_rf_observation(allow ? first.cobba_rf.transport_last_seq : 0u);
    } else {
        CHECK(0 && "second handset");
    }
    free(image);
    mad2_dsp_backend_destroy(&first.mad2, mad2_active_dsp(&first.mad2));
    check_active_rf_observation(0u);
}

/* Tick-service values must follow joined rebinding and retain worker IRQs. */
static void check_worker_tick_services(Dct3Machine *mach, uint64_t rtc)
{
    Dsp54BridgeCtx *bridge = mach->mad2.dsp_backend;
    DspTickServices live = machine_dsp_tick_services(mach);
    const DspTickServices *got = &bridge->tick_svc;
    CHECK(got->clock.rtc_mono == rtc);
    CHECK(got->clock.dsp_steps == mach->mad2.dsp_steps);
    const DspRadioPort host = machine_dsp_services(mach).radio;
    const DspRadioPort *actual[] = { &got->radio, &host };
    CHECK(cobba_rf_owner_from_radio(&live.radio).state == &mach->cobba_rf);
    for (size_t i = 0; i < sizeof actual / sizeof *actual; ++i) {
        CHECK(dsp_radio_same_binding(actual[i], &live.radio));
        CHECK(actual[i]->rf_synth_model == live.radio.rf_synth_model);
        CHECK(actual[i]->dsp_image_id == live.radio.dsp_image_id);
        CHECK(actual[i]->dsp_image_error == live.radio.dsp_image_error);
        CHECK(actual[i]->dsp_image_protocol == live.radio.dsp_image_protocol);
        CHECK(actual[i]->rf_topology == live.radio.rf_topology);
    }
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
    uint64_t before;
    alarm(10);
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_EXEC", "threaded", 1);
    setenv("DSP54_THREAD_SCHED", "parallel", 1);
    setenv("DSP54_THREAD_WINDOW", "8192", 1);
    machine_init(&mach, &model_3310);
    mach.mad2.mem = calloc(0x100000u, 1);
    CHECK(mach.mad2.mem != NULL);
    if (!mach.mad2.mem) return;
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
    free(mach.mad2.mem);
    alarm(0);
}
