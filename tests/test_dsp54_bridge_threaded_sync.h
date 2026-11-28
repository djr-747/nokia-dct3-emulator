/* Included by the bridge contracts: focused cross-domain ownership checks. */
#include "dsp54_cosim_idle_hb.h"
#include <pthread.h>

static void heartbeat_test_fiq(void *opaque, unsigned line)
{
    unsigned *counts = opaque;
    ++counts[0];
    counts[1] = line;
}

static void test_heartbeat_interrupt_service(void)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *bridge;
    DspTickServices svc;
    unsigned counts[2] = {0u, 99u};
    uint16_t head, tail;
    const uint64_t period = 25000000u;
    const ModelProfile *original_model;
    ModelProfile other_model = model_3310;

    setenv("DSP54_COSIM", "1", 1);
    setenv("DSPKA_CYC", "25000000", 1);
    machine_init(&mach, &model_3310);
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    bridge = mach.mad2.dsp_backend;
    CHECK(bridge && bridge->dsp);
    if (!bridge || !bridge->dsp) return;
    mach.mad2.dsp_selftest_off = 1;
    mach.mad2.fiq_pending = 0x80u;
    svc = machine_dsp_tick_services_captured(&mach, 1000u,
                                             DSP54_IDLE_HB_START_STEPS);
    svc.irq.ctx = counts;
    svc.irq.raise_fiq = heartbeat_test_fiq;
    dsp54_install_tick_services(bridge, &svc);
    head = tail = DSP54_IDLE_HB_RING_FIRST;
    dsp54_hpi_write(bridge->dsp, mach.mad2.fw.mdircv_head, head);
    dsp54_hpi_write(bridge->dsp, mach.mad2.fw.mdircv_tail, tail);
    bridge->drv.hb_next_cyc = 0u;

    c54x_hub_mdi_idle_heartbeat(bridge);
    CHECK(bridge->drv.hb_next_cyc == 0u && counts[0] == 0u);
    svc.clock.dsp_steps++;
    dsp54_install_tick_services(bridge, &svc);
    mach.mad2.dsp_selftest_off = 0;
    c54x_hub_mdi_idle_heartbeat(bridge);
    CHECK(bridge->drv.hb_next_cyc == 0u && counts[0] == 0u);
    mach.mad2.dsp_selftest_off = 1;
    original_model = mach.mad2.model;
    other_model.name = "unsupported-heartbeat-profile";
    mach.mad2.model = &other_model;
    c54x_hub_mdi_idle_heartbeat(bridge);
    CHECK(bridge->drv.hb_next_cyc == 0u && counts[0] == 0u);
    mach.mad2.model = original_model;
    c54x_hub_mdi_idle_heartbeat(bridge);
    CHECK(bridge->drv.hb_next_cyc == 1000u + period && counts[0] == 0u);

    svc.clock.rtc_mono = 1000u + period - 1u;
    dsp54_install_tick_services(bridge, &svc);
    c54x_hub_mdi_idle_heartbeat(bridge);
    CHECK(bridge->drv.hb_next_cyc == 1000u + period && counts[0] == 0u);
    /* Due with insufficient room: retain the overdue deadline so every
     * subsequent tick retries; no cursor or interrupt may be published. */
    svc.clock.rtc_mono++;
    dsp54_install_tick_services(bridge, &svc);
    dsp54_hpi_write(bridge->dsp, mach.mad2.fw.mdircv_head,
                    dsp54_idle_hb_next_tail(tail));
    c54x_hub_mdi_idle_heartbeat(bridge);
    CHECK(bridge->drv.hb_next_cyc == 1000u + period && counts[0] == 0u);
    CHECK(dsp54_hpi_read(bridge->dsp, mach.mad2.fw.mdircv_tail) == tail);

    dsp54_hpi_write(bridge->dsp, mach.mad2.fw.mdircv_head, head);
    svc.clock.rtc_mono++;
    dsp54_install_tick_services(bridge, &svc);
    c54x_hub_mdi_idle_heartbeat(bridge);
    CHECK(counts[0] == 1u && counts[1] == 0u);
    CHECK(mach.mad2.fiq_pending == 0x80u);
    CHECK(bridge->drv.hb_pulses == 1u);
    CHECK(bridge->drv.hb_next_cyc == svc.clock.rtc_mono + period);
    CHECK(dsp54_hpi_read(bridge->dsp, mach.mad2.fw.mdircv_q) ==
          DSP54_IDLE_HB_WORD);
    for (unsigned i = 0; i < DSP54_IDLE_HB_WORDS; ++i)
        tail = dsp54_idle_hb_next_tail(tail);
    CHECK(dsp54_hpi_read(bridge->dsp, mach.mad2.fw.mdircv_tail) == tail);
    c54x_hub_mdi_idle_heartbeat(bridge);
    CHECK(counts[0] == 1u);   /* No duplicate before the next deadline. */
    /* An invalid due ring also retains its deadline, including a retry
     * at the same captured timestamp after pointers become valid. */
    svc.clock.rtc_mono = bridge->drv.hb_next_cyc;
    dsp54_install_tick_services(bridge, &svc);
    dsp54_hpi_write(bridge->dsp, mach.mad2.fw.mdircv_head, 0u);
    dsp54_hpi_write(bridge->dsp, mach.mad2.fw.mdircv_tail, 0u);
    c54x_hub_mdi_idle_heartbeat(bridge);
    CHECK(counts[0] == 1u && bridge->drv.hb_next_cyc == svc.clock.rtc_mono);
    dsp54_hpi_write(bridge->dsp, mach.mad2.fw.mdircv_head, head);
    dsp54_hpi_write(bridge->dsp, mach.mad2.fw.mdircv_tail, head);
    c54x_hub_mdi_idle_heartbeat(bridge);
    CHECK(counts[0] == 2u && bridge->drv.hb_pulses == 2u);
    CHECK(bridge->drv.hb_next_cyc == svc.clock.rtc_mono + period);
    CHECK(mach.mad2.fiq_pending == 0x80u);
}

typedef struct LocalSyncProbe {
    unsigned block, entered, release, local_returned, timed_out;
} LocalSyncProbe;

static void local_sync_service(void *opaque, Dct3Machine *mach,
                                uint64_t rtc, uint64_t steps)
{
    LocalSyncProbe *p = opaque;
    Dsp54BridgeCtx *bridge = mach->mad2.dsp_backend;
    (void)rtc;
    (void)steps;
    if (!__atomic_exchange_n(&p->block, 0u, __ATOMIC_ACQ_REL)) return;
    __atomic_store_n(&p->entered, 1u, __ATOMIC_RELEASE);
    while (!__atomic_load_n(&p->release, __ATOMIC_ACQUIRE)) usleep(100);
    /* The previous completed tick installed the worker's queued IRQ
     * service. Its callback stamps this executing tick, not owner time. */
    bridge->tick_svc.irq.raise_fiq(bridge->tick_svc.irq.ctx, 1u);
}

static void *local_sync_release(void *opaque)
{
    LocalSyncProbe *p = opaque;
    unsigned n;
    /* A wrong local join must fail rather than hang the test forever.
     * Correct local accesses return while the worker is still held. */
    for (n = 0; n < 2000u; ++n) {
        if (__atomic_load_n(&p->local_returned, __ATOMIC_ACQUIRE)) break;
        usleep(1000);
    }
    if (n == 2000u) __atomic_store_n(&p->timed_out, 1u, __ATOMIC_RELEASE);
    usleep(20000);
    __atomic_store_n(&p->release, 1u, __ATOMIC_RELEASE);
    return NULL;
}

/* 0 timer->unmask, 1 LCD->unmask, 2 timer->ACK; 3 pending read,
 * 4 HPI read, 5 only IRQ blocked, 6 master-gate policy disabled;
 * 7 blocked control read, 8/9 redundant disable writes, 10 partial unmask,
 * 11 first disable from enabled, 12 blocked latch read with unrelated bits;
 * 13 divider change, 14/15/16 half/low/high destination writes,
 * 17 destination->ACK, 18 divider write with only IRQ blocked. */
static void test_parallel_local_window(int mode)
{
    Dct3Machine mach;
    DspDomain dom;
    LocalSyncProbe probe = {0};
    pthread_t releaser;
    uint64_t primed;
    unsigned n;
    int local = mode <= 2 || (mode >= 7 && mode <= 9) ||
                (mode >= 12 && mode <= 17);
    int ack = mode == 2 || mode == 17;

    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_EXEC", "threaded", 1);
    setenv("DSP54_THREAD_SCHED", "parallel", 1);
    setenv("DSP54_THREAD_WINDOW", "8192", 1);
    unsetenv("DSP54_INITLOG");
    unsetenv("DSP54_WINDOW_PROBE");
    machine_init(&mach, &model_3310);
    mach.mad2.mem = calloc(0x100000u, 1);
    mach.mad2.mem_mask = 0xFFFFFu;
    CHECK(mach.mad2.mem != NULL);
    if (!mach.mad2.mem) return;
    dsp_domain_init(&dom, &mach, mach.mad2.dsp_backend);
    mach.mad2.rtc_mono = 3u;
    dsp_domain_tick(&dom);
    CHECK(dsp_domain_sync(&mach) == 0);
    CHECK(dsp_domain_causal_horizon(&mach) == 3u);
    primed = dsp_domain_frontier(&mach);
    mach.mad2.intctrl_gate = mode != 6;
    mach.mad2.int_ctrl = mode == 12 ? 0x2Au : mode == 11 ? 0u :
                         mode == 5 || mode == 18 ? 0x08u : 0x0Au;
    mach.mad2.t0_counter = 0x3210u;
    mach.mad2.t0_dest = 0xABCDu;
    mach.mad2.fiq_mask = mach.mad2.fiq_pending = 0u;
    probe.block = 1u;
    probe.local_returned = !local;
    dsp_domain_set_service(&mach, local_sync_service, &probe);
    /* One full publication batch plus an unpublished grant: a joining
     * boundary must flush, complete, and admit the whole dependency. */
    for (n = 0; n < 33u; ++n) {
        mach.mad2.rtc_mono += 3u;
        dsp_domain_tick(&dom);
    }
    for (n = 0; n < 2000u; ++n) {
        if (__atomic_load_n(&probe.entered, __ATOMIC_ACQUIRE)) break;
        usleep(1000);
    }
    CHECK(__atomic_load_n(&probe.entered, __ATOMIC_ACQUIRE));
    int created = pthread_create(&releaser, NULL, local_sync_release, &probe);
    CHECK(created == 0);
    if (created != 0) {
        __atomic_store_n(&probe.release, 1u, __ATOMIC_RELEASE);
        (void)dsp_domain_sync(&mach);
        dsp_domain_detach(&mach);
        free(mach.mad2.mem);
        return;
    }
    if (local) {
        if (mode == 1)
            mad2_write(&mach, 0u, MMIO_BASE + mach.mad2.model->lcd.io_data,
                        1, 0u);
        else if (mode == 7 || mode == 12) {
            uint32_t control = mad2_read(&mach, 0u, MMIO_BASE + IO_INT_CTRL,
                                         1, 0u);
            CHECK(control == (mode == 12 ? 0x2Au : 0x0Au));
        } else if (mode == 8 || mode == 9) {
            unsigned control = mode == 8 ? 0x0Au : 0x2Au;
            mad2_write(&mach, 0u, MMIO_BASE + IO_INT_CTRL, 1, control);
            CHECK(mach.mad2.int_ctrl == control);
        } else if (mode == 13) {
            uint16_t raw = (uint16_t)((mach.mad2.rtc_mono * DCT3_T0_HZ) /
                                      (DCT3_ARM_HZ * 4u));
            mad2_write(&mach, 0u, MMIO_BASE + IO_T0_DIV, 1, 3u);
            CHECK(mach.mad2.t0_div == 3u);
            CHECK(mach.mad2.t0_counter == 0x3210u);
            CHECK(mach.mad2.t0_offset == (uint16_t)(0x3210u - raw));
        } else if (mode >= 14 && mode <= 17) {
            unsigned high = mode == 16;
            mad2_write(&mach, 0u, MMIO_BASE + IO_T0_DEST + high,
                        mode == 14 ? 2 : 1,
                        mode == 14 ? 0x1234u : high ? 0x78u : 0x56u);
            CHECK(mach.mad2.t0_dest ==
                  (mode == 14 ? 0x1234u : high ? 0x78CDu : 0xAB56u));
        } else
            (void)mad2_read(&mach, 0u, MMIO_BASE + IO_T0_VAL, 2, 0u);
        CHECK(!__atomic_load_n(&probe.release, __ATOMIC_ACQUIRE));
        CHECK(dsp_domain_frontier(&mach) == primed);
        CHECK(mach.mad2.fiq_pending == 0u);
        __atomic_store_n(&probe.local_returned, 1u, __ATOMIC_RELEASE);
        mad2_write(&mach, 0u, MMIO_BASE +
                    (ack ? IO_FIQ_ACT : IO_INT_CTRL), 1,
                    ack ? 0x02u : 0u);
    } else if (mode == 18) {
        mad2_write(&mach, 0u, MMIO_BASE + IO_T0_DIV, 1, 3u);
        CHECK(mach.mad2.t0_div == 3u);
    } else if (mode == 10 || mode == 11) {
        unsigned control = mode == 10 ? 0x08u : 0x0Au;
        mad2_write(&mach, 0u, MMIO_BASE + IO_INT_CTRL, 1, control);
        CHECK(mach.mad2.int_ctrl == control);
    } else {
        uint32_t addr = mode == 3 ? MMIO_BASE + IO_FIQ_ACT :
                        mode == 4 ? mach.mad2.fw.dsp_mbox0 :
                                    MMIO_BASE + IO_T0_VAL;
        (void)mad2_read(&mach, 0u, addr, 2, 0u);
    }
    CHECK(dsp_domain_frontier(&mach) == primed + 33u);
    CHECK(dsp_domain_causal_horizon(&mach) == mach.mad2.rtc_mono);
    CHECK(ack ? !(mach.mad2.fiq_pending & 2u) :
                     !!(mach.mad2.fiq_pending & 2u));
    CHECK(pthread_join(releaser, NULL) == 0);
    CHECK(!__atomic_load_n(&probe.timed_out, __ATOMIC_ACQUIRE));
    CHECK(dsp_domain_sync(&mach) == 0);
    CHECK(ack ? !(mach.mad2.fiq_pending & 2u) :
                     !!(mach.mad2.fiq_pending & 2u));
    if ((local && !ack) || mode == 10)
        CHECK(mad2_fiq_poll(&mach.mad2) == 1);
    dsp_domain_detach(&mach);
    free(mach.mad2.mem);
}

static void test_parallel_local_windows(void)
{
    for (int mode = 0; mode < 19; ++mode) {
        pid_t pid = fork();
        int status = 0;
        CHECK(pid >= 0);
        if (pid == 0) {
            char arg[16];
            snprintf(arg, sizeof arg, "%d", mode);
            execl("/proc/self/exe", "dct3_test_dsp54_bridge_contracts",
                  "--local-sync-child", arg, (char *)NULL);
            _exit(127);
        }
        if (pid > 0) {
            CHECK(waitpid(pid, &status, 0) == pid);
            CHECK(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS);
        }
    }
}

/* Publication and lag-window liveness with real domain stamps. */
typedef struct PublicationProbe {
    uint64_t base_steps, calls, pcm_cycle;
    unsigned bad, pcm_bad, pcm_count;
} PublicationProbe;

static void publication_service(void *opaque, Dct3Machine *mach,
                                 uint64_t rtc, uint64_t steps)
{
    PublicationProbe *p = opaque;
    if (steps != p->base_steps + p->calls || rtc != 3u * (steps + 1u))
        p->bad = 1u;
    ++p->calls;
    /* Force backpressure without changing captured emulated time. */
    usleep(75);
    if (p->calls == 257u) {
        Dsp54BridgeCtx *bridge = mach->mad2.dsp_backend;
        if (!dsp_domain_publish_codec_pcm(mach, rtc, 8000u, 1234))
            p->bad = 1u;
        bridge->tick_svc.irq.raise_fiq(bridge->tick_svc.irq.ctx, 1u);
    }
}

static void publication_pcm(void *opaque, Dct3Machine *mach,
                             uint64_t cycle, uint32_t rate, int16_t sample)
{
    PublicationProbe *p = opaque;
    (void)mach;
    ++p->pcm_count;
    p->pcm_cycle = cycle;
    if (rate != 8000u || sample != 1234) p->pcm_bad = 1u;
}

static void test_publication_window(unsigned window)
{
    Dct3Machine mach;
    DspDomain dom;
    PublicationProbe probe = {0};
    char value[16];
    alarm(10);
    snprintf(value, sizeof value, "%u", window);
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_EXEC", "threaded", 1);
    setenv("DSP54_THREAD_SCHED", "parallel", 1);
    setenv("DSP54_THREAD_WINDOW", value, 1);
    unsetenv("DSP54_INITLOG");
    unsetenv("DSP54_WINDOW_PROBE");
    machine_init(&mach, &model_3310);
    mach.mad2.mem = calloc(0x100000u, 1);
    mach.mad2.mem_mask = 0xFFFFFu;
    CHECK(mach.mad2.mem != NULL);
    if (!mach.mad2.mem) return;
    dsp_domain_init(&dom, &mach, mach.mad2.dsp_backend);
    mach.mad2.rtc_mono = 3u;
    dsp_domain_tick(&dom);
    CHECK(dsp_domain_sync(&mach) == 0);
    probe.base_steps = dsp_domain_frontier(&mach);
    CHECK(probe.base_steps == 1u);
    dsp_domain_set_service(&mach, publication_service, &probe);
    dsp_domain_set_codec_pcm_consumer(&mach, publication_pcm, &probe);
    mach.mad2.fiq_pending = 0u;
    for (unsigned n = 1; n <= 257u; ++n) {
        uint64_t issued = probe.base_steps + n;
        mach.mad2.rtc_mono = 3u * issued;
        dsp_domain_tick(&dom);
        CHECK(dsp_domain_frontier(&mach) >=
              (issued > window ? issued - window : 0u));
        /* An unaligned full join must flush the partial batch and
         * subsequent relative batches must still make progress. */
        if (n == 143u) CHECK(dsp_domain_sync(&mach) == 0);
    }
    CHECK(dsp_domain_sync(&mach) == 0);
    CHECK(dsp_domain_frontier(&mach) == probe.base_steps + 257u);
    CHECK(dsp_domain_causal_horizon(&mach) == mach.mad2.rtc_mono);
    CHECK(probe.calls == 257u && !probe.bad && !probe.pcm_bad);
    CHECK(probe.pcm_count == 1u && probe.pcm_cycle == 774u);
    CHECK(mach.mad2.fiq_pending == 2u);
    CHECK(dsp_domain_sync(&mach) == 0);
    CHECK(probe.pcm_count == 1u && probe.calls == 257u);
    dsp_domain_detach(&mach);
    free(mach.mad2.mem);
    alarm(0);
}

static void test_publication_windows(void)
{
    const unsigned windows[] = {0u, 1u, 15u, 30u, 31u, 32u, 64u, 8192u};
    for (unsigned n = 0; n < sizeof windows / sizeof windows[0]; ++n) {
        pid_t pid = fork();
        int status = 0;
        CHECK(pid >= 0);
        if (pid == 0) {
            char arg[16];
            snprintf(arg, sizeof arg, "%u", windows[n]);
            execl("/proc/self/exe", "dct3_test_dsp54_bridge_contracts",
                  "--publication-child", arg, (char *)NULL);
            _exit(127);
        }
        if (pid > 0) {
            CHECK(waitpid(pid, &status, 0) == pid);
            CHECK(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS);
        }
    }
}


static void publication_generation_service(void *opaque, Dct3Machine *mach,
                                            uint64_t rtc, uint64_t steps)
{
    LocalSyncProbe *p = opaque;
    (void)mach;
    (void)rtc;
    (void)steps;
    __atomic_store_n(&p->entered, 1u, __ATOMIC_RELEASE);
    while (!__atomic_load_n(&p->release, __ATOMIC_ACQUIRE)) usleep(100);
}

static void *publication_generation_release(void *opaque)
{
    LocalSyncProbe *p = opaque;
    for (unsigned n = 0; n < 2000u; ++n) {
        if (__atomic_load_n(&p->entered, __ATOMIC_ACQUIRE)) break;
        usleep(1000);
    }
    usleep(20000);
    __atomic_store_n(&p->release, 1u, __ATOMIC_RELEASE);
    return NULL;
}

static void test_publication_generation(void)
{
    Dct3Machine mach;
    DspDomain dom;
    LocalSyncProbe probe = {0};
    pthread_t releaser;
    alarm(10);
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_EXEC", "threaded", 1);
    setenv("DSP54_THREAD_SCHED", "parallel", 1);
    setenv("DSP54_THREAD_WINDOW", "0", 1);
    unsetenv("DSP54_INITLOG");
    unsetenv("DSP54_WINDOW_PROBE");
    machine_init(&mach, &model_3310);
    mach.mad2.mem = calloc(0x100000u, 1);
    mach.mad2.mem_mask = 0xFFFFFu;
    CHECK(mach.mad2.mem != NULL);
    if (!mach.mad2.mem) return;
    dsp_domain_init(&dom, &mach, mach.mad2.dsp_backend);
    mach.mad2.rtc_mono = 3u;
    dsp_domain_tick(&dom);       /* Generation1 completed exactly one. */
    CHECK(dsp_domain_frontier(&mach) == 1u);
    CHECK(dsp_domain_request_threaded(&mach, 0));
    mach.mad2.rtc_mono = 6u;
    dsp_domain_tick(&dom);       /* Joined transfer, then one inline tick. */
    CHECK(!dsp_domain_threaded(&mach));
    CHECK(mach.mad2.dsp_steps == 2u);
    dsp_domain_set_service(&mach, publication_generation_service, &probe);
    CHECK(dsp_domain_request_threaded(&mach, 1));
    int created = pthread_create(&releaser, NULL,
                                  publication_generation_release, &probe);
    CHECK(created == 0);
    if (created != 0) __atomic_store_n(&probe.release, 1u, __ATOMIC_RELEASE);
    mach.mad2.rtc_mono = 9u;
    dsp_domain_tick(&dom);
    /* A stale completed1 from generation1 must not satisfy the new
     * generation's first grant: W0 must join the held new callback. */
    CHECK(__atomic_load_n(&probe.release, __ATOMIC_ACQUIRE));
    CHECK(dsp_domain_frontier(&mach) == 3u);
    CHECK(dsp_domain_causal_horizon(&mach) == 9u);
    CHECK(dsp_domain_sync(&mach) == 0);
    if (created == 0) CHECK(pthread_join(releaser, NULL) == 0);
    dsp_domain_detach(&mach);
    free(mach.mad2.mem);
    alarm(0);
}
