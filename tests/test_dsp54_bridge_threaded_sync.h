/* Included by the bridge contracts: focused cross-domain ownership checks. */
#include <pthread.h>

static void count_mdi_fiq(void *opaque, unsigned line)
{
    if (line == 0u) ++*(unsigned *)opaque;
}

/* An empty receive ring belongs to the DSP. Even several seconds of
 * scheduler time cannot produce an MDI record while reset is asserted. */
static void test_native_mdi_ownership(void)
{
    Dct3Machine mach;
    unsigned fiq0 = 0;
    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_3310);
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    Dsp54BridgeCtx *bridge = mach.mad2.dsp_backend;
    CHECK(bridge && bridge->dsp);
    if (!bridge || !bridge->dsp) return;
    CHECK(mach.mad2.dsp_hle_quiet && !bridge->dsp_run);

    const uint32_t q = mach.mad2.fw.mdircv_q;
    const uint32_t head = mach.mad2.fw.mdircv_head;
    const uint32_t tail = mach.mad2.fw.mdircv_tail;
    dsp54_hpi_write(bridge->dsp, head, 0x80u);
    dsp54_hpi_write(bridge->dsp, tail, 0x80u);
    dsp54_hpi_write(bridge->dsp, q, 0xa55au);
    for (unsigned sec = 2; sec <= 8; sec += 2) {
        DspTickServices svc = machine_dsp_tick_services_captured(
            &mach, sec * 13000000u, sec * 4000000u);
        svc.irq.ctx = &fiq0;
        svc.irq.raise_fiq = count_mdi_fiq;
        dsp54_install_tick_services(bridge, &svc);
        c54x_tick(bridge, &svc);
    }
    CHECK(!bridge->dsp_run && fiq0 == 0u);
    CHECK(dsp54_hpi_read(bridge->dsp, head) == 0x80u);
    CHECK(dsp54_hpi_read(bridge->dsp, tail) == 0x80u);
    CHECK(dsp54_hpi_read(bridge->dsp, q) == 0xa55au);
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
 * 13 divider change, 14/15/16 half/high/low destination writes,
 * 17 destination->ACK, 18 divider write with only IRQ blocked,
 * 19 neutral FIQ command while both fabrics are blocked,
 * 20 queued FIQ at the measured master-enable boundary. */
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
    ModelProfile fit;
    const ModelProfile *model = &model_3310;
    if (mode == 20) {
        const Dct3BoardRequest board = { .id = "8210-r6-intel" };
        const char *error = dct3_board_resolve(model_by_name("8210"), &board, &fit);
        CHECK(!error);
        if (error) return;
        model = &fit;
    }
    machine_init(&mach, model);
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
    mad2_write(&mach, 0u, MMIO_BASE + IO_T0_DEST, 2, 0xABCDu);
    if (mode == 20)
        for (unsigned i = 0; i < 4; ++i)
            mach.mad2.mem[DCT3_BUSC + i] = (uint8_t)(fit.board.product->busc >> (24 - 8*i));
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
            mad2_write(&mach, 0u, MMIO_BASE + IO_T0_DIV, 1, 3u);
            CHECK(mach.mad2.t0.next_divider == 3u);
            CHECK(ctsi_t0_countdown(&mach.mad2.t0, mach.mad2.rtc_mono) == 31u);
            CHECK(ctsi_t0_value(&mach.mad2.t0, mach.mad2.rtc_mono) == 0u);
        } else if (mode >= 14 && mode <= 17) {
            unsigned low = mode == 16;
            mad2_write(&mach, 0u, MMIO_BASE + IO_T0_DEST + low,
                        mode == 14 ? 2 : 1,
                        mode == 14 ? 0x1234u : low ? 0x78u : 0x56u);
            CHECK(mach.mad2.t0.dest ==
                  (mode == 14 ? 0x1234u : low ? 0xAB78u : 0x56CDu));
        } else
            (void)mad2_read(&mach, 0u, MMIO_BASE + IO_T0_VAL, 2, 0u);
        CHECK(!__atomic_load_n(&probe.release, __ATOMIC_ACQUIRE));
        CHECK(dsp_domain_frontier(&mach) == primed);
        CHECK(mach.mad2.fiq_pending == 0u);
        __atomic_store_n(&probe.local_returned, 1u, __ATOMIC_RELEASE);
        mad2_write(&mach, 0u, MMIO_BASE +
                    (ack ? IO_FIQ_ACT : IO_INT_CTRL), 1,
                    ack ? 0x02u : 0x05u);
    } else if (mode == 20) {
        mad2_write(&mach, 0u, MMIO_BASE + IO_INT_CTRL, 1, 0x49u);
        CHECK(mach.mad2.int_ctrl == 0x49u && mach.mad2.fiq_enable_steps == 2);
    } else if (mode == 19) {
        mad2_write(&mach, 0u, MMIO_BASE + IO_INT_CTRL, 1, 0x48u);
        CHECK(mach.mad2.int_ctrl == 0x4au);
        CHECK(mad2_fiq_poll(&mach.mad2) == -1);
        mad2_write(&mach, 0u, MMIO_BASE + IO_INT_CTRL, 1, 0x49u);
        CHECK(mad2_fiq_poll(&mach.mad2) == 1);
    } else if (mode == 18) {
        mad2_write(&mach, 0u, MMIO_BASE + IO_T0_DIV, 1, 3u);
        CHECK(mach.mad2.t0.next_divider == 3u);
    } else if (mode == 10 || mode == 11) {
        unsigned control = mode == 10 ? 0x09u : 0x0Au;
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
    if (mode == 20) {
        int fiq, irq;
        /* The join has already made the queued source visible. Neither
         * polling nor repeating a timestamp can advance the gate. */
        for (unsigned i = 0; i < 3; ++i) {
            mad2_timers_tick(&mach.mad2, NULL, i == 2 ? 6 : 4);
            dsp_domain_preempt_poll(&mach, 1, 0, &fiq, &irq);
            CHECK(fiq == (i == 2 ? 1 : -1));
            CHECK(mach.mad2.fiq_pending & 2u);
        }
    }
    dsp_domain_detach(&mach);
    free(mach.mad2.mem);
}

static void test_parallel_local_windows(void)
{
    for (int mode = 0; mode < 21; ++mode) {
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
    if (steps != p->base_steps + p->calls || rtc != 3u * (steps + 1u) ||
        dsp_domain_grant_mcu_step(mach) != steps + (p->calls < 143u ? 700u : 200u))
        p->bad = 1u;
    ++p->calls;
    /* Force backpressure without changing captured emulated time. */
    usleep(75);
    if (p->calls == 257u) {
        Dsp54BridgeCtx *bridge = mach->mad2.dsp_backend;
        /* The codec can complete a frame before the grant that delivers it.
         * Preserve both sample cycles when the queue is drained. */
        if (!dsp_domain_publish_codec_frame(mach, rtc - 2u, 8000u, 5678) ||
            dsp_domain_publish_codec_pcm(mach, rtc, 8000u, 1234) != 1)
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
    if (rate != 8000u ||
        (p->pcm_count == 1u ? (cycle != 772u || sample != 5678)
                            : (cycle != 774u || sample != 1234)))
        p->pcm_bad = 1u;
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
        /* Rebase after the join. Neither clock starts at zero. */
        mach.mad2.mcu_steps = issued - 1u + (n <= 143u ? 700u : 200u);
        dsp_domain_tick(&dom);
        CHECK(dsp_domain_issued_step(&mach) == issued);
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
    CHECK(probe.pcm_count == 2u && probe.pcm_cycle == 774u);
    CHECK(mach.mad2.fiq_pending == 2u);
    CHECK(dsp_domain_sync(&mach) == 0);
    CHECK(probe.pcm_count == 2u && probe.calls == 257u);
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
