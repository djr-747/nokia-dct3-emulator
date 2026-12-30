/* Hold the real port service while the issuer schedules a batch. With
 * a bound core, neither port may write through to arbitrary MCU RAM. */
typedef struct {
    unsigned entered, release, timed_out;
} MailboxProbe;

static void held_mailbox_service(void *opaque, Dct3Machine *mach,
                                 uint64_t rtc, uint64_t steps)
{
    MailboxProbe *probe = opaque;
    if (__atomic_exchange_n(&probe->entered, 1u, __ATOMIC_ACQ_REL))
        return;
    for (unsigned n = 0; !__atomic_load_n(&probe->release, __ATOMIC_ACQUIRE); ++n) {
        if (n == 2000u) {
            __atomic_store_n(&probe->timed_out, 1u, __ATOMIC_RELEASE);
            return;
        }
        usleep(1000);
    }
    Dsp54BridgeCtx *bridge = mach->mad2.dsp_backend;
    DspTickServices svc = bridge->tick_svc;
    svc.clock = (DspClock){rtc, steps};
    dsp54_install_tick_services(bridge, &svc);
    c54x_port_write(bridge, 1u, 0x0200u);
    c54x_port_write(bridge, 2u, 0xFFFFu);
}

static void mailbox_bind_service(void *opaque, Dct3Machine *mach,
                                 uint64_t rtc, uint64_t steps)
{
    (void)opaque;
    (void)rtc;
    (void)steps;
    mad2_dsp_c54x_ensure_init(&mach->mad2);
}

static void test_mailbox_window(bool cold)
{
    Dct3Machine mach;
    DspDomain dom;
    Dsp54BridgeCtx *bridge;
    MailboxProbe probe = {0};
    const unsigned address = 0x1234u;
    const unsigned ticks = 33u;
    alarm(10);
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_EXEC", "threaded", 1);
    setenv("DSP54_THREAD_SCHED", "parallel", 1);
    setenv("DSP54_THREAD_WINDOW", "8192", 1);
    /* Retired aliases must neither redirect the ports nor force the
     * worker back into exact grants. */
    setenv("DSP54_PORT1ADDR", "0x1234", 1);
    setenv("DSP54_PORT2ADDR", "0x1234", 1);
    setenv("DSP54_PORT1WADDR", "0x1234", 1);
    setenv("DSP54_PORT2WADDR", "0x1234", 1);
    machine_init(&mach, &model_3310);
    mach.mad2.mem = calloc(0x100000u, 1);
    mach.mad2.mem_mask = 0xFFFFFu;
    CHECK(mach.mad2.mem != NULL);
    if (!mach.mad2.mem) return;
    bridge = mach.mad2.dsp_backend;
    CHECK(bridge != NULL);
    if (!bridge) return;
    if (cold) {
        CHECK(bridge->dsp == NULL);
        dsp_domain_set_service(&mach, mailbox_bind_service, NULL);
    } else {
        mad2_dsp_c54x_ensure_init(&mach.mad2);
        CHECK(bridge->dsp != NULL);
        if (!bridge->dsp) return;
    }
    dsp_domain_init(&dom, &mach, bridge);
    mach.mad2.rtc_mono = 3u;
    dsp_domain_tick(&dom);
    if (!cold) CHECK(dsp_domain_sync(&mach) == 0);
    CHECK(dsp_domain_frontier(&mach) == 1u);
    /* Only a broken cold path needs this cleanup join. The correct
     * path must regain overlap from exact completion alone. */
    if (!bridge->dsp) CHECK(dsp_domain_sync(&mach) == 0);
    CHECK(bridge->dsp != NULL);
    dsp_domain_set_service(&mach, held_mailbox_service, &probe);
    for (unsigned n = 0; n < ticks; ++n) {
        mach.mad2.rtc_mono += 3u;
        dsp_domain_tick(&dom);
    }
    for (unsigned n = 0; n < 2000u; ++n) {
        if (__atomic_load_n(&probe.entered, __ATOMIC_ACQUIRE))
            break;
        usleep(1000);
    }
    CHECK(__atomic_load_n(&probe.entered, __ATOMIC_ACQUIRE));
    CHECK(dsp_domain_frontier(&mach) == 1u);
    __atomic_store_n(&probe.release, 1u, __ATOMIC_RELEASE);
    CHECK(dsp_domain_sync(&mach) == 0);
    CHECK(!__atomic_load_n(&probe.timed_out, __ATOMIC_ACQUIRE));
    CHECK(dsp_domain_frontier(&mach) == 1u + ticks);
    CHECK(dsp_domain_causal_horizon(&mach) == mach.mad2.rtc_mono);
    CHECK(!mach.mad2.mem[address] && !mach.mad2.mem[address + 1u]);
    dsp54_bridge_activate_ctx(bridge);
    CHECK(c54x_port_read(bridge, 2u) == dsp54_bridge_pa2_mask(bridge));
    dsp_domain_detach(&mach);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
    free(mach.mad2.mem);
    alarm(0);
}
