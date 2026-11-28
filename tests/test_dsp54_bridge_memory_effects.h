/* Raw MCU-memory port effects require a completed instruction boundary. */
typedef struct RawMemoryProbe {
    unsigned block, entered, release, main_returned, timed_out;
    unsigned parallel;
    uint16_t port, value;
} RawMemoryProbe;

static void raw_memory_service(void *opaque, Dct3Machine *mach,
                                uint64_t rtc, uint64_t steps)
{
    RawMemoryProbe *p = opaque;
    Dsp54BridgeCtx *bridge = mach->mad2.dsp_backend;
    if (!__atomic_exchange_n(&p->block, 0u, __ATOMIC_ACQ_REL)) return;
    __atomic_store_n(&p->entered, 1u, __ATOMIC_RELEASE);
    while (!__atomic_load_n(&p->release, __ATOMIC_ACQUIRE)) usleep(100);
    /* Exercise the real port dispatcher with the executing clock and the
     * primed worker's queued IRQ service; no guest-memory injection. */
    DspTickServices svc = bridge->tick_svc;
    svc.clock = (DspClock){rtc, steps};
    dsp54_install_tick_services(bridge, &svc);
    c54x_port_write(bridge, p->port, p->value);
}

static void *raw_memory_release(void *opaque)
{
    RawMemoryProbe *p = opaque;
    unsigned n;
    for (n = 0; n < 2000u; ++n) {
        unsigned ready = p->parallel
            ? __atomic_load_n(&p->main_returned, __ATOMIC_ACQUIRE)
            : __atomic_load_n(&p->entered, __ATOMIC_ACQUIRE);
        if (ready) break;
        usleep(1000);
    }
    if (n == 2000u) __atomic_store_n(&p->timed_out, 1u, __ATOMIC_RELEASE);
    usleep(20000);
    __atomic_store_n(&p->release, 1u, __ATOMIC_RELEASE);
    return NULL;
}

static void raw_memory_bind_service(void *opaque, Dct3Machine *mach,
                                     uint64_t rtc, uint64_t steps)
{
    (void)opaque;
    (void)rtc;
    (void)steps;
    mad2_dsp_c54x_ensure_init(&mach->mad2);
}

/* 0/1 startup raw PA1/PA2; 2/3 restored initialized PA1/PA2;
 * 4 cleared restored PA1 despite nonzero startup environment;
 * 5 explicit zero raw addresses + nonzero API read address;
 * 6 default native API configuration; 7 restored pre-init raw PA1;
 * 8 cold exact grant creates the core, then regains native overlap. */
static void test_raw_memory_window(unsigned mode)
{
    Dct3Machine mach;
    DspDomain dom;
    Dsp54BridgeCtx *bridge;
    const unsigned address = 0x1234u; /* synthetic test-memory word */
    RawMemoryProbe probe = {0};
    pthread_t releaser;
    int raw = mode <= 3u || mode == 7u;
    unsigned ticks = raw ? 1u : 33u;
    alarm(10);
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_EXEC", "threaded", 1);
    setenv("DSP54_THREAD_SCHED", "parallel", 1);
    setenv("DSP54_THREAD_WINDOW", "8192", 1);
    unsetenv("DSP54_INITLOG");
    unsetenv("DSP54_WINDOW_PROBE");
    unsetenv("DSP54_PORT1WADDR");
    unsetenv("DSP54_PORT2WADDR");
    if (mode == 0u || mode == 4u) setenv("DSP54_PORT1WADDR", "0x1234", 1);
    if (mode == 1u) setenv("DSP54_PORT2WADDR", "0x1234", 1);
    if (mode == 5u) {
        setenv("DSP54_PORT1WADDR", "0", 1);
        setenv("DSP54_PORT2WADDR", "0", 1);
        setenv("DSP54_PORT1ADDR", "0x1234", 1);
    }
    machine_init(&mach, &model_3310);
    mach.mad2.mem = calloc(0x100000u, 1);
    mach.mad2.mem_mask = 0xFFFFFu;
    CHECK(mach.mad2.mem != NULL);
    if (!mach.mad2.mem) return;
    bridge = mach.mad2.dsp_backend;
    CHECK(bridge != NULL);
    if (!bridge) return;
    if (mode == 8u) {
        CHECK(bridge->dsp == NULL);
        dsp_domain_set_service(&mach, raw_memory_bind_service, NULL);
    } else {
        mad2_dsp_c54x_ensure_init(&mach.mad2);
        CHECK(bridge->dsp != NULL);
        if (!bridge->dsp) return;
    }
    dsp_domain_init(&dom, &mach, bridge);
    mach.mad2.rtc_mono = 3u;
    dsp_domain_tick(&dom);
    if (mode != 8u) CHECK(dsp_domain_sync(&mach) == 0);
    CHECK(dsp_domain_frontier(&mach) == 1u);
    /* Only a broken cold path needs this cleanup join. The correct
     * path must regain overlap from exact completion alone. */
    if (!bridge->dsp) CHECK(dsp_domain_sync(&mach) == 0);
    CHECK(bridge->dsp != NULL);
    /* A completed lifecycle boundary precedes these restored values.
     * The next issue must re-admit the actual backend configuration. */
    if (mode == 2u || mode == 7u) bridge->sem.port1_waddr = address;
    if (mode == 3u) bridge->sem.port2_waddr = address;
    if (mode == 4u) bridge->sem.port1_waddr = 0u;
    bridge->sem.port_init = mode != 7u;
    probe.block = 1u;
    probe.parallel = !raw;
    probe.port = mode == 1u || mode == 3u ? 2u : 1u;
    probe.value = probe.port == 2u ? 0xFFFFu : 0x0200u;
    dsp_domain_set_service(&mach, raw_memory_service, &probe);
    int created = pthread_create(&releaser, NULL, raw_memory_release, &probe);
    CHECK(created == 0);
    if (created != 0) __atomic_store_n(&probe.release, 1u, __ATOMIC_RELEASE);
    for (unsigned n = 0; n < ticks; ++n) {
        mach.mad2.rtc_mono += 3u;
        dsp_domain_tick(&dom);
    }
    if (raw) {
        /* A direct MCU backing read bypasses device dispatch entirely.
         * It must already see the completed real DSP port write. */
        CHECK(__atomic_load_n(&probe.release, __ATOMIC_ACQUIRE));
        CHECK(dsp_domain_frontier(&mach) == 2u);
        CHECK(dsp_domain_causal_horizon(&mach) == 6u);
        CHECK(((unsigned)mach.mad2.mem[address] << 8 |
                mach.mad2.mem[address + 1u]) == probe.value);
    } else {
        for (unsigned n = 0; n < 2000u; ++n) {
            if (__atomic_load_n(&probe.entered, __ATOMIC_ACQUIRE)) break;
            usleep(1000);
        }
        CHECK(__atomic_load_n(&probe.entered, __ATOMIC_ACQUIRE));
        CHECK(!__atomic_load_n(&probe.release, __ATOMIC_ACQUIRE));
        CHECK(dsp_domain_frontier(&mach) == 1u);
        CHECK(mach.mad2.mem[address] == 0u &&
              mach.mad2.mem[address + 1u] == 0u);
    }
    __atomic_store_n(&probe.main_returned, 1u, __ATOMIC_RELEASE);
    CHECK(dsp_domain_sync(&mach) == 0);
    if (created == 0) CHECK(pthread_join(releaser, NULL) == 0);
    CHECK(!__atomic_load_n(&probe.timed_out, __ATOMIC_ACQUIRE));
    CHECK(dsp_domain_frontier(&mach) == 1u + ticks);
    CHECK(dsp_domain_causal_horizon(&mach) == mach.mad2.rtc_mono);
    CHECK(((unsigned)mach.mad2.mem[address] << 8 |
            mach.mad2.mem[address + 1u]) == (raw ? probe.value : 0u));
    dsp_domain_detach(&mach);
    free(mach.mad2.mem);
    alarm(0);
}

static void test_raw_memory_windows(void)
{
    for (unsigned mode = 0; mode < 9u; ++mode) {
        pid_t pid = fork();
        int status = 0;
        CHECK(pid >= 0);
        if (pid == 0) {
            char arg[16];
            snprintf(arg, sizeof arg, "%u", mode);
            execl("/proc/self/exe", "dct3_test_dsp54_bridge_contracts",
                  "--raw-memory-child", arg, (char *)NULL);
            _exit(127);
        }
        if (pid > 0) {
            CHECK(waitpid(pid, &status, 0) == pid);
            CHECK(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS);
        }
    }
}
