/* Port callback selection, quotas and trace windows in isolated children. */
#ifndef TEST_DSP54_PORT_OBSERVERS_H
#define TEST_DSP54_PORT_OBSERVERS_H

static FILE *port_trace_open(const char *name, int *saved)
{
    FILE *log = dsp54_test_tmpfile(name);
    if (!log)
        return NULL;
    fflush(stderr);
    *saved = dup(STDERR_FILENO);
    if (*saved < 0 || dup2(fileno(log), STDERR_FILENO) < 0) {
        if (*saved >= 0)
            close(*saved);
        fclose(log);
        return NULL;
    }
    return log;
}

static void port_trace_rewind(FILE *log, int saved)
{
    fflush(stderr);
    CHECK(dup2(saved, STDERR_FILENO) >= 0);
    close(saved);
    rewind(log);
}

/* Count the actual output. A formatter bypassing the quota will leave
 * the internal counter unchanged even as it floods stderr. */
static void check_capture_setup_limit(Dsp54BridgeCtx *c, unsigned limit)
{
    int saved;
    FILE *log = port_trace_open("capture-limit", &saved);
    CHECK(log != NULL);
    if (!log)
        return;
    unsigned completed = 0;
    for (unsigned n = 0; n < 4; ++n) {
        c->tick_svc.clock.dsp_steps = 1000u + n;
        c54x_port_write(c, 0x03u, 0x0154u);
        c54x_port_write(c, 0x04u, 0x0834u);
        c54x_port_write(c, 0x29u, 0x013du);
        if (c->rx.capture_step != 1u)
            continue;
        c54x_port_write(c, 0x03u, 0x0155u);
        c54x_port_write(c, 0x29u, 0x101fu);
        if (c->rx.capture_step != 2u)
            continue;
        c54x_port_write(c, 0x29u, 0x1031u);
        if (c->rx.capture_step == 0u)
            ++completed;
        (void)c54x_port_read(c, 0x27u);
    }
    port_trace_rewind(log, saved);
    char line[2048];
    unsigned rows = 0;
    while (fgets(line, sizeof line, log)) {
        if (!strstr(line, "[dsp54] RF-CAPTURE-"))
            continue;
        ++rows;
        CHECK(strstr(line, "dsp=1001 ") != NULL);
    }
    CHECK(!ferror(log));
    fclose(log);
    CHECK(rows == limit);
    CHECK(completed == 4u);
}

/* A zero input selects PORTR. All these PORTW cases have data. */
static void guest_register_io(Dsp54BridgeCtx *c, uint8_t port, uint16_t input)
{
    const uint16_t operand = DSP_FIXTURE_PC + 3;
    const uint8_t read[] = { 0x74, 0x08, 0x00, port };
    const uint8_t write[] = {
        0x75, 0xF8, operand >> 8, (uint8_t)operand,
        0x00, port, input >> 8, (uint8_t)input
    };
    dsp54_fixture_program(c->dsp, input ? write : read, input ? sizeof write : sizeof read);
    for (unsigned n = 0; n < 8 && !dsp54_step_cycles(c->dsp, 1); ++n) {}
}

/* The machine is local to the budget-test child. Enable each register
 * trace alone, then execute a guest instruction through the bound port. */
static void check_register_bindings(Dsp54BridgeCtx *c)
{
    Dsp54CtsiCounts *counts = &c->trace.ctsi;
    const struct {
        uint8_t port;
        uint16_t input;  /* zero for PORTR, nonzero for PORTW */
        int *enabled;
        unsigned *count;
    } cases[] = {
        { 0x03, 0, &g_hot_env.ctsi_p03_completion_trace, &c->trace.p03_reads },
        { 0x0E, 0, &g_hot_env.ctsi_port0e_trace, &counts->p0e_reads },
        { 0x10, 0, &g_hot_env.ctsi_port10_trace, &counts->p10_reads },
        { 0x13, 0, &g_hot_env.ctsi_port1315_trace, &counts->tuple_reads },
        { 0x0E, 0xD387u, &g_hot_env.ctsi_port0e_trace, &counts->p0e_writes },
        { 0x0F, 0xC025u, &g_hot_env.ctsi_port0f_trace, &counts->p0f_writes },
        { 0x12, 0x0208u, &g_hot_env.ctsi_port12_trace, &counts->p12_writes },
        { 0x13, 0x0087u, &g_hot_env.ctsi_port1315_trace, &counts->tuple_writes }
    };
    const unsigned count = sizeof cases / sizeof cases[0];
    c->tick_svc.clock.dsp_steps = 135000000u;
    for (unsigned i = 0; i < count; ++i)
        *cases[i].enabled = 0;
    for (unsigned i = 0; i < count; ++i) {
        uint16_t input = cases[i].input;
        *cases[i].enabled = 1;
        *cases[i].count = 0;
        dsp54_bridge_connect_ports(c->dsp, c, c);
        guest_register_io(c, cases[i].port, input);
        CHECK(*cases[i].count == 1u);
        *cases[i].enabled = 0;
    }
    CHECK(c->rf_frame_counter.counter.top == 4999u);
    CHECK(c->rf_frame_counter.compare == 37u);
    CHECK(c->rf_frame_counter.fine_deadline == 37u * GSM_QS_PER_MCU_CYCLE);
    CHECK(c->rf_frame_counter.coarse_compare == 8u);
    CHECK(c->port13_latch == 7u);
}

/* With no timer observer left, each COBBA subscription must select
 * its own callback. Changing policy after binding cannot turn a plain
 * callback into a logger. Only the child process uses this fixture. */
static void check_cobba_bindings(Dsp54BridgeCtx *c)
{
    int saved;
    FILE *log = port_trace_open("cobba-subscriptions", &saved);
    CHECK(log != NULL);
    if (!log)
        return;
    c->trace.policy.ports = (Dsp54PortLog){0};
    g_hot_env.port_trace = (Dsp54PortTrace){0};
    g_hot_env.p39trace_on = 0;
    dsp54_bridge_connect_ports(c->dsp, c, c);
    c->trace.policy.ports.cobbalog = true;
    guest_register_io(c, 0x2C, 0x15);
    CHECK(c->cobba_regs.addr == 5 && c->cobba_regs.rw);
    guest_register_io(c, 0x2D, 0);
    guest_register_io(c, 0x38, 0x10);
    CHECK(c->cobba_par.latch[8] == 0x10);
    dsp54_bridge_connect_ports(c->dsp, c, c);
    guest_register_io(c, 0x2C, 0x16);
    guest_register_io(c, 0x2D, 0);
    guest_register_io(c, 0x38, 0x20);
    CHECK(c->cobba_par.latch[8] == 0x20);

    c->trace.policy.ports.cobbalog = false;
    g_hot_env.p39trace_on = 1;
    g_hot_env.p39trace_lo = 0;
    g_hot_env.p39trace_hi = UINT16_MAX;
    g_hot_env.p39trace_left = 1;
    dsp54_bridge_connect_ports(c->dsp, c, c);
    guest_register_io(c, 0x3C, 3);
    guest_register_io(c, 0x3C, 2);
    CHECK(g_hot_env.p39trace_left == 0);
    CHECK(c->cobba_par.latch[12] == 2);
    port_trace_rewind(log, saved);
    char line[512];
    unsigned selects = 0, reads = 0, parallel = 0, transfers = 0;
    while (fgets(line, sizeof line, log)) {
        selects += strstr(line, "[cobba] R sel") != NULL;
        reads += strstr(line, "[cobba] R reg") != NULL;
        parallel += strstr(line, "[cobba] PAR port") != NULL;
        transfers += strstr(line, "[dsp54] P39TRACE") != NULL;
    }
    CHECK(!ferror(log));
    fclose(log);
    CHECK(selects == 1 && reads == 1 && parallel == 1 && transfers == 1);
}

/* The process exits after the case. Read fresh settings without
 * replacing the current callbacks or rearming any live quota. */
static void check_trace_inputs(void)
{
    setenv("DSP54_CTSI_INT2_WINDOW", "0x10-18", 1);
    setenv("DSP54_P39TRACE_FN", "7", 1);
    setenv("DSP54_P39TRACE_HOST", "4294967297,0x100000002", 1);
    setenv("DSP54_P39TRACE_MAX", "32", 1);
    setenv("DSP54_FCCH_INJECT", "40000:1200:80000:24", 1);
    Dsp54HotEnv env = dsp54_bridge_inputs();
    CHECK(env.ctsi_int2_window_on && env.ctsi_int2_window_lo == 16 && env.ctsi_int2_window_hi == 18);
    CHECK(env.p39trace_on && env.p39trace_lo == 7 && env.p39trace_hi == 7);
    CHECK(env.p39trace_host_on && env.p39trace_host_lo == 4294967297ull);
    CHECK(env.p39trace_host_hi == 4294967298ull && env.p39trace_left == 32);
    CHECK(env.fcch_inject_next == 40000 && env.fcch_inject_qs == 1200);
    CHECK(env.fcch_inject_every == 80000 && env.fcch_inject_structured == 24);

    setenv("DSP54_CTSI_INT2_WINDOW", "7", 1);
    setenv("DSP54_P39TRACE_FN", "1,2", 1);
    setenv("DSP54_P39TRACE_HOST", "42", 1);
    setenv("DSP54_P39TRACE_MAX", "100001", 1);
    setenv("DSP54_FCCH_INJECT", "24:", 1);
    env = dsp54_bridge_inputs();
    CHECK(!env.ctsi_int2_window_on && env.p39trace_on && env.p39trace_host_on);
    CHECK(env.p39trace_lo == 1 && env.p39trace_hi == 2 && env.p39trace_left == 1024);
    CHECK(env.p39trace_host_lo == 42 && env.p39trace_host_hi == 42);
    CHECK(env.fcch_inject_next == 24 && env.fcch_inject_qs == 1024);

    const char *invalid[] = { "12,", "9,8", "3,4x", "1--1", "-1", "0,4294967296" };
    for (unsigned i = 0; i < sizeof invalid / sizeof *invalid; ++i) {
        setenv("DSP54_CTSI_INT2_WINDOW", invalid[i], 1);
        setenv("DSP54_P39TRACE_FN", invalid[i], 1);
        env = dsp54_bridge_inputs();
        CHECK(!env.ctsi_int2_window_on && !env.p39trace_on);
    }
    setenv("DSP54_P39TRACE_FN", "7", 1);
    setenv("DSP54_P39TRACE_HOST", "0-18446744073709551616", 1);
    env = dsp54_bridge_inputs();
    CHECK(!env.p39trace_on && !env.p39trace_host_on);
}

/* Exercise the port handlers, including the write just after a trace fills.
 * An exhausted trace must never suppress a hardware update. */
static void test_ctsi_trace_budgets(int window)
{
    Dct3Machine machine;
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_EXEC", "inline", 1);
    setenv("DSP54_PRIVATE_OBS", "0", 1);
    setenv("DSP54_HOST_OBS", "1", 1);
    setenv("DSP54_CTSI_PORT0ETRACE", "1", 1);
    setenv("DSP54_CTSI_PORT0FTRACE", "1", 1);
    setenv("DSP54_CTSI_PORT0FTRACE_AFTER", "17", 1);
    setenv("DSP54_RF_CAPTURE_SETUP32", "1", 1);
    setenv("DSP54_RF_CAPTURE_SETUP32_TRACE", "1", 1);
    setenv("DSP54_RF_CAPTURE_SETUP32_TRACE_AFTER", "1001", 1);
    setenv("DSP54_RF_CAPTURE_SETUP32_TRACE_MAX", window ? "4" : "1", 1);
    setenv("DSP54_CTSI_PORT0FTRACE_MAX", "1", 1);
    setenv("DSP54_CTSI_PORT10TRACE", "1", 1);
    setenv("DSP54_CTSI_PORT12TRACE", "1", 1);
    if (window)
        setenv("DSP54_CTSI_INT2_WINDOW", "5,6", 1);
    else
        unsetenv("DSP54_CTSI_INT2_WINDOW");

    CHECK(machine_init(&machine, &model_5110) == DSP54_IMAGE_RESOLVE_OK);
    Mad2 *m = &machine.mad2;
    mad2_dsp_c54x_ensure_init(m);
    Dsp54BridgeCtx *c = m->dsp_backend;
    CHECK(c && c->dsp);
    if (!c || !c->dsp)
        return;
    machine.cobba_rf.bts_on = 1;
    machine.cobba_rf.bts_locked = 0;
    machine.cobba_rf.bts_phase_qs = 0;
    const uint64_t period = machine.cobba_rf.radio.acquisition.rpf;
    machine.cobba_rf.bts.clock.qs = 5u * period;
    c->tick_svc.clock.dsp_steps = 16u;
    c54x_port_write(c, 0x0fu, 1u);
    CHECK(c->trace.ctsi.p0f_before_lock == 0u);
    c->tick_svc.clock.dsp_steps++;
    c54x_port_write(c, 0x0fu, 2u);
    c54x_port_write(c, 0x0fu, 3u);
    CHECK(c->trace.ctsi.p0f_before_lock == (window ? 0u : 1u));
    CHECK(c->rf_frame_counter.compare == 3u);

    machine.cobba_rf.bts_locked = 1;
    if (window) {
        /* The two endpoint frames count. The adjacent frames do not. */
        for (unsigned frame = 4; frame <= 7; ++frame) {
            machine.cobba_rf.bts.clock.qs = frame * period;
            c54x_port_write(c, 0x0fu, frame);
        }
        CHECK(c->trace.ctsi.p0f_writes == 2u);
        CHECK(c->rf_frame_counter.compare == 7u);
    } else {
        c->trace.ctsi.p0e_writes = 127u;
        c->trace.ctsi.p0e_reads = 255u;
        c->trace.ctsi.p0f_writes = 511u;
        c->trace.ctsi.p10_reads = 127u;
        c->trace.ctsi.p12_writes = 255u;
        for (uint16_t n = 0; n < 2u; ++n) {
            c54x_port_write(c, 0x0eu, 4999u + n);
            c54x_port_write(c, 0x0fu, 37u + n);
            c54x_port_write(c, 0x12u, 0x200u + n);
            CHECK(c54x_port_read(c, 0x0eu) == 4999u + n);
            (void)c54x_port_read(c, 0x10u);
            CHECK(c->trace.ctsi.p0e_reads == 255u + n);
            CHECK(c->trace.ctsi.p10_reads == 127u + n);
            CHECK(dsp54_observed_port_read(c, 0x0eu) == 4999u + n);
            (void)dsp54_observed_port_read(c, 0x10u);
        }
        CHECK(c->trace.ctsi.p0e_writes == 128u);
        CHECK(c->trace.ctsi.p0e_reads == 256u);
        CHECK(c->trace.ctsi.p0f_writes == 512u);
        CHECK(c->trace.ctsi.p10_reads == 128u);
        CHECK(c->trace.ctsi.p12_writes == 256u);
        CHECK(c->rf_frame_counter.compare == 38u);
        CHECK(c->rf_frame_counter.coarse_compare == 1u);
    }
    machine.cobba_rf.radio.on = 1u;
    check_capture_setup_limit(c, window ? 4u : 1u);
    if (!window) {
        check_register_bindings(c);
        check_cobba_bindings(c);
        check_trace_inputs();
    }
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

#endif
