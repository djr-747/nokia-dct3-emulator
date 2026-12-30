/* Count only stores inside both the selected ranges and interval. */
static void test_daramtrace_multi_range_contract(void)
{
    const char *names[] = {
        "DSP54_DARAMTRACE", "DSP54_DARAMTRACE_MAX",
        "DSP54_DARAMTRACE_AFTER", "DSP54_DARAMTRACE_UNTIL"
    };
    char *saved[sizeof names / sizeof names[0]] = {0};
    Dsp54 *dsp;

    for (unsigned i = 0u; i < sizeof names / sizeof names[0]; ++i) {
        const char *value = getenv(names[i]);
        if (value)
            saved[i] = strdup(value);
        unsetenv(names[i]);
    }
    setenv("DSP54_DARAMTRACE", "0x0080-0x00cd,0x0518-0x0519", 1);
    setenv("DSP54_DARAMTRACE_MAX", "2", 1);
    setenv("DSP54_DARAMTRACE_AFTER", "100", 1);
    setenv("DSP54_DARAMTRACE_UNTIL", "200", 1);
    dsp54_diag_edge_config_reset();
    dsp = dsp54_fixture_blank(DSP54_IMAGE_ROM6_PROGRAM);
    CHECK(dsp != NULL);
    if (dsp) {
        dsp54_warm_reset(dsp, 0x4bb7u);
        dsp54_diag_edge_daramtrace_write(dsp, 0x0080u, 0, 1, 99);
        dsp54_diag_edge_daramtrace_write(dsp, 0x0100u, 0, 1, 101);
        CHECK(!dsp54_diag_daramtrace_emitted());
        dsp54_diag_edge_daramtrace_write(dsp, 0x0080u, 0, 1, 100);
        dsp54_diag_edge_daramtrace_write(dsp, 0x0519u, 0, 2, 200);
        CHECK(dsp54_diag_daramtrace_emitted() == 2u);
        dsp54_diag_edge_daramtrace_write(dsp, 0x00cdu, 0, 3, 201);
        CHECK(!dsp54_diag_daramtrace_saturated());
        dsp54_diag_edge_daramtrace_write(dsp, 0x00cdu, 0, 4, 150);
        CHECK(dsp54_diag_daramtrace_emitted() == 2u);
        CHECK(dsp54_diag_daramtrace_saturated());
        dsp54_destroy(dsp);
    }
    for (unsigned i = 0u; i < sizeof names / sizeof names[0]; ++i) {
        unsetenv(names[i]);
        if (saved[i]) {
            setenv(names[i], saved[i], 1);
            free(saved[i]);
        }
    }
    dsp54_diag_edge_config_reset();
}

/* A store trace must not subscribe to unrelated RF-window cells. */
static void check_store_map(const Dsp54RfRuntime *rf, uint16_t tx, int tracing, int mdi)
{
    CHECK(rf && rf->tx_lane_base == tx && rf->coded_xcch_tx.enabled);
    if (!rf) return;
    for (unsigned addr = 0; addr <= UINT16_MAX; ++addr) {
        const bool expected = (addr >= tx && addr < tx + 8u) ||
            (addr >= DSP54_CODED_XCCH_TX_LAST_ADDR && addr <= DSP54_CODED_XCCH_TX_FIRST_ADDR) ||
            (mdi && (addr == 0x0852u || addr == 0x0853u ||
                     addr == 0x08e4u || addr == 0x08e5u)) ||
            (tracing && (addr == 0u || addr == 0x195bu ||
                         (addr >= 0x194au && addr <= 0x194cu)));
        const bool selected = (rf->data_write_interest[addr >> 6] >> (addr & 63u)) & 1u;
        if (expected != selected) {
            fprintf(stderr, "store map for %04x at %04x expected %u\n", tx, addr, expected);
            CHECK(0);
            break;
        }
    }
}

static void test_store_filter(int tracing, int mdi)
{
    extern int mad2_dsp_c54x_test_data_write_relevant(uint16_t);
    static Dct3Machine phone;

    setenv("DSP54_COSIM", "1", 1);
    if (mdi)
        setenv("MDILOG", "2", 1);
    if (tracing) {
        setenv("DSP54_DARAMTRACE", "0-0,0x194a-0x194c,0x195b-0x195b", 1);
        setenv("DSP54_DARAMTRACE_MAX", "4", 1);
    }
    for (unsigned addr = 0; addr <= UINT16_MAX; ++addr) {
        bool expected = (addr >= 0x0284u && addr <= 0x028bu) ||
            (mdi && (addr == 0x0852u || addr == 0x0853u ||
                     addr == 0x08e4u || addr == 0x08e5u)) ||
            (tracing && (addr == 0u || addr == 0x195bu ||
                         (addr >= 0x194au && addr <= 0x194cu)));
        if (mad2_dsp_c54x_test_data_write_relevant(addr) != expected) {
            fprintf(stderr, "unexpected DSP write filter at %04x\n", addr);
            CHECK(0);
            break;
        }
    }

    CHECK(machine_init(&phone, &model_6110) == DSP54_IMAGE_RESOLVE_OK);
    mad2_dsp_c54x_ensure_init(&phone.mad2);
    Dsp54BridgeCtx *c = phone.mad2.dsp_backend;
    CHECK(c && c->dsp);
    if (!c || !c->dsp)
        return;
    DspTickServices tick = machine_dsp_tick_services(&phone);
    dsp54_install_tick_services(c, &tick);
    check_store_map(c->sem.rf_runtime, 0x0284u, tracing, mdi);
    /* Installing the filter is not a DSP store to address zero. */
    CHECK(dsp54_diag_daramtrace_emitted() == 0u);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194au, 1u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194bu, 2u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194cu, 3u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x195au, 4u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x195bu, 5u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x195cu, 6u));
    CHECK(dsp54_diag_daramtrace_emitted() == (tracing ? 4u : 0u));
    (void)c54x_port_read(c, 0x27u);
    /* Both maps must coexist. A later image has a different TX mailbox. */
    static Dct3Machine later;
    CHECK(machine_init(&later, &model_3310) == DSP54_IMAGE_RESOLVE_OK);
    mad2_dsp_c54x_ensure_init(&later.mad2);
    Dsp54BridgeCtx *second = later.mad2.dsp_backend;
    CHECK(second && second->dsp);
    if (second && second->dsp)
        check_store_map(second->sem.rf_runtime, 0x2a84u, tracing, mdi);
    check_store_map(c->sem.rf_runtime, 0x0284u, tracing, mdi);
    mad2_dsp_backend_destroy(&later.mad2, mad2_active_dsp(&later.mad2));
    mad2_dsp_backend_destroy(&phone.mad2, mad2_active_dsp(&phone.mad2));
}

/* Trace two arms without rebinding the active bridge between them. The
 * selected target, budget and context all belong to the emitting phone. */
static void test_pa09_trace_owners(int observe)
{
    static Dct3Machine phones[2];
    Dsp54BridgeCtx *c[2];
    DspTickServices tick[2];
    const Dsp54MachineStamp now = { 0 };

    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_PA09_TRACE_ALL", "1", 1);
    setenv("DSP54_PA09_TRACE_MAX", "1", 1);
    setenv("DSP54_PRIVATE_OBS_AUDIT", "1", 1);
    setenv("DSP54_PRIVATE_OBS", observe ? "1" : "0", 1);
    setenv("DSP54_HOST_OBS", observe ? "1" : "0", 1);
    for (unsigned i = 0; i < 2; ++i) {
        CHECK(machine_init(&phones[i], &model_3310) == DSP54_IMAGE_RESOLVE_OK);
        mad2_dsp_c54x_ensure_init(&phones[i].mad2);
        c[i] = phones[i].mad2.dsp_backend;
        CHECK(c[i] && c[i]->dsp && c[i]->sem.rf_runtime);
        if (!c[i] || !c[i]->dsp || !c[i]->sem.rf_runtime)
            return;
        tick[i] = machine_dsp_tick_services(&phones[i]);
        tick[i].radio.dsp_image_protocol = DSP54_RF_PROTOCOL_ROM6;
        tick[i].radio.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
        dsp54_install_tick_services(c[i], &tick[i]);
        dsp54_bridge_rf_counter_init(&c[i]->rf_frame_counter);
        CHECK(dsp54_bridge_rf_counter_write_top(
            &c[i]->rf_frame_counter, GSM_QS_PER_FRAME - 1u, 0u) ==
              DSP54_RF_COUNTER_OK);
        CHECK(dsp54_bridge_rf_counter_write_load(
            &c[i]->rf_frame_counter, 0u, 0u) == DSP54_RF_COUNTER_OK);
        dsp54_bridge_pa09_probe_configure(c[i], tick[i].radio.rf_topology);
        CHECK(dsp54_bridge_pa09_scheduler_owned(c[i]));
        CHECK(dsp54_fixture_guest_store(c[i]->dsp, 0x00acu, i + 1u));
        CHECK(dsp54_fixture_guest_store(c[i]->dsp, 0x194cu, i + 2u));
        CobbaRfOwner owner = cobba_rf_owner_from_radio(&tick[i].radio);
        (void)cobba_rf_enabled(&owner);
        owner.handset->fifo_count = i + 3u;
    }

    /* Save before either receiver has consumed its host budget. */
    DspHostServices services = machine_dsp_services(&phones[1]);
    size_t size = mad2_dsp_c54x.snapshot_size(c[1]);
    void *snapshot = size ? malloc(size) : NULL;
    CHECK(snapshot != NULL);
    if (!snapshot)
        return;
    CHECK(mad2_dsp_c54x.snapshot_save(c[1], snapshot, size) == 0);

    FILE *log = dsp54_test_tmpfile("pa09-owners");
    int saved = log ? dup(STDERR_FILENO) : -1;
    if (saved < 0 || dup2(fileno(log), STDERR_FILENO) < 0) {
        CHECK(0 && "capture PA09 stderr");
        if (saved >= 0) close(saved);
        if (log) fclose(log);
        free(snapshot);
        return;
    }
    for (unsigned i = 0; i < 2; ++i) {
        CHECK(dsp54_bridge_pa09_probe_arm(c[i], 4u, now, 101u + i) ==
              DSP54_RF_COUNTER_OK);
        CHECK(c[i]->pa09_compare.pending);
    }
    uint64_t peeks = dsp54_diag_private_observation_count();
    for (unsigned i = 0; i < 2; ++i)
        dsp54_bridge_pa09_probe_cancel(c[i], now, 110u + i,
                                       DSP54_PA09_CANCEL_EXPLICIT);
    fflush(stderr);
    CHECK(dup2(saved, STDERR_FILENO) >= 0);
    close(saved);
    CHECK(dsp54_diag_private_observation_count() == peeks);
    rewind(log);
    char line[1024];
    unsigned rows = 0;
    while (fgets(line, sizeof line, log)) {
        if (!strstr(line, "PA09-COMPARE-TRACE"))
            continue;
        CHECK(strstr(line, "event=arm "));
        CHECK(strstr(line, rows ? " host=102 " : " host=101 "));
        if (observe) {
            CHECK(strstr(line, rows ? "resident_mode=0002 desc=0003 " :
                                      "resident_mode=0001 desc=0002 "));
            CHECK(strstr(line, rows ? " fifo_count=4" : " fifo_count=3"));
        } else {
            CHECK(strstr(line, "pc=0000 resident_mode=0000 desc=0000 "));
            CHECK(strstr(line, "air=0/0/- rx=0 fifo_count=0"));
        }
        ++rows;
    }
    CHECK(rows == 2u);
    fclose(log);

    /* Neither a warm DSP reset nor a successful restore replenishes the
     * host output cap. A failed restore must leave it untouched too. */
    c54x_backend_warm_reset(c[0], &tick[0], now, 0xff80u);
    CHECK(mad2_dsp_c54x.snapshot_load(c[1], snapshot, size - 1u, &services) != 0);
    CHECK(c[1]->sem.rf_runtime && c[1]->sem.rf_runtime->pa09_trace.retired);
    CHECK(mad2_dsp_c54x.snapshot_load(c[1], snapshot, size, &services) == 0);
    free(snapshot);
    for (unsigned i = 0; i < 2; ++i) {
        CHECK(c[i]->sem.rf_runtime && c[i]->sem.rf_runtime->pa09_trace.retired);
        CHECK(c[i]->sem.rf_runtime && c[i]->sem.rf_runtime->pa09_trace.emitted == 1u);
        mad2_dsp_backend_destroy(&phones[i].mad2, mad2_active_dsp(&phones[i].mad2));
    }
}

/* Each peripheral owns its observation window, even if two phones
 * change P03 between grants on the same host thread. */
static void test_window_owners(void)
{
    static Dct3Machine phones[2];
    Dsp54BridgeCtx *c[2];
    DspTickServices tick[2];
    const uint16_t desc[] = {0x0040u, 0x0050u};
    const uint16_t count[] = {23u, 19u};

    for (unsigned i = 0; i < 2; ++i) {
        CHECK(machine_init(&phones[i], &model_6110) == DSP54_IMAGE_RESOLVE_OK);
        mad2_dsp_c54x_ensure_init(&phones[i].mad2);
        c[i] = phones[i].mad2.dsp_backend;
        CHECK(c[i] && c[i]->dsp && c[i]->sem.rf_runtime);
        if (!c[i] || !c[i]->dsp || !c[i]->sem.rf_runtime)
            return;
        CHECK(c[i]->trace.policy.ports.rf_windowtrace);
        c[i]->dsp_run = 1;
        tick[i] = machine_dsp_tick_services(&phones[i]);
        dsp54_install_tick_services(c[i], &tick[i]);
        uint16_t mode, command, left, b1;
        CHECK(!rf_window_core_state(&mode, &command, &left, &b1));
        CHECK(!mode && !command && !left && !b1);
        CHECK(dsp54_fixture_guest_store(c[i]->dsp, 0x00acu, 2u));
        CHECK(dsp54_fixture_guest_store(c[i]->dsp, 0x194cu, desc[i]));
        CHECK(dsp54_fixture_guest_store(c[i]->dsp, 0x00afu, count[i]));
        CHECK(dsp54_fixture_guest_store(c[i]->dsp, 0x00b1u, i + 1u));
        c54x_port_write(c[i], 3u, 0x0155u);
        c54x_tick(c[i], &tick[i]);
        CHECK(c[i]->sem.rf_runtime->window.armed);
        CHECK(c[i]->trace.rf_window_seq == 1u);
        CHECK(phones[i].cobba_rf.observer.fifoprov_armed);
        CHECK(phones[i].cobba_rf.observer.fifo_trace_total == count[i] * 32u);
        rf_window_note_block(i + 1u);
        rf_window_note_read(0u);
    }

    /* Only the handset that reached its read quota should stop emitting.
     * A trace boundary never changes the P03 latch value. */
    int saved_reads = g_hot_env.ctsi_p03_completion_trace;
    g_hot_env.ctsi_p03_completion_trace = 1;
    c[0]->trace.p03_reads = 8191u;
    for (unsigned i = 0; i < 2; ++i) {
        dsp54_install_tick_services(c[i], &tick[i]);
        uint64_t steps = c[i]->tick_svc.clock.dsp_steps;
        c[i]->tick_svc.clock.dsp_steps = 134999999u;
        CHECK(dsp54_observed_port_read(c[i], 3u) == 0x0155u);
        CHECK(c[i]->trace.p03_reads == (i ? 0u : 8191u));
        ++c[i]->tick_svc.clock.dsp_steps;
        CHECK(c54x_port_read(c[i], 3u) == 0x0155u);
        CHECK(c[i]->trace.p03_reads == (i ? 0u : 8191u));
        CHECK(dsp54_observed_port_read(c[i], 3u) == 0x0155u);
        CHECK(dsp54_observed_port_read(c[i], 3u) == 0x0155u);
        CHECK(c[i]->trace.p03_reads == (i ? 2u : 8192u));
        c[i]->tick_svc.clock.dsp_steps = steps;
    }
    g_hot_env.ctsi_p03_completion_trace = saved_reads;

    /* Capture sequence and refill state must never cross handsets. */
    for (unsigned n = 0; n < 3; ++n) {
        unsigned i = n % 2;
        Dsp54P27Capture row = { .epoch = n + 7u, .burst32 = 'F', .burst56 = 'S' };
        dsp54_trace_p27_capture(&c[i]->trace.readout, &row);
        CHECK(c[i]->trace.readout.captures == 1u + n / 2u);
        CHECK(c[i]->trace.readout.capture_epoch == row.epoch);
    }
    CHECK(c[0]->trace.readout.captures == 2u && c[0]->trace.readout.capture_epoch == 9u);
    CHECK(c[1]->trace.readout.captures == 1u && c[1]->trace.readout.capture_epoch == 8u);

    /* Two incomplete bursts can coexist on one host thread. Commands
     * from the second phone cannot end the first phone's trace. */
    Dsp54PortTrace saved = g_hot_env.port_trace;
    g_hot_env.port_trace.p27_write = true;
    g_hot_env.port_trace.write_remaining = 2u;
    for (unsigned i = 0; i < 2; ++i) {
        dsp54_install_tick_services(c[i], &tick[i]);
        c[i]->tx.script_stage = (uint16_t)(i + 3u);
        c54x_port_write(c[i], 0x21u, 0x0a00u);
        c54x_port_write(c[i], 0x27u, (uint16_t)(10u + i));
    }
    CHECK(g_hot_env.port_trace.write_remaining == 2u);
    for (unsigned i = 0; i < 2; ++i) {
        dsp54_install_tick_services(c[i], &tick[i]);
        CHECK(c[i]->trace.p27.transfer.active);
        CHECK(c[i]->trace.p27.transfer.words == 1u);
        CHECK(c[i]->trace.p27.transfer.values[0] == 10u + i);
        CHECK(c[i]->trace.p27.start_stage == i + 3u);
        c54x_port_write(c[i], 0x21u, 0x0600u);
        CHECK(!c[i]->trace.p27.transfer.active);
        CHECK(c[i]->trace.p27.req_valid == i);
        CHECK(c[i]->p27_tx.active == 0u);
    }
    CHECK(!g_hot_env.port_trace.write_remaining);
    g_hot_env.port_trace = saved;

    for (unsigned i = 0; i < 2; ++i) {
        dsp54_install_tick_services(c[i], &tick[i]);
        uint16_t mode, command, left, b1;
        CHECK(rf_window_core_state(&mode, &command, &left, &b1));
        CHECK(mode == 2u && command == desc[i] && left == count[i] && b1 == i + 1u);
        /* Simulate a completed capture. Only a new P03 edge may rearm it. */
        phones[i].cobba_rf.observer.fifoprov_armed = 0;
        c54x_tick(c[i], &tick[i]);
        CHECK(!phones[i].cobba_rf.observer.fifoprov_armed);
        c54x_port_write(c[i], 3u, 0x0154u);
        CHECK(!c[i]->sem.rf_runtime->window.armed);
        c54x_port_write(c[i], 3u, 0x0155u);
        /* Crossed channel selections must never count as an admission. */
        phones[i].cobba_rf.observer.fifoprov_mode2 = i != 0u;
        phones[i].cobba_rf.observer.fifoprov_xcch = i == 0u;
        c54x_tick(c[i], &tick[i]);
        CHECK(!phones[i].cobba_rf.observer.fifoprov_armed);
        phones[i].cobba_rf.observer.fifoprov_mode2 = i == 0u;
        phones[i].cobba_rf.observer.fifoprov_xcch = i != 0u;
        if (i)
            CHECK(dsp54_fixture_guest_store(c[i]->dsp, 0x194cu, 0x0060u));
        c54x_tick(c[i], &tick[i]);
        CHECK(c[i]->trace.rf_window_seq == 2u);
        CHECK(phones[i].cobba_rf.observer.fifoprov_armed);
        CHECK(phones[i].cobba_rf.observer.fifo_trace_total == count[i] * 32u);
        c54x_port_write(c[i], 3u, 0x0154u);
        CHECK(!c[i]->sem.rf_runtime->window.armed);
        c54x_backend_warm_reset(c[i], &tick[i], (Dsp54MachineStamp){0}, 0xFF80u);
        CHECK(!rf_window_core_state(&mode, &command, &left, &b1));
        CHECK(!mode && !command && !left && !b1);
        CHECK(c[i]->trace.policy.ports.rf_windowtrace == 1);
        CHECK(c[i]->trace.rf_window_seq == 0u);
        CHECK(!c[i]->trace.p03_reads);
        CHECK(!c[i]->trace.readout.captures);
        CHECK(!c[i]->trace.readout.capture_epoch);
        c[i]->trace.rf_window_seq = 11u;
        c54x_reset_ctx(c[i], NULL);
        CHECK(c[i]->trace.policy.ports.rf_windowtrace == 1);
        CHECK(c[i]->trace.rf_window_seq == 0u);
        mad2_dsp_backend_destroy(&phones[i].mad2, mad2_active_dsp(&phones[i].mad2));
    }
}

/* Explicitly admitted diagnostic samples use the real P27 port dispatcher
 * while the radio and RX stream remain off.  This is a diagnostic queue
 * contract only: no DSP-private RAM value selects or supplies the words. */
static void test_diagnostic_p27_window_radio_off(void)
{
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *c = NULL;
    CobbaRfOwner owner;
    CobbaRfDiagnosticWindow window;
    int16_t words[32];
    char *old_rfmodel = getenv("DSP54_RFMODEL")
        ? strdup(getenv("DSP54_RFMODEL")) : NULL;
    unsigned i;
    unsigned fifo_head_before_reset;
    uint32_t fifo_generation_before_reset;
    uint16_t offpath_before, offpath_after;
    int radio_on_before, rx_enabled_before;
    uint16_t p03_before;

    setenv("DSP54_RFMODEL", "0", 1);
    machine_init(&mach, &model_3310);
    m = &mach.mad2;
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    if (!c)
        goto cleanup;
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c->dsp != NULL);
    if (!c->dsp)
        goto cleanup;
    c->tick_svc = machine_dsp_tick_services(&mach);
    owner = cobba_rf_owner_from_state(&mach.cobba_rf);

    /* Establish the ordinary radio-off/stream-closed state through the
     * external port, then preserve that exact state around diagnostic reads. */
    c54x_port_write(c, 0x03u, 0x0104u);
    CHECK(!mach.cobba_rf.radio.on);
    CHECK(!mach.cobba_rf.handset.rx_enabled);
    CHECK((c->port3_latch & 1u) == 0u);
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    offpath_before = c54x_port_read(c, 0x27u);
    radio_on_before = mach.cobba_rf.radio.on;
    rx_enabled_before = mach.cobba_rf.handset.rx_enabled;
    p03_before = c->port3_latch;

    for (i = 0u; i < 32u; ++i)
        words[i] = (int16_t)(0x3100u + i * 17u);
    memset(&window, 0, sizeof window);
    window.words = words;
    window.count = 32u;
    window.provider_id = 0xD1u;
    window.window_id = 0xA7u;
    window.first_word = 0x40u;
    window.source_arfcn = 586u;
    window.burst = 'D';
    CHECK(cobba_rf_enqueue_diagnostic_window(&owner, &window) ==
          COBBA_RF_WINDOW_OK);
    CHECK(cobba_rf_diagnostic_window_pending(&owner));
    CHECK(mach.cobba_rf.radio.on == radio_on_before);
    CHECK(mach.cobba_rf.handset.rx_enabled == rx_enabled_before);
    CHECK(c->port3_latch == p03_before);

    /* Consume a prefix, use the DSP-only warm-reset API, then prove the
     * peripheral-owned diagnostic FIFO survives the core reset and remains
     * readable through P27. */
    for (i = 0u; i < 5u; ++i) {
        CHECK(c54x_port_read(c, 0x27u) == (uint16_t)words[i]);
        CHECK(mach.cobba_rf.radio.on == radio_on_before);
        CHECK(mach.cobba_rf.handset.rx_enabled == rx_enabled_before);
        CHECK(c->port3_latch == p03_before);
    }
    CHECK(cobba_rf_fifo_count(&owner) == 27u);
    fifo_head_before_reset = mach.cobba_rf.handset.fifo_head;
    fifo_generation_before_reset =
        mach.cobba_rf.handset.fifo_block_generation;
    CHECK(mach.cobba_rf.handset.fifo_diagnostic_provider[
              fifo_head_before_reset] == window.provider_id);
    CHECK(mach.cobba_rf.handset.fifo_diagnostic_window[
              fifo_head_before_reset] == window.window_id);
    CHECK(mach.cobba_rf.handset.fifo_diagnostic_offset[
              fifo_head_before_reset] == window.first_word + 5u);
    CHECK(mach.cobba_rf.handset.fifo_src_arfcn[
              fifo_head_before_reset] == window.source_arfcn);
    CHECK(mach.cobba_rf.handset.fifo_src_lane[
              fifo_head_before_reset] == 'Q');
    Dsp54 *const core_before_reset = c->dsp;
    dsp54_warm_reset(core_before_reset, 0xFF80u);
    CHECK(c->dsp == core_before_reset);
    CHECK(cobba_rf_fifo_count(&owner) == 27u);
    CHECK(mach.cobba_rf.handset.fifo_head == fifo_head_before_reset);
    CHECK(mach.cobba_rf.handset.fifo_block_generation ==
          fifo_generation_before_reset);
    CHECK(cobba_rf_diagnostic_window_pending(&owner));
    CHECK(mach.cobba_rf.handset.fifo_diagnostic_provider[
              fifo_head_before_reset] == window.provider_id);
    CHECK(mach.cobba_rf.handset.fifo_diagnostic_window[
              fifo_head_before_reset] == window.window_id);
    CHECK(mach.cobba_rf.handset.fifo_diagnostic_offset[
              fifo_head_before_reset] == window.first_word + 5u);
    CHECK(mach.cobba_rf.handset.fifo_src_arfcn[
              fifo_head_before_reset] == window.source_arfcn);
    CHECK(mach.cobba_rf.handset.fifo_src_lane[
              fifo_head_before_reset] == 'Q');
    CHECK(!mach.cobba_rf.radio.on);
    CHECK(!mach.cobba_rf.handset.rx_enabled);
    CHECK(c->port3_latch == p03_before);

    for (i = 5u; i < 32u; ++i) {
        CHECK(c54x_port_read(c, 0x27u) == (uint16_t)words[i]);
        CHECK(mach.cobba_rf.radio.on == radio_on_before);
        CHECK(mach.cobba_rf.handset.rx_enabled == rx_enabled_before);
    }
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    CHECK(!cobba_rf_diagnostic_window_pending(&owner));
    offpath_after = c54x_port_read(c, 0x27u);
    CHECK(offpath_after == offpath_before);
    CHECK(mach.cobba_rf.radio.on == radio_on_before);
    CHECK(mach.cobba_rf.handset.rx_enabled == rx_enabled_before);
    CHECK(c->port3_latch == p03_before);

cleanup:
    if (c)
        mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
    if (old_rfmodel) {
        setenv("DSP54_RFMODEL", old_rfmodel, 1);
        free(old_rfmodel);
    } else {
        unsetenv("DSP54_RFMODEL");
    }
}
