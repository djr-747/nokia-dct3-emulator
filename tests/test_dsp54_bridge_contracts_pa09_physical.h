#ifndef TEST_DSP54_BRIDGE_CONTRACTS_PA09_PHYSICAL_H
#define TEST_DSP54_BRIDGE_CONTRACTS_PA09_PHYSICAL_H

#if defined(C54X_DIAGNOSTIC_BUILD) && C54X_DIAGNOSTIC_BUILD && \
    !defined(__EMSCRIPTEN__)
static void pa09_probe_lifecycle_child(void)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    Dsp54MachineStamp now;
    Dsp54RfProducerResult result;
    Dsp54Status irq_status;
    CobbaRfOwner owner;
    CobbaRfState *rf;
    uint64_t generation_before;
    uint32_t fifo_generation_before;
    uint64_t host_cycle_before;
    uint64_t block_next_before;
    unsigned i;

    unsetenv("DSP54_ROM6_PA09_COMPARE_PROBE");
    unsetenv("DSP54_ROM6_PA09_CADENCE_PROBE");
    unsetenv("DSP54_ROM6_DESCRIPTOR_ORACLE_FIXTURE");
    setenv("DSP54_COSIM", "1", 1);
    memset(&g_hot_env, 0, sizeof g_hot_env);
    g_hot_env.init = 1;
    machine_init(&mach, &model_3310);
    c = (Dsp54BridgeCtx *)mach.mad2.dsp_backend;
    CHECK(c != NULL);
    CHECK(mach.dsp_image.protocol == DSP54_RF_PROTOCOL_ROM6);
    if (!c)
        return;

    /* PA09 is inactive until the modeled board receives timer/compare writes. */
    {
        uint8_t snapshot[65536] = { 0 };
        DspHostServices services = machine_dsp_services(&mach);
        CHECK(c->dsp == NULL);
        CHECK(mad2_dsp_c54x.snapshot_size(c) == 0u);
        CHECK(mad2_dsp_c54x.snapshot_save(c, snapshot, sizeof snapshot) != 0);
        CHECK(mad2_dsp_c54x.snapshot_load(
                  c, snapshot, sizeof snapshot, &services) != 0);
    }
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    CHECK(c->dsp != NULL &&
          c->pa09_compare.mode == DSP54_PA09_PROBE_DISABLED);
    if (!c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    CHECK(c->selected_image_protocol == (uint8_t)DSP54_RF_PROTOCOL_ROM6);
    CHECK(c->selected_image_protocol_valid != 0u);
    {
        size_t snapshot_size = mad2_dsp_c54x.snapshot_size(c);
        uint8_t *snapshot = (uint8_t *)malloc(snapshot_size);
        DspHostServices services = machine_dsp_services(&mach);
        CHECK(snapshot_size > 0u && snapshot != NULL);
        CHECK(snapshot != NULL &&
              mad2_dsp_c54x.snapshot_save(c, snapshot, snapshot_size) == 0);
        CHECK(mad2_dsp_c54x.snapshot_load(
                  c, snapshot, snapshot_size, &services) == 0);
        free(snapshot);
    }

    /* Use a real handset-backed producer fixture for the successful attempt. */
    searchdwell_attach_rf(c, 600u);
    rf = c->tick_svc.radio.rf;
    owner = cobba_rf_owner_from_state(rf);
    CHECK(rf != NULL && cobba_rf_enabled(&owner));
    if (!rf)
        return;
    CHECK(test_deliver_rom6_receiver(c));
    rf->radio.on = 1u;
    rf->handset.rx_enabled = 0u;
    c->tick_svc.radio.dsp_image_protocol =
        (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    c->requests.pending = 0u;
    c->rf_block_next = UINT64_C(0x12345678);
    c->rf_block_generation = 19u;
    c->sem.host_cycle = 12345u;
    c->sem.rxstream_on = 0u;
    timed_output_test_clock(c, 1180u);
    CHECK(c->rf_frame_counter.counter.valid);
    CHECK(c->rf_frame_counter.compare_armed);
    CHECK(c54x_port_read(c, 0x0Du) == 1180u / 12u);
    /* Deliberately detach the counter for the missing-clock control.
     * Power-on no longer supplies that negative fixture. */
    dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
    CHECK(c->rf_frame_counter.fine_deadline == 0u);
    CHECK(c->rf_frame_counter.counter.valid == 0u);
    c54x_port_write(c, 0x09u, 3u);
    CHECK(c->pa09_compare.mode == DSP54_PA09_PROBE_DISABLED);
    {
        Dsp54RfTopology saved_topology =
            (Dsp54RfTopology)c->tick_svc.radio.rf_topology;
        c->tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_PLUSSA_CRFU;
        timed_output_test_clock(c, 1190u);
        c54x_port_write(c, 0x0Eu, 7u);
        c54x_port_write(c, 0x0Du, 0u);
        CHECK(c->rf_frame_counter.counter.valid != 0u);
        CHECK(c->pa09_compare.mode == DSP54_PA09_PROBE_DISABLED);
        c54x_port_write(c, 0x09u, 3u);
        CHECK(c->pa09_compare.mode == DSP54_PA09_PROBE_DISABLED);
        CHECK(dsp54_bridge_timed_output_selected(c));
        c->tick_svc.radio.rf_topology = saved_topology;
    }
    dsp54_rf_counter_init(&c->rf_frame_counter.counter);
    CHECK(c->rf_frame_counter.counter.valid == 0u);
    timed_output_test_clock(c, 1200u);
    c54x_port_write(c, 0x0Eu, 7u);
    c54x_port_write(c, 0x0Du, 0u);

    /* PA09 preserves the generic P31/P32 measurement hook, but breaks a
     * partial strobe and only arms a compare; it does not produce/IRQ now. */
    c54x_port_write(c, 0x31u, 0x47BEu);
    CHECK(c->meas_engine.stage == 1u);
    generation_before = c->pa09_compare.generation;
    c54x_port_write(c, 0x09u, 3u);
    CHECK(c->meas_engine.stage == 0u);
    CHECK(c->meas_engine.seq_pa == 0x09u);
    CHECK(c->pa09_compare.generation == generation_before + 1u);
    CHECK(c->pa09_compare.mode == DSP54_PA09_PROBE_CADENCE);
    CHECK(c->pa09_compare.pending != 0u);
    CHECK(c->pa09_compare.target == 3u);
    CHECK(c->pa09_compare.deadline_rtc_mono == 1236u);
    {
        uint8_t short_snapshot[64] = { 0 };
        DspHostServices services = machine_dsp_services(&mach);
        services.clock = c->tick_svc.clock;
        services.radio = c->tick_svc.radio;
        CHECK(mad2_dsp_c54x.snapshot_save(c, short_snapshot, sizeof short_snapshot) != 0);
        const size_t size = mad2_dsp_c54x.snapshot_size(c);
        uint8_t *snapshot = size ? malloc(size) : NULL;
        CHECK(snapshot != NULL);
        if (snapshot) {
            CHECK(mad2_dsp_c54x.snapshot_save(c, snapshot, size) == 0);
            c->pa09_compare.pending = 0u;
            CHECK(mad2_dsp_c54x.snapshot_load(c, snapshot, size, &services) == 0);
            CHECK(c->pa09_compare.mode == DSP54_PA09_PROBE_CADENCE);
            CHECK(c->pa09_compare.generation == generation_before + 1u);
            CHECK(c->pa09_compare.pending && c->pa09_compare.target == 3u);
            CHECK(c->pa09_compare.deadline_rtc_mono == 1236u);
            free(snapshot);
        }
    }
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    CHECK(c->requests.pending == 0u);
    CHECK(c->rf_block_next == UINT64_C(0x12345678));
    CHECK(c->rf_block_generation == 19u);

    /* A real load reprograms the pending compare in the same generation. */
    c54x_port_write(c, 0x0Du, 2u);
    CHECK(c->pa09_compare.generation == generation_before + 1u);
    CHECK(c->pa09_compare.pending != 0u);
    CHECK(c->pa09_compare.deadline_rtc_mono == 1212u);
    CHECK(c->rf_frame_counter.compare_valid == 0u);
    CHECK(c->rf_frame_counter.compare_armed == 0u);

    /* A second PA09 write supersedes the prior generation. */
    c54x_port_write(c, 0x09u, 4u);
    CHECK(c->pa09_compare.generation == generation_before + 2u);
    CHECK(c->pa09_compare.target == 4u && c->pa09_compare.pending != 0u);
    CHECK(c->pa09_compare.deadline_rtc_mono == 1224u);

    /* Explicit cancellation drops only the pending diagnostic attempt; a
     * later PA09 write creates a fresh generation. */
    dsp54_bridge_pa09_probe_cancel(
        c, (Dsp54MachineStamp){ 1200u, 1200u }, c->sem.host_cycle,
        DSP54_PA09_CANCEL_EXPLICIT);
    CHECK(c->pa09_compare.pending == 0u);
    CHECK(c->pa09_compare.mode == DSP54_PA09_PROBE_CADENCE);
    c54x_port_write(c, 0x09u, 4u);
    CHECK(c->pa09_compare.generation == generation_before + 3u);
    CHECK(c->pa09_compare.target == 4u && c->pa09_compare.pending != 0u);
    CHECK(c->pa09_compare.deadline_rtc_mono == 1224u);

    /* Closed RX consumes the due attempt once and leaves FIFO/IRQ untouched. */
    c54x_port_write(c, 0x03u, 0x0104u);
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    fifo_generation_before = rf->handset.fifo_block_generation;
    c->rf_block_next = UINT64_C(0x12345678);
    c->rf_block_generation = 19u;
    c->sem.host_cycle = 12345u;
    now = (Dsp54MachineStamp){ 1223u, 1223u };
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_NOT_DUE);
    CHECK(c->pa09_compare.pending != 0u);
    now.mono_cycles = 1224u;
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_RX_CLOSED);
    CHECK(result.irq_requested == 0u && result.produced_words == 0u);
    CHECK(c->pa09_compare.pending == 0u);
    CHECK(rf->handset.fifo_block_generation == fifo_generation_before);
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    CHECK(c->requests.pending == 0u);
    CHECK(c->rf_block_next == UINT64_C(0x12345678));
    CHECK(c->rf_block_generation == 19u);
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_NOT_DUE);
    CHECK(c->requests.pending == 0u);

    /* No-work guard: with no compare pending or in flight, no live edge,
     * no acquisition origin or replay and no phase state, the service is
     * inert — it must not reopen an origin, arm a compare or touch the
     * FIFO even though the owner is live. */
    CHECK(c->pa09_compare.inflight == 0u &&
          c->pa09_compare.live_edge_state == DSP54_PA09_LIVE_EDGE_NONE &&
          c->pa09_compare.acquisition_origin_pending == 0u &&
          c->pa09_compare.acquisition_replay_active == 0u &&
          c->pa09_compare.phase_capture_pending == 0u);
    {
        uint64_t acquisition_generation_before =
            c->pa09_compare.acquisition_generation;
        result = dsp54_bridge_pa09_probe_service(
            c, now, c->sem.host_cycle, &owner);
        CHECK(result.status == DSP54_RF_PROBE_NOT_DUE);
        CHECK(c->pa09_compare.acquisition_generation ==
              acquisition_generation_before);
        CHECK(c->pa09_compare.pending == 0u &&
              c->pa09_compare.inflight == 0u);
        CHECK(cobba_rf_fifo_count(&owner) == 0u);
        CHECK(c->requests.pending == 0u);
    }

    /* Backend reset retires the pending generation. A replacement backend
     * waits for guest PA09 programming before scheduling again. */
    timed_output_test_clock(c, 1224u);
    c54x_port_write(c, 0x09u, 4u);
    CHECK(c->pa09_compare.pending != 0u);
    machine_dsp_backend_reset(&mach, mad2_active_dsp(&mach.mad2));
    CHECK(c->pa09_compare.pending == 0u);
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    CHECK(c->dsp != NULL &&
          c->pa09_compare.mode == DSP54_PA09_PROBE_DISABLED);
    CHECK(c->pa09_compare.pending == 0u);
    if (!c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    CHECK(c54x_port_read(c, 1u) == 0x0409u);
    c54x_port_write(c, 1u, 0x0409u);
    searchdwell_attach_rf(c, 600u);
    rf = c->tick_svc.radio.rf;
    owner = cobba_rf_owner_from_state(rf);
    CHECK(test_deliver_rom6_receiver(c));
    now = (Dsp54MachineStamp){ 1224u, 1224u };
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_NOT_DUE);
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    CHECK(c->requests.pending == 0u);

    /* Re-arm after opening RX. The due service owns only one normal physical
     * 32-word FIFO block and its ordinary INT0 request. */
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK((c->port3_latch & 1u) != 0u);
    CHECK(rf->radio.on != 0u);
    c->tick_svc.clock.rtc_mono = 1224u;
    c->tick_svc.clock.dsp_steps = 1224u;
    c54x_port_write(c, 0x0Eu, 7u);
    c54x_port_write(c, 0x0Du, 0u);
    c->rf_block_next = 0u;
    c->rf_block_generation = 19u;
    c54x_port_write(c, 0x09u, 3u);
    CHECK(c->pa09_compare.pending != 0u);
    CHECK(c->pa09_compare.deadline_rtc_mono == 1260u);
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    fifo_generation_before = rf->handset.fifo_block_generation;
    host_cycle_before = c->sem.host_cycle;
    block_next_before = c->rf_block_next;
    dsp54_status(c->dsp, &irq_status);
    CHECK((irq_status.ifr_known & 0x0001u) != 0u);
    CHECK((irq_status.ifr & 0x0001u) == 0u);
    /* This fixture covers ordinary visible FIFO/INT0 delivery, not a DSP
     * acquisition request. Keep its P03 lifetime explicitly closed. */
    dsp54_bridge_pa09_probe_acquisition_close(c);
    now = (Dsp54MachineStamp){ 1260u, 1260u };
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_PRODUCED);
    CHECK(result.produced_words == 32u && result.irq_requested != 0u);
    CHECK(result.fifo_generation != fifo_generation_before);
    CHECK(cobba_rf_fifo_count(&owner) == 32u);
    CHECK(c->requests.pending == 0u);
    dsp54_status(c->dsp, &irq_status);
    CHECK((irq_status.ifr_known & 0x0001u) != 0u);
    CHECK((irq_status.ifr & 0x0001u) != 0u);
    CHECK(c->sem.host_cycle == host_cycle_before);
    CHECK(c->rf_block_next == block_next_before);
    CHECK(c->rf_block_generation == 19u);
    for (i = 0u; i < 32u; ++i) {
        unsigned slot = (rf->handset.fifo_head + i) %
                        RF_FIFO_WORDS;
        CHECK(rf->handset.fifo_diagnostic_provider[slot] == 0u);
        CHECK(rf->handset.fifo_diagnostic_window[slot] == 0u);
        CHECK(rf->handset.fifo_diagnostic_offset[slot] == 0u);
    }
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_NOT_DUE);
    CHECK(c->requests.pending == 0u);
    dsp54_status(c->dsp, &irq_status);
    CHECK((irq_status.ifr_known & 0x0001u) != 0u);
    CHECK((irq_status.ifr & 0x0001u) != 0u);
    for (i = 0u; i < 32u; ++i) {
        (void)c54x_port_read(c, 0x27u);
        CHECK(cobba_rf_last_sample_from_fifo(&owner));
        CHECK(!cobba_rf_last_sample_empty(&owner));
    }
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    CHECK(c->requests.pending == 0u);
    dsp54_status(c->dsp, &irq_status);
    CHECK((irq_status.ifr_known & 0x0001u) != 0u);
    CHECK((irq_status.ifr & 0x0001u) != 0u);

    /* Rewriting the current top at the compare must preserve the next
     * 32-QS block deadline. Restarting equality would schedule a second
     * block at the deadline that just fired. */
    timed_output_test_clock(c, 1260u);
    CHECK(c->pa09_compare.pending != 0u);
    CHECK(c->pa09_compare.deadline_rtc_mono == 1644u);
    c54x_port_write(c, 0x0Eu, 7u);
    CHECK(c->pa09_compare.pending != 0u);
    CHECK(c->pa09_compare.deadline_rtc_mono == 1644u);

    /* PA09 uses the bounded signed-phase interpretation while retaining the
     * raw comparator word. With top=4999, FF9A is -102, so its effective
     * phase is 4898; the service must not fire before that counter deadline. */
    c54x_port_write(c, 0x03u, 0x0104u);
    timed_output_test_clock(c, 1260u);
    c54x_port_write(c, 0x0Eu, 4999u);
    c54x_port_write(c, 0x0Du, 0u);
    generation_before = c->pa09_compare.generation;
    fifo_generation_before = rf->handset.fifo_block_generation;
    c54x_port_write(c, 0x09u, 0xFF9Au);
    CHECK(c->pa09_compare.generation == generation_before + 1u);
    CHECK(c->pa09_compare.target == 0xFF9Au);
    CHECK(c->pa09_compare.pending != 0u);
    CHECK(c->rf_frame_counter.counter.top == 4999u);
    CHECK(c54x_port_read(c, 0x0Du) == 0u);
    CHECK(c->pa09_compare.deadline_rtc_mono == 60036u);
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    CHECK(rf->handset.fifo_block_generation == fifo_generation_before);
    now = (Dsp54MachineStamp){ 60035u, 60035u };
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_NOT_DUE);
    CHECK(c->pa09_compare.pending != 0u);
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    CHECK(rf->handset.fifo_block_generation == fifo_generation_before);
    now = (Dsp54MachineStamp){ 60036u, 60036u };
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_RX_CLOSED);
    CHECK(result.irq_requested == 0u && result.produced_words == 0u);
    CHECK(c->pa09_compare.pending == 0u);
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    CHECK(rf->handset.fifo_block_generation == fifo_generation_before);
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_NOT_DUE);

    /* A positive target above top remains parked instead of being treated as
     * a signed offset; it cannot produce another attempt. */
    generation_before = c->pa09_compare.generation;
    c54x_port_write(c, 0x09u, 15000u);
    CHECK(c->pa09_compare.generation == generation_before + 1u);
    CHECK(c->pa09_compare.target == 15000u);
    CHECK(c->pa09_compare.pending == 0u);
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    CHECK(rf->handset.fifo_block_generation == fifo_generation_before);
}

/* Exercise the actual bridge producer and the real P27 consumer.  The
 * detector-forming blocks enter through c54x_tick(), which advances the BTS
 * master clock, admits the ordinary PA09 opportunity, crosses
 * dsp54_bridge_rf_emit_producer(), and only then reaches P27.  This helper
 * deliberately does not call cobba_rf_clock_block() or cobba_rf_fcch_feed(). */
static unsigned pa09_natural_bridge_produce(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner, CobbaRfState *rf,
    DspTickServices *tick, uint64_t first_qs, uint16_t channel)
{
    uint64_t now_qs = first_qs + DSP54_PA09_PRODUCER_CADENCE_QS;
    uint64_t cycle = now_qs * 12u;
    Dsp54MachineStamp now = { cycle, cycle };
    unsigned head;

    bridge->sem.host_cycle = cycle;
    bridge->sem.dsp_advanced_cycle = cycle;
    tick->clock.rtc_mono = cycle;
    tick->clock.dsp_steps = cycle;
    /* This fixture exercises the legacy visible-FIFO/projection path, not
     * P03 live-edge acquisition. Keep the bridge origin lifetime closed
     * while retaining the physical detector's FCCH holdover state. */
    dsp54_bridge_pa09_probe_acquisition_close(bridge);
    CHECK(dsp54_bridge_pa09_probe_arm(
              bridge, (uint16_t)(now_qs % 5000u), now, cycle) ==
          DSP54_RF_COUNTER_OK);
    dsp54_interrupt_clear(bridge->dsp, 16);
    c54x_tick(bridge, tick);
    CHECK(rf->bts.clock.qs == now_qs);
    CHECK(rf->handset.fifo_count == DSP54_PA09_PRODUCER_CADENCE_QS);
    head = rf->handset.fifo_head;
    CHECK(rf->handset.fifo_src_qs[head] == first_qs);
    CHECK(rf->handset.fifo_src_arfcn[head] == channel);
    CHECK(!rf->handset.fifo_src_from_capture[head]);
    (void)owner;
    return head;
}

static void pa09_natural_bridge_block(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner, CobbaRfState *rf,
    DspTickServices *tick, uint64_t first_qs, uint16_t channel)
{
    (void)pa09_natural_bridge_produce(bridge, owner, rf, tick, first_qs,
                                      channel);
    for (unsigned i = 0u; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
        (void)c54x_port_read(bridge, 0x27u);
    CHECK(rf->handset.fifo_count == 0u);
}

static void pa09_phase_capture_legacy_child(void)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    DspTickServices tick;
    CobbaRfOwner owner;
    CobbaRfState *rf;
    CobbaRadioFcchSignal *signal;
    uint16_t channel;

    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_PRIVATE_OBS", "1", 1);
    setenv("DSP54_FCCH_REQUEST_JOIN", "1", 1);
    unsetenv("DSP54_ROM6_PA09_COMPARE_PROBE");
    unsetenv("DSP54_ROM6_PA09_CADENCE_PROBE");
    unsetenv("DSP54_ROM6_DESCRIPTOR_ORACLE_FIXTURE");
    memset(&g_hot_env, 0, sizeof g_hot_env);
    g_hot_env.init = 1;

    machine_init(&mach, &model_3310);
    c = (Dsp54BridgeCtx *)mach.mad2.dsp_backend;
    CHECK(c != NULL);
    if (!c)
        return;
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    CHECK(c->dsp != NULL);
    if (!c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    c->tick_svc.radio.dsp_image_protocol =
        (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    c->tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
    searchdwell_attach_rf(c, 600u);
    rf = c->tick_svc.radio.rf;
    owner = cobba_rf_owner_from_state(rf);
    CHECK(rf != NULL && cobba_rf_enabled(&owner));
    if (!rf)
        return;
    CHECK(test_deliver_rom6_receiver(c));
    rf->radio.on = 1u;
    rf->handset.rx_enabled = 0u;
    rf->bts_on = 1;
    rf->radio.acquisition.rpf = 5000;
    rf->radio.acquisition.fcch_on = 1;
    rf->radio.acquisition.fcch_step = 2;
    rf->radio.acquisition.fcch_len = 592;
    rf->bts.clock.cycle = 0u;
    rf->bts.clock.qs = 0u;
    rf->bts_emit_qs = 0u;
    rf->bts.cfg.arfcn = 1u;
    rf->bts.cfg.agch_assignment_valid = 1u;
    rf->bts.cfg.agch_tn = 1u;
    rf->bts.cfg.agch_subslot = 0u;
    rf->bts.cfg.agch_tsc = 5u;
    rf->bts.cfg.agch_arfcn = 1u;
    rf->radio.cell_arfcn[0] = 1u;
    rf->radio.cell_dbm[0] = -60;
    rf->radio.ncells = 1;
    rf->handset.synth_arfcn = 1u;
    channel = cobba_rf_receiver_channel(&owner);
    CHECK(channel == 1u);

    dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
    CHECK(dsp54_bridge_rf_counter_write_top(
              &c->rf_frame_counter, 4999u, 0u) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_bridge_rf_counter_write_load(
              &c->rf_frame_counter, 0u, 0u) == DSP54_RF_COUNTER_OK);
    dsp54_bridge_pa09_probe_configure(c, DSP54_RF_TOPOLOGY_HAGAR);
    cobba_rf_fcch_reset(&rf->radio.acquisition);

    /* P03 may open a bridge origin, but this legacy projection fixture closes
     * it before any visible FIFO production. */
    c54x_port_write(c, 0x03u, 0x0105u);
    dsp54_bridge_pa09_probe_acquisition_close(c);
    CHECK(c->pa09_compare.acquisition_origin_pending == 0u);
    CHECK(c->pa09_compare.acquisition_origin_valid == 0u);
    tick = c->tick_svc;
    for (unsigned block = 0u; block < 5u; ++block)
        pa09_natural_bridge_block(c, &owner, rf, &tick,
                                  50000u + (uint64_t)block * 32u,
                                  channel);
    CHECK(c->pa09_compare.acquisition_origin_pending == 0u);
    CHECK(c->pa09_compare.acquisition_origin_valid == 0u);

    /* Preserve detector holdover over a P03 close/reopen, then close the
     * bridge origin again so the following visible FIFO blocks remain on the
     * legacy projection path. */
    c->tick_svc.clock.rtc_mono = tick.clock.rtc_mono;
    c->tick_svc.clock.dsp_steps = tick.clock.dsp_steps;
    c54x_port_write(c, 0x03u, 0x0104u);
    c54x_port_write(c, 0x03u, 0x0105u);
    dsp54_bridge_pa09_probe_acquisition_close(c);
    CHECK(c->pa09_compare.acquisition_origin_pending == 0u);
    for (unsigned block = 0u; block < 5u; ++block)
        pa09_natural_bridge_block(c, &owner, rf, &tick,
                                  100000u + (uint64_t)block * 32u,
                                  channel);
    /* The visible-FIFO helper above deliberately never feeds the detector, so
     * no anchor may form on this closed-origin legacy path. */
    signal = &rf->radio.acquisition.fcch_signal;
    CHECK(signal->anchor_valid == 0u);
    CHECK(c->pa09_compare.acquisition_origin_pending == 0u);
    CHECK(c->pa09_compare.acquisition_origin_valid == 0u);

    /* Preserve physical detector holdover but explicitly close P03 bridge
     * acquisition before exercising the legacy signal-derived projection. */
    dsp54_bridge_pa09_probe_acquisition_close(c);
    CHECK(c->pa09_compare.acquisition_origin_valid == 0u);
    CHECK(c->pa09_compare.acquisition_origin_pending == 0u);
    CHECK(c->pa09_compare.live_edge_state == DSP54_PA09_LIVE_EDGE_NONE);

    /* Legacy projection/holdover arithmetic is covered separately at the
     * reducer boundary with an explicitly closed acquisition and seeded
     * physical identity. This fixture owns only physical visible-FIFO and
     * detector-anchor behavior. */
    CHECK(rf->handset.fifo_count == 0u);
    CHECK(c->pa09_compare.phase_queued == 0u);
    CHECK(c->pa09_compare.phase_capture_pending == 0u);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
}

/* The production phase path must arm its autonomous capture from a detector
 * projection, not from a test-populated Dsp54Pa09CompareState.  Run the real
 * c54x_tick clock around the long measured-period wait, then release one
 * physical block at the exact target+32 boundary. */

/* Open P03 acquisition is edge driven: the first physical producer block is
 * hidden while the TEST_HOOKS seam publishes confirmed FCCH evidence, then
 * exactly the edge+residual source window is released to P27/INT0. */
static void pa09_phase_capture_live_child(void)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    CobbaRfOwner owner;
    CobbaRfState *rf;
    CobbaRadioFcchSignal *signal;
    Dsp54Status irq;
    uint32_t generation_before;
    uint64_t edge_qs = 50032u;
    uint64_t target_qs;
    uint16_t channel;

    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_PRIVATE_OBS", "1", 1);
    setenv("DSP54_FCCH_REQUEST_JOIN", "1", 1);
    unsetenv("DSP54_COBBA");
    unsetenv("DSP54_RF_CELLS");
    unsetenv("DSP54_RFMODEL");
    unsetenv("DSP54_IMAGE");
    unsetenv("GSMBRIDGE");
    unsetenv("GSMBRIDGE_DSPRADIO");
    unsetenv("GSMBRIDGE_T51");
    unsetenv("DSP54_RF_SCHEDULE_TRACE");
    unsetenv("DSP54_RF_SCHEDULE_TRACE_MAX");
    unsetenv("DSP54_ROM6_PA09_COMPARE_PROBE");
    unsetenv("DSP54_ROM6_PA09_CADENCE_PROBE");
    unsetenv("DSP54_ROM6_DESCRIPTOR_ORACLE_FIXTURE");
    memset(&g_hot_env, 0, sizeof g_hot_env);
    g_hot_env.init = 1;

    machine_init(&mach, &model_3310);
    c = (Dsp54BridgeCtx *)mach.mad2.dsp_backend;
    CHECK(c != NULL);
    if (!c)
        return;
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    CHECK(c->dsp != NULL);
    if (!c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    c->tick_svc.radio.dsp_image_protocol =
        (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    c->tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
    searchdwell_attach_rf(c, 600u);
    rf = c->tick_svc.radio.rf;
    owner = cobba_rf_owner_from_state(rf);
    CHECK(rf != NULL && cobba_rf_enabled(&owner));
    if (!rf)
        return;
    CHECK(test_deliver_rom6_receiver(c));
    rf->radio.on = 1u;
    rf->handset.rx_enabled = 0u;
    rf->bts_on = 1;
    rf->radio.acquisition.rpf = 5000;
    rf->radio.acquisition.fcch_on = 1;
    rf->radio.acquisition.fcch_step = 2;
    rf->radio.acquisition.fcch_len = 592;
    rf->bts.clock.cycle = 0u;
    rf->bts.clock.qs = 0u;
    rf->bts_emit_qs = 0u;
    rf->bts.cfg.arfcn = 1u;
    rf->bts.cfg.agch_assignment_valid = 1u;
    rf->bts.cfg.agch_tn = 1u;
    rf->bts.cfg.agch_subslot = 0u;
    rf->bts.cfg.agch_tsc = 5u;
    rf->bts.cfg.agch_arfcn = 1u;
    rf->radio.cell_arfcn[0] = 1u;
    rf->radio.cell_dbm[0] = -60;
    rf->radio.ncells = 1;
    rf->handset.synth_arfcn = 1u;
    c->tick_svc.radio.dsp_image_protocol =
        (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    c->requests.pending = 0u;
    c->rf_block_next = UINT64_C(0x12345678);
    c->rf_block_generation = 19u;
    c->sem.host_cycle = 12345u;
    c->sem.rxstream_on = 0u;
    channel = cobba_rf_receiver_channel(&owner);
    CHECK(channel == 1u);

    dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
    CHECK(dsp54_bridge_rf_counter_write_top(&c->rf_frame_counter, 4999u,
                                             0u) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_bridge_rf_counter_write_load(&c->rf_frame_counter, 0u,
                                              0u) == DSP54_RF_COUNTER_OK);
    dsp54_bridge_pa09_probe_configure(c, DSP54_RF_TOPOLOGY_HAGAR);
    cobba_rf_fcch_reset(&rf->radio.acquisition);
    c54x_port_write(c, 0x03u, 0x0105u);
    /* The real guest-arm seam below owns acquisition; P03 alone must not
     * enable the legacy hidden-window lifecycle on selected ROM6. */
    CHECK(c->pa09_compare.acquisition_origin_pending == 0u);
    generation_before = rf->handset.fifo_block_generation;
    dsp54_bridge_pa09_test_confirm_edge_on_next_hidden_feed(edge_qs);
    {
        uint64_t source_qs = 50000u;
        uint64_t cycle = (source_qs + DSP54_PA09_PRODUCER_CADENCE_QS) * 12u;
        Dsp54MachineStamp now = { cycle, cycle };
        c->sem.host_cycle = cycle;
        c->sem.dsp_advanced_cycle = cycle;
        c->tick_svc.clock.rtc_mono = cycle;
        c->tick_svc.clock.dsp_steps = cycle;
        dsp54_bridge_pa09_probe_guest_arm(c, &owner, 1);
        CHECK(dsp54_bridge_pa09_probe_arm(
                  c, (uint16_t)((source_qs + 32u) % 5000u), now, cycle) ==
              DSP54_RF_COUNTER_OK);
        dsp54_interrupt_clear(c->dsp, 16);
        c54x_tick(c, &c->tick_svc);
    }
    signal = &rf->radio.acquisition.fcch_signal;
    CHECK(dsp54_bridge_pa09_test_hidden_feed_count() != 0u);
    CHECK(signal->anchor_valid != 0u);
    edge_qs = signal->anchor_qs;
    CHECK(signal->anchor_source == COBBA_RF_SAMPLE_SOURCE_FIFO);
    CHECK(c->pa09_compare.acquisition_origin_valid != 0u);
    CHECK(c->pa09_compare.acquisition_origin_qs != UINT64_MAX);
    CHECK(c->pa09_compare.acquisition_residual_qs <
          DSP54_PA09_PRODUCER_CADENCE_QS);
    target_qs = edge_qs + c->pa09_compare.acquisition_residual_qs;
    CHECK(c->pa09_compare.phase_target_qs == target_qs);
    CHECK(c->pa09_compare.phase_projected_qs == edge_qs);
    CHECK(c->pa09_compare.phase_capture_pending == 0u);
    CHECK(rf->handset.fifo_block_generation == generation_before + 1u);
    /* The origin block is hidden while the synthetic confirmed edge is
     * published; the future exact edge+residual target stays armed without a
     * speculative FIFO release. */
    CHECK(rf->handset.fifo_count == 0u);
    CHECK(c->pa09_compare.live_edge_state == DSP54_PA09_LIVE_EDGE_ARMED);
    CHECK(c->pa09_compare.phase_queued != 0u);
    CHECK(c->pa09_compare.phase_capture_pending == 0u);
    dsp54_status(c->dsp, &irq);
    CHECK((irq.ifr_known & 1u) != 0u && (irq.ifr & 1u) == 0u);

    /* Let the next programmed compare occur naturally. Its source window is
     * exactly edge+residual; no new PA09 arm may clear the live-edge state. */
    {
        uint64_t cycle = c->pa09_compare.deadline_rtc_mono;
        CHECK(rf->bts.clock.qs == target_qs);
        CHECK(c->pa09_compare.pending != 0u);
        c->sem.host_cycle = cycle;
        c->sem.dsp_advanced_cycle = cycle;
        c->tick_svc.clock.rtc_mono = cycle;
        c->tick_svc.clock.dsp_steps = cycle;
        c54x_tick(c, &c->tick_svc);
    }
    CHECK(rf->handset.fifo_count == DSP54_PA09_PRODUCER_CADENCE_QS);
    CHECK(rf->handset.fifo_src_qs[rf->handset.fifo_head] == target_qs);
    CHECK(rf->handset.fifo_fcch_already_observed[
              rf->handset.fifo_head] == 0u);
    CHECK(rf->handset.fifo_src_arfcn[rf->handset.fifo_head] == channel);
    CHECK(c->pa09_compare.live_edge_state == DSP54_PA09_LIVE_EDGE_NONE);
    CHECK(c->pa09_compare.phase_queued == 0u);
    dsp54_status(c->dsp, &irq);
    CHECK((irq.ifr_known & 1u) != 0u && (irq.ifr & 1u) != 0u);
    for (unsigned i = 0u; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
        (void)c54x_port_read(c, 0x27u);
    CHECK(rf->handset.fifo_count == 0u);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
}

/* The same live-edge owner must interpose on the common scheduled P03
 * producer. Consecutive generations stay invisible until the exact rounded
 * edge+residual producer-lattice block, then P27 consumes it once. */
static void p03_live_edge_scheduled_child(void)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    CobbaRfOwner owner;
    CobbaRfState *rf;
    Dsp54MachineStamp now = { 0 };
    Dsp54Status irq;
    uint64_t source_qs = 50000u;
    uint64_t target_qs = 50064u;
    uint64_t desired_target_qs = 0u;
    FILE *phase_trace = dsp54_test_tmpfile("pa09-physical");
    int phase_trace_stderr = phase_trace ? dup(fileno(stderr)) : -1;
    uint8_t trace_reason_seen[1] = { 0 };
    char trace_line[2048];
    long clean_trace_end = 0;
    int normal_window_continuous = 1;
    int origin_latch_diagnostic_seen = 0;
    unsigned transition_sequence = 0u;
    int trace_state_equivalent = 1;

    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_PRIVATE_OBS", "1", 1);
    setenv("DSP54_FCCH_PHASE_TRACE", "1", 1);
    setenv("DSP54_FCCH_PHASE_TRACE_MAX", "4096", 1);
    unsetenv("DSP54_ROM6_PA09_COMPARE_PROBE");
    unsetenv("DSP54_ROM6_PA09_CADENCE_PROBE");
    unsetenv("DSP54_ROM6_DESCRIPTOR_ORACLE_FIXTURE");
    memset(&g_hot_env, 0, sizeof g_hot_env);
    g_hot_env.init = 1;
    CHECK(phase_trace != NULL && phase_trace_stderr >= 0);
    dsp54_rf_signal_join_fcch_phase_trace_test_reset();
    dsp54_rf_signal_join_fcch_phase_trace_prepare();

    machine_init(&mach, &model_3310);
    c = (Dsp54BridgeCtx *)mach.mad2.dsp_backend;
    CHECK(c != NULL);
    if (!c)
        return;
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    CHECK(c->dsp != NULL);
    if (!c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    c->tick_svc.radio.dsp_image_protocol =
        (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    c->tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
    searchdwell_attach_rf(c, 600u);
    rf = c->tick_svc.radio.rf;
    owner = cobba_rf_owner_from_state(rf);
    CHECK(rf != NULL && cobba_rf_enabled(&owner));
    if (!rf)
        return;
    CHECK(test_deliver_rom6_receiver(c));
    c->sem.rf_sync_generation = 1u;
    rf->radio.on = 1u;
    rf->bts_on = 1;
    rf->radio.acquisition.rpf = 50000;
    rf->radio.acquisition.fcch_on = 1;
    rf->radio.acquisition.fcch_step = 2;
    rf->radio.acquisition.fcch_len = 592;
    rf->bts.clock.cycle = 0u;
    rf->bts.clock.qs = source_qs;
    rf->bts_emit_qs = source_qs;
    rf->bts.cfg.arfcn = 1u;
    rf->handset.synth_arfcn = 1u;
    c->sem.rxstream_on = 0u;
    dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
    CHECK(dsp54_bridge_rf_counter_write_top(
              &c->rf_frame_counter, 4999u, 0u) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_bridge_rf_counter_write_load(
              &c->rf_frame_counter, 0u, 0u) == DSP54_RF_COUNTER_OK);
    dsp54_bridge_pa09_probe_configure(c, DSP54_RF_TOPOLOGY_HAGAR);
    cobba_rf_fcch_reset(&rf->radio.acquisition);
    {
        Dsp54BridgeCtx observer_ctx = { 0 };
        Dsp54Pa09CompareState before;
        observer_ctx.tick_svc = c->tick_svc;
        observer_ctx.pa09_compare.live_edge_state =
            DSP54_PA09_LIVE_EDGE_WAITING;
        observer_ctx.pa09_compare.phase_request_qs = 100u;
        observer_ctx.pa09_compare.phase_request_residual_qs = 7u;
        observer_ctx.pa09_compare.phase_owner_epoch = 1u;
        observer_ctx.pa09_compare.phase_counter_epoch = 1u;
        observer_ctx.pa09_compare.phase_stream_epoch = 1u;
        observer_ctx.pa09_compare.phase_arfcn = 1u;
        before = observer_ctx.pa09_compare;
        setenv("DSP54_FCCH_PHASE_TRACE", "0", 1);
        dsp54_rf_signal_join_fcch_phase_trace_test_reset();
        dsp54_rf_signal_join_fcch_phase_trace_prepare();
        dsp54_bridge_pa09_live_edge_transition_trace(
            &observer_ctx, 1u, 128u, DSP54_PA09_LIVE_EDGE_WAITING,
            DSP54_PA09_LIVE_EDGE_ARMED, 0u, 160u, "equivalence-probe");
        trace_state_equivalent &= memcmp(&before,
            &observer_ctx.pa09_compare, sizeof before) == 0;
        setenv("DSP54_FCCH_PHASE_TRACE", "1", 1);
        dsp54_rf_signal_join_fcch_phase_trace_test_reset();
        dsp54_rf_signal_join_fcch_phase_trace_prepare();
        dsp54_bridge_pa09_live_edge_transition_trace(
            &observer_ctx, 1u, 128u, DSP54_PA09_LIVE_EDGE_WAITING,
            DSP54_PA09_LIVE_EDGE_ARMED, 0u, 160u, "equivalence-probe");
        trace_state_equivalent &= memcmp(&before,
            &observer_ctx.pa09_compare, sizeof before) == 0;
        CHECK(trace_state_equivalent);
        dsp54_rf_signal_join_fcch_phase_trace_test_reset();
        dsp54_rf_signal_join_fcch_phase_trace_prepare();
    }
    if (phase_trace && phase_trace_stderr >= 0)
        CHECK(dup2(fileno(phase_trace), fileno(stderr)) >= 0);
    c54x_port_write(c, 0x03u, 0x0105u);
    dsp54_bridge_rf_block_deadline_set(c, 384u);
    CHECK(ctsi_rx_block_gate_vector(1).active != 0u);
    /* This fixture owns the legacy component explicitly. Native selected
     * ROM6 P03 must continue to leave it disabled. */
    CHECK(c->pa09_compare.acquisition_origin_pending == 0u);
    dsp54_bridge_pa09_probe_acquisition_open(c, &owner);
    CHECK(c->pa09_compare.acquisition_origin_pending != 0u);

    {
        uint64_t current_qs = 0u;
        CHECK(cobba_rf_fcch_source_window_qs(
            &owner, DSP54_PA09_PRODUCER_CADENCE_QS,
            &source_qs, &current_qs));
        target_qs = source_qs + 96u +
            source_qs % rf->radio.acquisition.rpf + 1u;
    }

    /* The desired edge+residual is one qS off the origin lattice, so the
     * armed target must be the next 32-qS producer window. */
    dsp54_bridge_pa09_test_confirm_edge_on_next_hidden_feed(target_qs);
    for (unsigned block = 0u; block < 8u; ++block) {
        now.mono_cycles = 384u + (uint64_t)block * 384u;
        now.dsp_steps = now.mono_cycles;
        ctsi_rx_block_service(now, rf, DSP54_RF_BLOCK_SERVICE_ASYNC);
        if (c->pa09_compare.live_edge_state == DSP54_PA09_LIVE_EDGE_NONE &&
            rf->handset.fifo_count == DSP54_PA09_PRODUCER_CADENCE_QS)
            target_qs = rf->handset.fifo_src_qs[
                rf->handset.fifo_head % RF_FIFO_WORDS];
        if (block == 0u)
            target_qs = c->pa09_compare.phase_target_qs;
        if (block == 0u) {
            desired_target_qs = c->pa09_compare.phase_projected_qs +
                c->pa09_compare.phase_request_residual_qs;
            CHECK(target_qs > desired_target_qs);
            CHECK((target_qs - c->pa09_compare.acquisition_origin_qs) %
                  DSP54_PA09_PRODUCER_CADENCE_QS == 0u);
            CHECK(target_qs - desired_target_qs <
                  DSP54_PA09_PRODUCER_CADENCE_QS);
        }
        if (c->pa09_compare.live_edge_state != DSP54_PA09_LIVE_EDGE_NONE)
            CHECK(c->pa09_compare.live_edge_block_hidden != 0u);
        if (c->pa09_compare.live_edge_state != DSP54_PA09_LIVE_EDGE_NONE)
            CHECK(rf->handset.fifo_count == 0u);
        if (block == 0u)
            CHECK(c->pa09_compare.live_edge_state ==
                  DSP54_PA09_LIVE_EDGE_ARMED);
        if (block == 0u) {
            CHECK(c->pa09_compare.acquisition_origin_valid != 0u);
            CHECK(c->pa09_compare.acquisition_origin_qs == source_qs);
        }
        dsp54_status(c->dsp, &irq);
        if (c->pa09_compare.live_edge_state != DSP54_PA09_LIVE_EDGE_NONE)
            CHECK((irq.ifr_known & 1u) != 0u && (irq.ifr & 1u) == 0u);
        if (c->pa09_compare.live_edge_state == DSP54_PA09_LIVE_EDGE_NONE)
            break;
    }
    CHECK(rf->handset.fifo_count == DSP54_PA09_PRODUCER_CADENCE_QS);
    CHECK(rf->handset.fifo_src_qs[rf->handset.fifo_head] == target_qs);
    CHECK(c->pa09_compare.live_edge_state == DSP54_PA09_LIVE_EDGE_NONE);
    CHECK(c->pa09_compare.live_edge_block_hidden == 0u);
    CHECK(!c->pa09_compare.phase_capture_pending);
    CHECK(!c->pa09_compare.phase_queued);
    dsp54_status(c->dsp, &irq);
    CHECK((irq.ifr_known & 1u) != 0u && (irq.ifr & 1u) != 0u);
    for (unsigned i = 0u; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
        (void)c54x_port_read(c, 0x27u);
    CHECK(rf->handset.fifo_count == 0u);
    clean_trace_end = phase_trace ? ftell(phase_trace) : 0;

    /* Identity, detector reset, and a FIFO production counter fault each
     * invalidate an open P03 owner without releasing or interrupting. */
    for (unsigned failure = 0u; failure < 3u; ++failure) {
        c54x_port_write(c, 0x03u, 0x0104u);
        (void)dsp54_bridge_pa09_probe_acquisition_close(c);
        c54x_port_write(c, 0x03u, 0x0105u);
        CHECK(c->pa09_compare.acquisition_origin_pending == 0u);
        dsp54_bridge_pa09_probe_acquisition_open(c, &owner);
        dsp54_bridge_rf_block_deadline_set(c, now.mono_cycles + 384u);
        now.mono_cycles += 384u;
        now.dsp_steps += 384u;
        ctsi_rx_block_service(now, rf, DSP54_RF_BLOCK_SERVICE_ASYNC);
        CHECK(c->pa09_compare.live_edge_state ==
              DSP54_PA09_LIVE_EDGE_WAITING);
        CHECK(c->pa09_compare.live_edge_block_hidden != 0u);
        CHECK(rf->handset.fifo_count == 0u);
        if (failure == 0u)
            ++rf->radio.acquisition.fcch_signal.counter_epoch;
        else if (failure == 1u)
            ++rf->radio.acquisition.fcch_reset_generation;
        else
            dsp54_bridge_test_rf_fifo_counter_fault(1u);
        dsp54_bridge_rf_block_deadline_set(c, now.mono_cycles + 384u);
        now.mono_cycles += 384u;
        now.dsp_steps += 384u;
        ctsi_rx_block_service(now, rf, DSP54_RF_BLOCK_SERVICE_ASYNC);
        CHECK(c->pa09_compare.live_edge_state ==
              DSP54_PA09_LIVE_EDGE_NONE);
        CHECK(rf->handset.fifo_count == 0u);
        CHECK(c->pa09_compare.live_edge_block_hidden != 0u);
        dsp54_status(c->dsp, &irq);
        CHECK((irq.ifr_known & 1u) != 0u && (irq.ifr & 1u) == 0u);
    }

    if (phase_trace && phase_trace_stderr >= 0)
        CHECK(dup2(phase_trace_stderr, fileno(stderr)) >= 0);
    if (phase_trace_stderr >= 0)
        close(phase_trace_stderr);
    if (phase_trace) {
        rewind(phase_trace);
        while (ftell(phase_trace) < clean_trace_end &&
               fgets(trace_line, sizeof trace_line, phase_trace)) {
            if (strstr(trace_line, "reason=p03-continuity")) {
                normal_window_continuous = 0;
            }
        }
        CHECK(normal_window_continuous);
        rewind(phase_trace);
        while (fgets(trace_line, sizeof trace_line, phase_trace)) {
            if (transition_sequence != 3u &&
                strstr(trace_line, "event=defer-arm") &&
                strstr(trace_line, "reason=wait-open"))
                transition_sequence = 1u;
            else if (transition_sequence == 1u &&
                     strstr(trace_line, "event=defer-arm") &&
                     strstr(trace_line, "reason=arm") &&
                     strstr(trace_line, "status=1") &&
                     strstr(trace_line, "valid=2"))
                transition_sequence = 2u;
            else if (transition_sequence == 2u &&
                     strstr(trace_line, "event=defer-release") &&
                     strstr(trace_line, "reason=exact-release") &&
                     strstr(trace_line, "valid=0"))
                transition_sequence = 3u;
            if (strstr(trace_line, "event=origin-latch") &&
                strstr(trace_line, "status=1") &&
                strstr(trace_line, "phase_q4=264") &&
                strstr(trace_line,
                    "failure=cp=0 acq=0/1/0>0/0/1 trig=2") &&
                strstr(trace_line, "reason=origin-latched"))
                origin_latch_diagnostic_seen = 1;
            if (strstr(trace_line, "reason=exact-release"))
                trace_reason_seen[0] = 1u;
        }
        fclose(phase_trace);
    }
    for (unsigned i = 0u; i < sizeof trace_reason_seen; ++i)
        CHECK(trace_reason_seen[i] != 0u);
    CHECK(origin_latch_diagnostic_seen);
    CHECK(trace_state_equivalent);
    CHECK(transition_sequence == 3u);
    dsp54_rf_signal_join_fcch_phase_trace_test_reset();
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
}

#endif /* diagnostic-only PA09 physical fixtures */

#endif /* TEST_DSP54_BRIDGE_CONTRACTS_PA09_PHYSICAL_H */
