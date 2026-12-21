#ifndef TEST_DSP54_BRIDGE_CONTRACTS_PA09_CONTRACTS_H
#define TEST_DSP54_BRIDGE_CONTRACTS_PA09_CONTRACTS_H
#if defined(DSP54_TEST_HOOKS)
static Dsp54Pa09AcquisitionBlock pa09_acquisition_block(
    uint64_t source_qs, uint16_t source_arfcn, uint32_t fifo_generation);
extern int pa09_acquisition_window_collect(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner,
    const Dsp54Pa09AcquisitionBlock *block,
    const Dsp54Pa09AcquisitionWord *words,
    Dsp54Pa09AcquisitionBlockResult result, uint16_t previous_words);

static int pa09_consumption_replay_case(int complete_coverage,
                                        int stale_identity)
{
    enum { ORIGIN_QS = 7000u, ARFCN = 42u };
    Dsp54BridgeCtx ctx = { 0 };
    CobbaRfState *rf = calloc(1u, sizeof *rf);
    CobbaRfOwner owner;
    CobbaRadio *radio;
    int16_t sch_window[DSP54_PA09_ACQUISITION_WINDOW_WORDS] = { 0 };
    CobbaRadio sch_radio = { .acquisition.sch_capture_armed = 1u };
    CobbaHandset sch_handset = {
        .rx_gain_valid = 1u, .rx_gain_q15 = 32768u
    };
    uint8_t bits[GSM_GMSK_NORMAL_BURST_BITS];
    int16_t wave[336][2];
    int result_active = -1;

    CHECK(rf != NULL);
    if (!rf)
        return -1;
    gsm_sch_burst(12345u, 17u, bits);
    rf_gmsk_laurent_2sps(&sch_radio, &sch_handset, bits, wave);
    for (unsigned n = 0u; n < 336u; ++n) {
        int16_t iq[2] = { wave[n][0], wave[n][1] };
        for (unsigned component = 0u; component < 2u; ++component) {
            int32_t analog = ((int32_t)iq[component] * 16384) >> 15;
            sch_window[56u + 2u * n + component] =
                cobba_rf_adc_scale(&sch_handset, analog);
        }
    }
    rf->radio.init = 1;
    rf->radio.acquisition.rpf = 50000;
    radio = &rf->radio;
    radio->acquisition.fcch_signal.owner_epoch = 7u;
    radio->acquisition.fcch_signal.counter_epoch = 11u;
    radio->acquisition.fcch_signal.detector_ready = 1u;
    radio->acquisition.fcch_reset_generation = 13u;
    rf->handset.synth_arfcn = ARFCN;
    owner = cobba_rf_owner_from_state(rf);
    ctx.tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
    ctx.pa09_compare.mode = DSP54_PA09_PROBE_CADENCE;
    ctx.rf_frame_counter.counter.valid = 1u;
    dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
    if (complete_coverage) {
        CobbaRfPhysicalConsumptionLedger *ledger =
            &radio->acquisition.physical_consumption;
        ledger->first_qs = ORIGIN_QS;
        ledger->last_qs = ORIGIN_QS +
            DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u;
        ledger->owner_epoch = stale_identity ? 6u : 7u;
        ledger->counter_epoch = 11u;
        ledger->stream_epoch = 11u;
        ledger->reset_generation = 13u;
        ledger->source_arfcn = ARFCN;
        ledger->source = COBBA_RF_SAMPLE_SOURCE_FIFO;
        ledger->valid = 1u;
    }
    dsp54_bridge_pa09_test_load_sch_window(
        sch_window, DSP54_PA09_ACQUISITION_WINDOW_WORDS);
    for (unsigned block_index = 0u; block_index < 31u; ++block_index) {
        uint16_t previous = (uint16_t)(block_index * 32u);
        uint64_t source_qs = ORIGIN_QS + previous;
        Dsp54Pa09AcquisitionBlock block = pa09_acquisition_block(
            source_qs, ARFCN, block_index + 1u);
        Dsp54Pa09AcquisitionWord words[32] = { 0 };
        Dsp54Pa09AcquisitionBlockResult block_result;

        block.fifo_count_before = 0u;
        block.fifo_count_after = 32u;
        block_result = dsp54_bridge_pa09_probe_acquisition_block(
            &ctx, &owner, &block);
        CHECK(block_result == (block_index == 0u
            ? DSP54_PA09_ACQUISITION_BLOCK_ORIGIN_LATCHED
            : DSP54_PA09_ACQUISITION_BLOCK_CONTINUED));
        for (unsigned i = 0u; i < 32u; ++i) {
            words[i].source_qs = source_qs + i;
            words[i].source_block = block.fifo_generation;
            words[i].source_arfcn = ARFCN;
            words[i].word = 0u;
            words[i].burst = 'F';
            words[i].lane = (i & 1u) ? 'Q' : 'I';
        }
        CHECK(pa09_acquisition_window_collect(
                  &ctx, &owner, &block, words, block_result, previous) == 1);
    }
    result_active = ctx.pa09_compare.acquisition_replay_active;
    CHECK(ctx.pa09_compare.acquisition_window_count ==
          DSP54_PA09_ACQUISITION_WINDOW_WORDS);
    dsp54_bridge_pa09_test_clear_sch_window();
    free(rf);
    return result_active;
}

static void test_pa09_consumed_window_replay_admission(void)
{
    CHECK(pa09_consumption_replay_case(1, 0) == 0);
    CHECK(pa09_consumption_replay_case(0, 0) == 1);
    CHECK(pa09_consumption_replay_case(1, 1) == 1);
}
#endif
#if defined(C54X_DIAGNOSTIC_BUILD) && C54X_DIAGNOSTIC_BUILD && \
    !defined(__EMSCRIPTEN__)
/* Exercise the actual frame executor in a fresh process: topology-owned PA09
 * cadence owns sample INT0, and frame time alone cannot invent a block edge. */
static void pa09_frame_int0_owner_child(int block_owner)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    DspTickServices tick;
    Dsp54Status irq;
    CobbaRfState *rf;
    uint64_t frame_deadline, compare_deadline;
    uint32_t fifo_generation;

    setenv("DSP54_COSIM", "1", 1);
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
    if (block_owner) {
        searchdwell_attach_rf(c, 600u);
        CHECK(test_deliver_rom6_receiver(c));
    }
    rf = c->tick_svc.radio.rf;
    c->dsp_run = 1;
    c->sem.host_cycle = 0u;
    c->sem.dsp_advanced_cycle = 0u;
    timed_output_test_clock(c, 0u);
    tick = c->tick_svc;
    if (block_owner) {
        c54x_port_write(c, 0x03u, 0x0105u);
    } else {
        /* Zero is an inclusive top. The frame cadence must observe the
         * same one-tick period as the counter, even with no receiver. */
        c54x_port_write(c, 0x0Eu, 0u);
        c54x_port_write(c, 0x0Du, 0u);
        c54x_tick(c, &tick);
        CHECK(c->frame_tick_next == 12u);
    }
    c54x_port_write(c, 0x0Eu, 99u);
    c54x_port_write(c, 0x0Du, 0u);
    dsp54_interrupt_clear(c->dsp, 16);
    c54x_tick(c, &tick);
    CHECK(c->frame_tick_next == 1200u);
    if (!block_owner) {
        /* Neither radio port is configured. The counter still runs.
         * Program P04 alone for the positive control on the next frame. */
        CHECK(!c->port3_latch && !c->port4_latch);
        for (unsigned configured = 0; configured <= 1; ++configured) {
            if (configured)
                c54x_port_write(c, 0x04u, 0x0834u);
            frame_deadline = c->frame_tick_next;
            c->sem.host_cycle = c->sem.dsp_advanced_cycle = frame_deadline;
            tick.clock.rtc_mono = tick.clock.dsp_steps = frame_deadline;
            c54x_tick(c, &tick);
            CHECK(c->frame_tick_next == frame_deadline + 1200u);
            dsp54_status(c->dsp, &irq);
            CHECK((irq.ifr_known & 1u) && (irq.ifr & 1u) == configured);
        }
        mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
        return;
    }
    /* Both reloads select the long clock. The first deadline stays put,
     * then the new period applies. PA09 is between those two edges. */
    c54x_port_write(c, 0x0Eu, 4999u);
    c54x_port_write(c, 0x09u, 1000u);
    CHECK(c->pa09_compare.mode == DSP54_PA09_PROBE_CADENCE);
    CHECK(c->pa09_compare.pending != 0u);
    compare_deadline = c->pa09_compare.deadline_rtc_mono;
    tick = c->tick_svc;
    dsp54_interrupt_clear(c->dsp, 16);
    c54x_tick(c, &tick); /* Arm the real frame executor, without CPU time. */
    frame_deadline = c->frame_tick_next;
    CHECK(frame_deadline == 1200u);
    CHECK(compare_deadline == 12000u);
    fifo_generation = rf->handset.fifo_block_generation;

    /* No sample opportunity is due. Frame time still rolls forward, but
     * the independent frame must not post a second block-ready interrupt. */
    c->sem.host_cycle = frame_deadline;
    c->sem.dsp_advanced_cycle = frame_deadline;
    tick.clock.rtc_mono = frame_deadline;
    tick.clock.dsp_steps = frame_deadline;
    c54x_tick(c, &tick);
    CHECK(c->frame_tick_next == frame_deadline + 60000u);
    CHECK(rf->handset.fifo_count == 0u);
    CHECK(rf->handset.fifo_block_generation == fifo_generation);
    CHECK(c->pa09_compare.deadline_rtc_mono == compare_deadline);
    CHECK(c->pa09_compare.opportunity_index == 0u);
    dsp54_status(c->dsp, &irq);
    CHECK((irq.ifr_known & 1u) != 0u && (irq.ifr & 1u) == 0u);

    /* Cancel only the producer; keep RX/frame execution enabled. A real
     * frame expiry still advances time but cannot invent a block IRQ. */
    dsp54_bridge_pa09_probe_cancel(c,
        (Dsp54MachineStamp){ frame_deadline, frame_deadline }, frame_deadline,
        DSP54_PA09_CANCEL_COUNTER_INVALID);
    CHECK(c->pa09_compare.pending == 0u && c->pa09_compare.inflight == 0u);
    frame_deadline = c->frame_tick_next;
    c->sem.host_cycle = frame_deadline;
    c->sem.dsp_advanced_cycle = frame_deadline;
    tick.clock.rtc_mono = frame_deadline;
    tick.clock.dsp_steps = frame_deadline;
    c54x_tick(c, &tick);
    CHECK(c->frame_tick_next == frame_deadline + 60000u);
    CHECK(rf->handset.fifo_count == 0u);
    CHECK(rf->handset.fifo_block_generation == fifo_generation);
    dsp54_status(c->dsp, &irq);
    CHECK((irq.ifr_known & 1u) != 0u && (irq.ifr & 1u) == 0u);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
}
#endif

static void test_pa09_phase_defer_fixture(void)
{
    Dsp54BridgeCtx ctx = { 0 };
    CobbaRfPhaseProjection projection = {
        .status = COBBA_RF_PHASE_VALID, .valid = 1u
    };

    /* A measured midpoint must not discard the first future opportunity.  The
     * ordinary attempts around it still complete as contiguous 32-word
     * producer blocks; only the final residual is held for exact release. */
    {
        Dsp54BridgeCtx queued = { 0 };
        CobbaRfPhaseProjection first = {
            .status = COBBA_RF_PHASE_VALID, .valid = 1u,
            .projected_qs = 7495000u, .delta_qs = -5000
        };
        CobbaRfPhaseProjection midpoint = {
            .status = COBBA_RF_PHASE_AMBIGUOUS, .valid = 0u
        };
        CobbaRfPhaseProjection final = {
            .status = COBBA_RF_PHASE_VALID, .valid = 1u,
            .projected_qs = 7545000u, .delta_qs = 8
        };
        Dsp54RfProducerResult block = {
            .status = DSP54_RF_PROBE_PRODUCED, .produced_words = 32u
        };

        queued.pa09_compare.inflight = 1u;
        CHECK(!dsp54_bridge_pa09_probe_phase_defer_until(
            &queued, 7500000u, &first, 50000u, 7595000u,
            7u, 11u, 13u, 1u));
        CHECK(dsp54_bridge_pa09_probe_phase_queued(&queued));
        CHECK(queued.pa09_compare.phase_target_qs == 7545000u);
        dsp54_bridge_pa09_probe_finish(
            &queued, (Dsp54MachineStamp){ 7500000u, 7500000u },
            7500000u, block);
        CHECK(!queued.pa09_compare.inflight);
        CHECK(dsp54_bridge_pa09_probe_phase_queued(&queued));

        queued.pa09_compare.inflight = 1u;
        CHECK(!dsp54_bridge_pa09_probe_phase_defer_until(
            &queued, 7520000u, &midpoint, 50000u, 7595000u,
            7u, 11u, 13u, 1u));
        CHECK(dsp54_bridge_pa09_probe_phase_queued(&queued));
        CHECK(queued.pa09_compare.phase_target_qs == 7545000u);
        CHECK(queued.pa09_compare.phase_delta_qs == -5000);
        dsp54_bridge_pa09_probe_finish(
            &queued, (Dsp54MachineStamp){ 7520000u, 7520000u },
            7520000u, block);
        CHECK(!queued.pa09_compare.inflight);
        CHECK(dsp54_bridge_pa09_probe_phase_queued(&queued));

        queued.pa09_compare.inflight = 1u;
        CHECK(dsp54_bridge_pa09_probe_phase_defer_until(
            &queued, 7544992u, &final, 50000u, 7595000u,
            7u, 11u, 13u, 1u));
        CHECK(dsp54_bridge_pa09_probe_phase_deferred(&queued));
        CHECK(!dsp54_bridge_pa09_probe_phase_ready(
            &queued, 7544999u, 7u, 11u, 13u, 1u));
        CHECK(dsp54_bridge_pa09_probe_phase_ready(
            &queued, 7545000u, 7u, 11u, 13u, 1u));
        CHECK(!dsp54_bridge_pa09_probe_phase_queued(&queued));
        CHECK(!dsp54_bridge_pa09_probe_phase_deferred(&queued));
        dsp54_bridge_pa09_probe_finish(
            &queued, (Dsp54MachineStamp){ 7545000u, 7545000u },
            7545000u, block);
        CHECK(!queued.pa09_compare.inflight);
    }

    /* Invalid projections leave the ordinary PA09 attempt untouched.  Exact
     * equality is different: the strict-future contract queues the next
     * measured lattice member instead of treating the current member as a
     * release opportunity. */
    ctx.pa09_compare.inflight = 1u;
    projection.projected_qs = 100000u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer(
        &ctx, 100000u, &projection, 0u, 7u, 11u, 13u, 1u));
    CHECK(!dsp54_bridge_pa09_probe_phase_queued(&ctx));
    CHECK(!dsp54_bridge_pa09_probe_phase_deferred(&ctx));
    CHECK(!dsp54_bridge_pa09_probe_phase_defer(
        &ctx, 100000u, &projection, 50000u, 7u, 11u, 13u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_queued(&ctx));
    CHECK(ctx.pa09_compare.phase_target_qs == 150000u);
    CHECK(!dsp54_bridge_pa09_probe_phase_deferred(&ctx));
    dsp54_bridge_pa09_probe_phase_invalidate(&ctx);
    ctx.pa09_compare.inflight = 1u;

    /* A far future projection is queued, while this inflight attempt remains
     * ordinary and may complete producer -> INT0 -> finish. */
    projection.projected_qs = 105000u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer(
        &ctx, 100000u, &projection, 50000u, 7u, 11u, 13u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_queued(&ctx));
    CHECK(!dsp54_bridge_pa09_probe_phase_deferred(&ctx));
    CHECK(ctx.pa09_compare.phase_delta_qs == 5000);
    CHECK(ctx.pa09_compare.phase_target_qs == 105000u);

    /* The ordinary producer -> INT0 -> finish path retires only this due;
     * the far opportunity remains queued for a later cadence. */
    dsp54_bridge_pa09_probe_finish(
        &ctx, (Dsp54MachineStamp){ 100000u, 100000u }, 100000u,
        (Dsp54RfProducerResult){ .status = DSP54_RF_PROBE_PRODUCED,
                                 .produced_words = 32u });
    CHECK(!ctx.pa09_compare.inflight);
    CHECK(dsp54_bridge_pa09_probe_phase_queued(&ctx));
    CHECK(!dsp54_bridge_pa09_probe_phase_deferred(&ctx));

    /* Intermediate normal opportunities preserve the same target. */
    ctx.pa09_compare.inflight = 1u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer(
        &ctx, 100100u, &projection, 50000u, 7u, 11u, 13u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_queued(&ctx));
    CHECK(ctx.pa09_compare.phase_target_qs == 105000u);

    /* Only the residual part of one 32-qS producer cadence may hold the
     * inflight compare. Exact release clears the queued opportunity. */
    projection.projected_qs = 100000u;
    CHECK(dsp54_bridge_pa09_probe_phase_defer(
        &ctx, 104980u, &projection, 50000u, 7u, 11u, 13u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_deferred(&ctx));
    CHECK(!dsp54_bridge_pa09_probe_phase_ready(
        &ctx, 104999u, 7u, 11u, 13u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_ready(
        &ctx, 105000u, 7u, 11u, 13u, 1u));
    CHECK(!dsp54_bridge_pa09_probe_phase_queued(&ctx));
    CHECK(!dsp54_bridge_pa09_probe_phase_deferred(&ctx));

    /* A late request's negative delta cannot rewind: queue the next measured
     * lattice member and let intermediate attempts complete normally. */
    ctx.pa09_compare.inflight = 1u;
    projection.projected_qs = 100000u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer(
        &ctx, 105000u, &projection, 50000u, 7u, 11u, 13u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_queued(&ctx));
    CHECK(!dsp54_bridge_pa09_probe_phase_deferred(&ctx));
    CHECK(ctx.pa09_compare.phase_delta_qs == -5000);
    CHECK(ctx.pa09_compare.phase_target_qs == 150000u);

    ctx.pa09_compare.inflight = 0u;
    ctx.pa09_compare.inflight = 1u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer(
        &ctx, 110000u, &projection, 50000u, 7u, 11u, 13u, 1u));
    CHECK(ctx.pa09_compare.phase_target_qs == 150000u);
    CHECK(!dsp54_bridge_pa09_probe_phase_deferred(&ctx));

    /* At exact equality the current ordinary attempt is the queued one. */
    CHECK(!dsp54_bridge_pa09_probe_phase_defer(
        &ctx, 150000u, &projection, 50000u, 7u, 11u, 13u, 1u));
    CHECK(!dsp54_bridge_pa09_probe_phase_queued(&ctx));

    /* A new stable stream epoch invalidates the queued physical candidate. */
    ctx.pa09_compare.inflight = 1u;
    projection.projected_qs = 105000u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer(
        &ctx, 100000u, &projection, 50000u, 7u, 11u, 13u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_queued(&ctx));
    ctx.pa09_compare.inflight = 1u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer(
        &ctx, 100001u, &projection, 50000u, 7u, 11u, 14u, 1u));
    CHECK(!dsp54_bridge_pa09_probe_phase_queued(&ctx));
    CHECK(!dsp54_bridge_pa09_probe_phase_deferred(&ctx));

    /* Owner, counter, ARFCN, and measured-period/source changes all retire a
     * queued candidate before the new due attempt can run normally. */
    {
        const uint64_t owners[] = { 8u, 7u, 7u, 7u };
        const uint32_t counters[] = { 11u, 12u, 11u, 11u };
        const uint32_t streams[] = { 13u, 13u, 13u, 13u };
        const uint16_t arfcns[] = { 1u, 1u, 2u, 1u };
        const uint64_t periods[] = { 50000u, 50000u, 50000u, 60000u };
        unsigned i;

        for (i = 0u; i < sizeof owners / sizeof owners[0]; ++i) {
            ctx.pa09_compare.inflight = 1u;
            projection.projected_qs = 105000u;
            CHECK(!dsp54_bridge_pa09_probe_phase_defer(
                &ctx, 100000u, &projection, 50000u,
                7u, 11u, 13u, 1u));
            CHECK(dsp54_bridge_pa09_probe_phase_queued(&ctx));
            ctx.pa09_compare.inflight = 1u;
            CHECK(!dsp54_bridge_pa09_probe_phase_defer(
                &ctx, 100001u, &projection, periods[i], owners[i],
                counters[i], streams[i], arfcns[i]));
            CHECK(!dsp54_bridge_pa09_probe_phase_queued(&ctx));
            CHECK(!dsp54_bridge_pa09_probe_phase_deferred(&ctx));
        }
    }

    /* A bounded hold that genuinely misses its coordinate rolls the target by
     * one measured period, releases this attempt, and preserves the queue. */
    ctx.pa09_compare.inflight = 1u;
    CHECK(dsp54_bridge_pa09_probe_phase_defer(
        &ctx, 104980u, &projection, 50000u, 7u, 11u, 13u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_deferred(&ctx));
    CHECK(dsp54_bridge_pa09_probe_phase_ready(
        &ctx, 105001u, 7u, 11u, 13u, 1u));
    CHECK(!dsp54_bridge_pa09_probe_phase_deferred(&ctx));
    CHECK(dsp54_bridge_pa09_probe_phase_queued(&ctx));
    CHECK(ctx.pa09_compare.phase_target_qs == 155000u);

    /* Expiry fails closed before a target can be queued. */
    dsp54_bridge_pa09_probe_phase_invalidate(&ctx);
    ctx.pa09_compare.inflight = 1u;
    projection.projected_qs = 105000u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer_until(
        &ctx, 100000u, &projection, 50000u, 104999u,
        7u, 11u, 13u, 1u));
    CHECK(!dsp54_bridge_pa09_probe_phase_queued(&ctx));

    /* A queued target that reaches anchor expiry is retired.  Queue it far
     * enough ahead on the ordinary path, then enter the bounded residual
     * window before asking the ready reducer to observe expiry. */
    CHECK(!dsp54_bridge_pa09_probe_phase_defer_until(
        &ctx, 100000u, &projection, 50000u, 160000u,
        7u, 11u, 13u, 1u));
    projection.projected_qs = 100000u;
    CHECK(dsp54_bridge_pa09_probe_phase_defer_until(
        &ctx, 154980u, &projection, 50000u, 160000u,
        7u, 11u, 13u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_deferred(&ctx));
    CHECK(dsp54_bridge_pa09_probe_phase_ready(
        &ctx, 160001u, 7u, 11u, 13u, 1u));
    CHECK(!dsp54_bridge_pa09_probe_phase_queued(&ctx));

    /* Non-valid projection statuses, signed-delta overflow, and next-period
     * target overflow all retire a stale queue and leave ordinary PA09 due. */
    ctx.pa09_compare.inflight = 1u;
    projection.status = COBBA_RF_PHASE_STALE;
    projection.valid = 0u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer(
        &ctx, 100000u, &projection, 50000u, 7u, 11u, 13u, 1u));
    projection.status = COBBA_RF_PHASE_VALID;
    projection.valid = 1u;
    projection.projected_qs = UINT64_MAX;
    ctx.pa09_compare.inflight = 1u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer(
        &ctx, 0u, &projection, 1u, 7u, 11u, 13u, 1u));
    projection.projected_qs = UINT64_MAX - 1u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer(
        &ctx, UINT64_MAX, &projection, 2u, 7u, 11u, 13u, 1u));
    projection.status = COBBA_RF_PHASE_VALID;
    projection.valid = 1u;
    projection.projected_qs = 105000u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer(
        &ctx, 100000u, &projection, 50000u, 7u, 11u, 13u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_queued(&ctx));
    dsp54_bridge_pa09_probe_phase_invalidate(&ctx);
    CHECK(!dsp54_bridge_pa09_probe_phase_queued(&ctx));
    CHECK(!dsp54_bridge_pa09_probe_phase_deferred(&ctx));
}

/* Legacy projection/holdover reducer coverage is intentionally independent
 * of a live P03 origin. The caller closes acquisition, then supplies the
 * validated physical identity and projection that the legacy reducer keeps
 * across an ambiguous midpoint. */
static void test_pa09_phase_defer_closed_holdover_fixture(void)
{
    Dsp54BridgeCtx ctx = { 0 };
    CobbaRfPhaseProjection projection = {
        .status = COBBA_RF_PHASE_VALID, .valid = 1u,
        .projected_qs = 100000u, .delta_qs = 0
    };
    Dsp54RfProducerResult ordinary = {
        .status = DSP54_RF_PROBE_PRODUCED, .produced_words = 32u
    };

    dsp54_bridge_pa09_probe_acquisition_close(&ctx);
    CHECK(ctx.pa09_compare.acquisition_origin_pending == 0u);
    CHECK(ctx.pa09_compare.acquisition_origin_valid == 0u);
    CHECK(ctx.pa09_compare.live_edge_state == DSP54_PA09_LIVE_EDGE_NONE);

    ctx.pa09_compare.inflight = 1u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer_until(
        &ctx, 100000u, &projection, 50000u, 200000u,
        7u, 11u, 13u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_queued(&ctx));
    CHECK(ctx.pa09_compare.phase_request_qs == 100000u);
    CHECK(ctx.pa09_compare.phase_projected_qs == 100000u);
    CHECK(ctx.pa09_compare.phase_target_qs == 150000u);
    CHECK(ctx.pa09_compare.phase_valid_until_qs == 200000u);
    CHECK(ctx.pa09_compare.phase_owner_epoch == 7u);
    CHECK(ctx.pa09_compare.phase_counter_epoch == 11u);
    CHECK(ctx.pa09_compare.phase_stream_epoch == 13u);
    dsp54_bridge_pa09_probe_finish(
        &ctx, (Dsp54MachineStamp){ 100000u, 100000u }, 100000u, ordinary);
    CHECK(!ctx.pa09_compare.inflight);
    CHECK(dsp54_bridge_pa09_probe_phase_queued(&ctx));

    projection.status = COBBA_RF_PHASE_AMBIGUOUS;
    projection.valid = 0u;
    ctx.pa09_compare.inflight = 1u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer_until(
        &ctx, 125000u, &projection, 50000u, 200000u,
        7u, 11u, 13u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_queued(&ctx));
    CHECK(ctx.pa09_compare.phase_target_qs == 150000u);
    dsp54_bridge_pa09_probe_finish(
        &ctx, (Dsp54MachineStamp){ 125000u, 125000u }, 125000u, ordinary);

    projection.status = COBBA_RF_PHASE_VALID;
    projection.valid = 1u;
    projection.projected_qs = 150000u;
    projection.delta_qs = 0;
    ctx.pa09_compare.inflight = 1u;
    CHECK(!dsp54_bridge_pa09_probe_phase_defer_until(
        &ctx, 150000u, &projection, 50000u, 200000u,
        7u, 11u, 13u, 1u));
    CHECK(!dsp54_bridge_pa09_probe_phase_queued(&ctx));
    CHECK(!dsp54_bridge_pa09_probe_phase_deferred(&ctx));
}

static void test_pa09_live_edge_target_fixture(void)
{
    Dsp54BridgeCtx ctx = { 0 };
    uint64_t reachable_target = 0u;

    CHECK(!dsp54_bridge_pa09_probe_phase_arm_live_edge(
        &ctx, 100u, 7u, 99u, 50000u, 120u, 1000u, 7u, 11u, 13u, 17u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_arm_live_edge(
        &ctx, 100u, 7u, 120u, 50000u, 120u, 1000u, 7u, 11u, 13u, 17u, 1u));
    CHECK(ctx.pa09_compare.live_edge_state == DSP54_PA09_LIVE_EDGE_ARMED);
    CHECK(ctx.pa09_compare.phase_target_qs == 132u);
    CHECK(ctx.pa09_compare.phase_request_residual_qs == 7u);
    CHECK(!dsp54_bridge_pa09_probe_phase_ready(
        &ctx, 131u, 7u, 11u, 13u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_ready(
        &ctx, 132u, 7u, 11u, 13u, 1u));
    CHECK(!ctx.pa09_compare.phase_queued);

    /* A request-aligned value remains unchanged; otherwise round up to the
     * next 32-qS source window while preserving the origin's residue. */
    CHECK(dsp54_bridge_pa09_probe_phase_arm_live_edge(
        &ctx, 100u, 12u, 120u, 50000u, 120u, 1000u, 7u, 11u, 13u, 17u, 1u));
    CHECK(ctx.pa09_compare.phase_target_qs == 132u);
    CHECK(dsp54_bridge_pa09_probe_phase_arm_live_edge(
        &ctx, 100u, 1u, 100u, 50000u, 100u, 1000u, 7u, 11u, 13u, 17u, 1u));
    CHECK(ctx.pa09_compare.phase_target_qs == 132u); /* offset 1 */
    CHECK(dsp54_bridge_pa09_probe_phase_arm_live_edge(
        &ctx, 100u, 11u, 120u, 50000u, 120u, 1000u, 7u, 11u, 13u, 17u, 1u));
    CHECK(ctx.pa09_compare.phase_target_qs == 132u); /* offset 31 */

    CHECK(dsp54_bridge_pa09_probe_phase_arm_live_edge(
        &ctx, 6989700u, 4700u, 7240000u, 50000u, 7240000u, 7340000u,
        7u, 11u, 13u, 17u, 1u));
    CHECK(ctx.pa09_compare.phase_target_qs == 7244708u);
    CHECK(!dsp54_bridge_pa09_probe_phase_ready(
        &ctx, 7244700u, 7u, 11u, 13u, 1u));
    CHECK(ctx.pa09_compare.live_edge_state == DSP54_PA09_LIVE_EDGE_ARMED);
    CHECK(ctx.pa09_compare.phase_target_qs == 7244708u);
    CHECK(dsp54_bridge_pa09_probe_phase_ready(
        &ctx, 7244708u, 7u, 11u, 13u, 1u));
    CHECK(dsp54_bridge_pa09_probe_phase_arm_live_edge(
        &ctx, 8219706u, 4706u, 8260000u, 50000u, 8260000u, 8360000u,
        7u, 11u, 13u, 17u, 1u));
    CHECK(ctx.pa09_compare.phase_target_qs == 8264730u);

    CHECK(dsp54_bridge_pa09_live_edge_reachable_target(
        6170682u, 6320000u, 3u, 50000u, 6320698u, 6420000u,
        &reachable_target));
    CHECK(reachable_target == 6370010u);
    CHECK(dsp54_bridge_pa09_probe_phase_arm_live_edge(
        &ctx, 6170682u, 3u, 6320000u, 50000u,
        6320698u, 6420000u, 7u, 11u, 13u, 17u, 1u));
    CHECK(ctx.pa09_compare.phase_target_qs == 6370010u);
    CHECK(ctx.pa09_compare.phase_period_qs == 50000u);
    CHECK(dsp54_bridge_pa09_live_edge_reachable_target(
        6989700u, 7240000u, 4700u, 50000u, 7290000u, 7340000u,
        &reachable_target));
    CHECK(reachable_target == 7294724u);
    CHECK(!dsp54_bridge_pa09_live_edge_reachable_target(
        6170682u, 6320000u, 3u, 50000u, 6321000u, 6321500u,
        &reachable_target));
    CHECK(!dsp54_bridge_pa09_live_edge_reachable_target(
        UINT64_MAX - 100u, UINT64_MAX - 50u, 100u, 50000u,
        UINT64_MAX - 50u, UINT64_MAX, &reachable_target));

    CHECK(dsp54_bridge_pa09_probe_phase_arm_live_edge(
        &ctx, 100u, 7u, 120u, 50000u, 120u, 132u,
        7u, 11u, 13u, 17u, 1u));
    CHECK(ctx.pa09_compare.phase_target_qs == 132u);
    CHECK(!dsp54_bridge_pa09_probe_phase_arm_live_edge(
        &ctx, 100u, 7u, 120u, 50000u, 120u, 131u,
        7u, 11u, 13u, 17u, 1u));
    CHECK(!dsp54_bridge_pa09_probe_phase_arm_live_edge(
        &ctx, 100u, 7u, 120u, 50000u, 133u, 1000u,
        7u, 11u, 13u, 17u, 1u));
    CHECK(!dsp54_bridge_pa09_probe_phase_arm_live_edge(
        &ctx, 100u, 0u, 99u, 50000u, 100u, 1000u,
        7u, 11u, 13u, 17u, 1u));
    CHECK(!dsp54_bridge_pa09_probe_phase_arm_live_edge(
        &ctx, UINT64_MAX - 31u, 1u, UINT64_MAX - 2u,
        50000u, UINT64_MAX - 2u, UINT64_MAX,
        7u, 11u, 13u, 17u, 1u));

    CHECK(!dsp54_bridge_pa09_probe_phase_ready(
        &ctx, 120u, 8u, 11u, 13u, 1u));
    CHECK(!ctx.pa09_compare.phase_queued);
    CHECK(!dsp54_bridge_pa09_probe_phase_arm_live_edge(
        &ctx, UINT64_MAX - 2u, 7u, UINT64_MAX - 1u,
        50000u, UINT64_MAX - 1u, UINT64_MAX,
        7u, 11u, 13u, 17u, 1u));
}

static Dsp54Pa09AcquisitionBlock pa09_acquisition_block(
    uint64_t source_qs, uint16_t source_arfcn, uint32_t fifo_generation)
{
    Dsp54Pa09AcquisitionBlock block;

    memset(&block, 0, sizeof block);
    block.source_qs = source_qs;
    block.source_arfcn = source_arfcn;
    block.fifo_generation = fifo_generation;
    block.fifo_count_after = DSP54_PA09_PRODUCER_CADENCE_QS;
    block.trigger = DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE;
    block.physical = 1u;
    block.source_type = COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO;
    return block;
}

static void test_pa09_phase_lift_contract(void)
{
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    uint64_t target = 0u;
    CobbaRfFcchPhaseQueryFailure lift_failure =
        COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NONE;
    CobbaRfPhaseProjection projection = {
        .status = COBBA_RF_PHASE_VALID, .valid = 1u,
        .projected_qs = 7546544u, .delta_qs = 0, .residual_qs = 123,
    };

    CHECK(dsp54_bridge_test_pa09_phase_lift_to_window(
        &projection, 7546544u, 7000000u, 7596608u, 50000u,
        UINT64_MAX, &target, &lift_failure));
    CHECK(target == 7646544u && projection.projected_qs == target);
    CHECK(projection.residual_qs == 123);
    projection.projected_qs = 7596608u;
    projection.delta_qs = 0;
    CHECK(dsp54_bridge_test_pa09_phase_lift_to_window(
        &projection, 7546544u, 7000000u, 7596608u, 50000u,
        UINT64_MAX, &target, &lift_failure));
    CHECK(target == 7596608u);
    projection.projected_qs = 100u;
    CHECK(dsp54_bridge_test_pa09_phase_lift_to_window(
        &projection, 100u, 100u, 100u, 50u, UINT64_MAX, &target,
        &lift_failure));
    CHECK(target == 100u);
    projection.projected_qs = 100u;
    CHECK(dsp54_bridge_test_pa09_phase_lift_to_window(
        &projection, 100u, 100u, 101u, 50u, UINT64_MAX, &target,
        &lift_failure));
    CHECK(target == 150u);
    projection.projected_qs = 100u;
    CHECK(!dsp54_bridge_test_pa09_phase_lift_to_window(
        &projection, 100u, 100u, 99u, 50u, UINT64_MAX, &target,
        &lift_failure));
    projection.projected_qs = UINT64_MAX - 10u;
    CHECK(!dsp54_bridge_test_pa09_phase_lift_to_window(
        &projection, 0u, 1u, UINT64_MAX - 1u, 20u,
        UINT64_MAX, &target, &lift_failure));
    CHECK(lift_failure == COBBA_RF_FCCH_PHASE_QUERY_FAILURE_OVERFLOW);
    CHECK(target == 0u);
    projection.projected_qs = 100u;
    projection.projected_qs = 100u;
    CHECK(!dsp54_bridge_test_pa09_phase_lift_to_window(
        &projection, 100u, 50u, 201u, 50u, 249u, &target,
        &lift_failure));
    CHECK(target == 250u);
    CHECK(lift_failure == COBBA_RF_FCCH_PHASE_QUERY_FAILURE_VALIDITY_EXPIRY);
    projection.projected_qs = 100u;
    CHECK(dsp54_bridge_test_pa09_phase_lift_to_window(
        &projection, 100u, 50u, 201u, 50u, 250u, &target,
        &lift_failure));
    CHECK(target == 250u);
    CHECK(!dsp54_bridge_test_pa09_phase_lift_to_window(
        &projection, 100u, 50u, 201u, 0u, UINT64_MAX, &target,
        &lift_failure));
    CHECK(lift_failure == COBBA_RF_FCCH_PHASE_QUERY_FAILURE_PERIOD);
    projection.projected_qs = 8314544u;
    CHECK(!dsp54_bridge_test_pa09_phase_lift_to_window(
        &projection, 8314544u, 8200000u, 8364544u, 50000u,
        8360000u, &target, &lift_failure));
    CHECK(target == 8364544u);
    CHECK(lift_failure == COBBA_RF_FCCH_PHASE_QUERY_FAILURE_VALIDITY_EXPIRY);
#endif
}

static void test_pa09_acquisition_origin_contract(void)
{
    Dsp54BridgeCtx ctx = { 0 };
    CobbaRfState *rf = calloc(1u, sizeof *rf);
    CobbaRfOwner owner;
    uint64_t origin, owner_epoch;
    uint32_t counter_epoch, stream_epoch;
    uint16_t arfcn;

    CHECK(rf != NULL);
    if (!rf)
        return;

    /* Keep this fixture on the same topology-owned scheduler seam as P03.
     * The owner is deliberately a real narrowed RF view, not a fabricated
     * phase or source cursor. */
    ctx.tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
    ctx.pa09_compare.mode = DSP54_PA09_PROBE_CADENCE;
    ctx.rf_frame_counter.counter.valid = 1u;
    rf->radio.init = 1;
    rf->observer.tx_trace_init = 1;
    rf->radio.acquisition.rpf = 5000;
    rf->radio.acquisition.fcch_signal.detector_ready = 1u;
    rf->radio.acquisition.fcch_signal.owner_epoch = 7u;
    rf->radio.acquisition.fcch_signal.counter_epoch = 11u;
    rf->handset.synth_arfcn = 1u;
    owner = cobba_rf_owner_from_state(rf);

    dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
    CHECK(ctx.pa09_compare.acquisition_origin_pending);
    CHECK(!ctx.pa09_compare.acquisition_origin_valid);
    CHECK(!dsp54_bridge_pa09_probe_acquisition_origin(
        &ctx, &origin, &owner_epoch, &counter_epoch, &stream_epoch,
        &arfcn));

    /* The first ordinary block is authoritative even when it crosses the
     * frame boundary 4999->5000.  Its residual must not be recomputed from a
     * later moving 32-qS source cursor. */
    {
        Dsp54Pa09AcquisitionBlock block =
            pa09_acquisition_block(4999u, 1u, 1u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
    }
    CHECK(dsp54_bridge_pa09_probe_acquisition_origin(
        &ctx, &origin, &owner_epoch, &counter_epoch, &stream_epoch, &arfcn));
    CHECK(origin == 4999u &&
          ctx.pa09_compare.acquisition_residual_qs == 4999u);
    CHECK(owner_epoch == 7u && counter_epoch == 11u &&
          stream_epoch == 11u && arfcn == 1u);

    CHECK(ctx.pa09_compare.acquisition_words ==
          DSP54_PA09_PRODUCER_CADENCE_QS);
    for (unsigned i = 1u; i < 4u; ++i) {
        Dsp54Pa09AcquisitionBlock block = pa09_acquisition_block(
            4999u + (uint64_t)i * DSP54_PA09_PRODUCER_CADENCE_QS,
            1u, 1u + i);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        CHECK(ctx.pa09_compare.acquisition_words ==
              (i + 1u) * DSP54_PA09_PRODUCER_CADENCE_QS);
        CHECK(!ctx.pa09_compare.acquisition_complete);
    }
    for (unsigned i = 4u; i < 31u; ++i) {
        Dsp54Pa09AcquisitionBlock block = pa09_acquisition_block(
            4999u + (uint64_t)i * DSP54_PA09_PRODUCER_CADENCE_QS,
            1u, 1u + i);
        block.fifo_count_before = 0u;
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        if (i < 30u)
            CHECK(!ctx.pa09_compare.acquisition_complete);
    }
    CHECK(ctx.pa09_compare.acquisition_complete);
    CHECK(ctx.pa09_compare.acquisition_words == 31u *
          DSP54_PA09_PRODUCER_CADENCE_QS);
    rf->handset.fifo_block_generation = 31u;
    ctx.pa09_compare.phase_queued = 1u;
    ctx.pa09_compare.phase_deferred = 1u;
    ctx.pa09_compare.phase_capture_pending = 1u;
    {
        uint16_t words = ctx.pa09_compare.acquisition_words;
        uint64_t generation = ctx.pa09_compare.acquisition_generation;
        dsp54_bridge_pa09_probe_acquisition_drain(&ctx, &owner);
        CHECK(ctx.pa09_compare.acquisition_origin_valid);
        CHECK(ctx.pa09_compare.acquisition_complete);
        CHECK(ctx.pa09_compare.phase_queued &&
              ctx.pa09_compare.phase_deferred &&
              ctx.pa09_compare.phase_capture_pending);
        CHECK(ctx.pa09_compare.acquisition_words == words);
        dsp54_bridge_pa09_probe_acquisition_drain(&ctx, &owner);
        CHECK(ctx.pa09_compare.acquisition_words == words);
        CHECK(ctx.pa09_compare.acquisition_generation == generation);
        dsp54_bridge_pa09_probe_guest_arm(&ctx, &owner, 1);
        CHECK(ctx.pa09_compare.acquisition_generation == generation);
        dsp54_bridge_pa09_probe_phase_invalidate(&ctx);
        dsp54_bridge_pa09_probe_acquisition_drain(&ctx, &owner);
        CHECK(!ctx.pa09_compare.acquisition_origin_pending);
        CHECK(!ctx.pa09_compare.acquisition_origin_valid);
        CHECK(ctx.pa09_compare.acquisition_invalid);
        CHECK(ctx.pa09_compare.acquisition_generation == generation);
        {
            Dsp54Pa09AcquisitionBlock background =
                pa09_acquisition_block(7000u, 1u, 32u);
            dsp54_bridge_pa09_probe_acquisition_block(
                &ctx, &owner, &background);
        }
        CHECK(!ctx.pa09_compare.acquisition_origin_pending &&
              !ctx.pa09_compare.acquisition_origin_valid);
        {
            Dsp54MachineStamp reprogram = { 0 };
            dsp54_bridge_pa09_probe_counter_reprogrammed(
                &ctx, reprogram, 0u); /* P0D/P0E do not re-open P03 origin. */
        }
        dsp54_bridge_pa09_probe_guest_arm(&ctx, &owner, 0);
        CHECK(!ctx.pa09_compare.acquisition_origin_pending);
        CHECK(ctx.pa09_compare.acquisition_generation == generation);
        dsp54_bridge_pa09_probe_guest_arm(&ctx, &owner, 1);
        CHECK(ctx.pa09_compare.acquisition_origin_pending);
        CHECK(ctx.pa09_compare.acquisition_generation == generation + 1u);
        generation = ctx.pa09_compare.acquisition_generation;
        {
            Dsp54Pa09AcquisitionBlock background =
                pa09_acquisition_block(7000u, 1u, 32u);
            dsp54_bridge_pa09_probe_acquisition_block(
                &ctx, &owner, &background);
        }
        CHECK(ctx.pa09_compare.acquisition_origin_pending);
        CHECK(!ctx.pa09_compare.acquisition_origin_valid);
        CHECK(ctx.pa09_compare.acquisition_invalid == 2u);
        {
            Dsp54Pa09AcquisitionBlock first =
                pa09_acquisition_block(7032u, 1u, 33u);
            first.trigger = DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE;
            dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &first);
        }
        CHECK(ctx.pa09_compare.acquisition_origin_valid);
        CHECK(ctx.pa09_compare.acquisition_origin_qs == 7032u);
        dsp54_bridge_pa09_probe_acquisition_drain(&ctx, &owner);
        CHECK(ctx.pa09_compare.acquisition_generation == generation);
    }
    CHECK(dsp54_bridge_pa09_probe_acquisition_origin(
        &ctx, &origin, &owner_epoch, &counter_epoch, &stream_epoch, &arfcn));
    CHECK(origin == 7032u);

    /* Producer-generation wrap is a strict continuity failure. */
    {
        uint64_t generation;
        dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
        generation = ctx.pa09_compare.acquisition_generation;
        Dsp54Pa09AcquisitionBlock block =
            pa09_acquisition_block(16000u, 1u, UINT32_MAX);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        block = pa09_acquisition_block(16032u, 1u, 0u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        CHECK(ctx.pa09_compare.acquisition_generation == generation);
        CHECK(!ctx.pa09_compare.acquisition_origin_valid);
        CHECK(ctx.pa09_compare.acquisition_invalid);
        generation = ctx.pa09_compare.acquisition_generation;
        ctx.pa09_compare.acquisition_last_block_generation = UINT32_MAX;
        rf->handset.fifo_block_generation = 0u;
        ctx.pa09_compare.phase_queued = 1u;
        ctx.pa09_compare.phase_deferred = 1u;
        rf->handset.fifo_count = 1u; /* 31st sample has just been consumed. */
        dsp54_bridge_pa09_probe_acquisition_drain(&ctx, &owner);
        CHECK(ctx.pa09_compare.acquisition_generation == generation);
        dsp54_bridge_pa09_probe_guest_arm(&ctx, &owner, 1);
        CHECK(ctx.pa09_compare.acquisition_generation == generation + 1u);
        CHECK(ctx.pa09_compare.acquisition_origin_pending);
        generation = ctx.pa09_compare.acquisition_generation;
        dsp54_bridge_pa09_probe_acquisition_drain(&ctx, &owner);
        CHECK(ctx.pa09_compare.acquisition_generation == generation);
    }

    /* Every discontinuity is sticky until P03 re-open. */
    {
        Dsp54Pa09AcquisitionBlock block;

        dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
        block = pa09_acquisition_block(6000u, 1u, 100u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        rf->radio.acquisition.fcch_signal.counter_epoch = 12u;
        block = pa09_acquisition_block(6032u, 1u, 101u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        CHECK(ctx.pa09_compare.acquisition_invalid);
        block = pa09_acquisition_block(6064u, 1u, 102u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        CHECK(!dsp54_bridge_pa09_probe_acquisition_origin(
            &ctx, &origin, &owner_epoch, &counter_epoch, &stream_epoch,
            &arfcn));

        /* Re-open earns a new identity and permits a fresh first block. */
        dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
        block = pa09_acquisition_block(7000u, 1u, 200u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        CHECK(dsp54_bridge_pa09_probe_acquisition_origin(
            &ctx, &origin, &owner_epoch, &counter_epoch, &stream_epoch,
            &arfcn));
        CHECK(origin == 7000u && counter_epoch == 12u);

        /* Source gaps, FIFO drops, and underruns each fail closed. */
        dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
        block = pa09_acquisition_block(8000u, 1u, 300u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        block = pa09_acquisition_block(8033u, 1u, 301u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        CHECK(ctx.pa09_compare.acquisition_invalid);

        /* Deferred PA09 blocks retain strict physical continuity. */
        dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
        block = pa09_acquisition_block(20000u, 1u, 1000u);
        block.trigger = DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE;
        CHECK(dsp54_bridge_pa09_probe_acquisition_block(
                  &ctx, &owner, &block) ==
              DSP54_PA09_ACQUISITION_BLOCK_ORIGIN_LATCHED);
        block = pa09_acquisition_block(70000u, 1u, 1500u);
        block.trigger = DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE;
        CHECK(dsp54_bridge_pa09_probe_acquisition_block(
                  &ctx, &owner, &block) ==
              DSP54_PA09_ACQUISITION_BLOCK_REJECT_SOURCE_CONTINUITY);
        CHECK(ctx.pa09_compare.acquisition_invalid);

        dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
        block = pa09_acquisition_block(9000u, 1u, 400u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        block = pa09_acquisition_block(9032u, 1u, 401u);
        block.fifo_dropped_after = 1u;
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        CHECK(ctx.pa09_compare.acquisition_invalid);

        dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
        block = pa09_acquisition_block(10000u, 1u, 500u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        block = pa09_acquisition_block(10032u, 1u, 501u);
        block.fifo_underruns_after = 1u;
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        CHECK(ctx.pa09_compare.acquisition_invalid);

        /* Channel and stream/owner identity changes are discontinuities even
         * when the source coordinate itself remains contiguous. */
        dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
        block = pa09_acquisition_block(11000u, 1u, 600u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        block = pa09_acquisition_block(11032u, 2u, 601u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        CHECK(ctx.pa09_compare.acquisition_invalid);

        dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
        block = pa09_acquisition_block(12000u, 1u, 700u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        rf->radio.acquisition.fcch_signal.owner_epoch = 8u;
        block = pa09_acquisition_block(12032u, 1u, 701u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        CHECK(ctx.pa09_compare.acquisition_invalid);

        dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
        block = pa09_acquisition_block(12500u, 1u, 750u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        ctx.pa09_compare.phase_queued = 1u;
        ctx.pa09_compare.phase_capture_pending = 1u;
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            &ctx, DSP54_PA09_ORIGIN_LIFECYCLE_EXPLICIT_INVALIDATE);
        CHECK(!ctx.pa09_compare.phase_capture_pending);
        CHECK(!ctx.pa09_compare.phase_queued);

        dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
        block = pa09_acquisition_block(13000u, 1u, 800u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        rf->radio.acquisition.fcch_signal.detector_ready = 0u;
        block = pa09_acquisition_block(13032u, 1u, 801u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
        CHECK(ctx.pa09_compare.acquisition_invalid);
        rf->radio.acquisition.fcch_signal.detector_ready = 1u;

        /* Nonphysical, capture, and diagnostic blocks cannot establish or
         * continue an acquisition origin. */
        for (unsigned kind = 0u; kind < 3u; ++kind) {
            dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
            block = pa09_acquisition_block(14000u + kind * 64u, 1u,
                                           900u + kind * 2u);
            if (kind == 0u)
                block.physical = 0u;
            else if (kind == 1u)
                block.capture = 1u;
            else
                block.diagnostic = 1u;
            dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
            CHECK(ctx.pa09_compare.acquisition_invalid);
        }
    }

    /* P03 close retires even an otherwise valid origin. */
    dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
    {
        Dsp54Pa09AcquisitionBlock block =
            pa09_acquisition_block(15000u, 1u, 1000u);
        dsp54_bridge_pa09_probe_acquisition_block(&ctx, &owner, &block);
    }
    dsp54_bridge_pa09_probe_acquisition_close(&ctx);
    CHECK(!dsp54_bridge_pa09_probe_acquisition_origin(
        &ctx, &origin, &owner_epoch, &counter_epoch, &stream_epoch, &arfcn));

    free(rf);
    run_fresh_contract_child("--pa09-origin-lifecycle-child");
#if defined(DSP54_TEST_HOOKS)
    test_pa09_consumed_window_replay_admission();
#endif
}

enum Pa09OriginLifecycleFixture {
    PA09_ORIGIN_FIXTURE_REOPEN,
    PA09_ORIGIN_FIXTURE_CLOSE,
    PA09_ORIGIN_FIXTURE_INVALIDATE,
    PA09_ORIGIN_FIXTURE_DRAIN_COMPLETE,
    PA09_ORIGIN_FIXTURE_DRAIN_WRAP
};

static Dsp54Pa09CompareState pa09_origin_lifecycle_fixture(
    enum Pa09OriginLifecycleFixture fixture)
{
    Dsp54BridgeCtx ctx = { 0 };
    CobbaRfState *rf = calloc(1u, sizeof *rf);
    CobbaRfOwner owner;

    CHECK(rf != NULL);
    if (!rf)
        return ctx.pa09_compare;
    ctx.tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
    ctx.pa09_compare.mode = DSP54_PA09_PROBE_CADENCE;
    ctx.rf_frame_counter.counter.valid = 1u;
    rf->radio.init = 1;
    rf->radio.acquisition.fcch_signal.detector_ready = 1u;
    rf->radio.acquisition.fcch_signal.owner_epoch = 7u;
    rf->radio.acquisition.fcch_signal.counter_epoch = 11u;
    rf->handset.synth_arfcn = 42u;
    owner = cobba_rf_owner_from_state(rf);
    dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
    ctx.pa09_compare.acquisition_origin_qs = 123456u;
    ctx.pa09_compare.acquisition_origin_pending = 0u;
    ctx.pa09_compare.acquisition_origin_valid = 1u;
    ctx.pa09_compare.acquisition_complete =
        fixture == PA09_ORIGIN_FIXTURE_DRAIN_COMPLETE;
    ctx.pa09_compare.acquisition_words = 31u * 32u;
    ctx.pa09_compare.acquisition_last_source_qs = 123487u;
    ctx.pa09_compare.acquisition_last_block_generation = 17u;
    if (fixture == PA09_ORIGIN_FIXTURE_DRAIN_COMPLETE) {
        rf->handset.fifo_block_generation = 18u;
        rf->handset.fifo_count = 0u;
    } else if (fixture == PA09_ORIGIN_FIXTURE_DRAIN_WRAP) {
        ctx.pa09_compare.acquisition_last_block_generation = UINT32_MAX;
        rf->handset.fifo_block_generation = 0u;
        rf->handset.fifo_count = 0u;
    }
    dsp54_bridge_pa09_origin_lifecycle_trace_test_reset();
    switch (fixture) {
    case PA09_ORIGIN_FIXTURE_REOPEN:
        dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
        break;
    case PA09_ORIGIN_FIXTURE_CLOSE:
        dsp54_bridge_pa09_probe_acquisition_close(&ctx);
        break;
    case PA09_ORIGIN_FIXTURE_INVALIDATE:
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            &ctx, DSP54_PA09_ORIGIN_LIFECYCLE_EXPLICIT_INVALIDATE);
        break;
    case PA09_ORIGIN_FIXTURE_DRAIN_COMPLETE:
    case PA09_ORIGIN_FIXTURE_DRAIN_WRAP:
        dsp54_bridge_pa09_probe_acquisition_drain(&ctx, &owner);
        break;
    }
    free(rf);
    return ctx.pa09_compare;
}

static void pa09_origin_lifecycle_child(void)
{
#if defined(DSP54_TEST_HOOKS)
    const char *names[] = { "DSP54_PRIVATE_OBS",
                            "DSP54_PA09_ORIGIN_LIFECYCLE_TRACE",
                            "DSP54_PA09_ORIGIN_LIFECYCLE_TRACE_MAX" };
    Dsp54Pa09CompareState quiet[5], traced;
    FILE *capture = dsp54_test_tmpfile("pa09-lifecycle");
    int saved_stderr = capture ? dup(fileno(stderr)) : -1;
    char output[8192] = { 0 };
    size_t used = 0u;

    CHECK(capture != NULL && saved_stderr >= 0);
    if (!capture || saved_stderr < 0) {
        if (capture) fclose(capture);
        if (saved_stderr >= 0) close(saved_stderr);
        return;
    }
    for (int reason = DSP54_PA09_ORIGIN_LIFECYCLE_REOPEN;
         reason <= DSP54_PA09_ORIGIN_LIFECYCLE_HIDDEN_FEED_FAILURE;
         ++reason) {
        const char *name = dsp54_bridge_pa09_origin_lifecycle_reason_name_test(
            (Dsp54Pa09OriginLifecycleReason)reason);
        CHECK(name != NULL && strcmp(name, "unknown") != 0);
    }
    setenv(names[0], "1", 1);
    unsetenv(names[1]);
    setenv(names[2], "16", 1);
    for (unsigned i = 0u; i < 5u; ++i)
        quiet[i] = pa09_origin_lifecycle_fixture(
            (enum Pa09OriginLifecycleFixture)i);
    setenv(names[1], "1", 1);
    CHECK(dup2(fileno(capture), fileno(stderr)) >= 0);
    for (unsigned i = 0u; i < 5u; ++i) {
        traced = pa09_origin_lifecycle_fixture(
            (enum Pa09OriginLifecycleFixture)i);
        CHECK(memcmp(&quiet[i], &traced, sizeof traced) == 0);
    }
    fflush(stderr);
    CHECK(dup2(saved_stderr, fileno(stderr)) >= 0);
    close(saved_stderr);
    rewind(capture);
    while (used + 1u < sizeof output) {
        size_t n = fread(output + used, 1u, sizeof output - used - 1u,
                         capture);
        used += n;
        if (!n) break;
    }
    CHECK(strstr(output, "reason=reopen") != NULL);
    CHECK(strstr(output, "reason=p03-close") != NULL);
    CHECK(strstr(output, "reason=explicit-invalidate") != NULL);
    CHECK(strstr(output, "reason=drain-complete") != NULL);
    CHECK(strstr(output, "reason=drain-wrap") != NULL);
    CHECK(strstr(output,
        "origin=123456 pending=0 valid=1 complete=0 invalid=0 words=992")
        != NULL);
    CHECK(strstr(output,
        "acq_gen=1 last_qs=123487 last_block_gen=17 live_edge=0 owner=7 "
        "counter=11 stream=11 detector=0 arfcn=002a") != NULL);
    fclose(capture);

    {
        Dsp54BridgeCtx ctx = { 0 };
        CobbaRfState *rf = calloc(1u, sizeof *rf);
        CobbaRfOwner owner;
        FILE *churn = dsp54_test_tmpfile("pa09-churn");
        int churn_stderr = churn ? dup(fileno(stderr)) : -1;
        char churn_output[1024] = { 0 };

        CHECK(rf != NULL && churn != NULL && churn_stderr >= 0);
        if (rf && churn && churn_stderr >= 0) {
            ctx.tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
            ctx.pa09_compare.mode = DSP54_PA09_PROBE_CADENCE;
            ctx.rf_frame_counter.counter.valid = 1u;
            rf->radio.init = 1;
            rf->radio.acquisition.fcch_signal.detector_ready = 1u;
            rf->radio.acquisition.fcch_signal.owner_epoch = 7u;
            rf->radio.acquisition.fcch_signal.counter_epoch = 11u;
            rf->handset.synth_arfcn = 42u;
            owner = cobba_rf_owner_from_state(rf);
            unsetenv(names[1]);
            setenv(names[1], "1", 1);
            setenv(names[2], "128", 1);
            dsp54_bridge_pa09_origin_lifecycle_trace_test_reset();
            CHECK(dup2(fileno(churn), fileno(stderr)) >= 0);
            for (unsigned i = 0u; i < 200u; ++i) {
                dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
                dsp54_bridge_pa09_probe_acquisition_close(&ctx);
            }
            dsp54_bridge_pa09_probe_acquisition_open(&ctx, &owner);
            ctx.pa09_compare.acquisition_origin_pending = 0u;
            ctx.pa09_compare.acquisition_origin_valid = 1u;
            ctx.pa09_compare.acquisition_origin_qs = 987654u;
            dsp54_bridge_pa09_probe_acquisition_close(&ctx);
            fflush(stderr);
            CHECK(dup2(churn_stderr, fileno(stderr)) >= 0);
            close(churn_stderr);
            rewind(churn);
            size_t churn_bytes = fread(churn_output, 1u,
                sizeof churn_output - 1u, churn);
            CHECK(churn_bytes > 0u);
            CHECK(strstr(churn_output,
                "PA09-ORIGIN-LIFECYCLE #1 reason=p03-close origin=987654")
                != NULL);
            CHECK(strstr(churn_output, "PA09-ORIGIN-LIFECYCLE #2") == NULL);
            CHECK(!ctx.pa09_compare.acquisition_origin_pending &&
                  !ctx.pa09_compare.acquisition_origin_valid);
        }
        if (churn) fclose(churn);
        free(rf);
    }
    {
        Dsp54Pa09CompareState state = { 0 }, before;
        FILE *trace = dsp54_test_tmpfile("pa09-acquisition");
        int trace_stderr = trace ? dup(fileno(stderr)) : -1;
        char trace_output[1024] = { 0 };

        CHECK(trace != NULL && trace_stderr >= 0);
        if (trace && trace_stderr >= 0) {
            state.acquisition_origin_qs = 6989732u;
            state.acquisition_owner_epoch = 4u;
            state.acquisition_counter_epoch = 5u;
            state.acquisition_stream_epoch = 6u;
            state.acquisition_detector_generation = 7u;
            state.acquisition_arfcn = 42u;
            state.acquisition_replay_active = 1u;
            before = state;
            unsetenv(names[1]);
            dsp54_bridge_pa09_origin_lifecycle_trace_test_reset();
            CHECK(dup2(fileno(trace), fileno(stderr)) >= 0);
            dsp54_bridge_pa09_acquisition_trace(
                &state, "classifier-verdict", 992u, 6989732u, 6990723u,
                1, 17u, 31000u, 1200u, 1u, 0u, 0u, 32u, 32u);
            fflush(stderr);
            CHECK(dup2(trace_stderr, fileno(stderr)) >= 0);
            rewind(trace);
            CHECK(fread(trace_output, 1u, sizeof trace_output - 1u, trace) ==
                  0u);
            CHECK(memcmp(&before, &state, sizeof state) == 0);

            setenv(names[1], "1", 1);
            dsp54_bridge_pa09_origin_lifecycle_trace_test_reset();
            CHECK(dup2(fileno(trace), fileno(stderr)) >= 0);
            dsp54_bridge_pa09_acquisition_trace(
                &state, "classifier-verdict", 992u, 6989732u, 6990723u,
                1, 17u, 31000u, 1200u, 1u, 0u, 0u, 32u, 32u);
            fflush(stderr);
            CHECK(dup2(trace_stderr, fileno(stderr)) >= 0);
            close(trace_stderr);
            rewind(trace);
            CHECK(fread(trace_output, 1u, sizeof trace_output - 1u, trace) >
                  0u);
            CHECK(strstr(trace_output,
                "PA09-ACQUISITION #1 event=classifier-verdict origin=6989732")
                != NULL);
            CHECK(strstr(trace_output,
                "window=6989732..6990723 count=992 classifier=1 offset=17")
                != NULL);
            CHECK(strstr(trace_output,
                "confidence=31000 margin=1200 orientation=1 phase=0 replay=1")
                != NULL);
            CHECK(memcmp(&before, &state, sizeof state) == 0);
            fclose(trace);
        } else {
            if (trace) fclose(trace);
            if (trace_stderr >= 0) close(trace_stderr);
        }
    }
    dsp54_bridge_pa09_origin_lifecycle_trace_test_reset();
#endif
}

static void test_pa09_queued_trace_without_origin(void)
{
#if defined(DSP54_TEST_HOOKS)
    const char *names[] = { "DSP54_PRIVATE_OBS", "DSP54_FCCH_PHASE_TRACE",
                            "DSP54_FCCH_PHASE_TRACE_MAX" };
    char *saved[3] = { 0 };
    Dsp54BridgeCtx ctx = { 0 };
    Dsp54RfProducerRequest request = {
        .host_cycle = 5u, .rtc_mono = 6u, .dsp_steps = 7u,
    };
    Dsp54Pa09AcquisitionBlock block = {
        .source_qs = 7000u, .source_arfcn = 42u,
        .fifo_generation = 8u, .fifo_count_before = 0u,
        .fifo_count_after = 32u, .physical = 1u,
        .source_type = COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO,
    };
    FILE *capture = dsp54_test_tmpfile("pa09-queued");
    int saved_stderr = capture ? dup(fileno(stderr)) : -1;
    char line[1024];

    CHECK(capture != NULL && saved_stderr >= 0);
    if (!capture || saved_stderr < 0) {
        if (capture) fclose(capture);
        if (saved_stderr >= 0) close(saved_stderr);
        return;
    }
    for (unsigned i = 0u; i < 3u; ++i) {
        const char *value = getenv(names[i]);
        if (value) saved[i] = strdup(value);
        unsetenv(names[i]);
    }
    setenv("DSP54_PRIVATE_OBS", "1", 1);
    setenv("DSP54_FCCH_PHASE_TRACE", "1", 1);
    setenv("DSP54_FCCH_PHASE_TRACE_MAX", "2", 1);
    dsp54_rf_signal_join_fcch_phase_trace_test_reset();
    dsp54_rf_signal_join_fcch_phase_trace_prepare();
    ctx.pa09_compare.phase_queued = 1u;
    ctx.pa09_compare.phase_request_qs = 123456u;
    ctx.pa09_compare.phase_target_qs = 124000u;
    ctx.pa09_compare.phase_owner_epoch = 7u;
    ctx.pa09_compare.phase_counter_epoch = 11u;
    ctx.pa09_compare.phase_stream_epoch = 11u;
    ctx.pa09_compare.phase_arfcn = 42u;
    ctx.pa09_compare.acquisition_origin_qs = 998877u;
    ctx.pa09_compare.acquisition_origin_valid = 0u;
    CHECK(dup2(fileno(capture), fileno(stderr)) >= 0);
    dsp54_bridge_test_pa09_defer_trace(&ctx.pa09_compare);
    ctx.pa09_compare.acquisition_origin_qs = 7000u;
    ctx.pa09_compare.acquisition_residual_qs = 2000u;
    ctx.pa09_compare.acquisition_generation = 3u;
    ctx.pa09_compare.acquisition_detector_generation = 4u;
    ctx.pa09_compare.acquisition_origin_valid = 1u;
    ctx.pa09_compare.acquisition_owner_epoch = 7u;
    ctx.pa09_compare.acquisition_counter_epoch = 11u;
    ctx.pa09_compare.acquisition_stream_epoch = 11u;
    ctx.pa09_compare.acquisition_arfcn = 42u;
    dsp54_bridge_test_pa09_origin_latch_trace(
        &request, &ctx, &block,
        DSP54_PA09_ACQUISITION_BLOCK_ORIGIN_LATCHED,
        0u, 1u, 0u, 0u,
        6000u, 100u, 6700u, 6800u, 6100u, 1);
    fflush(stderr);
    CHECK(dup2(saved_stderr, fileno(stderr)) >= 0);
    close(saved_stderr);
    rewind(capture);
    CHECK(fgets(line, sizeof line, capture) != NULL);
    CHECK(strstr(line, "request=123456 origin=0 source_window=800") != NULL);
    CHECK(strstr(line, "origin_valid=0") != NULL);
    CHECK(strstr(line, "request_id_valid=1") != NULL);
    CHECK(fgets(line, sizeof line, capture) != NULL);
    CHECK(strstr(line, "event=origin-latch host=5 mono=6 dsp=7") != NULL);
    CHECK(strstr(line, "origin=7000 source_window=6800") != NULL);
    CHECK(strstr(line, "fifo_qs=7000..7031 fifo_gen=8") != NULL);
    CHECK(strstr(line, "bts_clock=6000 bts_phase=100 bts_emit=6700 source_current=6100") != NULL);
    CHECK(strstr(line, "acq_gen=3 detector_gen=4 block=1/0/0/1 window_ok=1") != NULL);
    CHECK(strstr(line, "status=1") != NULL);
    fclose(capture);
    for (unsigned i = 0u; i < 3u; ++i) {
        unsetenv(names[i]);
        if (saved[i]) { setenv(names[i], saved[i], 1); free(saved[i]); }
    }
    dsp54_rf_signal_join_fcch_phase_trace_test_reset();
#endif
}

static void test_pa09_compare_probe(void)
{
    Dsp54BridgeCtx ctx = { 0 };

    /* No probe knob is needed: board topology owns the scheduler mode. */
    unsetenv("DSP54_ROM6_PA09_COMPARE_PROBE");
    unsetenv("DSP54_ROM6_PA09_CADENCE_PROBE");
    ctx.tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
    dsp54_bridge_pa09_probe_configure(&ctx, DSP54_RF_TOPOLOGY_UNKNOWN);
    CHECK(ctx.pa09_compare.mode == DSP54_PA09_PROBE_DISABLED);
    dsp54_bridge_pa09_probe_configure(&ctx, DSP54_RF_TOPOLOGY_HAGAR);
    CHECK(ctx.pa09_compare.mode == DSP54_PA09_PROBE_DISABLED);
    CHECK(dsp54_rf_counter_configure(&ctx.rf_frame_counter.counter,
                                     4999u, 0u) == DSP54_RF_COUNTER_OK);
    dsp54_bridge_pa09_probe_configure(&ctx, DSP54_RF_TOPOLOGY_HAGAR);
    CHECK(ctx.pa09_compare.mode == DSP54_PA09_PROBE_DISABLED);
    CHECK(dsp54_rf_counter_load(&ctx.rf_frame_counter.counter,
                                0u, 0u) == DSP54_RF_COUNTER_OK);

    /* ROM6 with a valid handset counter still cannot make an unknown board
     * topology own PA09.  The disabled adapter must not arm, produce a
     * physical 32-word block, or request INT0. */
    ctx.selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    ctx.selected_image_protocol_valid = 1u;
    ctx.tick_svc.radio.dsp_image_protocol =
        (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    ctx.tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_UNKNOWN;
    dsp54_bridge_pa09_probe_configure(&ctx, DSP54_RF_TOPOLOGY_UNKNOWN);
    CHECK(ctx.rf_frame_counter.counter.valid != 0u);
    CHECK(ctx.pa09_compare.mode == DSP54_PA09_PROBE_DISABLED);
    CHECK(!dsp54_bridge_pa09_scheduler_owned(&ctx));
    CHECK(dsp54_bridge_pa09_probe_arm(
              &ctx, 0u, (Dsp54MachineStamp){ 0u, 0u }, 0u) ==
          DSP54_RF_COUNTER_DISABLED);
    {
        Dsp54RfProducerResult result = dsp54_bridge_pa09_probe_service(
            &ctx, (Dsp54MachineStamp){ 0u, 0u }, 0u, NULL);
        CHECK(result.status == DSP54_RF_PROBE_NOT_DUE);
        CHECK(result.produced_words == 0u && result.irq_requested == 0u);
    }

    ctx.tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
    dsp54_bridge_pa09_probe_configure(&ctx, DSP54_RF_TOPOLOGY_HAGAR);
    CHECK(ctx.pa09_compare.mode == DSP54_PA09_PROBE_CADENCE);
    CHECK(dsp54_bridge_pa09_scheduler_owned(&ctx));
    dsp54_bridge_pa09_probe_configure(&ctx, DSP54_RF_TOPOLOGY_PLUSSA_CRFU);
    CHECK(ctx.pa09_compare.mode == DSP54_PA09_PROBE_DISABLED);
    CHECK(!dsp54_bridge_pa09_scheduler_owned(&ctx));
#if defined(C54X_DIAGNOSTIC_BUILD) && C54X_DIAGNOSTIC_BUILD && \
    !defined(__EMSCRIPTEN__)
    {
        pid_t pid = fork();
        int status = 0;
        CHECK(pid >= 0);
        if (pid < 0)
            return;
        if (pid == 0) {
            int before = failures;
            pa09_probe_lifecycle_child();
            _exit(failures == before ? EXIT_SUCCESS : EXIT_FAILURE);
        }
        CHECK(waitpid(pid, &status, 0) == pid);
        CHECK(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS);
    }
    setenv("DSP54_PRIVATE_OBS", "1", 1);
    setenv("DSP54_FCCH_REQUEST_JOIN", "1", 1);
    setenv("DSP54_RF_SCHEDULE_TRACE", "1", 1);
    setenv("DSP54_RF_SCHEDULE_TRACE_MAX", "4", 1);
    run_fresh_contract_child("--pa09-join-child");
    unsetenv("DSP54_PRIVATE_OBS");
    unsetenv("DSP54_FCCH_REQUEST_JOIN");
    unsetenv("DSP54_RF_SCHEDULE_TRACE");
    unsetenv("DSP54_RF_SCHEDULE_TRACE_MAX");
    run_fresh_contract_child("--pa09-live-phase-child");
    run_fresh_contract_child("--p03-live-edge-scheduled-child");
    run_fresh_contract_child("--p03-sch-window-child");
    run_fresh_contract_child("--p03-sch-window-close-child");
    run_fresh_contract_child("--p03-sch-window-reject-child");
    run_fresh_contract_child("--pa09-sch-window-child");
    run_fresh_contract_child("--pa09-natural-phase-child");
    run_fresh_contract_child("--pa09-equal-edge-child");
    {
        pid_t pid = fork();
        int status = 0;
        CHECK(pid >= 0);
        if (pid < 0)
            return;
        if (pid == 0) {
            int before = failures;
            pa09_probe_cadence_child();
            _exit(failures == before ? EXIT_SUCCESS : EXIT_FAILURE);
        }
        CHECK(waitpid(pid, &status, 0) == pid);
        CHECK(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS);
    }
    for (int owner = 0; owner <= 1; ++owner) {
        pid_t pid = fork();
        int status = 0;
        CHECK(pid >= 0);
        if (pid < 0)
            return;
        if (pid == 0) {
            int before = failures;
            pa09_frame_int0_owner_child(owner);
            _exit(failures == before ? EXIT_SUCCESS : EXIT_FAILURE);
        }
        CHECK(waitpid(pid, &status, 0) == pid);
        CHECK(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS);
    }
#endif
}

/* The native dequeue clock comes from a real configured hardware counter.
 * Keep the paired RF/CTSI cases here so image identity and diagnostic policy
 * cannot silently select a timing source. */
#endif /* TEST_DSP54_BRIDGE_CONTRACTS_PA09_CONTRACTS_H */
