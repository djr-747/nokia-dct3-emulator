#ifndef TEST_DSP54_BRIDGE_CONTRACTS_PA09_CADENCE_H
#define TEST_DSP54_BRIDGE_CONTRACTS_PA09_CADENCE_H

#if defined(C54X_DIAGNOSTIC_BUILD) && C54X_DIAGNOSTIC_BUILD && \
    !defined(__EMSCRIPTEN__)
static void sch_window_child(int pa09_first, int close_at_offset960,
                             int reject_all_f)
{
    enum { WINDOW_QS = DSP54_PA09_ACQUISITION_WINDOW_WORDS,
           PLACE_QS = 56u };
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    CobbaRfOwner owner;
    CobbaRfState *rf;
    Dsp54MachineStamp now = { 0 };
    Dsp54Status irq;
    CobbaRadio sch_radio = { .acquisition.sch_capture_armed = 1u };
    CobbaHandset sch_handset = {
        .rx_gain_valid = 1u, .rx_gain_q15 = 32768u
    };
    uint8_t bits[GSM_GMSK_NORMAL_BURST_BITS];
    int16_t wave[336][2];
    int16_t window[WINDOW_QS] = { 0 };
    CobbaRfSchMatch match;
    uint64_t source_qs;

    setenv("DSP54_COSIM", "1", 1);
    unsetenv("DSP54_ROM6_PA09_COMPARE_PROBE");
    unsetenv("DSP54_ROM6_PA09_CADENCE_PROBE");
    unsetenv("DSP54_ROM6_DESCRIPTOR_ORACLE_FIXTURE");
    gsm_sch_burst(12345u, 17u, bits);
    rf_gmsk_laurent_2sps(&sch_radio, &sch_handset, bits, wave);
    for (unsigned n = 0u; n < 336u; ++n) {
        int16_t iq[2] = { wave[n][0], wave[n][1] };
        for (unsigned component = 0u; component < 2u; ++component) {
            int32_t analog = ((int32_t)iq[component] * 16384) >> 15;
            window[PLACE_QS + 2u * n + component] =
                cobba_rf_adc_scale(&sch_handset, analog);
        }
    }
    if (reject_all_f) {
        for (unsigned i = 0u; i < WINDOW_QS; ++i)
            window[i] = -1;
        CHECK(cobba_rf_sch_classify_qs(window, WINDOW_QS, &match) ==
              COBBA_RF_SCH_NO_MATCH);
    } else {
        CHECK(cobba_rf_sch_classify_qs(window, WINDOW_QS, &match) ==
              COBBA_RF_SCH_MATCH);
        CHECK(match.confidence_q15 >= 22000u && match.margin_q15 >= 2048u);
    }

    memset(&g_hot_env, 0, sizeof g_hot_env);
    g_hot_env.init = 1;
    g_hot_env.ctsi_rx_block_clock = 1;
    g_hot_env.ctsi_rx_block_async = 1;
    machine_init(&mach, &model_3310);
    c = (Dsp54BridgeCtx *)mach.mad2.dsp_backend;
    CHECK(c != NULL);
    if (!c) return;
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    c->tick_svc = machine_dsp_tick_services(&mach);
    c->tick_svc.radio.dsp_image_protocol = DSP54_RF_PROTOCOL_ROM6;
    c->tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
    searchdwell_attach_rf(c, 600u);
    rf = c->tick_svc.radio.rf;
    owner = cobba_rf_owner_from_state(rf);
    CHECK(rf != NULL && cobba_rf_enabled(&owner));
    if (!rf) return;
    CHECK(test_deliver_rom6_receiver(c));
    rf->radio.on = 1u;
    rf->bts_on = 1;
    rf->radio.acquisition.rpf = 50000;
    rf->radio.acquisition.fcch_on = 1;
    rf->radio.acquisition.fcch_step = 2;
    rf->radio.acquisition.fcch_len = 592;
    rf->bts.cfg.arfcn = 1u;
    rf->handset.synth_arfcn = 1u;
    c->sem.rxstream_on = 0u;
    dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
    CHECK(dsp54_bridge_rf_counter_write_top(
              &c->rf_frame_counter, 4999u, 0u) == DSP54_RF_COUNTER_OK);
    CHECK(dsp54_bridge_rf_counter_write_load(
              &c->rf_frame_counter, 0u, 0u) == DSP54_RF_COUNTER_OK);
    dsp54_bridge_pa09_probe_configure(c, DSP54_RF_TOPOLOGY_HAGAR);
    source_qs = rf->bts.clock.qs = rf->bts_emit_qs = 50000u;
    cobba_rf_fcch_reset(&rf->radio.acquisition);
    dsp54_bridge_pa09_test_load_sch_window(window, WINDOW_QS);
    c54x_port_write(c, 0x03u, 0x0105u);
    /* Selected ROM6 P03 is a physical readout edge. Exercise the legacy
     * replay component through its explicit API, rather than requiring that
     * edge to enable hidden SCH collection in the running handset. */
    CHECK(c->pa09_compare.acquisition_origin_pending == 0u);
    dsp54_bridge_pa09_probe_acquisition_open(c, &owner);
    CHECK(c->pa09_compare.acquisition_origin_pending != 0u);
    for (unsigned block = 0u; block < 31u; ++block) {
        if (pa09_first && block != 0u) {
            Dsp54RfProducerResult result;
            if (block == 1u)
                CHECK(dsp54_bridge_pa09_probe_arm(
                    c, c->rf_frame_counter.counter.loaded_count,
                    now, now.mono_cycles) == DSP54_RF_COUNTER_OK);
            now.mono_cycles = c->pa09_compare.deadline_rtc_mono;
            now.dsp_steps = now.mono_cycles;
            result = dsp54_bridge_pa09_probe_service(
                c, now, now.mono_cycles, &owner);
            if (block < 30u)
                CHECK(result.status == DSP54_RF_PROBE_NO_PRODUCTION);
            else
                CHECK(result.status == DSP54_RF_PROBE_PRODUCED &&
                      result.produced_words == 32u && result.irq_requested);
        } else {
            dsp54_bridge_rf_block_deadline_set(c, now.mono_cycles + 384u);
            now.mono_cycles += 384u;
            now.dsp_steps += 384u;
            ctsi_rx_block_async_service(now, rf);
        }
        dsp54_status(c->dsp, &irq);
        if (block < 30u) {
            CHECK(rf->handset.fifo_count == 0u);
            CHECK((irq.ifr & 1u) == 0u);
        } else if (reject_all_f) {
            CHECK(rf->handset.fifo_count == 0u);
            CHECK(c->pa09_compare.acquisition_replay_active == 0u);
            CHECK(c->pa09_compare.acquisition_window_count == WINDOW_QS);
            CHECK((irq.ifr & 1u) == 0u);
        } else {
            CHECK(rf->handset.fifo_count == 32u);
            CHECK(c->pa09_compare.acquisition_replay_active != 0u);
            CHECK(c->pa09_compare.acquisition_replay_offset == 32u);
            CHECK(rf->handset.fifo_src_qs[rf->handset.fifo_head] ==
                  source_qs);
            CHECK((irq.ifr & 1u) != 0u);
        }
    }
    if (reject_all_f) {
        CHECK(c->pa09_compare.acquisition_replay_active == 0u);
        CHECK(c->pa09_compare.acquisition_window_count == WINDOW_QS);
        CHECK(c->pa09_compare.phase_queued ||
              c->pa09_compare.phase_deferred ||
              c->pa09_compare.phase_capture_pending);
        dsp54_bridge_pa09_test_clear_sch_window();
        mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
        return;
    }
    for (unsigned block = 0u; block < 31u; ++block) {
        uint32_t counter_epoch =
            rf->radio.acquisition.fcch_signal.counter_epoch;
        uint32_t stream_epoch =
            cobba_rf_fcch_stream_epoch(&rf->radio.acquisition);
        if (block != 0u) {
            Dsp54RfProducerResult result;
            int closed_after_replay = 0;
            dsp54_interrupt_clear(c->dsp, 16u);
            if (close_at_offset960 && block == 30u) {
                CHECK(c->pa09_compare.acquisition_replay_active != 0u);
                CHECK(c->pa09_compare.acquisition_replay_offset == 960u);
                c54x_port_write(c, 0x03u, 0u);
                /* The component returns the final-block IRQ request. The
                 * selected receiver's P03 close has withdrawn its own IRQ;
                 * this explicit component call must not assert it itself. */
                CHECK(dsp54_bridge_pa09_probe_acquisition_close(c) != 0);
                closed_after_replay = 1;
                CHECK(c->pa09_compare.acquisition_replay_active == 0u);
                CHECK(c->pa09_compare.acquisition_window_count == 0u);
                CHECK(c->pa09_compare.acquisition_origin_valid == 0u);
                CHECK(rf->handset.fifo_count == 32u);
                CHECK(rf->handset.fifo_src_qs[rf->handset.fifo_head] ==
                      source_qs + 960u);
            }
            if (!pa09_first && block == 1u)
                CHECK(dsp54_bridge_pa09_probe_arm(
                    c, c->rf_frame_counter.counter.loaded_count,
                    now, now.mono_cycles) == DSP54_RF_COUNTER_OK);
            if (!closed_after_replay) {
                now.mono_cycles = c->pa09_compare.deadline_rtc_mono;
                now.dsp_steps = now.mono_cycles;
                result = dsp54_bridge_pa09_probe_service(
                    c, now, now.mono_cycles, &owner);
                CHECK(result.status == DSP54_RF_PROBE_PRODUCED);
                CHECK(result.produced_words == 32u && result.irq_requested);
            }
            dsp54_status(c->dsp, &irq);
            CHECK(rf->handset.fifo_count == 32u);
            CHECK(((irq.ifr & 1u) != 0u) == !closed_after_replay);
            if (!closed_after_replay && block < 30u) {
                CHECK(c->pa09_compare.acquisition_replay_active != 0u);
                CHECK(c->pa09_compare.acquisition_replay_offset ==
                      (block + 1u) * 32u);
            } else if (!closed_after_replay) {
                CHECK(c->pa09_compare.acquisition_replay_active == 0u);
            }
        }
        for (unsigned i = 0u; i < 32u; ++i) {
            unsigned slot = rf->handset.fifo_head;
            CHECK(rf->handset.fifo_fcch_already_observed[slot] == 1u);
            CHECK(c54x_port_read(c, 0x27u) == (uint16_t)window[block * 32u + i]);
            CHECK(rf->handset.fifo_fcch_already_observed[slot] == 0u);
        }
        CHECK(rf->radio.acquisition.fcch_signal.counter_epoch ==
              counter_epoch);
        CHECK(cobba_rf_fcch_stream_epoch(&rf->radio.acquisition) ==
              stream_epoch);
        CHECK(rf->handset.fifo_count == 0u);
    }
    CHECK(c->pa09_compare.acquisition_replay_active == 0u);
    CHECK(c->pa09_compare.acquisition_window_count == 0u);
    dsp54_bridge_pa09_test_clear_sch_window();
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
}

static void p03_sch_window_child(void)
{
    sch_window_child(0, 0, 0);
}

static void pa09_sch_window_child(void)
{
    sch_window_child(1, 0, 0);
}

static void p03_sch_window_close_child(void)
{
    sch_window_child(0, 1, 0);
}

static void p03_sch_window_reject_child(void)
{
    sch_window_child(0, 0, 1);
}

static void test_rom6_counter_rewrite_at_equality(Dct3Machine *mach,
                                                   Dsp54BridgeCtx *bridge,
                                                   uint64_t rtc)
{
    static const struct {
        uint16_t port, value;
        bool service_first;
    } rewrites[] = {
        {0x0du, 7u, false}, {0x0eu, 3u, false}, {0x0fu, 2u, false},
        {0x0fu, 4u, false}, {0x0fu, 4u, true},
    };

    for (unsigned i = 0; i < sizeof rewrites / sizeof rewrites[0]; ++i) {
        rtc += 120u;
        timed_output_test_clock(bridge, rtc);
        c54x_port_write(bridge, 0x0eu, 4999u);
        c54x_port_write(bridge, 0x0du, 0u);
        c54x_port_write(bridge, 0x0fu, 4u);
        CHECK(bridge->rf_frame_counter.compare_armed);
        CHECK(bridge->slottimer_deadline == rtc + 48u);
        c54x_port_write(bridge, 0x01u, 0x0008u);
        CHECK((c54x_port_read(bridge, 0x01u) & 0x0008u) == 0u);
        uint64_t fires = bridge->slottimer_fires;

        timed_output_test_clock(bridge, rtc + 48u);
        Dsp54MachineStamp now = {rtc + 48u, rtc + 48u};
        if (rewrites[i].service_first) {
            dsp54_bridge_slottimer_service(bridge, now, &bridge->tick_svc);
            size_t size = mad2_dsp_c54x.snapshot_size(bridge);
            uint8_t *snapshot = malloc(size);
            CHECK(size && snapshot);
            if (size && snapshot) {
                DspHostServices services = machine_dsp_services(mach);
                CHECK(mad2_dsp_c54x.snapshot_save(bridge, snapshot, size) == 0);
                bridge->slottimer_last_match_plus_one = 0;
                CHECK(mad2_dsp_c54x.snapshot_load(bridge, snapshot, size,
                                                 &services) == 0);
                timed_output_test_clock(bridge, now.mono_cycles);
            }
            free(snapshot);
        }
        c54x_port_write(bridge, rewrites[i].port, rewrites[i].value);
        CHECK(bridge->slottimer_fires == fires + 1u);
        CHECK((c54x_port_read(bridge, 0x01u) & 0x0008u) != 0u);
        CHECK(!bridge->rf_frame_counter.compare_armed ||
              bridge->slottimer_deadline > rtc + 48u);
        dsp54_bridge_slottimer_service(bridge, now, &bridge->tick_svc);
        CHECK(bridge->slottimer_fires == fires + 1u);
    }
}

typedef enum {
    PA09_ARM_CURRENT,
    PA09_ALREADY_ARMED,
    PA09_ARM_NEXT,
    PA09_ARM_WITH_PA04_PENDING,
    PA04_ALREADY_ARMED,
    PA04_ARM_NEXT,
    PA0F_ALREADY_ARMED,
    PA0F_ARM_NEXT,
    PA04_AND_PA0F_ALREADY_ARMED
} RfCompareEdgeCase;

static void rf_compare_edge_child(unsigned grant_mcu_clocks,
                                  unsigned after_qs_start, RfCompareEdgeCase edge)
{
    static const uint8_t program[] = {
        0xe8, 0x00,                         /* ZERO A */
        0x75, 0xf8, 0x00, 0x08, 0x00, 0x09, /* PORTW AL,PA09 */
        0xf4, 0xe1                          /* IDLE 1 */
    };
    static const uint8_t read_before_edge[] = {
        0x74, 0xf8, 0x00, 0x10, 0x00, 0x27, /* PORTR PA27, absolute */
        0xf4, 0xe1                          /* IDLE 1 */
    };
    static const uint8_t write_then_read[] = {
        0xe8, 0x01,                         /* LD #1,A */
        0x75, 0xf8, 0x00, 0x08, 0x00, 0x09, /* PORTW AL,PA09 */
        0x74, 0xf8, 0x00, 0x10, 0x00, 0x27  /* PORTR PA27, absolute */
    };
    static const uint8_t read_output_request[] = {
        0x74, 0xf8, 0x03, 0x00, 0x00, 0x01, /* PORTR PA01, D:0300 */
        0x74, 0xf8, 0x03, 0x01, 0x00, 0x01, /* PORTR PA01, D:0301 */
        0xf4, 0xe1                          /* IDLE 1 */
    };
    static const uint8_t arm_then_read_output[] = {
        0xe8, 0x01,                         /* LD #1,A */
        0x75, 0xf8, 0x00, 0x08, 0x00, 0x04, /* PORTW AL,PA04 */
        0x74, 0xf8, 0x03, 0x01, 0x00, 0x01  /* PORTR PA01, D:0301 */
    };
    static const uint8_t arm_then_read_slot[] = {
        0xe8, 0x01,                         /* LD #1,A */
        0x75, 0xf8, 0x00, 0x08, 0x00, 0x0f, /* PORTW AL,PA0F */
        0x74, 0xf8, 0x03, 0x01, 0x00, 0x01  /* PORTR PA01, D:0301 */
    };
    Dct3Machine mach;
    const uint64_t equality = 1200u;
    const uint64_t now = equality + after_qs_start;

    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_RATIO_NUM", "7", 1);
    setenv("DSP54_RATIO_DEN", "2", 1);
    machine_init(&mach, &model_3310);
    mach.mad2.mem = calloc(0x100000u, 1);
    CHECK(mach.mad2.mem != NULL);
    if (!mach.mad2.mem)
        return;
    mach.mad2.mem_mask = 0xfffffu;
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    Dsp54BridgeCtx *bridge = mach.mad2.dsp_backend;
    CHECK(bridge && bridge->dsp);
    if (!bridge || !bridge->dsp)
        goto cleanup;

    mach.mad2.rtc_mono = now;
    bridge->tick_svc = machine_dsp_tick_services(&mach);
    CHECK(test_deliver_rom6_receiver(bridge));
    CobbaRfState *rf = bridge->tick_svc.radio.rf;
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    /* Establish count zero at equality from the prior quarter-symbol,
     * before the first DSP clock in any of these grants. */
    timed_output_test_clock(bridge, equality - GSM_QS_PER_MCU_CYCLE);
    c54x_port_write(bridge, 0x0eu, 4999u);
    c54x_port_write(bridge, 0x0du, 4999u);
    c54x_port_write(bridge, 0x03u, 0x0105u);
    CHECK(cobba_rf_fifo_count(&owner) == 0u);

    if (edge == PA09_ALREADY_ARMED || edge == PA09_ARM_NEXT)
        cobba_rf_clock_block(&owner, 1u, 0u);
    bool pa04 = edge == PA04_ALREADY_ARMED || edge == PA04_ARM_NEXT ||
                edge == PA04_AND_PA0F_ALREADY_ARMED;
    bool pa0f = edge == PA0F_ALREADY_ARMED || edge == PA0F_ARM_NEXT ||
                edge == PA04_AND_PA0F_ALREADY_ARMED;
    if (pa04 ||
        edge == PA09_ARM_WITH_PA04_PENDING) {
        timed_output_test_clock(bridge, equality);
        c54x_port_write(bridge, 0x01u, 0x1000u);
        c54x_port_write(bridge, 0x30u, 0x0100u);
        c54x_port_write(bridge, 0x31u, 0x47beu);
        c54x_port_write(bridge, 0x32u, 0x4400u);
    }
    if (pa0f) {
        timed_output_test_clock(bridge, equality);
        c54x_port_write(bridge, 0x01u, 0x0008u);
        if (edge != PA0F_ARM_NEXT)
            c54x_port_write(bridge, 0x0fu, 1u);
    }
    if (edge == PA09_ALREADY_ARMED) {
        timed_output_test_clock(bridge, equality);
        c54x_port_write(bridge, 0x09u, 1u);
        dsp54_fixture_program(bridge->dsp, read_before_edge,
                         sizeof read_before_edge);
    } else if (edge == PA09_ARM_NEXT) {
        dsp54_fixture_program(bridge->dsp, write_then_read,
                         sizeof write_then_read);
    } else if (edge == PA04_ALREADY_ARMED || edge == PA0F_ALREADY_ARMED ||
               edge == PA04_AND_PA0F_ALREADY_ARMED) {
        if (pa04)
            c54x_port_write(bridge, 0x04u, 1u);
        dsp54_fixture_program(bridge->dsp, read_output_request,
                         sizeof read_output_request);
    } else if (edge == PA04_ARM_NEXT) {
        dsp54_fixture_program(bridge->dsp, arm_then_read_output,
                         sizeof arm_then_read_output);
    } else if (edge == PA0F_ARM_NEXT) {
        dsp54_fixture_program(bridge->dsp, arm_then_read_slot,
                         sizeof arm_then_read_slot);
    } else {
        if (edge == PA09_ARM_WITH_PA04_PENDING)
            c54x_port_write(bridge, 0x04u, 64u);
        dsp54_fixture_program(bridge->dsp, program, sizeof program);
    }
    timed_output_test_clock(bridge, now);
    bridge->dsp_run = 1;
    bridge->sem.dsp_advanced_cycle = now - grant_mcu_clocks;
    DspTickServices services = bridge->tick_svc;
    uint16_t before_read = dsp54_data_peek(bridge->dsp, 0x0301u);
    c54x_native_tick_fast(bridge, &services);
    CHECK(!dsp54_halted(bridge->dsp));
    CHECK(dsp54_elapsed_cycles(bridge->dsp) == grant_mcu_clocks * 7u / 2u);
    if (grant_mcu_clocks == 2 && (pa04 || pa0f || edge == PA09_ARM_NEXT)) {
        /* The interrupt is already visible. The second port access still
         * owes the bus wait. Resume through its issue clock separately. */
        CHECK(dsp54_data_peek(bridge->dsp, 0x0301u) == before_read);
        if (edge == PA09_ARM_NEXT)
            CHECK(cobba_rf_fifo_count(&owner) == 32u);
        mach.mad2.rtc_mono += 2;
        services = machine_dsp_tick_services(&mach);
        c54x_native_tick_fast(bridge, &services);
        CHECK(!dsp54_halted(bridge->dsp));
        CHECK(dsp54_elapsed_cycles(bridge->dsp) == 14u);
    }
    if (pa04 || pa0f) {
        uint16_t mask = (pa04 ? 0x1000u : 0u) | (pa0f ? 0x0008u : 0u);
        if (edge != PA04_ARM_NEXT && edge != PA0F_ARM_NEXT)
            CHECK((dsp54_data_peek(bridge->dsp, 0x0300u) & mask) == 0u);
        CHECK((dsp54_data_peek(bridge->dsp, 0x0301u) & mask) == mask);
        if (pa04)
            CHECK(!bridge->timed_output.pending);
        if (pa0f) {
            CHECK(bridge->slottimer_fires == 1u);
            CHECK(bridge->slottimer_deadline == now + 5000u * GSM_QS_PER_MCU_CYCLE);
        }
        goto cleanup;
    }
    /* The three-clock grant issues the posted write but cannot retire it. */
    if (grant_mcu_clocks == 1u)
        CHECK(dsp54_insn_count(bridge->dsp) == 1u);
    CHECK(bridge->pa09_compare.generation == 1u);
    CHECK(bridge->pa09_compare.opportunity_index == 1u);
    CHECK(bridge->pa09_compare.deadline_rtc_mono ==
          equality + ((edge == PA09_ARM_CURRENT ||
                       edge == PA09_ARM_WITH_PA04_PENDING) ? 384u : 396u));
    CHECK(cobba_rf_fifo_count(&owner) == (edge == PA09_ARM_NEXT ? 31u : 32u));
    if (edge == PA09_ARM_WITH_PA04_PENDING)
        CHECK(bridge->timed_output.pending &&
              bridge->timed_output.deadline_rtc_mono == equality + 64u * GSM_QS_PER_MCU_CYCLE);
    Dsp54Status irq;
    dsp54_status(bridge->dsp, &irq);
    CHECK((irq.ifr_known & irq.ifr & 1u) != 0u);
    if (!after_qs_start)
        test_rom6_counter_rewrite_at_equality(&mach, bridge, now);

cleanup:
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
    free(mach.mad2.mem);
}

static void pa09_probe_cadence_child(void)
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
    uint32_t busy_fifo_generation;
    unsigned busy_fifo_head;
    uint16_t busy_fifo_words[32];
    uint32_t busy_fifo_blocks[32];
    uint64_t host_cycle_before, block_next_before;
    uint64_t first_deadline, load_deadline;
    uint64_t busy_deadline, late_deadline, generation;
    unsigned i;
    int join_expected;

    unsetenv("DSP54_ROM6_PA09_COMPARE_PROBE");
    unsetenv("DSP54_ROM6_PA09_CADENCE_PROBE");
    unsetenv("DSP54_ROM6_DESCRIPTOR_ORACLE_FIXTURE");
    join_expected = getenv("DSP54_FCCH_REQUEST_JOIN") != NULL &&
                    getenv("DSP54_PRIVATE_OBS") != NULL;
    setenv("DSP54_COSIM", "1", 1);
    memset(&g_hot_env, 0, sizeof g_hot_env);
    g_hot_env.init = 1;
    g_hot_env.ctsi_rx_block_clock = 1;
    machine_init(&mach, &model_3310);
    c = (Dsp54BridgeCtx *)mach.mad2.dsp_backend;
    CHECK(c != NULL);
    CHECK(mach.dsp_image.protocol == DSP54_RF_PROTOCOL_ROM6);
    if (!c)
        return;

    /* Before the first guest port writes, no PA09 generation is active. */
    {
        uint8_t snapshot[64] = { 0 };
        DspHostServices services = machine_dsp_services(&mach);
        CHECK(c->dsp == NULL);
        CHECK(mad2_dsp_c54x.snapshot_size(c) == 0u);
        CHECK(mad2_dsp_c54x.snapshot_save(c, snapshot, sizeof snapshot) != 0);
        CHECK(mad2_dsp_c54x.snapshot_load(
                  c, snapshot, sizeof snapshot, &services) != 0);
    }
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    CHECK(c->dsp != NULL && c->pa09_compare.mode == DSP54_PA09_PROBE_DISABLED);
    if (!c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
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

    /* Use the same real handset-backed physical producer fixture as the
     * one-shot control. PA09/P0D/P0E may schedule attempts, but must not
     * mutate the ordinary block clock or MCU request latch. */
    searchdwell_attach_rf(c, 600u);
    rf = c->tick_svc.radio.rf;
    owner = cobba_rf_owner_from_state(rf);
    CHECK(rf != NULL && cobba_rf_enabled(&owner));
    if (!rf)
        return;
    CHECK(test_deliver_rom6_receiver(c));
    if (join_expected &&
        c->rf_frame_counter.counter.epoch_generation == 0u)
        c->rf_frame_counter.counter.epoch_generation = 1u;
    rf->radio.on = 1u;
    rf->handset.rx_enabled = 0u;
    c->tick_svc.radio.dsp_image_protocol =
        (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    c->requests.pending = 0u;
    c->rf_block_next = 0u;
    c->rf_block_generation = 19u;
    c->sem.rxstream_on = 0u;
    c->sem.host_cycle = 12345u;
    c54x_port_write(c, 0x03u, 0x0104u);
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(rf->radio.on != 0u);
    CHECK((c->port3_latch & 1u) != 0u);

    timed_output_test_clock(c, 1200u);
    c54x_port_write(c, 0x0Eu, 7u);
    c54x_port_write(c, 0x0Du, 0u);
    generation_before = c->pa09_compare.generation;
    c54x_port_write(c, 0x09u, 4u);
    first_deadline = c->pa09_compare.deadline_rtc_mono;
    CHECK(c->pa09_compare.mode == DSP54_PA09_PROBE_CADENCE);
    CHECK(c->pa09_compare.generation == generation_before + 1u);
    CHECK(c->pa09_compare.pending != 0u);

    /* Live load and top writes rephase one generation in place. */
    c54x_port_write(c, 0x0Du, 6u);
    load_deadline = c->pa09_compare.deadline_rtc_mono;
    CHECK(c->pa09_compare.generation == generation_before + 1u);
    CHECK(c->pa09_compare.pending != 0u);
    CHECK(load_deadline != first_deadline);
    c54x_port_write(c, 0x0Eu, 8u);
    CHECK(c->rf_frame_counter.counter.top == 8u);
    CHECK(c->pa09_compare.generation == generation_before + 1u);
    CHECK(c->pa09_compare.pending != 0u);
    CHECK(c->pa09_compare.deadline_rtc_mono != load_deadline);
    CHECK(cobba_rf_fifo_count(&owner) == 0u);
    CHECK(c->requests.pending == 0u);

    now = (Dsp54MachineStamp){ c->pa09_compare.deadline_rtc_mono,
                               c->pa09_compare.deadline_rtc_mono };
    first_deadline = now.mono_cycles;
    host_cycle_before = c->sem.host_cycle;
    block_next_before = c->rf_block_next;
    fifo_generation_before = rf->handset.fifo_block_generation;
    dsp54_status(c->dsp, &irq_status);
    CHECK((irq_status.ifr_known & 0x0001u) != 0u);
    CHECK((irq_status.ifr & 0x0001u) == 0u);
    /* Cadence accounting is independent of P03 live-edge acquisition. */
    dsp54_bridge_pa09_probe_acquisition_close(c);
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_PRODUCED);
    CHECK(result.produced_words == 32u && result.irq_requested != 0u);
    CHECK(result.fifo_generation != fifo_generation_before);
    CHECK(result.fifo_generation == rf->handset.fifo_block_generation);
    CHECK(cobba_rf_fifo_count(&owner) == 32u);
    CHECK(c->pa09_compare.opportunity_index == 1u);
    CHECK(c->pa09_compare.skipped_opportunities == 0u);
    CHECK(c->pa09_compare.pending != 0u && c->pa09_compare.inflight == 0u);
    CHECK(c->pa09_compare.deadline_rtc_mono == first_deadline + 384u);
    CHECK(c->requests.pending == 0u);
    CHECK(c->sem.host_cycle == host_cycle_before);
    CHECK(c->rf_block_next == block_next_before);
    CHECK(c->rf_block_generation == 19u);
    dsp54_status(c->dsp, &irq_status);
    CHECK((irq_status.ifr_known & 0x0001u) != 0u);
    CHECK((irq_status.ifr & 0x0001u) != 0u);
    for (i = 0u; i < 32u; ++i) {
        unsigned slot = (rf->handset.fifo_head + i) % RF_FIFO_WORDS;
        CHECK(rf->handset.fifo_src_block[slot] == result.fifo_generation);
    }
    for (i = 0u; i < 32u; ++i) {
        (void)c54x_port_read(c, 0x27u);
        CHECK(cobba_rf_last_sample_from_fifo(&owner));
        CHECK(!cobba_rf_last_sample_empty(&owner));
    }
    CHECK(cobba_rf_fifo_count(&owner) == 0u);

    /* A busy opportunity keeps the already queued physical FIFO intact and
     * consumes no DSP INT0. The next grid point is still a fresh opportunity. */
    /* This scheduler contract fixture isolates the ordinary FIFO-busy path
     * from the independently tested measured-phase one-shot lifecycle. */
    dsp54_bridge_pa09_probe_acquisition_invalidate(
        c, DSP54_PA09_ORIGIN_LIFECYCLE_EXPLICIT_INVALIDATE);
    cobba_rf_clock_quiet_block(&owner, 32u);
    CHECK(cobba_rf_fifo_count(&owner) == 32u);
    busy_fifo_generation = rf->handset.fifo_block_generation;
    busy_fifo_head = rf->handset.fifo_head;
    for (i = 0u; i < 32u; ++i) {
        unsigned slot = (busy_fifo_head + i) % RF_FIFO_WORDS;
        busy_fifo_words[i] = rf->handset.fifo[slot];
        busy_fifo_blocks[i] = rf->handset.fifo_src_block[slot];
    }
    dsp54_interrupt_clear(c->dsp, 16);
    dsp54_status(c->dsp, &irq_status);
    CHECK((irq_status.ifr & 0x0001u) == 0u);
    busy_deadline = c->pa09_compare.deadline_rtc_mono;
    now.mono_cycles = busy_deadline;
    now.dsp_steps = busy_deadline;
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_FIFO_BUSY);
    CHECK(result.produced_words == 0u && result.irq_requested == 0u);
    CHECK(c->pa09_compare.opportunity_index == 2u);
    CHECK(c->pa09_compare.skipped_opportunities == 1u);
    CHECK(c->pa09_compare.pending != 0u && c->pa09_compare.inflight == 0u);
    CHECK(c->pa09_compare.deadline_rtc_mono == busy_deadline + 384u);
    CHECK(cobba_rf_fifo_count(&owner) == 32u);
    CHECK(rf->handset.fifo_block_generation == busy_fifo_generation);
    CHECK(rf->handset.fifo_head == busy_fifo_head);
    for (i = 0u; i < 32u; ++i) {
        unsigned slot = (busy_fifo_head + i) % RF_FIFO_WORDS;
        CHECK(rf->handset.fifo[slot] == busy_fifo_words[i]);
        CHECK(rf->handset.fifo_src_block[slot] == busy_fifo_blocks[i]);
    }
    CHECK(c->requests.pending == 0u);
    dsp54_status(c->dsp, &irq_status);
    CHECK((irq_status.ifr & 0x0001u) == 0u);
    for (i = 0u; i < 32u; ++i)
        (void)c54x_port_read(c, 0x27u);
    CHECK(cobba_rf_fifo_count(&owner) == 0u);

    /* Service late by two grid slots: it makes one attempt, records the two
     * skipped slots, advances past now, and cannot catch up on a second call. */
    late_deadline = c->pa09_compare.deadline_rtc_mono;
    now.mono_cycles = late_deadline + 2u * 384u;
    now.dsp_steps = now.mono_cycles;
    fifo_generation_before = rf->handset.fifo_block_generation;
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_PRODUCED);
    CHECK(result.produced_words == 32u && result.irq_requested != 0u);
    CHECK(result.fifo_generation != fifo_generation_before);
    CHECK(c->pa09_compare.opportunity_index == 3u);
    CHECK(c->pa09_compare.skipped_opportunities == 3u);
    CHECK(c->pa09_compare.deadline_rtc_mono == now.mono_cycles + 384u);
    CHECK(cobba_rf_fifo_count(&owner) == 32u);
    CHECK(c->rf_block_next == block_next_before);
    for (i = 0u; i < 32u; ++i) {
        unsigned slot = (rf->handset.fifo_head + i) % RF_FIFO_WORDS;
        CHECK(rf->handset.fifo_src_block[slot] == result.fifo_generation);
    }
    generation = c->pa09_compare.generation;
    fifo_generation_before = rf->handset.fifo_block_generation;
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_NOT_DUE);
    CHECK(c->pa09_compare.generation == generation);
    CHECK(c->pa09_compare.opportunity_index == 3u);
    CHECK(rf->handset.fifo_block_generation == fifo_generation_before);
    CHECK(cobba_rf_fifo_count(&owner) == 32u);
    for (i = 0u; i < 32u; ++i)
        (void)c54x_port_read(c, 0x27u);

    /* A new guest PA09 write replaces cadence state and starts a new
     * per-generation opportunity/miss count without changing RF timing. */
    generation = c->pa09_compare.generation;
    c->tick_svc.clock.rtc_mono = now.mono_cycles;
    c->tick_svc.clock.dsp_steps = now.dsp_steps;
    c54x_port_write(c, 0x09u, 4u);
    CHECK(c->pa09_compare.generation == generation + 1u);
    CHECK(c->pa09_compare.target == 4u && c->pa09_compare.pending != 0u);
    CHECK(c->pa09_compare.opportunity_index == 0u);
    CHECK(c->pa09_compare.skipped_opportunities == 0u);

    /* A real receiver-enabled -> closed edge cancels the pending grid.
     * Reopen does not resume it; only another guest PA09 write can re-arm. */
    c->tick_svc.clock.rtc_mono = now.mono_cycles;
    c->tick_svc.clock.dsp_steps = now.dsp_steps;
    c54x_port_write(c, 0x03u, 0x0104u);
    CHECK(c->pa09_compare.pending == 0u);
    CHECK(c->pa09_compare.cancel_reason == DSP54_PA09_CANCEL_RX_CLOSED);
    c54x_port_write(c, 0x03u, 0x0105u);
    CHECK(c->pa09_compare.pending == 0u);
    now.mono_cycles += 384u;
    now.dsp_steps += 384u;
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_NOT_DUE);
    CHECK(cobba_rf_fifo_count(&owner) == 0u);

    /* Reset retires an armed generation; destruction below exercises the
     * same lifecycle with a pending cadence and no stale delivery on reuse. */
    timed_output_test_clock(c, now.mono_cycles);
    c54x_port_write(c, 0x09u, 3u);
    CHECK(c->pa09_compare.pending != 0u);
    machine_dsp_backend_reset(&mach, mad2_active_dsp(&mach.mad2));
    CHECK(c->pa09_compare.pending == 0u && c->pa09_compare.inflight == 0u);
    mad2_dsp_c54x_ensure_init(&mach.mad2);
    CHECK(c->dsp != NULL && c->pa09_compare.mode == DSP54_PA09_PROBE_DISABLED);
    CHECK(c->pa09_compare.pending == 0u);
    c->tick_svc = machine_dsp_tick_services(&mach);
    searchdwell_attach_rf(c, 600u);
    rf = c->tick_svc.radio.rf;
    owner = cobba_rf_owner_from_state(rf);
    CHECK(test_deliver_rom6_receiver(c));
    result = dsp54_bridge_pa09_probe_service(c, now, c->sem.host_cycle, &owner);
    CHECK(result.status == DSP54_RF_PROBE_NOT_DUE);
    timed_output_test_clock(c, now.mono_cycles);
    c54x_port_write(c, 0x0Eu, 8u);
    c54x_port_write(c, 0x0Du, 0u);
    c54x_port_write(c, 0x09u, 3u);
    CHECK(c->pa09_compare.pending != 0u);

    /* This section isolates the legacy capture scheduler reducer. Close P03
     * acquisition before explicitly seeding its validated phase identity. */
    dsp54_bridge_pa09_probe_acquisition_close(c);
    CHECK(c->pa09_compare.acquisition_origin_pending == 0u);
    CHECK(c->pa09_compare.acquisition_origin_valid == 0u);
    /* A far signal-derived opportunity is a separate physical capture, not
     * a long-held PA09 compare. Exercise its exact target boundary, parity,
     * identity, expiry, and FIFO-collision failure paths. */
    {
        CobbaRadioFcchSignal *signal = &rf->radio.acquisition.fcch_signal;
        uint16_t channel = cobba_rf_receiver_channel(&owner);
        uint32_t generation_before;
        uint32_t rf_block_generation_before;
        uint64_t bts_clock_before, bts_emit_before;
        uint64_t rf_block_next_before, host_cycle_before;
        uint64_t fixture_owner_epoch;
        uint32_t fixture_counter_epoch, fixture_stream_epoch;
        Dsp54RfScheduleSnapshot schedule_before, schedule_after;
        Dsp54RfProducerResult capture;

        c54x_port_write(c, 0x03u, 0x0105u);
        rf->radio.on = 1u;
        rf->handset.rx_enabled = 1u;
        rf->bts_on = 1;
        rf->radio.acquisition.rpf = 5000;
        memset(signal, 0, sizeof *signal);
        signal->detector_ready = 1u;
        signal->anchor_valid = 1u;
        signal->owner_epoch = 1u;
        signal->counter_epoch = 1u;
        signal->anchor_owner_epoch = 1u;
        signal->anchor_counter_epoch = 1u;
        signal->anchor_stream_epoch = 1u;
        signal->anchor_qs = 100000u;
        signal->lattice_period_qs = 50000u;
        signal->anchor_residual_qs = 0;
        signal->anchor_arfcn = channel;
        signal->anchor_source = COBBA_RF_SAMPLE_SOURCE_FIFO;
        signal->anchor_confidence = 1u;
        rf->handset.fifo_head = 0u;
        rf->handset.fifo_count = 0u;
        rf->handset.source_seeded = 0;
        rf->bts_phase_qs = 0u;
        rf->bts_emit_qs = 0u;
        c->pa09_compare.pending = 0u;
        c->pa09_compare.inflight = 0u;
        c->pa09_compare.phase_request_qs = 100000u;
        c->pa09_compare.phase_projected_qs = 100000u;
        c->pa09_compare.phase_target_qs = 150000u;
        c->pa09_compare.phase_period_qs = 50000u;
        c->pa09_compare.phase_valid_until_qs = 200000u;
        c->pa09_compare.phase_owner_epoch = 1u;
        c->pa09_compare.phase_counter_epoch = 1u;
        c->pa09_compare.phase_stream_epoch = 1u;
        c->pa09_compare.phase_arfcn = channel;
        c->pa09_compare.phase_queued = 1u;
        c->pa09_compare.phase_capture_pending = 1u;
        rf->bts.clock.qs = 150031u;
        capture = dsp54_bridge_pa09_probe_service(
            c, (Dsp54MachineStamp){ 150031u, 150031u },
            c->sem.host_cycle, &owner);
        CHECK(capture.status == DSP54_RF_PROBE_NOT_DUE);
        CHECK(capture.irq_requested == 0u);
        CHECK(dsp54_bridge_pa09_probe_phase_capture_pending(c));
        CHECK(cobba_rf_fifo_count(&owner) == 0u);
        CHECK(c54x_port_read(c, 0x27u) == 0u);
        CHECK(cobba_rf_fifo_count(&owner) == 0u);

        rf->bts.clock.qs = 150032u;
        bts_clock_before = rf->bts.clock.qs;
        bts_emit_before = rf->bts_emit_qs;
        rf_block_next_before = c->rf_block_next;
        rf_block_generation_before = c->rf_block_generation;
        host_cycle_before = c->sem.host_cycle;
        schedule_before = dsp54_bridge_rf_schedule_snapshot(c);
        capture = dsp54_bridge_pa09_probe_service(
            c, (Dsp54MachineStamp){ 150032u, 150032u },
            c->sem.host_cycle, &owner);
        CHECK(capture.status == DSP54_RF_PROBE_PRODUCED);
        CHECK(capture.produced_words == 32u && capture.irq_requested != 0u);
        CHECK(!dsp54_bridge_pa09_probe_phase_capture_pending(c));
        CHECK(rf->handset.fifo_count == 32u);
        schedule_after = dsp54_bridge_rf_schedule_snapshot(c);
        CHECK(rf->bts.clock.qs == bts_clock_before);
        CHECK(rf->bts_emit_qs == bts_clock_before);
        CHECK(rf->bts_emit_qs >= bts_emit_before);
        CHECK(c->rf_block_next == rf_block_next_before);
        CHECK(c->rf_block_generation == rf_block_generation_before);
        CHECK(c->sem.host_cycle == host_cycle_before);
        CHECK(schedule_after.active_deadline == schedule_before.active_deadline);
        CHECK(schedule_after.retained_deadline ==
              schedule_before.retained_deadline);
        CHECK(schedule_after.rf_block_generation ==
              schedule_before.rf_block_generation);
        CHECK(schedule_after.retained_valid == schedule_before.retained_valid);
        if (join_expected) {
            CobbaRfSampleObserverContext *join = owner.producer_observer;
            CHECK(join != NULL);
            if (join) {
                CHECK(join->signal_join_armed != 0u);
                CHECK(join->signal_join.request_valid != 0u);
                CHECK(join->signal_join.producer_valid != 0u);
                CHECK(join->signal_join.producer.fifo_generation ==
                      capture.fifo_generation);
                CHECK(join->signal_join.producer.source_qs == 150000u);
                CHECK(join->signal_join.producer.source_arfcn == channel);
                CHECK(join->signal_join.producer.read_arfcn == channel);
                CHECK(join->signal_join.producer.physical != 0u);
            }
        }
        for (unsigned i = 0u; i < 32u; ++i) {
            unsigned slot = (rf->handset.fifo_head + i) % RF_FIFO_WORDS;
            CHECK(rf->handset.fifo_src_qs[slot] == 150000u + i);
            CHECK(rf->handset.fifo_src_arfcn[slot] == channel);
            CHECK(!rf->handset.fifo_src_from_capture[slot]);
        }
        for (unsigned i = 0u; i < 32u; ++i)
            (void)c54x_port_read(c, 0x27u);
        CHECK(rf->handset.fifo_count == 0u);
        if (join_expected && owner.producer_observer)
            CHECK(owner.producer_observer->signal_join.projection.sample_count ==
                  32u);

        /* A far target must not hold the PA09 compare inflight for a whole
         * FCCH period.  An intermediate due slot completes normally while
         * the separate capture opportunity remains pending. */
        signal->anchor_valid = 1u;
        signal->anchor_owner_epoch = 1u;
        signal->anchor_counter_epoch = 1u;
        signal->anchor_stream_epoch = 1u;
        signal->anchor_qs = 150000u;
        signal->anchor_residual_qs = 0;
        signal->anchor_arfcn = channel;
        signal->anchor_source = COBBA_RF_SAMPLE_SOURCE_FIFO;
        signal->anchor_confidence = 1u;
        signal->lattice_period_qs = 50000u;
        c->pa09_compare.pending = 1u;
        c->pa09_compare.inflight = 0u;
        c->pa09_compare.deadline_rtc_mono = 150000u;
        c->pa09_compare.phase_request_qs = 150000u;
        c->pa09_compare.phase_projected_qs = 150000u;
        c->pa09_compare.phase_target_qs = 200000u;
        c->pa09_compare.phase_period_qs = 50000u;
        c->pa09_compare.phase_valid_until_qs = 250000u;
        c->pa09_compare.phase_owner_epoch = 1u;
        c->pa09_compare.phase_counter_epoch = 1u;
        c->pa09_compare.phase_stream_epoch = 1u;
        c->pa09_compare.phase_arfcn = channel;
        c->pa09_compare.phase_queued = 1u;
        c->pa09_compare.phase_capture_pending = 1u;
        rf->bts.clock.qs = 150000u;
        generation_before = rf->handset.fifo_block_generation;
        capture = dsp54_bridge_pa09_probe_service(
            c, (Dsp54MachineStamp){ 150000u, 150000u },
            c->sem.host_cycle, &owner);
        CHECK(capture.status == DSP54_RF_PROBE_NO_PRODUCTION);
        CHECK(capture.irq_requested == 0u);
        CHECK(dsp54_bridge_pa09_probe_phase_capture_pending(c));
        CHECK(c->pa09_compare.pending != 0u &&
              c->pa09_compare.inflight == 0u);
        CHECK(rf->handset.fifo_count == 0u);
        CHECK(rf->handset.fifo_block_generation == generation_before);
        c->pa09_compare.pending = 0u;

        /* A valid odd target is rejected before clock_block's I-lane parity
         * clamp could silently move its source to target-1. */
        c->pa09_compare.phase_target_qs = 150001u;
        c->pa09_compare.phase_valid_until_qs = 200001u;
        c->pa09_compare.phase_request_qs = 100001u;
        c->pa09_compare.phase_projected_qs = 100001u;
        c->pa09_compare.phase_period_qs = 50000u;
        c->pa09_compare.phase_owner_epoch = 1u;
        c->pa09_compare.phase_counter_epoch = 1u;
        c->pa09_compare.phase_stream_epoch = 1u;
        c->pa09_compare.phase_arfcn = channel;
        c->pa09_compare.phase_queued = 1u;
        c->pa09_compare.phase_capture_pending = 1u;
        signal->anchor_qs = 100001u;
        signal->anchor_residual_qs = 1;
        rf->bts_emit_qs = 0u;
        rf->handset.fifo_count = 0u;
        generation_before = rf->handset.fifo_block_generation;
        rf->bts.clock.qs = 150033u;
        capture = dsp54_bridge_pa09_probe_service(
            c, (Dsp54MachineStamp){ 150033u, 150033u },
            c->sem.host_cycle, &owner);
        CHECK(capture.status != DSP54_RF_PROBE_PRODUCED);
        CHECK(capture.irq_requested == 0u);
        CHECK(rf->handset.fifo_block_generation == generation_before);
        CHECK(rf->handset.fifo_count == 0u);

        /* A late host service must roll the one-shot by the measured FCCH
         * period, not invoke a block at an arbitrary phase.  The original
         * opportunity remains live for the next exact target. */
        c->pa09_compare.phase_target_qs = 150000u;
        c->pa09_compare.phase_valid_until_qs = 200000u;
        c->pa09_compare.phase_request_qs = 100000u;
        c->pa09_compare.phase_projected_qs = 100000u;
        c->pa09_compare.phase_period_qs = 50000u;
        c->pa09_compare.phase_owner_epoch = 1u;
        c->pa09_compare.phase_counter_epoch = 1u;
        c->pa09_compare.phase_stream_epoch = 1u;
        c->pa09_compare.phase_arfcn = channel;
        c->pa09_compare.phase_queued = 1u;
        c->pa09_compare.phase_capture_pending = 1u;
        signal->anchor_qs = 100000u;
        signal->anchor_residual_qs = 0;
        signal->anchor_valid = 1u;
        signal->anchor_owner_epoch = 1u;
        signal->anchor_counter_epoch = 1u;
        signal->anchor_stream_epoch = 1u;
        signal->anchor_arfcn = channel;
        signal->anchor_source = COBBA_RF_SAMPLE_SOURCE_FIFO;
        signal->anchor_confidence = 1u;
        signal->lattice_period_qs = 50000u;
        rf->handset.fifo_count = 0u;
        generation_before = rf->handset.fifo_block_generation;
        rf->bts.clock.qs = 150033u;
        capture = dsp54_bridge_pa09_probe_service(
            c, (Dsp54MachineStamp){ 150033u, 150033u },
            c->sem.host_cycle, &owner);
        CHECK(capture.status == DSP54_RF_PROBE_NOT_DUE);
        CHECK(capture.irq_requested == 0u);
        CHECK(dsp54_bridge_pa09_probe_phase_capture_pending(c));
        CHECK(c->pa09_compare.phase_target_qs == 200000u);
        CHECK(rf->handset.fifo_block_generation == generation_before);
        CHECK(rf->handset.fifo_count == 0u);

        /* A detector stream rebind retires the opportunity before any
         * producer call; stale phase identity must never reach P27/INT0. */
        c->pa09_compare.phase_target_qs = 150000u;
        c->pa09_compare.phase_valid_until_qs = 200000u;
        c->pa09_compare.phase_request_qs = 100000u;
        c->pa09_compare.phase_projected_qs = 100000u;
        c->pa09_compare.phase_period_qs = 50000u;
        c->pa09_compare.phase_owner_epoch = 1u;
        c->pa09_compare.phase_counter_epoch = 1u;
        c->pa09_compare.phase_stream_epoch = 1u;
        c->pa09_compare.phase_arfcn = channel;
        c->pa09_compare.phase_queued = 1u;
        c->pa09_compare.phase_capture_pending = 1u;
        signal->anchor_stream_epoch = 2u;
        rf->bts.clock.qs = 150032u;
        generation_before = rf->handset.fifo_block_generation;
        capture = dsp54_bridge_pa09_probe_service(
            c, (Dsp54MachineStamp){ 150032u, 150032u },
            c->sem.host_cycle, &owner);
        CHECK(capture.status == DSP54_RF_PROBE_NO_PRODUCTION);
        CHECK(capture.irq_requested == 0u);
        CHECK(!dsp54_bridge_pa09_probe_phase_capture_pending(c));
        CHECK(rf->handset.fifo_block_generation == generation_before + 1u);
        CHECK(rf->handset.fifo_count == 0u);

        /* Validity is inclusive: once the master coordinate is beyond the
         * anchor's advertised lifetime, the pending capture fails closed.
         * Reset detector state after the preceding physical probe so a newly
         * confirmed edge cannot leak into this synthetic expiry case. */
        cobba_rf_fcch_reset(&rf->radio.acquisition);
        dsp54_bridge_pa09_probe_acquisition_close(c);
        signal = &rf->radio.acquisition.fcch_signal;
        fixture_owner_epoch = signal->owner_epoch;
        fixture_counter_epoch = signal->counter_epoch;
        fixture_stream_epoch = cobba_rf_fcch_stream_epoch(
            &rf->radio.acquisition);
        signal->anchor_valid = 1u;
        signal->anchor_owner_epoch = fixture_owner_epoch;
        signal->anchor_counter_epoch = fixture_counter_epoch;
        signal->anchor_stream_epoch = fixture_stream_epoch;
        signal->anchor_qs = 100000u;
        signal->anchor_arfcn = channel;
        signal->anchor_source = COBBA_RF_SAMPLE_SOURCE_FIFO;
        signal->anchor_confidence = 1u;
        signal->lattice_period_qs = 50000u;
        c->pa09_compare.phase_target_qs = 150000u;
        c->pa09_compare.phase_valid_until_qs = 150000u;
        c->pa09_compare.phase_request_qs = 100000u;
        c->pa09_compare.phase_projected_qs = 100000u;
        c->pa09_compare.phase_period_qs = 50000u;
        c->pa09_compare.phase_owner_epoch = fixture_owner_epoch;
        c->pa09_compare.phase_counter_epoch = fixture_counter_epoch;
        c->pa09_compare.phase_stream_epoch = fixture_stream_epoch;
        c->pa09_compare.phase_arfcn = channel;
        c->pa09_compare.phase_queued = 1u;
        c->pa09_compare.phase_capture_pending = 1u;
        rf->bts.clock.qs = 150001u;
        generation_before = rf->handset.fifo_block_generation;
        capture = dsp54_bridge_pa09_probe_service(
            c, (Dsp54MachineStamp){ 150001u, 150001u },
            c->sem.host_cycle, &owner);
        CHECK(capture.status == DSP54_RF_PROBE_NO_PRODUCTION);
        CHECK(capture.irq_requested == 0u);
        CHECK(!dsp54_bridge_pa09_probe_phase_capture_pending(c));
        CHECK(rf->handset.fifo_block_generation == generation_before);
        CHECK(rf->handset.fifo_count == 0u);

        /* An already active finite capture owns the RF transport.  The
         * autonomous opportunity must retire without calling the producer,
         * consuming capture state, or exposing an early P27 word.  Give it a
         * separate clean detector lifetime as well. */
        cobba_rf_fcch_reset(&rf->radio.acquisition);
        dsp54_bridge_pa09_probe_acquisition_close(c);
        signal = &rf->radio.acquisition.fcch_signal;
        fixture_owner_epoch = signal->owner_epoch;
        fixture_counter_epoch = signal->counter_epoch;
        fixture_stream_epoch = cobba_rf_fcch_stream_epoch(
            &rf->radio.acquisition);
        signal->anchor_valid = 1u;
        signal->anchor_owner_epoch = fixture_owner_epoch;
        signal->anchor_counter_epoch = fixture_counter_epoch;
        signal->anchor_stream_epoch = fixture_stream_epoch;
        signal->anchor_qs = 100000u;
        signal->anchor_arfcn = channel;
        signal->anchor_source = COBBA_RF_SAMPLE_SOURCE_FIFO;
        signal->anchor_confidence = 1u;
        signal->lattice_period_qs = 50000u;
        c->pa09_compare.phase_target_qs = 150000u;
        c->pa09_compare.phase_valid_until_qs = 200000u;
        c->pa09_compare.phase_request_qs = 100000u;
        c->pa09_compare.phase_projected_qs = 100000u;
        c->pa09_compare.phase_period_qs = 50000u;
        c->pa09_compare.phase_owner_epoch = fixture_owner_epoch;
        c->pa09_compare.phase_counter_epoch = fixture_counter_epoch;
        c->pa09_compare.phase_stream_epoch = fixture_stream_epoch;
        c->pa09_compare.phase_arfcn = channel;
        c->pa09_compare.phase_queued = 1u;
        c->pa09_compare.phase_capture_pending = 1u;
        rf->radio.capture_active = 1u;
        rf->bts.clock.qs = 150032u;
        generation_before = rf->handset.fifo_block_generation;
        capture = dsp54_bridge_pa09_probe_service(
            c, (Dsp54MachineStamp){ 150032u, 150032u },
            c->sem.host_cycle, &owner);
        CHECK(capture.status == DSP54_RF_PROBE_NO_PRODUCTION);
        CHECK(capture.irq_requested == 0u);
        CHECK(!dsp54_bridge_pa09_probe_phase_capture_pending(c));
        CHECK(rf->radio.capture_active != 0u);
        CHECK(rf->handset.fifo_count == 0u);
        CHECK(rf->handset.fifo_block_generation == generation_before);
        rf->radio.capture_active = 0u;

        /* FIFO occupancy invalidates the one-shot without calling the
         * producer or consuming/relabeling the existing word. */
        signal->anchor_qs = 100000u;
        signal->anchor_residual_qs = 0;
        c->pa09_compare.phase_target_qs = 150000u;
        c->pa09_compare.phase_valid_until_qs = 200000u;
        c->pa09_compare.phase_request_qs = 100000u;
        c->pa09_compare.phase_projected_qs = 100000u;
        c->pa09_compare.phase_period_qs = 50000u;
        c->pa09_compare.phase_owner_epoch = 1u;
        c->pa09_compare.phase_counter_epoch = 1u;
        c->pa09_compare.phase_stream_epoch = 1u;
        c->pa09_compare.phase_arfcn = channel;
        c->pa09_compare.phase_queued = 1u;
        c->pa09_compare.phase_capture_pending = 1u;
        rf->handset.fifo_count = 1u;
        rf->handset.fifo[rf->handset.fifo_head] = 0x1234u;
        generation_before = rf->handset.fifo_block_generation;
        CHECK(c54x_port_read(c, 0x27u) == 0u);
        CHECK(rf->handset.fifo_count == 1u);
        CHECK(rf->handset.fifo[rf->handset.fifo_head] == 0x1234u);
        rf->bts.clock.qs = 150032u;
        capture = dsp54_bridge_pa09_probe_service(
            c, (Dsp54MachineStamp){ 150032u, 150032u },
            c->sem.host_cycle, &owner);
        CHECK(capture.status != DSP54_RF_PROBE_PRODUCED);
        CHECK(capture.irq_requested == 0u);
        CHECK(!dsp54_bridge_pa09_probe_phase_capture_pending(c));
        CHECK(rf->handset.fifo_count == 1u);
        CHECK(rf->handset.fifo[rf->handset.fifo_head] == 0x1234u);
        CHECK(rf->handset.fifo_block_generation == generation_before);
        rf->handset.fifo_count = 0u;
    }

    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
    CHECK(mach.mad2.dsp_backend == NULL);
}
#endif
#endif /* TEST_DSP54_BRIDGE_CONTRACTS_PA09_CADENCE_H */
