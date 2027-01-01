#include "dsp54_bridge_test_common.h"

static int failures;

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; } } while (0)

static void test_serving_window(void)
{
    const Dsp54RfTopology plussa = DSP54_RF_TOPOLOGY_PLUSSA_CRFU;
    const Dsp54RfProtocol rom4 = DSP54_RF_PROTOCOL_ROM4;
    GsmRadioCaptureGeometry g = dsp54_rf_p04_geometry(rom4, 0x0299u, plussa, 0);
    CHECK(g.ordinary_lead_qs == 8u && g.assigned_lead_qs == 8u);
    g = dsp54_rf_p04_geometry(rom4, 0x0299u, plussa, 1);
    CHECK(g.ordinary_lead_qs == 0u && g.assigned_lead_qs == 8u);
    g = dsp54_rf_p04_geometry(rom4, 0x0FB4u, plussa, 1);
    CHECK(g.ordinary_lead_qs == 0u && g.assigned_lead_qs == 8u);
    g = dsp54_rf_p04_geometry(rom4, 0x0299u, DSP54_RF_TOPOLOGY_HAGAR, 1);
    CHECK(g.ordinary_lead_qs == 64u && g.assigned_lead_qs == 64u);
}

static void test_p03_compare_completion(void)
{
    const Dsp54RfTopology plussa = DSP54_RF_TOPOLOGY_PLUSSA_CRFU;
    /* A programmed capture may span the frame boundary with either
     * gate level. P03 falling consumes P04 before the next terminal. */
    CHECK(ctsi_p03_compare_completion(0x0154u, 0x0ED8u, 1, 0x0834u, plussa) == 0x0154u);
    CHECK(ctsi_p03_compare_completion(0x0155u, 0x0ED8u, 1, 0x0299u, plussa) == 0x0155u);
    CHECK(ctsi_p03_compare_completion(0x0155u, 0x0ED8u, 1, 0x3A98u, plussa) == 0x0155u);
    CHECK(ctsi_p03_compare_completion(0x0154u, 0x0ED8u, 1, 0u, plussa) == 0x0054u);
    CHECK(ctsi_p03_compare_completion(0x0105u, 0x0ED8u, 0, 0x0299u, plussa) == 0x0005u);
    CHECK(ctsi_p03_compare_completion(0x0154u, 0x0ED8u, 1, 0x0834u,
                                      DSP54_RF_TOPOLOGY_SUMMA_CRFU3) == 0x0054u);
    CHECK(ctsi_p03_compare_completion(
              0xA5A4u, 0x0ED8u, 0, 0u, DSP54_RF_TOPOLOGY_PLUSSA_CRFU) == 0xA5A4u);
    CHECK(ctsi_p03_compare_completion(
              0xA5A5u, 0x0ED8u, 0, 0u, DSP54_RF_TOPOLOGY_PLUSSA_CRFU) == 0xA4A5u);
    CHECK(ctsi_p03_compare_completion(
              0xA5A5u, 0x0BB8u, 1, 0u, DSP54_RF_TOPOLOGY_PLUSSA_CRFU) == 0xA5A5u);
    CHECK(ctsi_p03_compare_completion(
              0xA5A5u, 0x0ED8u, 1, 0u, DSP54_RF_TOPOLOGY_PLUSSA_CRFU) == 0xA4A5u);
    CHECK(ctsi_p03_compare_completion(
              0xA5A4u, 0x0ED8u, 1, 0u, DSP54_RF_TOPOLOGY_PLUSSA_CRFU) == 0xA4A4u);
    CHECK(ctsi_p03_compare_completion(
              0xA5A5u, 0x3A98u, 0, 0u, DSP54_RF_TOPOLOGY_PLUSSA_CRFU) == 0xA5A5u);
    CHECK(ctsi_p03_compare_completion(
              0xA5A5u, 0x3A98u, 1, 0u, DSP54_RF_TOPOLOGY_PLUSSA_CRFU) == 0xA5A5u);
}

/* Pre-epoch hunt producer allowance: the independent 32-qs producer may run
 * before the first SCH-derived local epoch only for immediate-profile hunt
 * windows (P04=0x0000/0x0299, no P29 transaction).  P04=0x0032 scan windows
 * stay on the shared compare, as do 0x0834 captures without their P0F
 * terminal and any window with a P29 transaction pending.  All predicates
 * use external port/bank latches only. */
static void test_rx_hunt_block_profiles(void)
{
    CHECK(mad2_dsp_c54x_test_rx_immediate_block_profile(0x0000u, 0, 0u, 0));
    CHECK(mad2_dsp_c54x_test_rx_immediate_block_profile(0x0299u, 0, 0u, 0));
    CHECK(!mad2_dsp_c54x_test_rx_immediate_block_profile(0x0032u, 0, 0u, 0));
    CHECK(!mad2_dsp_c54x_test_rx_immediate_block_profile(0x0834u, 0, 0u, 0));
    CHECK(mad2_dsp_c54x_test_rx_immediate_block_profile(
        0x0834u, 0, 0x01F4u, 1));
    CHECK(mad2_dsp_c54x_test_rx_immediate_block_profile(
        0x0834u, 0, 0x0ED8u, 1));
    CHECK(!mad2_dsp_c54x_test_rx_immediate_block_profile(
        0x0834u, 0, 0x0ED8u, 0));
    CHECK(!mad2_dsp_c54x_test_rx_immediate_block_profile(
        0x0834u, 1, 0x0ED8u, 1));
    CHECK(!mad2_dsp_c54x_test_rx_immediate_block_profile(
        0x0000u, 1, 0u, 0));
    CHECK(!mad2_dsp_c54x_test_rx_short_block_profile(0x0032u, 0));
    CHECK(mad2_dsp_c54x_test_rx_short_block_profile(0x0000u, 0));
    CHECK(!mad2_dsp_c54x_test_rx_short_block_profile(0x0000u, 1));
}

static void finish_gain_sweep(Dsp54RxSequence *rx, uint16_t profile)
{
    static const uint16_t words[] = {0x101Fu, 0x100Du, 0x13FDu, 0x139Cu, 0x13ECu};
    const unsigned count = sizeof words / sizeof words[0];
    for (unsigned i = 0; i < count; ++i) {
        Dsp54RxTransfer step = dsp54_rx_update(rx, words[i], true, profile);
        CHECK(step.sweep == (i + 1u == count));
        CHECK(!step.image && !step.capture);
    }
    CHECK(ctsi_measurement_p29_sweep_complete(rx->sweep));
}

static void test_receive_sequence(void)
{
    Dsp54RxSequence rx = { .epoch = FCCH_EPOCH_REFINEMENT };
    Dsp54RxTransfer step = dsp54_rx_update(&rx, 0x101Fu, false, 0x0834u);
    CHECK(!step.capture && !step.previous && rx.capture_step == 1u);
    step = dsp54_rx_update(&rx, 0x1000u, true, 0x0834u);
    CHECK(!step.capture && step.previous == 1u && !rx.capture_selected);
    step = dsp54_rx_update(&rx, 0x1031u, true, 0x0834u);
    CHECK(step.capture && step.previous == 2u && rx.capture_selected);

    Dsp54RxClose edge = dsp54_rx_close(&rx, 3544865u, 0x0834u, 0x3A98u);
    CHECK(edge.refining && edge.complete && edge.terminal && edge.released);
    CHECK(rx.epoch == FCCH_EPOCH_READY && rx.origin_qs == 3515000u);
    CHECK(!rx.capture_selected && !rx.frame_hold && !rx.sweep && !rx.image);

    /* A numeric sweep cannot invalidate a pending, complete FCCH window. */
    finish_gain_sweep(&rx, 0x0032u);
    rx.acquisition_step = 1u;
    rx.capture_selected = 1u;
    edge = dsp54_rx_close(&rx, 5505474u, 0x0032u, 0x3A98u);
    CHECK(edge.refining && !edge.complete && !edge.terminal && !edge.released);
    CHECK(rx.epoch == FCCH_EPOCH_READY && rx.origin_qs == 3515000u);
    CHECK(rx.acquisition_step == 1u && rx.capture_selected && !rx.sweep);

    /* After commit the gain sweep owns release. The phase compare keeps
     * its own selection, and a completed phase window holds frame INT0. */
    rx.epoch = FCCH_EPOCH_COMMITTED;
    finish_gain_sweep(&rx, 0x0834u);
    rx.compare_selected = 1u;
    edge = dsp54_rx_close(&rx, 5505474u, 0x0834u, 0x01F4u);
    CHECK(!edge.refining && edge.complete && !edge.terminal && edge.released);
    CHECK(rx.epoch == FCCH_EPOCH_CAPTURED && rx.origin_qs == 3515000u);
    CHECK(!rx.capture_selected && rx.compare_selected && rx.frame_hold);
}

static void test_fcch_origin(void)
{
    uint64_t fresh_qs = 0;
    CHECK(ctsi_fcch_sweep_origin(3544865u, 1, &fresh_qs));
    CHECK(fresh_qs == 3515000u);
    /* A close on FCCH retains that origin. A close between FCCH
     * frames resolves to the last completed opportunity. */
    CHECK(ctsi_fcch_sweep_origin(5505474u, 1, &fresh_qs));
    CHECK(fresh_qs == 5505000u);
    CHECK(ctsi_fcch_sweep_origin(5403909u, 1, &fresh_qs));
    CHECK(fresh_qs == 5355000u);
}

static void test_pcm_frame_boundary_excludes_port_controls(void)
{
    Dct3Machine mach;
    Mad2 *m = NULL;

    /* NSE-1 System Module service manual p.3-31, Internal Audio Connections:
     * COBBA divides its 1.000 MHz PCMDClk by 125 and supplies an 8.0 kHz
     * PCMSClk to the DSP. One vec20 edge transfers one PCM sample. */
    CHECK(DCT3_CODEC_HZ == 8000u);
    CHECK(DCT3_ARM_HZ / DCT3_CODEC_HZ == 1625u);
    CHECK(DCT3_ARM_HZ % DCT3_CODEC_HZ == 0u);

    machine_init(&mach, &model_5110); m = &mach.mad2;
    CHECK(m->dsp_backend != NULL);

    pcm_contract_samples = 0u;
    pcm_contract_last = 0;
    m->pcm_sink = pcm_contract_sink;
    m->pcm_codec_seen = 0u;

    /* PA21 0x0A00/0x0600 brackets the physical PA27 transaction. PA20 is
     * likewise a legacy/control surface. None is an audio sample. */
    { Dsp54BridgeCtx *pc = (Dsp54BridgeCtx *)m->dsp_backend;
      pc->tick_svc = machine_dsp_tick_services(&mach);
      c54x_port_write(pc, 0x21u, 0x0A00u);
      c54x_port_write(pc, 0x20u, 0x1234u);
      c54x_port_write(pc, 0x21u, 0x0600u); }
    CHECK(pcm_contract_samples == 0u);

    /* The fixed-rate frame seam emits one held DXR value exactly once per
     * frame, including a repeated value (flat waveform portions are valid). */
    emu_audio_deliver_codec_frame(m, m->rtc_mono, 0x1234u);
    emu_audio_deliver_codec_frame(m, m->rtc_mono, 0x1234u);
    CHECK(pcm_contract_samples == 2u);
    CHECK(pcm_contract_last == (int16_t)0x1234u);

    /* Nearby-speaker RF pickup is an independent host voice: registration can
     * transmit while the real codec owns ch1 but emits no PCM frames. */
    {
        CobbaRfTxPending pending = {0};
        CobbaRfState *rf = &mach.cobba_rf;
        GsmBtsRxAssignment *assignment = &rf->radio.rx_assignment;

        /* This audio-only seam needs a current BTS-owned identity now that
         * native MDI configuration no longer creates RF assignments. */
        rf->bts.frozen = 1u;
        rf->bts.epoch = 1u;
        rf->bts.assignment_generation = 1u;
        assignment->valid = assignment->locked = assignment->config_frozen = 1u;
        assignment->channel_type = 8u;
        assignment->tn = 1u;
        assignment->subslot = 0u;
        assignment->tsc = 5u;
        assignment->arfcn = 1u;
        assignment->bsic = 5u;
        assignment->generation = 1u;
        assignment->config_epoch = 1u;
        assignment->source_seq = 1u;
        assignment->transaction_seq = 1u;
        pending.record.generation = 1u;
        pending.record.config_epoch = 1u;
        pending.record.lane = 0u;
        pending.deadline_cycle = 100000u;
        pending.cycles_per_qs = 12u;
        CHECK(rf_tx_air_enqueue(&rf->bts, &rf->radio,
                                &rf->observer, &pending) == 1);
        emu_audio_set_rf_interference(m, 2600u);
        m->audio_last_cyc = (pending.deadline_cycle * 48000u) / 13000000u;
        m->rtc_mono = pending.deadline_cycle + 625u * 12u + 100u;
        pcm_contract_rf_samples = 0u;
        pcm_contract_rf_nonzero = 0u;
        emu_audio_render(m, mad2_active_dsp(m));
        CHECK(pcm_contract_rf_samples != 0u);
        CHECK(pcm_contract_rf_nonzero != 0u);
        CHECK(pcm_contract_samples == 2u);

        /* The optional sideband must not alter an authoritative codec sample. */
        emu_audio_deliver_codec_frame(m, m->rtc_mono, 0u);
        CHECK(pcm_contract_samples == 3u);
        CHECK(pcm_contract_last == 0);
    }

    /* A subsequent control/flush pair still cannot duplicate the frame. */
    c54x_port_write(m->dsp_backend, 0x21u, 0x0A00u);
    c54x_port_write(m->dsp_backend, 0x21u, 0x0600u);
    CHECK(pcm_contract_samples == 3u);

    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

/* P0E and P0F are independent register writes into one live physical frame
 * counter. The 5625-qs P0E transient changes the modulus but does not create
 * a second fixed-phase source for P0F. */
static void test_p0e_p0f_share_live_frame_counter(void)
{
    Dsp54BridgeRfCounter timer;
    uint16_t count = 0u;
    uint64_t deadline = 0u;

    dsp54_bridge_rf_counter_init(&timer);
    CHECK(dsp54_bridge_rf_counter_write_top(&timer, 0x1387u, 0u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_bridge_rf_counter_write_load(&timer, 1000u, 0u) ==
          DSP54_RF_COUNTER_OK);
    dsp54_bridge_rf_counter_write_compare(&timer, 2000u);
    CHECK(dsp54_bridge_rf_counter_deadline(
              &timer, 0u, DSP54_RF_COUNTER_INCLUDE_CURRENT, &deadline) ==
          DSP54_RF_COUNTER_OK);
    CHECK(deadline == 12000u);

    /* At 500 qs the same source reads 1500. P0E=0x15F8 preserves that live
     * phase while changing the inclusive terminal to 5624 (period 5625). */
    CHECK(dsp54_bridge_rf_counter_read(&timer, 6000u, &count) ==
          DSP54_RF_COUNTER_OK);
    CHECK(count == 1500u);
    CHECK(dsp54_bridge_rf_counter_write_top(&timer, 0x15F8u, 6000u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(timer.counter.top == 0x15F8u);
    CHECK(dsp54_bridge_rf_counter_read(&timer, 6000u, &count) ==
          DSP54_RF_COUNTER_OK);
    CHECK(count == 1500u);

    /* P0F=3000 is an independent absolute compare against that same phase.
     * Restoring P0E=0x1387 preserves the compare and count source. */
    dsp54_bridge_rf_counter_write_compare(&timer, 3000u);
    CHECK(timer.compare_valid && timer.compare == 3000u);
    CHECK(dsp54_bridge_rf_counter_deadline(
              &timer, 6000u, DSP54_RF_COUNTER_INCLUDE_CURRENT, &deadline) ==
          DSP54_RF_COUNTER_OK);
    CHECK(deadline == 24000u);
    CHECK(dsp54_bridge_rf_counter_write_top(&timer, 0x1387u, 6000u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(timer.counter.top == 0x1387u);
    CHECK(timer.compare_valid && timer.compare == 3000u);
    CHECK(dsp54_bridge_rf_counter_read(&timer, 6000u, &count) ==
          DSP54_RF_COUNTER_OK);
    CHECK(count == 1500u);
    CHECK(dsp54_bridge_rf_counter_deadline(
              &timer, 6000u, DSP54_RF_COUNTER_INCLUDE_CURRENT, &deadline) ==
          DSP54_RF_COUNTER_OK);
    CHECK(deadline == 24000u);
}

/* P03 receive-gate and DBUS/HPI traffic are separate peripheral activity.
 * They must not move the live frame counter or its P0F compare. */
static void test_p03_and_dbus_do_not_move_p0f_counter(void)
{
    Dsp54 *dsp = dsp54_fixture_blank(DSP54_IMAGE_ROM4_PROGRAM);
    Dsp54BridgeRfCounter timer;
    uint16_t count_before = 0u, count_after = 0u;
    uint64_t deadline_before = 0u, deadline_after = 0u;

    CHECK(dsp != NULL);
    if (!dsp)
        return;
    dsp54_bridge_rf_counter_init(&timer);
    CHECK(dsp54_bridge_rf_counter_write_top(&timer, 0x1387u, 0u) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_bridge_rf_counter_write_load(&timer, 1700u, 0u) ==
          DSP54_RF_COUNTER_OK);
    dsp54_bridge_rf_counter_write_compare(&timer, 3100u);
    CHECK(dsp54_bridge_rf_counter_read(&timer, 2400u, &count_before) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_bridge_rf_counter_deadline(
              &timer, 2400u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &deadline_before) == DSP54_RF_COUNTER_OK);

    /* The P03 receive-gate completion and an unrelated DBUS/HPI word write
     * are independent of P0E/P0F ownership. */
    CHECK(ctsi_p03_compare_completion(
              0x0105u, 0x0ED8u, 1, 0u, DSP54_RF_TOPOLOGY_PLUSSA_CRFU) == 0x0005u);
    dsp54_hpi_write(dsp, 0x000100A8u, 0x3333u);
    CHECK(dsp54_hpi_read(dsp, 0x000100A8u) == 0x3333u);
    CHECK(dsp54_bridge_rf_counter_read(&timer, 2400u, &count_after) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_bridge_rf_counter_deadline(
              &timer, 2400u, DSP54_RF_COUNTER_INCLUDE_CURRENT,
              &deadline_after) == DSP54_RF_COUNTER_OK);
    CHECK(count_after == count_before);
    CHECK(deadline_after == deadline_before);
    dsp54_destroy(dsp);
}


int dsp54_bridge_synth_p0f_contract_tests(void)
{
    failures += dsp54_bridge_synth_decode_contract_tests();
    test_serving_window();
    test_p03_compare_completion();
    test_rx_hunt_block_profiles();
    test_receive_sequence();
    test_fcch_origin();
    test_pcm_frame_boundary_excludes_port_controls();
    test_p0e_p0f_share_live_frame_counter();
    test_p03_and_dbus_do_not_move_p0f_counter();
    return failures;
}
