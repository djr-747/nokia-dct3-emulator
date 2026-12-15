#include "dsp54_bridge_test_common.h"

static int failures;

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; } } while (0)

static void test_p03_compare_completion(void)
{
    CHECK(mad2_dsp_c54x_test_p03_compare_completion(
              0xA5A4u, 0x0ED8u, 0) == 0xA5A4u);
    CHECK(mad2_dsp_c54x_test_p03_compare_completion(
              0xA5A5u, 0x0ED8u, 0) == 0xA4A5u);
    CHECK(mad2_dsp_c54x_test_p03_compare_completion(
              0xA5A5u, 0x0BB8u, 1) == 0xA5A5u);
    CHECK(mad2_dsp_c54x_test_p03_compare_completion(
              0xA5A5u, 0x0ED8u, 1) == 0xA4A5u);
    CHECK(mad2_dsp_c54x_test_p03_compare_completion(
              0xA5A4u, 0x0ED8u, 1) == 0xA4A4u);
    CHECK(mad2_dsp_c54x_test_p03_compare_completion(
              0xA5A5u, 0x3A98u, 0) == 0xA5A5u);
    CHECK(mad2_dsp_c54x_test_p03_compare_completion(
              0xA5A5u, 0x3A98u, 1) == 0xA5A5u);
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
    CHECK(mad2_dsp_c54x_test_rx_block_async_contract(1, 0, 1, 1, 1, 1));
    CHECK(!mad2_dsp_c54x_test_rx_block_async_contract(1, 0, 1, 1, 0, 1));
    CHECK(mad2_dsp_c54x_test_rx_block_async_contract(1, 1, 1, 1, 0, 1));
    CHECK(!mad2_dsp_c54x_test_rx_block_async_contract(1, 0, 1, 1, 1, 0));
}

/* Stale hunt-origin contract.  The stored FCCH origin feeds a fixed
 * +103-frame capture/serve schedule (origin + 52*5000 + 32 + 51*5000).
 * Observed commit traffic: a prompt SCH transaction (~45 frames after the
 * hunt, origin 5100000 at now 5326534) stays committable, while a delayed
 * one (~160 frames after the hunt, origin 2745000 at now 3544865) has its
 * serving target in the past and refuses every retry.  Re-anchoring the
 * origin to the transaction's own frame restores a future target. */
static void test_fcch_origin_staleness(void)
{
    uint64_t fresh_qs = 0u;

    CHECK(!mad2_dsp_c54x_test_fcch_origin_stale(5100000u, 5326534u));
    CHECK(mad2_dsp_c54x_test_fcch_origin_stale(2745000u, 3544865u));
    CHECK(!mad2_dsp_c54x_test_fcch_origin_stale(0u, 3544865u));
    /* Boundary: the serving target itself counts as past. */
    CHECK(mad2_dsp_c54x_test_fcch_origin_stale(2745000u, 3260032u));
    CHECK(!mad2_dsp_c54x_test_fcch_origin_stale(2745000u, 3260031u));
    /* A re-anchored origin is committable at its own transaction time.
     * The +52-frame SCH schedule is defined from an FCCH frame, so the
     * recorded close frame (708, phase 45) resolves back to the FCCH
     * frame the refinement keyed on (703, phase 40). */
    CHECK(mad2_dsp_c54x_test_fcch_sweep_origin(3544865u, 1, &fresh_qs));
    CHECK(fresh_qs == 3515000u);
    CHECK(!mad2_dsp_c54x_test_fcch_origin_stale(fresh_qs, 3544865u));
    /* Hunt-close phasing contract (measured 5190 vs 5130 cosim runs).
     * A close already on an FCCH frame is unchanged (5130: close qs
     * 5505474 lands in frame 1101, phase 30).  A close off the FCCH grid
     * (5190: close qs 5403909 lands in frame 1080, phase 9) resolves to
     * the most recent FCCH frame at or before the close (frame 1071),
     * so the +52-frame target lands on SCH frame 1123 instead of the
     * non-SCH frame 1132. */
    CHECK(mad2_dsp_c54x_test_fcch_sweep_origin(5505474u, 1, &fresh_qs));
    CHECK(fresh_qs == 5505000u);
    CHECK(mad2_dsp_c54x_test_fcch_sweep_origin(5403909u, 1, &fresh_qs));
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

    /* Keep this focused fixture independent of a caller's capture setting;
     * the sink contract is exercised even when PCMCAP is not armed. */
    unsetenv("DSP54_PCMCAP");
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
    pcm_capture_codec_frame(m, 0x21u, 0x1234u, m->rtc_mono, DCT3_CODEC_HZ);
    pcm_capture_codec_frame(m, 0x21u, 0x1234u, m->rtc_mono, DCT3_CODEC_HZ);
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
        pcm_capture_codec_frame(m, 0x21u, 0u, m->rtc_mono, DCT3_CODEC_HZ);
        CHECK(pcm_contract_samples == 3u);
        CHECK(pcm_contract_last == 0);
    }

    /* A subsequent control/flush pair still cannot duplicate the frame. */
    c54x_port_write(m->dsp_backend, 0x21u, 0x0A00u);
    c54x_port_write(m->dsp_backend, 0x21u, 0x0600u);
    CHECK(pcm_contract_samples == 3u);

    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

static void test_p0f_start_compare_during_extended_period(void)
{
    Dsp54BridgeCtx c = {0};
    Dsp54MachineStamp now = {0};
    int retained;

    c.counter.count = 3934u;
    c.counter.period = 5625u;
    c.ctsi_p0f_phasebank.valid = 1;
    c.ctsi_p0f_phasebank.phase_qs = 4263u;

    CHECK(dsp54_ctsi_p0f_compare_phase(&c, now, 0x1072u, &retained) == 3934u);
    CHECK(!retained);
    CHECK(c.ctsi_p0f_phasebank.phase_qs == 4263u);
    CHECK(dsp54_ctsi_p0f_compare_phase(&c, now, 0x01f4u, &retained) == 4263u);
    CHECK(retained);

    c.ctsi_p0f_phasebank.phase_qs = 3182u;
    CHECK(dsp54_ctsi_p0f_compare_phase(&c, now, 0x1072u, &retained) == 3182u);
    CHECK(retained);

    c.counter.period = 5000u;
    c.ctsi_p0f_phasebank.phase_qs = 4263u;
    CHECK(dsp54_ctsi_p0f_compare_phase(&c, now, 0x1072u, &retained) == 4263u);
    CHECK(retained);
}

static void test_p0f_phasebank_survives_p0e_transient(void)
{
    static const uint32_t starts[2] = { 1234u, 4000u };

    for (unsigned i = 0; i < 2u; ++i) {
        Dsp54BridgeCtx c;
        Dct3Machine mach;
    Mad2 *m = &mach.mad2;
        uint32_t delta_a, delta_b;
        uint32_t visible_transient;
        uint32_t expected_phase;

        memset(&c, 0, sizeof c);
            c.slottimer_scale = 12;
        c.counter.valid = 1;
        c.counter.count = starts[i];
        c.counter.period = 5000u;
        c.counter.tick_cycle = 0u;

        /* A transient visible P0E domain is not a lawful seed for the fixed
         * P0F bank. */
        c.counter.period = 5625u;
        dsp54_ctsi_p0f_phasebank_seed(&c);
        CHECK(!c.ctsi_p0f_phasebank.valid);
        c.counter.period = 5000u;
        dsp54_ctsi_p0f_phasebank_seed(&c);
        CHECK(c.ctsi_p0f_phasebank.valid);

        /* First compare: the seed preserves the original 5000-qs phase. */
        m->rtc_mono = 1000u * 12u;
        delta_a = dsp54_ctsi_p0f_phasebank_delta(
            &c, dsp54_machine_stamp(m), (uint16_t)((starts[i] + 1000u + 2500u) % 5000u));
        CHECK(delta_a == 2500u);

        /* P0E=0x15F8 changes the visible terminal to 5625 qs.  The
         * independent P0F phase still advances by whole qsteps. */
        m->rtc_mono = 3000u * 12u;
        (void)dsp54_ctsi_p0f_phasebank_value(&c, dsp54_machine_stamp(m));
        c.counter.count = (c.counter.count + 3000u) % c.counter.period;
        c.counter.period = 5625u;
        c.counter.count = (c.counter.count + 4000u) % c.counter.period;
        m->rtc_mono = 7000u * 12u;
        (void)dsp54_ctsi_p0f_phasebank_value(&c, dsp54_machine_stamp(m));
        visible_transient = c.counter.count;
        expected_phase = (starts[i] + 7000u) % 5000u;
        CHECK(c.ctsi_p0f_phasebank.phase_qs == expected_phase);
        CHECK(visible_transient != expected_phase);

        /* P0E=0x1387 restores the visible 5000-qs terminal.  No frame is
         * lost or gained in the P0F compare delta. */
        c.counter.period = 5000u;
        m->rtc_mono = 9000u * 12u;
        (void)dsp54_ctsi_p0f_phasebank_value(&c, dsp54_machine_stamp(m));
        expected_phase = (starts[i] + 9000u) % 5000u;
        delta_b = dsp54_ctsi_p0f_phasebank_delta(
            &c, dsp54_machine_stamp(m), (uint16_t)((expected_phase + 1234u) % 5000u));
        CHECK(delta_b == 1234u);
        CHECK(c.ctsi_p0f_phasebank.phase_qs == expected_phase);
    }

    {
        Dsp54BridgeCtx c;
        memset(&c, 0, sizeof c);
        CHECK(!dsp54_ctsi_p0f_phasebank_owns_compare(&c));
        c.counter.valid = 1;
        c.ctsi_p0f_phasebank.valid = 1;

        /* Once seeded, the retained phase bank remains compare-eligible until
         * an external ownership edge consumes it. Counter terminal changes do
         * not implicitly release that separate bank. */
        c.ctsi_port0f_phasebank_selected =
            DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
        c.counter.period = 5000u;
        CHECK(dsp54_ctsi_p0f_phasebank_owns_compare(&c));
        c.counter.period = 5001u;
        CHECK(dsp54_ctsi_p0f_phasebank_owns_compare(&c));
        c.counter.period = 5625u;
        CHECK(dsp54_ctsi_p0f_phasebank_owns_compare(&c));
        c.counter.period = 9375u;
        CHECK(dsp54_ctsi_p0f_phasebank_owns_compare(&c));
        c.counter.period = 6000u;
        CHECK(dsp54_ctsi_p0f_phasebank_owns_compare(&c));
        c.ctsi_port0f_phasebank_selected =
            DSP54_CTSI_P0F_SELECTED_OFF;
        CHECK(!dsp54_ctsi_p0f_phasebank_owns_compare(&c));
        c.ctsi_port0f_phasebank_selected =
            DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
        c.ctsi_p0f_phasebank.valid = 0;
        c.counter.period = 5625u;
        CHECK(!dsp54_ctsi_p0f_phasebank_owns_compare(&c));
    }
}

static void test_p0f_two_stage_handoff(void)
{
    Dsp54BridgeCtx c;
    int visible_valid;
    int visible_frame_anchored;
    uint32_t visible_count;
    uint32_t visible_period;
    uint64_t visible_tick_cycle;
    uint32_t generation;
    uint32_t shadow_period;
    unsigned shadow_edges;
    int shadow_valid;
    unsigned visible_log_n;

    memset(&c, 0, sizeof c);
    c.slottimer_scale = 12;
    c.counter.valid = 1;
    c.counter.count = 100u;
    c.counter.period = 5000u;
    c.counter.tick_cycle = 0u;
    c.counter.generation = 17u;
    c.counter.shadow_valid = 1;
    c.counter.shadow_period = 9375u;
    c.counter.shadow_edges = 2u;
    c.ctsi_port0f_active_value = 0x01F4u;
    c.ctsi_port0f_active_phasebank = 1u;
    c.ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
    c.ctsi_p0f_phasebank.valid = 1;
    c.ctsi_p0f_phasebank.phase_qs = 300u;
    c.ctsi_p0f_phasebank.tick_cycle = 0u;
    visible_valid = c.counter.valid;
    visible_frame_anchored = c.counter.frame_anchored;
    visible_count = c.counter.count;
    visible_period = c.counter.period;
    visible_tick_cycle = c.counter.tick_cycle;
    generation = c.counter.generation;
    shadow_period = c.counter.shadow_period;
    shadow_edges = c.counter.shadow_edges;
    shadow_valid = c.counter.shadow_valid;
    visible_log_n = c.counter.log_n;

    /* The serving-return edge cannot consume a bank before traffic has been
     * observed, even when every other serving tuple is exact. */
    CHECK(!dsp54_ctsi_p0f_serving_return_guard(
              &c, 0x0155u, 0x0154u, 0x0834u));
    CHECK(dsp54_ctsi_p0f_serving_return(
              &c, 0x0155u, 0x0154u, 0x0834u) == 0);
    CHECK(c.ctsi_port0f_phasebank_selected ==
          DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC);
    CHECK(c.ctsi_p0f_phasebank.valid);

    /* Every external mark guard field is exact. */
    CHECK(!dsp54_ctsi_p0f_traffic_mark_guard(
              &c, 0x0054u, 0x0054u, 0x0299u));
    CHECK(!dsp54_ctsi_p0f_traffic_mark_guard(
              &c, 0x0055u, 0x0055u, 0x0299u));
    CHECK(!dsp54_ctsi_p0f_traffic_mark_guard(
              &c, 0x0055u, 0x0054u, 0x0298u));
    c.ctsi_port0f_active_value = 0x01F5u;
    CHECK(!dsp54_ctsi_p0f_traffic_mark_guard(
              &c, 0x0055u, 0x0054u, 0x0299u));
    c.ctsi_port0f_active_value = 0x01F4u;
    c.ctsi_port0f_active_phasebank = 0u;
    CHECK(!dsp54_ctsi_p0f_traffic_mark_guard(
              &c, 0x0055u, 0x0054u, 0x0299u));
    c.ctsi_port0f_active_phasebank = 1u;
    c.ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_OFF;
    CHECK(!dsp54_ctsi_p0f_traffic_mark_guard(
              &c, 0x0055u, 0x0054u, 0x0299u));
    c.ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
    c.counter.period = 5625u;
    CHECK(!dsp54_ctsi_p0f_traffic_mark_guard(
              &c, 0x0055u, 0x0054u, 0x0299u));
    c.counter.period = 5000u;
    c.ctsi_install_boundary.pending = 1u;
    CHECK(!dsp54_ctsi_p0f_traffic_mark_guard(
              &c, 0x0055u, 0x0054u, 0x0299u));
    c.ctsi_install_boundary.pending = 0u;
    c.ctsi_p0f_phasebank.valid = 0u;
    CHECK(!dsp54_ctsi_p0f_traffic_mark_guard(
              &c, 0x0055u, 0x0054u, 0x0299u));
    c.ctsi_p0f_phasebank.valid = 1u;

    /* The exact traffic close only records state 2.  It must not advance or
     * rewrite either phase domain, and compare eligibility remains truthy. */
    CHECK(dsp54_ctsi_p0f_traffic_mark_guard(
              &c, 0x0055u, 0x0054u, 0x0299u));
    CHECK(dsp54_ctsi_p0f_traffic_mark(
              &c, 0x0055u, 0x0054u, 0x0299u) == 1);
    CHECK(c.ctsi_port0f_phasebank_selected ==
          DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED);
    CHECK(c.counter.count == 100u && c.counter.tick_cycle == 0u);
    CHECK(c.ctsi_p0f_phasebank.valid &&
          c.ctsi_p0f_phasebank.phase_qs == 300u &&
          c.ctsi_p0f_phasebank.tick_cycle == 0u);
    CHECK(dsp54_ctsi_p0f_phasebank_owns_compare(&c));
    CHECK(!dsp54_ctsi_p0f_traffic_mark_guard(
              &c, 0x0055u, 0x0054u, 0x0299u));
    CHECK(dsp54_ctsi_p0f_traffic_mark(
              &c, 0x0055u, 0x0054u, 0x0299u) == 0);
    CHECK(c.ctsi_port0f_phasebank_selected ==
          DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED);
    /* A repeated install seed cannot rewrite a bank already waiting for the
     * serving-return edge. */
    dsp54_ctsi_p0f_phasebank_seed(&c);
    CHECK(c.ctsi_p0f_phasebank.valid &&
          c.ctsi_p0f_phasebank.phase_qs == 300u &&
          c.ctsi_p0f_phasebank.tick_cycle == 0u &&
          c.ctsi_port0f_phasebank_selected ==
              DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED);

    /* Serving-return tuple is distinct and exact. */
    CHECK(!dsp54_ctsi_p0f_serving_return_guard(
              &c, 0x0154u, 0x0154u, 0x0834u));
    CHECK(!dsp54_ctsi_p0f_serving_return_guard(
              &c, 0x0155u, 0x0155u, 0x0834u));
    CHECK(!dsp54_ctsi_p0f_serving_return_guard(
              &c, 0x0155u, 0x0154u, 0x0833u));
    c.ctsi_port0f_active_value = 0x01F5u;
    CHECK(!dsp54_ctsi_p0f_serving_return_guard(
              &c, 0x0155u, 0x0154u, 0x0834u));
    c.ctsi_port0f_active_value = 0x01F4u;
    c.ctsi_port0f_active_phasebank = 0u;
    CHECK(!dsp54_ctsi_p0f_serving_return_guard(
              &c, 0x0155u, 0x0154u, 0x0834u));
    c.ctsi_port0f_active_phasebank = 1u;
    c.counter.period = 5625u;
    CHECK(!dsp54_ctsi_p0f_serving_return_guard(
              &c, 0x0155u, 0x0154u, 0x0834u));
    c.counter.period = 5000u;
    c.ctsi_install_boundary.pending = 1u;
    CHECK(!dsp54_ctsi_p0f_serving_return_guard(
              &c, 0x0155u, 0x0154u, 0x0834u));
    c.ctsi_install_boundary.pending = 0u;
    c.ctsi_p0f_phasebank.valid = 0u;
    CHECK(!dsp54_ctsi_p0f_serving_return_guard(
              &c, 0x0155u, 0x0154u, 0x0834u));
    c.ctsi_p0f_phasebank.valid = 1u;

    CHECK(dsp54_ctsi_p0f_serving_return_guard(
              &c, 0x0155u, 0x0154u, 0x0834u));
    CHECK(dsp54_ctsi_p0f_serving_return(
              &c, 0x0155u, 0x0154u, 0x0834u) == 1);
    /* Serving-return is an ownership release only.  Every visible counter
     * field remains byte-for-byte unchanged; retained phase validity is
     * retired, but the hardware-selected compare path stays PRE_TRAFFIC so
     * its invalid bank falls through to the visible P10 counter. */
    CHECK(c.counter.valid == visible_valid);
    CHECK(c.counter.frame_anchored == visible_frame_anchored);
    CHECK(c.counter.count == visible_count);
    CHECK(c.counter.period == visible_period);
    CHECK(c.counter.tick_cycle == visible_tick_cycle);
    CHECK(c.counter.generation == generation);
    CHECK(c.counter.shadow_period == shadow_period);
    CHECK(c.counter.shadow_edges == shadow_edges);
    CHECK(c.counter.shadow_valid == shadow_valid);
    CHECK(c.counter.log_n == visible_log_n);
    CHECK(!c.ctsi_p0f_phasebank.valid);
    CHECK(c.ctsi_port0f_phasebank_selected ==
          DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC);
    CHECK(!dsp54_ctsi_p0f_phasebank_owns_compare(&c));
    CHECK(c.ctsi_port0f_active_value == 0x01F4u);
    CHECK(c.ctsi_port0f_active_phasebank == 1u);
    CHECK(c.counter.period == 5000u);
    CHECK(c.counter.generation == generation);
    CHECK(c.counter.shadow_period == shadow_period);
    CHECK(c.counter.shadow_edges == shadow_edges);
    CHECK(c.counter.shadow_valid == shadow_valid);

    /* A later exact seed starts a fresh pre-traffic state; it cannot return
     * until the next traffic mark and remains independently reusable. */
    c.counter.count = 700u;
    c.counter.tick_cycle = 240u;
    dsp54_ctsi_p0f_phasebank_seed(&c);
    CHECK(c.ctsi_p0f_phasebank.valid &&
          c.ctsi_port0f_phasebank_selected ==
              DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC);
    CHECK(dsp54_ctsi_p0f_serving_return(
              &c, 0x0155u, 0x0154u, 0x0834u) == 0);
    CHECK(dsp54_ctsi_p0f_traffic_mark(
              &c, 0x0055u, 0x0054u, 0x0299u) == 1);
    CHECK(dsp54_ctsi_p0f_serving_return(
              &c, 0x0155u, 0x0154u, 0x0834u) == 1);
    CHECK(c.counter.count == 700u && c.counter.tick_cycle == 240u);
    CHECK(!c.ctsi_p0f_phasebank.valid &&
          c.ctsi_port0f_phasebank_selected ==
              DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC);
    CHECK(!dsp54_ctsi_p0f_phasebank_owns_compare(&c));
    CHECK(dsp54_ctsi_p0f_serving_return(
              &c, 0x0155u, 0x0154u, 0x0834u) == 0);
}

/* New-assignment retire primitive.  A new IA is a new transaction, so the
 * stale cycle-1 traffic bank and install boundary retire unconditionally
 * and the TX epoch re-seeds from its retained SCH phase with the
 * generation advanced.  Production fires it lazily from the P0F program
 * path via dsp54_ctsi_p0f_retire_for_assignment (tested below). */
static void test_p0f_new_assignment(void)
{
    Dsp54HotEnv saved_env = g_hot_env;
    Dsp54BridgeCtx c;

    g_hot_env.ctsi_freeframe = 1;
    memset(&c, 0, sizeof c);
    c.slottimer_scale = 12;
    c.counter.valid = 1;
    c.counter.count = 1874u;
    c.counter.period = 5000u;
    c.counter.tick_cycle = 1000u;
    c.counter.generation = 11u;
    c.ctsi_p0f_phasebank.valid = 1;
    c.ctsi_p0f_phasebank.phase_qs = 3839u;
    c.ctsi_p0f_phasebank.tick_cycle = 1000u;
    c.ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED;
    c.ctsi_port0f_active_value = 0x01F4u;
    c.ctsi_port0f_active_phasebank = 1u;
    c.ctsi_install_boundary.pending = 1u;
    c.ctsi_install_boundary.arm_count = 3839u;
    c.ctsi_install_boundary.arm_tick_cycle = 1000u;
    c.tx_frame_epoch_valid = 1;
    c.tx_frame_epoch_next = 594065436u;
    c.tx_frame_epoch_phase_qs = 32u;
    c.tx_frame_epoch_generation = 7u;
    CHECK(dsp54_ctsi_p0f_new_assignment(&c) == 1);
    CHECK(!c.ctsi_p0f_phasebank.valid);
    CHECK(c.ctsi_port0f_phasebank_selected ==
          DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC);
    CHECK(!dsp54_ctsi_p0f_phasebank_owns_compare(&c));
    CHECK(c.ctsi_install_boundary.pending == 0u);
    CHECK(c.tx_frame_epoch_valid == 1);
    CHECK(c.tx_frame_epoch_phase_qs == 32u);
    CHECK(c.tx_frame_epoch_next == (32u + 5000u) * 12u);
    CHECK(c.tx_frame_epoch_generation == 8u);
    CHECK(c.counter.valid == 1 && c.counter.count == 1874u &&
          c.counter.period == 5000u && c.counter.tick_cycle == 1000u &&
          c.counter.generation == 11u);
    CHECK(c.ctsi_port0f_active_value == 0x01F4u);
    CHECK(c.ctsi_port0f_active_phasebank == 1u);

    /* With the freeframe probe off the bank still retires, but the TX
     * epoch is left exactly as found. */
    g_hot_env.ctsi_freeframe = 0;
    memset(&c, 0, sizeof c);
    c.slottimer_scale = 12;
    c.ctsi_p0f_phasebank.valid = 1;
    c.ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED;
    c.tx_frame_epoch_valid = 1;
    c.tx_frame_epoch_next = 594065436u;
    c.tx_frame_epoch_phase_qs = 32u;
    c.tx_frame_epoch_generation = 7u;
    CHECK(dsp54_ctsi_p0f_new_assignment(&c) == 1);
    CHECK(!c.ctsi_p0f_phasebank.valid);
    CHECK(c.tx_frame_epoch_valid == 1);
    CHECK(c.tx_frame_epoch_next == 594065436u);
    CHECK(c.tx_frame_epoch_generation == 7u);

    /* An epoch that never committed is left invalid rather than forged. */
    g_hot_env.ctsi_freeframe = 1;
    memset(&c, 0, sizeof c);
    c.slottimer_scale = 12;
    c.ctsi_p0f_phasebank.valid = 1;
    c.ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED;
    CHECK(dsp54_ctsi_p0f_new_assignment(&c) == 1);
    CHECK(!c.ctsi_p0f_phasebank.valid);
    CHECK(c.tx_frame_epoch_valid == 0);
    CHECK(c.tx_frame_epoch_next == 0u);
    CHECK(c.tx_frame_epoch_generation == 0u);

    g_hot_env = saved_env;
}

/* Lazy generation gate: only the first P0F program observed under a new
 * live assignment generation retires; same-generation (multi-compare
 * script), unassigned-idle and zero-generation inputs never do.  The
 * cookie arrives as plain values (no RF aggregate reference).  The
 * all-zero cell below is unidentified (ARFCN 0), which fails closed
 * to the full retire. */
static void test_p0f_retire_for_assignment(void)
{
    Dsp54HotEnv saved_env = g_hot_env;
    Dsp54BridgeCtx c;

    g_hot_env.ctsi_freeframe = 1;
    memset(&c, 0, sizeof c);
    c.slottimer_scale = 12;
    c.ctsi_p0f_phasebank.valid = 1;
    dsp54_ctsi_p0f_retire_for_assignment(&c, 1u, 0xA11CE1u, 0u, 0u);
    CHECK(!c.ctsi_p0f_phasebank.valid);

    /* Same generation again: no retire (bank stays as the DSP left it). */
    c.ctsi_p0f_phasebank.valid = 1;
    dsp54_ctsi_p0f_retire_for_assignment(&c, 1u, 0xA11CE1u, 0u, 0u);
    CHECK(c.ctsi_p0f_phasebank.valid == 1);

    /* Another bridge can encounter the same generation for the first time. */
    Dsp54BridgeCtx other = {0};
    other.ctsi_p0f_phasebank.valid = 1;
    dsp54_ctsi_p0f_retire_for_assignment(&other, 1u, 0xA11CE1u, 0u, 0u);
    CHECK(!other.ctsi_p0f_phasebank.valid);
    CHECK(c.ctsi_p0f_phasebank.valid == 1);

    /* New generation: retires again. */
    dsp54_ctsi_p0f_retire_for_assignment(&c, 1u, 0xA11CE2u, 0u, 0u);
    CHECK(!c.ctsi_p0f_phasebank.valid);

    /* Unassigned idle and zero generation never retire. */
    c.ctsi_p0f_phasebank.valid = 1;
    dsp54_ctsi_p0f_retire_for_assignment(&c, 0u, 0xBEEF01u, 0u, 0u);
    CHECK(c.ctsi_p0f_phasebank.valid == 1);
    dsp54_ctsi_p0f_retire_for_assignment(&c, 1u, 0u, 0u, 0u);
    CHECK(c.ctsi_p0f_phasebank.valid == 1);

    g_hot_env = saved_env;
}

/* Bank continuity across a new assignment, driven through the real P0F
 * program path (c54x_port_write).  Real HW runs ONE continuous CTSI
 * counter across assignments, so when the new-generation retire releases
 * a valid retained P0F bank, the visible counter (the post-retire compare
 * source) must continue the retained phase — never jump to a diverged
 * visible phase.  Era-1 (no retained bank), same-generation programs and
 * already-aligned banks pass through with the counter untouched. */
static void test_p0f_bank_continuity_across_assignment(void)
{
    Dsp54HotEnv saved_env = g_hot_env;
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *c;
    CobbaRfState *rf;
    char *saved_cosim = NULL;
    static const uint64_t T = 120000u; /* multiple of the 12-cycle scale */

    {
        const char *v = getenv("DSP54_COSIM");
        if (v)
            saved_cosim = strdup(v);
    }
    setenv("DSP54_COSIM", "1", 1);
    /* Deterministic P0F default path regardless of test order. */
    memset(&g_hot_env, 0, sizeof g_hot_env);
    g_hot_env.init = 1;

    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    mad2_dsp_c54x_ensure_init(m);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    if (!c)
        goto restore;
    c->slottimer_knob = 1;
    c->slottimer_scale = 12;
    c->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM4;
    c->selected_image_protocol_valid = 1u;
    c->tick_svc.clock.rtc_mono = T;
    c->tick_svc.clock.dsp_steps = 5000u;
    rf = (CobbaRfState *)calloc(1, sizeof *rf);
    CHECK(rf != NULL);
    if (!rf)
        goto destroy;
    c->tick_svc.radio.rf = rf;

    /* Leg 1: diverged era-2 shape — retained bank air-true at 3839, visible
     * counter lagging at 1874.  The new-generation retire must release the
     * bank AND rebase the visible counter onto the retained phase. */
    c->counter.valid = 1;
    c->counter.count = 1874u;
    c->counter.period = 5000u;
    c->counter.tick_cycle = T;
    c->ctsi_p0f_phasebank.valid = 1;
    c->ctsi_p0f_phasebank.phase_qs = 3839u;
    c->ctsi_p0f_phasebank.tick_cycle = T;
    c->ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
    c->ctsi_port0f_active_value = 0x01F4u;
    c->ctsi_port0f_active_phasebank = 1u;
    CHECK(dsp54_ctsi_p0f_phasebank_owns_compare(c));
    rf->radio.rx_assignment.valid = 1;
    rf->radio.rx_assignment.generation = 0xC0101u;
    c54x_port_write(c, 0x0F, 0x01F4u);
    CHECK(!c->ctsi_p0f_phasebank.valid);
    CHECK(c->ctsi_port0f_phasebank_selected ==
          DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC);
    CHECK(!dsp54_ctsi_p0f_phasebank_owns_compare(c));
    CHECK(c->counter.valid == 1 && c->counter.period == 5000u);
    CHECK(c->counter.count == 3839u);
    CHECK(c->counter.tick_cycle == T);

    /* Leg 2: same generation again — no retire, counter untouched. */
    c->counter.count = 1111u;
    c54x_port_write(c, 0x0F, 0x01F4u);
    CHECK(c->counter.count == 1111u);
    CHECK(c->counter.tick_cycle == T);

    /* Leg 3: era-1 passthrough — no retained bank at the new assignment. */
    c->ctsi_p0f_phasebank.valid = 0;
    c->ctsi_port0f_phasebank_selected = DSP54_CTSI_P0F_SELECTED_OFF;
    c->counter.valid = 1;
    c->counter.count = 2222u;
    c->counter.period = 5000u;
    c->counter.tick_cycle = T;
    rf->radio.rx_assignment.valid = 1;
    rf->radio.rx_assignment.generation = 0xC0102u;
    c54x_port_write(c, 0x0F, 0x01F4u);
    CHECK(!c->ctsi_p0f_phasebank.valid);
    CHECK(c->counter.count == 2222u);
    CHECK(c->counter.tick_cycle == T);

    /* Leg 4: aligned bank — the rebase is the identity, no disturbance. */
    c->ctsi_p0f_phasebank.valid = 1;
    c->ctsi_p0f_phasebank.phase_qs = 3000u;
    c->ctsi_p0f_phasebank.tick_cycle = T;
    c->ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
    c->counter.valid = 1;
    c->counter.count = 3000u;
    c->counter.period = 5000u;
    c->counter.tick_cycle = T;
    rf->radio.rx_assignment.valid = 1;
    rf->radio.rx_assignment.generation = 0xC0103u;
    c54x_port_write(c, 0x0F, 0x01F4u);
    CHECK(!c->ctsi_p0f_phasebank.valid);
    CHECK(c->counter.count == 3000u);
    CHECK(c->counter.tick_cycle == T);

    c->tick_svc.radio.rf = NULL;
    free(rf);
destroy:
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
restore:
    g_hot_env = saved_env;
    if (saved_cosim) {
        setenv("DSP54_COSIM", saved_cosim, 1);
        free(saved_cosim);
    } else {
        unsetenv("DSP54_COSIM");
    }
}

/* Same-cell assignment preserves the serving P0F bank, driven through
 * the real P0F program path (c54x_port_write).  6150 era-2 shape: at the
 * post-release assignment the retained bank is air-true (owns the
 * compares) while the visible counter has diverged onto a P0E transient
 * lattice.  The new assignment is on the SAME cell (arfcn/bsic equal),
 * so the BTS timebase never changed and the retained 5000-qs phase is
 * still true even across an SDCCH <-> TCH channel change: the retire
 * must preserve the bank (no invalidate, no visible rebase) while still
 * resetting the install boundary and TX epoch as a new transaction.  A
 * traffic-entangled bank (TRAFFIC_OBSERVED) belongs to the old
 * transaction and fully retires, as does anything on a genuinely new
 * cell — both fall through to the rebased visible counter. */
static void test_p0f_bank_preserved_across_same_cell(void)
{
    Dsp54HotEnv saved_env = g_hot_env;
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *c;
    CobbaRfState *rf;
    char *saved_cosim = NULL;
    static const uint64_t T = 120000u; /* multiple of the 12-cycle scale */

    {
        const char *v = getenv("DSP54_COSIM");
        if (v)
            saved_cosim = strdup(v);
    }
    setenv("DSP54_COSIM", "1", 1);
    /* Deterministic P0F default path regardless of test order. */
    memset(&g_hot_env, 0, sizeof g_hot_env);
    g_hot_env.init = 1;
    g_hot_env.ctsi_freeframe = 1;

    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    mad2_dsp_c54x_ensure_init(m);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    if (!c)
        goto restore;
    c->slottimer_knob = 1;
    c->slottimer_scale = 12;
    c->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM4;
    c->selected_image_protocol_valid = 1u;
    c->tick_svc.clock.rtc_mono = T;
    c->tick_svc.clock.dsp_steps = 5000u;
    rf = (CobbaRfState *)calloc(1, sizeof *rf);
    CHECK(rf != NULL);
    if (!rf)
        goto destroy;
    c->tick_svc.radio.rf = rf;

    /* Leg 1: first assignment on the channel — full retire + rebase, the
     * established new-transaction behaviour.  15284 shape: retained bank
     * air-true at 1555, visible counter diverged at 614. */
    c->counter.valid = 1;
    c->counter.count = 614u;
    c->counter.period = 5000u;
    c->counter.tick_cycle = T;
    c->ctsi_p0f_phasebank.valid = 1;
    c->ctsi_p0f_phasebank.phase_qs = 1555u;
    c->ctsi_p0f_phasebank.tick_cycle = T;
    c->ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
    c->ctsi_port0f_active_value = 0x01F4u;
    c->ctsi_port0f_active_phasebank = 1u;
    c->tx_frame_epoch_valid = 1;
    c->tx_frame_epoch_next = 594065436u;
    c->tx_frame_epoch_phase_qs = 32u;
    c->tx_frame_epoch_generation = 7u;
    CHECK(dsp54_ctsi_p0f_phasebank_owns_compare(c));
    rf->radio.rx_assignment.valid = 1;
    rf->radio.rx_assignment.generation = 0xD61501u;
    rf->radio.rx_assignment.channel_type = 8u;
    rf->radio.rx_assignment.tn = 2u;
    rf->radio.rx_assignment.subslot = 0u;
    rf->radio.rx_assignment.tsc = 5u;
    rf->radio.rx_assignment.arfcn = 1u;
    rf->radio.rx_assignment.bsic = 5u;
    c54x_port_write(c, 0x0F, 0x01F4u);
    CHECK(!c->ctsi_p0f_phasebank.valid);
    CHECK(!dsp54_ctsi_p0f_phasebank_owns_compare(c));
    CHECK(c->counter.count == 1555u);
    CHECK(c->counter.tick_cycle == T);
    CHECK(c->tx_frame_epoch_generation == 8u);

    /* Leg 2: same cell, different channel, new generation (post-release
     * SDCCH <-> TCH re-assignment with a clean bank) — the serving bank
     * is preserved untouched and keeps owning the compares; the visible
     * counter is NOT rebased.  The TX epoch still re-seeds as a new
     * transaction. */
    c->counter.valid = 1;
    c->counter.count = 700u;
    c->counter.period = 5000u;
    c->counter.tick_cycle = T;
    c->ctsi_p0f_phasebank.valid = 1;
    c->ctsi_p0f_phasebank.phase_qs = 2000u;
    c->ctsi_p0f_phasebank.tick_cycle = T;
    c->ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
    CHECK(dsp54_ctsi_p0f_phasebank_owns_compare(c));
    rf->radio.rx_assignment.valid = 1;
    rf->radio.rx_assignment.generation = 0xD61502u;
    rf->radio.rx_assignment.channel_type = 1u;
    rf->radio.rx_assignment.tn = 1u;
    rf->radio.rx_assignment.subslot = 0u;
    rf->radio.rx_assignment.tsc = 5u;
    rf->radio.rx_assignment.arfcn = 1u;
    rf->radio.rx_assignment.bsic = 5u;
    c54x_port_write(c, 0x0F, 0x01F4u);
    CHECK(c->ctsi_p0f_phasebank.valid == 1);
    CHECK(c->ctsi_p0f_phasebank.phase_qs == 2000u);
    CHECK(c->ctsi_p0f_phasebank.tick_cycle == T);
    CHECK(c->ctsi_port0f_phasebank_selected ==
          DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC);
    CHECK(dsp54_ctsi_p0f_phasebank_owns_compare(c));
    CHECK(c->counter.count == 700u);
    CHECK(c->counter.tick_cycle == T);
    CHECK(c->tx_frame_epoch_generation == 9u);

    /* Leg 3: same cell, new generation, but the retained bank is
     * traffic-entangled (TRAFFIC_OBSERVED) — it belongs to the old
     * transaction and fully retires: ownership released, visible
     * counter rebased onto the retained phase. */
    c->ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED;
    CHECK(dsp54_ctsi_p0f_phasebank_owns_compare(c));
    rf->radio.rx_assignment.valid = 1;
    rf->radio.rx_assignment.generation = 0xD61503u;
    rf->radio.rx_assignment.channel_type = 1u;
    rf->radio.rx_assignment.tn = 1u;
    rf->radio.rx_assignment.subslot = 0u;
    rf->radio.rx_assignment.tsc = 5u;
    rf->radio.rx_assignment.arfcn = 1u;
    rf->radio.rx_assignment.bsic = 5u;
    c54x_port_write(c, 0x0F, 0x01F4u);
    CHECK(!c->ctsi_p0f_phasebank.valid);
    CHECK(!dsp54_ctsi_p0f_phasebank_owns_compare(c));
    CHECK(c->ctsi_port0f_phasebank_selected ==
          DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC);
    CHECK(c->counter.count == 2000u);
    CHECK(c->counter.tick_cycle == T);

    /* Leg 4: genuinely new cell — full retire and fallback passthrough:
     * ownership released, visible counter rebased onto the retained
     * phase and serving as the compare source. */
    c->ctsi_p0f_phasebank.valid = 1;
    c->ctsi_p0f_phasebank.phase_qs = 2500u;
    c->ctsi_p0f_phasebank.tick_cycle = T;
    c->ctsi_port0f_phasebank_selected =
        DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC;
    c->counter.count = 900u;
    rf->radio.rx_assignment.valid = 1;
    rf->radio.rx_assignment.generation = 0xD61504u;
    rf->radio.rx_assignment.channel_type = 8u;
    rf->radio.rx_assignment.tn = 2u;
    rf->radio.rx_assignment.subslot = 0u;
    rf->radio.rx_assignment.tsc = 5u;
    rf->radio.rx_assignment.arfcn = 2u;
    rf->radio.rx_assignment.bsic = 5u;
    c54x_port_write(c, 0x0F, 0x01F4u);
    CHECK(!c->ctsi_p0f_phasebank.valid);
    CHECK(!dsp54_ctsi_p0f_phasebank_owns_compare(c));
    CHECK(c->counter.count == 2500u);
    CHECK(c->counter.tick_cycle == T);

    c->tick_svc.radio.rf = NULL;
    free(rf);
destroy:
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
restore:
    g_hot_env = saved_env;
    if (saved_cosim) {
        setenv("DSP54_COSIM", saved_cosim, 1);
        free(saved_cosim);
    } else {
        unsetenv("DSP54_COSIM");
    }
}


int dsp54_bridge_synth_p0f_contract_tests(void)
{
    failures += dsp54_bridge_synth_decode_contract_tests();
    test_p03_compare_completion();
    test_rx_hunt_block_profiles();
    test_fcch_origin_staleness();
    test_pcm_frame_boundary_excludes_port_controls();
    test_p0f_start_compare_during_extended_period();
    test_p0f_phasebank_survives_p0e_transient();
    test_p0f_two_stage_handoff();
    test_p0f_new_assignment();
    test_p0f_retire_for_assignment();
    test_p0f_bank_continuity_across_assignment();
    test_p0f_bank_preserved_across_same_cell();
    return failures;
}
