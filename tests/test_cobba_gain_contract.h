/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef TEST_COBBA_GAIN_CONTRACT_H
#define TEST_COBBA_GAIN_CONTRACT_H

static void test_receiver_commands(void)
{
    CobbaRfState rf;
    cobba_rf_state_init(&rf);
    CobbaRfOwner owner = cobba_rf_owner_from_state(&rf);
    rf.radio.init = rf.radio.on = 1;
    rf.handset.synth_arfcn = 1u;
    rf.bts_lock_read = 42u;
    rf.handset.fifo_count = 21u;

    DspRadioRxEffect command = { .kind = DSP_RADIO_RX_TUNE, .channel = 1u };
    CobbaRfTune tune = cobba_rf_receiver_apply(&owner, command);
    assert(!tune.delivered && rf.handset.fifo_count == 21u);
    command.kind = DSP_RADIO_RX_TUNE_STROBE;
    tune = cobba_rf_receiver_apply(&owner, command);
    assert(tune.delivered && tune.channel == 1u && !tune.changed_unassigned);
    assert(tune.mapped && rf.handset.fifo_count == 21u);
    command.kind = DSP_RADIO_RX_GAIN;
    command.gain_q15 = 12345u;
    tune = cobba_rf_receiver_apply(&owner, command);
    assert(!tune.delivered && rf.handset.synth_arfcn == 1u);
    assert(rf.handset.rx_gain_valid && rf.handset.rx_gain_q15 == 12345u);

    command.kind = DSP_RADIO_RX_NO_CARRIER;
    tune = cobba_rf_receiver_apply(&owner, command);
    assert(tune.delivered && tune.changed_unassigned);
    assert(tune.channel == COBBA_RF_ARFCN_NO_MATCH);
    assert(rf.handset.synth_arfcn == COBBA_RF_ARFCN_NO_MATCH);
    tune = cobba_rf_receiver_apply(&owner, command);
    assert(!tune.delivered);
    command.kind = DSP_RADIO_RX_UNTUNE;
    tune = cobba_rf_receiver_apply(&owner, command);
    assert(!tune.delivered && rf.handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    assert(!cobba_rf_receiver_apply(NULL, command).delivered);
}

static void test_receiver_gain_scales_future_adc_only(void)
{
    SavedEnvValue saved_model = save_env_value("DSP54_RFMODEL");
    SavedEnvValue saved_bts = save_env_value("DSP54_RF_BTS");
    SavedEnvValue saved_continuous = save_env_value("DSP54_RF_CONTINUOUS");
    CobbaRfState st, noise_unity_state, noise_gain_state;
    CobbaRfOwner owner;
    uint16_t queued_before[32], unity[32], gained[32];
    uint16_t noise_unity[32], noise_gain[32];
    uint64_t unity_energy = 0u, gained_energy = 0u, noise_energy = 0u;
    uint64_t start = (uint64_t)678u * 5000u + 1418u;
    uint32_t reads_before;
    uint16_t channel_before;

    /* Exercise the real physical source independently of the preceding
     * fixture's temporary environment; lazy initialization owns these gates. */
    assert(setenv("DSP54_RFMODEL", "1", 1) == 0);
    assert(setenv("DSP54_RF_BTS", "1", 1) == 0);
    fixture_air_clock(&st, 1);
    assert(cobba_rf_receiver_gain_q15(&st.handset) == 32768u);
    assert(st.handset.rx_gain_valid == 0u);
    assert(cobba_rf_adc_scale(&st.handset, 1234) == 1234);
    assert(cobba_rf_adc_scale(&st.handset, -1234) == -1234);

    owner = cobba_rf_owner_from_state(&st);
    st.bts.clock.qs = start + 32u;
    st.bts_emit_qs = start;
    st.bts_phase_qs = 0u;
    cobba_rf_clock_block(&owner, 586u, 32u);
    assert(st.handset.fifo_count == 32u);
    for (unsigned i = 0u; i < 32u; ++i)
        queued_before[i] = st.handset.fifo[
            (st.handset.fifo_head + i) % RF_FIFO_WORDS];
    channel_before = st.handset.synth_arfcn;
    reads_before = st.radio.nreads;
    {
        uint64_t emitted_before = st.bts_emit_qs;
        uint64_t master_before = st.bts.clock.qs;
        cobba_rf_receiver_gain_set(&owner, 8192u);
        assert(cobba_rf_receiver_gain_q15(&st.handset) == 8192u);
        assert(st.handset.rx_gain_valid == 1u);
        assert(st.handset.synth_arfcn == channel_before);
        assert(st.radio.nreads == reads_before);
        assert(st.bts_emit_qs == emitted_before);
        assert(st.bts.clock.qs == master_before);
        assert(st.handset.fifo_count == 32u);
    }
    for (unsigned i = 0u; i < 32u; ++i) {
        CobbaRfSampleResult sample = cobba_rf_sample_result(&owner, 586u, NULL);
        assert(sample.value == queued_before[i]);
        unity[i] = sample.value;
        {
            int32_t v = (int16_t)unity[i];
            unity_energy += (uint64_t)(v * v);
        }
    }
    assert(st.handset.fifo_count == 0u);

    gained_energy = collect_air_window(&st, 678u, 1418u, 586u, gained);
    assert(unity_energy != 0u && gained_energy < unity_energy);
    assert(st.handset.synth_arfcn == channel_before);

    /* The handset can configure BCCH while the BTS retains its SDCCH
     * assignment until the release timer. Its ADC must use idle gain. */
    const CobbaRfNativeChannelConfig bcch = {
        .logical_channel = 0x60u, .arfcn = 586u,
    };
    const GsmBtsRxAssignment sdcch = {
        .valid = 1u, .locked = 1u, .config_frozen = 1u,
        .config_epoch = 7u, .arfcn = 586u, .bsic = 0x21u,
        .channel_type = 8u, .tn = 1u, .tsc = 1u,
    };
    assert(collect_air_window(&st, 678u, 128u, 586u, gained) > 0u);
    cobba_rf_bts_rx_assignment_install(&owner, &sdcch);
    assert(st.radio.rx_assignment.valid);
    assert(cobba_rf_native_channel_configure(&owner, &bcch) == 1);
    assert(st.radio.rx_assignment.valid);
    collect_air_window(&st, 678u, 128u, 586u, unity);
    assert(memcmp(unity, gained, sizeof gained) == 0);

    /* An unknown synthesizer setting before lock is noise. After
     * lock a readout can still drain a previously received burst. */
    fixture_air_clock(&noise_unity_state, 1);
    fixture_air_clock(&noise_gain_state, 1);
    noise_unity_state.bts_locked = 0u;
    noise_gain_state.bts_locked = 0u;
    /* Compare a 12 dB stronger source against four times the gain. */
    noise_unity_state.observer.noise_dbm += 12;
    noise_unity_state.handset.synth_arfcn = COBBA_RF_ARFCN_NO_MATCH;
    noise_unity_state.handset.synthtap = 0u;
    noise_unity_state.handset.synth_discriminator = 0u;
    noise_gain_state.handset.synth_arfcn = COBBA_RF_ARFCN_NO_MATCH;
    noise_gain_state.handset.synthtap = 0u;
    noise_gain_state.handset.synth_discriminator = 0u;
    owner = cobba_rf_owner_from_state(&noise_unity_state);
    assert(cobba_rf_sample_source_arfcn(&owner, 586u) ==
           COBBA_RF_ARFCN_NO_MATCH);
    owner = cobba_rf_owner_from_state(&noise_gain_state);
    assert(cobba_rf_sample_source_arfcn(&owner, 586u) ==
           COBBA_RF_ARFCN_NO_MATCH);
    cobba_rf_receiver_gain_set(&owner, 131072u);
    assert(noise_gain_state.handset.synth_arfcn == COBBA_RF_ARFCN_NO_MATCH);
    assert(collect_air_window(&noise_unity_state, 678u, 1418u,
                              COBBA_RF_ARFCN_NO_MATCH,
                              noise_unity) != 0u);
    noise_energy = collect_air_window(&noise_gain_state, 678u, 1418u,
                                      COBBA_RF_ARFCN_NO_MATCH, noise_gain);
    assert(noise_energy != 0u && noise_energy < unity_energy / 100u);
    assert(!memcmp(noise_gain, noise_unity, sizeof noise_gain));
    assert(cobba_rf_adc_scale(&st.handset, 32767) == 8191);
    cobba_rf_receiver_gain_set(&owner, 524288u);
    assert(cobba_rf_adc_scale(&noise_gain_state.handset, 4096) == INT16_MAX);
    assert(cobba_rf_adc_scale(&noise_gain_state.handset, -4096) == INT16_MIN);

    restore_env_value("DSP54_RF_CONTINUOUS", &saved_continuous);
    restore_env_value("DSP54_RF_BTS", &saved_bts);
    restore_env_value("DSP54_RFMODEL", &saved_model);
}

/* A -110 dBm floor at -16 dBm full scale is below one input code.
 * Sampling after 16x analogue gain must resolve the same physical noise
 * on either path. Zero gain, silence and a missing cell are distinct. */
static void test_receiver_noise_resolution(void)
{
    SavedEnvValue model = save_env_value("DSP54_RFMODEL");
    SavedEnvValue bts = save_env_value("DSP54_RF_BTS");
    SavedEnvValue disc = save_env_value("DSP54_RF_SYNTHDISC");
    SavedEnvValue continuous = save_env_value("DSP54_RF_CONTINUOUS");
    assert(setenv("DSP54_RFMODEL", "1", 1) == 0);
    assert(setenv("DSP54_RF_BTS", "1", 1) == 0);
    assert(setenv("DSP54_RF_SYNTHDISC", "1", 1) == 0);

    CobbaRfState st;
    uint16_t samples[160], ref[160];
    /* Moving the reference by 24 dB cancels a 16x gain change,
     * even when one source lies below one ADC code. */
    static const struct {
        int fs_dbm, noise_dbm;
        unsigned gain;
    } inputs[] = {
        { -16, -110, 16 }, { -40, -110, 1 },
        { -16, -110, 0 }, { -16, INT32_MIN, 16 },
    };
    for (unsigned scan = 0; scan < 2; ++scan) {
        const unsigned n = scan ? 160u : 32u;
        for (unsigned trial = 0; trial < sizeof inputs / sizeof *inputs; ++trial) {
            fixture_air_clock(&st, 1);
            st.observer.fs_dbm = inputs[trial].fs_dbm;
            st.observer.noise_dbm = inputs[trial].noise_dbm;
            st.handset.synth_arfcn = 587u;
            CobbaRfOwner owner = cobba_rf_owner_from_state(&st);
            cobba_rf_receiver_gain_set(&owner, inputs[trial].gain * 32768u);
            uint64_t energy = scan ? scan_energy(&st, 587u, samples)
                                   : collect_air_window(&st, 678u, 1418u, 587u, samples);
            if (!inputs[trial].gain || inputs[trial].noise_dbm == INT32_MIN) {
                assert(energy == 0);
                continue;
            }
            int lo = 0, hi = 0;
            for (unsigned i = 0; i < n; ++i) {
                int value = (int16_t)samples[i];
                if (value < lo) lo = value;
                if (value > hi) hi = value;
            }
            assert(lo >= -10 && lo < -4 && hi > 4 && hi <= 10);
            if (!trial) memcpy(ref, samples, n * sizeof *ref);
            else assert(!memcmp(ref, samples, n * sizeof *ref));
        }
    }

    restore_env_value("DSP54_RF_CONTINUOUS", &continuous);
    restore_env_value("DSP54_RF_SYNTHDISC", &disc);
    restore_env_value("DSP54_RF_BTS", &bts);
    restore_env_value("DSP54_RFMODEL", &model);
}

static void test_receiver_gain_midburst_snapshot(void)
{
    SavedEnvValue saved_model = save_env_value("DSP54_RFMODEL");
    SavedEnvValue saved_bts = save_env_value("DSP54_RF_BTS");
    SavedEnvValue saved_continuous = save_env_value("DSP54_RF_CONTINUOUS");
    CobbaRfState cold, restored;
    const size_t size = cobba_rf_snapshot_size();
    void *snapshot = malloc(size);
    uint16_t first[32], expected[32], actual[32];

    assert(snapshot);
    assert(setenv("DSP54_RFMODEL", "1", 1) == 0);
    assert(setenv("DSP54_RF_BTS", "1", 1) == 0);
    fixture_air_clock(&cold, 1);
    CobbaRfOwner owner = cobba_rf_owner_from_state(&cold);
    cobba_rf_receiver_gain_set(&owner, 32768u);
    assert(collect_air_window(&cold, 665u, 100u, 586u, first) > 0u);
    assert(cold.handset.last_sample_src_burst == 'B');

    cobba_rf_receiver_gain_set(&owner, 4096u);
    assert(cobba_rf_snapshot_save(&cold, snapshot, size) == (int)size);
    assert(collect_air_window(&cold, 665u, 132u, 586u, expected) > 0u);

    /* Compare the next block with an independent receiver already at the
     * newly programmed gain, then restore the pending continuation. */
    fixture_air_clock(&restored, 1);
    owner = cobba_rf_owner_from_state(&restored);
    cobba_rf_receiver_gain_set(&owner, 4096u);
    assert(collect_air_window(&restored, 665u, 100u, 586u, first) > 0u);
    assert(collect_air_window(&restored, 665u, 132u, 586u, actual) > 0u);
    assert(memcmp(expected, actual, sizeof actual) == 0);
    cobba_rf_receiver_gain_set(&owner, 32768u);
    assert(cobba_rf_snapshot_load(&restored, snapshot, size, false) == 0);
    assert(restored.handset.rx_gain_q15 == 4096u);
    assert(collect_air_window(&restored, 665u, 132u, 586u, actual) > 0u);
    assert(memcmp(expected, actual, sizeof actual) == 0);

    free(snapshot);
    restore_env_value("DSP54_RF_CONTINUOUS", &saved_continuous);
    restore_env_value("DSP54_RF_BTS", &saved_bts);
    restore_env_value("DSP54_RFMODEL", &saved_model);
}

#endif /* TEST_COBBA_GAIN_CONTRACT_H */
