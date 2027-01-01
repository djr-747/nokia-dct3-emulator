#include "mad2/cobba.h"
#include "models/model.h"

#include "gsm/l1/gsm_dl.h"
#include "gsm/bts/gsm_bts_si.h"

#include <assert.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Contract snapshot mapping vectors (refactor Phase 9.10a): the copy core
 * reads a frozen source port, so these vectors pin the field mapping
 * through the public peek/state seams. */
static CobbaRfState g_test_rf_state;

static void test_serving_observer_is_inert(void)
{
    static CobbaRfState before;
    CobbaRfState *st = &g_test_rf_state;
    CobbaRfOwner owner = cobba_rf_owner_from_state(st);
    unsigned timeline, locked, frozen;

    /* A census before the RF device starts must not lazily start it. */
    cobba_rf_state_init(st);
    memcpy(&before, st, sizeof before);
    cobba_rf_contract_serving_bits(&owner, &timeline, &locked, &frozen);
    assert(timeline == 0u && locked == 0u && frozen == 0u);
    assert(memcmp(&before, st, sizeof before) == 0);

    /* The timing cursor deliberately lags the clock. Reading unrelated
     * serving bits must not refresh that cursor (or race its DSP owner). */
    st->radio.init = 1;
    st->radio.acquisition.rpf = 5000;
    st->bts.clock.qs = 1234567u;
    st->bts_phase_qs = 100u;
    st->radio.nreads = 17u;
    st->radio.fn = 23u;
    st->radio.last_sched_pos = 29u;
    st->radio.last_burst = '?';
    for (unsigned bits = 0u; bits < 8u; ++bits) {
        st->bts_on = (bits & 1u) != 0u;
        st->bts_locked = (bits & 2u) != 0u;
        st->bts.frozen = (bits & 4u) != 0u;
        memcpy(&before, st, sizeof before);
        cobba_rf_contract_serving_bits(&owner, &timeline, &locked, &frozen);
        assert(timeline == ((bits & 1u) != 0u));
        assert(locked == ((bits & 2u) != 0u));
        assert(frozen == ((bits & 4u) != 0u));
        cobba_rf_contract_serving_bits(&owner, NULL, NULL, NULL);
        assert(memcmp(&before, st, sizeof before) == 0);
    }
}

static void test_profile_receive_window(void)
{
    CobbaRfState state;
    ModelProfile profile;
    CobbaRfOwner owner;

    memset(&profile, 0, sizeof profile);
    assert(unsetenv("DSP54_RF_FS") == 0);
    cobba_rf_state_init(&state);
    profile.rf_topology = DSP54_RF_TOPOLOGY_PLUSSA_CRFU;
    cobba_rf_apply_model_profile(&state, &profile);
    assert(state.radio.legacy_rf_rx_window == 1u);
    assert(state.radio.rf_offchannel_noise == 1u);
    owner = cobba_rf_owner_from_state(&state);
    cobba_rf_clock_block(&owner, 1u, 0u);
    assert(state.observer.fs_dbm == -40);

    cobba_rf_state_init(&state);
    profile.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
    profile.rf_adc_full_scale_dbm = -16;
    cobba_rf_apply_model_profile(&state, &profile);
    assert(state.radio.legacy_rf_rx_window == 0u);
    assert(state.radio.rf_offchannel_noise == 1u);
    cobba_rf_clock_block(&owner, 586u, 0u);
    assert(state.observer.fs_dbm == -16);
    cobba_rf_apply_model_profile(&state, NULL);
    assert(state.radio.rf_offchannel_noise == 0u);

    assert(setenv("DSP54_RF_FS", "-28", 1) == 0);
    cobba_rf_state_init(&state);
    cobba_rf_apply_model_profile(&state, &profile);
    cobba_rf_clock_block(&owner, 586u, 0u);
    assert(state.observer.fs_dbm == -28);
    profile.rf_shared_burst_gain = 1u;
    cobba_rf_bind_board(&state, &profile);
    assert(state.radio.shared_burst_gain && state.observer.fs_dbm == -28);
    assert(unsetenv("DSP54_RF_FS") == 0);
}

static void fixture_bts_timeline(void)
{
    CobbaRfState *st = &g_test_rf_state;

    cobba_rf_state_init(st);
    st->radio.init = 1;
    st->radio.acquisition.rpf = 5000;
    st->bts_on = 1;
    st->bts_locked = 1;
    st->bts.frozen = 1;
    st->bts.cfg.bsic = 0x21u;
    st->bts.epoch = 7u;
    st->bts.clock.qs = 0x100000u;
    st->bts.clock.cycle = 0x200u;
    st->bts_phase_qs = 100u;
    st->bts_emit_qs = 0x300u;
    st->radio.sync_advance = 11u;
    st->radio.interval_reads = 13u;
    st->transport_last_seq = 17u;
    st->handset.fifo_dropped = 19u;
    st->handset.fifo_underruns = 23u;
    st->handset.fifo_count = 29u;
    st->handset.rx_enabled = 1;
    st->handset.synth_arfcn = 50u;
    st->radio.rx_assignment.generation = 5u;
    st->radio.rx_assignment.config_epoch = 6u;
    st->radio.rx_assignment.native_config_epoch = 7u;
    st->radio.acquisition.detector_air_qs = 0x400u;
}

static uint64_t scan_energy(CobbaRfState *st, uint16_t arfcn,
                            uint16_t out[160])
{
    uint64_t energy = 0u;
    unsigned n = 0u;
    uint64_t clock_before = st->bts.clock.qs;
    uint64_t emit_before = st->bts_emit_qs;
    uint32_t reads_before = st->radio.nreads;
    uint32_t lcg_before = st->lcg;
    uint32_t lastch_before = st->lastch;
    unsigned phase_before = st->phase;
    unsigned parity_before = st->parity;
    st->handset.rx_enabled = 1;
    for (unsigned block = 0; block < 5u; ++block) {
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
        cobba_rf_clock_scan_block(&cobba_owner,
                                  arfcn, 32u);
        assert(st->handset.fifo_count == 32u);
        for (unsigned i = 0; i < 32u; ++i) {
            CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(st);
            CobbaRfSampleResult read = cobba_rf_sample_result(
                &cobba_owner2, (uint16_t)(arfcn + 100u), NULL);
            int16_t sample = (int16_t)read.value;
            out[n++] = (uint16_t)sample;
            energy += (uint64_t)((int32_t)sample * (int32_t)sample);
            assert(read.arfcn == (uint16_t)(arfcn + 100u));
            assert(read.source_arfcn == arfcn);
            assert(st->handset.last_sample_from_fifo == 1);
            assert(st->handset.last_sample_empty == 0);
            assert(st->handset.last_sample_src_burst == 'P');
            assert(st->handset.last_sample_src_fn == 0u);
            /* Scan provenance has a block-local word offset, not an absolute
             * air timestamp: FN and QS stay zero while position advances. */
            assert(st->handset.last_sample_src_qs == 0u);
            assert(st->handset.last_sample_src_pos == i);
            assert(st->handset.last_sample_src_lane ==
                   ((i & 1u) ? 'Q' : 'I'));
        }
        assert(st->handset.fifo_count == 0u);
    }
    assert(n == 160u);
    assert(st->handset.fifo_underruns == 0u);
    assert(st->bts.clock.qs == clock_before);
    assert(st->bts_emit_qs == emit_before);
    assert(st->radio.nreads == reads_before);
    assert(st->lcg == lcg_before);
    assert(st->lastch == lastch_before);
    assert(st->phase == phase_before);
    assert(st->parity == parity_before);
    return energy;
}

typedef struct SavedEnvValue {
    char *value;
    int present;
} SavedEnvValue;

static SavedEnvValue save_env_value(const char *name)
{
    SavedEnvValue saved = { NULL, 0 };
    const char *value = getenv(name);
    if (value) {
        size_t len = strlen(value) + 1u;
        saved.value = (char *)malloc(len);
        assert(saved.value);
        memcpy(saved.value, value, len);
        saved.present = 1;
    }
    return saved;
}

static void restore_env_value(const char *name, SavedEnvValue *saved)
{
    if (saved->present)
        assert(setenv(name, saved->value, 1) == 0);
    else
        assert(unsetenv(name) == 0);
    free(saved->value);
    saved->value = NULL;
}

static void fixture_air_clock_profile(CobbaRfState *st, int continuous_setting,
                                      int profiled)
{
    CobbaRfOwner owner;
    const ModelProfile profile = { .rf_topology = DSP54_RF_TOPOLOGY_HAGAR };

    cobba_rf_state_init(st);
    cobba_rf_apply_model_profile(st, profiled ? &profile : NULL);
    st->bts.frozen = 1;
    st->bts.epoch = 7u;
    st->bts.cfg.arfcn = 586u;
    st->bts.cfg.bsic = 0x21u;
    st->bts_locked = 1;
    if (continuous_setting < 0)
        assert(unsetenv("DSP54_RF_CONTINUOUS") == 0);
    else
        assert(setenv("DSP54_RF_CONTINUOUS",
                      continuous_setting ? "1" : "0", 1) == 0);

    /* A zero-length normal clock call runs the real lazy RF configuration,
     * including the default-on C0 trial, without consuming a sample. */
    owner = cobba_rf_owner_from_state(st);
    cobba_rf_clock_block(&owner, 586u, 0u);
    assert(st->handset.continuous_carrier == (continuous_setting != 0));
    assert(st->bts_on == 1);
    assert(st->radio.acquisition.fcch_on == 1);
    assert(st->radio.acquisition.rpf == 5000);

    st->radio.ncells = 1u;
    st->radio.cell_arfcn[0] = 586u;
    st->radio.cell_dbm[0] = -40;
    st->radio.acquisition.agc_settled = 0;
    st->handset.synth_arfcn = 586u;
    st->handset.rx_enabled = 1;
}

static void fixture_air_clock(CobbaRfState *st, int continuous_setting)
{
    fixture_air_clock_profile(st, continuous_setting, 0u);
}

static uint64_t collect_air_window(CobbaRfState *st, uint32_t fn,
                                   uint32_t pos, uint16_t tap,
                                   uint16_t out[32])
{
    const uint64_t start = (uint64_t)fn * 5000u + pos;
    uint64_t energy = 0u;
    CobbaRfOwner owner = cobba_rf_owner_from_state(st);

    assert(pos + 32u <= 5000u);
    st->bts.clock.qs = start + 32u;
    st->bts_emit_qs = start;
    st->bts_phase_qs = 0u;
    cobba_rf_clock_block(&owner, tap, 32u);
    assert(st->handset.fifo_count == 32u);
    for (unsigned i = 0u; i < 32u; ++i) {
        CobbaRfSampleResult sample = cobba_rf_sample_result(&owner, tap, NULL);
        int16_t value = (int16_t)sample.value;
        out[i] = sample.value;
        energy += (uint64_t)((int32_t)value * (int32_t)value);
        assert(sample.arfcn == tap);
        assert(sample.source_arfcn == tap);
        assert(st->handset.last_sample_src_fn == fn);
        assert(st->handset.last_sample_src_pos == pos + i);
        assert(st->handset.last_sample_src_burst == gsm_ts0_sched(fn % 51u));
        assert(st->handset.last_sample_src_lane == ((i & 1u) ? 'Q' : 'I'));
    }
    assert(st->handset.fifo_count == 0u);
    return energy;
}

static void test_scheduled_fcch_matches_different_receive_histories(void)
{
    CobbaRfState direct, prior;
    uint16_t expected[32], actual[32];
    const uint64_t start_qs = 683u * 5000u;
    fixture_air_clock_profile(&direct, -1, 1u);
    fixture_air_clock_profile(&prior, -1, 1u);
    assert(!direct.radio.legacy_rf_rx_window);
    assert(!prior.radio.legacy_rf_rx_window);

    /* Drain a pair from the same burst before the next receive window. */
    CobbaRfOwner owner = cobba_rf_owner_from_state(&prior);
    prior.bts.clock.qs = start_qs + 2u;
    prior.bts_emit_qs = start_qs;
    cobba_rf_clock_block(&owner, 586u, 2u);
    (void)cobba_rf_sample_result(&owner, 586u, NULL);
    (void)cobba_rf_sample_result(&owner, 586u, NULL);

    (void)collect_air_window(&direct, 683u, 100u, 586u, expected);
    (void)collect_air_window(&prior, 683u, 100u, 586u, actual);
    assert(memcmp(expected, actual, sizeof expected) == 0);
}

static void test_scheduled_fcch_uses_receiver_gain(void)
{
    CobbaRfState rf;
    uint16_t hunt[32], settled[32], programmed[32];
    ModelProfile profile = {
        .rf_topology = DSP54_RF_TOPOLOGY_PLUSSA_CRFU,
        .rf_adc_full_scale_dbm = -40,
        .rf_shared_burst_gain = 1u,
    };
    fixture_air_clock(&rf, -1);
    cobba_rf_apply_model_profile(&rf, &profile);
    CobbaRfOwner owner = cobba_rf_owner_from_state(&rf);
    rf.observer.burst_amp = -1;
    rf.radio.cell_dbm[0] = -60;
    uint64_t before = collect_air_window(&rf, 683u, 100u, 586u, hunt);
    cobba_rf_settle_rx_gain(&owner);
    uint64_t after = collect_air_window(&rf, 683u, 100u, 586u, settled);
    /* The legacy gain step quarters amplitude while retaining the
     * scheduled phase. A programmed gain supersedes that estimate. */
    assert(after > 0 && 15u * after < before && before < 17u * after);
    for (unsigned i = 0u; i < 32u; ++i)
        assert(abs((int16_t)hunt[i] - 4 * (int16_t)settled[i]) <= 4);
    rf.handset.rx_gain_valid = 1u;
    rf.handset.rx_gain_q15 = 32768u;
    (void)collect_air_window(&rf, 683u, 100u, 586u, programmed);
    assert(memcmp(hunt, programmed, sizeof hunt) == 0);
    rf.handset.rx_gain_valid = 0u;
    profile.rf_shared_burst_gain = 0u;
    cobba_rf_bind_board(&rf, &profile);
    (void)collect_air_window(&rf, 683u, 100u, 586u, programmed);
    assert(memcmp(hunt, programmed, sizeof hunt) == 0);
}

static void test_receive_block_uses_compare_time(void)
{
    CobbaRfState on_time, delayed;
    uint16_t expected[32];
    const uint64_t start_qs = 683u * 5000u + 100u;
    const uint64_t compare_qs = start_qs + 32u;

    fixture_air_clock(&on_time, -1);
    fixture_air_clock(&delayed, -1);
    (void)collect_air_window(&on_time, 683u, 100u, 586u, expected);

    CobbaRfOwner owner = cobba_rf_owner_from_state(&delayed);
    delayed.bts_phase_qs = 0u;
    delayed.bts.clock.qs = compare_qs + 6u;
    delayed.bts_emit_qs = start_qs - 8u;
    cobba_rf_clock_block_at(&owner, 586u, 32u, compare_qs);
    assert(delayed.handset.fifo_count == 32u);
    for (unsigned i = 0u; i < 32u; ++i) {
        CobbaRfSampleResult sample = cobba_rf_sample_result(&owner, 586u, NULL);
        assert(sample.value == expected[i]);
        assert(delayed.handset.last_sample_src_qs == start_qs + i);
    }
    assert(delayed.bts.clock.qs == compare_qs + 6u);
}

static void test_scheduled_sch_uses_bts_airtime(void)
{
    CobbaRfState before, armed;
    uint16_t expected[32], actual[32];
    fixture_air_clock_profile(&before, -1, 1u);
    fixture_air_clock_profile(&armed, -1, 1u);
    armed.radio.acquisition.sch_capture_armed = 1;

    assert(collect_air_window(&before, 684u, 100u, 586u, expected) != 0u);
    (void)collect_air_window(&armed, 684u, 100u, 586u, actual);
    assert(memcmp(expected, actual, sizeof expected) == 0);

    (void)collect_air_window(&before, 684u, 608u, 586u, expected);
    (void)collect_air_window(&armed, 684u, 608u, 586u, actual);
    assert(memcmp(expected, actual, sizeof expected) == 0);

    /* A different transmitting cell at the same FN changes the codeword. */
    (void)collect_air_window(&armed, 684u, 24u, 586u, expected);
    armed.bts.cfg.bsic = 0x2Eu;
    (void)collect_air_window(&armed, 684u, 24u, 586u, actual);
    assert(memcmp(expected, actual, sizeof expected) != 0);
}

static void test_configured_c0_idle_fill(void)
{
    static const char *const env_names[] = {
        "DSP54_RFMODEL", "DSP54_RF_BTS", "DSP54_RF_CONTINUOUS",
        "DSP54_RF_CHTAP", "DSP54_RF_SYNTHDISC", "DSP54_RF_NOISE",
        "DSP54_RF_AMP", "DSP54_RF_TONE", "DSP54_RF_FCCH"
    };
    SavedEnvValue saved[sizeof env_names / sizeof env_names[0]];
    CobbaRfState enabled, disabled;
    uint16_t fill[32], off_carrier[32], guard[32], scheduled[32];
    uint16_t scheduled_bcch[32], opted_out[32], no_match[32];
    uint16_t scheduled_opted_out[32], scheduled_bcch_opted_out[32];
    CobbaRfState plus_unlocked, plus_locked, hagar_unlocked, hagar_locked;
    uint16_t plus_unlocked_wave[32], plus_locked_wave[32];
    uint16_t hagar_unlocked_wave[32], hagar_locked_wave[32];
    uint64_t fill_energy, off_energy, guard_energy;
    uint64_t no_match_idle, no_match_fcch, no_match_bcch;

    for (size_t i = 0u; i < sizeof env_names / sizeof env_names[0]; ++i)
        saved[i] = save_env_value(env_names[i]);
    for (size_t i = 0u; i < sizeof env_names / sizeof env_names[0]; ++i)
        assert(unsetenv(env_names[i]) == 0);
    assert(setenv("DSP54_RFMODEL", "1", 1) == 0);
    assert(setenv("DSP54_RF_BTS", "1", 1) == 0);

    test_receive_block_uses_compare_time();
    test_scheduled_fcch_matches_different_receive_histories();
    test_scheduled_fcch_uses_receiver_gain();
    test_scheduled_sch_uses_bts_airtime();
    fixture_air_clock(&enabled, -1);
    fill_energy = collect_air_window(&enabled, 678u, 1418u, 586u, fill);
    assert(gsm_ts0_sched(678u % 51u) == 'C');
    assert(fill_energy != 0u);
    assert(fill[0] != fill[1] || fill[1] != fill[2]);

    /* Same absolute phase and configured BTS, but an off-carrier receiver tap
     * must not receive the dummy waveform. */
    enabled.handset.synth_arfcn = 587u;
    off_energy = collect_air_window(&enabled, 678u, 1418u, 587u, off_carrier);
    assert(off_energy < fill_energy / 100u);

    /* Adding a second C0 puts energy in the same window on 587. The
     * active cell still owns 586, and guard periods stay silent. */
    enabled.bts.scan_cell = enabled.bts.cfg;
    enabled.bts.scan_cell.arfcn = 587u;
    enabled.radio.ncells = 2u;
    enabled.radio.cell_arfcn[1] = 587u;
    enabled.radio.cell_dbm[1] = enabled.radio.cell_dbm[0];
    assert(collect_air_window(&enabled, 678u, 1418u, 587u, off_carrier) > fill_energy / 2u);
    assert(collect_air_window(&enabled, 678u, 1842u, 587u, guard) == 0u);
    assert(enabled.bts.cfg.arfcn == 586u);
    enabled.handset.synth_arfcn = 586u;
    guard_energy = collect_air_window(&enabled, 678u, 1842u, 586u, guard);
    assert(guard_energy == 0u);

    /* An actual scheduled FCCH still wins over the idle filler. Compare the
     * same FN/position with the explicit opt-out state below. */
    (void)collect_air_window(&enabled, 683u, 100u, 586u, scheduled);
    assert(gsm_ts0_sched(683u % 51u) == 'F');
    assert(enabled.radio.last_burst == 'F');
    (void)collect_air_window(&enabled, 665u, 100u, 586u, scheduled_bcch);
    assert(gsm_ts0_sched(665u % 51u) == 'B');
    assert(enabled.radio.last_burst == 'B');

    fixture_air_clock(&disabled, 0);
    (void)collect_air_window(&disabled, 678u, 1418u, 586u, opted_out);
    assert(memcmp(fill, opted_out, sizeof fill) != 0);
    (void)collect_air_window(&disabled, 683u, 100u, 586u,
                             scheduled_opted_out);
    assert(memcmp(scheduled, scheduled_opted_out, sizeof scheduled) == 0);
    (void)collect_air_window(&disabled, 665u, 100u, 586u,
                             scheduled_bcch_opted_out);
    assert(memcmp(scheduled_bcch, scheduled_bcch_opted_out,
                  sizeof scheduled_bcch) == 0);

    /* A known-but-unmatched ROM6 receive plan suppresses coherent carrier
     * signals while preserving receiver noise. It must not inherit the last
     * valid sample, forced channel, or configured BTS carrier even when the
     * ordinary synth tap is disabled. Normal 32-word FIFO provenance remains. */
    enabled.handset.synth_arfcn = COBBA_RF_ARFCN_NO_MATCH;
    enabled.handset.synthtap = 0u;
    enabled.handset.synth_discriminator = 0u;
    enabled.handset.chforce = 586;
    enabled.lastch = 586u;
    {
        CobbaRfOwner owner = cobba_rf_owner_from_state(&enabled);
        assert(cobba_rf_sample_source_arfcn(&owner, 586u) ==
               COBBA_RF_ARFCN_NO_MATCH);
    }
    no_match_idle = collect_air_window(&enabled, 678u, 1418u,
                                       COBBA_RF_ARFCN_NO_MATCH, no_match);
    no_match_fcch = collect_air_window(&enabled, 683u, 100u,
                                       COBBA_RF_ARFCN_NO_MATCH, no_match);
    no_match_bcch = collect_air_window(&enabled, 665u, 100u,
                                       COBBA_RF_ARFCN_NO_MATCH, no_match);
    /* Known-unmatched selection keeps the incoherent noise floor; it must
     * suppress the much larger coherent idle, FCCH and BCCH waveforms. */
    assert(no_match_idle < fill_energy / 100u);
    assert(no_match_fcch < fill_energy / 100u);
    assert(no_match_bcch < fill_energy / 100u);

    /* C0 carries the same idle burst independent of receiver window
     * offset and lock. Only the transmitter's idle-fill switch mutes it. */
    fixture_air_clock(&plus_unlocked, 1);
    fixture_air_clock(&plus_locked, 1);
    fixture_air_clock(&hagar_unlocked, 1);
    fixture_air_clock(&hagar_locked, 1);
    plus_unlocked.radio.legacy_rf_rx_window = 1u;
    plus_locked.radio.legacy_rf_rx_window = 1u;
    plus_unlocked.bts_locked = 0u;
    hagar_unlocked.bts_locked = 0u;
    assert(collect_air_window(&plus_unlocked, 853u, 2958u, 586u,
                              plus_unlocked_wave) != 0u);
    assert(collect_air_window(&plus_locked, 853u, 2958u, 586u,
                              plus_locked_wave) != 0u);
    assert(collect_air_window(&hagar_unlocked, 853u, 2958u, 586u,
                              hagar_unlocked_wave) != 0u);
    assert(collect_air_window(&hagar_locked, 853u, 2958u, 586u,
                              hagar_locked_wave) != 0u);
    assert(memcmp(plus_locked_wave, hagar_locked_wave, sizeof plus_locked_wave) == 0);
    assert(memcmp(plus_unlocked_wave, hagar_unlocked_wave, sizeof plus_unlocked_wave) == 0);
    plus_unlocked.handset.continuous_carrier = 0;
    assert(collect_air_window(&plus_unlocked, 853u, 2958u, 586u, plus_unlocked_wave) == 0u);
    assert(memcmp(hagar_locked_wave, hagar_unlocked_wave,
                  sizeof hagar_locked_wave) == 0);

    /* A later concrete matched receiver resumes coherent configured energy. */
    enabled.bts.cfg.arfcn = 1u;
    enabled.radio.cell_arfcn[0] = 1u;
    enabled.handset.synth_arfcn = 1u;
    enabled.handset.synthtap = 1u;
    enabled.handset.chforce = -1;
    assert(collect_air_window(&enabled, 678u, 1418u, 1u, no_match) != 0u);

    for (size_t i = 0u; i < sizeof env_names / sizeof env_names[0]; ++i)
        restore_env_value(env_names[i], &saved[i]);
}

#include "test_cobba_gain_contract.h"

static void test_cell_dbm_set_changes_only_configured_cell_input(void)
{
    SavedEnvValue saved_model = save_env_value("DSP54_RFMODEL");
    SavedEnvValue saved_bts = save_env_value("DSP54_RF_BTS");
    SavedEnvValue saved_continuous = save_env_value("DSP54_RF_CONTINUOUS");
    SavedEnvValue saved_amp = save_env_value("DSP54_RF_AMP");
    SavedEnvValue saved_fs = save_env_value("DSP54_RF_FS");
    CobbaRfState baseline, changed;
    uint16_t baseline_words[32], changed_words[32];
    uint64_t baseline_energy, changed_energy;

    assert(setenv("DSP54_RFMODEL", "1", 1) == 0);
    assert(setenv("DSP54_RF_BTS", "1", 1) == 0);
    assert(setenv("DSP54_RF_CONTINUOUS", "1", 1) == 0);
    assert(unsetenv("DSP54_RF_AMP") == 0);
    assert(setenv("DSP54_RF_FS", "-40", 1) == 0);
    fixture_air_clock(&baseline, 1);
    fixture_air_clock(&changed, 1);
    baseline.radio.ncells = changed.radio.ncells = 2u;
    baseline.radio.cell_arfcn[0] = changed.radio.cell_arfcn[0] = 586u;
    baseline.radio.cell_dbm[0] = changed.radio.cell_dbm[0] = -40;
    baseline.radio.cell_arfcn[1] = changed.radio.cell_arfcn[1] = 600u;
    baseline.radio.cell_dbm[1] = changed.radio.cell_dbm[1] = -60;

    CobbaRfOwner owner = cobba_rf_owner_from_state(&changed);
    const uint64_t clock_before = changed.bts.clock.qs;
    const uint64_t emit_before = changed.bts_emit_qs;
    const uint32_t reads_before = changed.radio.nreads;
    assert(cobba_rf_cell_dbm_set(&owner, 586u, -50) == 1);
    assert(cobba_rf_cell_dbm_set(NULL, 586u, -50) == 0);
    assert(cobba_rf_cell_dbm_set(&owner, 601u, -50) == 0);
    changed.radio.ncells = -1;
    assert(cobba_rf_cell_dbm_set(&owner, 586u, -55) == 0);
    changed.radio.ncells = 2;
    assert(changed.radio.cell_dbm[0] == -50);
    assert(changed.radio.cell_dbm[1] == -60);
    assert(changed.bts.clock.qs == clock_before);
    assert(changed.bts_emit_qs == emit_before);
    assert(changed.radio.nreads == reads_before);

    baseline_energy = collect_air_window(&baseline, 678u, 1418u, 586u,
                                         baseline_words);
    changed_energy = collect_air_window(&changed, 678u, 1418u, 586u,
                                        changed_words);
    assert(baseline_energy != 0u);
    assert(changed_energy != 0u && changed_energy < baseline_energy);
    assert(baseline.radio.cell_dbm[1] == changed.radio.cell_dbm[1]);

    restore_env_value("DSP54_RF_FS", &saved_fs);
    restore_env_value("DSP54_RF_AMP", &saved_amp);
    restore_env_value("DSP54_RF_CONTINUOUS", &saved_continuous);
    restore_env_value("DSP54_RF_BTS", &saved_bts);
    restore_env_value("DSP54_RFMODEL", &saved_model);
}

static void fixture_scan(CobbaRfState *st, uint64_t clock_qs,
                         uint64_t emit_qs, uint32_t nreads)
{
    cobba_rf_state_init(st);
    st->radio.init = 1;
    st->radio.ncells = 1;
    st->radio.cell_arfcn[0] = 1u;
    st->radio.cell_dbm[0] = -60;
    st->observer.fs_dbm = -40;
    st->observer.noise_dbm = -110;
    st->observer.raw_amp = -1;
    st->bts.clock.qs = clock_qs;
    st->bts_emit_qs = emit_qs;
    st->radio.nreads = nreads;
}

/* Measurement-retune contract: a retune-driven acquisition reset (no
 * dedicated assignment) must preserve the settled arming — SCH-capture
 * arming, post-acquisition gain, and any pending CTSI rephase — while still
 * clearing the lock and frequency-dependent detector and capture
 * transients.  A stale lock must NOT be inherited: the dedicated-channel
 * samplers match on it and serve zero-content images for F/S frames, so
 * the hunt reads guards and parks; the SCH handoff re-establishes it.
 * Dropping the arming here serves the firmware's confirm-capture window
 * with live tags but zero energy, which parks acquisition after a
 * measurement excursion and return. */
static void test_retune_preserves_settled_arming(void)
{
    CobbaRfState *st = &g_test_rf_state;

    fixture_bts_timeline();
    st->bts_locked = 1;
    st->ctsi_sync_pending = 1;
    st->radio.acquisition.sch_capture_armed = 1;
    st->radio.acquisition.agc_settled = 1;
    st->radio.acquisition.detector_synced = 1;
    st->radio.acquisition.last_fcch_valid = 1;
    st->radio.capture_valid = 1;
    st->radio.capture_count = 8u;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    cobba_rf_reset_acquisition(&cobba_owner);
    /* Lock is dropped (re-established by the SCH handoff); arming survives. */
    assert(st->bts_locked == 0);
    assert(st->ctsi_sync_pending == 1);
    assert(st->radio.acquisition.sch_capture_armed == 1);
    assert(st->radio.acquisition.agc_settled == 1);
    /* Frequency-dependent transients are still dropped. */
    assert(st->radio.acquisition.detector_synced == 0);
    assert(st->radio.acquisition.last_fcch_valid == 0);
    assert(st->radio.capture_valid == 0);
    assert(st->radio.capture_count == 0u);
}

/* Stale-lock contract: the same reset with a set lock but no SCH capture
 * armed (pre-acquisition, or a dead acquisition's residue) must drop the
 * lock while still preserving the arming around it. */
static void test_retune_clears_unarmed_lock(void)
{
    CobbaRfState *st = &g_test_rf_state;

    fixture_bts_timeline();
    st->bts_locked = 1;
    /* No spurious raise when unlocked: the lock is dropped first. */
    st->ctsi_sync_pending = 0;
    st->radio.acquisition.sch_capture_armed = 0;
    st->radio.acquisition.agc_settled = 1;
    st->radio.acquisition.detector_synced = 1;
    st->radio.acquisition.last_fcch_valid = 1;
    st->radio.capture_valid = 1;
    st->radio.capture_count = 8u;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    cobba_rf_reset_acquisition(&cobba_owner);
    /* Unarmed lock is dropped; arming is preserved; transients cleared. */
    assert(st->bts_locked == 0);
    assert(st->ctsi_sync_pending == 0);
    assert(st->radio.acquisition.sch_capture_armed == 0);
    assert(st->radio.acquisition.agc_settled == 1);
    assert(st->radio.acquisition.detector_synced == 0);
    assert(st->radio.acquisition.last_fcch_valid == 0);
    assert(st->radio.capture_valid == 0);
    assert(st->radio.capture_count == 0u);
}

static void test_untimed_scan_block(void)
{
    uint16_t match_a[160], match_b[160], off[160];
    fixture_scan(&g_test_rf_state, 0x100u, 0x200u, 17u);
    uint64_t match_energy = scan_energy(&g_test_rf_state, 1u, match_a);

    /* The same dwell must be byte-identical when BTS/master phase changes. */
    fixture_scan(&g_test_rf_state, 0xabcdefu, 0x765432u, 9001u);
    uint64_t match_energy_b = scan_energy(&g_test_rf_state, 1u, match_b);
    assert(match_energy == match_energy_b);
    assert(memcmp(match_a, match_b, sizeof match_a) == 0);

    fixture_scan(&g_test_rf_state, 0x100u, 0x200u, 17u);
    uint64_t off_energy = scan_energy(&g_test_rf_state, 2u, off);
    assert(match_energy > off_energy * 100u);
}

static CobbaRfSampleEvent g_sample_event;
static CobbaRfProducerDecision g_producer_decision;
static void prepare_sample_fixture(CobbaRfState *st);

static void remember_sample_event(void *opaque,
                                  const CobbaRfSampleEvent *event)
{
    CobbaRfSampleEvent *saved = (CobbaRfSampleEvent *)opaque;
    *saved = *event;
}

static void remember_producer_decision(
    void *opaque, const CobbaRfProducerDecision *event)
{
    CobbaRfProducerDecision *saved = (CobbaRfProducerDecision *)opaque;
    *saved = *event;
}

static void test_producer_decision_observer_is_inert(void)
{
    static CobbaRfState observed_state;
    static CobbaRfState plain_state;
    CobbaRfSampleObserverContext context;
    CobbaRfSampleResult observed_result, plain_result;
    CobbaRfOwner owner;

    prepare_sample_fixture(&observed_state);
    observed_state.bts_on = 1;
    observed_state.bts_locked = 1;
    observed_state.bts.frozen = 1u;
    observed_state.bts.epoch = 9u;
    observed_state.bts.assignment_generation = 4u;
    observed_state.bts.cfg.arfcn = 17u;
    observed_state.bts.cfg.bsic = 5u;
    observed_state.radio.rx_assignment.valid = 1u;
    observed_state.radio.rx_assignment.locked = 1u;
    observed_state.radio.rx_assignment.config_frozen = 1u;
    observed_state.radio.rx_assignment.generation = 4u;
    observed_state.radio.rx_assignment.config_epoch = 9u;
    observed_state.radio.rx_assignment.arfcn = 17u;
    observed_state.radio.rx_assignment.bsic = 5u;
    observed_state.radio.rx_assignment.channel_type = 8u;
    observed_state.radio.rx_assignment.tn = 0u;
    observed_state.bts.sdcch_dl.valid = 1u;
    observed_state.bts.sdcch_dl.pub.assignment_generation = 4u;
    observed_state.bts.sdcch_dl.pub.cfg_epoch = 9u;
    observed_state.bts.sdcch_dl.pub.arfcn = 17u;
    observed_state.bts.sdcch_dl.pub.bsic = 5u;
    observed_state.bts.sdcch_dl.start_qs = 0u;
    observed_state.bts.sdcch_dl.end_qs = 100u;
    memset(&g_producer_decision, 0, sizeof g_producer_decision);
    cobba_rf_sample_observer_context_init(&context, NULL, NULL);
    cobba_rf_sample_observer_set_producer(
        &context, remember_producer_decision, &g_producer_decision);
    owner = cobba_rf_owner_from_state(&observed_state);
    owner.producer_observer = &context;
    cobba_rf_clock_block(&owner, 17u, 1u);
    observed_result = cobba_rf_sample_result(&owner, 17u, NULL);

    prepare_sample_fixture(&plain_state);
    plain_state.bts_on = 1;
    plain_state.bts_locked = 1;
    plain_state.bts.frozen = 1u;
    plain_state.bts.epoch = 9u;
    plain_state.bts.assignment_generation = 4u;
    plain_state.bts.cfg.arfcn = 17u;
    plain_state.bts.cfg.bsic = 5u;
    plain_state.radio.rx_assignment.valid = 1u;
    plain_state.radio.rx_assignment.locked = 1u;
    plain_state.radio.rx_assignment.config_frozen = 1u;
    plain_state.radio.rx_assignment.generation = 4u;
    plain_state.radio.rx_assignment.config_epoch = 9u;
    plain_state.radio.rx_assignment.arfcn = 17u;
    plain_state.radio.rx_assignment.bsic = 5u;
    plain_state.radio.rx_assignment.channel_type = 8u;
    plain_state.radio.rx_assignment.tn = 0u;
    plain_state.bts.sdcch_dl.valid = 1u;
    plain_state.bts.sdcch_dl.pub.assignment_generation = 4u;
    plain_state.bts.sdcch_dl.pub.cfg_epoch = 9u;
    plain_state.bts.sdcch_dl.pub.arfcn = 17u;
    plain_state.bts.sdcch_dl.pub.bsic = 5u;
    plain_state.bts.sdcch_dl.start_qs = 0u;
    plain_state.bts.sdcch_dl.end_qs = 100u;
    owner = cobba_rf_owner_from_state(&plain_state);
    cobba_rf_clock_block(&owner, 17u, 1u);
    plain_result = cobba_rf_sample_result(&owner, 17u, NULL);

    assert(g_producer_decision.provider == COBBA_RF_PRODUCER_TONE);
    assert(g_producer_decision.hit == 1u);
    assert(g_producer_decision.sample == observed_result.value);
    assert(g_producer_decision.assignment_locked == 1u);
    assert(g_producer_decision.config_frozen == 1u);
    assert(g_producer_decision.assignment_generation == 4u);
    assert(g_producer_decision.config_epoch == 9u);
    assert(g_producer_decision.tn == 0u);
    assert(g_producer_decision.sdcch_eligible == 1u);
    assert(g_producer_decision.sdcch_span == 1u);
    assert(g_producer_decision.slot_pos == 0u);
    assert(g_producer_decision.sdcch_fallback == 1u);
    assert(observed_result.value == plain_result.value);
    assert(memcmp(&observed_state, &plain_state, sizeof observed_state) == 0);
}

static void prepare_sample_fixture(CobbaRfState *st)
{
    cobba_rf_state_init(st);
    /* Skip environment parsing so each provenance vector controls the exact
     * channel tap and transport mode it intends to exercise. */
    st->radio.init = 1;
    st->observer.tx_trace_init = 1;
    st->radio.on = 1;
    st->radio.acquisition.rpf = 5000;
    st->handset.rx_enabled = 1;
    st->handset.chforce = -1;
    st->observer.raw_amp = -1;
    st->observer.noise_dbm = -110;
}

static void prepare_assigned_idle_fixture(CobbaRfState *st, unsigned tsc)
{
    prepare_sample_fixture(st);
    st->bts_on = st->bts_locked = 1;
    st->bts.frozen = 1u;
    st->bts.epoch = 1u;
    st->bts.cfg.arfcn = 17u;
    st->bts.cfg.bsic = 5u;
    st->handset.synth_arfcn = 17u;
    st->radio.acquisition.fcch_on = 1;
    st->radio.acquisition.xcch_on = 1;
    st->radio.rx_assignment = (GsmBtsRxAssignment){
        .valid=1u, .locked=1u, .config_frozen=1u, .generation=1u,
        .config_epoch=1u, .channel_type=8u, .subslot=0u, .tn=1u,
        .tsc=(uint8_t)tsc, .arfcn=17u, .bsic=5u,
    };
}

static void test_assigned_idle_owns_its_timeslot(void)
{
    CobbaRfState *st = &g_test_rf_state;
    CobbaRfSampleObserverContext context;

    /* TS0 receiver padding must never replace the beginning of a real
     * assigned SDCCH burst on adjacent TN1. Cover every burst of the
     * subslot-0 block, including the CCCH frames at T3=2/3. */
    for (unsigned burst = 0u; burst < 4u; ++burst) {
        prepare_assigned_idle_fixture(st, 5u);
        CobbaRfOwner owner = cobba_rf_owner_from_state(st);
        cobba_rf_sample_observer_context_init(&context, NULL, NULL);
        cobba_rf_sample_observer_set_producer(
            &context, remember_producer_decision, &g_producer_decision);
        owner.producer_observer = &context;
        for (unsigned offset = 0u; offset < 592u; ++offset) {
            uint64_t air = (uint64_t)(9078u + burst) * 5000u + 625u + offset;
            st->bts_emit_qs = air;
            st->bts.clock.qs = air + 1u;
            st->bts.clock.cycle = st->bts.clock.qs * 12u;
            cobba_rf_clock_block(&owner, 17u, 1u);
            (void)cobba_rf_sample_result(&owner, 17u, NULL);
            assert(g_producer_decision.fn == 9078u + burst);
            assert(g_producer_decision.provider == COBBA_RF_PRODUCER_ASSIGNED_IDLE);
        }
    }
}

static void test_sdcch_sacch_uses_dedicated_assignment(void)
{
    CobbaRfState *st = &g_test_rf_state;
    prepare_assigned_idle_fixture(st, 5u);
    st->bts_locked = 0;
    st->bts.assignment_generation = st->radio.rx_assignment.generation;
    st->observer.raw_amp = 32767;
    st->radio.legacy_rf_rx_window = 0;

    CobbaRfOwner owner = cobba_rf_owner_from_state(st);
    CobbaRfSampleObserverContext context;
    cobba_rf_sample_observer_context_init(&context, NULL, NULL);
    cobba_rf_sample_observer_set_producer(
        &context, remember_producer_decision, &g_producer_decision);
    owner.producer_observer = &context;

    /* Subslot 0 SACCH starts at multiframe position 32 on its assigned TN.
     * HAGAR already has signal before the legacy 56-QS receive lead. */
    for (unsigned burst = 0; burst < 4u; ++burst) {
        unsigned signal_words = 0;
        uint32_t fn = 2174u + burst;
        for (unsigned offset = 0; offset < 56u; ++offset) {
            uint64_t air = (uint64_t)fn * GSM_QS_PER_FRAME + RF_SLOT_QS + offset;
            st->bts_emit_qs = air;
            st->bts.clock.qs = air + 1u;
            st->bts.clock.cycle = st->bts.clock.qs * GSM_QS_PER_MCU_CYCLE;
            cobba_rf_clock_block(&owner, 17u, 1u);
            (void)cobba_rf_sample_result(&owner, 17u, NULL);
            assert(g_producer_decision.fn == fn);
            assert(g_producer_decision.provider == COBBA_RF_PRODUCER_SACCH);
            signal_words += g_producer_decision.sample != 0;
        }
        assert(signal_words > 0);
    }
}

static void test_assigned_idle_cannot_escape_offcarrier_filter(void)
{
    int16_t samples[2][2][592];
    CobbaRfState *st = &g_test_rf_state;
    for (unsigned off = 0u; off < 2u; ++off) {
        for (unsigned tsc = 0u; tsc < 2u; ++tsc) {
            prepare_assigned_idle_fixture(st, 5u + tsc);
            st->handset.synth_discriminator = 1;
            st->handset.synth_arfcn = off ? 18u : 17u;
            st->observer.noise_dbm = -70;
            CobbaRfOwner owner = cobba_rf_owner_from_state(st);
            for (unsigned i = 0u; i < 592u; ++i) {
                uint64_t air = (uint64_t)9078u * 5000u + 625u + i;
                st->bts_emit_qs = air;
                st->bts.clock.qs = air + 1u;
                st->bts.clock.cycle = st->bts.clock.qs * 12u;
                cobba_rf_clock_block(&owner, 17u, 1u);
                samples[off][tsc][i] = cobba_rf_sample_result(&owner, 17u, NULL).value;
            }
        }
    }
    /* On carrier the actual training sequence is observable. Off carrier
     * it cannot colour the noise, even while an SDCCH assignment persists. */
    assert(memcmp(samples[0][0], samples[0][1], sizeof samples[0][0]) != 0);
    assert(memcmp(samples[1][0], samples[1][1], sizeof samples[1][0]) == 0);
}

static void test_cbch_owns_only_its_bursts(void)
{
    static const struct {
        unsigned fn, pos, carrier;
        int cbch;
    } probes[] = {
        {7u, 1875u, 17u, 0}, {8u, 1874u, 17u, 0},
        {8u, 1875u, 17u, 1}, {8u, 2150u, 17u, 1}, {8u, 2151u, 17u, 1},
        {8u, 2466u, 17u, 1}, {8u, 2467u, 17u, 0},
        {11u, 1875u, 17u, 1}, {12u, 1875u, 17u, 0},
        {164u, 1875u, 17u, 1}, {212u, 1875u, 17u, 0},
        {416u, 1875u, 17u, 1}, {8u, 1875u, 18u, 0},
    };
    CobbaRfState *st = &g_test_rf_state;

    for (unsigned i = 0; i < sizeof probes / sizeof probes[0]; i++) {
        CobbaRfSampleObserverContext context;
        prepare_assigned_idle_fixture(st, 5u);
        st->bts.cfg.bs_ag_blks_res = 1u;
        st->radio.rx_assignment.valid = 0u;
        st->handset.synth_arfcn = (uint16_t)probes[i].carrier;
        st->observer.raw_amp = 32767;
        CobbaRfOwner owner = cobba_rf_owner_from_state(st);
        cobba_rf_sample_observer_context_init(&context, NULL, NULL);
        cobba_rf_sample_observer_set_producer(
            &context, remember_producer_decision, &g_producer_decision);
        owner.producer_observer = &context;
        uint64_t air = (uint64_t)probes[i].fn * 5000u + probes[i].pos;
        st->bts_emit_qs = air;
        st->bts.clock.qs = air + 1u;
        st->bts.clock.cycle = st->bts.clock.qs * 12u;
        cobba_rf_clock_block(&owner, (uint16_t)probes[i].carrier, 1u);
        (void)cobba_rf_sample_result(&owner, (uint16_t)probes[i].carrier, NULL);
        assert(g_producer_decision.fn == probes[i].fn);
        assert((g_producer_decision.provider == COBBA_RF_PRODUCER_CBCH) == probes[i].cbch);
        if (probes[i].pos == 2150u || probes[i].pos == 2151u) {
            uint8_t l2[4][23], coded[4][114], bits[148];
            int16_t wave[336][2];
            gsm_bts_cbch_cell_info_l2(l2);
            gsm_bcch_encode(l2[0], coded);
            gsm_normal_burst(coded[0], 5u, bits);
            rf_gmsk_laurent_2sps_at_qs(&st->radio, &st->handset, bits, 1875u, wave);
            /* Both words are pair 137, anchored at the even air QS 2150. */
            int16_t expected = (int16_t)((wave[137][probes[i].pos & 1u] * 32767) >> 15);
            assert((int16_t)g_producer_decision.sample == expected);
        }
    }
}

static void test_source_channel_provenance(void)
{
    CobbaRfState *st = &g_test_rf_state;
    CobbaRfSampleResult read;
    CobbaRfSampleObserverContext context;

    /* A FIFO word keeps the producer channel even when the read-time tune
     * tap has moved by the time P27 consumes it. */
    prepare_sample_fixture(st);
    st->handset.synthtap = 1;
    st->handset.synth_arfcn = 42u;
    CobbaRfOwner clock_owner = cobba_rf_owner_from_state(st);
    cobba_rf_clock_block(&clock_owner, 17u, 1u);
    memset(&g_sample_event, 0, sizeof g_sample_event);
    cobba_rf_sample_observer_context_init(&context, remember_sample_event,
                                          &g_sample_event);
    CobbaRfOwner read_owner = cobba_rf_owner_from_state(st);
    read = cobba_rf_sample_result(&read_owner, 99u, &context);
    assert(read.reason == COBBA_RF_SAMPLE_REASON_FIFO);
    assert(read.source_arfcn == 42u);
    assert(read.arfcn == 99u);
    assert(g_sample_event.source_arfcn == 42u);
    assert(g_sample_event.arfcn == 99u);

    /* The pre-clock direct path uses the channel selected for that generated
     * word and reports the read-time tap separately. */
    prepare_sample_fixture(st);
    CobbaRfOwner direct_owner = cobba_rf_owner_from_state(st);
    read = cobba_rf_sample_result(&direct_owner, 88u, NULL);
    assert(read.reason == COBBA_RF_SAMPLE_REASON_PRECLOCK_DIRECT);
    assert(read.source_arfcn == 88u);
    assert(read.arfcn == 88u);
    assert(read.source != COBBA_RF_SAMPLE_SOURCE_DIAGNOSTIC);
    assert((read.status & COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC) == 0u);
    assert(read.diagnostic_provider == 0u);
    assert(read.diagnostic_window == 0u);

    /* A P04/capture-fed word has no proven RF source carrier; its assignment
     * token describes the requested receiver context, not where it came from. */
    prepare_sample_fixture(st);
    st->radio.capture_active = 1;
    st->radio.capture_count = 1u;
    st->radio.capture_cursor = 0u;
    st->radio.capture[0] = 0x1234u;
    CobbaRfOwner capture_owner = cobba_rf_owner_from_state(st);
    cobba_rf_clock_block(&capture_owner, 21u, 1u);
    read = cobba_rf_sample_result(&capture_owner, 21u, NULL);
    assert(read.source == COBBA_RF_SAMPLE_SOURCE_CAPTURE);
    assert(read.source_arfcn == 0xFFFFu);

    /* Diagnostic transport words return before RF channel selection, so they
     * stay unassigned even when generated into the hardware FIFO. */
    prepare_sample_fixture(st);
    st->observer.transport_pattern = 1;
    CobbaRfOwner transport_owner = cobba_rf_owner_from_state(st);
    cobba_rf_clock_block(&transport_owner, 31u, 1u);
    read = cobba_rf_sample_result(&transport_owner, 32u, NULL);
    assert(read.reason == COBBA_RF_SAMPLE_REASON_FIFO);
    assert(read.source_arfcn == 0xFFFFu);
    assert(read.arfcn == 32u);

    /* Quiet blocks and later underruns have no source carrier. */
    prepare_sample_fixture(st);
    CobbaRfOwner quiet_owner = cobba_rf_owner_from_state(st);
    cobba_rf_clock_quiet_block(&quiet_owner, 1u);
    read = cobba_rf_sample_result(&quiet_owner, 44u, NULL);
    assert(read.value == 0u);
    assert(read.source_arfcn == 0xFFFFu);
    read = cobba_rf_sample_result(&quiet_owner, 44u, NULL);
    assert(read.reason == COBBA_RF_SAMPLE_REASON_FIFO_UNDERRUN);
    assert(read.source_arfcn == 0xFFFFu);

    /* Drop oldest, wrap the ring, and ensure the new slot tag stays paired
     * with its sample while older words retain their original channel. */
    fixture_scan(st, 0x100u, 0x200u, 17u);
    st->observer.tx_trace_init = 1;
    CobbaRfOwner wrap_owner = cobba_rf_owner_from_state(st);
    cobba_rf_clock_scan_block(&wrap_owner, 7u, RF_FIFO_WORDS);
    cobba_rf_clock_scan_block(&wrap_owner, 8u, 1u);
    assert(st->handset.fifo_count == RF_FIFO_WORDS);
    assert(st->handset.fifo_dropped == 1u);
    for (unsigned i = 0; i < RF_FIFO_WORDS; ++i) {
        read = cobba_rf_sample_result(&wrap_owner, 99u, NULL);
        if (i == 0u) {
            assert(read.source_arfcn == 7u);
            assert(read.source_pos == 1u);
        } else if (i == RF_FIFO_WORDS - 1u) {
            assert(read.source_arfcn == 8u);
            assert(read.source_pos == 0u);
        }
    }
}

static void make_diagnostic_window(CobbaRfDiagnosticWindow *window,
                                   const int16_t words[32],
                                   uint32_t provider, uint32_t id,
                                   uint64_t first_word)
{
    memset(window, 0, sizeof *window);
    window->words = words;
    window->count = 32u;
    window->provider_id = provider;
    window->window_id = id;
    window->first_word = first_word;
    window->source_arfcn = 42u;
    window->burst = 'S';
}

static void test_diagnostic_window_is_one_fifo_block(void)
{
    CobbaRfState *st = &g_test_rf_state;
    int16_t words[32];
    CobbaRfDiagnosticWindow window;
    CobbaRfSampleObserverContext context;
    CobbaRfOwner owner;
    uint64_t bts_qs_before;
    uint64_t emit_qs_before;
    uint32_t nreads_before;
    uint32_t synth_before;

    cobba_rf_state_init(st);
    st->radio.init = 1;
    st->radio.on = 0;
    st->radio.nreads = 0x1234u;
    st->handset.rx_enabled = 0;
    st->handset.synth_arfcn = 77u;
    st->bts.clock.qs = 0x223344u;
    st->bts_emit_qs = 0x556677u;
    for (unsigned i = 0; i < 32u; ++i)
        words[i] = (int16_t)(-12000 + (int)i * 67);
    words[0] = INT16_MIN;
    words[31] = INT16_MAX;
    make_diagnostic_window(&window, words, 7u, 19u, 0x200u);
    bts_qs_before = st->bts.clock.qs;
    emit_qs_before = st->bts_emit_qs;
    nreads_before = st->radio.nreads;
    synth_before = st->handset.synth_arfcn;

    owner = cobba_rf_owner_from_state(st);
    assert(cobba_rf_enqueue_diagnostic_window(&owner, &window) ==
           COBBA_RF_WINDOW_OK);
    assert(cobba_rf_diagnostic_window_pending(&owner) == 1);
    assert(st->handset.fifo_count == 32u);
    assert(st->radio.on == 0);
    assert(st->handset.rx_enabled == 0);
    assert(st->bts.clock.qs == bts_qs_before);
    assert(st->bts_emit_qs == emit_qs_before);
    assert(st->radio.nreads == nreads_before);
    assert(st->handset.synth_arfcn == synth_before);

    memset(&g_sample_event, 0, sizeof g_sample_event);
    cobba_rf_sample_observer_context_init(&context, remember_sample_event,
                                          &g_sample_event);
    for (unsigned i = 0; i < 32u; ++i) {
        CobbaRfSampleResult read;
        owner = cobba_rf_owner_from_state(st);
        read = cobba_rf_sample_result(&owner, 99u, &context);
        assert(read.reason == COBBA_RF_SAMPLE_REASON_FIFO);
        assert(read.source == COBBA_RF_SAMPLE_SOURCE_DIAGNOSTIC);
        assert((read.status & (COBBA_RF_SAMPLE_STATUS_FIFO |
                               COBBA_RF_SAMPLE_STATUS_PROVENANCE |
                               COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC)) ==
               (COBBA_RF_SAMPLE_STATUS_FIFO |
                COBBA_RF_SAMPLE_STATUS_PROVENANCE |
                COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC));
        assert(read.value == (uint16_t)words[i]);
        assert(read.arfcn == 99u);
        assert(read.source_arfcn == 42u);
        assert(read.diagnostic_provider == 7u);
        assert(read.diagnostic_window == 19u);
        assert(read.diagnostic_offset == 0x200u + i);
        assert(read.source_qs == UINT64_MAX);
        assert(read.source_fn == UINT32_MAX);
        assert(read.source_pos == UINT32_MAX);
        assert(read.burst == 'S');
        assert(read.lane == ((i & 1u) ? 'Q' : 'I'));
        assert(cobba_rf_diagnostic_window_pending(&owner) ==
               (i < 31u ? 1 : 0));
        if (i == 0u || i == 31u) {
            assert(g_sample_event.diagnostic_provider == 7u);
            assert(g_sample_event.diagnostic_window == 19u);
            assert(g_sample_event.diagnostic_offset == 0x200u + i);
        }
    }
    assert(st->handset.fifo_count == 0u);
    owner = cobba_rf_owner_from_state(st);
    {
        CobbaRfSampleResult read = cobba_rf_sample_result(&owner, 99u, NULL);
        assert(read.reason == COBBA_RF_SAMPLE_REASON_RX_CLOSED);
        assert((read.status & COBBA_RF_SAMPLE_STATUS_RX_CLOSED) != 0u);
        assert(read.source != COBBA_RF_SAMPLE_SOURCE_DIAGNOSTIC);
    }
    assert(st->radio.on == 0);
    assert(st->handset.rx_enabled == 0);
    assert(st->bts.clock.qs == bts_qs_before);
    assert(st->bts_emit_qs == emit_qs_before);
    assert(st->radio.nreads == nreads_before);
    assert(st->handset.synth_arfcn == synth_before);
}

static void test_diagnostic_window_admission_is_atomic(void)
{
    CobbaRfState *st = &g_test_rf_state;
    int16_t first[32], second[32];
    CobbaRfDiagnosticWindow a, b, invalid;
    CobbaRfOwner owner;

    cobba_rf_state_init(st);
    st->radio.init = 1;
    for (unsigned i = 0; i < 32u; ++i) {
        first[i] = (int16_t)(100 + (int)i);
        second[i] = (int16_t)(900 + (int)i);
    }
    make_diagnostic_window(&a, first, 11u, 21u, 0x300u);
    make_diagnostic_window(&b, second, 12u, 22u, 0x400u);
    owner = cobba_rf_owner_from_state(st);
    assert(cobba_rf_enqueue_diagnostic_window(&owner, &a) ==
           COBBA_RF_WINDOW_OK);
    assert(cobba_rf_enqueue_diagnostic_window(&owner, &b) ==
           COBBA_RF_WINDOW_BUSY);
    invalid = a;
    invalid.count = 31u;
    assert(cobba_rf_enqueue_diagnostic_window(&owner, &invalid) ==
           COBBA_RF_WINDOW_INVALID);
    invalid = a;
    invalid.first_word++;
    assert(cobba_rf_enqueue_diagnostic_window(&owner, &invalid) ==
           COBBA_RF_WINDOW_INVALID);
    assert(st->handset.fifo_count == 32u);
    assert(cobba_rf_diagnostic_window_pending(&owner) == 1);

    /* Rejected admission leaves the original input intact and in order. */
    for (unsigned i = 0; i < 32u; ++i) {
        CobbaRfSampleResult read;
        owner = cobba_rf_owner_from_state(st);
        read = cobba_rf_sample_result(&owner, 42u, NULL);
        assert(read.value == (uint16_t)first[i]);
        assert(read.diagnostic_provider == 11u);
        assert(read.diagnostic_window == 21u);
        assert(read.diagnostic_offset == 0x300u + i);
    }

    /* Caller storage is copied at admission; no pointer survives in state. */
    memset(first, 0x5A, sizeof first);
    make_diagnostic_window(&a, first, 11u, 23u, 0x500u);
    owner = cobba_rf_owner_from_state(st);
    assert(cobba_rf_enqueue_diagnostic_window(&owner, &a) ==
           COBBA_RF_WINDOW_OK);
    memset(first, 0xA5, sizeof first);
    owner = cobba_rf_owner_from_state(st);
    {
        CobbaRfSampleResult read = cobba_rf_sample_result(&owner, 42u, NULL);
        assert(read.value == 0x5A5Au);
        assert(read.diagnostic_window == 23u);
    }
}

static void test_diagnostic_generation_exhaustion_is_atomic(void)
{
    CobbaRfState *st = &g_test_rf_state;
    int16_t words[32] = { 0 };
    CobbaRfDiagnosticWindow window;
    CobbaRfOwner owner;
    uint64_t bts_qs_before;
    uint32_t nreads_before;
    uint32_t dropped_before;
    unsigned head_before;

    cobba_rf_state_init(st);
    st->radio.init = 1;
    st->radio.nreads = 0x3456u;
    st->handset.fifo_block_generation = UINT32_MAX;
    bts_qs_before = st->bts.clock.qs;
    nreads_before = st->radio.nreads;
    dropped_before = st->handset.fifo_dropped;
    head_before = st->handset.fifo_head;
    make_diagnostic_window(&window, words, 17u, 27u, 0x800u);

    owner = cobba_rf_owner_from_state(st);
    assert(cobba_rf_enqueue_diagnostic_window(&owner, &window) ==
           COBBA_RF_WINDOW_GENERATION_EXHAUSTED);
    assert(st->handset.fifo_block_generation == UINT32_MAX);
    assert(st->handset.fifo_count == 0u);
    assert(st->handset.fifo_head == head_before);
    assert(st->handset.fifo_dropped == dropped_before);
    assert(st->bts.clock.qs == bts_qs_before);
    assert(st->radio.nreads == nreads_before);
    assert(st->radio.on == 0);
    assert(st->handset.rx_enabled == 0);
}

static void test_normal_fifo_overwrite_clears_diagnostic_origin(void)
{
    CobbaRfState *st = &g_test_rf_state;
    int16_t words[32];
    CobbaRfDiagnosticWindow window;
    CobbaRfOwner owner;

    cobba_rf_state_init(st);
    st->radio.init = 1;
    for (unsigned i = 0; i < 32u; ++i)
        words[i] = (int16_t)(-3000 + (int)i * 17);
    make_diagnostic_window(&window, words, 23u, 29u, 0x900u);
    owner = cobba_rf_owner_from_state(st);
    assert(cobba_rf_enqueue_diagnostic_window(&owner, &window) ==
           COBBA_RF_WINDOW_OK);
    assert(st->handset.fifo_count == 32u);

    /* The ordinary quiet producer replaces the entire old 32-word window
     * and wraps the existing 64-slot ring without leaving stale diagnostics. */
    owner = cobba_rf_owner_from_state(st);
    cobba_rf_clock_quiet_block(&owner, 64u);
    assert(st->handset.fifo_count == 64u);
    assert(st->handset.fifo_dropped == 32u);
    owner = cobba_rf_owner_from_state(st);
    assert(cobba_rf_diagnostic_window_pending(&owner) == 0);
    for (unsigned i = 0; i < 64u; ++i) {
        CobbaRfSampleResult read;
        owner = cobba_rf_owner_from_state(st);
        read = cobba_rf_sample_result(&owner, 42u, NULL);
        assert(read.reason == COBBA_RF_SAMPLE_REASON_FIFO);
        assert(read.source != COBBA_RF_SAMPLE_SOURCE_DIAGNOSTIC);
        assert((read.status & COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC) == 0u);
        assert(read.diagnostic_provider == 0u);
        assert(read.diagnostic_window == 0u);
        assert(read.diagnostic_offset == 0u);
    }
    assert(st->handset.fifo_count == 0u);
}

static void test_diagnostic_window_snapshot_and_reset(void)
{
    CobbaRfState *st = &g_test_rf_state;
    int16_t words[32];
    CobbaRfDiagnosticWindow window;
    CobbaRfOwner owner;
    size_t snapshot_size;
    uint8_t *snapshot;

    cobba_rf_state_init(st);
    st->radio.init = 0;
    st->radio.on = 0;
    st->handset.rx_enabled = 0;
    st->bts.clock.qs = 0x12345678u;
    st->bts_emit_qs = 0x87654321u;
    for (unsigned i = 0; i < 32u; ++i)
        words[i] = (int16_t)(-7000 + (int)i * 31);
    make_diagnostic_window(&window, words, 31u, 41u, 0x600u);
    owner = cobba_rf_owner_from_state(st);
    assert(cobba_rf_enqueue_diagnostic_window(&owner, &window) ==
           COBBA_RF_WINDOW_OK);
    for (unsigned i = 0; i < 5u; ++i) {
        CobbaRfSampleResult read;
        owner = cobba_rf_owner_from_state(st);
        read = cobba_rf_sample_result(&owner, 42u, NULL);
        assert(read.value == (uint16_t)words[i]);
    }

    snapshot_size = cobba_rf_snapshot_size();
    snapshot = (uint8_t *)malloc(snapshot_size);
    assert(snapshot != NULL);
    cobba_rf_receiver_gain_set(&owner, 65536u);
    assert(cobba_rf_snapshot_version() == 38u);
    assert(cobba_rf_snapshot_save(st, snapshot, snapshot_size) ==
           (int)snapshot_size);
    cobba_rf_state_init(st);
    assert(cobba_rf_snapshot_load(st, snapshot, snapshot_size, false) == 0);
    free(snapshot);
    assert(st->radio.init == 0);
    assert(st->radio.on == 0);
    assert(st->handset.rx_gain_valid == 1u);
    assert(cobba_rf_receiver_gain_q15(&st->handset) == 65536u);
    assert(st->handset.rx_enabled == 0);
    assert(st->bts.clock.qs == 0x12345678u);
    assert(st->bts_emit_qs == 0x87654321u);
    assert(st->handset.fifo_count == 27u);
    owner = cobba_rf_owner_from_state(st);
    assert(cobba_rf_diagnostic_window_pending(&owner) == 1);
    for (unsigned i = 5u; i < 32u; ++i) {
        CobbaRfSampleResult read;
        owner = cobba_rf_owner_from_state(st);
        read = cobba_rf_sample_result(&owner, 42u, NULL);
        assert(read.value == (uint16_t)words[i]);
        assert(read.source == COBBA_RF_SAMPLE_SOURCE_DIAGNOSTIC);
        assert(read.diagnostic_provider == 31u);
        assert(read.diagnostic_window == 41u);
        assert(read.diagnostic_offset == 0x600u + i);
    }
    assert(st->handset.fifo_count == 0u);
    assert(cobba_rf_diagnostic_window_pending(&owner) == 0);
    assert(st->radio.init == 0);
    assert(st->radio.on == 0);
    assert(st->handset.rx_enabled == 0);
    assert(st->bts.clock.qs == 0x12345678u);
    assert(st->bts_emit_qs == 0x87654321u);

    /* Full peripheral-state reset clears an admitted but unread window. */
    make_diagnostic_window(&window, words, 31u, 42u, 0x700u);
    owner = cobba_rf_owner_from_state(st);
    assert(cobba_rf_enqueue_diagnostic_window(&owner, &window) ==
           COBBA_RF_WINDOW_OK);
    cobba_rf_state_init(st);
    owner = cobba_rf_owner_from_state(st);
    assert(st->handset.fifo_count == 0u);
    assert(cobba_rf_diagnostic_window_pending(&owner) == 0);
}

/* Programmed off-carrier discriminator: a receiver the DSP tuned away from
 * the frozen configured carrier hears incoherent noise, never exact zeros.
 * Exact-zero dwells corrupt the ROM-4 scan calibration (flat neighbor slots,
 * rejected SCH, then a neighbor-excursion park with no return tune);
 * coherent leakage would fabricate phantom neighbors instead. Verify
 * carrier fill and receiver noise separately, including before lock. */
static void test_offcarrier_default_is_incoherent_noise(void)
{
    SavedEnvValue saved_disc = save_env_value("DSP54_RF_SYNTHDISC");
    SavedEnvValue saved_cosim = save_env_value("DSP54_COSIM");
    SavedEnvValue saved_model = save_env_value("DSP54_RFMODEL");
    SavedEnvValue saved_bts = save_env_value("DSP54_RF_BTS");
    SavedEnvValue saved_cont = save_env_value("DSP54_RF_CONTINUOUS");
    CobbaRfState st;
    uint16_t window[32];
    uint64_t fill_energy, off_energy, opted_out_energy;

    assert(setenv("DSP54_RFMODEL", "1", 1) == 0);
    assert(setenv("DSP54_RF_BTS", "1", 1) == 0);
    assert(unsetenv("DSP54_RF_CONTINUOUS") == 0);

    /* Follow the projected receiver setting with no diagnostic override. */
    assert(unsetenv("DSP54_RF_SYNTHDISC") == 0);
    assert(setenv("DSP54_COSIM", "1", 1) == 0);
    fixture_air_clock_profile(&st, -1, 1u);
    assert(st.handset.synth_discriminator == 1);
    assert(st.radio.rx_assignment.valid == 0u);

    /* Unprofiled component fixtures retain a silent floor. */
    assert(unsetenv("DSP54_COSIM") == 0);
    assert(unsetenv("DSP54_RF_SYNTHDISC") == 0);
    fixture_air_clock(&st, -1);
    assert(st.handset.synth_discriminator == 0);

    /* Mechanism (explicit opt-in, harness-independent): a programmed
     * off-carrier tap hears incoherent noise, present but far below any
     * coherent carrier waveform. */
    assert(setenv("DSP54_RF_SYNTHDISC", "1", 1) == 0);
    fixture_air_clock(&st, -1);
    assert(st.handset.synth_discriminator == 1);
    assert(st.handset.synth_arfcn == 586u);
    assert(cobba_rf_receiver_incoherent(&st.handset, &st.bts) == 0);
    fill_energy = collect_air_window(&st, 678u, 1418u, 586u, window);
    assert(fill_energy != 0u);
    st.handset.synth_arfcn = 587u;
    assert(cobba_rf_receiver_incoherent(&st.handset, &st.bts) != 0);
    off_energy = collect_air_window(&st, 678u, 1418u, 587u, window);
    assert(off_energy != 0u);
    assert(off_energy < fill_energy / 100u);
    st.handset.synth_arfcn = 586u;
    assert(cobba_rf_receiver_incoherent(&st.handset, &st.bts) == 0);

    /* PLUSSA opens its receive window 56 QS later. The cell still
     * transmits in otherwise idle slots during a pre-lock survey. */
    fixture_air_clock(&st, -1);
    st.radio.legacy_rf_rx_window = 1;
    st.bts_locked = 0;
    const uint64_t idle = collect_air_window(&st, 678u, 1418u, 586u, window);
    assert(idle == fill_energy);
    assert(collect_air_window(&st, 678u, 1842u, 586u, window) == 0u);
    st.handset.synth_arfcn = 587u;
    const uint64_t vacant = collect_air_window(&st, 678u, 1418u, 587u, window);
    assert(vacant > 0u && vacant < idle / 100u);

    /* Explicit opt-out restores the legacy exact-zero off-carrier floor. */
    assert(setenv("DSP54_RF_SYNTHDISC", "0", 1) == 0);
    fixture_air_clock_profile(&st, -1, 1u);
    assert(st.radio.rf_offchannel_noise == 1u);
    assert(st.handset.synth_discriminator == 0);
    st.handset.synth_arfcn = 587u;
    assert(cobba_rf_receiver_incoherent(&st.handset, &st.bts) == 0);
    opted_out_energy = collect_air_window(&st, 678u, 1418u, 587u, window);
    assert(opted_out_energy == 0u);

    restore_env_value("DSP54_RF_SYNTHDISC", &saved_disc);
    restore_env_value("DSP54_COSIM", &saved_cosim);
    restore_env_value("DSP54_RFMODEL", &saved_model);
    restore_env_value("DSP54_RF_BTS", &saved_bts);
    restore_env_value("DSP54_RF_CONTINUOUS", &saved_cont);
}

/* 0x8E4-advance payload-hash guard oracle (production helpers owned by
 * cobba.c; declared here so no production header changes). The DSP
 * commits a D2M frame as one producer advance over the 0x880-based ring
 * image: word0 packs {HIGH=len, LOW=opcode} and the record occupies
 * 1+(len+1)/2 halfwords. A deferred tail-commit racing scratch reuse
 * lands header-good/payload-torn: the record walk stays valid while the
 * span hash diverges from the golden commit. */
extern uint32_t cobba_d2m_span_hash(const uint16_t *words, unsigned n);
extern int cobba_d2m_span_records(const uint16_t *words, unsigned n);

static void test_d2m_span_guard_catches_torn_commit(void)
{
    /* Golden op=0x80 len=33 commit: 18 halfwords, deterministic bytes. */
    static const uint16_t golden[18] = {
        0x2180u, 0x0500u, 0x5000u, 0x0632u, 0x0001u, 0x0000u, 0x7450u, 0x1956u,
        0xA159u, 0x8CA3u, 0xDB9Eu, 0x0699u, 0x199Fu, 0x3385u, 0x442Du, 0x1A5Au,
        0xAD3Du, 0x2E00u
    };
    static uint16_t retune[18];
    uint32_t golden_hash;
    unsigned i;

    assert(cobba_d2m_span_records(golden, 18u) == 1);
    assert(cobba_d2m_span_records(golden, 17u) == -1);
    assert(cobba_d2m_span_records(golden, 0u) == 0);
    assert(cobba_d2m_span_records(NULL, 18u) == -1);
    assert(cobba_d2m_span_hash(NULL, 18u) == 0u);
    golden_hash = cobba_d2m_span_hash(golden, 18u);
    assert(golden_hash == cobba_d2m_span_hash(golden, 18u));
    /* Per-run-random payload with a stable header: same walk, new hash. */
    for (i = 0u; i < 18u; ++i)
        retune[i] = (uint16_t)(golden[i] ^ (uint16_t)(0x1B1Bu + i));
    retune[0] = golden[0];
    assert(cobba_d2m_span_records(retune, 18u) == 1);
    assert(cobba_d2m_span_hash(retune, 18u) != golden_hash);
    /* Two records in one advance walk both. */
    {
        static const uint16_t two[20] = {
            0x0E51u, 0x4000u, 0x0000u, 0x3400u, 0x0100u, 0x0014u, 0x0085u, 0x3D00u,
            0x2180u, 0x0500u, 0x5000u, 0x0632u, 0x0001u, 0x0000u, 0x7450u, 0x1956u,
            0xA159u, 0x8CA3u, 0xDB9Eu, 0x0699u
        };
        assert(cobba_d2m_span_records(two, 8u) == 1);
        assert(cobba_d2m_span_records(two, 20u) == -1);
    }
}

int main(void)
{
    test_serving_observer_is_inert();
    test_profile_receive_window();
    test_d2m_span_guard_catches_torn_commit();
    CobbaRfState *st = &g_test_rf_state;
    CobbaRfContractState out;
    uint64_t sched;
    uint32_t frame, pos;

    /* NULL shutters hold on both seams. */
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    cobba_rf_contract_peek_state(&cobba_owner, NULL);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(st);
    cobba_rf_contract_state(&cobba_owner2, NULL);

    /* Pre-init peek is an all-zero snapshot. */
    cobba_rf_state_init(st);
    memset(&out, 0xA5, sizeof out);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(st);
    cobba_rf_contract_peek_state(&cobba_owner3, &out);
    assert(out.sample_seq == 0u);
    assert(out.bts_timeline == 0u);
    assert(out.master_cycle == 0u);

    fixture_bts_timeline();
    sched = 0x100000u + 100u;
    frame = (uint32_t)(sched / 5000u);
    pos = (uint32_t)(sched % 5000u);
    memset(&out, 0, sizeof out);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(st);
    cobba_rf_contract_peek_state(&cobba_owner4, &out);
    assert(out.sample_seq == (uint32_t)sched);
    assert(out.frame == frame);
    assert(out.pos == pos);
    assert(out.burst == gsm_ts0_sched(frame % 51u));
    assert(out.bts_timeline == 1u);
    assert(out.bts_locked == 1u);
    assert(out.bts_cfg_frozen == 1u);
    assert(out.serving_bsic_valid == 1u);
    assert(out.serving_bsic == 0x21u);
    assert(out.config_epoch == 7u);
    assert(out.assignment_generation == 5u);
    assert(out.assignment_config_epoch == 6u);
    assert(out.assignment_native_config_epoch == 7u);
    assert(out.master_cycle == 0x200u);
    assert(out.master_qs == 0x100000u);
    assert(out.emitted_qs == 0x300u);
    assert(out.bts_phase_qs == 100u);
    assert(out.sync_advance == 11u);
    assert(out.interval_reads == 13u);
    assert(out.transport_seq == 17u);
    assert(out.fifo_dropped == 19u);
    assert(out.fifo_underruns == 23u);
    assert(out.fifo_count == 29u);
    assert(out.rx_enabled == 1u);
    assert(out.synth_arfcn == 50u);
    assert(out.synth_programmed == 1u);
    assert(out.detector_air_qs == 0x400u);

    /* Out-of-range BSIC clears the serving-valid bit and masks the value. */
    st->bts.cfg.bsic = 0x40u;
    memset(&out, 0, sizeof out);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(st);
    cobba_rf_contract_peek_state(&cobba_owner5, &out);
    assert(out.serving_bsic_valid == 0u);
    assert(out.serving_bsic == 0u);
    st->bts.cfg.bsic = 0x21u;

    /* Unprogrammed synthesizer clears the programmed bit. */
    st->handset.synth_arfcn = 0xFFFFu;
    memset(&out, 0, sizeof out);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(st);
    cobba_rf_contract_peek_state(&cobba_owner6, &out);
    assert(out.synth_arfcn == 0xFFFFu);
    assert(out.synth_programmed == 0u);
    st->handset.synth_arfcn = 50u;

    /* Off-air timeline drops the BTS bits and uses the free-run counter. */
    st->bts_on = 0;
    st->radio.nreads = 0x800u;
    memset(&out, 0, sizeof out);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(st);
    cobba_rf_contract_peek_state(&cobba_owner7, &out);
    assert(out.bts_timeline == 0u);
    assert(out.serving_bsic_valid == 0u);
    assert(out.sample_seq == 0x800u);
    assert(out.frame == (uint32_t)((0x800u + 11u) / 5000u));
    assert(out.pos == (uint32_t)((0x800u + 11u) % 5000u));

    test_untimed_scan_block();
    test_configured_c0_idle_fill();
    test_receiver_commands();
    test_receiver_gain_scales_future_adc_only();
    test_receiver_noise_resolution();
    test_receiver_gain_midburst_snapshot();
    test_cell_dbm_set_changes_only_configured_cell_input();
    test_source_channel_provenance();
    test_producer_decision_observer_is_inert();
    test_assigned_idle_owns_its_timeslot();
    test_sdcch_sacch_uses_dedicated_assignment();
    test_assigned_idle_cannot_escape_offcarrier_filter();
    test_cbch_owns_only_its_bursts();
    test_diagnostic_window_is_one_fifo_block();
    test_diagnostic_window_admission_is_atomic();
    test_diagnostic_generation_exhaustion_is_atomic();
    test_normal_fifo_overwrite_clears_diagnostic_origin();
    test_diagnostic_window_snapshot_and_reset();
    test_retune_preserves_settled_arming();
    test_retune_clears_unarmed_lock();
    test_offcarrier_default_is_incoherent_noise();

    printf("contract snapshot mapping vectors passed\n");
    return 0;
}
