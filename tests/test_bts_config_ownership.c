#include "mad2/cobba.h"
#include "gsm/bts/gsm_bts.h"
#include "gsm/l1/gsm_rach.h"
#include "gsm/radio/gsm_radio_tx_wave.h"
#include "machine/cobba_snapshot.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Config ownership (refactor Phase 9.5e): the installed serving-cell
 * snapshot lives ONLY in the nested BTS runtime (st->bts.cfg/epoch/
 * frozen). Install, frozen-identical reinstall, reconfigure, and
 * frozen-differing reject all behave on the BTS generation discipline;
 * events stamped with the live epoch are current, older ones stale. */

static CobbaRfState g_state;

static CobbaRfBtsConfig cfg(void)
{
    CobbaRfBtsConfig c;
    memset(&c, 0, sizeof c);
    c.plmn[0] = 0x13; c.plmn[1] = 0x00; c.plmn[2] = 0x62;
    c.lac = 1; c.cid = 1; c.arfcn = 1; c.bsic = 5;
    return c;
}

static void test_scheduled_fcch_capture_phase(bool legacy_window)
{
    static CobbaRfState state;
    const CobbaRfBtsConfig config = cfg();
    struct {
        uint16_t value;
        char lane;
    } live[32];
    const uint64_t first = 30u * 5000u + 24u;

    cobba_rf_state_init(&state);
    CobbaRfOwner owner = cobba_rf_owner_from_state(&state);
    cobba_rf_install_bts_config(&owner, &config);
    state.radio.init = state.radio.on = 1;
    state.radio.legacy_rf_rx_window = legacy_window;
    state.radio.acquisition.rpf = 5000;
    state.radio.acquisition.fcch_on = 1;
    state.radio.acquisition.fcch_len = 592;
    state.radio.acquisition.fcch_step = 2;
    state.observer.raw_amp = 6000;
    state.handset.synth_arfcn = config.arfcn;
    state.handset.rx_enabled = 1;
    state.bts_on = 1;
    state.bts_emit_qs = first;
    state.phase = 1;

    for (unsigned i = 0; i < sizeof live / sizeof live[0]; ++i) {
        const CobbaRfSampleResult sample = cobba_rf_sample_result(&owner, config.arfcn, NULL);
        assert(sample.burst == 'F' && sample.source_qs == first + i);
        live[i].value = sample.value;
        live[i].lane = sample.lane;
    }
    assert(live[0].value != live[4].value);
    assert(live[0].lane == 'I' && live[1].lane == 'Q');
    const unsigned words = sizeof live / sizeof live[0];
    state.bts_locked = 1;
    state.bts.clock.qs = first + words;
    state.radio.capture_active = 1;
    state.radio.capture_count = words;
    state.radio.capture_frame = 29;
    for (unsigned i = 0; i < words; ++i) {
        state.radio.capture_src_qs[i] = first - 5000u + i;
        state.radio.capture_src_pos[i] = 24u + i;
        state.radio.capture_src_fn[i] = 29u;
    }
    cobba_rf_clock_block(&owner, config.arfcn, words);
    for (unsigned i = 0; i < words; ++i) {
        const CobbaRfSampleResult sample = cobba_rf_sample_result(&owner, config.arfcn, NULL);
        assert(sample.source == COBBA_RF_SAMPLE_SOURCE_CAPTURE);
        assert(sample.source_qs == first + i);
        assert(sample.value == live[i].value && sample.lane == live[i].lane);
    }
}

static void read_broadcast(CobbaRfState *state, unsigned fn, char burst,
                           uint16_t *words, size_t count)
{
    CobbaRfOwner owner = cobba_rf_owner_from_state(state);
    state->bts_emit_qs = (uint64_t)fn * 5000u;
    for (size_t sample = 0; sample < count; sample++) {
        CobbaRfSampleResult word = cobba_rf_sample_result(&owner, 1u, NULL);
        assert(word.burst == burst && word.source_arfcn == 1u);
        words[sample] = word.value;
    }
}

static void test_same_epoch_broadcasts(void)
{
    static CobbaRfState cells[2];
    for (unsigned cell = 0; cell < 2u; cell++) {
        CobbaRfState *state = &cells[cell];
        CobbaRfBtsConfig config = cfg();
        config.cid += cell;
        config.bsic += 8u * cell;
        cobba_rf_state_init(state);
        CobbaRfOwner owner = cobba_rf_owner_from_state(state);
        cobba_rf_install_bts_config(&owner, &config);
        state->radio.init = state->radio.on = 1;
        state->radio.acquisition.rpf = 5000;
        state->radio.acquisition.fcch_on = 1;
        state->observer.noise_dbm = -110;
        state->observer.fs_dbm = -40;
        state->observer.raw_amp = 24000;
        state->observer.burst_amp = -1;
        state->observer.tone_step = 1;
        state->bts_on = 1;
        state->handset.synth_arfcn = 1u;
        state->handset.rx_enabled = 1;
        assert(state->bts.epoch == 1u);
    }

    const unsigned frames[] = {1, 104, 105, 106, 107};
    unsigned changed_si_bursts = 0;
    for (unsigned i = 0; i < sizeof frames / sizeof frames[0]; i++) {
        uint16_t first[672], other[672], again[672];
        char burst = i == 0 ? 'S' : 'B';
        size_t count = burst == 'S' ? 592u : 672u;
        size_t bytes = count * sizeof first[0];
        read_broadcast(&cells[0], frames[i], burst, first, count);
        read_broadcast(&cells[1], frames[i], burst, other, count);
        read_broadcast(&cells[0], frames[i], burst, again, count);
        assert(memcmp(first, again, bytes) == 0);
        if (i == 0)
            assert(memcmp(first, other, bytes) != 0);
        else if (memcmp(first, other, bytes) != 0)
            changed_si_bursts++;
    }
    assert(changed_si_bursts != 0);

    uint16_t original[672], legacy[672], restored[672];
    read_broadcast(&cells[0], 104u, 'B', original, 672u);
    cells[0].handset.c1legacy_presync = 1;
    read_broadcast(&cells[0], 104u, 'B', legacy, 672u);
    cells[0].handset.c1legacy_presync = 0;
    read_broadcast(&cells[0], 104u, 'B', restored, 672u);
    assert(memcmp(original, legacy, sizeof original) != 0);
    assert(memcmp(original, restored, sizeof original) == 0);
}

static void test_two_carriers_share_the_air_clock(void)
{
    static CobbaRfState state;
    const CobbaRfBtsConfig home = cfg();
    CobbaRfBtsConfig scan = home;
    scan.cid = 2u;
    scan.arfcn = 31u;
    scan.bsic = 14u;
    scan.lab_carrier_override = scan.arfcn;
    scan.agch_assignment_valid = 1u;
    scan.agch_tn = GSM_AGCH_FIXED_TN;
    scan.agch_tsc = GSM_AGCH_FIXED_TSC;
    scan.agch_arfcn = scan.arfcn;

    cobba_rf_state_init(&state);
    CobbaRfOwner owner = cobba_rf_owner_from_state(&state);
    cobba_rf_install_bts_config(&owner, &home);
    cobba_rf_seed_lab_cells(&state.radio, home.arfcn);
    assert(!cobba_rf_install_scan_cell(&owner, &home, -60));
    assert(cobba_rf_install_scan_cell(&owner, &scan, -66));
    assert(state.radio.ncells == 2 && state.radio.cell_arfcn[1] == scan.arfcn);
    assert(state.radio.cell_dbm[1] == -66);
    const uint32_t epoch = state.bts.epoch;
    state.radio.init = state.radio.on = 1;
    state.radio.legacy_rf_rx_window = 1;
    state.radio.acquisition.rpf = 5000;
    state.radio.acquisition.fcch_on = 1;
    state.radio.acquisition.fcch_len = 592;
    state.radio.acquisition.fcch_step = 2;
    state.observer.raw_amp = 8000;
    state.bts_on = 1;

    state.radio.independent_ccch = 1;
    const unsigned frames[] = {0u, 1u, 6u, 104u, 105u, 106u, 107u};
    const uint16_t channels[] = {home.arfcn, scan.arfcn, home.arfcn};
    unsigned different_si = 0;
    for (unsigned f = 0; f < sizeof frames / sizeof frames[0]; ++f) {
        uint16_t words[3][592];
        const char burst = f == 0u ? 'F' : f == 1u ? 'S' : f == 2u ? 'C' : 'B';
        const unsigned origin = burst == 'B' ? 56u : 0u;
        for (unsigned c = 0; c < sizeof channels / sizeof channels[0]; ++c) {
            cobba_rf_receiver_tune(&owner, channels[c]);
            state.handset.rx_enabled = 1;
            state.bts.clock.qs = (uint64_t)frames[f] * 5000u + origin;
            state.bts_emit_qs = state.bts.clock.qs;
            bool varying = false;
            for (unsigned i = 0; i < sizeof words[c] / sizeof words[c][0]; ++i) {
                const CobbaRfSampleResult sample = cobba_rf_sample_result(&owner, channels[c], NULL);
                assert(sample.burst == burst && sample.source_arfcn == channels[c]);
                assert(sample.source_fn == frames[f] && sample.source_pos == origin + i);
                words[c][i] = sample.value;
                varying |= sample.value != words[c][0];
            }
            if (burst == 'C')
                assert(varying);
        }
        assert(memcmp(words[0], words[2], sizeof words[0]) == 0);
        if (burst == 'F') {
            assert(words[0][0] && words[1][0]);
            assert(memcmp(words[0], words[1], sizeof words[0]) == 0);
        } else if (burst == 'S' || burst == 'C') {
            assert(memcmp(words[0], words[1], sizeof words[0]) != 0);
        } else {
            different_si += memcmp(words[0], words[1], sizeof words[0]) != 0;
        }
    }
    assert(different_si != 0u);
    assert(state.bts.cfg.arfcn == home.arfcn && state.bts.cfg.cid == home.cid);
    assert(state.bts.epoch == epoch);

    const GsmBtsRxAssignment assignment = {
        .valid = 1, .locked = 1, .config_frozen = 1,
        .channel_type = 1, .tn = GSM_AGCH_FIXED_TN,
        .tsc = GSM_AGCH_FIXED_TSC, .bsic = home.bsic,
        .arfcn = home.arfcn, .config_epoch = epoch,
    };
    state.bts_locked = 1;
    cobba_rf_bts_rx_assignment_install(&owner, &assignment);
    assert(state.radio.rx_assignment.valid);
    const uint32_t generation = state.bts.assignment_generation;
    cobba_rf_receiver_tune(&owner, scan.arfcn);
    assert(state.radio.rx_assignment.valid && state.radio.rx_assignment.arfcn == home.arfcn);
    assert(state.bts.assignment_generation == generation && state.bts.epoch == epoch);

    uint8_t bits[GSM_RADIO_TX_P27_STREAM_BITS] = {0};
    uint16_t rach[GSM_RADIO_TX_P27_WORDS];
    const uint64_t air = (120u * GSM_QS_PER_FRAME + GSM_UL_OFFSET_QS) * 12u;
    cobba_rf_master_cycle(&owner, air, NULL);
    cobba_rf_rach_service(&owner);
    gsm_rach_encode(0x17u, scan.bsic, bits);
    gsm_radio_tx_p27_pack(bits, rach);
    assert(!cobba_rf_rach_p27_tx_at(&owner, rach, air - 600u, air, air));
    assert(state.bts.cfg.arfcn == home.arfcn && state.radio.rx_assignment.valid);
    cobba_rf_bts_rx_assignment_clear(&owner);
    gsm_rach_encode(0x17u, home.bsic, bits);
    gsm_radio_tx_p27_pack(bits, rach);
    assert(!cobba_rf_rach_p27_tx_at(&owner, rach, air - 600u, air, air));
    assert(state.bts.cfg.arfcn == home.arfcn && !state.bts.rach.air_pending);
    gsm_rach_encode(0x17u, scan.bsic, bits);
    gsm_radio_tx_p27_pack(bits, rach);
    assert(cobba_rf_rach_p27_tx_at(&owner, rach, air - 600u, air, air));
    assert(state.bts.epoch == epoch && state.bts.cfg.arfcn == home.arfcn);
    assert(state.bts.scan_cell.arfcn == scan.arfcn && state.bts.rach.air_pending);
    assert(!cobba_rf_install_scan_cell(&owner, &scan, -65));

    memset(state.bts.rach.air_bits, 0, sizeof state.bts.rach.air_bits);
    cobba_rf_master_cycle(&owner, air + 626u * 12u, NULL);
    cobba_rf_rach_service(&owner);
    assert(!state.bts.rach.air_pending && !state.bts.scan_rach_arfcn);
    assert(state.bts.epoch == epoch && state.bts.cfg.arfcn == home.arfcn);

    const uint64_t retry = air + GSM_QS_PER_FRAME * 12u;
    assert(cobba_rf_rach_p27_tx_at(&owner, rach, retry - 600u, retry, retry));
    const size_t snapshot_size = cobba_rf_snapshot_size();
    void *snapshot = malloc(snapshot_size);
    assert(snapshot);
    assert(cobba_rf_snapshot_save(&state, snapshot, snapshot_size) == (int)snapshot_size);
    assert(cobba_rf_snapshot_load(&state, snapshot, snapshot_size, false) == 0);
    free(snapshot);
    assert(state.bts.epoch == epoch && state.bts.scan_rach_arfcn == scan.arfcn);

    cobba_rf_master_cycle(&owner, retry + 626u * 12u, NULL);
    cobba_rf_rach_service(&owner);
    assert(state.bts.epoch == epoch + 1u && state.bts.cfg.arfcn == scan.arfcn);
    assert(state.bts.scan_cell.arfcn == home.arfcn && !state.bts.rach.air_pending);
    assert(state.bts.rach.decoded_bsic == scan.bsic && state.bts.rach.decoded_ra == 0x17u);
    assert(state.bts.rach.decoded_fn == 121u);
}

static void test_release_preserves_handset_config(void)
{
    static CobbaRfState state;

    /* Immediate release and deferred FACCH completion both retire only
     * the network allocation. */
    for (unsigned mode = 0; mode < 2u; ++mode) {
        CobbaRfBtsConfig cell = cfg();
        CobbaRfNativeChannelConfig tune = {0};
        CobbaRfNativeChannelState before = {0}, after = {0};
        GsmBtsRxAssignment assignment = {0};
        cobba_rf_state_init(&state);
        CobbaRfOwner owner = cobba_rf_owner_from_state(&state);
        cobba_rf_install_bts_config(&owner, &cell);
        state.bts_on = state.bts_locked = 1;
        tune.logical_channel = 0xC1u;
        tune.channel_type = 1u;
        tune.tn = 1u;
        tune.arfcn = 1u;
        assert(cobba_rf_native_channel_configure(&owner, &tune));
        assignment.valid = assignment.locked = assignment.config_frozen = 1u;
        assignment.channel_type = 1u;
        assignment.tn = 1u;
        assignment.tsc = assignment.bsic = 5u;
        assignment.arfcn = 1u;
        assignment.config_epoch = state.bts.epoch;
        cobba_rf_bts_rx_assignment_install(&owner, &assignment);
        assert(state.radio.rx_assignment.valid);
        cobba_rf_native_channel_state(&state.radio, &before);
        assert(before.valid);
        uint32_t generation = state.bts.assignment_generation;
        state.bts.disc.seq = 1u;
        state.bts.disc.cfg_epoch = state.bts.epoch;
        state.bts.disc.assignment_generation = generation;
        state.bts.disc.arfcn = 1u;
        state.bts.disc.bsic = state.bts.disc.tsc = 5u;
        state.bts.disc.tn = 1u;
        state.bts.disc.air_pending = 1u;
        state.bts.disc.block_slot_end_qs = 100u;
        if (mode == 1u) {
            state.bts.facch_dl.valid = state.bts.facch_dl.pub.pending = 1u;
            rf_disc_service(&state.bts, &state.radio, &state.observer,
                             state.bts_on, state.bts_locked, 99u, 100u, 1);
            assert(state.radio.rx_assignment.valid);
            state.bts.facch_dl.valid = state.bts.facch_dl.pub.pending = 0u;
            rf_disc_teardown_fire_deferred(&state.bts, &state.radio,
                                           &state.observer, state.bts_on,
                                           state.bts_locked, 0u);
        } else {
            rf_disc_service(&state.bts, &state.radio, &state.observer,
                             state.bts_on, state.bts_locked, 99u, 100u, 1);
        }
        assert(!state.radio.rx_assignment.valid);
        assert(state.bts.assignment_generation == generation + 1u);
        cobba_rf_native_channel_state(&state.radio, &after);
        assert(!memcmp(&before, &after, sizeof before));

        /* Only an actual handset configuration changes its retained view. */
        tune.logical_channel = 0x60u;
        tune.channel_type = tune.tn = 0u;
        assert(cobba_rf_native_channel_configure(&owner, &tune));
        cobba_rf_native_channel_state(&state.radio, &after);
        assert(!after.valid && after.logical_channel == 0x60u);
        assert(after.generation == before.generation + 1u);
    }
}

int main(void)
{
    CobbaRfBtsConfig c = cfg();
    CobbaRfBtsConfig c2;
    GsmBtsConfig snap;

    cobba_rf_state_init(&g_state);
    assert(gsm_bts_epoch(&g_state.bts) == 0u);
    assert(!gsm_bts_frozen(&g_state.bts));

    /* First install publishes epoch 1 with the normalized snapshot. */
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_state));
    cobba_rf_install_bts_config(&cobba_owner, &c);
    assert(gsm_bts_epoch(&g_state.bts) == 1u);
    assert(gsm_bts_frozen(&g_state.bts));
    assert(g_state.bts.cfg.lac == 1u);
    assert(g_state.bts.cfg.agch_assignment_valid == 1u);
    assert(gsm_bts_event_current(&g_state.bts, 1u));
    cobba_rf_bts_config_snapshot(&g_state.bts, &snap);
    assert(memcmp(&snap, &g_state.bts.cfg, sizeof snap) == 0);

    /* Frozen-identical reinstall bumps no counter. */
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_state));
    cobba_rf_install_bts_config(&cobba_owner2, &c);
    assert(gsm_bts_epoch(&g_state.bts) == 1u);

    /* Reconfigure advances the generation; the old epoch goes stale. */
    c2 = c;
    c2.lac = 2;
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_state));
    cobba_rf_reconfigure_bts(&cobba_owner3, &c2);
    assert(gsm_bts_epoch(&g_state.bts) == 2u);
    assert(g_state.bts.cfg.lac == 2u);
    assert(gsm_bts_event_current(&g_state.bts, 2u));
    assert(!gsm_bts_event_current(&g_state.bts, 1u));

    /* Frozen-differing install is rejected: generation and bytes stay. */
    c2.lac = 3;
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_state));
    cobba_rf_install_bts_config(&cobba_owner4, &c2);
    assert(gsm_bts_epoch(&g_state.bts) == 2u);
    assert(g_state.bts.cfg.lac == 2u);

    /* Lab-cell override (dual-band models whose scan plan skips ARFCN 1):
     * carrier and Immediate-Assignment channel move together, so the SDCCH
     * identity gate (assign == carrier) stays coherent.  The edge stamps
     * the blessed carrier in the config (machine_cobba_install reads
     * BTS_ARFCN); validation accepts the frozen tuple riding it. */
    {
        CobbaRfState st2;
        CobbaRfBtsConfig c11 = cfg();
        c11.arfcn = 11;
        c11.agch_assignment_valid = 1;
        c11.agch_tn = 1;
        c11.agch_subslot = 0;
        c11.agch_tsc = 5;
        c11.agch_arfcn = 11;
        c11.lab_carrier_override = 11;
        cobba_rf_state_init(&st2);
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(st2));
        cobba_rf_install_bts_config(&cobba_owner5, &c11);
        assert(gsm_bts_frozen(&st2.bts));
        assert(st2.bts.cfg.arfcn == 11u);
        assert(st2.bts.cfg.agch_arfcn == 11u);
    }

    /* DCS1800 lab carrier (single-band 1800 handsets): the widened parser
     * accepts the full 10-bit ARFCN space, and the install carries 600 on
     * both the cell and the assignment. */
    {
        assert(gsm_bts_parse_carrier_override("600") == 600);
        assert(gsm_bts_parse_carrier_override("11") == 11);
        assert(gsm_bts_parse_carrier_override(NULL) == -1);
        assert(gsm_bts_parse_carrier_override("") == -1);
        assert(gsm_bts_parse_carrier_override("0") == -1);
        assert(gsm_bts_parse_carrier_override("1024") == -1);
        CobbaRfState st3;
        CobbaRfBtsConfig c600 = cfg();
        c600.arfcn = 600;
        c600.agch_assignment_valid = 1;
        c600.agch_tn = 1;
        c600.agch_subslot = 0;
        c600.agch_tsc = 5;
        c600.agch_arfcn = 600;
        c600.lab_carrier_override = 600;
        cobba_rf_state_init(&st3);
        CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(st3));
        cobba_rf_install_bts_config(&cobba_owner6, &c600);
        assert(gsm_bts_frozen(&st3.bts));
        assert(st3.bts.cfg.arfcn == 600u);
        assert(st3.bts.cfg.agch_arfcn == 600u);
    }

    test_release_preserves_handset_config();
    test_scheduled_fcch_capture_phase(true);
    test_scheduled_fcch_capture_phase(false);
    test_same_epoch_broadcasts();
    test_two_carriers_share_the_air_clock();
    puts("bts_config_ownership: PASS");
    return 0;
}
