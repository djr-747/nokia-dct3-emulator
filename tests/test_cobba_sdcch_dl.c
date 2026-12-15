#include "mad2/cobba.h"
#include "dsp/c54x/dsp54_rf_synth.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_agch.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_gmsk.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <unistd.h>

/* Reference model for the serve path: air-anchored serial indexing, the
 * same convention as the proven UA path.  Asserts rc == 1 (all call sites
 * use in-window offsets). */
static int16_t sdcch_serial_ref(int16_t wave[336][2], uint64_t start_qs,
                                uint64_t air_qs)
{
    int16_t v = 0;
    assert(gsm_gmsk_serial_sample_at_qs(wave, 336u, start_qs, air_qs,
                                        &v) == 1);
    return v;
}

/* Test-owned RF fixture (refactor Phase 6 flip 3/3): replaces the
 * removed process-global g_rf. Initialized in main() exactly like the
 * legacy static initializer via cobba_rf_state_init(). */
static CobbaRfState g_test_rf_state;

static CobbaRfBtsConfig cfg(void)
{
    CobbaRfBtsConfig c;
    memset(&c, 0, sizeof c);
    c.plmn[0] = 0x13; c.plmn[1] = 0x00; c.plmn[2] = 0x62;
    c.lac = 1; c.cid = 1; c.arfcn = 1; c.bsic = 5;
    c.agch_assignment_valid = 1;
    c.agch_tn = 1; c.agch_subslot = 0; c.agch_tsc = 5;
    c.agch_arfcn = 1;
    return c;
}

static void activate_test_assignment(void)
{
    static const uint8_t ia[GSM_AGCH_L2_BYTES] = {
        0x2D, 0x06, 0x3F, 0x00, 0x41, 0xA0, 0x01, 0xA5,
        0x00, 0x00, 0x00, 0x00, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
    };
    GsmBtsAgch *agch = &g_test_rf_state.bts.agch;
    GsmBtsRxAssignment *pending = &agch->staged_assignment;

    memset(agch, 0, sizeof *agch);
    agch->source_seq = 1u;
    agch->seq = 1u;
    agch->cfg_epoch = g_test_rf_state.bts.epoch;
    agch->block_fn = 1u;
    agch->bsic = 5u;
    memcpy(agch->l2, ia, sizeof ia);
    pending->valid = pending->locked = pending->config_frozen = 1u;
    pending->channel_type = 8u;
    pending->tn = 1u;
    pending->subslot = 0u;
    pending->tsc = 5u;
    pending->arfcn = 1u;
    pending->bsic = 5u;
    pending->config_epoch = g_test_rf_state.bts.epoch;
    pending->source_seq = agch->source_seq;
    pending->transaction_seq = agch->seq;
    pending->block_fn = agch->block_fn;
    pending->delivery_fn = agch->block_fn + 3u;
    agch->staged_valid = 1u;
    assert(rf_agch_activate_pending_assignment(&g_test_rf_state.bts,
            &g_test_rf_state.radio, &g_test_rf_state.handset,
            &g_test_rf_state.observer) == 1);
}

static CobbaRfSdcchDlRequest request(uint32_t seq, uint32_t fn)
{
    CobbaRfSdcchDlRequest r;
    memset(&r, 0, sizeof r);
    for (unsigned i = 0; i < 23; ++i) r.l2[i] = (uint8_t)(i * 17u + 3u);
    r.meta.source_seq = seq;
    r.meta.cfg_epoch = 1;
    r.meta.arfcn = 1; r.meta.bsic = 5;
    r.meta.tn = 1; r.meta.subslot = 0; r.meta.tsc = 5;
    r.assignment_generation = 1;
    r.native_config_epoch = 0;
    r.source = 1; r.provenance = 1; r.externally_validated = 1;
    r.block_fn = fn;
    return r;
}

#include "test_cobba_sms_withdraw.h"

static void test_authentication_after_contention_resolution(void)
{
    CobbaRfBtsConfig cell = cfg();
    GsmBtsState *bts = &g_test_rf_state.bts;
    GsmBtsRxAssignment a;

    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&owner, &cell);
    cobba_rf_align_sch(&owner);
    activate_test_assignment();
    assert(cobba_rf_bts_rx_assignment_state(&owner, &a));
    *owner.bts_locked = 0;
    bts->registration_auth.enabled = 1;
    bts->ua = (GsmBtsUa){
        .pending = 1, .source_seq = 42, .block_fn = 51,
        .assignment_generation = a.generation, .cfg_epoch = a.config_epoch,
    };

    CobbaRfSdcchDlRequest r = request(42, 102);
    r.assignment_generation = a.generation;
    r.meta.cfg_epoch = a.config_epoch;
    assert(!cobba_rf_bts_queue_sdcch_dl(&owner, &r));

    r.source = GSM_BTS_SDCCH_DL_SOURCE_REGISTRATION;
    r.provenance = 0x12;
    r.meta.source_seq = 43;
    assert(!cobba_rf_bts_queue_sdcch_dl(&owner, &r));
    r.meta.source_seq = 42;
    r.block_fn = 51;
    assert(!cobba_rf_bts_queue_sdcch_dl(&owner, &r));
    r.block_fn = 102;
    assert(cobba_rf_bts_queue_sdcch_dl(&owner, &r));

    int16_t sample;
    const uint64_t start = bts->sdcch_dl.pub.block_start_qs;
    bts->registration_auth.generation = a.generation;
    bts->registration_auth.phase = GSM_BTS_AUTH_WAIT_SRES;
    bts->ua.pending = 0;
    bts->ua.delivered = bts->ua.history_valid = 1;
    cobba_rf_master_cycle(&owner, (start - *owner.bts_phase_qs) * 12, NULL);
    assert(cobba_rf_sdcch_dl_sample(&owner, start, 102, 625, 1, &sample));
}

static void test_a5_sdcch_air_bits(void)
{
    const uint8_t kc[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    CobbaRfBtsConfig cell = cfg();
    GsmBtsState *bts = &g_test_rf_state.bts;
    GsmBtsRxAssignment a;
    GsmBtsSdcchDl ledger;
    uint8_t coded[4][114];

    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&owner, &cell);
    cobba_rf_align_sch(&owner);
    activate_test_assignment();
    assert(cobba_rf_bts_rx_assignment_state(&owner, &a));
    assert(gsm_bts_cipher_arm(bts, a.generation, 40, kc));
    assert(gsm_bts_cipher_enable_downlink(bts, a.generation, 51));

    CobbaRfSdcchDlRequest r = request(42u, 51u);
    r.meta.cfg_epoch = a.config_epoch;
    r.assignment_generation = a.generation;
    assert(cobba_rf_bts_queue_sdcch_dl(&owner, &r));
    cobba_rf_sdcch_dl_ledger(&owner, &ledger);
    assert(ledger.pending && ledger.block_fn == 51u);
    assert(memcmp(r.l2, ledger.l2, sizeof r.l2) == 0);
    gsm_bcch_encode(r.l2, coded);
    for (unsigned b = 0; b < 4; ++b) {
        uint8_t clear[148], received[148];
        gsm_normal_burst(coded[b], a.tsc, clear);
        memcpy(received, ledger.burst_bits[b], sizeof received);
        assert(memcmp(received, clear, sizeof clear) != 0);
        gsm_a5_1_normal_burst(received, kc, 51u + b, GSM_A5_DOWNLINK);
        assert(memcmp(received, clear, sizeof clear) == 0);
    }
}

static void test_service_cipher_command_cutover(void)
{
    const uint8_t kc[8] = {1, 3, 5, 7, 2, 4, 6, 8};
    GsmBtsState *bts = &g_test_rf_state.bts;
    CobbaRfBtsConfig cell = cfg();
    GsmBtsRxAssignment a;
    uint8_t coded[4][114];

    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&owner, &cell);
    cobba_rf_align_sch(&owner);
    activate_test_assignment();
    assert(cobba_rf_bts_rx_assignment_state(&owner, &a));

    CobbaRfSdcchDlRequest r = request(42u, 51u);
    r.meta.cfg_epoch = a.config_epoch;
    r.assignment_generation = a.generation;
    memset(r.l2, 0x2b, sizeof r.l2);
    memcpy(r.l2, (const uint8_t[]){0x03, 0x20, 0x0d, 0x06, 0x35, 0x00}, 6);
    bts->registration_auth.enabled = 1;
    assert(!cobba_rf_bts_queue_sdcch_dl(&owner, &r));

    r.l2[5] = 1;
    assert(!cobba_rf_bts_queue_sdcch_dl(&owner, &r));
    assert(!bts->sdcch_dl.pub.pending && !bts->cipher.generation);

    bts->registration_auth.phase = GSM_BTS_AUTH_ACTIVE;
    memcpy(bts->registration_auth.kc, kc, sizeof kc);
    assert(cobba_rf_bts_queue_sdcch_dl(&owner, &r));
    gsm_bcch_encode(r.l2, coded);
    for (unsigned b = 0; b < 4; ++b) {
        uint8_t clear[148];
        gsm_normal_burst(coded[b], a.tsc, clear);
        assert(memcmp(clear, bts->sdcch_dl.pub.burst_bits[b], sizeof clear) == 0);
    }
    assert(!gsm_bts_cipher_key(bts, a.generation, 54u, 1));
    const uint8_t *uplink = gsm_bts_cipher_key(bts, a.generation, 55u, 1);
    assert(uplink && memcmp(uplink, kc, sizeof kc) == 0);
    assert(!gsm_bts_cipher_key(bts, a.generation, 55u, 0));
}

/* LU accept followed by TMSI Reallocation Command on the DL path: the
 * command built by gsm_ua rides the generic SDCCH DL slot from queue to
 * physical delivery carrying the accept cell's LAI. */
static void test_tmsi_realloc_dl_carriage(void)
{
    static const uint8_t plmn[3] = { 0x13, 0x00, 0x62 };
    GsmBtsRxAssignment a;
    CobbaRfSdcchDlRequest r;
    GsmBtsSdcchDl l;
    CobbaRfBtsConfig c;

    cobba_rf_state_init(&g_test_rf_state);
    c = cfg();
    CobbaRfOwner init_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&init_owner, &c);
    CobbaRfOwner align_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_align_sch(&align_owner);
    activate_test_assignment();
    CobbaRfOwner assignment_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_rx_assignment_state(&assignment_owner, &a) == 1);

    r = request(41u, 51u);
    r.meta.cfg_epoch = a.config_epoch;
    r.assignment_generation = a.generation;
    r.native_config_epoch = a.native_config_epoch;
    assert(gsm_ua_build_tmsi_realloc_cmd(plmn, 1u, 0x12345678u, r.l2) == 1);
    assert(gsm_ua_tmsi_realloc_cmd_valid(r.l2) == 1);
    CobbaRfOwner queue_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_queue_sdcch_dl(&queue_owner, &r) == 1);

    CobbaRfOwner emit_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_master_cycle(&emit_owner, (uint64_t)51 * 5000u * 12u + 625u * 12u,
                          &g_test_rf_state.rf_master_service_count);
    CobbaRfOwner emit_ledger_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_sdcch_dl_ledger(&emit_ledger_owner, &l);
    assert(l.emitted == 1 && l.block_fn == 51u);

    CobbaRfOwner deliver_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_master_cycle(&deliver_owner,
        (uint64_t)(51u * 5000u + 3u * 5000u + 625u + RF_GMSK_WAVE_QS) * 12u,
        &g_test_rf_state.rf_master_service_count);
    CobbaRfOwner deliver_ledger_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_sdcch_dl_ledger(&deliver_ledger_owner, &l);
    assert(l.delivered == 1 && l.history_valid == 1);
    assert(l.l2[3] == 0x05u && l.l2[4] == 0x1Au);
    assert(!memcmp(l.l2 + 5u, plmn, sizeof plmn));
    assert(l.l2[8] == 0x00u && l.l2[9] == 0x01u);
}

static void test_plussa_sdcch_wave_origin(void)
{
    CobbaRfBtsConfig c;
    GsmBtsRxAssignment a;
    CobbaRfSdcchDlRequest r;
    GsmBtsSdcchDl ledger;
    uint8_t coded[4][114];
    uint8_t bits[148];
    int16_t wave[336][2];
    int16_t sample = INT16_MIN;
    static const unsigned offsets[] = { 0u, 55u, 56u, 57u, 671u };
    uint64_t start_qs;

    cobba_rf_state_init(&g_test_rf_state);
    c = cfg();
    CobbaRfOwner init_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&init_owner, &c);
    CobbaRfOwner align_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_align_sch(&align_owner);
    activate_test_assignment();
    /* legacy_rf_rx_window is the PlusSA physical topology selector. */
    g_test_rf_state.radio.legacy_rf_rx_window = 1u;
    CobbaRfOwner assignment_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_rx_assignment_state(&assignment_owner, &a) == 1);

    r = request(31u, 51u);
    r.meta.cfg_epoch = a.config_epoch;
    r.assignment_generation = a.generation;
    r.native_config_epoch = a.native_config_epoch;
    CobbaRfOwner queue_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_queue_sdcch_dl(&queue_owner, &r) == 1);
    CobbaRfOwner ledger_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_sdcch_dl_ledger(&ledger_owner, &ledger);
    start_qs = ledger.block_start_qs;
    assert(ledger.block_end_qs == start_qs + 3u * 5000u + 728u);

    gsm_bcch_encode(r.l2, coded);
    gsm_normal_burst(coded[0], r.meta.tsc, bits);
    rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
                               &g_test_rf_state.handset, bits, start_qs,
                               wave);
    for (unsigned i = 0u; i < sizeof offsets / sizeof offsets[0]; ++i) {
        unsigned offset = offsets[i];
        CobbaRfOwner master_owner =
            cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_master_cycle(&master_owner,
                              (start_qs + offset) * 12u, NULL);
        CobbaRfOwner sample_owner =
            cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_sdcch_dl_sample(
                   &sample_owner, start_qs + offset, 51u, 625u + offset,
                   1u, &sample) == 1);
        if (offset < 56u)
            assert(sample == 0);
        else
            /* Phone-true anchor for the PLUSSA/ROM4 path: burst symbol 0
             * airs at start_qs + origin (56 QS guard), served with the
             * historical direct pair packing the ROM4 demod syncs to. */
            assert(sample == wave[(offset - 56u) >> 1u][(offset - 56u) & 1u]);
    }
    CobbaRfOwner end_master_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_master_cycle(&end_master_owner,
                          (start_qs + 728u) * 12u, NULL);
    CobbaRfOwner end_sample_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_sdcch_dl_sample(
               &end_sample_owner, start_qs + 728u, 51u, 625u + 728u,
               1u, &sample) == 0);
}

/* HAGAR (origin-zero) SDCCH wave at an ODD air origin: the queued wave must
 * be built on the real absolute lattice (like the proven UA path), not the
 * even-QS compat form.  block_fn 53 puts the TN1 slot start at
 * 53*5000+625 = 265625 (odd); served samples must equal the odd-lattice
 * build and must differ from the even-lattice build somewhere. */
static void test_hagar_sdcch_wave_odd_start(void)
{
    CobbaRfBtsConfig c;
    GsmBtsRxAssignment a;
    CobbaRfSdcchDlRequest r;
    GsmBtsSdcchDl ledger;
    uint8_t coded[4][114];
    uint8_t bits[148];
    int16_t expected[336][2];
    int16_t legacy_wave[336][2];
    int16_t sample = INT16_MIN;
    static const unsigned offsets[] = { 0u, 1u, 2u, 3u, 100u, 335u, 671u };
    uint64_t start_qs;

    cobba_rf_state_init(&g_test_rf_state);
    c = cfg();
    CobbaRfOwner init_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&init_owner, &c);
    CobbaRfOwner align_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_align_sch(&align_owner);
    activate_test_assignment();
    /* HAGAR physical topology selector: origin-zero window. */
    g_test_rf_state.radio.legacy_rf_rx_window = 0u;
    CobbaRfOwner assignment_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_rx_assignment_state(&assignment_owner, &a) == 1);

    /* block_fn 51: TN1 slot start 51*5000+625 = 255625, odd air origin. */
    r = request(33u, 51u);
    r.meta.cfg_epoch = a.config_epoch;
    r.assignment_generation = a.generation;
    r.native_config_epoch = a.native_config_epoch;
    CobbaRfOwner queue_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_queue_sdcch_dl(&queue_owner, &r) == 1);
    CobbaRfOwner ledger_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_sdcch_dl_ledger(&ledger_owner, &ledger);
    start_qs = ledger.block_start_qs;
    assert(start_qs & 1u);

    gsm_bcch_encode(r.l2, coded);
    gsm_normal_burst(coded[0], r.meta.tsc, bits);
    rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
                               &g_test_rf_state.handset, bits, start_qs,
                               expected);
    rf_gmsk_laurent_2sps(&g_test_rf_state.radio,
                         &g_test_rf_state.handset, bits, legacy_wave);
    assert(memcmp(expected, legacy_wave, sizeof expected) != 0);

    for (unsigned i = 0u; i < sizeof offsets / sizeof offsets[0]; ++i) {
        unsigned offset = offsets[i];
        CobbaRfOwner master_owner =
            cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_master_cycle(&master_owner,
                              (start_qs + offset) * 12u, NULL);
        CobbaRfOwner sample_owner =
            cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_sdcch_dl_sample(
                   &sample_owner, start_qs + offset, 51u, 625u + offset,
                   1u, &sample) == 1);
        assert(sample == sdcch_serial_ref(expected, start_qs,
                                         start_qs + offset));
    }
}

/* Dedicated-burst ADC level under DSP-programmed Hagar gain (3310 ROM6 MT
 * leg): with a locked dedicated assignment, a queued SDCCH block, and the
 * gain word the live leg parks at (0x0025), the full generate_sample path
 * must deliver burst words with enough energy for coherent demod. The ROM6
 * gain table maps the parked word to the applied q15; if that mapping
 * collapses a full-scale serving burst into the noise (live-leg starve:
 * peak ~300, no D2M ALERTING; unity-served parity peak ~2268 decodes to
 * SETUP->ALERTING), this test fails. Threshold 1000 sits between the
 * starved peak and the proven-decode peak. */
static void test_dedicated_burst_adc_level_programmed_gain(void)
{
    CobbaRfBtsConfig c;
    GsmBtsRxAssignment a;
    CobbaRfSdcchDlRequest r;
    CobbaRfOwner owner;
    uint64_t target;
    uint8_t gain_index = 0u;
    uint32_t gain_q15 = 0u;
    unsigned peak = 0u;

    cobba_rf_state_init(&g_test_rf_state);
    c = cfg();
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&owner, &c);
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_align_sch(&owner);
    activate_test_assignment();
    g_test_rf_state.radio.legacy_rf_rx_window = 1u;
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_rx_assignment_state(&owner, &a) == 1);

    r = request(41u, 51u);
    r.meta.cfg_epoch = a.config_epoch;
    r.assignment_generation = a.generation;
    r.native_config_epoch = a.native_config_epoch;
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_queue_sdcch_dl(&owner, &r) == 1);

    /* Stage the live-leg parked gain state: DSP holds Hagar word 0x0025
     * with AGC settled. The applied q15 comes from the ROM6 gain table
     * under test, not from a hardcoded constant. */
    assert(dsp54_rf_synth_rom6_gain(0x0025u, &gain_index, &gain_q15) == 1);
    assert(gain_index == 1u);
    g_test_rf_state.handset.rx_gain_q15 = gain_q15;
    g_test_rf_state.handset.rx_gain_valid = 1u;
    g_test_rf_state.radio.acquisition.agc_settled = 1u;
    g_test_rf_state.bts_on = 1;

    /* Advance the radio clock into burst 0 of the block, seed the emit
     * cursor at the same air position, then serve one full burst through
     * the production sample path (gain latch included). */
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_master_cycle(&owner, ((uint64_t)51u * 5000u + 625u) * 12u,
                          NULL);
    target = (uint64_t)51u * 5000u + 625u;
    g_test_rf_state.bts_emit_qs = target - g_test_rf_state.bts_phase_qs;
    for (unsigned i = 0u; i < 156u; ++i) {
        uint16_t word = rf_generate_sample(&g_test_rf_state.bts,
            &g_test_rf_state.radio, &g_test_rf_state.handset,
            &g_test_rf_state.observer, &g_test_rf_state.bts_on,
            &g_test_rf_state.bts_phase_qs, &g_test_rf_state.ctsi_oracle,
            &g_test_rf_state.ctsi_bcch_sch, &g_test_rf_state.log_on,
            &g_test_rf_state.lcg, &g_test_rf_state.bts_locked,
            &g_test_rf_state.bts_emit_qs,
            &g_test_rf_state.ctsi_sync_pending,
            g_test_rf_state.ctsi_release_resync,
            g_test_rf_state.bts_lock_fn, g_test_rf_state.bts_lock_read,
            &g_test_rf_state.rf_master_service_dirty,
            &g_test_rf_state.rf_master_service_qs,
            &g_test_rf_state.rf_master_service_valid,
            &g_test_rf_state.transport_seq,
            &g_test_rf_state.transport_last_seq, &g_test_rf_state.lastch,
            &g_test_rf_state.phase, &g_test_rf_state.parity,
            &g_test_rf_state.nlog, 1u, NULL, NULL);
        int v = (int16_t)word;
        if (v < 0)
            v = -v;
        if ((unsigned)v > peak)
            peak = (unsigned)v;
    }
    assert(peak >= 1000u);
}

/* Ciphering + TMSI follow-ups on the generic admission (GSM 04.08 order:
 * accept, ciphering, TMSI): both links carry the same LU source_seq, the
 * second on the block exactly one period after the delivered first, and
 * both must air in order.  A same-seq replay that is NOT the strict next
 * block must still read as a duplicate. */
static void test_ciphering_tmsi_followup_chain(void)
{
    static const uint8_t plmn[3] = { 0x13, 0x00, 0x62 };
    GsmBtsRxAssignment a;
    CobbaRfSdcchDlRequest r;
    GsmBtsSdcchDl l;
    GsmBtsTrafficAssignment traffic;
    CobbaRfBtsConfig c;
    uint8_t ciph_l2[GSM_UA_L2_BYTES];
    uint8_t tmsi_l2[GSM_UA_L2_BYTES];
    uint8_t replay_l2[GSM_UA_L2_BYTES];

    cobba_rf_state_init(&g_test_rf_state);
    c = cfg();
    CobbaRfOwner init_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&init_owner, &c);
    CobbaRfOwner align_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_align_sch(&align_owner);
    activate_test_assignment();
    CobbaRfOwner assignment_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_rx_assignment_state(&assignment_owner, &a) == 1);

    assert(gsm_ua_build_ciphering_mode_cmd(ciph_l2) == 1);
    assert(gsm_ua_ciphering_mode_cmd_valid(ciph_l2) == 1);
    assert(gsm_ua_build_tmsi_realloc_cmd(plmn, 1u, 0x12345678u,
                                         tmsi_l2) == 1);
    assert(gsm_ua_tmsi_realloc_cmd_valid(tmsi_l2) == 1);

    /* First link: ciphering on the block after the LU accept (51 -> 102). */
    r = request(77u, 102u);
    r.meta.cfg_epoch = a.config_epoch;
    r.assignment_generation = a.generation;
    r.native_config_epoch = 0;
    r.source = 0x4Du;
    r.provenance = 0x55u;
    memcpy(r.l2, ciph_l2, sizeof r.l2);
    CobbaRfOwner ciph_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_queue_sdcch_dl(&ciph_owner, &r) == 1);

    CobbaRfOwner ciph_emit_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_master_cycle(&ciph_emit_owner,
        (uint64_t)102 * 5000u * 12u + 625u * 12u,
        &g_test_rf_state.rf_master_service_count);
    CobbaRfOwner ciph_deliver_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_master_cycle(&ciph_deliver_owner,
        (uint64_t)(102u * 5000u + 3u * 5000u + 625u + RF_GMSK_WAVE_QS) * 12u,
        &g_test_rf_state.rf_master_service_count);
    CobbaRfOwner ciph_ledger_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_sdcch_dl_ledger(&ciph_ledger_owner, &l);
    assert(l.delivered == 1 && l.history_valid == 1);
    assert(l.block_fn == 102u && l.source_seq == 77u);
    assert(l.l2[3] == 0x05u && l.l2[4] == 0x35u);

    /* Second link: same LU source_seq, exactly one period later.  The
     * strict follow-up chain must admit, not read as a replay. */
    r = request(77u, 153u);
    r.meta.cfg_epoch = a.config_epoch;
    r.assignment_generation = a.generation;
    r.native_config_epoch = 0;
    r.source = 0x4Cu;
    r.provenance = 0x54u;
    memcpy(r.l2, tmsi_l2, sizeof r.l2);
    CobbaRfOwner tmsi_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_queue_sdcch_dl(&tmsi_owner, &r) == 1);

    /* Same-transaction replay off the chain (same seq, non-next block)
     * still fails closed as a duplicate. */
    memcpy(replay_l2, tmsi_l2, sizeof replay_l2);
    r = request(77u, 204u);
    r.meta.cfg_epoch = a.config_epoch;
    r.assignment_generation = a.generation;
    r.native_config_epoch = 0;
    r.source = 0x4Cu;
    r.provenance = 0x54u;
    memcpy(r.l2, replay_l2, sizeof r.l2);
    CobbaRfOwner replay_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_queue_sdcch_dl(&replay_owner, &r) == 0);
    CobbaRfOwner replay_ledger_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_sdcch_dl_ledger(&replay_ledger_owner, &l);
    assert(l.duplicate >= 1u && l.pending == 1u && l.block_fn == 153u);

    CobbaRfOwner tmsi_emit_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_master_cycle(&tmsi_emit_owner,
        (uint64_t)153 * 5000u * 12u + 625u * 12u,
        &g_test_rf_state.rf_master_service_count);
    CobbaRfOwner tmsi_deliver_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_master_cycle(&tmsi_deliver_owner,
        (uint64_t)(153u * 5000u + 3u * 5000u + 625u + RF_GMSK_WAVE_QS) * 12u,
        &g_test_rf_state.rf_master_service_count);
    CobbaRfOwner tmsi_ledger_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_sdcch_dl_ledger(&tmsi_ledger_owner, &l);
    assert(l.delivered == 2 && l.history_valid == 1);
    assert(l.block_fn == 153u && l.source_seq == 77u);
    assert(l.l2[3] == 0x05u && l.l2[4] == 0x1Au);
    assert(!memcmp(l.l2 + 5u, plmn, sizeof plmn));
    /* UI-framed follow-ups never open a traffic target. */
    CobbaRfOwner traffic_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_traffic_assignment_ledger(&traffic_owner, &traffic);
    assert(traffic.pending == 0 && traffic.queued == 0);
}

/* A silent kill must leave a line on stderr: the backwards-QS guard and
 * an invalidate that discards an undelivered block both report, while the
 * ledger counters record the same kill. */
static void test_sdcch_dl_kill_trace(void)
{
    GsmBtsRxAssignment a;
    CobbaRfSdcchDlRequest r;
    GsmBtsSdcchDl l;
    CobbaRfBtsConfig c;
    int pipefd[2];
    int saved_stderr;
    char buf[512];
    ssize_t n;

    cobba_rf_state_init(&g_test_rf_state);
    c = cfg();
    CobbaRfOwner init_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&init_owner, &c);
    CobbaRfOwner align_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_align_sch(&align_owner);
    activate_test_assignment();
    CobbaRfOwner assignment_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_rx_assignment_state(&assignment_owner, &a) == 1);

    /* Advance the BTS air clock so the kill cursor below is real. */
    CobbaRfOwner advance_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_master_cycle(&advance_owner, 120u,
        &g_test_rf_state.rf_master_service_count);

    r = request(78u, 51u);
    r.meta.cfg_epoch = a.config_epoch;
    r.assignment_generation = a.generation;
    r.native_config_epoch = a.native_config_epoch;
    CobbaRfOwner queue_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_queue_sdcch_dl(&queue_owner, &r) == 1);
    /* Arm the have_qs lifecycle: admission alone leaves it unset (service
     * early-returns while the slot is empty), so ledger once first. */
    CobbaRfOwner arm_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_sdcch_dl_ledger(&arm_owner, &l);
    assert(l.pending == 1u);
    assert(g_test_rf_state.bts.sdcch_dl.last_qs > 0u);

    assert(pipe(pipefd) == 0);
    saved_stderr = dup(STDERR_FILENO);
    assert(saved_stderr >= 0);
    assert(dup2(pipefd[1], STDERR_FILENO) == STDERR_FILENO);

    /* Backwards service cursor kills the pending block. */
    rf_sdcch_dl_service(&g_test_rf_state.bts, 0u);
    /* Re-queue, then invalidate the still-undelivered block. */
    r = request(79u, 51u);
    r.meta.cfg_epoch = a.config_epoch;
    r.assignment_generation = a.generation;
    r.native_config_epoch = a.native_config_epoch;
    CobbaRfOwner requeue_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_queue_sdcch_dl(&requeue_owner, &r) == 1);
    rf_sdcch_dl_invalidate(&g_test_rf_state.bts);

    fflush(stderr);
    assert(dup2(saved_stderr, STDERR_FILENO) == STDERR_FILENO);
    close(saved_stderr);
    close(pipefd[1]);
    n = read(pipefd[0], buf, sizeof buf - 1u);
    close(pipefd[0]);
    assert(n > 0);
    buf[n] = 0;
    assert(strstr(buf, "BACKWARDS-KILL") != NULL);
    assert(strstr(buf, "INVALIDATE-KILL") != NULL);

    CobbaRfOwner kill_ledger_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_sdcch_dl_ledger(&kill_ledger_owner, &l);
    assert(l.missed >= 1u && l.rejected >= 1u && l.invalidated == 1u);
}

/* Captured 5110i LU regression: the exact MM Location Updating Request
 * air bytes from the cosim stall (MDI op=1B, classmark 0x23) must enqueue
 * an LU-accept (pending=1, fresh seq=1) once such a SABM UL reaches
 * rf_lu_accept_enqueue.  The cosim stall is upstream (DSP TX starvation:
 * no SDCCH UL ever decodes, so no guard fires); this pins the BTS side
 * healthy for those bytes. */
static void test_lu_accept_enqueue_captured_5110i(void)
{
    static const uint8_t lu_l2[GSM_UA_L2_BYTES] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x05, 0xF5,
        0x10, 0xFF, 0xFE, 0x23, 0x08, 0x59, 0x50, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };
    GsmBtsRxAssignment a;
    GsmUlBlock decoded;
    GsmBtsLuAccept lu;
    CobbaRfBtsConfig c;
    int queued;

    assert(gsm_ua_lu_request_valid(lu_l2) == 1);
    cobba_rf_state_init(&g_test_rf_state);
    c = cfg();
    CobbaRfOwner init_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&init_owner, &c);
    CobbaRfOwner align_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_align_sch(&align_owner);
    activate_test_assignment();
    CobbaRfOwner assignment_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_bts_rx_assignment_state(&assignment_owner, &a) == 1);
    /* BTS air just past the UL block: the accept schedules one SDCCH/8
     * period after the delivered UA. */
    CobbaRfOwner air_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_master_cycle(&air_owner, (uint64_t)1905u * 5000u * 12u,
        &g_test_rf_state.rf_master_service_count);

    memset(&decoded, 0, sizeof decoded);
    memcpy(decoded.l2, lu_l2, sizeof lu_l2);
    decoded.lapdm.kind = GSM_UL_LAPDM_SABM;
    decoded.lapdm.sapi = 0u;
    decoded.meta.block_fn = 1904u;
    decoded.meta.source_seq = 44u;
    decoded.meta.cfg_epoch = a.generation;
    decoded.meta.arfcn = a.arfcn;
    decoded.meta.bsic = a.bsic;
    decoded.meta.tn = a.tn;
    decoded.meta.subslot = a.subslot;
    decoded.meta.tsc = a.tsc;
    g_test_rf_state.bts.ua.history_valid = 1u;
    g_test_rf_state.bts.ua.block_fn = 1938u;

    queued = rf_lu_accept_enqueue(&g_test_rf_state.bts,
        &g_test_rf_state.radio, &g_test_rf_state.handset,
        &g_test_rf_state.observer, 1,
        g_test_rf_state.bts_phase_qs, &decoded);
    assert(queued == 1);
    CobbaRfOwner lu_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_lu_accept_ledger(&lu_owner, &lu);
    assert(lu.pending == 1u && lu.seq == 1u);
    assert(lu.request_count == 1u && lu.rejected_count == 0u &&
           lu.missed_count == 0u && lu.duplicate_count == 0u);
    assert(lu.uplink_block_fn == 1904u && lu.ua_block_fn == 1938u &&
           lu.block_fn == 1989u);
    assert(lu.l2[0] == 0x03u && lu.l2[1] == 0x00u &&
           lu.l2[2] == 0x1Du && lu.l2[3] == 0x05u &&
           lu.l2[4] == 0x02u);
}

int main(void)
{
    setenv("DSP54_COSIM", "1", 1);
    test_a5_sdcch_air_bits();
    test_service_cipher_command_cutover();
    test_authentication_after_contention_resolution();
    cobba_rf_state_init(&g_test_rf_state);
    GsmBtsRxAssignment a;
    CobbaRfSdcchDlRequest r, next, overlap;
    GsmBtsSdcchDl l;
    GsmBtsTrafficAssignment traffic;
    CobbaRfNativeChannelState native;
    CobbaRfBtsConfig c;
    uint8_t saved[23], next_saved[23], bits[4][114], burst[148], peeked[148];
    unsigned service_count;

    c = cfg();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner, &c);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner2);
    activate_test_assignment();
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner3, &a) == 1);
    assert(a.valid && a.locked && a.config_frozen &&
           a.native_config_epoch == 0u &&
           a.config_epoch == g_test_rf_state.bts.epoch);

    /* Exercise distinct cycles in one quarter-symbol.  The test-only counter
     * is compiled only for this target, so production builds pay no counter
     * or accessor cost. */
    service_count = cobba_rf_test_master_service_count(g_test_rf_state.rf_master_service_count);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner4, 120u, &g_test_rf_state.rf_master_service_count);
    assert(cobba_rf_test_master_service_count(g_test_rf_state.rf_master_service_count) == service_count + 1u);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner5, 121u, &g_test_rf_state.rf_master_service_count); /* same qs (10), service must be suppressed */
    assert(cobba_rf_test_master_service_count(g_test_rf_state.rf_master_service_count) == service_count + 1u);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner6, 132u, &g_test_rf_state.rf_master_service_count); /* next qs (11), exactly one service */
    assert(cobba_rf_test_master_service_count(g_test_rf_state.rf_master_service_count) == service_count + 2u);

    r = request(7, 51);
    r.meta.cfg_epoch = a.config_epoch;
    r.assignment_generation = a.generation;
    r.native_config_epoch = a.native_config_epoch;
    memcpy(saved, r.l2, 23);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_sdcch_dl(&cobba_owner7, &r) == 1);
    /* Queueing marks the timeline dirty even though this request's immutable
     * start is in the future.  A same-qs callback must perform that one
     * producer-aware service pass; the following repeat is suppressed. */
    service_count = cobba_rf_test_master_service_count(g_test_rf_state.rf_master_service_count);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner8, 133u, &g_test_rf_state.rf_master_service_count); /* still qs 11 */
    assert(cobba_rf_test_master_service_count(g_test_rf_state.rf_master_service_count) == service_count + 1u);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner9, 134u, &g_test_rf_state.rf_master_service_count); /* still qs 11 */
    assert(cobba_rf_test_master_service_count(g_test_rf_state.rf_master_service_count) == service_count + 1u);
    memset(r.l2, 0, 23);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_sdcch_dl_ledger(&cobba_owner10, &l);
    assert(l.pending && l.source_seq == 7 && memcmp(l.l2, saved, 23) == 0);
    assert(l.block_start_qs == (uint64_t)51u * 5000u + 625u);
    assert(l.block_end_qs == l.block_start_qs +
           3u * 5000u + RF_GMSK_WAVE_QS);
    gsm_bcch_encode(saved, bits);
    gsm_normal_burst(bits[0], 5, burst);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_sdcch_dl_peek_burst(&cobba_owner11, 0, burst) == 1);
    assert(memcmp(l.burst_bits[0], burst, 148) == 0);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_sdcch_dl(&cobba_owner12, &r) == 0);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_sdcch_dl_ledger(&cobba_owner13, &l);
    assert(l.duplicate || l.rejected);

    CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner14, (uint64_t)51 * 5000u * 12u + 625u * 12u, &g_test_rf_state.rf_master_service_count);
    CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_sdcch_dl_ledger(&cobba_owner15, &l);
    assert(l.emitted == 1 && l.activated == 1);
    CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner16,
        (uint64_t)(51u * 5000u + 3u * 5000u + 625u + RF_GMSK_WAVE_QS) * 12u,
        &g_test_rf_state.rf_master_service_count);
    CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_sdcch_dl_ledger(&cobba_owner17, &l);
    assert(l.delivered == 1 && l.history_valid == 1);

    /* A delivered block releases the single physical endpoint slot.  The
     * next block remains immutable and carries its own tuple/payload; a
     * pending overlap still fails closed. */
    next = request(8, 102);
    next.meta.cfg_epoch = a.config_epoch;
    next.assignment_generation = a.generation;
    next.native_config_epoch = a.native_config_epoch;
    next.l2[0] ^= 0x80u;
    memcpy(next_saved, next.l2, sizeof next_saved);
    CobbaRfOwner cobba_owner18 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_sdcch_dl(&cobba_owner18, &next) == 1);
    memset(next.l2, 0, sizeof next.l2);
    CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_sdcch_dl_ledger(&cobba_owner19, &l);
    assert(l.pending == 1 && l.air_pending == 0);
    assert(l.source_seq == 8 && l.block_fn == 102);
    assert(l.cfg_epoch == a.config_epoch &&
           l.assignment_generation == a.generation &&
           l.native_config_epoch == a.native_config_epoch);
    assert(l.history_valid == 1 && l.emitted == 1 && l.activated == 1 &&
           l.delivered == 1);
    assert(memcmp(l.l2, next_saved, sizeof next_saved) == 0);
    CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_sdcch_dl_peek_burst(&cobba_owner20, 0, peeked) == 1);
    gsm_bcch_encode(next_saved, bits);
    gsm_normal_burst(bits[0], 5, burst);
    assert(memcmp(peeked, burst, 148) == 0);
    assert(memcmp(l.burst_bits[0], burst, 148) == 0);

    overlap = request(9, 153);
    overlap.meta.cfg_epoch = a.config_epoch;
    overlap.assignment_generation = a.generation;
    overlap.native_config_epoch = a.native_config_epoch;
    CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_sdcch_dl(&cobba_owner21, &overlap) == 0);
    CobbaRfOwner cobba_owner22 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_sdcch_dl_ledger(&cobba_owner22, &l);
    assert(l.pending == 1 && l.air_pending == 0 && l.overflow == 1);

    CobbaRfOwner cobba_owner23 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner23, (uint64_t)102 * 5000u * 12u + 625u * 12u, &g_test_rf_state.rf_master_service_count);
    CobbaRfOwner cobba_owner24 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner24,
        (uint64_t)(102u * 5000u + 3u * 5000u + 625u + RF_GMSK_WAVE_QS) * 12u,
        &g_test_rf_state.rf_master_service_count);
    CobbaRfOwner cobba_owner25 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_sdcch_dl_ledger(&cobba_owner25, &l);
    assert(l.pending == 0 && l.air_pending == 0 && l.delivered == 2 &&
           l.history_valid == 1 && l.source_seq == 8 && l.block_fn == 102);

    /* The exact Assignment Command becomes a BTS-owned traffic target at
     * generic SDCCH admission.  Delivery records the network-side target;
     * this test has no handset hardware-port retune, so the active receiver
     * remains on its delivered SDCCH assignment. */
    r = request(10, 153);
    r.meta.cfg_epoch = a.config_epoch;
    r.assignment_generation = a.generation;
    r.native_config_epoch = a.native_config_epoch;
    memset(r.l2, 0x2B, sizeof r.l2);
    r.l2[0] = 0x03; r.l2[1] = 0x42; r.l2[2] = 0x21;
    r.l2[3] = 0x06; r.l2[4] = 0x2E;
    r.l2[5] = 0x09;               /* TCH/F + ACCHs, TN1 */
    r.l2[6] = 0xA0; r.l2[7] = 0x01; /* TSC5, ARFCN1 */
    r.l2[8] = 0x00; r.l2[9] = 0x63; r.l2[10] = 0x01;
    CobbaRfOwner cobba_owner26 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_sdcch_dl(&cobba_owner26, &r) == 1);
    CobbaRfOwner cobba_owner27 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_traffic_assignment_ledger(&cobba_owner27, &traffic);
    assert(traffic.pending == 1 && traffic.physically_delivered == 0);
    assert(traffic.queued == 1 && traffic.source_seq == 10 &&
           traffic.block_fn == 153);
    assert(traffic.channel_type == 1 && traffic.tn == 1 &&
           traffic.subslot == 0 && traffic.tsc == 5 &&
           traffic.arfcn == 1 && traffic.logical_channel == 0xC1);
    assert(traffic.serving_assignment_generation == a.generation &&
           traffic.serving_native_config_epoch == 0u);

    /* Target traffic fill is present before the assignment goes out.
     * No serving generation, traffic handshake or media is consumed. */
    {
        CobbaRfState *rf = &g_test_rf_state;
        CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
        GsmBtsTrafficAssignmentState *pending = &rf->bts.traffic_assignment;
        int16_t sample = 0;
        uint32_t pos = 625u + 80u;
        uint64_t air = 120u * 5000u + pos;
        assert(rf->radio.tchfill.on && rf->radio.tchfill.wave_ready);
        assert(rf_bts_tchfill_sample(&rf->bts, &rf->radio, &rf->handset,
                   rf->bts_on, 1, air, 120u, pos, 1u, &sample));
        assert(!rf_bts_tchfill_sample(&rf->bts, &rf->radio, &rf->handset,
                   rf->bts_on, 1, air, 120u, pos, 2u, &sample));
        assert(!rf_bts_tchfill_sample(&rf->bts, &rf->radio, &rf->handset,
                   rf->bts_on, 1, air - 625u, 120u, pos - 625u, 1u, &sample));
        /* On frame 116 the SACCH owns the target slot. */
        assert(!rf_bts_tchfill_sample(&rf->bts, &rf->radio, &rf->handset,
                   rf->bts_on, 1, 116u * 5000u + pos, 116u, pos, 1u, &sample));
        assert(rf_bts_tch_sacch_sample(&owner, 116u, pos, 1u, &sample));
        assert(rf->radio.sacch_wave_valid && rf->radio.sacch_wave_fn == 116u);
        ++pending->pub.serving_assignment_generation;
        assert(!rf_bts_tchfill_sample(&rf->bts, &rf->radio, &rf->handset,
                   rf->bts_on, 1, air, 120u, pos, 1u, &sample));
        assert(!rf_bts_tch_sacch_sample(&owner, 116u, pos, 1u, &sample));
        --pending->pub.serving_assignment_generation;
        assert(!pending->target_generation && !pending->pub.bound);
        assert(rf->radio.rx_assignment.generation == a.generation);
        assert(rf->radio.rx_assignment.channel_type == 8u);
    }

    /* The native DSP tick may advance from before block start to beyond the
     * fourth burst in one step.  Since admission already fixed a future air
     * interval, sparse service must catch up as delivered rather than call
     * the immutable block missed. */
    CobbaRfOwner cobba_owner28 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner28,
        (uint64_t)(153u * 5000u + 3u * 5000u + 625u + RF_GMSK_WAVE_QS) * 12u,
        &g_test_rf_state.rf_master_service_count);
    CobbaRfOwner cobba_owner29 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_traffic_assignment_ledger(&cobba_owner29, &traffic);
    assert(traffic.pending == 1 && traffic.physically_delivered == 1 &&
           traffic.delivered == 1 && traffic.bound == 0);
    CobbaRfOwner cobba_owner30 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_sdcch_dl_ledger(&cobba_owner30, &l);
    assert(l.delivered == 3 && l.missed == 0);

    CobbaRfOwner cobba_owner31 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner31, &a) == 1);
    assert(a.channel_type == 8 && a.tn == 1 && a.subslot == 0 &&
           a.tsc == 5 && a.arfcn == 1 && a.bsic == 5);
    assert(a.native_config_epoch == 0u);
    cobba_rf_native_channel_state(&g_test_rf_state.radio, &native);
    assert(native.valid == 0u);
    CobbaRfOwner cobba_owner32 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_traffic_assignment_ledger(&cobba_owner32, &traffic);
    assert(traffic.pending == 1 && traffic.physically_delivered == 1 &&
           traffic.delivered == 1 && traffic.bound == 0 &&
           traffic.history_valid == 1);
    assert(traffic.bound_assignment_generation == 0u &&
           traffic.bound_native_config_epoch == 0u);

    /* Native-era binding: once the live serving era advances past 0, an
     * Assignment Command stamped with native 0 is NOT a traffic target
     * (rejected); stamped with the live era it binds.  (MO stamped 0
     * and its TCH never bound: the handset FACCH SABM went unanswered
     * and RR failed back with ASSIGNMENT FAILURE.) */
    {
        GsmBtsTrafficAssignmentState ts;
        GsmBtsRxAssignment serving;
        CobbaRfSdcchDlRequest rq;
        memset(&ts, 0, sizeof ts);
        memset(&serving, 0, sizeof serving);
        serving.valid = 1u;
        serving.generation = 3977u;
        serving.config_epoch = 1u;
        serving.native_config_epoch = 3978u;
        rq = request(20, 200);
        rq.meta.cfg_epoch = 1u;
        rq.assignment_generation = 3977u;
        rq.native_config_epoch = 0u;
        memset(rq.l2, 0x2B, sizeof rq.l2);
        rq.l2[0] = 0x03; rq.l2[1] = 0x46; rq.l2[2] = 0x21;
        rq.l2[3] = 0x06; rq.l2[4] = 0x2E;
        rq.l2[5] = 0x09; rq.l2[6] = 0xA0; rq.l2[7] = 0x01;
        rq.l2[8] = 0x00; rq.l2[9] = 0x63; rq.l2[10] = 0x01;
        assert(!rf_traffic_assignment_queue(&ts, &serving, &rq, 0u, 1u));
        assert(ts.pub.pending == 0u && ts.pub.rejected == 1u &&
               ts.pub.queued == 0u);
        rq.meta.source_seq = 21u;
        rq.native_config_epoch = 3978u;
        assert(rf_traffic_assignment_queue(&ts, &serving, &rq, 0u, 1u));
        assert(ts.pub.pending == 1u && ts.pub.queued == 1u &&
               ts.pub.serving_assignment_generation == 3977u &&
               ts.pub.serving_native_config_epoch == 3978u &&
               ts.target.native_config_epoch == 3978u &&
               ts.target.channel_type == 1u && ts.target.tn == 1u);
        /* Reusing a sequence number for a non-assignment must not
         * restart the carrier belonging to an existing reservation. */
        rq.l2[4] = 0x0Du;
        assert(!rf_traffic_assignment_queue(&ts, &serving, &rq, 0u, 1u));
        assert(ts.pub.pending && ts.pub.queued == 1u && ts.pub.source_seq == 21u);
    }

    /* Teardown clean-span geometry (real BTS helper): among bid-0 starts
     * exactly 8 and 21 straddle (span crosses SACCH 12 / idle 25); the
     * rest deliver at block+7.  Cross-checked against delivery_fn. */
    {
        extern int cobba_rf_facch_dl_span_clean(uint32_t);
        extern int cobba_rf_facch_dl_delivery_fn(uint32_t, uint32_t *);
        static const uint32_t bid0[] = { 0u, 4u, 8u, 13u, 17u, 21u };
        for (unsigned i = 0u; i < sizeof bid0 / sizeof bid0[0]; ++i) {
            for (unsigned rep = 0u; rep < 3u; ++rep) {
                uint32_t b = bid0[i] + rep * 26u;
                uint32_t del = 0u;
                int clean = cobba_rf_facch_dl_span_clean(b);
                assert(clean == (b % 26u != 8u && b % 26u != 21u));
                assert(cobba_rf_facch_dl_delivery_fn(b, &del));
                assert(clean == (del == (b + 7u) % GSM_UA_FN_MODULUS));
            }
        }
        assert(cobba_rf_facch_dl_span_clean(GSM_UA_FN_MODULUS) == 0);
    }

    /* RX-gate-skip geometry (real BTS helper): with the E2E anchors, c2's
     * DL8 (blk 18863, sabm 16321) covers the skip phase and is rejected,
     * while c1's DL8 (blk 10036, sabm 7506) and the shifted diagonal
     * (blk 18867) avoid it.  Fail-open without an anchor. */
    {
        extern int cobba_rf_facch_dl_rxgate_clean(uint32_t, uint32_t);
        assert(cobba_rf_facch_dl_rxgate_clean(18863u, 16321u) == 0);
        assert(cobba_rf_facch_dl_rxgate_clean(10036u, 7506u) == 1);
        assert(cobba_rf_facch_dl_rxgate_clean(18867u, 16321u) == 1);
        assert(cobba_rf_facch_dl_rxgate_clean(18863u, 0u) == 1);
        assert(cobba_rf_facch_dl_rxgate_clean(GSM_UA_FN_MODULUS, 16321u) == 0);
    }

    /* Future-cursor clamp: the handset-RX sample cursor (emit cursor +
     * phase) may run ahead of BTS air time.  The BTS TX ledger is clocked
     * ONLY by BTS air time; sampling must never advance it into the
     * future, or the next BTS-clock service trips the backwards guard and
     * kills a healthy pending block. */
    {
        CobbaRfBtsConfig c2;
        CobbaRfSdcchDlRequest cr;
        GsmBtsSdcchDl cl;
        int16_t ds = 0;
        uint64_t bts_air, future_air;
        cobba_rf_state_init(&g_test_rf_state);
        c2 = cfg();
        CobbaRfOwner cobba_owner33 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_install_bts_config(&cobba_owner33, &c2);
        CobbaRfOwner cobba_owner34 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_align_sch(&cobba_owner34);
        activate_test_assignment();
        CobbaRfOwner cobba_owner35 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_bts_rx_assignment_state(&cobba_owner35, &a) == 1);
        cr = request(30, 51);
        cr.meta.cfg_epoch = a.config_epoch;
        cr.assignment_generation = a.generation;
        cr.native_config_epoch = a.native_config_epoch;
        CobbaRfOwner cobba_owner36 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_bts_queue_sdcch_dl(&cobba_owner36, &cr) == 1);
        /* Advance BTS air to FN 50: before block start, past queue time. */
        CobbaRfOwner cobba_owner37 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner37, (uint64_t)50 * 5000u * 12u, &g_test_rf_state.rf_master_service_count);
        bts_air = g_test_rf_state.bts.clock.qs + (uint64_t)g_test_rf_state.bts_phase_qs;
        assert(bts_air >= g_test_rf_state.bts.sdcch_dl.last_qs);
        assert(bts_air < g_test_rf_state.bts.sdcch_dl.start_qs);
        /* Normal-service passthrough: a sample at BTS air services normally. */
        CobbaRfOwner cobba_owner38 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_sdcch_dl_sample(&cobba_owner38, bts_air, 50u, 625u, 1u, &ds);
        assert(g_test_rf_state.bts.sdcch_dl.have_qs);
        assert(g_test_rf_state.bts.sdcch_dl.last_qs == bts_air);
        /* Future cursor: must clamp to BTS air, never advance past it. */
        future_air = bts_air + 100000u;
        assert(future_air > g_test_rf_state.bts.sdcch_dl.end_qs);
        CobbaRfOwner cobba_owner39 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_sdcch_dl_sample(&cobba_owner39, future_air, 50u, 625u, 1u, &ds);
        assert(g_test_rf_state.bts.sdcch_dl.last_qs == bts_air);
        /* The next BTS-clock service must not see a backwards transition. */
        CobbaRfOwner cobba_owner40 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_sdcch_dl_ledger(&cobba_owner40, &cl);
        assert(cl.pending == 1 && cl.missed == 0 && cl.rejected == 0);
        assert(cl.delivered == 0);

        /* HAGAR keeps the zero-origin 672-QS window, but the queued wave
         * is built on the real absolute lattice (odd start here), like
         * the proven UA path — not the even-QS compat form. */
        {
            uint8_t expected_coded[4][114];
            uint8_t expected_bits[148];
            int16_t expected_wave[336][2];
            uint64_t start_qs = (uint64_t)51u * 5000u + 625u;
            static const unsigned offsets[] = { 0u, 1u, 337u, 670u, 671u };
            CobbaRfOwner sample_owner =
                cobba_rf_owner_from_state(&(g_test_rf_state));

            gsm_bcch_encode(cr.l2, expected_coded);
            gsm_normal_burst(expected_coded[0], cr.meta.tsc, expected_bits);
            rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
                                       &g_test_rf_state.handset,
                                       expected_bits, start_qs,
                                       expected_wave);
            for (unsigned i = 0; i < sizeof offsets / sizeof offsets[0]; ++i) {
                unsigned offset = offsets[i];

                cobba_rf_master_cycle(&sample_owner,
                    (start_qs + offset) * 12u, NULL);
                assert(cobba_rf_sdcch_dl_sample(
                    &sample_owner, start_qs + offset, 51u,
                    625u + offset, 1u, &ds) == 1);
                assert(ds == sdcch_serial_ref(expected_wave, start_qs,
                                             start_qs + offset));
            }
            cobba_rf_master_cycle(&sample_owner,
                (start_qs + RF_GMSK_WAVE_QS) * 12u, NULL);
            assert(cobba_rf_sdcch_dl_sample(
                &sample_owner, start_qs + RF_GMSK_WAVE_QS, 51u,
                625u + RF_GMSK_WAVE_QS, 1u, &ds) == 0);
        }
    }

    test_sms_future_withdrawal();
    test_plussa_sdcch_wave_origin();
    test_hagar_sdcch_wave_odd_start();
    test_dedicated_burst_adc_level_programmed_gain();
    test_tmsi_realloc_dl_carriage();
    test_ciphering_tmsi_followup_chain();
    test_sdcch_dl_kill_trace();
    test_lu_accept_enqueue_captured_5110i();
    puts("cobba_sdcch_dl: byte-transparent immutable waveform PASS");
    return 0;
}
