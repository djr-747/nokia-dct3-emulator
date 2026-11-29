/* TCH SACCH SI serve: fn%26==12 carries SI5/SI6 within a locked TCH
 * assignment; fn 25 stays silent (idle frame) and non-TCH frames are not
 * owned by this provider. Fails pre-fix (nothing serves TCH SACCH). */
#include "mad2/cobba.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_gmsk.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static CobbaRfState g_rf;

/* Local decl: the TCH SACCH sampler lives in the BTS page module; redeclare
 * here instead of widening a component export surface. */
extern int rf_bts_tch_sacch_sample(void *bts, void *radio, void *handset,
    void *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle,
    int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, int bts_locked,
    uint32_t fn, uint32_t pos, uint16_t arfcn, int16_t *direct_sample);

static CobbaRfBtsConfig canonical_bts(void)
{
    CobbaRfBtsConfig cfg;

    memset(&cfg, 0, sizeof cfg);
    cfg.plmn[0] = 0x02;
    cfg.plmn[1] = 0xF8;
    cfg.plmn[2] = 0x10;
    cfg.lac = 1u;
    cfg.cid = 1u;
    cfg.arfcn = 1u;
    cfg.bsic = 5u;
    cfg.ccch_conf = 0u;
    cfg.att = 1u;
    cfg.agch_assignment_valid = 1u;
    cfg.agch_tn = 1u;
    cfg.agch_subslot = 0u;
    cfg.agch_tsc = 5u;
    cfg.agch_arfcn = 1u;
    return cfg;
}

static void install_traffic_assignment(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsRxAssignment assignment;
    uint32_t generation;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_rf);
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_rf);
    cobba_rf_reconfigure_bts(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_rf);
    cobba_rf_align_sch(&cobba_owner3);
    assert(g_rf.bts_locked);
    assert(g_rf.bts.frozen);

    memset(&assignment, 0, sizeof assignment);
    assignment.valid = 1u;
    assignment.locked = 1u;
    assignment.config_frozen = 1u;
    assignment.channel_type = 1u;
    assignment.tn = 1u;
    assignment.subslot = 0u;
    assignment.tsc = 5u;
    assignment.arfcn = 1u;
    assignment.bsic = 5u;
    assignment.source_seq = 1u;
    assignment.transaction_seq = 1u;
    assignment.config_epoch = g_rf.bts.epoch;
    assignment.native_config_epoch = 0u;
    generation = g_rf.bts.assignment_generation + 1u;
    if (generation == 0u)
        generation = 1u;
    assignment.generation = generation;
    g_rf.bts.assignment_generation = generation;
    g_rf.radio.rx_assignment = assignment;
}

static void setup(void)
{
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_BTS_PHASE", "17", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    setenv("DSP54_RF_FIFOPROV", "1", 1);
    setenv("DSP54_RF_UA_TRACE", "1", 1);
    setenv("DSP54_RF_CAPTURE_P03_PIPELINE", "1", 1);

    cobba_rf_state_init(&g_rf);
    install_traffic_assignment();
}

/* fn 12 serves SI-coded air on the TCH slot; the wave cache latches the
 * 104-frame block start and the SI kind stays constant within a block. */
static void test_tch_sacch_fn12_serves(void)
{
    static const unsigned fns[] = { 12u, 38u, 64u, 90u };
    unsigned fi, i;
    int nonzero = 0;

    setup();
    for (fi = 0u; fi < sizeof fns / sizeof fns[0]; ++fi) {
        uint64_t air_qs = (uint64_t)fns[fi] * 5000u + 625u + 100u;
        int16_t sample = INT16_MIN;
        int rc;

        rc = rf_bts_tch_sacch_sample(
            &g_rf.bts, &g_rf.radio, &g_rf.handset, &g_rf.observer,
            &g_rf.bts_on, &g_rf.bts_phase_qs, &g_rf.ctsi_oracle,
            &g_rf.ctsi_bcch_sch, &g_rf.log_on, &g_rf.lcg, 1, fns[fi],
            625u + 100u, 1u, &sample);
        assert(rc == 1);
        if (sample != 0)
            nonzero = 1;
        /* Same block (fn 12..90): same cached start, same kind. */
        assert(g_rf.radio.sacch_wave_valid);
        assert(g_rf.radio.sacch_wave_fn == 12u);
    }
    /* SI-coded air is not silence. */
    assert(nonzero);
}

/* fn 25 is the idle frame: silent. Non-TCH frames are not owned here. */
static void test_tch_sacch_idle_and_other_fn_silent(void)
{
    static const unsigned fns[] = { 25u, 0u, 13u, 51u };
    unsigned fi;

    setup();
    for (fi = 0u; fi < sizeof fns / sizeof fns[0]; ++fi) {
        int16_t sample = INT16_MIN;
        int rc;

        rc = rf_bts_tch_sacch_sample(
            &g_rf.bts, &g_rf.radio, &g_rf.handset, &g_rf.observer,
            &g_rf.bts_on, &g_rf.bts_phase_qs, &g_rf.ctsi_oracle,
            &g_rf.ctsi_bcch_sch, &g_rf.log_on, &g_rf.lcg, 1, fns[fi],
            625u + 100u, 1u, &sample);
        assert(rc == 0);
    }
}

/* An SDCCH assignment is not a TCH: fail closed. */
static void test_tch_sacch_rejects_sdcch(void)
{
    int16_t sample = INT16_MIN;
    int rc;

    setup();
    g_rf.radio.rx_assignment.channel_type = 8u;
    rc = rf_bts_tch_sacch_sample(
        &g_rf.bts, &g_rf.radio, &g_rf.handset, &g_rf.observer,
        &g_rf.bts_on, &g_rf.bts_phase_qs, &g_rf.ctsi_oracle,
        &g_rf.ctsi_bcch_sch, &g_rf.log_on, &g_rf.lcg, 1, 12u,
        625u + 100u, 1u, &sample);
    assert(rc == 0);
}

/* HAGAR serves SACCH bursts from the physical slot origin (0 QS lead):
 * sampling mid-burst must return the origin-zero wave cell, not the
 * legacy 56-QS-shifted cell. Fails pre-fix (56 lead served). */
static void test_tch_sacch_hagar_origin_zero(void)
{
    int16_t sample = INT16_MIN;
    int16_t expect;
    int rc;

    setup();
    g_rf.radio.legacy_rf_rx_window = 0u;
    /* fn 12, tn 1: pos lands 200 QS into the slot; burst 0 of the block. */
    rc = rf_bts_tch_sacch_sample(
        &g_rf.bts, &g_rf.radio, &g_rf.handset, &g_rf.observer,
        &g_rf.bts_on, &g_rf.bts_phase_qs, &g_rf.ctsi_oracle,
        &g_rf.ctsi_bcch_sch, &g_rf.log_on, &g_rf.lcg, 1, 12u,
        625u + 200u, 1u, &sample);
    assert(rc == 1);
    /* Discrimination premise: the origin-zero cell must differ from the
     * 56-QS-shifted cell for this SI payload, else the test is vacuous. */
    assert(g_rf.radio.sacch_wave[0][100][0] !=
           g_rf.radio.sacch_wave[0][72][0]);
    expect = g_rf.radio.sacch_wave[0][100][0];
    assert(sample == expect);
}

/* PLUSSA keeps the historical 56-QS lead: same mid-burst sample must
 * return the shifted cell. Locks the ROM4 behavior against the fix. */
static void test_tch_sacch_plussa_lead_preserved(void)
{
    int16_t sample = INT16_MIN;
    int16_t expect;
    int rc;

    setup();
    g_rf.radio.legacy_rf_rx_window = 1u;
    rc = rf_bts_tch_sacch_sample(
        &g_rf.bts, &g_rf.radio, &g_rf.handset, &g_rf.observer,
        &g_rf.bts_on, &g_rf.bts_phase_qs, &g_rf.ctsi_oracle,
        &g_rf.ctsi_bcch_sch, &g_rf.log_on, &g_rf.lcg, 1, 12u,
        625u + 200u, 1u, &sample);
    assert(rc == 1);
    assert(g_rf.radio.sacch_wave[0][100][0] !=
           g_rf.radio.sacch_wave[0][72][0]);
    expect = g_rf.radio.sacch_wave[0][72][0];
    assert(sample == expect);
}

static void test_fallback_sacch_cipher(uint8_t channel_type, uint32_t start,
                                       unsigned interval, unsigned stride)
{
    static const uint8_t kc[8] = {0x12, 0x23, 0x34, 0x45, 0x56, 0x67, 0x78, 0x89};
    uint8_t l2[23], coded[4][114], bits[148];
    int16_t expected[336][2];

    setup();
    g_rf.radio.rx_assignment.channel_type = channel_type;
    CobbaRfOwner owner = cobba_rf_owner_from_state(&g_rf);
    uint32_t generation = g_rf.radio.rx_assignment.generation;
    assert(gsm_bts_cipher_arm(&g_rf.bts, generation, start, kc));
    assert(gsm_bts_cipher_enable_downlink(&g_rf.bts, generation, start + 1u));
    for (unsigned block = 0; block < 2u; ++block) {
        uint32_t first_frame = start + block * interval;
        rf_bts_sacch_prepare(
            &g_rf.bts, &g_rf.radio, &g_rf.handset, &g_rf.observer,
            &g_rf.bts_on, &g_rf.bts_phase_qs, &g_rf.ctsi_oracle,
            &g_rf.ctsi_bcch_sch, &g_rf.log_on, &g_rf.lcg, first_frame, block);
        assert(g_rf.radio.sacch_wave_valid);
        assert(g_rf.radio.sacch_wave_fn == first_frame);
        assert(cobba_rf_bts_build_sacch_si(&owner, 5u + block, l2));
        gsm_bcch_encode(l2, coded);
        for (unsigned burst = 0; burst < 4u; ++burst) {
            gsm_normal_burst(coded[burst], 5u, bits);
            if (block)
                gsm_a5_1_normal_burst(bits, kc, first_frame + burst * stride,
                                      GSM_A5_DOWNLINK);
            rf_gmsk_laurent_2sps(&g_rf.radio, &g_rf.handset, bits, expected);
            assert(!memcmp(g_rf.radio.sacch_wave[burst], expected, sizeof expected));
        }
    }
}

int main(void)
{
    test_tch_sacch_fn12_serves();
    test_tch_sacch_idle_and_other_fn_silent();
    test_tch_sacch_rejects_sdcch();
    test_tch_sacch_hagar_origin_zero();
    test_tch_sacch_plussa_lead_preserved();
    test_fallback_sacch_cipher(1u, 12u, 104u, 26u);
    test_fallback_sacch_cipher(8u, 32u, 102u, 1u);

    puts("cobba_tch_sacch_serve: TCH SACCH SI on fn12, idle fn25 PASS");
    return 0;
}
