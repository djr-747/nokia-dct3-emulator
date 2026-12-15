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

/* TCH bind inherits serving sync on intact same-cell timing (3310 MT TCH wall).
 *
 * Field evidence (3310 v5.79 cosim, mochain-anslate): after the SDCCH leg the
 * host serving lock + timing-map flag sit cleared (measurement excursion),
 * while the DSP demonstrably keeps decoding (UA/LU_ACCEPT/RELEASE delivered,
 * 617 SDCCH-DL bursts).  The TCH BIND lands (gen=2) and the filler auto-
 * enables (on=1 ready=1, tsc matches), but every rf_bts_tchfill_sample fails
 * its single remaining gate: timing_map_valid (= bts_locked) == 0.  The whole
 * TCH-era downlink family (TCH_FILL, TCH_SACCH, FACCH/SACCH service) keys on
 * that flag, so no traffic burst ever reaches the DSP training sync, the
 * 2E2F/2E64 loop spins, and the MCU declares REASON_SWDSP (104).
 *
 * No fresh SCH acquisition can re-establish the lock in dedicated mode on the
 * same cell (GSM 05.08: the MS holds sync via the traffic itself), so the TCH
 * bind itself must inherit the still-intact anchor.  Fail-closed: when the
 * stored anchor no longer describes the live cell/epoch/phase, the flags stay
 * cleared for genuine SCH re-acquire.
 */

static CobbaRfState g_rf;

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

static void install_and_align(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();

    cobba_rf_state_init(&g_rf);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_rf));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_rf));
    cobba_rf_reconfigure_bts(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_rf));
    cobba_rf_align_sch(&cobba_owner3);
    assert(g_rf.bts_locked);
    assert(g_rf.bts.frozen);
    assert(g_rf.bts.epoch != 0u);
    assert(g_rf.radio.timing_map.valid);
}

/* SDCCH serving assignment + staged TCH ledger target/publication, mirroring
 * the target-era fixture.  Leaves the typed traffic selection pending. */
static void install_sdcch_serving_with_tch_target(void)
{
    GsmBtsRxAssignment serving;
    GsmBtsRxAssignment target;
    GsmBtsTrafficAssignmentState *ledger = &g_rf.bts.traffic_assignment;
    uint32_t gen = g_rf.bts.assignment_generation + 1u;

    if (gen == 0u)
        gen = 1u;
    memset(&serving, 0, sizeof serving);
    serving.valid = 1u;
    serving.locked = 1u;
    serving.config_frozen = 1u;
    serving.channel_type = 8u;
    serving.tn = 1u;
    serving.subslot = 0u;
    serving.tsc = 5u;
    serving.arfcn = 1u;
    serving.bsic = 5u;
    serving.config_epoch = g_rf.bts.epoch;
    serving.generation = gen;
    serving.native_config_epoch = 0u;
    serving.source_seq = 41u;
    serving.transaction_seq = 41u;
    g_rf.bts.assignment_generation = gen;
    g_rf.radio.rx_assignment = serving;
    g_rf.handset.synth_arfcn = serving.arfcn;

    memset(&target, 0, sizeof target);
    target.valid = 1u;
    target.locked = 1u;
    target.config_frozen = 1u;
    target.channel_type = 1u;
    target.tn = 1u;
    target.subslot = 0u;
    target.tsc = 5u;
    target.arfcn = 1u;
    target.bsic = 5u;
    target.config_epoch = g_rf.bts.epoch;
    target.source_seq = 42u;
    target.transaction_seq = 42u;
    ledger->target = target;

    memset(&ledger->pub, 0, sizeof ledger->pub);
    ledger->pub.pending = 1u;
    ledger->pub.physically_delivered = 1u;
    ledger->pub.cfg_epoch = g_rf.bts.epoch;
    ledger->pub.serving_assignment_generation = serving.generation;
    ledger->pub.serving_native_config_epoch = 0u;
    ledger->pub.source_seq = target.source_seq;
    ledger->pub.arfcn = target.arfcn;
    ledger->pub.bsic = target.bsic;
    ledger->pub.channel_type = 1u;
    ledger->pub.tn = target.tn;
    ledger->pub.subslot = 0u;
    ledger->pub.tsc = target.tsc;
    ledger->pub.logical_channel = (uint8_t)(0xC0u | target.tn);
}

static void enable_silence_filler(void)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_rf));
    assert(cobba_rf_tchfill_set_codec_frame(
               &cobba_owner, gsm_tch_fs_silence_frame, 5u) == 1);
    assert(g_rf.radio.tchfill.on && g_rf.radio.tchfill.wave_ready);
}

static int select_traffic_channel(void)
{
    CobbaRfNativeChannelConfig config;

    memset(&config, 0, sizeof config);
    config.logical_channel = (uint8_t)0xC1u;
    config.channel_type = 1u;
    config.tn = 1u;
    config.subslot = 0u;
    config.arfcn = 1u;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_rf));
    return cobba_rf_native_channel_configure(&cobba_owner, &config);
}

/* HAGAR air-anchored TCH sample must serve once sync is inherited. */
static void assert_tch_serves(void)
{
    uint64_t air_qs = 625u;
    int16_t sample = INT16_MIN;
    int16_t expected = 0;
    int rc;

    rc = rf_bts_tchfill_sample(&g_rf.bts, &g_rf.radio, &g_rf.handset, g_rf.bts_on,
                               g_rf.bts_locked, air_qs, 0u, 625u, 1u,
                               &sample);
    assert(rc == 1);
    assert(gsm_gmsk_serial_sample_at_qs(g_rf.radio.tchfill.wave[0], 336u,
                                        625u, air_qs, &expected) == 1);
    assert(sample == expected);
}

/* Intact anchor: the TCH bind restores lock + map and traffic serves. */
static void test_tch_bind_inherits_sync(void)
{
    const uint8_t kc[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    install_and_align();
    install_sdcch_serving_with_tch_target();
    uint32_t serving = g_rf.radio.rx_assignment.generation;
    assert(gsm_bts_cipher_arm(&g_rf.bts, serving, 100, kc));
    assert(gsm_bts_cipher_enable_downlink(&g_rf.bts, serving, 101));
    g_rf.radio.legacy_rf_rx_window = 0u;
    enable_silence_filler();

    /* Field state: excursion cleared the host flags, anchor content intact,
     * synth parked at the NO_MATCH sentinel while the DSP keeps decoding. */
    g_rf.bts_locked = 0;
    g_rf.radio.timing_map.valid = 0u;
    g_rf.handset.synth_arfcn = 0xFFFDu;

    /* Pre-fix behavior: traffic dark while the flags are down. */
    {
        int16_t sample = INT16_MIN;

        assert(rf_bts_tchfill_sample(&g_rf.bts, &g_rf.radio, &g_rf.handset, g_rf.bts_on,
                                     g_rf.bts_locked, 625u, 0u, 625u, 1u,
                                     &sample) == 0);
    }

    assert(select_traffic_channel() == 1);
    assert(g_rf.radio.rx_assignment.valid == 1u);
    assert(g_rf.radio.rx_assignment.channel_type == 1u);
    uint32_t traffic = g_rf.radio.rx_assignment.generation;
    assert(traffic != serving);
    assert(!gsm_bts_cipher_key(&g_rf.bts, serving, 110, 0));
    assert(!gsm_bts_cipher_key(&g_rf.bts, traffic, 100, 0));
    assert(memcmp(gsm_bts_cipher_key(&g_rf.bts, traffic, 110, 0), kc, sizeof kc) == 0);
    assert(memcmp(gsm_bts_cipher_key(&g_rf.bts, traffic, 110, 1), kc, sizeof kc) == 0);
    assert(g_rf.bts_locked == 1);
    assert(g_rf.radio.timing_map.valid == 1u);
    assert_tch_serves();
}

/* Drifted anchor: the bind must NOT restore sync (genuine re-acquire owns
 * that).  Regression guard for the fail-closed arm. */
static void test_tch_bind_drifted_anchor_stays_cleared(void)
{
    install_and_align();
    install_sdcch_serving_with_tch_target();
    g_rf.radio.legacy_rf_rx_window = 0u;
    enable_silence_filler();

    g_rf.bts_locked = 0;
    g_rf.radio.timing_map.valid = 0u;
    g_rf.radio.timing_map.phase_qs ^= 0x80000000u;

    assert(select_traffic_channel() == 1);
    assert(g_rf.radio.rx_assignment.valid == 1u);
    assert(g_rf.radio.rx_assignment.channel_type == 1u);
    assert(g_rf.bts_locked == 0);
    assert(g_rf.radio.timing_map.valid == 0u);
    {
        int16_t sample = INT16_MIN;
        assert(rf_bts_tchfill_sample(&g_rf.bts, &g_rf.radio, &g_rf.handset, g_rf.bts_on,
                                     g_rf.bts_locked, 625u, 0u, 625u, 1u,
                                     &sample) == 0);
        assert(sample == INT16_MIN);
    }
}

/* NPM-5 v3.50, ROM6. The handset measures 1 -> NO_MATCH -> 0 -> 1.
 * The native TCH command can land on either side of the tune to 0.
 * The same SCH anchor must hold on return, never on another carrier. */
static void bind_during_measurement(CobbaRfOwner *owner, uint16_t channel)
{
    install_and_align();
    install_sdcch_serving_with_tch_target();
    g_rf.radio.legacy_rf_rx_window = 0u;
    enable_silence_filler();
    *owner = cobba_rf_owner_from_state(&g_rf);
    g_rf.bts_locked = 0;
    g_rf.radio.timing_map.valid = 0u;
    cobba_rf_receiver_tune(owner, COBBA_RF_ARFCN_NO_MATCH);
    cobba_rf_receiver_tune(owner, channel);
    assert(g_rf.handset.synth_arfcn == channel);
    assert(select_traffic_channel());
    assert(g_rf.radio.rx_assignment.channel_type == 1u);
    assert(!g_rf.bts_locked && !g_rf.radio.timing_map.valid);
}

static void test_tch_return_after_bind(void)
{
    CobbaRfOwner owner;
    bind_during_measurement(&owner, 0u);
    GsmBtsRxAssignment assignment;
    memcpy(&assignment, &g_rf.radio.rx_assignment, sizeof assignment);
    const uint64_t qs = g_rf.bts.clock.qs;
    cobba_rf_receiver_tune(&owner, 1u);
    assert(g_rf.bts_locked && g_rf.radio.timing_map.valid);
    assert(!memcmp(&assignment, &g_rf.radio.rx_assignment, sizeof assignment));
    assert(g_rf.bts.clock.qs == qs);
    assert_tch_serves();

    bind_during_measurement(&owner, 23u);
    cobba_rf_receiver_tune(&owner, 24u);
    assert(!g_rf.bts_locked && !g_rf.radio.timing_map.valid);
    cobba_rf_receiver_tune(&owner, 1u);
    assert_tch_serves();
}

static void test_tch_return_requires_live_binding(void)
{
    CobbaRfOwner owner;
    for (unsigned i = 0; i < 7; ++i) {
        bind_during_measurement(&owner, 0u);
        switch (i) {
        case 0: ++g_rf.radio.timing_map.phase_qs; break;
        case 1: ++g_rf.radio.timing_map.bts_epoch; break;
        case 2: ++g_rf.radio.timing_map.rpf; break;
        case 3: ++g_rf.radio.rx_assignment.generation; break;
        case 4: ++g_rf.radio.native_channel.generation; break;
        case 5: g_rf.radio.rx_assignment.locked = 0; break;
        case 6: g_rf.radio.rx_assignment.arfcn = 42u; break;
        }
        cobba_rf_receiver_tune(&owner, 1u);
        assert(!g_rf.bts_locked && !g_rf.radio.timing_map.valid);
    }
}

int main(void)
{
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_BTS_PHASE", "17", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    setenv("DSP54_RF_FIFOPROV", "1", 1);
    setenv("DSP54_RF_UA_TRACE", "1", 1);
    setenv("DSP54_RF_CAPTURE_P03_PIPELINE", "1", 1);

    test_tch_bind_inherits_sync();
    test_tch_bind_drifted_anchor_stays_cleared();
    test_tch_return_after_bind();
    test_tch_return_requires_live_binding();

    puts("cobba_tch_sync_inherit: bind, retune, stale assignment and drift checks PASS");
    return 0;
}
