#include "mad2/cobba.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/radio_ports.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 6150 dual-call FACCH-DL target-UA era rendezvous (6150 call-2 TCH stall).
 * Production shape (6150-mo-dual-motch-20261007.log): era-1 target UA
 * (tgt 4978/src 5, SABM fn 7484) airs clean UA 017301 and completes, while
 * era-2 target UAs (tgt 4981/src 15, SABM fns 16299.., serving native 4978
 * carried from era-1) air undecodable (DSP d2m F1A9B6) with partial masks.
 * This test drives the REAL target seam (enqueue -> latch -> target arm ->
 * drain -> service -> done ring) for era-1 then era-2 on one BTS timeline
 * and pins the faithful contract: era-2 rendezvous with the live serving
 * era exactly as era-1 (identical UA air image, full mask, live-era
 * completion identity). Era-1 is the passthrough leg. */

static CobbaRfState g_rf;
static const GsmRadioCaptureGeometry legacy_capture_geometry = { 8u, 8u, 0u };

static void master_cycle_qs(uint64_t qs)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_rf));
    cobba_rf_master_cycle(&cobba_owner,
        qs * 12u, NULL);
}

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

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_rf));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_rf));
    cobba_rf_reconfigure_bts(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_rf));
    cobba_rf_align_sch(&cobba_owner3);
    assert(g_rf.bts_locked);
    assert(g_rf.bts.frozen);
    assert(g_rf.bts.epoch != 0u);
}

/* Production era descriptor: live serving era + target identity. */
typedef struct {
    uint32_t serving_gen;
    uint32_t serving_native;
    uint32_t target_gen;
    uint64_t cookie_src;
    uint32_t sabm_fn;
    uint64_t sabm_src;
} EraCase;

static void install_era(const EraCase *era, GsmBtsRxAssignment *target_out,
                        CobbaRfTxTargetStamp *cookie_out)
{
    GsmBtsRxAssignment serving;
    GsmBtsRxAssignment target;
    GsmBtsTrafficAssignmentState *ledger = &g_rf.bts.traffic_assignment;
    CobbaRfTxTargetStamp stamp;
    unsigned reason = 0;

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
    serving.generation = era->serving_gen;
    serving.native_config_epoch = era->serving_native;
    serving.source_seq = era->sabm_src;
    serving.transaction_seq = era->sabm_src;
    g_rf.bts.assignment_generation = era->serving_gen;
    g_rf.radio.rx_assignment = serving;
    g_rf.handset.synth_arfcn = serving.arfcn;
    g_rf.radio.native_channel.generation = era->serving_native;

    memset(&target, 0, sizeof target);
    target.valid = 1u;
    target.locked = 1u;
    target.config_frozen = 1u;
    target.channel_type = 1u;
    target.tn = serving.tn;
    target.subslot = 0u;
    target.tsc = serving.tsc;
    target.arfcn = serving.arfcn;
    target.bsic = serving.bsic;
    target.config_epoch = serving.config_epoch;
    target.native_config_epoch = serving.native_config_epoch;
    target.source_seq = era->cookie_src;
    target.transaction_seq = era->cookie_src;
    memset(ledger, 0, sizeof *ledger);
    ledger->pub.pending = 1u;
    ledger->pub.physically_delivered = 1u;
    ledger->pub.cfg_epoch = serving.config_epoch;
    ledger->pub.serving_assignment_generation = serving.generation;
    ledger->pub.serving_native_config_epoch = serving.native_config_epoch;
    ledger->pub.source_seq = target.source_seq;
    ledger->pub.arfcn = target.arfcn;
    ledger->pub.bsic = target.bsic;
    ledger->pub.channel_type = target.channel_type;
    ledger->pub.tn = target.tn;
    ledger->pub.subslot = target.subslot;
    ledger->pub.tsc = target.tsc;
    ledger->pub.logical_channel = (uint8_t)(0xC0u | target.tn);
    ledger->target = target;
    ledger->target_generation = era->target_gen;
    ledger->last_target_generation = era->target_gen;

    memset(&stamp, 0, sizeof stamp);
    stamp.valid = 1u;
    stamp.channel_type = target.channel_type;
    stamp.tn = target.tn;
    stamp.subslot = target.subslot;
    stamp.tsc = target.tsc;
    stamp.bsic = target.bsic;
    stamp.logical_channel = ledger->pub.logical_channel;
    stamp.arfcn = target.arfcn;
    stamp.serving_generation = serving.generation;
    stamp.serving_config_epoch = serving.config_epoch;
    stamp.native_config_epoch = target.native_config_epoch;
    stamp.source_seq = target.source_seq;
    stamp.transaction_seq = target.transaction_seq;
    g_rf.radio.target.lanes.target = stamp;
    g_rf.radio.p1_stream.target_stamp = stamp;
    g_rf.radio.p1_stream.target_generation_announced = 3u;

    /* Reconstruct the target assignment exactly as the production sample
     * path does (ledger match, then cookie era override). */
    assert(rf_traffic_assignment_match(
               ledger, &g_rf.radio.rx_assignment, g_rf.bts.epoch,
               stamp.logical_channel, stamp.channel_type, stamp.tn,
               stamp.arfcn, stamp.native_config_epoch, target_out,
               &reason) == 1);
    target_out->generation = stamp.serving_generation;
    target_out->config_epoch = stamp.serving_config_epoch;
    target_out->native_config_epoch = stamp.native_config_epoch;
    assert(rf_facch_dl_target_cookie_valid(&g_rf.bts, target_out,
                                           &stamp) == 1);
    *cookie_out = stamp;
}

/* Per-era air record: what the test observed on air for comparison. */
typedef struct {
    GsmBtsFacchDl pub;
    uint8_t wave_ok;
    uint8_t mask;
    uint8_t delivered;
    uint8_t burst_bits[GSM_BTS_FACCH_DL_BURSTS][GSM_BTS_FACCH_DL_BURST_BITS];
    int16_t wave[GSM_BTS_FACCH_DL_BURSTS][336][2];
    uint16_t served[GSM_BTS_FACCH_DL_BURSTS][608];
} EraAir;

static void drive_target_ua(const EraCase *era,
                            const GsmBtsRxAssignment *target,
                            const CobbaRfTxTargetStamp *cookie,
                            unsigned done_before, EraAir *air)
{
    GsmUlBlock decoded;
    GsmBtsFacchDl ledger;
    uint8_t expected_ua[GSM_UA_L2_BYTES];
    uint32_t expected_block;
    uint64_t now_qs;

    memset(&decoded, 0, sizeof decoded);
    decoded.meta.block_fn = era->sabm_fn;
    decoded.meta.cfg_epoch = era->serving_gen;
    decoded.meta.source_seq = era->sabm_src;
    decoded.meta.arfcn = 1u;
    decoded.meta.bsic = 5u;
    decoded.meta.tn = 1u;
    decoded.meta.subslot = 0u;
    decoded.meta.tsc = 5u;
    memset(decoded.l2, 0x2Bu, sizeof decoded.l2);
    decoded.l2[0] = 0x01u;
    decoded.l2[1] = 0x3Fu;
    decoded.l2[2] = 0x01u;
    decoded.lapdm.kind = GSM_UL_LAPDM_SABM;
    decoded.lapdm.sapi = 0u;
    assert(gsm_ua_sabm_valid(decoded.l2) == 1);
    assert(gsm_ua_build_from_sabm(decoded.l2, expected_ua) == 1);
    assert(cobba_rf_facch_dl_candidate(era->sabm_fn, 0u,
                                       &expected_block) == 1);

    /* UL decode lands just after the UL slot; the UA must admit. */
    master_cycle_qs((uint64_t)era->sabm_fn * 5000u + 625u + 2000u);
    assert(rf_ua_enqueue_target_facch(
               &g_rf.bts, &g_rf.radio, &g_rf.handset, &g_rf.observer,
               &g_rf.bts_on, &g_rf.bts_phase_qs, &g_rf.ctsi_oracle,
               &g_rf.ctsi_bcch_sch, &g_rf.log_on, &g_rf.lcg,
               &g_rf.bts_locked, &g_rf.rf_master_service_dirty, &decoded,
               target, cookie) == 1);

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_rf));
    cobba_rf_facch_dl_ledger(&cobba_owner, &ledger);
    assert(ledger.pending && !ledger.air_pending);
    /* Rendezvous: queued on the live serving schedule and era. */
    assert(ledger.block_fn == expected_block);
    assert(ledger.block_start_qs ==
           (uint64_t)ledger.block_fn * 5000u + (uint64_t)ledger.tn * 625u);
    assert(ledger.assignment_generation == era->serving_gen);
    assert(ledger.cfg_epoch == g_rf.bts.epoch);
    assert(ledger.native_config_epoch == era->serving_native);
    assert(ledger.source_seq == era->cookie_src);
    assert(ledger.transaction_seq == era->cookie_src);
    assert(ledger.uplink_block_fn == era->sabm_fn);
    assert(memcmp(ledger.l2, expected_ua, sizeof expected_ua) == 0);
    assert(g_rf.bts.facch_dl.valid);
    assert(g_rf.bts.facch_dl.wave_valid);
    uint8_t consumed_mask = 0u;
    air->pub = ledger;
    memcpy(air->burst_bits, g_rf.bts.facch_dl.pub.burst_bits,
           sizeof air->burst_bits);
    memcpy(air->wave, g_rf.bts.facch_dl.wave, sizeof air->wave);

    for (unsigned burst = 0u; burst < GSM_BTS_FACCH_DL_BURSTS; ++burst) {
        uint64_t capture_qs = (uint64_t)ledger.burst_fn[burst] * 5000u +
                              (uint64_t)ledger.tn * 625u + 625u + 32u;

        master_cycle_qs(capture_qs);
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_rf);
        cobba_rf_latch_frame_capture(&cobba_owner2, ledger.arfcn, legacy_capture_geometry);
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_rf);
        assert(cobba_rf_capture_peek_fn(&cobba_owner3, 64u) ==
               ledger.burst_fn[burst]);
        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_rf);
        assert(cobba_rf_capture_peek_burst(&cobba_owner4, 64u) == 'D');
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_rf);

        /* Record the served consumer slice (post-AGC samples the DSP
         * demodulates; cross-era equality below is the decodability
         * proof). */
        for (unsigned w = 0u; w < 608u; ++w)
            air->served[burst][w] =
                cobba_rf_capture_peek_word(&cobba_owner5, 64u + w);
        /* Target-arm rendezvous: the P03 consumer must take this image
         * as the target TCH/F tuple (the ordinary SDCCH phase pair is
         * poisoned to reject, so setup_pending proves the target arm). */
        CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_rf);
        assert(cobba_rf_latched_capture_setup_arm_completed_frame(&cobba_owner6) ==
               1);
        assert(g_rf.radio.capture_setup_pending);
        CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_rf);
        cobba_rf_fifo_flush_capture(&cobba_owner7);
        CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_rf);
        assert(cobba_rf_activate_latched_capture_offset(&cobba_owner8, 64u) == 1);
        CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_rf);
        cobba_rf_clock_block(&cobba_owner9, ledger.arfcn, 1u);
        CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_rf);
        (void)cobba_rf_sample(&cobba_owner10, ledger.arfcn);
        uint32_t source_fn, capture_epoch, capture_index;
        assert(cobba_rf_last_sample_source(&cobba_owner10, NULL, &source_fn,
                                            NULL, NULL, NULL, NULL) == 1);
        assert(source_fn == ledger.burst_fn[burst]);
        assert(cobba_rf_last_sample_capture_source(&cobba_owner10,
                   &capture_epoch, &capture_index) == 1);
        assert(capture_epoch != 0u && capture_index == 64u);
        consumed_mask |= (uint8_t)(1u << burst);
        CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&g_rf);

        if (g_rf.radio.capture_active &&
            g_rf.radio.capture_cursor < g_rf.radio.capture_count)
            cobba_rf_clock_block(&cobba_owner11, ledger.arfcn,
                g_rf.radio.capture_count - g_rf.radio.capture_cursor);
    }

    master_cycle_qs(ledger.capture_deadline_qs + 1u);
    now_qs = g_rf.bts.clock.qs + (uint64_t)g_rf.bts_phase_qs;
    rf_facch_dl_service(&g_rf.bts, &g_rf.radio, &g_rf.observer,
                        g_rf.bts_on, g_rf.bts_locked, now_qs);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(g_rf));
    cobba_rf_facch_dl_ledger(&cobba_owner12, &ledger);
    assert(!ledger.pending && !ledger.air_pending);
    air->mask = consumed_mask;
    air->delivered = (uint8_t)(ledger.delivered != 0u);
    air->wave_ok = g_rf.bts.facch_dl.wave_valid;
    assert(air->mask == 0xFFu);
    assert(air->delivered);
    /* P1-UA identity rides the done ring on the live serving era. */
    assert(g_rf.bts.facch_done_count == done_before + 1u);
    {
        const GsmBtsFacchDl *done =
            &g_rf.bts.facch_done_ring[(g_rf.bts.facch_done_head +
                                       g_rf.bts.facch_done_count - 1u) %
                                      GSM_BTS_DONE_RING_CAPACITY];

        assert(done->assignment_generation == era->serving_gen);
        assert(done->native_config_epoch == era->serving_native);
        assert(done->source_seq == era->cookie_src);
        assert(done->transaction_seq == era->cookie_src);
        assert(done->block_fn == air->pub.block_fn);
        assert(done->delivery_fn == air->pub.delivery_fn);
        assert(memcmp(done->l2, expected_ua, sizeof expected_ua) == 0);
    }
}

int main(void)
{
    static const EraCase era1 = { 4977u, 4977u, 4978u, 5u, 7484u, 66u };
    static const EraCase era2 = { 4980u, 4978u, 4981u, 15u, 16299u, 178u };
    GsmBtsRxAssignment target;
    CobbaRfTxTargetStamp cookie;
    EraAir air1, air2;

    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_BTS_PHASE", "17", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    setenv("DSP54_RF_FIFOPROV", "1", 1);
    setenv("DSP54_RF_UA_TRACE", "1", 1);
    setenv("DSP54_RF_CAPTURE_P03_PIPELINE", "1", 1);
    cobba_rf_state_init(&g_rf);
    install_and_align();

    memset(&air1, 0, sizeof air1);
    memset(&air2, 0, sizeof air2);
    install_era(&era1, &target, &cookie);
    /* Poison the ordinary SDCCH phase pair so only the target arm can
     * consume these images (borrowed from test_cobba_target_arm). */
    g_rf.radio.capture_block_phase.current_valid = 1u;
    g_rf.radio.capture_block_phase.current_epoch = 1134u;
    g_rf.radio.capture_block_phase.current_mod51 = 50u;
    g_rf.radio.capture_block_phase.previous_valid = 1u;
    g_rf.radio.capture_block_phase.previous_epoch = 1133u;
    g_rf.radio.capture_block_phase.previous_mod51 = 49u;
    g_rf.radio.capture_previous.valid = 1;
    g_rf.radio.capture_previous.epoch = 1133u;
    drive_target_ua(&era1, &target, &cookie, 0u, &air1);

    /* Faithful era boundary: production invalidates the FACCH slot at
     * reassignment (era-2 restarts at seq 1). */
    rf_facch_dl_invalidate(&g_rf.bts, &g_rf.radio, &g_rf.observer, 1u);
    install_era(&era2, &target, &cookie);
    drive_target_ua(&era2, &target, &cookie, 1u, &air2);

    /* Era-2 rendezvous/decodability: the same SABM UA airs the identical
     * codeword, waveform, and drained samples as era-1. */
    assert(memcmp(air2.pub.l2, air1.pub.l2, sizeof air2.pub.l2) == 0);
    assert(memcmp(air2.burst_bits, air1.burst_bits,
                 sizeof air2.burst_bits) == 0);
    assert(memcmp(air2.wave, air1.wave, sizeof air2.wave) == 0);
    assert(memcmp(air2.served, air1.served, sizeof air2.served) == 0);
    assert(air2.mask == 0xFFu && air1.mask == 0xFFu);
    assert(air2.delivered && air1.delivered);
    assert(air2.wave_ok && air1.wave_ok);

    puts("cobba_facch_dl_target_era: era-2 UA rendezvous PASS");
    return 0;
}

