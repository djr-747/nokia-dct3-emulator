#include "mad2/cobba.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_gmsk.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* FACCH-DL target-UA serve-phase contract (3310 TCH stall).
 * The ASSIGNMENT COMPLETE gate needs the BTS UA (target path) served
 * air-anchored on HAGAR/ROM6: the hardcoded direct+56 lead that PLUSSA's
 * ROM4 demod syncs to shifts the ROM6 coherent loop off the training
 * sequence, so the phone never decodes the UA, never sends ASSIGNMENT
 * COMPLETE, the DSP starves on TCH and the 0xE4 watchdog fires (0x68).
 * HAGAR test pins serial-from-start_qs+origin (fails pre-fix);
 * PLUSSA test pins the legacy direct+56 guard (passes pre/post). */

static CobbaRfState g_rf;

int rf_bts_facch_dl_sample(GsmBtsState *bts, CobbaRadio *radio,
    CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t air_qs,
    uint32_t fn, uint32_t pos, uint16_t arfcn, int16_t *direct_sample);

static int16_t facch_serial_ref(int16_t wave[336][2], uint64_t start_qs,
                                uint64_t air_qs)
{
    int16_t v = 0;
    assert(gsm_gmsk_serial_sample_at_qs(wave, 336u, start_qs, air_qs,
                                        &v) == 1);
    return v;
}

static void master_cycle_qs(uint64_t qs)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_rf));
    cobba_rf_master_cycle(&cobba_owner, qs * 12u, NULL);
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

/* Queue one target UA (SABM -> UA) exactly like the era test, then leave
 * the queued block staged for direct target_sample() calls. */
static void queue_target_ua(const EraCase *era,
                            const GsmBtsRxAssignment *target,
                            const CobbaRfTxTargetStamp *cookie)
{
    GsmUlBlock decoded;
    uint32_t expected_block;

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
    assert(cobba_rf_facch_dl_candidate(era->sabm_fn, 0u,
                                       &expected_block) == 1);

    master_cycle_qs((uint64_t)era->sabm_fn * 5000u + 625u + 2000u);
    assert(rf_ua_enqueue_target_facch(
               &g_rf.bts, &g_rf.radio, &g_rf.handset, &g_rf.observer,
               &g_rf.bts_on, &g_rf.bts_phase_qs, &g_rf.ctsi_oracle,
               &g_rf.ctsi_bcch_sch, &g_rf.log_on, &g_rf.lcg,
               &g_rf.bts_locked, &g_rf.rf_master_service_dirty, &decoded,
               target, cookie) == 1);
    assert(g_rf.bts.facch_dl.valid);
    assert(g_rf.bts.facch_dl.wave_valid);
    assert(g_rf.bts.facch_dl.pub.block_fn == expected_block);
}

/* Transmitted history belongs to its original physical interval and identity,
 * independently of when the receiver assembles that interval's image. */
static void test_completed_target_history(int legacy)
{
    static const EraCase era = { 4977u, 4977u, 4978u, 5u, 7484u, 66u };
    GsmBtsRxAssignment target;
    CobbaRfTxTargetStamp cookie, stale;
    uint64_t start, end, sb, generation;
    uint32_t fn;
    unsigned origin = legacy ? 56u : 0u;
    int16_t sample;

    cobba_rf_state_init(&g_rf);
    install_and_align();
    g_rf.radio.legacy_rf_rx_window = legacy;
    install_era(&era, &target, &cookie);
    queue_target_ua(&era, &target, &cookie);
    start = g_rf.bts.facch_dl.pub.block_start_qs;
    end = g_rf.bts.facch_dl.pub.block_active_end_qs;
    master_cycle_qs(start);
    master_cycle_qs(end);
    assert(g_rf.bts.facch_dl.pub.delivered == 1u);
    assert(g_rf.bts.facch_dl.pub.history_valid);
    assert(!g_rf.bts.facch_dl.pub.air_pending);
    generation = g_rf.radio.p1_generation;
    fn = g_rf.bts.facch_dl.pub.burst_fn[7];
    sb = (uint64_t)fn * 5000u + 625u;
    /* Receiver assembly can request the final image after airtime has ended.
     * Preserve every original I/Q component, without completing TX twice. */
    for (unsigned n = 0u; n < 672u; ++n) {
        uint64_t air = sb + origin + n;
        int16_t expected = legacy
            ? g_rf.bts.facch_dl.wave[7][n >> 1u][n & 1u]
            : facch_serial_ref(g_rf.bts.facch_dl.wave[7], sb, air);
        assert(rf_bts_facch_dl_target_sample(&g_rf.bts, &g_rf.radio,
            &g_rf.observer, g_rf.bts_on, g_rf.bts_locked, air, fn,
            625u + origin + n, 1u, &sample, &target, &cookie) == 1);
        assert(sample == expected);
    }
    /* Retention does not widen time, frequency or transaction ownership. */
    assert(!rf_bts_facch_dl_target_sample(&g_rf.bts, &g_rf.radio,
        &g_rf.observer, 1, 1, end, fn, (uint32_t)(end % 5000u), 1u,
        &sample, &target, &cookie));
    assert(!rf_bts_facch_dl_target_sample(&g_rf.bts, &g_rf.radio,
        &g_rf.observer, 1, 1, start - 1u, fn, 625u, 1u, &sample, &target, &cookie));
    assert(!rf_bts_facch_dl_target_sample(&g_rf.bts, &g_rf.radio,
        &g_rf.observer, 1, 1, sb, fn + 1u, 625u, 1u, &sample, &target, &cookie));
    assert(!rf_bts_facch_dl_target_sample(&g_rf.bts, &g_rf.radio,
        &g_rf.observer, 1, 1, sb, fn, 625u, 2u, &sample, &target, &cookie));
    stale = cookie;
    ++stale.source_seq;
    assert(!rf_bts_facch_dl_target_sample(&g_rf.bts, &g_rf.radio,
        &g_rf.observer, 1, 1, sb, fn, 625u, 1u, &sample, &target, &stale));
    ++target.generation;
    assert(!rf_bts_facch_dl_target_sample(&g_rf.bts, &g_rf.radio,
        &g_rf.observer, 1, 1, sb, fn, 625u, 1u, &sample, &target, &cookie));
    assert(g_rf.bts.facch_dl.pub.delivered == 1u);
    assert(g_rf.radio.p1_generation == generation);
}

/* HAGAR (origin-zero) at an odd air origin must match the serial reference,
 * rather than the even-lattice direct+56 packing. */
static void test_hagar_facch_target_serial(void)
{
    static const EraCase era = { 4977u, 4977u, 4978u, 5u, 7484u, 66u };
    static const unsigned offsets[] = { 0u, 1u, 2u, 3u, 55u, 56u, 57u,
                                        100u, 335u, 670u };
    GsmBtsRxAssignment target;
    CobbaRfTxTargetStamp cookie;
    unsigned b;

    cobba_rf_state_init(&g_rf);
    install_and_align();
    /* HAGAR physical topology selector: origin-zero window. */
    g_rf.radio.legacy_rf_rx_window = 0u;
    install_era(&era, &target, &cookie);
    queue_target_ua(&era, &target, &cookie);
    /* Serving lane burst 0 must sit at an odd air origin for teeth. */
    assert((((uint64_t)g_rf.bts.facch_dl.pub.burst_fn[0] * 5000u + 625u) & 1u) != 0u);

    for (b = 0u; b < 8u; ++b) {
        uint64_t sb = (uint64_t)g_rf.bts.facch_dl.pub.burst_fn[b] * 5000u + 625u;
        uint64_t end_qs = g_rf.bts.facch_dl.pub.block_active_end_qs;
        uint8_t *bits = g_rf.bts.facch_dl.pub.burst_bits[b];
        int16_t expected[336][2];
        int16_t sample = INT16_MIN;
        unsigned i;
        unsigned probed = 0u;

        rf_gmsk_laurent_2sps_at_qs(&g_rf.radio, &g_rf.handset, bits, sb,
                                   expected);
        /* Teeth: the lattice-correct build differs from a compat
         * even-lattice build somewhere (test-local, fix-independent). */
        {
            int16_t legacy[336][2];

            rf_gmsk_laurent_2sps(&g_rf.radio, &g_rf.handset, bits, legacy);
            assert(memcmp(expected, legacy, sizeof expected) != 0);
        }
        for (i = 0u; i < sizeof offsets / sizeof offsets[0]; ++i) {
            uint64_t air_qs = sb + offsets[i];
            int rc;

            if (air_qs >= end_qs)
                continue;
            ++probed;
            master_cycle_qs(air_qs);
            sample = INT16_MIN;
            rc = rf_bts_facch_dl_target_sample(
                &g_rf.bts, &g_rf.radio, &g_rf.observer, g_rf.bts_on,
                g_rf.bts_locked, air_qs,
                g_rf.bts.facch_dl.pub.burst_fn[b], 625u + offsets[i], 1u,
                &sample, &target, &cookie);
            assert(rc == 1);
            assert(sample == facch_serial_ref(expected, sb, air_qs));
        }
        assert(probed > 0u);
    }
}

/* PLUSSA (legacy window) target-UA serve: burst symbol 0 airs at
 * slot+56 with the historical direct pair packing. Passes pre/post fix. */
static void test_plussa_facch_target_origin(void)
{
    static const EraCase era = { 4977u, 4977u, 4978u, 5u, 7484u, 66u };
    static const unsigned offsets[] = { 0u, 55u, 56u, 57u, 100u, 335u,
                                        670u };
    GsmBtsRxAssignment target;
    CobbaRfTxTargetStamp cookie;
    unsigned b;

    cobba_rf_state_init(&g_rf);
    install_and_align();
    /* PLUSSA physical topology selector: 56-QS guard window. */
    g_rf.radio.legacy_rf_rx_window = 1u;
    install_era(&era, &target, &cookie);
    queue_target_ua(&era, &target, &cookie);

    for (b = 0u; b < 8u; ++b) {
        uint64_t sb = (uint64_t)g_rf.bts.facch_dl.pub.burst_fn[b] * 5000u + 625u;
        uint64_t end_qs = g_rf.bts.facch_dl.pub.block_active_end_qs;
        int16_t (*wave)[336][2] = g_rf.bts.facch_dl.wave;
        unsigned i;
        unsigned probed = 0u;

        for (i = 0u; i < sizeof offsets / sizeof offsets[0]; ++i) {
            /* Wave region: symbol 0 airs at sb+56. */
            uint64_t air_qs = sb + 56u + offsets[i];
            int16_t sample = INT16_MIN;
            int rc;

            if (air_qs >= end_qs)
                continue;
            ++probed;
            master_cycle_qs(air_qs);
            rc = rf_bts_facch_dl_target_sample(
                &g_rf.bts, &g_rf.radio, &g_rf.observer, g_rf.bts_on,
                g_rf.bts_locked, air_qs,
                g_rf.bts.facch_dl.pub.burst_fn[b],
                625u + 56u + offsets[i], 1u, &sample, &target, &cookie);
            assert(rc == 1);
            assert(sample == wave[b][offsets[i] >> 1u][offsets[i] & 1u]);
        }
        assert(probed > 0u);
        /* Guard region: slot_pos < 56 serves zero. */
        for (i = 0u; i < 2u; ++i) {
            unsigned g = i == 0u ? 0u : 55u;
            uint64_t air_qs = sb + g;
            int16_t sample = INT16_MIN;
            int rc;

            master_cycle_qs(air_qs);
            rc = rf_bts_facch_dl_target_sample(
                &g_rf.bts, &g_rf.radio, &g_rf.observer, g_rf.bts_on,
                g_rf.bts_locked, air_qs,
                g_rf.bts.facch_dl.pub.burst_fn[b], 625u + g, 1u, &sample,
                &target, &cookie);
            assert(rc == 1);
            assert(sample == 0);
        }
    }
}

/* Once TCH is the serving assignment, the ordinary sampler must preserve
 * the same absolute I/Q lanes as the target sampler. Probe every QS of all
 * eight bursts at both even and odd slot origins. */
static void test_serving_facch_lanes(unsigned tn, int legacy)
{
    static const EraCase era = { 4977u, 4977u, 4978u, 5u, 7484u, 66u };
    GsmBtsRxAssignment target;
    CobbaRfTxTargetStamp cookie;
    CobbaRfFacchDlRequest request;
    CobbaRfOwner owner;
    unsigned differing = 0u;

    cobba_rf_state_init(&g_rf);
    install_and_align();
    g_rf.radio.legacy_rf_rx_window = legacy;
    install_era(&era, &target, &cookie);
    target.tn = (uint8_t)tn;
    g_rf.radio.rx_assignment = target;
    memset(&request, 0, sizeof request);
    memset(request.l2, 0x2b, sizeof request.l2);
    request.l2[0] = 1u;
    request.l2[1] = 0x73u;
    request.l2[2] = 1u;
    request.meta.block_fn = era.sabm_fn;
    request.meta.cfg_epoch = target.config_epoch;
    request.meta.source_seq = era.sabm_src;
    request.meta.arfcn = target.arfcn;
    request.meta.bsic = target.bsic;
    request.meta.tn = target.tn;
    request.meta.tsc = target.tsc;
    request.assignment_generation = target.generation;
    request.source = COBBA_RF_FACCH_DL_SOURCE_UA;
    request.provenance = 0x55u; /* ordinary serving UA, no target flag */
    request.externally_validated = 1u;
    assert(cobba_rf_facch_dl_candidate(era.sabm_fn, 0u,
                                      &request.block_fn));
    master_cycle_qs((uint64_t)era.sabm_fn * 5000u + tn * 625u + 2000u);
    owner = cobba_rf_owner_from_state(&g_rf);
    assert(cobba_rf_bts_queue_facch_dl(&owner, &request));

    for (unsigned b = 0u; b < 8u; ++b) {
        uint32_t fn = g_rf.bts.facch_dl.pub.burst_fn[b];
        uint64_t sb = (uint64_t)fn * 5000u + tn * 625u;
        unsigned origin = legacy ? 56u : 0u;
        int16_t (*wave)[2] = g_rf.bts.facch_dl.wave[b];

        for (unsigned pos = 0u; pos < 672u; ++pos) {
            int16_t actual = INT16_MIN;
            int16_t expected = pos < origin ? 0 : legacy
                ? wave[(pos - origin) >> 1u][(pos - origin) & 1u]
                : facch_serial_ref(wave, sb, sb + pos);

            master_cycle_qs(sb + pos);
            assert(rf_bts_facch_dl_sample(&g_rf.bts, &g_rf.radio,
                &g_rf.observer, g_rf.bts_on, g_rf.bts_locked, sb + pos,
                fn, tn * 625u + pos, target.arfcn, &actual) == 1);
            if (!legacy && (tn & 1u) &&
                expected != wave[pos >> 1u][pos & 1u])
                ++differing;
            assert(actual == expected);
        }
    }
    if (!legacy && (tn & 1u))
        assert(differing > 0u);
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

    test_completed_target_history(1);
    test_completed_target_history(0);
    test_plussa_facch_target_origin();
    test_hagar_facch_target_serial();
    test_serving_facch_lanes(0u, 0);
    test_serving_facch_lanes(1u, 0);
    test_serving_facch_lanes(1u, 1);

    puts("cobba_facch_dl_serve: PLUSSA direct + HAGAR serial PASS");
    return 0;
}
