/* SACCH-DL Bearer [REDACTED] Phase 9.11p).
 * SACCH-DL queue/sample/ledger plus the SI5/6 builder. Cross-file helpers
 * use local transitional declarations plus gsm/radio/radio_ports.h and
 * harness/rf_trace.h for diagnostics. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/bts/gsm_bts_si.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_gmsk.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include "harness/rf_trace.h"

/* Cross-file helpers arrive via gsm/radio/radio_ports.h above. */

/* === Dedicated-mode DL SACCH transport === */

int cobba_rf_bts_queue_sacch_dl(CobbaRfOwner *o, const CobbaRfSacchDlRequest *request) {
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    int bts_locked = *o->bts_locked;
    int *master_dirty = o->rf_master_service_dirty;
    GsmBtsSacchDlState *t = &bts->sacch_dl;
    const GsmBtsRxAssignment *a = &radio->rx_assignment;
    uint8_t coded[COBBA_RF_SACCH_DL_BURSTS][114];
    uint8_t burst_bits[148];
    uint64_t now_qs, frame_qs, f0;
    uint32_t rpf;

    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    rpf = (uint32_t)radio->acquisition.rpf;
    if (!request || !request->externally_validated || !rpf ||
        !*bts_on || !bts_locked || !bts->frozen ||
        !a->valid || !a->locked || !a->config_frozen ||
        a->channel_type != 1u || a->subslot != 0u ||
        a->config_epoch != bts->epoch ||
        a->generation == 0u || a->generation != bts->assignment_generation) {
        ++t->pub.rejected_count;
        return 0;
    }
    if (request->cfg_epoch != a->config_epoch ||
        request->assignment_generation != a->generation ||
        request->arfcn != a->arfcn || request->bsic != a->bsic ||
        request->tn != a->tn || request->subslot != a->subslot ||
        request->tsc != a->tsc || request->uplink_block_fn >= GSM_UA_FN_MODULUS) {
        ++t->pub.rejected_count;
        return 0;
    }
    now_qs = cobba_rf_rach_scheduled_qs(bts, *bts_phase_qs);
    if (t->valid && (t->pub.pending || t->pub.air_pending)) {
        ++t->pub.duplicate_count;
        ++t->pub.rejected_count;
        return 0;
    }
    f0 = now_qs / rpf + 1u;
    /* TS 45.002 TCH/F uses a TN-dependent 104-frame schedule.  Even TNs
     * carry SACCH/F at FN%26=12 and odd TNs at FN%26=25; the four burst
     * indices are additionally staggered by one 13-frame half-multiframe
     * per TN.  Thus burst zero for TN n is at FN%104 = 12 + 13*n.
     *
     * This is the same mapping encoded by OsmoBTS frame_tchf_ts0..ts7.
     * Treating every TN like TN0 put the live TN1 SACCH waveform in its idle
     * position, so correct xCCH bytes could never form a handset block. */
    f0 += gsm_tchf_sacch_block_gap((uint32_t)(f0 % GSM_FN_MODULUS), a->tn);
    frame_qs = f0 * rpf + (uint64_t)a->tn * RF_SLOT_QS;
    if (frame_qs <= now_qs) { f0 += 26u; frame_qs += 26u * rpf; }
    {
        GsmBtsSacchDl counters = t->pub;
        memset(t, 0, sizeof *t);
        t->pub.emitted = counters.emitted;
        t->pub.delivered = counters.delivered;
        t->pub.request_count = counters.request_count + 1u;
        t->pub.duplicate_count = counters.duplicate_count;
        t->pub.rejected_count = counters.rejected_count;
        t->pub.invalidated_count = counters.invalidated_count;
        t->pub.missed_count = counters.missed_count;
        t->pub.seq = counters.seq + 1u;
        if (!t->pub.seq) t->pub.seq = 1u;
    }
    t->valid = 1u;
    t->wave_valid = 1u;
    t->pub.pending = 1u;
    t->pub.source_seq = request->source_seq;
    t->pub.cfg_epoch = a->config_epoch;
    t->pub.assignment_generation = a->generation;
    t->pub.native_config_epoch = 0u;
    t->pub.uplink_block_fn = request->uplink_block_fn;
    t->pub.block_fn = (uint32_t)(f0 % GSM_UA_FN_MODULUS);
    t->pub.block_start_qs = frame_qs;
    t->pub.capture_deadline_qs = frame_qs +
        (uint64_t)(COBBA_RF_SACCH_DL_BURSTS - 1u) * 26u * rpf +
        RF_NORMAL_BURST_END_QS + rpf;
    t->pub.arfcn = a->arfcn;
    t->pub.bsic = a->bsic;
    t->pub.channel_type = a->channel_type;
    t->pub.tn = a->tn;
    t->pub.subslot = a->subslot;
    t->pub.tsc = a->tsc;
    t->pub.source = request->source;
    t->pub.provenance = request->provenance;
    memcpy(t->pub.l2, request->l2, sizeof t->pub.l2);
    gsm_bcch_encode(t->pub.l2, coded);
    for (unsigned burst = 0; burst < COBBA_RF_SACCH_DL_BURSTS; ++burst) {
        t->pub.burst_fn[burst] =
            (uint32_t)((f0 + (uint64_t)burst * 26u) % GSM_UA_FN_MODULUS);
        t->pub.burst_qs[burst] = frame_qs + (uint64_t)burst * 26u * rpf;
        gsm_normal_burst(coded[burst], a->tsc, burst_bits);
        rf_cipher_downlink(bts, a->generation, f0 + (uint64_t)burst * 26u,
                           burst_bits);
        if (radio->legacy_rf_rx_window)
            rf_gmsk_laurent_2sps(radio, handset, burst_bits, t->wave[burst]);
        else
            rf_gmsk_laurent_2sps_at_qs(radio, handset, burst_bits,
                                      t->pub.burst_qs[burst], t->wave[burst]);
    }
    rf_master_service_mark_dirty(master_dirty);
    if (rf_ua_trace_take(obs))
        rf_trace_sacch_dl_queue((unsigned long long)t->pub.seq,
                                t->pub.block_fn,
                                t->pub.burst_fn[0], t->pub.burst_fn[1],
                                t->pub.burst_fn[2], t->pub.burst_fn[3],
                                (unsigned long long)t->pub.block_start_qs,
                                (unsigned long long)t->pub.source_seq,
                                t->pub.uplink_block_fn);
    return 1;
}

int rf_bts_sacch_dl_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t air_qs, uint32_t fn,
                                  uint32_t pos, uint16_t arfcn,
                                  int16_t *direct_sample)
{
    GsmBtsSacchDlState *t = &bts->sacch_dl;
    const GsmBtsRxAssignment *a = &radio->rx_assignment;
    unsigned burst;

    (void)fn;
    (void)pos;
    if (!direct_sample)
        return 0;
    (void)obs;
    if (!t->valid || !t->wave_valid || !t->pub.air_pending ||
        !bts_on || !bts_locked || !bts->frozen ||
        !a->valid || !a->locked || !a->config_frozen ||
        a->channel_type != 1u || a->subslot != 0u ||
        a->generation != bts->assignment_generation ||
        a->generation != t->pub.assignment_generation ||
        a->config_epoch != t->pub.cfg_epoch ||
        a->arfcn != arfcn || a->arfcn != t->pub.arfcn ||
        a->bsic != t->pub.bsic || a->tn != t->pub.tn ||
        a->subslot != t->pub.subslot || a->tsc != t->pub.tsc)
        return 0;

    for (burst = 0; burst < COBBA_RF_SACCH_DL_BURSTS; ++burst) {
        uint64_t start_qs = t->pub.burst_qs[burst];
        uint64_t offset;

        if (air_qs < start_qs ||
            air_qs >= start_qs + RF_NORMAL_BURST_END_QS)
            continue;
        if (!radio->legacy_rf_rx_window)
            return gsm_gmsk_serial_sample_at_qs(t->wave[burst], RF_GMSK_WAVE_QS / 2u,
                                                start_qs, air_qs, direct_sample);
        offset = air_qs - start_qs;
        /* PLUSSA samples normal bursts with the legacy receive-window lead. */
        if (offset < 56u)
            *direct_sample = 0;
        else {
            unsigned wave_pos = (unsigned)(offset - 56u);
            *direct_sample =
                t->wave[burst][wave_pos >> 1][wave_pos & 1u];
        }
        return 1;
    }
    return 0;
}

const GsmBtsSacchDl *cobba_rf_sacch_dl_ledger(CobbaRfOwner *o, GsmBtsSacchDl *out)
{
    const GsmBtsSacchDl *publication = &o->bts->sacch_dl.pub;
    if (out)
        memcpy(out, publication, sizeof *out);
    return publication;
}

int cobba_rf_bts_build_sacch_si(CobbaRfOwner *o, unsigned system_information, uint8_t out[COBBA_RF_SACCH_DL_L2_BYTES])
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (!out || (system_information != 5u && system_information != 6u) ||
        !*bts_on || !bts->frozen)
        return 0;

    {
        GsmBtsConfig cfg;
        cobba_rf_bts_config_snapshot(bts, &cfg);
        if (system_information == 5u)
            gsm_bts_si5_l2(&cfg, out);
        else
            gsm_bts_si6_l2(&cfg, out);
    }
    return 1;
}

int rf_bts_sacch_prepare(CobbaRfOwner *o, const GsmBtsRxAssignment *assignment,
                          uint32_t block_fn, unsigned kind)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    /* SDCCH and a reserved TCH can have the same block start. Keep
     * their interleaving and cipher timing distinct in the wave cache. */
    unsigned cache_kind = kind | (assignment->channel_type == 1u ? 2u : 0u);
    uint8_t l2[GSM_UA_L2_BYTES];
    uint8_t coded[COBBA_RF_TX_LANES][114];
    uint8_t bits[148];

    if (radio->sacch_wave_valid && radio->sacch_wave_fn == block_fn &&
        radio->sacch_wave_epoch == bts->epoch &&
        radio->sacch_wave_kind == cache_kind &&
        radio->sacch_wave_generation == assignment->generation)
        return 1;

    if (!cobba_rf_bts_build_sacch_si(o, kind ? 6u : 5u, l2))
        return 0;

    unsigned stride = assignment->channel_type == 1u ? 26u : 1u;
    const uint8_t *kc = gsm_bts_cipher_key(bts, assignment->generation,
                                           block_fn, 0);
    /* Keep the mode selected at the first burst for the whole SACCH
     * block, including the four separate multiframes on TCH/F. */
    gsm_bcch_encode(l2, coded);
    for (unsigned burst = 0; burst < COBBA_RF_TX_LANES; ++burst) {
        gsm_normal_burst(coded[burst], assignment->tsc, bits);
        if (kc) {
            uint64_t frame = (uint64_t)block_fn + burst * stride;
            gsm_a5_1_normal_burst(bits, kc,
                                  (uint32_t)(frame % GSM_FN_MODULUS),
                                  GSM_A5_DOWNLINK);
        }
        if (assignment->channel_type == 8u && !radio->legacy_rf_rx_window) {
            uint64_t start_qs = ((uint64_t)block_fn + burst) *
                (unsigned)radio->acquisition.rpf +
                (uint64_t)assignment->tn * RF_SLOT_QS;
            rf_gmsk_laurent_2sps_at_qs(radio, handset, bits, start_qs,
                                      radio->sacch_wave[burst]);
        } else {
            rf_gmsk_laurent_2sps(radio, handset, bits, radio->sacch_wave[burst]);
        }
    }
    radio->sacch_wave_fn = block_fn;
    radio->sacch_wave_epoch = bts->epoch;
    radio->sacch_wave_kind = cache_kind;
    radio->sacch_wave_generation = assignment->generation;
    radio->sacch_wave_valid = 1;
    return 1;
}
