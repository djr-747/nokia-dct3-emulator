/* Dedicated UL enqueue (refactor Phase 9.11m).
 * LU-accept, release, release-ack-admit, and DISC enqueue. Cross-file helpers
 * use local transitional declarations plus gsm/radio/radio_ports.h and
 * harness/rf_trace.h for diagnostics. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/l3/gsm_mo_call.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include "harness/rf_trace.h"

/* Cross-file helpers arrive via gsm/radio/radio_ports.h above. */

/* LAPDm retransmit tolerance for the LU Accept -> RR ACK edge.  The
 * handset's RR ACK reposts arrive on subsequent SDCCH/8 UL opportunities
 * (one 51-frame period apart) when a sweep gap swallows the on-time ACK,
 * and the FW T200-reposts until its N200 give-up.  A real BTS answers any
 * such late-but-valid ACK, so the stale window spans ~one T200 (four
 * periods, 204 frames): it covers the measured ~72-frame gap in any
 * phasing with margin.  The one-shot, source_seq, assignment, and
 * exact-L2 guards still exclude replays; far-future and wraparound blocks
 * still reject. */
#define GSM_BTS_RELEASE_REPOST_WINDOW_FN (4u * GSM_UA_SDCCH8_PERIOD)

int rf_lu_accept_enqueue(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, uint32_t bts_phase_qs, const GsmUlBlock *decoded)
{
    const GsmBtsRxAssignment *assignment = &radio->rx_assignment;
    uint8_t coded[COBBA_RF_TX_LANES][114];
    uint8_t bits[148];
    uint8_t lu_l2[GSM_UA_L2_BYTES];
    uint32_t ua_block_fn;
    uint32_t block_fn;
    uint64_t now_s;
    uint64_t block_start_s;
    uint64_t previous_seq;
    unsigned previous_requests;

    if (!decoded || !gsm_ua_lu_request_valid(decoded->l2) ||
        decoded->lapdm.kind != GSM_UL_LAPDM_SABM ||
        decoded->lapdm.sapi != 0u)
        return 0;
    if (bts->lu_accept.pending || bts->lu_accept.air_pending) {
        ++bts->lu_accept.duplicate_count;
        ++bts->lu_accept.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("LU", "PENDING");
        return 0;
    }
    if (!bts->ua.pending && !bts->ua.air_pending && !bts->ua.history_valid) {
        ++bts->lu_accept.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("LU", "NO-UA");
        return 0;
    }
    if (!rf_sabm_assignment_valid(bts, radio, bts_on, decoded)) {
        ++bts->lu_accept.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("LU", "ASSIGNMENT");
        return 0;
    }
    if (!gsm_ua_build_lu_accept(decoded->l2, bts->cfg.plmn,
                                bts->cfg.lac, lu_l2)) {
        ++bts->lu_accept.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("LU", "REQUEST");
        return 0;
    }
    ua_block_fn = bts->ua.block_fn;
    if (!gsm_ua_next_sdcch8_block_after(ua_block_fn, &block_fn)) {
        ++bts->lu_accept.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("LU", "FN");
        return 0;
    }
    now_s = cobba_rf_rach_scheduled_qs(bts, bts_phase_qs);
    if (!rf_ua_target_air_qs(radio, decoded->meta.block_fn, block_fn,
                             assignment->tn, now_s, 0u, &block_start_s)) {
        ++bts->lu_accept.missed_count;
        ++bts->lu_accept.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_lu_drop_late(decoded->meta.block_fn, ua_block_fn,
                                  block_fn, (unsigned long long)now_s);
        return 0;
    }

    previous_seq = bts->lu_accept.seq;
    previous_requests = bts->lu_accept.request_count;
    memset(&bts->lu_accept, 0, sizeof bts->lu_accept);
    bts->lu_accept.seq = previous_seq + 1u;
    if (!bts->lu_accept.seq)
        bts->lu_accept.seq = 1u;
    bts->lu_accept.request_count = previous_requests + 1u;
    bts->lu_accept.pending = 1u;
    bts->lu_accept.wave_valid = 1u;
    memcpy(bts->lu_accept.l2, lu_l2, sizeof bts->lu_accept.l2);
    bts->lu_accept.source_seq = decoded->meta.source_seq;
    bts->lu_accept.cfg_epoch = bts->epoch;
    bts->lu_accept.assignment_generation = assignment->generation;
    bts->lu_accept.native_config_epoch = 0u;
    bts->lu_accept.uplink_block_fn = decoded->meta.block_fn;
    bts->lu_accept.ua_block_fn = ua_block_fn;
    bts->lu_accept.block_fn = block_fn;
    bts->lu_accept.delivery_fn = (block_fn + 3u) % GSM_UA_FN_MODULUS;
    bts->lu_accept.block_start_qs = block_start_s;
    bts->lu_accept.block_active_end_qs = block_start_s +
        3u * (uint64_t)(unsigned)radio->acquisition.rpf + RF_GMSK_WAVE_QS;
    bts->lu_accept.block_slot_end_qs = bts->lu_accept.block_active_end_qs;
    bts->lu_accept.bsic = assignment->bsic;
    bts->lu_accept.tn = assignment->tn;
    bts->lu_accept.subslot = assignment->subslot;
    bts->lu_accept.tsc = assignment->tsc;
    bts->lu_accept.arfcn = assignment->arfcn;
    radio->lu_trace_burst_mask = 0u;

    gsm_bcch_encode(bts->lu_accept.l2, coded);
    for (unsigned burst = 0; burst < COBBA_RF_TX_LANES; ++burst) {
        gsm_normal_burst(coded[burst], assignment->tsc, bits);
        memcpy(bts->lu_accept.burst_bits[burst], bits, sizeof bits);
        rf_gmsk_laurent_2sps_at_qs(
            radio, handset, bits,
            block_start_s + (uint64_t)burst *
                (uint64_t)(unsigned)radio->acquisition.rpf,
            radio->lu_wave[burst]);
    }
    radio->lu_wave_valid = 1;
    if (rf_ua_trace_take(obs))
        rf_trace_lu_queue((unsigned long long)bts->lu_accept.seq,
                          (unsigned long long)bts->lu_accept.source_seq,
                          bts->lu_accept.uplink_block_fn,
                          bts->lu_accept.ua_block_fn,
                          bts->lu_accept.block_fn,
                          (unsigned long long)bts->lu_accept.block_start_qs,
                          (unsigned long long)bts->lu_accept.block_slot_end_qs,
                          bts->lu_accept.tn, bts->lu_accept.subslot,
                          bts->lu_accept.tsc, bts->lu_accept.arfcn,
                          bts->lu_accept.l2, GSM_UA_L2_BYTES);
    return 1;
}

int rf_release_enqueue(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, uint32_t bts_phase_qs, const GsmUlBlock *decoded)
{
    const GsmBtsRxAssignment *assignment = &radio->rx_assignment;
    uint8_t coded[COBBA_RF_TX_LANES][114];
    uint8_t bits[148];
    uint8_t release_l2[GSM_UA_L2_BYTES];
    uint32_t block_fn;
    uint32_t after_lu_delta;
    uint64_t now_s;
    uint64_t block_start_s;
    uint64_t previous_seq;
    unsigned previous_requests;

    if (!decoded || decoded->lapdm.kind != GSM_UL_LAPDM_RR ||
        decoded->lapdm.sapi != 0u || !gsm_ua_rr_ack_valid(decoded->l2))
        return 0;
    if (bts->release.pending || bts->release.air_pending ||
        bts->release.ack_valid) {
        ++bts->release.duplicate_count;
        ++bts->release.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("RELEASE", "REPLAY");
        return 0;
    }
    /* A release is a response to the physical LU Accept, not merely to a
     * generic RR block.  `delivered` is set only after the immutable LU
     * four-burst interval crossed, so an early/replayed ACK cannot advance
     * the transaction. */
    if (!bts->lu_accept.delivered || !bts->lu_accept.history_valid) {
        ++bts->release.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("RELEASE", "NO-LU-ACCEPT");
        return 0;
    }
    if (!rf_release_assignment_valid(bts, radio, bts_on, decoded)) {
        ++bts->release.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("RELEASE", "ASSIGNMENT");
        return 0;
    }
    /* Reject an old physical block even if its metadata still matches the
     * current assignment.  The modulo-FN window admits the handset's RR ACK
     * repost train (GSM_BTS_RELEASE_REPOST_WINDOW_FN above) but still
     * excludes a stale/replayed block from a much later multiframe. */
    after_lu_delta = (decoded->meta.block_fn + GSM_UA_FN_MODULUS -
                      bts->lu_accept.delivery_fn) % GSM_UA_FN_MODULUS;
    if (!after_lu_delta || after_lu_delta > GSM_BTS_RELEASE_REPOST_WINDOW_FN ||
        decoded->meta.source_seq == 0u ||
        decoded->meta.source_seq == bts->lu_accept.source_seq) {
        ++bts->release.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_release_drop_stale(decoded->meta.block_fn,
                                          bts->lu_accept.delivery_fn,
                                          (unsigned long long)decoded->meta.source_seq);
        return 0;
    }
    if (!gsm_ua_build_rr_release(release_l2) ||
        !gsm_ua_next_sdcch8_block(decoded->meta.block_fn, &block_fn)) {
        ++bts->release.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("RELEASE", "BUILD/FN");
        return 0;
    }
    /* Diagnostic-only duration/phase sweep.  Keep the normal next-SDCCH
     * relationship untouched at the default (zero).  An explicit bounded
     * delay rephases the BTS-owned RR Release air event while retaining the
     * frozen assignment tuple and all normal IA/FCCH/SCH/BCCH/CCCH cadence. */
    if (handset->sdcch_release_delay_frames) {
        block_fn = (block_fn + handset->sdcch_release_delay_frames) %
                   GSM_UA_FN_MODULUS;
    }
    now_s = cobba_rf_rach_scheduled_qs(bts, bts_phase_qs);
    if (!rf_ua_target_air_qs(radio, decoded->meta.block_fn, block_fn,
                             assignment->tn, now_s, 0u, &block_start_s)) {
        ++bts->release.missed_count;
        ++bts->release.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_release_drop_late(decoded->meta.block_fn, block_fn,
                                         (unsigned long long)now_s);
        return 0;
    }

    previous_seq = bts->release.seq;
    previous_requests = bts->release.request_count;
    memset(&bts->release, 0, sizeof bts->release);
    bts->release.seq = previous_seq + 1u;
    if (!bts->release.seq)
        bts->release.seq = 1u;
    bts->release.request_count = previous_requests + 1u;
    bts->release.pending = 1u;
    bts->release.ack_valid = 1u;
    bts->release.wave_valid = 1u;
    memcpy(bts->release.l2, release_l2, sizeof bts->release.l2);
    bts->release.source_seq = decoded->meta.source_seq;
    bts->release.ack_source_seq = decoded->meta.source_seq;
    bts->release.cfg_epoch = bts->epoch;
    bts->release.assignment_generation = assignment->generation;
    bts->release.native_config_epoch = 0u;
    bts->release.uplink_block_fn = decoded->meta.block_fn;
    bts->release.block_fn = block_fn;
    bts->release.delivery_fn = (block_fn + 3u) % GSM_UA_FN_MODULUS;
    bts->release.block_start_qs = block_start_s;
    bts->release.block_active_end_qs = block_start_s +
        3u * (uint64_t)(unsigned)radio->acquisition.rpf + RF_GMSK_WAVE_QS;
    bts->release.block_slot_end_qs = bts->release.block_active_end_qs;
    bts->release.bsic = assignment->bsic;
    bts->release.tn = assignment->tn;
    bts->release.subslot = assignment->subslot;
    bts->release.tsc = assignment->tsc;
    bts->release.arfcn = assignment->arfcn;
    radio->release_trace_burst_mask = 0u;

    gsm_bcch_encode(bts->release.l2, coded);
    for (unsigned burst = 0; burst < COBBA_RF_TX_LANES; ++burst) {
        gsm_normal_burst(coded[burst], assignment->tsc, bits);
        memcpy(bts->release.burst_bits[burst], bits, sizeof bits);
        rf_gmsk_laurent_2sps_at_qs(
            radio, handset, bits,
            block_start_s + (uint64_t)burst *
                (uint64_t)(unsigned)radio->acquisition.rpf,
            radio->release_wave[burst]);
    }
    radio->release_wave_valid = 1;
    if (rf_ua_trace_take(obs))
        rf_trace_release_queue((unsigned long long)bts->release.seq,
                                 (unsigned long long)bts->release.ack_source_seq,
                                 bts->release.uplink_block_fn,
                                 bts->release.block_fn,
                                 (unsigned long long)bts->release.block_start_qs,
                                 (unsigned long long)bts->release.block_slot_end_qs,
                                 bts->release.tn, bts->release.subslot,
                                 bts->release.tsc, bts->release.arfcn,
                                 handset->sdcch_release_delay_frames,
                                 bts->release.l2, GSM_UA_L2_BYTES);
    return 1;
}

int rf_release_ack_admit(GsmBtsState *bts, CobbaRadio *radio,
                         CobbaObserverState *obs, int bts_on,
                         const GsmUlBlock *decoded)
{
    uint32_t delta;

    if (!bts || !radio || !decoded ||
        decoded->lapdm.kind != GSM_UL_LAPDM_RR ||
        decoded->lapdm.sapi != 0u ||
        !gsm_ua_rr_release_ack_valid(decoded->l2))
        return 0;
    if (bts->release.await_disc || bts->release.disc_ack_valid) {
        ++bts->release.duplicate_count;
        ++bts->release.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("RELEASE", "DISC-ACK-REPLAY");
        return 0;
    }
    if (!bts->release.delivered || !bts->release.history_valid ||
        !bts->release.ack_valid) {
        ++bts->release.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("RELEASE", "NO-RELEASE");
        return 0;
    }
    if (!rf_release_assignment_valid(bts, radio, bts_on, decoded)) {
        ++bts->release.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("RELEASE", "DISC-ACK-ASSIGNMENT");
        return 0;
    }
    delta = (decoded->meta.block_fn + GSM_UA_FN_MODULUS -
             bts->release.delivery_fn) % GSM_UA_FN_MODULUS;
    if (!delta || delta > GSM_UA_SDCCH8_PERIOD ||
        decoded->meta.source_seq == 0u ||
        decoded->meta.source_seq == bts->release.ack_source_seq) {
        ++bts->release.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_release_disc_ack_drop_stale(decoded->meta.block_fn,
                                                     bts->release.delivery_fn,
                                                     (unsigned long long)decoded->meta.source_seq);
        return 0;
    }

    /* This edge intentionally queues no downlink.  It only opens the one
     * physically sequenced DISC window; the following DISC owns the empty
     * network UA transaction. */
    bts->release.await_disc = GSM_BTS_RELEASE_DISC_GATE_RR;
    bts->release.disc_ack_valid = 1u;
    bts->release.disc_ack_source_seq = decoded->meta.source_seq;
    bts->release.disc_ack_block_fn = decoded->meta.block_fn;
    if (rf_ua_trace_take(obs))
        rf_trace_release_disc_ack((unsigned long long)decoded->meta.source_seq,
                                    decoded->meta.block_fn);
    return 1;
}

static int rf_mo_channel_release_frame_valid(const GsmBtsFacchDl *observed)
{
    if (!observed || !observed->delivered || !observed->history_valid ||
        observed->source != COBBA_RF_FACCH_DL_SOURCE_CALL ||
        observed->provenance != GSM_BTS_MO_CHANNEL_RELEASE_PROVENANCE ||
        !observed->source_seq || observed->cfg_epoch == 0u ||
        observed->assignment_generation == 0u ||
        observed->arfcn == 0u || observed->arfcn > 1023u ||
        observed->bsic >= 64u ||
        observed->channel_type != 1u || observed->tn >= 8u ||
        observed->subslot != 0u || observed->tsc >= 8u ||
        observed->block_fn >= GSM_UA_FN_MODULUS ||
        observed->delivery_fn >= GSM_UA_FN_MODULUS)
        return 0;
    /* GSM 04.08 Channel Release is the network SAPI-0 I-frame carrying
     * 06/0D/00.  N(S)/N(R), including the legal poll bit, remain transport
     * tuple fields and are deliberately not guessed here. */
    if (observed->l2[0] != 0x03u || (observed->l2[1] & 1u) != 0u ||
        observed->l2[2] != 0x0du || observed->l2[3] != 0x06u ||
        observed->l2[4] != 0x0du || observed->l2[5] != 0x00u)
        return 0;
    for (unsigned i = 6u; i < GSM_MO_CALL_FRAME_BYTES; ++i)
        if (observed->l2[i] != GSM_MO_CALL_FILL)
            return 0;
    return 1;
}

int rf_mo_channel_release_admit(GsmBtsState *bts,
                                const GsmBtsFacchDl *observed)
{
    if (!bts || !rf_mo_channel_release_frame_valid(observed))
        return 0;
    if (bts->release.await_disc || bts->release.disc_ack_valid) {
        ++bts->release.duplicate_count;
        ++bts->release.rejected_count;
        return 0;
    }
    /* Reuse the release ledger's already snapshotted tuple storage.  This is
     * an observed call-owned edge, not the generic RR 03/41/01 producer;
     * exact tuple and post-delivery FN checks below make stale state fail
     * closed while leaving MT/LU release admission unchanged. */
    bts->release.await_disc = GSM_BTS_RELEASE_DISC_GATE_MO;
    bts->release.disc_ack_valid = 1u;
    bts->release.disc_ack_source_seq = observed->source_seq;
    bts->release.disc_ack_block_fn = observed->delivery_fn;
    bts->release.cfg_epoch = observed->cfg_epoch;
    bts->release.assignment_generation = observed->assignment_generation;
    bts->release.native_config_epoch = 0u;
    bts->release.arfcn = observed->arfcn;
    bts->release.bsic = observed->bsic;
    bts->release.tn = observed->tn;
    bts->release.subslot = observed->subslot;
    bts->release.tsc = observed->tsc;
    return 1;
}

static int rf_mo_disc_assignment_valid(GsmBtsState *bts, CobbaRadio *radio,
                                       int bts_on,
                                       const GsmUlBlock *decoded)
{
    const GsmBtsRxAssignment *a = &radio->rx_assignment;
    return decoded && decoded->lapdm.kind == GSM_UL_LAPDM_DISC &&
           decoded->lapdm.sapi == 0u && bts_on &&
           bts->frozen && a->valid && a->locked && a->config_frozen &&
           a->channel_type == 1u && a->subslot == 0u && a->tn < 8u &&
           a->tsc < 8u && a->arfcn != 0u && a->arfcn <= 1023u &&
           a->bsic < 64u && a->config_epoch != 0u &&
           a->config_epoch == bts->epoch &&
           a->generation != 0u &&
           a->generation == bts->assignment_generation &&
           decoded->meta.block_fn < GSM_UA_FN_MODULUS &&
           decoded->meta.source_seq != 0u &&
           decoded->meta.cfg_epoch == a->generation &&
           decoded->meta.arfcn == a->arfcn && decoded->meta.bsic == a->bsic &&
           decoded->meta.tn == a->tn && decoded->meta.subslot == a->subslot &&
           decoded->meta.tsc == a->tsc;
}

int rf_disc_enqueue(GsmBtsState *bts, CobbaRadio *radio,
                    CobbaHandset *handset, CobbaObserverState *obs,
                    int bts_on, uint32_t bts_phase_qs,
                    const GsmUlBlock *decoded)
{
    const GsmBtsRxAssignment *assignment = &radio->rx_assignment;
    uint8_t coded[COBBA_RF_TX_LANES][114];
    uint8_t bits[148];
    uint8_t ua_l2[GSM_UA_L2_BYTES];
    uint32_t block_fn;
    uint32_t delta;
    uint64_t now_s;
    uint64_t block_start_s;
    uint64_t previous_seq;
    unsigned previous_requests;

    if (!decoded || decoded->lapdm.kind != GSM_UL_LAPDM_DISC ||
        decoded->lapdm.sapi != 0u || !gsm_ua_disc_valid(decoded->l2))
        return 0;
    if (!bts->release.await_disc || !bts->release.disc_ack_valid) {
        ++bts->disc.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("DISC", "NO-RELEASE-ACK");
        return 0;
    }
    if (bts->disc.pending || bts->disc.air_pending || bts->disc.delivered) {
        ++bts->disc.duplicate_count;
        ++bts->disc.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("DISC", "REPLAY");
        return 0;
    }
    if (!rf_disc_assignment_valid(bts, radio, bts_on, decoded) &&
        !(bts->release.await_disc == GSM_BTS_RELEASE_DISC_GATE_MO &&
          rf_mo_disc_assignment_valid(bts, radio, bts_on, decoded))) {
        ++bts->disc.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("DISC", "ASSIGNMENT");
        return 0;
    }
    if (bts->release.cfg_epoch != bts->epoch ||
        bts->release.assignment_generation != assignment->generation ||
        bts->release.arfcn != assignment->arfcn ||
        bts->release.bsic != assignment->bsic ||
        bts->release.tn != assignment->tn ||
        bts->release.subslot != assignment->subslot ||
        bts->release.tsc != assignment->tsc) {
        ++bts->disc.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("DISC", "TOKEN-TUPLE");
        return 0;
    }
    delta = (decoded->meta.block_fn + GSM_UA_FN_MODULUS -
             bts->release.disc_ack_block_fn) % GSM_UA_FN_MODULUS;
    if (!delta || delta > GSM_UA_SDCCH8_PERIOD ||
        decoded->meta.source_seq == 0u ||
        decoded->meta.source_seq == bts->release.disc_ack_source_seq) {
        ++bts->disc.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_disc_drop_stale(decoded->meta.block_fn,
                                       bts->release.disc_ack_block_fn,
                                       (unsigned long long)decoded->meta.source_seq);
        return 0;
    }
    if (!gsm_ua_build_disc_ua(ua_l2) ||
        !gsm_ua_next_sdcch8_block(decoded->meta.block_fn, &block_fn)) {
        ++bts->disc.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("DISC", "BUILD/FN");
        return 0;
    }
    now_s = cobba_rf_rach_scheduled_qs(bts, bts_phase_qs);
    /* L2 liveness (GSM 04.06 5.4.4: every DISC is answered by a UA): a
     * crossed SDCCH/8 opportunity advances to the next usable one instead
     * of dropping the mandated response.  At most two advances: +102fn of
     * lead dwarfs any service pipeline, and a still-crossed window keeps
     * the historical fail-closed reject below. */
    for (unsigned attempt = 0u; ; ++attempt) {
        if (rf_ua_target_air_qs(radio, decoded->meta.block_fn, block_fn,
                                assignment->tn, now_s, 0u, &block_start_s))
            break;
        ++bts->disc.missed_count;
        if (attempt >= 2u ||
            !gsm_ua_next_sdcch8_block_after(block_fn, &block_fn)) {
            ++bts->disc.rejected_count;
            if (rf_ua_trace_take(obs))
                rf_trace_disc_drop_late(decoded->meta.block_fn, block_fn,
                                          (unsigned long long)now_s);
            return 0;
        }
    }

    previous_seq = bts->disc.seq;
    previous_requests = bts->disc.request_count;
    memset(&bts->disc, 0, sizeof bts->disc);
    bts->disc.seq = previous_seq + 1u;
    if (!bts->disc.seq)
        bts->disc.seq = 1u;
    bts->disc.request_count = previous_requests + 1u;
    bts->disc.pending = 1u;
    bts->disc.wave_valid = 1u;
    memcpy(bts->disc.l2, ua_l2, sizeof bts->disc.l2);
    bts->disc.source_seq = decoded->meta.source_seq;
    bts->disc.release_ack_source_seq = bts->release.disc_ack_source_seq;
    bts->disc.cfg_epoch = bts->epoch;
    bts->disc.assignment_generation = assignment->generation;
    bts->disc.native_config_epoch = 0u;
    bts->disc.uplink_block_fn = decoded->meta.block_fn;
    bts->disc.block_fn = block_fn;
    bts->disc.delivery_fn = (block_fn + 3u) % GSM_UA_FN_MODULUS;
    bts->disc.block_start_qs = block_start_s;
    bts->disc.block_active_end_qs = block_start_s +
        3u * (uint64_t)(unsigned)radio->acquisition.rpf + RF_GMSK_WAVE_QS;
    bts->disc.block_slot_end_qs = bts->disc.block_active_end_qs;
    bts->disc.bsic = assignment->bsic;
    bts->disc.tn = assignment->tn;
    bts->disc.subslot = assignment->subslot;
    bts->disc.tsc = assignment->tsc;
    bts->disc.arfcn = assignment->arfcn;
    radio->disc_trace_burst_mask = 0u;

    gsm_bcch_encode(bts->disc.l2, coded);
    for (unsigned burst = 0; burst < COBBA_RF_TX_LANES; ++burst) {
        gsm_normal_burst(coded[burst], assignment->tsc, bits);
        memcpy(bts->disc.burst_bits[burst], bits, sizeof bits);
        rf_gmsk_laurent_2sps_at_qs(
            radio, handset, bits,
            block_start_s + (uint64_t)burst *
                (uint64_t)(unsigned)radio->acquisition.rpf,
            radio->disc_wave[burst]);
    }
    radio->disc_wave_valid = 1;
    bts->release.await_disc = 0u;
    if (rf_ua_trace_take(obs))
        rf_trace_disc_queue((unsigned long long)bts->disc.seq,
                              (unsigned long long)bts->disc.source_seq,
                              (unsigned long long)bts->disc.release_ack_source_seq,
                              bts->disc.uplink_block_fn, bts->disc.block_fn,
                              (unsigned long long)bts->disc.block_start_qs,
                              (unsigned long long)bts->disc.block_slot_end_qs,
                              bts->disc.tn, bts->disc.subslot, bts->disc.tsc,
                              bts->disc.arfcn,
                              bts->disc.l2, GSM_UA_L2_BYTES);
    return 1;
}
