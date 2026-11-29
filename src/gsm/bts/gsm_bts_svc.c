/* AGCH + dedicated services (refactor Phase 9.11n).
 * AGCH enqueue/service, UA/LU-accept/release/DISC services, FACCH-DL
 * staged service/service/consume. Cross-file helpers arrive via
 * gsm/radio/radio_ports.h and harness/rf_trace.h for diagnostics. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm_bts_disc_teardown.h"
#include "gsm/l1/gsm_agch.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_owner.h"
#include "gsm/radio/radio_ports.h"
#include "harness/rf_trace.h"

/* Cross-file helpers arrive via gsm/radio/radio_ports.h above. */
static int rf_service_assignment_matches(const GsmBtsState *bts,
                                         const GsmBtsRxAssignment *a,
                                         unsigned cfg_epoch,
                                         unsigned generation,
                                         uint16_t arfcn, uint8_t bsic,
                                         uint8_t tn, uint8_t subslot,
                                         uint8_t tsc)
{
    return bts && bts->assignment_generation != 0u &&
           a && a->valid && a->locked && a->config_frozen &&
           cfg_epoch != 0u && generation != 0u &&
           a->config_epoch == cfg_epoch && a->generation == generation &&
           a->generation == bts->assignment_generation &&
           a->arfcn == arfcn && a->bsic == bsic && a->tn == tn &&
           a->subslot == subslot && a->tsc == tsc;
}

int rf_agch_enqueue(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, int bts_locked,
                           uint32_t bts_phase_qs, uint32_t bts_lock_fn, uint64_t bts_lock_read, uint64_t source_seq, uint8_t ra,
                           uint32_t rach_fn, uint32_t request_ref_fn,
                           uint8_t bsic)
{
    GsmAgchAssignment assignment;
    GsmBtsRxAssignment pending_assignment;
    uint8_t coded[GSM_AGCH_BURSTS][114];
    uint8_t bits[GSM_AGCH_BURST_BITS];
    uint32_t block_fn;
    uint64_t now_s, block_start_s;
    unsigned block_index;

    /* Diagnostic unanswered-access policy: the handset's RACH has already
     * been decoded normally, but this BTS declines to emit an Immediate
     * Assignment.  Keep this before IA construction so no assignment tuple,
     * receiver state, or SDCCH resource can be created as a side effect. */
    if (handset->no_sdcch_assign) {
        if (handset->no_sdcch_suppressed < 32u) {
            rf_trace_no_sdcch_assign((unsigned long long)source_seq,
                                       rach_fn, ra, bsic);
            ++handset->no_sdcch_suppressed;
        }
        return 0;
    }

    /* No bts_locked permission here either (see p27_tx_at): the decoded
     * RACH already proves a synced camped handset.  Gating the grant on
     * the RX lock drops every IA a scanning dual-band phone earns between
     * SCH handoffs.  (Lock state is still reported to the reject ledger
     * by the callers that keep it.) */
    (void)bts_locked;
    if (rf_dedicated_link_established(bts, radio)) {
        bts->agch.duplicate_count++;
        if (rf_agch_trace_take(obs))
            rf_trace_agch_reject_dedicated((unsigned long long)source_seq,
                                                 rach_fn, ra, bsic,
                                                 radio->rx_assignment.generation,
                                                 (unsigned long long)bts->ua.source_seq);
        return 0;
    }
    if (bts->agch.pending || bts->agch.air_pending) {
        bts->agch.duplicate_count++;
        if (rf_agch_trace_take(obs))
            rf_trace_agch_reject_pending((unsigned long long)source_seq,
                                           (unsigned long long)bts->agch.seq);
        return 0;
    }
    if (rf_agch_same_event(bts, source_seq, ra, rach_fn, bsic)) {
        bts->agch.duplicate_count++;
        if (rf_agch_trace_take(obs))
            rf_trace_agch_reject("DUPLICATE",
                                 (unsigned long long)source_seq,
                                 rach_fn, ra, bsic);
        return 0;
    }

    assignment.tn = bts->cfg.agch_tn;
    assignment.subslot = bts->cfg.agch_subslot;
    assignment.tsc = bts->cfg.agch_tsc;
    assignment.arfcn = bts->cfg.agch_arfcn;
    /* Cell-relative grant: the frozen slot shape on the installed lab
     * carrier (single-band labs camp on their profile carrier). The
     * carrier itself was admitted by the install gate; bts->cfg carries
     * the blessed values. */
    /* TS 44.018 3.3.1.1.3.1 uses the frame in which the BTS received
     * CHANNEL REQUEST. The rach_fn argument anchors CCCH placement. */
    if (gsm_agch_build_immediate_assignment_on_cell(ra, request_ref_fn,
                                            &assignment,
                                            bts->cfg.arfcn,
                                            bts->agch.l2) != GSM_AGCH_OK) {
        bts->agch.invalid_lock_count++;
        if (rf_agch_trace_take(obs))
            rf_trace_agch_reject_assignment(assignment.tn,
                                                assignment.subslot,
                                                assignment.tsc,
                                                assignment.arfcn);
        return 0;
    }
    /* Parse/store the exact generated IA now, but keep it inert until the
     * native AGCH air record reaches its delivery boundary.  The AGCH
     * fixture fields above are only inputs to the network encoder; receiver
     * activation is driven by this serialized IA, never by those aliases. */
    if (!rf_bts_parse_ia(bts, bts->agch.l2, GSM_AGCH_L2_BYTES, bsic,
                         &pending_assignment)) {
        bts->agch.invalid_lock_count++;
        if (rf_agch_trace_take(obs))
            rf_trace_agch_reject("IA-PARSE",
                                 (unsigned long long)source_seq,
                                 rach_fn, ra, bsic);
        return 0;
    }

    if (gsm_agch_next_ccch_block(rach_fn, &block_fn, &block_index) !=
        GSM_AGCH_OK)
        return 0;
    now_s = cobba_rf_rach_scheduled_qs(bts, bts_phase_qs);
    block_start_s = (uint64_t)block_fn * (uint64_t)(unsigned)radio->acquisition.rpf;
    /* A sparse host service may observe a successful RACH after the first
     * candidate has already passed.  Advance the immutable CCCH calendar to
     * the next strictly-future block; never fit the assignment to host time. */
    while (block_start_s <= now_s) {
        uint32_t next_fn;
        if (gsm_agch_next_ccch_block(block_fn, &next_fn, &block_index) !=
            GSM_AGCH_OK)
            return 0;
        block_fn = next_fn;
        block_start_s = (uint64_t)block_fn * (uint64_t)(unsigned)radio->acquisition.rpf;
    }

    gsm_bcch_encode(bts->agch.l2, coded);
    for (unsigned b = 0; b < GSM_AGCH_BURSTS; b++) {
        gsm_normal_burst(coded[b], assignment.tsc, bits);
        memcpy(bts->agch.burst_bits[b], bits, sizeof bits);
        rf_gmsk_laurent_2sps(radio, handset, bits, radio->agch_wave[b]);
    }
    radio->agch_wave_valid = 1;
    bts->agch.pending = 1;
    bts->agch.air_pending = 0;
    bts->agch.request_count++;
    bts->agch.seq = ++bts->agch.seq_next;
    bts->agch.source_seq = source_seq;
    bts->agch.cfg_epoch = bts->epoch;
    bts->agch.rach_fn = rach_fn;
    bts->agch.block_fn = block_fn;
    bts->agch.block_start_qs = block_start_s;
    bts->agch.block_active_end_qs = block_start_s +
        3u * (uint64_t)(unsigned)radio->acquisition.rpf + RF_GMSK_WAVE_QS;
    bts->agch.block_slot_end_qs = bts->agch.block_active_end_qs;
    bts->agch.ra = ra;
    bts->agch.bsic = bsic;
    bts->agch.ts = 0u;
    bts->agch.assignment_tn = assignment.tn;
    bts->agch.assignment_subslot = assignment.subslot;
    bts->agch.assignment_tsc = assignment.tsc;
    bts->agch.assignment_arfcn = assignment.arfcn;
    pending_assignment.source_seq = source_seq;
    pending_assignment.transaction_seq = bts->agch.seq;
    pending_assignment.block_fn = block_fn;
    pending_assignment.delivery_fn = block_fn + 3u;
    bts->agch.staged_assignment = pending_assignment;
    bts->agch.staged_valid = 1;
    bts->agch.assignment_pending = 1u;
    bts->agch.assignment_activated = 0u;
    bts->agch.assignment_rejected = 0u;
    obs->agch_trace_burst_mask = 0u;
    rf_sch_provenance_correlate(bts, obs, bts_locked, bts_phase_qs, bts_lock_fn, bts_lock_read, "AGCH-QUEUE", rach_fn,
                                (uint32_t)(block_start_s % (uint64_t)(unsigned)radio->acquisition.rpf),
                                block_start_s, block_fn);
    rf_agch_trace_l2(bts, obs, "QUEUE");
    return 1;
}

static void rf_agch_service_inner(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t emit_qs, int sync_pending, int release_resync, uint64_t prev_s, uint64_t now_s, int have_prev)
{
    if (!bts->agch.pending && !bts->agch.air_pending)
        return;
    /* No bts_locked permission here either (see p27_tx_at): the queued IA
     * already proves a decoded RACH from a synced camped handset.  Vetoing
     * delivery on the RX lock drops every grant a scanning dual-band phone
     * earns between SCH handoffs.  The config-epoch check stays: a stale
     * cell configuration must still invalidate the grant. */
    (void)bts_locked;
    if (bts->agch.cfg_epoch != bts->epoch) {
        if (rf_agch_trace_take(obs))
            rf_trace_agch_reject_lock_lost((unsigned long long)bts->agch.seq,
                                                 bts->agch.cfg_epoch,
                                                 bts->epoch);
        bts->agch.invalid_lock_count++;
        rf_agch_invalidate(bts, radio, handset, obs, bts_on, bts_locked, emit_qs, sync_pending, release_resync, 1u);
        return;
    }

    if (bts->agch.pending) {
        if (now_s >= bts->agch.block_start_qs) {
            if (have_prev && prev_s < bts->agch.block_start_qs) {
                memcpy(radio->agch_history_wave, radio->agch_wave,
                       sizeof radio->agch_history_wave);
                radio->agch_history_valid = 1;
                radio->agch_history_fn = bts->agch.block_fn;
                radio->agch_history_epoch = bts->agch.cfg_epoch;
                bts->agch.pending = 0;
                bts->agch.air_pending = 1;
                bts->agch.emitted++;
                if (rf_agch_trace_take(obs))
                    rf_trace_agch_emit((unsigned long long)bts->agch.seq,
                                         bts->agch.block_fn,
                                         (unsigned long long)bts->agch.block_start_qs,
                                         (unsigned long long)bts->agch.block_slot_end_qs,
                                         GSM_AGCH_BURSTS);
            } else {
                if (rf_agch_trace_take(obs))
                    rf_trace_agch_reject_missed((unsigned long long)bts->agch.seq,
                                                    bts->agch.block_fn,
                                                    (unsigned long long)prev_s,
                                                    (unsigned long long)now_s);
                bts->agch.pending = 0;
                bts->agch.missed_count++;
                bts->agch.assignment_pending = 0u;
                bts->agch.assignment_rejected++;
                rf_agch_pending_assignment_clear(bts);
                radio->agch_wave_valid = 0;
            }
        }
    }

    if (bts->agch.air_pending && have_prev &&
        prev_s < bts->agch.block_slot_end_qs &&
        bts->agch.block_slot_end_qs <= now_s) {
        int assignment_activated;

        bts->agch.delivery_fn = bts->agch.block_fn + 3u;
        assignment_activated = rf_agch_activate_pending_assignment(bts, radio, handset, obs);
        bts->agch.air_pending = 0;
        bts->agch.delivered++;
        rf_p1_generation_bump(radio);
        bts->agch.assignment_pending = 0u;
        bts->agch.assignment_activated = assignment_activated ? 1u : 0u;
        if (!assignment_activated)
            bts->agch.assignment_rejected++;
        if (bts->agch_done_count < GSM_BTS_DONE_RING_CAPACITY) {
            unsigned w = (bts->agch_done_head + bts->agch_done_count) %
                         GSM_BTS_DONE_RING_CAPACITY;
            bts->agch_done_ring[w] = bts->agch;
            ++bts->agch_done_count;
        } else {
            ++bts->agch_done_dropped;
        }
        radio->agch_wave_valid = 0;
        if (rf_agch_trace_take(obs))
            rf_trace_agch_delivery((unsigned long long)bts->agch.seq,
                                       bts->agch.block_fn,
                                       bts->agch.delivery_fn,
                                       assignment_activated);
    }
}

void rf_agch_service_ctx(const GsmRfRachServiceContext *ctx,
                         uint64_t prev_s, uint64_t now_s, int have_prev)
{
    if (ctx)
        rf_agch_service_inner(ctx->bts, ctx->radio, ctx->handset, ctx->obs,
                              *ctx->bts_on, *ctx->bts_locked,
                              *ctx->bts_emit_qs, *ctx->ctsi_sync_pending,
                              *ctx->ctsi_release_resync, prev_s, now_s,
                              have_prev);
}

void rf_agch_service(GsmBtsState *bts, CobbaRadio *radio,
                     CobbaHandset *handset, CobbaObserverState *obs,
                     int bts_on, int bts_locked, uint64_t emit_qs,
                     int sync_pending, int release_resync, uint64_t prev_s,
                     uint64_t now_s, int have_prev)
{
    rf_agch_service_inner(bts, radio, handset, obs, bts_on, bts_locked,
                          emit_qs, sync_pending, release_resync, prev_s,
                          now_s, have_prev);
}

void rf_ua_service(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, uint64_t prev_s, uint64_t now_s, int have_prev)
{
    int emitted_now = 0;

    if (!bts->ua.pending && !bts->ua.air_pending)
        return;
    if (!bts_on || !bts->frozen || bts->cfg.bsic > 0x3fu ||
        bts->ua.cfg_epoch != bts->epoch ||
        !rf_service_assignment_matches(bts, &radio->rx_assignment,
                                       bts->ua.cfg_epoch,
                                       bts->ua.assignment_generation,
                                       bts->ua.arfcn, bts->ua.bsic,
                                       bts->ua.tn, bts->ua.subslot,
                                       bts->ua.tsc)) {
        ++bts->ua.rejected_count;
        rf_ua_invalidate(bts, radio, obs, 1u);
        return;
    }

    if (bts->ua.pending && now_s >= bts->ua.block_start_qs) {
        /* A sparse service may cross both the start and the end of the
         * assigned block in one interval.  That is a missed physical edge,
         * not permission to emit retroactively at the next observation. */
        if (have_prev && prev_s < bts->ua.block_start_qs &&
            now_s < bts->ua.block_slot_end_qs) {
            emitted_now = rf_ua_activate(bts, radio, obs, bts->ua.block_start_qs, "service");
            if (!emitted_now)
                rf_ua_drop_pending(bts, radio, obs, "ARM-FAILED", prev_s, now_s);
        } else {
            const char *reason = (have_prev &&
                                  prev_s < bts->ua.block_start_qs)
                                     ? "LATE-CROSSING"
                                     : "MISSED-CROSSING";
            rf_ua_drop_pending(bts, radio, obs, reason, prev_s, now_s);
        }
    }

    /* Do not complete a response in the same service call which emitted it;
     * the next immutable timeline crossing owns delivery. */
    if (bts->ua.air_pending && !emitted_now && have_prev &&
        prev_s < bts->ua.block_slot_end_qs &&
        bts->ua.block_slot_end_qs <= now_s) {
        bts->ua.air_pending = 0;
        bts->ua.delivered++;
        rf_p1_generation_bump(radio);
        if (rf_ua_trace_take(obs))
            rf_trace_service_complete("UA", (unsigned long long)bts->ua.seq,
                                          bts->ua.block_fn,
                                          bts->ua.delivery_fn);
    }
}

void rf_facch_dl_staged_service(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t now_qs)
{
    GsmBtsFacchDlState *staged = &bts->facch_dl_staged;

    if (!bts->facch_dl_staged_promoted || !staged->valid ||
        !staged->pub.pending)
        return;
    if (!rf_facch_dl_state_assignment_ok(&radio->rx_assignment, &radio->native_channel,
            cobba_rf_rach_lock_valid(bts, bts_on, bts_locked), staged)) {
        ++bts->facch_dl.pub.rejected_count;
        ++bts->facch_dl.pub.invalidated_count;
        memset(staged, 0, sizeof *staged);
        bts->facch_dl_staged_promoted = 0u;
        return;
    }
    if (now_qs < staged->pub.block_start_qs)
        return;
    if (now_qs >= staged->pub.block_start_qs + RF_NORMAL_BURST_END_QS) {
        ++bts->facch_dl.pub.missed_count;
        ++bts->facch_dl.pub.rejected_count;
        ++bts->facch_dl.pub.invalidated_count;
        memset(staged, 0, sizeof *staged);
        bts->facch_dl_staged_promoted = 0u;
        return;
    }
    staged->pub.pending = 0u;
    staged->pub.air_pending = 1u;
    ++staged->pub.emitted;
    if (rf_ua_trace_take(obs))
        rf_trace_facch_dl_arm_staged((unsigned long long)staged->pub.seq,
                                     staged->pub.block_fn,
                                     (unsigned long long)staged->pub.block_start_qs,
                                     (unsigned long long)staged->pub.block_active_end_qs);
}

static void rf_facch_dl_service_inner(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t now_qs)
{
    GsmBtsFacchDlState *s = &bts->facch_dl;
    const GsmBtsRxAssignment *a = &radio->rx_assignment;

    if (!s->valid || (!s->pub.pending && !s->pub.air_pending))
        return;
    if (s->pub.source == COBBA_RF_FACCH_DL_SOURCE_UA &&
        (s->pub.provenance & COBBA_RF_FACCH_DL_TARGET_FLAG) != 0u) {
        GsmBtsRxAssignment target = {0};
        CobbaRfTxTargetStamp cookie = radio->target.lanes.target;
        unsigned reason = COBBA_RF_TX_REASON_ASSIGNMENT_STALE;

        if (cookie.valid && rf_traffic_assignment_match(
                &bts->traffic_assignment, a, bts->epoch,
                cookie.logical_channel, cookie.channel_type, cookie.tn,
                cookie.arfcn, cookie.native_config_epoch, &target, &reason)) {
            target.generation = cookie.serving_generation;
            target.config_epoch = cookie.serving_config_epoch;
            target.native_config_epoch = cookie.native_config_epoch;
        }
        /* The target seam validates the frozen tuple and both cookie sequence
         * values; a failed ledger match drops the stale transaction. */
        (void)rf_facch_dl_target_service(
            bts, radio, obs, bts_on, bts_locked, now_qs, &target, &cookie);
        return;
    }
    if (!cobba_rf_rach_lock_valid(bts, bts_on, bts_locked) ||
        s->pub.cfg_epoch != bts->epoch ||
        !rf_service_assignment_matches(bts, a, s->pub.cfg_epoch,
                                       s->pub.assignment_generation,
                                       s->pub.arfcn, s->pub.bsic,
                                       s->pub.tn, s->pub.subslot,
                                       s->pub.tsc) ||
        a->channel_type != 1u || a->subslot != 0u) {
        ++s->pub.rejected_count;
        rf_facch_dl_invalidate(bts, radio, obs, 1u);
        return;
    }

    if (s->pub.pending && now_qs >= s->pub.block_start_qs) {
        uint64_t first_end = s->pub.block_start_qs +
                             RF_NORMAL_BURST_END_QS;
        /* The first physical burst is the activation edge.  A host service
         * first observed in a later gap/burst has already missed part of the
         * FACCH diagonal and may not retime it. */
        if (now_qs < first_end) {
            s->pub.pending = 0u;
            s->pub.air_pending = 1u;
            ++s->pub.emitted;
            /* Promotion is an identity decision, not a late queue attempt.
             * The staged waveform and absolute timing were fixed when the
             * predecessor was queued.  Revalidate the frozen tuple at this
             * activation edge; completion merely rotates storage. */
            if (bts->facch_dl_staged.valid) {
                int diagonal_ok = 1;

                for (unsigned burst = 0; burst < 4u; ++burst)
                    diagonal_ok &=
                        bts->facch_dl_staged.pub.burst_fn[burst] ==
                        s->pub.burst_fn[burst + 4u];
                if (diagonal_ok && rf_facch_dl_state_assignment_ok(&radio->rx_assignment, &radio->native_channel,
            cobba_rf_rach_lock_valid(bts, bts_on, bts_locked),  &bts->facch_dl_staged)) {
                    bts->facch_dl_staged_promoted = 1u;
                    if (rf_ua_trace_take(obs))
                        rf_trace_facch_dl_promote_staged(
                            (unsigned long long)
                                bts->facch_dl_staged.pub.seq,
                            (unsigned long long)s->pub.seq,
                            bts->facch_dl_staged.pub.block_fn,
                            (unsigned long long)
                                bts->facch_dl_staged.pub.block_start_qs);
                } else {
                    ++s->pub.rejected_count;
                    ++s->pub.invalidated_count;
                    memset(&bts->facch_dl_staged, 0,
                           sizeof bts->facch_dl_staged);
                    bts->facch_dl_staged_promoted = 0u;
                }
            }
            if (rf_ua_trace_take(obs))
                rf_trace_facch_dl_arm((unsigned long long)s->pub.seq,
                                      s->pub.source, s->pub.block_fn,
                                      (unsigned long long)s->pub.block_start_qs,
                                      (unsigned long long)s->pub.block_active_end_qs);
        } else {
            s->pub.pending = 0u;
            s->wave_valid = 0u;
            ++s->pub.missed_count;
            ++s->pub.rejected_count;
            if (bts->facch_dl_staged.valid) {
                ++s->pub.invalidated_count;
                memset(&bts->facch_dl_staged, 0,
                       sizeof bts->facch_dl_staged);
                bts->facch_dl_staged_promoted = 0u;
            }
            return;
        }
    }
    if (s->pub.air_pending && now_qs >= s->pub.block_active_end_qs) {
        if (rf_facch_dl_publish_complete(bts, radio, obs, s, now_qs,
                                         "BTS-TIMELINE"))
            rf_disc_teardown_fire_deferred(bts, radio, obs, bts_on,
                                           bts_locked, now_qs);
        if (bts->facch_dl_staged_promoted &&
            bts->facch_dl_staged.valid) {
            GsmBtsFacchDlState next = bts->facch_dl_staged;
            GsmBtsFacchDl counters = s->pub;

            next.pub.emitted += counters.emitted;
            next.pub.delivered += counters.delivered;
            next.pub.request_count += counters.request_count;
            next.pub.duplicate_count += counters.duplicate_count;
            next.pub.rejected_count += counters.rejected_count;
            next.pub.invalidated_count += counters.invalidated_count;
            next.pub.missed_count += counters.missed_count;
            next.history = s->pub;
            memcpy(next.history_wave, s->wave,
                   sizeof next.history_wave);
            next.history_wave_valid = s->wave_valid ? 1u : 0u;
            next.pub.history_valid = next.history_wave_valid;
            *s = next;
            memset(&bts->facch_dl_staged, 0,
                   sizeof bts->facch_dl_staged);
            bts->facch_dl_staged_promoted = 0u;
            if (rf_ua_trace_take(obs))
                rf_trace_facch_dl_rotate((unsigned long long)s->pub.seq,
                                         s->pub.block_fn,
                                         (unsigned long long)s->pub.block_start_qs);
            /* The precomputed successor may start at this exact immutable
             * edge.  Service it now without recomputing or retiming it. */
            rf_facch_dl_service_inner(bts, radio, obs, bts_on, bts_locked,
                                      now_qs);
        }
    }
    rf_facch_dl_staged_service(bts, radio, obs, bts_on, bts_locked, now_qs);
}

void rf_facch_dl_service_ctx(const GsmRfRachServiceContext *ctx,
                             uint64_t now_qs)
{
    if (ctx)
        rf_facch_dl_service_inner(ctx->bts, ctx->radio, ctx->obs,
                                  *ctx->bts_on, *ctx->bts_locked, now_qs);
}

void rf_facch_dl_service(GsmBtsState *bts, CobbaRadio *radio,
                         CobbaObserverState *obs, int bts_on,
                         int bts_locked, uint64_t now_qs)
{
    rf_facch_dl_service_inner(bts, radio, obs, bts_on, bts_locked, now_qs);
}

void rf_lu_accept_service(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, uint64_t prev_s, uint64_t now_s,
                                 int have_prev)
{
    int emitted_now = 0;

    if (!bts->lu_accept.pending && !bts->lu_accept.air_pending)
        return;
    if (!bts_on || !bts->frozen || bts->cfg.bsic > 0x3fu ||
        bts->lu_accept.cfg_epoch != bts->epoch ||
        !rf_service_assignment_matches(bts, &radio->rx_assignment,
                                       bts->lu_accept.cfg_epoch,
                                       bts->lu_accept.assignment_generation,
                                       bts->lu_accept.arfcn,
                                       bts->lu_accept.bsic,
                                       bts->lu_accept.tn,
                                       bts->lu_accept.subslot,
                                       bts->lu_accept.tsc)) {
        ++bts->lu_accept.rejected_count;
        rf_lu_accept_invalidate(bts, radio, obs, 1u);
        return;
    }

    if (bts->lu_accept.pending && now_s >= bts->lu_accept.block_start_qs) {
        if (have_prev && prev_s < bts->lu_accept.block_start_qs &&
            now_s < bts->lu_accept.block_slot_end_qs) {
            emitted_now = rf_lu_accept_activate(bts, radio, obs, bts->lu_accept.block_start_qs,
                                                "service");
            if (!emitted_now)
                rf_lu_accept_drop_pending(bts, radio, obs, "ARM-FAILED", prev_s, now_s);
        } else {
            const char *reason = (have_prev &&
                                  prev_s < bts->lu_accept.block_start_qs)
                                     ? "LATE-CROSSING"
                                     : "MISSED-CROSSING";
            rf_lu_accept_drop_pending(bts, radio, obs, reason, prev_s, now_s);
        }
    }

    if (bts->lu_accept.air_pending && !emitted_now && have_prev &&
        prev_s < bts->lu_accept.block_slot_end_qs &&
        bts->lu_accept.block_slot_end_qs <= now_s) {
        bts->lu_accept.air_pending = 0;
        bts->lu_accept.delivered++;
        if (rf_ua_trace_take(obs))
            rf_trace_service_complete("LU",
                                      (unsigned long long)bts->lu_accept.seq,
                                      bts->lu_accept.block_fn,
                                      bts->lu_accept.delivery_fn);
    }
}

void rf_release_service(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, uint64_t prev_s, uint64_t now_s,
                               int have_prev)
{
    int emitted_now = 0;

    if (!bts->release.pending && !bts->release.air_pending)
        return;
    if (!bts_on || !bts->frozen ||
        bts->release.cfg_epoch != bts->epoch ||
        !rf_service_assignment_matches(bts, &radio->rx_assignment,
                                       bts->release.cfg_epoch,
                                       bts->release.assignment_generation,
                                       bts->release.arfcn,
                                       bts->release.bsic, bts->release.tn,
                                       bts->release.subslot,
                                       bts->release.tsc)) {
        ++bts->release.rejected_count;
        rf_release_invalidate(bts, radio, obs, 1u);
        return;
    }

    if (bts->release.pending && now_s >= bts->release.block_start_qs) {
        if (have_prev && prev_s < bts->release.block_start_qs &&
            now_s < bts->release.block_slot_end_qs) {
            emitted_now = rf_release_activate(bts, radio, obs, bts->release.block_start_qs,
                                               "service");
            if (!emitted_now)
                rf_release_drop_pending(bts, radio, obs, "ARM-FAILED", prev_s, now_s);
        } else {
            const char *reason = (have_prev &&
                                  prev_s < bts->release.block_start_qs)
                                     ? "LATE-CROSSING"
                                     : "MISSED-CROSSING";
            rf_release_drop_pending(bts, radio, obs, reason, prev_s, now_s);
        }
    }

    if (bts->release.air_pending && !emitted_now && have_prev &&
        prev_s < bts->release.block_slot_end_qs &&
        bts->release.block_slot_end_qs <= now_s) {
        bts->release.air_pending = 0;
        bts->release.delivered++;
        if (rf_ua_trace_take(obs))
            rf_trace_service_complete("RELEASE",
                                      (unsigned long long)bts->release.seq,
                                      bts->release.block_fn,
                                      bts->release.delivery_fn);
    }
}

void rf_disc_service(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t prev_s, uint64_t now_s,
                            int have_prev)
{
    int emitted_now = 0;

    if (!bts->disc.pending && !bts->disc.air_pending)
        return;
    if (!bts_on || !bts->frozen ||
        bts->disc.cfg_epoch != bts->epoch ||
        !rf_service_assignment_matches(bts, &radio->rx_assignment,
                                       bts->disc.cfg_epoch,
                                       bts->disc.assignment_generation,
                                       bts->disc.arfcn, bts->disc.bsic,
                                       bts->disc.tn, bts->disc.subslot,
                                       bts->disc.tsc)) {
        ++bts->disc.rejected_count;
        rf_disc_invalidate(bts, radio, obs, 1u);
        rf_disc_mo_deferred_teardown(bts, radio, obs, bts_on, bts_locked,
                                     now_s, 0);
        return;
    }

    if (bts->disc.pending && now_s >= bts->disc.block_start_qs) {
        if (have_prev && prev_s < bts->disc.block_start_qs &&
            now_s < bts->disc.block_slot_end_qs) {
            emitted_now = rf_disc_activate(bts, radio, obs, bts->disc.block_start_qs,
                                           "service");
            if (!emitted_now)
                rf_disc_drop_pending(bts, radio, obs, "ARM-FAILED", prev_s, now_s);
        } else {
            const char *reason = (have_prev &&
                                  prev_s < bts->disc.block_start_qs)
                                     ? "LATE-CROSSING"
                                     : "MISSED-CROSSING";
            rf_disc_drop_pending(bts, radio, obs, reason, prev_s, now_s);
        }
        if (!bts->disc.pending && !bts->disc.air_pending)
            rf_disc_mo_deferred_teardown(bts, radio, obs, bts_on,
                                         bts_locked, now_s, 0);
    }

    if (bts->disc.air_pending && !emitted_now && have_prev &&
        prev_s < bts->disc.block_slot_end_qs &&
        bts->disc.block_slot_end_qs <= now_s) {
        bts->disc.air_pending = 0;
        bts->disc.delivered++;
        if (rf_ua_trace_take(obs))
            rf_trace_service_complete("DISC",
                                      (unsigned long long)bts->disc.seq,
                                      bts->disc.block_fn,
                                      bts->disc.delivery_fn);
        rf_disc_complete_teardown(bts, radio, obs, bts_on, bts_locked,
                                  now_s);
    }
}

/* Phase 9.8w: SACCH-DL service BTS-owned since 9.11n. */
void rf_sacch_dl_invalidate(GsmBtsState *bts, unsigned count);

void rf_sacch_dl_service(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t now_qs)
{
    GsmBtsSacchDlState *t = &bts->sacch_dl;
    const GsmBtsRxAssignment *a = &radio->rx_assignment;

    if (!t->valid)
        return;
    if (!bts_on || !bts_locked || !bts->frozen ||
        t->pub.cfg_epoch != bts->epoch ||
        !rf_service_assignment_matches(bts, a, t->pub.cfg_epoch,
                                       t->pub.assignment_generation,
                                       t->pub.arfcn, t->pub.bsic,
                                       t->pub.tn, t->pub.subslot,
                                       t->pub.tsc) ||
        a->channel_type != 1u || a->subslot != 0u) {
        ++t->pub.rejected_count;
        rf_sacch_dl_invalidate(bts, 1u);
        return;
    }
    if (t->pub.pending && now_qs >= t->pub.block_start_qs) {
        uint64_t first_end = t->pub.block_start_qs + RF_NORMAL_BURST_END_QS;
        if (now_qs < first_end) {
            t->pub.pending = 0u;
            t->pub.air_pending = 1u;
            ++t->pub.emitted;
            if (rf_ua_trace_take(obs))
                rf_trace_sacch_dl_arm((unsigned long long)t->pub.seq,
                                      t->pub.block_fn,
                                      (unsigned long long)now_qs,
                                      (unsigned long long)t->pub.capture_deadline_qs);
        } else {
            t->pub.pending = 0u;
            t->wave_valid = 0u;
            ++t->pub.missed_count;
            ++t->pub.rejected_count;
            if (rf_ua_trace_take(obs))
                rf_trace_sacch_dl_drop_late_arm((unsigned long long)t->pub.seq,
                                                t->pub.block_fn,
                                                (unsigned long long)now_qs,
                                                (unsigned long long)first_end);
            return;
        }
    }
    if (t->pub.air_pending && now_qs >= t->pub.capture_deadline_qs) {
        t->pub.air_pending = 0u;
        /* The BTS knows when its scheduled transmission has completed.
         * The receiver's sample mask is available to the trace only. */
        ++t->pub.delivered;
        rf_p1_generation_bump(radio);
        if (rf_ua_trace_take(obs))
            rf_trace_sacch_dl_complete((unsigned long long)t->pub.seq,
                                       t->pub.block_fn,
                                       t->pub.sampled_burst_mask,
                                       (unsigned long long)now_qs);
    }
}

/* Phase 9.9b: assignment-invalidate-state BTS-owned since 9.11n. */

uint64_t rf_bts_assignment_invalidate_state(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t emit_qs, int sync_pending, int release_resync)
{
    uint64_t generation = radio->rx_assignment.generation;
    int had_assignment = radio->rx_assignment.valid != 0;
    rf_sdcch_dl_invalidate(bts);
    rf_traffic_assignment_invalidate(&bts->traffic_assignment);
    /* Any queued handset-facing blocks belong to the old assignment epoch. */
    rf_p1_ul_queue_reset(radio);

    if (!obs->norelease_test) {
        memset(&radio->rx_assignment, 0, sizeof radio->rx_assignment);
        /* A capture latched under the old assignment is no longer a valid
         * peripheral receive window.  Drop the finite p04 image together with
         * the assignment epoch; this does not move the BTS clock or FIFO. */
        radio->capture_valid = 0;
        radio->capture_active = 0;
        radio->capture_count = 0;
        radio->capture_cursor = 0;
        if (handset)
            handset->capture_shifted_drain = 0;
        radio->capture_epoch = 0;
        radio->capture_epoch_counter = 0;
    radio->capture_frame = 0u;
        radio->capture_armed_air_qs = 0u;
        radio->capture_armed_epoch = 0u;
        radio->capture_armed_valid = 0u;
        radio->capture_block_generation = 0;
        radio->capture_setup_arm_generation = 0;
        radio->capture_setup_pending = 0;
        radio->capture_token_valid = 0;
        radio->capture_replay = 0;
        rf_capture_pipeline_clear_previous(radio);
        rf_capture_block_phase_reset(radio);
        radio->sacch_wave_valid = 0;
        radio->sacch_wave_generation = 0;

    }
    memset(&bts->cipher, 0, sizeof bts->cipher);
    ++bts->assignment_generation;
    if (bts->assignment_generation == 0u)
        bts->assignment_generation = 1u;
    /* TEMP-DIAG invalidator hunt (revert with verdict): this silent memset
     * path emits no tx event; name the teardown while one carries it. The
     * explicit clear() path uses COLLECTOR_RESET, so RECEIVER_ASSIGNMENT
     * here distinguishes the silent invalidate. */
    if (had_assignment)
        rf_tx_trace_event(radio, obs,
                          COBBA_RF_TX_EVENT_ASSIGNMENT_INVALIDATE,
                          generation, 0u,
                          COBBA_RF_TX_REASON_RECEIVER_ASSIGNMENT,
                          bts->clock.cycle, 0u);
    rf_p1_generation_bump(radio);
    /* Assignment state is consumer-visible, but it is not a direct CTSI input.
     * Do not synthesize a timer rephase from its lifecycle. */
    if (had_assignment && bts_on && bts_locked) {
        /* Opt-in serve-phase re-anchor discriminator (DSP54_RF_RELEASE_ANCHOR):
         * snap the synthesized source cursor to the frozen capture window
         * phase once a post-release p04 image is latched, and hold the cursor
         * contiguous.  A/B-provably neutral at the resident equalizer, so it
         * stays opt-in until the reaching mechanism is pinned. */
        if (radio->release_anchor_enabled)
            radio->capture_release_anchor = 1;
        if (handset)
            rf_reentrytrace(bts, radio, handset, obs, emit_qs, sync_pending, release_resync, "assignment-invalidate");
    }
    return had_assignment ? generation : 0u;
}

/* Phase 9.9c: agch-invalidate BTS-owned since 9.11n. */

void rf_agch_invalidate(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t emit_qs, int sync_pending, int release_resync, unsigned count)
{
    int had = bts->agch.pending || bts->agch.air_pending ||
              radio->agch_wave_valid || radio->agch_history_valid ||
              bts->agch.staged_valid;

    bts->agch.pending = 0;
    bts->agch.air_pending = 0;
    bts->agch.seq = 0;
    bts->agch.source_seq = 0;
    bts->agch.cfg_epoch = 0;
    bts->agch.rach_fn = 0;
    bts->agch.block_fn = 0;
    bts->agch.delivery_fn = 0;
    bts->agch.block_start_qs = 0;
    bts->agch.block_active_end_qs = 0;
    bts->agch.block_slot_end_qs = 0;
    bts->agch.ra = 0;
    bts->agch.bsic = 0;
    bts->agch.ts = 0;
    bts->agch.assignment_tn = 0;
    bts->agch.assignment_subslot = 0;
    bts->agch.assignment_tsc = 0;
    bts->agch.assignment_arfcn = 0;
    bts->agch.assignment_pending = 0;
    bts->agch.assignment_activated = 0;
    bts->agch.assignment_rejected = 0;
    memset(bts->agch.l2, 0, sizeof bts->agch.l2);
    memset(bts->agch.burst_bits, 0, sizeof bts->agch.burst_bits);
    obs->agch_trace_burst_mask = 0u;
    radio->agch_wave_valid = 0;
    radio->agch_history_valid = 0;
    radio->agch_history_fn = 0;
    radio->agch_history_epoch = 0;
    rf_agch_pending_assignment_clear(bts);
    CobbaRfOwner cobba_owner = { 0 };
    cobba_owner.bts = bts;
    cobba_owner.radio = radio;
    cobba_owner.handset = handset;
    cobba_owner.observer = obs;
    cobba_owner.bts_on = &(bts_on);
    cobba_owner.bts_locked = &(bts_locked);
    cobba_owner.bts_emit_qs = &(emit_qs);
    cobba_owner.ctsi_sync_pending = &(sync_pending);
    cobba_owner.ctsi_release_resync = &(release_resync);
    /* Network reconfiguration or a stale queued config epoch invalidates
     * the receiver tuple too. Handset acquisition lock loss alone is not a
     * network lifecycle boundary and does not call this invalidator. */
    if (radio->rx_assignment.valid)
        cobba_rf_bts_rx_assignment_clear(&cobba_owner);
    if (had && count)
        bts->agch.invalidated_count += count;
}

/* Phase 9.9c: agch-pending-clear BTS-owned since 9.11n. */

void rf_agch_pending_assignment_clear(GsmBtsState *bts)
{
    memset(&bts->agch.staged_assignment, 0,
           sizeof bts->agch.staged_assignment);
    bts->agch.staged_valid = 0;
}
