/* Dedicated-link lifecycle (refactor Phase 9.11l).
 * UA/LU-accept/release invalidate, link-established check, UA/LU/release/
 * DISC activate, UA/LU/release/DISC drop-pending, AGCH L2 trace,
 * AGCH same-event, dedicated/UA/release/DISC assignment validators,
 * UA target air time, FACCH-UA enqueue, and UA enqueue. Cross-file helpers
 * use local transitional declarations plus gsm/radio/radio_ports.h and
 * harness/rf_trace.h for diagnostics. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/bts/gsm_bts_ua.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include "harness/rf_trace.h"

/* Cross-file helpers arrive via gsm/radio/radio_ports.h above. */
int rf_ua_mo_disc_hold_valid(const GsmBtsState *bts, const CobbaRadio *radio)
{
    const GsmBtsRelease *release;
    const GsmBtsDisc *disc;

    if (!bts || !radio)
        return 0;
    release = &bts->release;
    disc = &bts->disc;
    /* `ack_valid` belongs to the generic RR Release producer.  A queued MO
     * DISC retains only its observed Channel Release token, so this pair is
     * the persisted producer discriminator after rf_disc_enqueue consumes
     * await_disc. */
    if (!release->disc_ack_valid || release->ack_valid ||
        !release->disc_ack_source_seq ||
        (!disc->pending && !disc->air_pending &&
         !(disc->delivered && disc->history_valid)) ||
        disc->release_ack_source_seq != release->disc_ack_source_seq ||
        disc->cfg_epoch != release->cfg_epoch ||
        disc->assignment_generation != release->assignment_generation ||
        disc->arfcn != release->arfcn || disc->bsic != release->bsic ||
        disc->tn != release->tn || disc->subslot != release->subslot ||
        disc->tsc != release->tsc ||
        disc->block_slot_end_qs <= bts->clock.qs)
        return 0;
    if (disc->pending)
        return disc->wave_valid && radio->disc_wave_valid;
    return disc->history_valid && radio->disc_history_valid;
}

int rf_ua_mo_disc_deferred(const GsmBtsState *bts)
{
    return bts && bts->release.await_disc ==
               GSM_BTS_RELEASE_DISC_DEFERRED_MO &&
           bts->release.disc_ack_valid;
}

void rf_ua_mo_disc_deferred_cleanup(GsmBtsState *bts, CobbaRadio *radio,
                                    int preserve_history)
{
    if (!rf_ua_mo_disc_deferred(bts) || !radio)
        return;

    /* These fields are the one-shot producer token.  Keep the delivered DISC
     * ledger below intact so callers can prove the physical completion after
     * the receiver assignment has been torn down. */
    bts->release.await_disc = 0u;
    bts->release.disc_ack_valid = 0u;
    bts->release.disc_ack_source_seq = 0u;
    bts->release.disc_ack_block_fn = 0u;
    if (preserve_history) {
        bts->disc.pending = 0u;
        bts->disc.air_pending = 0u;
        bts->disc.wave_valid = 0u;
        radio->disc_wave_valid = 0;
    } else {
        /* The caller has already invalidated the DISC ledger.  Clear the
         * producer wave as a defensive invariant for expiry/reset paths. */
        bts->disc.wave_valid = 0u;
        bts->disc.history_valid = 0u;
        radio->disc_wave_valid = 0;
        radio->disc_history_valid = 0;
    }
}

void rf_ua_mo_disc_deferred_abort(GsmBtsState *bts, CobbaRadio *radio,
                                  CobbaObserverState *obs)
{
    if (!rf_ua_mo_disc_deferred(bts))
        return;
    rf_bts_assignment_invalidate_state(bts, radio, NULL, obs, 0, 0,
                                       bts->clock.qs, 0, 0);
    rf_ua_mo_disc_deferred_cleanup(bts, radio, 0);
}

static void rf_ua_invalidate_mode(GsmBtsState *bts, CobbaRadio *radio,
                                  CobbaObserverState *obs, unsigned count,
                                  int preserve_mo_disc)
{
    int had = bts->ua.pending || bts->ua.air_pending ||
              radio->ua_wave_valid || radio->ua_history_valid;
    uint64_t sequence = bts->ua.seq;

    memset(&bts->ua, 0, sizeof bts->ua);
    /* `seq` is the consumer-facing identity of a UA transaction.  It must
     * remain monotonic across assignment/op02 invalidation: otherwise the
     * next physical SABM reuses the previous sequence and P1's exactly-once
     * cursor silently suppresses the new response.  All other live payload,
     * timing, and validity fields are intentionally discarded below. */
    bts->ua.seq = sequence;
    radio->ua_wave_valid = 0;
    radio->ua_history_valid = 0;
    radio->ua_history_fn = 0;
    radio->ua_history_start_qs = 0;
    radio->ua_history_end_qs = 0;
    radio->ua_history_epoch = 0;
    radio->ua_history_generation = 0;
    radio->ua_history_native_epoch = 0;
    rf_facch_dl_invalidate(bts, radio, obs, count);
    rf_sacch_dl_invalidate(bts, count);
    rf_lu_accept_invalidate(bts, radio, obs, count);
    if (!preserve_mo_disc) {
        rf_release_invalidate(bts, radio, obs, count);
        rf_disc_invalidate(bts, radio, obs, count);
    }
    if (had && count)
        bts->ua.invalidated_count = count;
    if (had && rf_ua_trace_take(obs))
        rf_trace_drop("UA", "INVALIDATED");
}

void rf_ua_invalidate(GsmBtsState *bts, CobbaRadio *radio,
                      CobbaObserverState *obs, unsigned count)
{
    rf_ua_invalidate_mode(bts, radio, obs, count, 0);
}

void rf_ua_invalidate_op02(GsmBtsState *bts, CobbaRadio *radio,
                           CobbaObserverState *obs, unsigned count)
{
    int preserve = rf_ua_mo_disc_hold_valid(bts, radio);

    if (preserve)
        bts->release.await_disc = GSM_BTS_RELEASE_DISC_DEFERRED_MO;
    rf_ua_invalidate_mode(bts, radio, obs, count, preserve);
}

/* A successfully queued UA is the BTS-side proof that a decoded SAPI-0
 * SABM established the current dedicated link.  Retain that ownership after
 * the UA air transaction completes and tie it to the exact receiver/config
 * epochs; every assignment/reconfiguration/release invalidation clears the
 * UA ledger.  A later physical RACH can therefore still be decoded and
 * recorded, but it must not allocate a second channel over the live link. */
int rf_dedicated_link_established(GsmBtsState *bts, CobbaRadio *radio)
{
    const GsmBtsRxAssignment *a = &radio->rx_assignment;

    return a->valid && a->locked && a->config_frozen &&
           a->source_seq != 0u && a->transaction_seq != 0u &&
           bts->ua.source_seq != 0u &&
           bts->ua.cfg_epoch == bts->epoch &&
           a->config_epoch == bts->epoch &&
           a->generation == bts->assignment_generation &&
           bts->ua.assignment_generation == a->generation;
}

/* Arm a queued response at the first peripheral-observed sample in its exact
 * immutable FN/TN interval.  This is deliberately callable from both the
 * sample producer and the ordinary timeline service: a sparse host service
 * may arm a response before a DSP read, while a real DSP slice must not lose
 * the first burst merely because service runs post-slice. */
int rf_ua_activate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                   uint64_t air_qs, const char *source)
{
    if (!bts->ua.pending || !bts->ua.wave_valid || !radio->ua_wave_valid ||
        air_qs < bts->ua.block_start_qs ||
        air_qs >= bts->ua.block_slot_end_qs)
        return 0;

    memcpy(radio->ua_history_wave, radio->ua_wave,
           sizeof radio->ua_history_wave);
    radio->ua_history_valid = 1;
    radio->ua_history_fn = bts->ua.block_fn;
    radio->ua_history_start_qs = bts->ua.block_start_qs;
    radio->ua_history_end_qs = bts->ua.block_slot_end_qs;
    radio->ua_history_epoch = bts->ua.cfg_epoch;
    radio->ua_history_generation = bts->ua.assignment_generation;
    radio->ua_history_native_epoch = bts->ua.native_config_epoch;
    bts->ua.pending = 0;
    bts->ua.air_pending = 1;
    bts->ua.emitted++;
    bts->ua.history_valid = 1u;
    if (rf_ua_trace_take(obs))
        rf_trace_arm("UA", (unsigned long long)bts->ua.seq,
                     bts->ua.block_fn,
                     (unsigned long long)bts->ua.block_start_qs,
                     (unsigned long long)bts->ua.block_slot_end_qs, source);
    return 1;
}

int rf_lu_accept_activate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                          uint64_t air_qs, const char *source)
{
    if (!bts->lu_accept.pending || !bts->lu_accept.wave_valid ||
        !radio->lu_wave_valid || air_qs < bts->lu_accept.block_start_qs ||
        air_qs >= bts->lu_accept.block_slot_end_qs)
        return 0;

    memcpy(radio->lu_history_wave, radio->lu_wave,
           sizeof radio->lu_history_wave);
    radio->lu_history_valid = 1;
    radio->lu_history_fn = bts->lu_accept.block_fn;
    radio->lu_history_start_qs = bts->lu_accept.block_start_qs;
    radio->lu_history_end_qs = bts->lu_accept.block_slot_end_qs;
    radio->lu_history_epoch = bts->lu_accept.cfg_epoch;
    radio->lu_history_generation = bts->lu_accept.assignment_generation;
    radio->lu_history_native_epoch = bts->lu_accept.native_config_epoch;
    bts->lu_accept.pending = 0;
    bts->lu_accept.air_pending = 1;
    bts->lu_accept.emitted++;
    bts->lu_accept.history_valid = 1u;
    if (rf_ua_trace_take(obs))
        rf_trace_arm("LU", (unsigned long long)bts->lu_accept.seq,
                     bts->lu_accept.block_fn,
                     (unsigned long long)bts->lu_accept.block_start_qs,
                     (unsigned long long)bts->lu_accept.block_slot_end_qs,
                     source);
    return 1;
}

int rf_release_activate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                        uint64_t air_qs, const char *source)
{
    if (!bts->release.pending || !bts->release.wave_valid ||
        !radio->release_wave_valid || air_qs < bts->release.block_start_qs ||
        air_qs >= bts->release.block_slot_end_qs)
        return 0;

    memcpy(radio->release_history_wave, radio->release_wave,
           sizeof radio->release_history_wave);
    radio->release_history_valid = 1;
    radio->release_history_fn = bts->release.block_fn;
    radio->release_history_start_qs = bts->release.block_start_qs;
    radio->release_history_end_qs = bts->release.block_slot_end_qs;
    radio->release_history_epoch = bts->release.cfg_epoch;
    radio->release_history_generation = bts->release.assignment_generation;
    radio->release_history_native_epoch = bts->release.native_config_epoch;
    bts->release.pending = 0;
    bts->release.air_pending = 1;
    bts->release.emitted++;
    bts->release.history_valid = 1u;
    if (rf_ua_trace_take(obs))
        rf_trace_arm_ack("RELEASE", (unsigned long long)bts->release.seq,
                         (unsigned long long)bts->release.ack_source_seq,
                         bts->release.block_fn,
                         (unsigned long long)bts->release.block_start_qs,
                         (unsigned long long)bts->release.block_slot_end_qs,
                         source);
    return 1;
}

int rf_disc_activate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                     uint64_t air_qs, const char *source)
{
    if (!bts->disc.pending || !bts->disc.wave_valid ||
        !radio->disc_wave_valid || air_qs < bts->disc.block_start_qs ||
        air_qs >= bts->disc.block_slot_end_qs)
        return 0;

    memcpy(radio->disc_history_wave, radio->disc_wave,
           sizeof radio->disc_history_wave);
    radio->disc_history_valid = 1;
    radio->disc_history_fn = bts->disc.block_fn;
    radio->disc_history_start_qs = bts->disc.block_start_qs;
    radio->disc_history_end_qs = bts->disc.block_slot_end_qs;
    radio->disc_history_epoch = bts->disc.cfg_epoch;
    radio->disc_history_generation = bts->disc.assignment_generation;
    radio->disc_history_native_epoch = bts->disc.native_config_epoch;
    bts->disc.pending = 0;
    bts->disc.air_pending = 1;
    bts->disc.emitted++;
    bts->disc.history_valid = 1u;
    if (rf_ua_trace_take(obs))
        rf_trace_arm_ack("DISC", (unsigned long long)bts->disc.seq,
                         (unsigned long long)bts->disc.release_ack_source_seq,
                         bts->disc.block_fn,
                         (unsigned long long)bts->disc.block_start_qs,
                         (unsigned long long)bts->disc.block_slot_end_qs,
                         source);
    return 1;
}

void rf_ua_drop_pending(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                        const char *reason, uint64_t prev_s,
                        uint64_t now_s)
{
    if (!bts->ua.pending)
        return;
    bts->ua.pending = 0;
    bts->ua.air_pending = 0;
    bts->ua.wave_valid = 0;
    bts->ua.history_valid = 0;
    radio->ua_wave_valid = 0;
    bts->ua.missed_count++;
    bts->ua.rejected_count++;
    if (rf_ua_trace_take(obs))
        rf_trace_drop_pending("UA", reason,
                              (unsigned long long)bts->ua.seq,
                              bts->ua.block_fn, (unsigned long long)prev_s,
                              (unsigned long long)now_s);
}

void rf_lu_accept_drop_pending(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                               const char *reason, uint64_t prev_s,
                               uint64_t now_s)
{
    if (!bts->lu_accept.pending)
        return;
    bts->lu_accept.pending = 0;
    bts->lu_accept.air_pending = 0;
    bts->lu_accept.wave_valid = 0;
    bts->lu_accept.history_valid = 0;
    radio->lu_wave_valid = 0;
    bts->lu_accept.missed_count++;
    bts->lu_accept.rejected_count++;
    if (rf_ua_trace_take(obs))
        rf_trace_drop_pending("LU", reason,
                              (unsigned long long)bts->lu_accept.seq,
                              bts->lu_accept.block_fn,
                              (unsigned long long)prev_s,
                              (unsigned long long)now_s);
}

void rf_release_drop_pending(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                             const char *reason, uint64_t prev_s,
                             uint64_t now_s)
{
    if (!bts->release.pending)
        return;
    bts->release.pending = 0;
    bts->release.air_pending = 0;
    bts->release.wave_valid = 0;
    bts->release.history_valid = 0;
    radio->release_wave_valid = 0;
    bts->release.missed_count++;
    bts->release.rejected_count++;
    if (rf_ua_trace_take(obs))
        rf_trace_drop_pending("RELEASE", reason,
                              (unsigned long long)bts->release.seq,
                              bts->release.block_fn,
                              (unsigned long long)prev_s,
                              (unsigned long long)now_s);
}

void rf_disc_drop_pending(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                          const char *reason, uint64_t prev_s,
                          uint64_t now_s)
{
    if (!bts->disc.pending)
        return;
    bts->disc.pending = 0;
    bts->disc.air_pending = 0;
    bts->disc.wave_valid = 0;
    bts->disc.history_valid = 0;
    radio->disc_wave_valid = 0;
    bts->disc.missed_count++;
    bts->disc.rejected_count++;
    if (rf_ua_trace_take(obs))
        rf_trace_drop_pending("DISC", reason,
                              (unsigned long long)bts->disc.seq,
                              bts->disc.block_fn, (unsigned long long)prev_s,
                              (unsigned long long)now_s);
    /* A deferred op02 owner is valid only through the scheduled DISC air
     * window.  Sampling can discover a late slot without returning through
     * rf_disc_service, so retire the native tuple here as well. */
    rf_ua_mo_disc_deferred_abort(bts, radio, obs);
}

void rf_agch_trace_l2(GsmBtsState *bts, CobbaObserverState *obs, const char *kind)
{
    if (!rf_agch_trace_take(obs))
        return;
    rf_trace_agch_l2(kind, (unsigned long long)bts->agch.seq,
                       (unsigned long long)bts->agch.source_seq,
                       bts->agch.cfg_epoch, bts->agch.rach_fn,
                       bts->agch.block_fn, bts->agch.ra, bts->agch.bsic,
                       bts->agch.l2, GSM_AGCH_L2_BYTES);
}

int rf_agch_same_event(GsmBtsState *bts, uint64_t source_seq, uint8_t ra,
                       uint32_t rach_fn, uint8_t bsic)
{
    (void)source_seq; /* the tuple is the duplicate discriminator */
    return bts->agch.source_seq != 0u &&
           bts->agch.cfg_epoch == bts->epoch &&
           bts->agch.rach_fn == rach_fn &&
           bts->agch.ra == ra && bts->agch.bsic == bsic;
}

static int rf_dedicated_assignment_matches(
    const GsmBtsRxAssignment *assignment, int bts_on, int bts_frozen,
    uint32_t bts_epoch, const GsmUlBlock *decoded,
    enum gsm_ul_lapdm_kind required_kind)
{
    if (!assignment || !decoded || decoded->lapdm.kind != required_kind ||
        decoded->lapdm.sapi != 0u || !bts_on ||
        !bts_frozen || !assignment->valid || !assignment->locked ||
        !assignment->config_frozen || assignment->channel_type != 8u ||
        assignment->subslot != 0u || assignment->tn >= 8u ||
        assignment->tsc >= 8u || assignment->arfcn == 0u ||
        assignment->arfcn > 1023u || assignment->bsic >= 64u ||
        assignment->config_epoch == 0u ||
        assignment->config_epoch != bts_epoch ||
        assignment->generation == 0u || !assignment->source_seq ||
        !assignment->transaction_seq ||
        decoded->meta.block_fn >= GSM_UA_FN_MODULUS ||
        decoded->meta.source_seq == 0u ||
        decoded->meta.cfg_epoch != assignment->generation ||
        decoded->meta.arfcn != assignment->arfcn ||
        decoded->meta.bsic != assignment->bsic ||
        decoded->meta.tn != assignment->tn ||
        decoded->meta.subslot != assignment->subslot ||
        decoded->meta.tsc != assignment->tsc)
        return 0;
    return 1;
}

int rf_sabm_assignment_valid(const GsmBtsState *bts,
    const CobbaRadio *radio, int bts_on, const GsmUlBlock *decoded)
{
    /* An independently received SABM belongs to the BTS assignment even
     * while the handset acquisition latch is clear. */
    return bts && radio &&
        radio->rx_assignment.generation == bts->assignment_generation &&
        rf_dedicated_assignment_matches(&radio->rx_assignment, bts_on,
            bts->frozen, bts->epoch, decoded, GSM_UL_LAPDM_SABM);
}

int rf_release_assignment_valid(GsmBtsState *bts, CobbaRadio *radio,
                                int bts_on, const GsmUlBlock *decoded)
{
    if (!bts || !radio ||
        radio->rx_assignment.generation != bts->assignment_generation)
        return 0;
    /* Independent BTS release admission still requires a real, current,
     * locked SDCCH assignment; only the handset acquisition latch is absent. */
    return rf_dedicated_assignment_matches(&radio->rx_assignment, bts_on,
        bts->frozen, bts->epoch, decoded,
        decoded && decoded->lapdm.kind == GSM_UL_LAPDM_I
            ? GSM_UL_LAPDM_I : GSM_UL_LAPDM_RR);
}

int rf_disc_assignment_valid(GsmBtsState *bts, CobbaRadio *radio,
                             int bts_on, const GsmUlBlock *decoded)
{
    if (!bts || !radio ||
        radio->rx_assignment.generation != bts->assignment_generation)
        return 0;
    /* The observed RR Release ACK cookie authorizes the following DISC
     * response on this current BTS-owned assignment.  Handset acquisition
     * is not an additional RF or network configuration predicate. */
    return rf_dedicated_assignment_matches(&radio->rx_assignment, bts_on,
        bts->frozen, bts->epoch, decoded, GSM_UL_LAPDM_DISC);
}

/* Extend the decoded modulo-FN block into the current immutable air epoch.
 * The received block must be the most recent occurrence at or before now; a
 * response whose scheduled opportunity has already crossed is rejected rather
 * than fitted to a later host observation. */
int rf_ua_target_air_qs(CobbaRadio *radio, uint32_t uplink_fn, uint32_t downlink_fn,
                        uint8_t tn, uint64_t now_s,
                        uint32_t leading_idle_qs,
                        uint64_t *target_qs)
{
    uint64_t current_frame;
    uint64_t epoch;
    uint64_t uplink_frame;
    uint64_t delta;
    uint64_t target_frame;
    uint64_t target;
    uint64_t rpf = (uint64_t)(unsigned)radio->acquisition.rpf;

    if (!target_qs || !rpf || tn >= 8u)
        return 0;
    current_frame = now_s / rpf;
    epoch = current_frame / GSM_UA_FN_MODULUS;
    uplink_frame = epoch * GSM_UA_FN_MODULUS + uplink_fn;
    if (uplink_frame > current_frame) {
        if (!epoch)
            return 0;
        uplink_frame -= GSM_UA_FN_MODULUS;
    }
    delta = ((uint64_t)downlink_fn + GSM_UA_FN_MODULUS - uplink_fn) %
            GSM_UA_FN_MODULUS;
    if (!delta)
        delta = GSM_UA_FN_MODULUS;
    target_frame = uplink_frame + delta;
    if (target_frame > (UINT64_MAX - (uint64_t)tn * RF_SLOT_QS) / rpf)
        return 0;
    target = target_frame * rpf + (uint64_t)tn * RF_SLOT_QS;
    if (target <= now_s) {
        /* Some dedicated decoders publish during the explicitly idle leading
         * capture margin of the paired slot.  A caller may admit only while
         * that margin remains; no waveform symbol may be reconstructed after
         * its physical start. */
        if (!leading_idle_qs || target > UINT64_MAX - leading_idle_qs ||
            target + leading_idle_qs <= now_s)
            return 0;
    }
    *target_qs = target;
    return 1;
}

static int rf_facch_ua_enqueue(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, const int *bts_locked, int *master_dirty, const GsmUlBlock *decoded,
                               const GsmBtsRxAssignment *assignment,
                               int target_assignment,
                               const CobbaRfTxTargetStamp *cookie,
                               const uint8_t ua_l2[GSM_UA_L2_BYTES])
{
    CobbaRfFacchDlRequest request;
    const GsmBtsRxAssignment *a = assignment;

    if (!radio || !decoded || !ua_l2 || !a || a->channel_type != 1u)
        return 0;
    memset(&request, 0, sizeof request);
    memcpy(request.l2, ua_l2, sizeof request.l2);
    request.meta = decoded->meta;
    /* Downlink request identity follows the frozen BTS IA tuple.  Retain the
     * legacy native epoch field at zero; it is not an RF input. */
    request.meta.cfg_epoch = a->config_epoch;
    request.assignment_generation = a->generation;
    request.native_config_epoch = 0u;
    if (!cobba_rf_facch_dl_candidate(decoded->meta.block_fn, 0u,
                                     &request.block_fn))
        return 0;
    request.source = COBBA_RF_FACCH_DL_SOURCE_UA;
    request.provenance = (uint8_t)(0x55u |
                                   (target_assignment
                                        ? COBBA_RF_FACCH_DL_TARGET_FLAG
                                        : 0u));
    request.externally_validated = 1u;
    CobbaRfOwner cobba_owner = { 0 };
    cobba_owner.bts = bts;
    cobba_owner.radio = radio;
    cobba_owner.handset = handset;
    cobba_owner.observer = obs;
    cobba_owner.bts_on = bts_on;
    cobba_owner.bts_phase_qs = bts_phase_qs;
    cobba_owner.ctsi_oracle = ctsi_oracle;
    cobba_owner.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner.log_on = log_on;
    cobba_owner.lcg = lcg;
    cobba_owner.bts_locked = (int *)bts_locked;
    cobba_owner.rf_master_service_dirty = master_dirty;
    if (target_assignment)
        return cobba_rf_bts_queue_facch_dl_assignment(&cobba_owner, &request,
            assignment, cookie);
    CobbaRfOwner cobba_owner2 = { 0 };
    cobba_owner2.bts = bts;
    cobba_owner2.radio = radio;
    cobba_owner2.handset = handset;
    cobba_owner2.observer = obs;
    cobba_owner2.bts_on = bts_on;
    cobba_owner2.bts_phase_qs = bts_phase_qs;
    cobba_owner2.ctsi_oracle = ctsi_oracle;
    cobba_owner2.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner2.log_on = log_on;
    cobba_owner2.lcg = lcg;
    cobba_owner2.bts_locked = (int *)bts_locked;
    cobba_owner2.rf_master_service_dirty = master_dirty;
    return cobba_rf_bts_queue_facch_dl(&cobba_owner2, &request);
}

/* Queue a target-channel UA while the serving receiver still owns
 * radio->rx_assignment.  The explicit FACCH seam carries the validated
 * target assignment and cookie; no target state is inferred from MDI/MDISND
 * and the live radio object is never rewritten. */
int rf_ua_enqueue_target_facch(
    GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset,
    CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs,
    int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg,
    const int *bts_locked, int *master_dirty, const GsmUlBlock *decoded,
    const GsmBtsRxAssignment *assignment,
    const CobbaRfTxTargetStamp *cookie)
{
    uint8_t ua_l2[GSM_UA_L2_BYTES];
    int result;

    if (!radio || !obs || !decoded || !assignment || !cookie)
        return 0;
    if (decoded->lapdm.kind != GSM_UL_LAPDM_SABM ||
        decoded->lapdm.sapi != 0u ||
        !gsm_ua_sabm_valid(decoded->l2)) {
        obs->ua_result_reason = RF_UA_RES_SABM;
        return 0;
    }
    if (decoded->meta.block_fn >= GSM_UA_FN_MODULUS ||
        !decoded->meta.source_seq ||
        decoded->meta.cfg_epoch != assignment->generation ||
        decoded->meta.arfcn != assignment->arfcn ||
        decoded->meta.bsic != assignment->bsic ||
        decoded->meta.tn != assignment->tn ||
        decoded->meta.subslot != assignment->subslot ||
        decoded->meta.tsc != assignment->tsc ||
        !rf_facch_dl_target_cookie_valid(bts, assignment, cookie) ||
        !gsm_ua_build_from_sabm(decoded->l2, ua_l2)) {
        obs->ua_result_reason = RF_UA_RES_ASSIGNMENT;
        return 0;
    }

    result = rf_facch_ua_enqueue(
        bts, radio, handset, obs, bts_on, bts_phase_qs,
        ctsi_oracle, ctsi_bcch_sch, log_on, lcg, bts_locked, master_dirty,
        decoded, assignment, 1, cookie, ua_l2);
    obs->ua_result_reason = result ? RF_UA_RES_ACCEPTED
                                   : RF_UA_RES_ASSIGNMENT;
    return result;
}

int rf_ua_enqueue(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, const int *bts_locked, int *master_dirty, const GsmUlBlock *decoded)
{
    const GsmBtsRxAssignment *assignment = &radio->rx_assignment;
    uint8_t coded[COBBA_RF_TX_LANES][114];
    uint8_t bits[148];
    uint8_t ua_l2[GSM_UA_L2_BYTES];
    uint32_t block_fn;
    uint64_t now_s;
    uint64_t block_start_s;
    uint64_t previous_seq;
    unsigned previous_requests;

    if (!decoded || decoded->lapdm.kind != GSM_UL_LAPDM_SABM ||
        decoded->lapdm.sapi != 0u)
    { obs->ua_result_reason = RF_UA_RES_SABM;
        return 0;
    }
    if (assignment->channel_type == 1u) {
        if (!gsm_ua_build_from_sabm(decoded->l2, ua_l2)) {
            obs->ua_result_reason = RF_UA_RES_SABM;
            ++bts->facch_dl.pub.rejected_count;
            return 0;
        }
        if (!rf_facch_ua_enqueue(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg, bts_locked, master_dirty, decoded, assignment, 0, NULL, ua_l2)) {
            obs->ua_result_reason = RF_UA_RES_ASSIGNMENT;
            return 0;
        }
        obs->ua_result_reason = RF_UA_RES_ACCEPTED;
        return 1;
    }
    if (bts->ua.pending || bts->ua.air_pending) {
        obs->ua_result_reason = RF_UA_RES_PENDING;
        ++bts->ua.duplicate_count;
        ++bts->ua.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("UA", "PENDING");
        return 0;
    }
    if (!rf_sabm_assignment_valid(bts, radio, *bts_on, decoded)) {
        obs->ua_result_reason = RF_UA_RES_ASSIGNMENT;
        ++bts->ua.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("UA", "ASSIGNMENT");
        return 0;
    }
    if (!gsm_ua_build_from_sabm(decoded->l2, ua_l2)) {
        obs->ua_result_reason = RF_UA_RES_SABM;
        ++bts->ua.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("UA", "SABM");
        return 0;
    }
    if (!gsm_ua_next_sdcch8_block(decoded->meta.block_fn, &block_fn)) {
        obs->ua_result_reason = RF_UA_RES_FN;
        ++bts->ua.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("UA", "FN");
        return 0;
    }
    now_s = cobba_rf_rach_scheduled_qs(bts, *bts_phase_qs);
    if (!rf_ua_target_air_qs(radio, decoded->meta.block_fn, block_fn,
                             assignment->tn, now_s, 0u, &block_start_s)) {
        obs->ua_result_reason = RF_UA_RES_DEADLINE;
        ++bts->ua.missed_count;
        ++bts->ua.rejected_count;
        if (rf_ua_trace_take(obs))
            rf_trace_ua_drop_late(decoded->meta.block_fn, block_fn,
                                  (unsigned long long)now_s);
        return 0;
    }

    previous_seq = bts->ua.seq;
    previous_requests = bts->ua.request_count;
    memset(&bts->ua, 0, sizeof bts->ua);
    bts->ua.seq = previous_seq + 1u;
    if (!bts->ua.seq)
        bts->ua.seq = 1u;
    bts->ua.request_count = previous_requests + 1u;
    bts->ua.pending = 1u;
    bts->ua.wave_valid = 1u;
    memcpy(bts->ua.l2, ua_l2, sizeof bts->ua.l2);
    bts->ua.source_seq = decoded->meta.source_seq;
    bts->ua.cfg_epoch = bts->epoch;
    bts->ua.assignment_generation = assignment->generation;
    bts->ua.native_config_epoch = 0u;
    bts->ua.uplink_block_fn = decoded->meta.block_fn;
    bts->ua.block_fn = block_fn;
    bts->ua.delivery_fn = (block_fn + 3u) % GSM_UA_FN_MODULUS;
    bts->ua.block_start_qs = block_start_s;
    bts->ua.block_active_end_qs = block_start_s +
        3u * (uint64_t)(unsigned)radio->acquisition.rpf + RF_GMSK_WAVE_QS;
    bts->ua.block_slot_end_qs = bts->ua.block_active_end_qs;
    bts->ua.bsic = assignment->bsic;
    bts->ua.tn = assignment->tn;
    bts->ua.subslot = assignment->subslot;
    bts->ua.tsc = assignment->tsc;
    bts->ua.arfcn = assignment->arfcn;
    bts->ua.history_valid = radio->ua_history_valid ? 1u : 0u;
    obs->ua_trace_burst_mask = 0u;

    uint64_t first_frame = block_start_s / GSM_QS_PER_FRAME;
    const uint8_t *kc = gsm_bts_cipher_key(bts, assignment->generation,
                                           first_frame, 0);
    gsm_bcch_encode(bts->ua.l2, coded);
    for (unsigned burst = 0; burst < COBBA_RF_TX_LANES; ++burst) {
        gsm_normal_burst(coded[burst], assignment->tsc, bits);
        if (kc)
            gsm_a5_1_normal_burst(bits, kc,
                                  (uint32_t)((first_frame + burst) % GSM_FN_MODULUS),
                                  GSM_A5_DOWNLINK);
        memcpy(bts->ua.burst_bits[burst], bits, sizeof bits);
        rf_gmsk_laurent_2sps_at_qs(
            radio, handset, bits,
            block_start_s + (uint64_t)burst *
                (uint64_t)(unsigned)radio->acquisition.rpf,
            radio->ua_wave[burst]);
    }
    radio->ua_wave_valid = 1;
    obs->ua_result_reason = RF_UA_RES_ACCEPTED;
    if (rf_ua_trace_take(obs))
        rf_trace_ua_queue((unsigned long long)bts->ua.seq,
                          (unsigned long long)bts->ua.source_seq,
                          bts->ua.uplink_block_fn, bts->ua.block_fn,
                          (unsigned long long)bts->ua.block_start_qs,
                          (unsigned long long)bts->ua.block_slot_end_qs,
                          bts->ua.tn, bts->ua.subslot, bts->ua.tsc,
                          bts->ua.arfcn);
    return 1;
}

/* Phase 9.8q: LU-accept/release/DISC/FACCH-DL invalidate (BTS-owned since 9.11l). */

void rf_lu_accept_invalidate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                             unsigned count)
{
    int had = bts->lu_accept.pending || bts->lu_accept.air_pending ||
              radio->lu_wave_valid || radio->lu_history_valid;
    unsigned invalidated_count = bts->lu_accept.invalidated_count;
    /* A delivered LU accept is a registration fact, not a transaction: ending
     * a dedicated channel (assignment clear, UA invalidation, bridge reset)
     * must not deregister the phone, or no new call can start at idle. Only
     * the in-flight air image is dropped here; the delivered record survives
     * while its cell epoch still matches. A reconfigure advances the epoch
     * and the stale record is genuinely gone. */
    int registered = bts->lu_accept.delivered != 0u &&
                     bts->lu_accept.history_valid &&
                     bts->lu_accept.cfg_epoch == bts->epoch;
    GsmBtsLuAccept saved = bts->lu_accept;

    memset(&bts->lu_accept, 0, sizeof bts->lu_accept);
    radio->lu_wave_valid = 0;
    radio->lu_history_valid = 0;
    radio->lu_history_fn = 0;
    radio->lu_history_start_qs = 0;
    radio->lu_history_end_qs = 0;
    radio->lu_history_epoch = 0;
    radio->lu_history_generation = 0;
    radio->lu_history_native_epoch = 0;
    radio->lu_trace_burst_mask = 0u;
    if (registered) {
        bts->lu_accept.emitted = saved.emitted;
        bts->lu_accept.delivered = saved.delivered;
        bts->lu_accept.request_count = saved.request_count;
        bts->lu_accept.duplicate_count = saved.duplicate_count;
        bts->lu_accept.rejected_count = saved.rejected_count;
        bts->lu_accept.missed_count = saved.missed_count;
        bts->lu_accept.history_valid = saved.history_valid;
        bts->lu_accept.seq = saved.seq;
        bts->lu_accept.source_seq = saved.source_seq;
        bts->lu_accept.cfg_epoch = saved.cfg_epoch;
        bts->lu_accept.assignment_generation = saved.assignment_generation;
        bts->lu_accept.native_config_epoch = saved.native_config_epoch;
        bts->lu_accept.uplink_block_fn = saved.uplink_block_fn;
        bts->lu_accept.ua_block_fn = saved.ua_block_fn;
        bts->lu_accept.block_fn = saved.block_fn;
        bts->lu_accept.delivery_fn = saved.delivery_fn;
        bts->lu_accept.block_start_qs = saved.block_start_qs;
        bts->lu_accept.block_active_end_qs = saved.block_active_end_qs;
        bts->lu_accept.block_slot_end_qs = saved.block_slot_end_qs;
        bts->lu_accept.bsic = saved.bsic;
        bts->lu_accept.tn = saved.tn;
        bts->lu_accept.subslot = saved.subslot;
        bts->lu_accept.tsc = saved.tsc;
        bts->lu_accept.arfcn = saved.arfcn;
        memcpy(bts->lu_accept.l2, saved.l2, sizeof bts->lu_accept.l2);
        memcpy(bts->lu_accept.burst_bits, saved.burst_bits,
               sizeof bts->lu_accept.burst_bits);
    }
    if (had && count)
        bts->lu_accept.invalidated_count = invalidated_count + count;
    if (had && rf_ua_trace_take(obs))
        rf_trace_drop("LU", "INVALIDATED");
}

void rf_release_invalidate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                           unsigned count)
{
    int had = bts->release.pending || bts->release.air_pending ||
              radio->release_wave_valid || radio->release_history_valid;
    unsigned invalidated_count = bts->release.invalidated_count;

    memset(&bts->release, 0, sizeof bts->release);
    radio->release_wave_valid = 0;
    radio->release_history_valid = 0;
    radio->release_history_fn = 0;
    radio->release_history_start_qs = 0;
    radio->release_history_end_qs = 0;
    radio->release_history_epoch = 0;
    radio->release_history_generation = 0;
    radio->release_history_native_epoch = 0;
    radio->release_trace_burst_mask = 0u;
    if (had && count)
        bts->release.invalidated_count = invalidated_count + count;
    if (had && rf_ua_trace_take(obs))
        rf_trace_drop("RELEASE", "INVALIDATED");
}

void rf_disc_invalidate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                        unsigned count)
{
    int had = bts->disc.pending || bts->disc.air_pending ||
              radio->disc_wave_valid || radio->disc_history_valid;
    unsigned invalidated_count = bts->disc.invalidated_count;

    memset(&bts->disc, 0, sizeof bts->disc);
    radio->disc_wave_valid = 0;
    radio->disc_history_valid = 0;
    radio->disc_history_fn = 0;
    radio->disc_history_start_qs = 0;
    radio->disc_history_end_qs = 0;
    radio->disc_history_epoch = 0;
    radio->disc_history_generation = 0;
    radio->disc_history_native_epoch = 0;
    radio->disc_trace_burst_mask = 0u;
    if (had && count)
        bts->disc.invalidated_count = invalidated_count + count;
    if (had && rf_ua_trace_take(obs))
        rf_trace_drop("DISC", "INVALIDATED");
}

void rf_facch_dl_invalidate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, unsigned count)
{
    GsmBtsFacchDl counters = bts->facch_dl.pub;
    unsigned pending = (bts->facch_dl.pub.pending ||
                        bts->facch_dl.pub.air_pending ? 1u : 0u) +
                       (bts->facch_dl_staged.valid ? 1u : 0u);
    /* Invalidation cannot invent transmission completion. Clock service
     * already published finished blocks; queued/in-flight blocks retire. */
    memset(&bts->facch_dl, 0, sizeof bts->facch_dl);
    memset(&bts->facch_dl_staged, 0, sizeof bts->facch_dl_staged);
    bts->facch_dl_staged_promoted = 0u;
    bts->facch_dl.pub.emitted = counters.emitted;
    bts->facch_dl.pub.delivered = counters.delivered;
    bts->facch_dl.pub.request_count = counters.request_count;
    bts->facch_dl.pub.duplicate_count = counters.duplicate_count;
    bts->facch_dl.pub.rejected_count = counters.rejected_count;
    bts->facch_dl.pub.missed_count = counters.missed_count;
    bts->facch_dl.pub.invalidated_count = counters.invalidated_count +
                                          pending * count;
    /* An invalidated UA resolves its deferred DISC teardown exactly once. */
    rf_disc_teardown_fire_deferred(bts, radio, obs, 0, 0, bts->clock.qs);
}

/* Phase 9.8w: SACCH-DL invalidate (BTS-owned since 9.11l). */

void rf_sacch_dl_invalidate(GsmBtsState *bts, unsigned count)
{
    GsmBtsSacchDl counters = bts->sacch_dl.pub;
    int had = bts->sacch_dl.valid || bts->sacch_dl.wave_valid;

    memset(&bts->sacch_dl, 0, sizeof bts->sacch_dl);
    bts->sacch_dl.pub.emitted = counters.emitted;
    bts->sacch_dl.pub.delivered = counters.delivered;
    bts->sacch_dl.pub.request_count = counters.request_count;
    bts->sacch_dl.pub.duplicate_count = counters.duplicate_count;
    bts->sacch_dl.pub.rejected_count = counters.rejected_count;
    bts->sacch_dl.pub.missed_count = counters.missed_count;
    bts->sacch_dl.pub.invalidated_count = counters.invalidated_count +
                                          (had && count ? count : 0u);
}

/* Phase 9.8y: ingest (BTS-owned since 9.11l). */

void cobba_rf_ua_vectortrace_ingest(CobbaRfOwner *o, uint16_t value, unsigned mode, unsigned desc, int empty)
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
    uint64_t qs = 0;
    uint32_t fn = 0, pos = 0, block = 0;
    char burst = '-', lane = '-';
    int valid;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    /* The arm edge is descriptor-gated (0x0080); once armed, retain every
     * mode-2 p27 word across subsequent descriptor changes. */
    if (!obs->ua_vectortrace_on || !obs->ua_vector_armed || (mode != 2u))
        return;
    CobbaRfOwner cobba_owner = *o;
    cobba_owner.bts = bts;
    cobba_owner.radio = radio;
    cobba_owner.handset = handset;
    cobba_owner.observer = obs;
    cobba_owner.bts_on = bts_on;
    cobba_owner.bts_phase_qs = bts_phase_qs;
    cobba_owner.ctsi_oracle = ctsi_oracle;
    cobba_owner.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner.log_on = log_on;
    cobba_owner.lcg = lcg;
    valid = cobba_rf_last_sample_source(&cobba_owner,&qs, &fn, &pos, &burst, &lane, &block);
    /* The edge that activates the retained image may itself perform one
     * transport/setup read before the first image word is exposed. */
    if (obs->ua_vector_words == 0u && empty && !valid)
        return;
    if (obs->ua_vector_words == 0u) {
        obs->ua_vector_hash = 2166136261u;
        obs->ua_vector_desc = desc;
        obs->ua_vector_valid = valid && !empty;
        obs->ua_vector_misaligned = !valid || empty;
        obs->ua_vector_first_qs = qs;
        obs->ua_vector_first_fn = fn;
        obs->ua_vector_first_pos = pos;
        obs->ua_vector_block_generation = block;
        obs->ua_vector_block_first_qs = qs;
        obs->ua_vector_block_fn = fn; obs->ua_vector_block_pos = pos;
        obs->ua_vector_block_burst = burst; obs->ua_vector_block_lane = lane;
        obs->ua_vector_block_words = 0;
    } else if (!valid || empty || qs != obs->ua_vector_last_qs + 1u) {
        obs->ua_vector_valid = 0;
        obs->ua_vector_misaligned = 1;
    }
    if (empty) ++obs->ua_vector_no_data;
    if (!valid || empty) ++obs->ua_vector_underrun;
    if (obs->ua_vector_block_words && block != obs->ua_vector_block_generation) {
        if (obs->ua_vector_block_words != 32u) obs->ua_vector_misaligned = 1;
        ++obs->ua_vector_block_count;
        if (obs->ua_vector_windows < obs->ua_vector_max_windows)
            rf_trace_ua_p03_block(obs->ua_vector_token,
                                  obs->ua_vector_block_generation,
                                  obs->ua_vector_block_words,
                                  (unsigned long long)obs->ua_vector_block_first_qs,
                                  (unsigned long long)obs->ua_vector_block_last_qs,
                                  obs->ua_vector_block_fn,
                                  obs->ua_vector_block_pos,
                                  obs->ua_vector_block_burst,
                                  obs->ua_vector_block_lane);
        obs->ua_vector_block_generation = block;
        obs->ua_vector_block_first_qs = qs;
        obs->ua_vector_block_fn = fn; obs->ua_vector_block_pos = pos;
        obs->ua_vector_block_burst = burst; obs->ua_vector_block_lane = lane;
        obs->ua_vector_block_words = 0;
    }
    obs->ua_vector_hash ^= (uint32_t)(value & 0xFFu);
    obs->ua_vector_hash *= 16777619u;
    obs->ua_vector_hash ^= (uint32_t)(value >> 8);
    obs->ua_vector_hash *= 16777619u;
    obs->ua_vector_last_qs = qs;
    obs->ua_vector_block_last_qs = qs;
    ++obs->ua_vector_block_words;
    ++obs->ua_vector_words;
    if (obs->ua_vector_words == 608u) {
        if (obs->ua_vector_block_words != 32u) obs->ua_vector_misaligned = 1;
        ++obs->ua_vector_block_count;
        if (obs->ua_vector_windows < obs->ua_vector_max_windows)
            rf_trace_ua_p03_block(obs->ua_vector_token,
                                  obs->ua_vector_block_generation,
                                  obs->ua_vector_block_words,
                                  (unsigned long long)obs->ua_vector_block_first_qs,
                                  (unsigned long long)obs->ua_vector_block_last_qs,
                                  obs->ua_vector_block_fn,
                                  obs->ua_vector_block_pos,
                                  obs->ua_vector_block_burst,
                                  obs->ua_vector_block_lane);
        if (obs->ua_vector_windows < obs->ua_vector_max_windows) {
            rf_trace_ua_p03_window(
                obs->ua_vector_windows++, obs->ua_vector_token,
                obs->ua_vector_block_count, obs->ua_vector_hash,
                obs->ua_vector_expected_hash,
                obs->ua_vector_hash == obs->ua_vector_expected_hash ? 1u : 0u,
                (unsigned long long)obs->ua_vector_first_qs,
                (unsigned long long)obs->ua_vector_last_qs,
                obs->ua_vector_first_fn, obs->ua_vector_first_pos,
                obs->ua_vector_valid ? 1u : 0u,
                obs->ua_vector_misaligned ? 1u : 0u,
                obs->ua_vector_no_data, obs->ua_vector_underrun);
        }
        obs->ua_vector_words = 0u;
        obs->ua_vector_armed = 0;
    }
}

/* Phase 9.8y: enabled (BTS-owned since 9.11l). */

int cobba_rf_ua_vectortrace_enabled(CobbaRfOwner *o)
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
    return obs->ua_vectortrace_on;
}


/* Phase 9.8z: hash-words (BTS-owned since 9.11l). */

uint32_t rf_ua_vector_hash_words(const int16_t wave[4][336][2],
                                        unsigned burst)
{
    uint32_t h = 2166136261u;
    /* A normal burst is 672 serialized I/Q words.  Hash the 608-word
     * physical capture span (the receiver's guard-trimmed vector), keeping
     * this strictly observational and deterministic. */
    for (unsigned i = 0; i < 608u; ++i) {
        uint16_t w = (uint16_t)wave[burst][i >> 1][i & 1u];
        h ^= (uint32_t)(w & 0xFFu); h *= 16777619u;
        h ^= (uint32_t)(w >> 8); h *= 16777619u;
    }
    return h;
}

/* Phase 9.8z: ua-trace-take (BTS-owned since 9.11l). */

int rf_ua_trace_take(CobbaObserverState *ob)
{
    if (!ob->ua_trace_on || ob->ua_trace_left == 0u)
        return 0;
    --ob->ua_trace_left;
    return 1;
}

/* Phase 9.8z: agch-trace-take (BTS-owned since 9.11l). */

int rf_agch_trace_take(CobbaObserverState *ob)
{
    if (!ob->agch_trace_on || ob->agch_trace_left == 0u)
        return 0;
    --ob->agch_trace_left;
    return 1;
}

/* Phase 9.9c: ua-result-name (BTS-owned since 9.11l). */

const char *rf_ua_result_name(unsigned r)
{
    switch (r) {
    case RF_UA_RES_PENDING: return "pending";
    case RF_UA_RES_ASSIGNMENT: return "assignment";
    case RF_UA_RES_SABM: return "sabm";
    case RF_UA_RES_FN: return "fn";
    case RF_UA_RES_DEADLINE: return "fn-deadline";
    case RF_UA_RES_ACCEPTED: return "accepted";
    default: return "invalid";
    }
}
