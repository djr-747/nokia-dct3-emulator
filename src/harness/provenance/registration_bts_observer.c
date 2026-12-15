#include "harness/provenance/registration_bts_observer.h"

#include <string.h>

static void clear_chain(GsmBtsRegistrationObserver *observer)
{
    observer->assignment_generation = 0u;
    observer->lu_seq = 0u;
    observer->lu_source_seq = 0u;
    observer->release_seq = 0u;
    observer->release_source_seq = 0u;
    observer->release_ack_source_seq = 0u;
    observer->disc_seq = 0u;
    observer->disc_source_seq = 0u;
    observer->disc_ack_source_seq = 0u;
}

static void clear_all(GsmBtsRegistrationObserver *observer,
                      GsmBtsRegistrationStage stage)
{
    memset(observer, 0, sizeof *observer);
    observer->stage = stage;
}

static int cell_identity_valid(const GsmBtsRegistrationLedger *ledger)
{
    /* These are the same BTS-side current-cell gates used by the service
     * path. BSIC zero is a valid GSM identity. */
    return ledger->config_epoch != 0u && ledger->cell.arfcn != 0u &&
           ledger->cell.arfcn <= 1023u && ledger->cell.bsic < 64u &&
           ledger->bts_timeline != 0u && ledger->bts_locked != 0u &&
           ledger->bts_cfg_frozen != 0u;
}

int gsm_bts_registration_served_cell_evident(
    const GsmBtsRegistrationLedger *ledger)
{
    /* Served-cell evidence for flows (ROM6 DSP-side SCH) that never take
     * the host lock commit: cell basics are live, the BTS has handed this
     * phone a channel, and its LU was accepted. An accepted LU is the bar
     * because a bare assignment can predate any attach. */
    if (!ledger)
        return 0;
    return ledger->config_epoch != 0u && ledger->cell.arfcn != 0u &&
           ledger->cell.arfcn <= 1023u && ledger->cell.bsic < 64u &&
           ledger->bts_timeline != 0u &&
           ledger->assignment.valid != 0u &&
           ledger->assignment.generation != 0u &&
           ledger->lu_accept.seq != 0u;
}

static int cell_identity_equal(const GsmBtsConfig *a, const GsmBtsConfig *b)
{
    return memcmp(a->plmn, b->plmn, sizeof a->plmn) == 0 &&
           a->lac == b->lac && a->cid == b->cid &&
           a->arfcn == b->arfcn && a->bsic == b->bsic;
}

/* A voice (TCH) assignment on the same cell/epoch is the expected BTS-side
 * state during a call, not contradictory evidence: only SDCCH/8 carries
 * the MM signalling the tuple matcher tracks, but the phone stays
 * registered on this cell while it holds the traffic channel. */
static int assignment_same_cell_epoch(const GsmBtsRxAssignment *assignment,
                                       const GsmBtsRegistrationObserver *observer)
{
    return assignment->generation != 0u &&
           assignment->config_epoch == observer->config_epoch &&
           assignment->arfcn == observer->cell.arfcn &&
           assignment->bsic == observer->cell.bsic &&
           assignment->arfcn != 0u && assignment->arfcn <= 1023u &&
           assignment->bsic < 64u;
}

static int assignment_tuple_matches(const GsmBtsRxAssignment *assignment,
                                    const GsmBtsRegistrationObserver *observer)
{
    /* LU/registration signaling runs on the SDCCH/8 dedicated assignment,
     * never on a TCH (channel_type 1 carries voice, not MM). This mirrors
     * the production admission matcher rf_dedicated_assignment_matches. */
    return assignment->generation != 0u &&
           assignment->config_epoch == observer->config_epoch &&
           assignment->arfcn == observer->cell.arfcn &&
           assignment->bsic == observer->cell.bsic &&
           assignment->channel_type == 8u && assignment->tn < 8u &&
           assignment->subslot == 0u && assignment->tsc < 8u &&
           assignment->arfcn != 0u && assignment->arfcn <= 1023u &&
           assignment->bsic < 64u;
}

static int assignment_current(const GsmBtsRegistrationLedger *ledger,
                              const GsmBtsRegistrationObserver *observer)
{
    const GsmBtsRxAssignment *assignment = &ledger->assignment;

    return assignment->valid && assignment->locked &&
           assignment->config_frozen &&
           assignment_tuple_matches(assignment, observer);
}

/* BTS-visible registration readiness for call/SMS adapter arming: a
 * delivered, history-valid LU accept on the current cell epoch. A real BTS
 * pages from this fact alone — never from handset MMI bytes. Deliberately
 * independent of any dedicated assignment so an idle (post-release) phone
 * still reads registered; the delivered LU record survives channel teardown
 * while its cell epoch matches. */
int gsm_bts_registration_lu_current(const GsmBtsRegistrationLedger *ledger)
{
    return ledger && gsm_bts_lu_accept_current(&ledger->lu_accept,
                                               ledger->config_epoch);
}

static int event_tuple_matches(uint32_t cfg_epoch, unsigned generation,
                               uint16_t arfcn, uint8_t bsic,
                               uint8_t tn, uint8_t subslot, uint8_t tsc,
                               const GsmBtsRxAssignment *assignment,
                               const GsmBtsRegistrationObserver *observer)
{
    return cfg_epoch == observer->config_epoch &&
           generation != 0u && generation == assignment->generation &&
           arfcn == assignment->arfcn && bsic == assignment->bsic &&
           tn == assignment->tn && subslot == assignment->subslot &&
           tsc == assignment->tsc &&
           assignment_tuple_matches(assignment, observer);
}

static int lu_delivered_current(const GsmBtsRegistrationLedger *ledger,
                                const GsmBtsRegistrationObserver *observer)
{
    const GsmBtsLuAccept *lu = &ledger->lu_accept;
    const GsmBtsRxAssignment *assignment = &ledger->assignment;

    return assignment_current(ledger, observer) &&
           lu->delivered != 0u && lu->history_valid != 0u &&
           lu->pending == 0u && lu->air_pending == 0u && lu->seq != 0u &&
           lu->source_seq != 0u &&
           event_tuple_matches(lu->cfg_epoch, lu->assignment_generation,
                               lu->arfcn, lu->bsic, lu->tn, lu->subslot,
                               lu->tsc, assignment, observer);
}

static int release_metadata_current(const GsmBtsRelease *release,
                                    const GsmBtsRxAssignment *assignment,
                                    const GsmBtsRegistrationObserver *observer)
{
    return event_tuple_matches(release->cfg_epoch,
                               release->assignment_generation,
                               release->arfcn, release->bsic, release->tn,
                               release->subslot, release->tsc, assignment,
                               observer);
}

static int release_ack_current(const GsmBtsRegistrationLedger *ledger,
                               const GsmBtsRegistrationObserver *observer)
{
    const GsmBtsRelease *release = &ledger->release;
    const GsmBtsRxAssignment *assignment = &ledger->assignment;

    return assignment_current(ledger, observer) &&
           release->ack_valid != 0u && release->seq != 0u &&
           release->source_seq != 0u &&
           release->source_seq == release->ack_source_seq &&
           release->ack_source_seq != observer->lu_source_seq &&
           release_metadata_current(release, assignment, observer);
}

static int release_delivered_current(const GsmBtsRegistrationLedger *ledger,
                                     const GsmBtsRegistrationObserver *observer)
{
    const GsmBtsRelease *release = &ledger->release;
    const GsmBtsRxAssignment *assignment = &ledger->assignment;

    return assignment_current(ledger, observer) &&
           release->delivered != 0u && release->history_valid != 0u &&
           release->pending == 0u && release->air_pending == 0u &&
           release->ack_valid != 0u && release->seq != 0u &&
           release->ack_source_seq != 0u &&
           (observer->release_seq == 0u ||
            (release->seq == observer->release_seq &&
             release->source_seq == observer->release_source_seq &&
             release->ack_source_seq == observer->release_ack_source_seq)) &&
           release_metadata_current(release, assignment, observer);
}

static int release_handset_ack_current(
    const GsmBtsRegistrationLedger *ledger,
    const GsmBtsRegistrationObserver *observer)
{
    const GsmBtsRelease *release = &ledger->release;
    const GsmBtsRxAssignment *assignment = &ledger->assignment;

    return assignment_current(ledger, observer) &&
           release->disc_ack_valid != 0u &&
           release->await_disc == GSM_BTS_RELEASE_DISC_GATE_RR &&
           release->disc_ack_source_seq != 0u &&
           release->disc_ack_source_seq != release->ack_source_seq &&
           (observer->disc_ack_source_seq == 0u ||
            release->disc_ack_source_seq == observer->disc_ack_source_seq) &&
           (observer->release_seq == 0u ||
            (release->seq == observer->release_seq &&
             release->source_seq == observer->release_source_seq &&
             release->ack_source_seq == observer->release_ack_source_seq)) &&
           release_delivered_current(ledger, observer) &&
           release_metadata_current(release, assignment, observer);
}

static int disc_delivered_current(const GsmBtsRegistrationLedger *ledger,
                                  const GsmBtsRegistrationObserver *observer)
{
    const GsmBtsDisc *disc = &ledger->disc;
    const GsmBtsRxAssignment *assignment = &ledger->assignment;

    return assignment_current(ledger, observer) &&
           ledger->release.await_disc == 0u &&
           disc->delivered != 0u && disc->history_valid != 0u &&
           disc->pending == 0u && disc->air_pending == 0u &&
           disc->seq != 0u && disc->source_seq != 0u &&
           (observer->disc_seq == 0u ||
            (disc->seq == observer->disc_seq &&
             disc->source_seq == observer->disc_source_seq)) &&
           disc->release_ack_source_seq == observer->disc_ack_source_seq &&
           disc->release_ack_source_seq != 0u &&
           event_tuple_matches(disc->cfg_epoch, disc->assignment_generation,
                               disc->arfcn, disc->bsic, disc->tn,
                               disc->subslot, disc->tsc, assignment,
                               observer);
}

static int ledgers_cleared_after_disc(
    const GsmBtsRegistrationLedger *ledger,
    const GsmBtsRegistrationObserver *observer)
{
    const GsmBtsRelease *release = &ledger->release;
    const GsmBtsDisc *disc = &ledger->disc;
    const int histories_remain =
        release->delivered != 0u && release->history_valid != 0u &&
        release->await_disc == 0u &&
        release->cfg_epoch == observer->config_epoch &&
        release->ack_valid != 0u && release->disc_ack_valid != 0u &&
        release->seq == observer->release_seq &&
        release->source_seq == observer->release_source_seq &&
        release->ack_source_seq == observer->release_ack_source_seq &&
        release->disc_ack_source_seq == observer->disc_ack_source_seq &&
        disc->delivered != 0u && disc->history_valid != 0u &&
        disc->cfg_epoch == observer->config_epoch &&
        disc->seq == observer->disc_seq &&
        disc->source_seq == observer->disc_source_seq &&
        disc->release_ack_source_seq == observer->disc_ack_source_seq;
    const int ledgers_fully_cleared =
        release->emitted == 0u && release->delivered == 0u &&
        release->wave_valid == 0u && release->history_valid == 0u &&
        release->ack_valid == 0u && release->await_disc == 0u &&
        release->disc_ack_valid == 0u && release->seq == 0u &&
        release->source_seq == 0u && release->ack_source_seq == 0u &&
        release->disc_ack_source_seq == 0u && release->cfg_epoch == 0u &&
        release->assignment_generation == 0u &&
        release->native_config_epoch == 0u && disc->emitted == 0u &&
        disc->delivered == 0u && disc->wave_valid == 0u &&
        disc->history_valid == 0u && disc->seq == 0u &&
        disc->source_seq == 0u && disc->release_ack_source_seq == 0u &&
        disc->cfg_epoch == 0u && disc->assignment_generation == 0u &&
        disc->native_config_epoch == 0u;

    return !ledger->assignment.valid && release->pending == 0u &&
           release->air_pending == 0u && disc->pending == 0u &&
           disc->air_pending == 0u && disc->deferred_teardown_seq == 0u &&
           (histories_remain || ledgers_fully_cleared);
}

int gsm_bts_registration_observer_restore_idle(GsmBtsRegistrationObserver *observer,
                                               const GsmBtsRegistrationLedger *ledger)
{
    if (!observer || observer->stage != GSM_BTS_REGISTRATION_BARRIER ||
        !gsm_bts_registration_lu_current(ledger) || !ledger->bts_timeline)
        return 0;

    const GsmBtsLuAccept *lu = &ledger->lu_accept;
    const GsmBtsRelease *release = &ledger->release;
    const GsmBtsDisc *disc = &ledger->disc;
    if (lu->pending || lu->air_pending || !lu->assignment_generation ||
        lu->assignment_generation != release->assignment_generation ||
        lu->assignment_generation != disc->assignment_generation ||
        lu->native_config_epoch != release->native_config_epoch ||
        lu->native_config_epoch != disc->native_config_epoch ||
        lu->arfcn == 0u || lu->arfcn > 1023u || lu->bsic >= 64u ||
        lu->arfcn != ledger->cell.arfcn || lu->bsic != ledger->cell.bsic ||
        lu->arfcn != release->arfcn || lu->arfcn != disc->arfcn ||
        lu->bsic != release->bsic || lu->bsic != disc->bsic ||
        lu->tn >= 8u || lu->subslot != 0u || lu->tsc >= 8u ||
        lu->tn != release->tn || lu->tn != disc->tn ||
        lu->subslot != release->subslot || lu->subslot != disc->subslot ||
        lu->tsc != release->tsc || lu->tsc != disc->tsc ||
        !release->seq || !disc->seq || !disc->source_seq ||
        release->source_seq != release->ack_source_seq ||
        !release->ack_source_seq || release->ack_source_seq == lu->source_seq ||
        !release->disc_ack_source_seq || release->disc_ack_source_seq == release->ack_source_seq ||
        !lu->block_start_qs || lu->block_start_qs >= release->block_start_qs ||
        release->block_start_qs >= disc->block_start_qs)
        return 0;

    /* Reuse the terminal-history check. Nonzero tokens above exclude its
     * cleared-ledger branch, which needs a previously observed live edge. */
    const GsmBtsRegistrationObserver restored = {
        .stage = GSM_BTS_REGISTRATION_COMPLETE,
        .have_identity = 1u,
        .config_epoch = ledger->config_epoch,
        .cell = ledger->cell,
        .assignment_generation = lu->assignment_generation,
        .lu_seq = lu->seq,
        .lu_source_seq = lu->source_seq,
        .release_seq = release->seq,
        .release_source_seq = release->source_seq,
        .release_ack_source_seq = release->ack_source_seq,
        .disc_ack_source_seq = release->disc_ack_source_seq,
        .disc_seq = disc->seq,
        .disc_source_seq = disc->source_seq,
    };
    if (!ledgers_cleared_after_disc(ledger, &restored))
        return 0;
    *observer = restored;
    return 1;
}

static uint64_t fingerprint_mix(uint64_t hash, uint64_t value)
{
    hash ^= value;
    return hash * UINT64_C(1099511628211);
}

static uint64_t snapshot_fingerprint(const GsmBtsRegistrationLedger *ledger)
{
    const GsmBtsRxAssignment *a = &ledger->assignment;
    const GsmBtsLuAccept *lu = &ledger->lu_accept;
    const GsmBtsRelease *release = &ledger->release;
    const GsmBtsDisc *disc = &ledger->disc;
    uint64_t hash = UINT64_C(1469598103934665603);

#define MIX(value) hash = fingerprint_mix(hash, (uint64_t)(value))
    MIX(ledger->config_epoch);
    MIX(ledger->bts_timeline);
    MIX(ledger->bts_locked);
    MIX(ledger->bts_cfg_frozen);
    MIX(a->generation); MIX(a->config_epoch); MIX(a->valid);
    MIX(a->locked); MIX(a->config_frozen); MIX(a->channel_type);
    MIX(a->tn); MIX(a->subslot); MIX(a->tsc); MIX(a->arfcn); MIX(a->bsic);
    MIX(lu->pending); MIX(lu->air_pending); MIX(lu->delivered);
    MIX(lu->history_valid); MIX(lu->seq); MIX(lu->source_seq);
    MIX(lu->cfg_epoch); MIX(lu->assignment_generation);
    MIX(lu->arfcn); MIX(lu->bsic); MIX(lu->tn); MIX(lu->subslot); MIX(lu->tsc);
    MIX(release->pending); MIX(release->air_pending); MIX(release->delivered);
    MIX(release->history_valid); MIX(release->ack_valid);
    MIX(release->await_disc); MIX(release->disc_ack_valid);
    MIX(release->seq); MIX(release->source_seq); MIX(release->ack_source_seq);
    MIX(release->disc_ack_source_seq); MIX(release->cfg_epoch);
    MIX(release->assignment_generation); MIX(release->arfcn);
    MIX(release->bsic); MIX(release->tn); MIX(release->subslot); MIX(release->tsc);
    MIX(disc->pending); MIX(disc->air_pending); MIX(disc->delivered);
    MIX(disc->history_valid); MIX(disc->seq); MIX(disc->source_seq);
    MIX(disc->release_ack_source_seq); MIX(disc->cfg_epoch);
    MIX(disc->assignment_generation); MIX(disc->arfcn);
    MIX(disc->bsic); MIX(disc->tn); MIX(disc->subslot); MIX(disc->tsc);
#undef MIX
    return hash;
}

static void capture_baseline(GsmBtsRegistrationObserver *observer,
                             const GsmBtsRegistrationLedger *ledger)
{
    observer->baseline_assignment_generation = ledger->assignment.generation;
    /* A retained LU receipt from the previous cell cannot establish the
     * sequence baseline for a new epoch. Both counters may restart. */
    const int lu_in_epoch = ledger->lu_accept.cfg_epoch == observer->config_epoch;
    observer->baseline_lu_seq = lu_in_epoch ? ledger->lu_accept.seq : 0u;
    observer->baseline_lu_source_seq = lu_in_epoch ? ledger->lu_accept.source_seq : 0u;
    observer->baseline_release_seq = ledger->release.seq;
    observer->baseline_release_source_seq = ledger->release.source_seq;
    observer->baseline_release_ack_source_seq =
        ledger->release.ack_source_seq;
    observer->baseline_disc_seq = ledger->disc.seq;
    observer->baseline_disc_source_seq = ledger->disc.source_seq;
    observer->baseline_disc_ack_source_seq =
        ledger->release.disc_ack_source_seq;
    observer->baseline_assignment_current = assignment_current(ledger, observer);
    observer->baseline_lu_delivered = lu_delivered_current(ledger, observer);
    observer->baseline_release_ack = release_ack_current(ledger, observer);
    observer->baseline_release_delivered =
        release_delivered_current(ledger, observer);
    observer->baseline_release_handset_ack =
        release_handset_ack_current(ledger, observer);
    observer->baseline_disc_delivered = disc_delivered_current(ledger, observer);
}

static int new_assignment_edge(const GsmBtsRegistrationObserver *observer,
                               const GsmBtsRegistrationLedger *ledger)
{
    return assignment_current(ledger, observer) &&
           ((observer->baseline_assignment_generation == 0u &&
             !observer->baseline_assignment_current) ||
            ledger->assignment.generation !=
                observer->baseline_assignment_generation);
}

static int new_lu_edge(const GsmBtsRegistrationObserver *observer,
                       const GsmBtsRegistrationLedger *ledger)
{
    return lu_delivered_current(ledger, observer) &&
           ((!observer->baseline_lu_seq && !observer->baseline_lu_source_seq &&
             !observer->baseline_lu_delivered) ||
            ledger->lu_accept.seq != observer->baseline_lu_seq ||
            ledger->lu_accept.source_seq != observer->baseline_lu_source_seq);
}

static int new_release_edge(const GsmBtsRegistrationObserver *observer,
                            const GsmBtsRegistrationLedger *ledger)
{
    return release_ack_current(ledger, observer) &&
           ((!observer->baseline_release_seq &&
             !observer->baseline_release_ack_source_seq &&
             !observer->baseline_release_ack) ||
            ledger->release.seq != observer->baseline_release_seq ||
            ledger->release.source_seq != observer->baseline_release_source_seq ||
            ledger->release.ack_source_seq !=
                observer->baseline_release_ack_source_seq);
}

static int new_release_delivery(const GsmBtsRegistrationObserver *observer,
                                const GsmBtsRegistrationLedger *ledger)
{
    return release_delivered_current(ledger, observer) &&
           ((!observer->baseline_release_seq &&
             !observer->baseline_release_source_seq &&
             !observer->baseline_release_delivered) ||
            ledger->release.seq != observer->baseline_release_seq ||
            ledger->release.source_seq != observer->baseline_release_source_seq ||
            ledger->release.ack_source_seq !=
                observer->baseline_release_ack_source_seq);
}

static int new_release_handset_ack(
    const GsmBtsRegistrationObserver *observer,
    const GsmBtsRegistrationLedger *ledger)
{
    return release_handset_ack_current(ledger, observer) &&
           ((!observer->baseline_release_seq &&
             !observer->baseline_disc_ack_source_seq &&
             !observer->baseline_release_handset_ack) ||
            ledger->release.seq != observer->baseline_release_seq ||
            ledger->release.source_seq != observer->baseline_release_source_seq ||
            ledger->release.disc_ack_source_seq !=
                observer->baseline_disc_ack_source_seq);
}

static int new_disc_delivery(const GsmBtsRegistrationObserver *observer,
                             const GsmBtsRegistrationLedger *ledger)
{
    return disc_delivered_current(ledger, observer) &&
           ((!observer->baseline_disc_seq &&
             !observer->baseline_disc_source_seq &&
             !observer->baseline_disc_delivered) ||
            ledger->disc.seq != observer->baseline_disc_seq ||
            ledger->disc.source_seq != observer->baseline_disc_source_seq);
}

static void latch_lu(GsmBtsRegistrationObserver *observer,
                     const GsmBtsRegistrationLedger *ledger)
{
    observer->assignment_generation = ledger->assignment.generation;
    observer->lu_seq = ledger->lu_accept.seq;
    observer->lu_source_seq = ledger->lu_accept.source_seq;
}

static void latch_release(GsmBtsRegistrationObserver *observer,
                          const GsmBtsRegistrationLedger *ledger)
{
    observer->release_seq = ledger->release.seq;
    observer->release_source_seq = ledger->release.source_seq;
    observer->release_ack_source_seq = ledger->release.ack_source_seq;
}

static void latch_disc(GsmBtsRegistrationObserver *observer,
                       const GsmBtsRegistrationLedger *ledger)
{
    observer->disc_seq = ledger->disc.seq;
    observer->disc_source_seq = ledger->disc.source_seq;
}

void gsm_bts_registration_observer_init(GsmBtsRegistrationObserver *observer)
{
    if (!observer)
        return;
    clear_all(observer, GSM_BTS_REGISTRATION_BARRIER);
}

GsmBtsRegistrationStage gsm_bts_registration_observer_step(
    GsmBtsRegistrationObserver *observer,
    const GsmBtsRegistrationLedger *ledger,
    GsmBtsRegistrationBarrier barrier)
{
    if (!observer)
        return GSM_BTS_REGISTRATION_UNKNOWN;

    if (barrier != GSM_BTS_REGISTRATION_NO_BARRIER &&
        barrier != GSM_BTS_REGISTRATION_RESET_BARRIER &&
        barrier != GSM_BTS_REGISTRATION_LOAD_BARRIER) {
        clear_all(observer, GSM_BTS_REGISTRATION_UNKNOWN);
        return observer->stage;
    }
    if (barrier != GSM_BTS_REGISTRATION_NO_BARRIER) {
        clear_all(observer, GSM_BTS_REGISTRATION_BARRIER);
        return observer->stage;
    }
    if (!ledger) {
        clear_all(observer, GSM_BTS_REGISTRATION_UNKNOWN);
        return observer->stage;
    }
    if (!cell_identity_valid(ledger) && !observer->have_identity) {
        /* The ROM6 DSP flow routes SCH through DSP-side state that never
         * takes the host lock commit, so cell_identity_valid never becomes
         * true even while the BTS demonstrably serves the cell. Bootstrap
         * identity from that served evidence instead of parking at UNKNOWN.
         * Baselines stay zero (fresh observer) so the recorded exchange
         * reads as new edges and the chain can still reach COMPLETE.
         * ROM4 always locks before any assignment/LU exists, so its first
         * valid sample still takes the latch path below unchanged. */
        if (gsm_bts_registration_served_cell_evident(ledger)) {
            observer->have_identity = 1u;
            observer->config_epoch = ledger->config_epoch;
            observer->cell = ledger->cell;
            observer->stage = GSM_BTS_REGISTRATION_CELL_CURRENT;
            return observer->stage;
        }
        clear_all(observer, GSM_BTS_REGISTRATION_UNKNOWN);
        return observer->stage;
    }

    if (observer->have_identity) {
        if (ledger->config_epoch != observer->config_epoch ||
            !cell_identity_equal(&ledger->cell, &observer->cell)) {
            clear_all(observer, GSM_BTS_REGISTRATION_UNKNOWN);
            return observer->stage;
        }
    } else {
        observer->have_identity = 1u;
        observer->config_epoch = ledger->config_epoch;
        observer->cell = ledger->cell;
        clear_chain(observer);
        capture_baseline(observer, ledger);
        observer->have_snapshot = 1u;
        observer->baseline_guard_active = 1u;
        observer->last_snapshot_fingerprint = snapshot_fingerprint(ledger);
        observer->stage = GSM_BTS_REGISTRATION_CELL_CURRENT;
        return observer->stage;
    }

    /* A structurally present assignment with a stale cell/epoch is not an
     * incomplete assignment: it is contradictory evidence and fails closed.
     * A voice assignment on the same cell/epoch is exempt once the ledger
     * carries delivered LU history there: the BTS keeps a registered phone
     * on its traffic channel while MM state is unchanged, so the SDCCH/8
     * tuple going quiet mid-call must not reset identity. Without LU
     * history a bare traffic channel still proves nothing and fails
     * closed. */
    if (ledger->assignment.valid &&
        !assignment_tuple_matches(&ledger->assignment, observer) &&
        !(assignment_same_cell_epoch(&ledger->assignment, observer) &&
          gsm_bts_registration_lu_current(ledger))) {
        clear_all(observer, GSM_BTS_REGISTRATION_UNKNOWN);
        return observer->stage;
    }

    if (observer->baseline_guard_active) {
        uint64_t fingerprint = snapshot_fingerprint(ledger);
        if (observer->have_snapshot &&
            observer->last_snapshot_fingerprint == fingerprint)
            return observer->stage;
        observer->have_snapshot = 1u;
        observer->last_snapshot_fingerprint = fingerprint;
    }

    if (ledger->assignment.valid && observer->assignment_generation != 0u &&
        ledger->assignment.generation != observer->assignment_generation &&
        observer->stage >= GSM_BTS_REGISTRATION_ASSIGNMENT_CURRENT) {
        clear_chain(observer);
        observer->stage = GSM_BTS_REGISTRATION_CELL_CURRENT;
        return observer->stage;
    }

    /* A newly queued LU changes the producer identity before its air
     * delivery. Detect that pending edge too; otherwise an old release ACK
     * could be associated with a later LU merely because the new LU is not
     * delivered yet. */
    if (observer->stage >= GSM_BTS_REGISTRATION_LU_DELIVERED &&
        ledger->lu_accept.seq != 0u && ledger->lu_accept.source_seq != 0u &&
        (ledger->lu_accept.seq != observer->lu_seq ||
         ledger->lu_accept.source_seq != observer->lu_source_seq)) {
        clear_chain(observer);
        observer->stage = GSM_BTS_REGISTRATION_CELL_CURRENT;
        return observer->stage;
    }

    if (observer->stage >= GSM_BTS_REGISTRATION_HANDSET_RR_ACK &&
        ledger->release.seq != 0u && ledger->release.ack_source_seq != 0u &&
        (ledger->release.seq != observer->release_seq ||
         ledger->release.source_seq != observer->release_source_seq ||
         ledger->release.ack_source_seq != observer->release_ack_source_seq)) {
        clear_chain(observer);
        observer->stage = GSM_BTS_REGISTRATION_CELL_CURRENT;
        return observer->stage;
    }

    if (observer->stage == GSM_BTS_REGISTRATION_HANDSET_RELEASE_ACK &&
        ledger->disc.seq != 0u && ledger->disc.source_seq != 0u) {
        if (observer->disc_seq == 0u) {
            observer->disc_seq = ledger->disc.seq;
            observer->disc_source_seq = ledger->disc.source_seq;
        } else if (ledger->disc.seq != observer->disc_seq ||
                   ledger->disc.source_seq != observer->disc_source_seq) {
            clear_chain(observer);
            observer->stage = GSM_BTS_REGISTRATION_CELL_CURRENT;
            return observer->stage;
        }
    }

    switch (observer->stage) {
    case GSM_BTS_REGISTRATION_CELL_CURRENT:
        if (new_assignment_edge(observer, ledger) ||
            new_lu_edge(observer, ledger)) {
            observer->assignment_generation = ledger->assignment.generation;
            observer->baseline_guard_active = 0u;
            observer->stage = GSM_BTS_REGISTRATION_ASSIGNMENT_CURRENT;
        }
        break;
    case GSM_BTS_REGISTRATION_ASSIGNMENT_CURRENT:
        if (new_lu_edge(observer, ledger)) {
            latch_lu(observer, ledger);
            observer->baseline_guard_active = 0u;
            observer->stage = GSM_BTS_REGISTRATION_LU_DELIVERED;
        }
        break;
    case GSM_BTS_REGISTRATION_LU_DELIVERED:
        if (new_release_edge(observer, ledger)) {
            latch_release(observer, ledger);
            observer->baseline_guard_active = 0u;
            observer->stage = GSM_BTS_REGISTRATION_HANDSET_RR_ACK;
        }
        break;
    case GSM_BTS_REGISTRATION_HANDSET_RR_ACK:
        if (new_release_delivery(observer, ledger)) {
            observer->baseline_guard_active = 0u;
            observer->stage = GSM_BTS_REGISTRATION_RELEASE_DELIVERED;
        }
        break;
    case GSM_BTS_REGISTRATION_RELEASE_DELIVERED:
        if (new_release_handset_ack(observer, ledger)) {
            observer->disc_ack_source_seq = ledger->release.disc_ack_source_seq;
            observer->baseline_guard_active = 0u;
            observer->stage = GSM_BTS_REGISTRATION_HANDSET_RELEASE_ACK;
        }
        break;
    case GSM_BTS_REGISTRATION_HANDSET_RELEASE_ACK:
        if (new_disc_delivery(observer, ledger)) {
            latch_disc(observer, ledger);
            observer->baseline_guard_active = 0u;
            observer->stage = GSM_BTS_REGISTRATION_DISC_DELIVERED;
        } else if (ledgers_cleared_after_disc(ledger, observer)) {
            /* DISC delivery and assignment teardown land in the same BTS
             * service tick (rf_disc_complete_teardown runs right after
             * delivered++), so a post-tick sampler never observes the
             * delivered-with-assignment intermediate. The cleared state
             * with matching delivered histories is the same ordered
             * evidence: the DISC edge must have completed for these
             * tokens to be retained without an assignment. */
            observer->stage = GSM_BTS_REGISTRATION_COMPLETE;
        }
        break;
    case GSM_BTS_REGISTRATION_DISC_DELIVERED:
        if (ledgers_cleared_after_disc(ledger, observer))
            observer->stage = GSM_BTS_REGISTRATION_COMPLETE;
        break;
    case GSM_BTS_REGISTRATION_COMPLETE:
        /* A new assignment is a new ordered chain; a clear snapshot remains
         * complete only while the cell/epoch barrier is unchanged. */
        if (assignment_current(ledger, observer) &&
            ledger->assignment.generation != observer->assignment_generation) {
            clear_chain(observer);
            observer->stage = GSM_BTS_REGISTRATION_CELL_CURRENT;
        }
        break;
    case GSM_BTS_REGISTRATION_UNKNOWN:
    case GSM_BTS_REGISTRATION_BARRIER:
        observer->stage = GSM_BTS_REGISTRATION_CELL_CURRENT;
        break;
    }

    return observer->stage;
}
