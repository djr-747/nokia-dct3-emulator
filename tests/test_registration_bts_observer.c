#include "harness/provenance/registration_bts_observer.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static GsmBtsRegistrationLedger base_ledger(void)
{
    GsmBtsRegistrationLedger ledger;

    memset(&ledger, 0, sizeof ledger);
    ledger.config_epoch = 7u;
    ledger.bts_timeline = 1u;
    ledger.bts_locked = 1u;
    ledger.bts_cfg_frozen = 1u;
    ledger.cell.lac = 1u;
    ledger.cell.cid = 1u;
    ledger.cell.arfcn = 1u;
    ledger.cell.bsic = 5u;
    return ledger;
}

static void install_assignment(GsmBtsRegistrationLedger *ledger,
                               uint32_t generation)
{
    GsmBtsRxAssignment *assignment = &ledger->assignment;

    assignment->generation = generation;
    assignment->config_epoch = ledger->config_epoch;
    assignment->valid = 1u;
    assignment->locked = 1u;
    assignment->config_frozen = 1u;
    assignment->channel_type = 8u;
    assignment->tn = 1u;
    assignment->subslot = 0u;
    assignment->tsc = 5u;
    assignment->arfcn = ledger->cell.arfcn;
    assignment->bsic = ledger->cell.bsic;
}

static void install_lu(GsmBtsRegistrationLedger *ledger,
                       uint64_t seq, uint64_t source_seq)
{
    GsmBtsLuAccept *lu = &ledger->lu_accept;
    const GsmBtsRxAssignment *assignment = &ledger->assignment;

    lu->delivered = 1u;
    lu->history_valid = 1u;
    lu->seq = seq;
    lu->source_seq = source_seq;
    lu->cfg_epoch = ledger->config_epoch;
    lu->assignment_generation = assignment->generation;
    lu->arfcn = assignment->arfcn;
    lu->bsic = assignment->bsic;
    lu->tn = assignment->tn;
    lu->subslot = assignment->subslot;
    lu->tsc = assignment->tsc;
}

static void install_release_ack(GsmBtsRegistrationLedger *ledger,
                                uint64_t seq, uint64_t source_seq)
{
    GsmBtsRelease *release = &ledger->release;
    const GsmBtsRxAssignment *assignment = &ledger->assignment;

    release->ack_valid = 1u;
    release->seq = seq;
    release->source_seq = source_seq;
    release->ack_source_seq = source_seq;
    release->cfg_epoch = ledger->config_epoch;
    release->assignment_generation = assignment->generation;
    release->arfcn = assignment->arfcn;
    release->bsic = assignment->bsic;
    release->tn = assignment->tn;
    release->subslot = assignment->subslot;
    release->tsc = assignment->tsc;
}

static void mark_release_delivered(GsmBtsRegistrationLedger *ledger)
{
    ledger->release.delivered = 1u;
    ledger->release.history_valid = 1u;
    ledger->release.pending = 0u;
    ledger->release.air_pending = 0u;
}

static void install_release_ack_of_release(GsmBtsRegistrationLedger *ledger,
                                           uint64_t source_seq)
{
    ledger->release.disc_ack_valid = 1u;
    ledger->release.await_disc = GSM_BTS_RELEASE_DISC_GATE_RR;
    ledger->release.disc_ack_source_seq = source_seq;
}

static void mark_disc_delivered(GsmBtsRegistrationLedger *ledger,
                                uint64_t seq, uint64_t source_seq)
{
    GsmBtsDisc *disc = &ledger->disc;
    const GsmBtsRxAssignment *assignment = &ledger->assignment;

    disc->delivered = 1u;
    disc->history_valid = 1u;
    disc->seq = seq;
    disc->source_seq = source_seq;
    disc->release_ack_source_seq = ledger->release.disc_ack_source_seq;
    disc->cfg_epoch = ledger->config_epoch;
    disc->assignment_generation = assignment->generation;
    disc->arfcn = assignment->arfcn;
    disc->bsic = assignment->bsic;
    disc->tn = assignment->tn;
    disc->subslot = assignment->subslot;
    disc->tsc = assignment->tsc;
}

static void advance_to_lu(GsmBtsRegistrationObserver *observer,
                          GsmBtsRegistrationLedger *ledger)
{
    assert(gsm_bts_registration_observer_step(
               observer, ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_CELL_CURRENT);
    install_assignment(ledger, 10u);
    assert(gsm_bts_registration_observer_step(
               observer, ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_ASSIGNMENT_CURRENT);
    install_lu(ledger, 20u, 30u);
    assert(gsm_bts_registration_observer_step(
               observer, ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_LU_DELIVERED);
}

static void test_first_terminal_snapshot_rejected(void)
{
    GsmBtsRegistrationObserver observer;
    GsmBtsRegistrationLedger ledger = base_ledger();

    gsm_bts_registration_observer_init(&observer);
    install_assignment(&ledger, 10u);
    install_lu(&ledger, 20u, 30u);
    install_release_ack(&ledger, 40u, 31u);
    mark_release_delivered(&ledger);
    install_release_ack_of_release(&ledger, 32u);
    mark_disc_delivered(&ledger, 50u, 33u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_CELL_CURRENT);
    for (unsigned i = 0; i < 4u; ++i)
        assert(gsm_bts_registration_observer_step(
                   &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
               GSM_BTS_REGISTRATION_CELL_CURRENT);
    memset(&ledger.assignment, 0, sizeof ledger.assignment);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_CELL_CURRENT);
    for (unsigned i = 0; i < 3u; ++i)
        assert(gsm_bts_registration_observer_step(
                   &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
               GSM_BTS_REGISTRATION_CELL_CURRENT);
    memset(&ledger.release, 0, sizeof ledger.release);
    memset(&ledger.disc, 0, sizeof ledger.disc);
    for (unsigned i = 0; i < 3u; ++i)
        assert(gsm_bts_registration_observer_step(
                   &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
               GSM_BTS_REGISTRATION_CELL_CURRENT);
}

static void test_normal_order_and_post_disc_clear(void)
{
    GsmBtsRegistrationObserver observer;
    GsmBtsRegistrationLedger ledger = base_ledger();

    gsm_bts_registration_observer_init(&observer);
    advance_to_lu(&observer, &ledger);
    install_release_ack(&ledger, 40u, 31u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_HANDSET_RR_ACK);
    mark_release_delivered(&ledger);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_RELEASE_DELIVERED);
    install_release_ack_of_release(&ledger, 32u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_HANDSET_RELEASE_ACK);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_HANDSET_RELEASE_ACK);
    ledger.release.await_disc = 0u;
    mark_disc_delivered(&ledger, 50u, 33u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_DISC_DELIVERED);
    memset(&ledger.assignment, 0, sizeof ledger.assignment);
    ledger.release.await_disc = 0u;
    ledger.release.pending = 0u;
    ledger.release.air_pending = 0u;
    ledger.disc.pending = 0u;
    ledger.disc.air_pending = 0u;
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_COMPLETE);

    /* Natural teardown may clear the retained ledgers after DISC delivery;
     * only an observer that saw the ordered DISC edge may accept that clear. */
    GsmBtsRegistrationObserver cleared_observer;
    GsmBtsRegistrationLedger cleared_ledger = base_ledger();

    gsm_bts_registration_observer_init(&cleared_observer);
    advance_to_lu(&cleared_observer, &cleared_ledger);
    install_release_ack(&cleared_ledger, 40u, 31u);
    assert(gsm_bts_registration_observer_step(
               &cleared_observer, &cleared_ledger,
               GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_HANDSET_RR_ACK);
    mark_release_delivered(&cleared_ledger);
    assert(gsm_bts_registration_observer_step(
               &cleared_observer, &cleared_ledger,
               GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_RELEASE_DELIVERED);
    install_release_ack_of_release(&cleared_ledger, 32u);
    assert(gsm_bts_registration_observer_step(
               &cleared_observer, &cleared_ledger,
               GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_HANDSET_RELEASE_ACK);
    cleared_ledger.release.await_disc = 0u;
    mark_disc_delivered(&cleared_ledger, 50u, 33u);
    assert(gsm_bts_registration_observer_step(
               &cleared_observer, &cleared_ledger,
               GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_DISC_DELIVERED);
    memset(&cleared_ledger.assignment, 0, sizeof cleared_ledger.assignment);
    memset(&cleared_ledger.release, 0, sizeof cleared_ledger.release);
    memset(&cleared_ledger.disc, 0, sizeof cleared_ledger.disc);
    assert(gsm_bts_registration_observer_step(
               &cleared_observer, &cleared_ledger,
               GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_COMPLETE);
}

/* Production delivers the DISC UA and tears down the SDCCH assignment in
 * the same service tick, so a post-tick sampler jumps straight from the
 * release ACK to the cleared state. The retained delivered histories with
 * matching tokens are the DISC edge; COMPLETE must not need the
 * unobservable delivered-with-assignment intermediate. */
static void test_atomic_disc_teardown_completes(void)
{
    GsmBtsRegistrationObserver observer;
    GsmBtsRegistrationLedger ledger = base_ledger();

    gsm_bts_registration_observer_init(&observer);
    advance_to_lu(&observer, &ledger);
    install_release_ack(&ledger, 40u, 31u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_HANDSET_RR_ACK);
    mark_release_delivered(&ledger);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_RELEASE_DELIVERED);
    install_release_ack_of_release(&ledger, 32u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_HANDSET_RELEASE_ACK);
    ledger.release.await_disc = 0u;
    mark_disc_delivered(&ledger, 50u, 33u);
    ledger.disc.pending = 0u;
    ledger.disc.air_pending = 0u;
    ledger.release.pending = 0u;
    ledger.release.air_pending = 0u;
    /* Same-tick teardown: the delivered histories survive, the dedicated
     * assignment does not. */
    memset(&ledger.assignment, 0, sizeof ledger.assignment);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_COMPLETE);
}

static void test_disc_requires_cleared_release_gate(void)
{
    GsmBtsRegistrationObserver observer;
    GsmBtsRegistrationLedger ledger = base_ledger();

    gsm_bts_registration_observer_init(&observer);
    advance_to_lu(&observer, &ledger);
    install_release_ack(&ledger, 40u, 31u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_HANDSET_RR_ACK);
    mark_release_delivered(&ledger);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_RELEASE_DELIVERED);
    install_release_ack_of_release(&ledger, 32u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_HANDSET_RELEASE_ACK);
    mark_disc_delivered(&ledger, 50u, 33u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_HANDSET_RELEASE_ACK);
    ledger.release.await_disc = 0u;
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_DISC_DELIVERED);
}

static void test_boundaries_and_identity(void)
{
    GsmBtsRegistrationObserver observer;
    GsmBtsRegistrationLedger ledger = base_ledger();

    gsm_bts_registration_observer_init(&observer);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_CELL_CURRENT);
    ledger.cell.cid++;
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_UNKNOWN);
    ledger.cell.cid--;
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_CELL_CURRENT);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_RESET_BARRIER) ==
           GSM_BTS_REGISTRATION_BARRIER);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_LOAD_BARRIER) ==
           GSM_BTS_REGISTRATION_BARRIER);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, (GsmBtsRegistrationBarrier)99) ==
           GSM_BTS_REGISTRATION_UNKNOWN);
    assert(gsm_bts_registration_observer_step(
               &observer, NULL, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_UNKNOWN);
}

static void test_assignment_and_missing_edges_fail_closed(void)
{
    GsmBtsRegistrationObserver observer;
    GsmBtsRegistrationLedger ledger = base_ledger();

    gsm_bts_registration_observer_init(&observer);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_CELL_CURRENT);
    install_assignment(&ledger, 10u);
    ledger.assignment.config_epoch++;
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_UNKNOWN);

    /* A TCH assignment (channel_type 1) never carries MM signaling: the
     * registration lifecycle observes SDCCH/8 only. */
    ledger = base_ledger();
    gsm_bts_registration_observer_init(&observer);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_CELL_CURRENT);
    install_assignment(&ledger, 10u);
    ledger.assignment.channel_type = 1u;
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_UNKNOWN);

    memset(&ledger.assignment, 0, sizeof ledger.assignment);
    ledger.assignment.config_epoch = ledger.config_epoch;
    gsm_bts_registration_observer_init(&observer);
    advance_to_lu(&observer, &ledger);
    ledger.assignment.locked = 0u;
    install_release_ack(&ledger, 39u, 31u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_LU_DELIVERED);
    ledger.assignment.locked = 1u;
    install_release_ack(&ledger, 40u, 30u); /* same token as LU */
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_LU_DELIVERED);
    install_release_ack(&ledger, 40u, 31u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_HANDSET_RR_ACK);
    ledger.release.delivered = 1u;
    ledger.release.history_valid = 1u;
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_RELEASE_DELIVERED);
    ledger.release.await_disc = GSM_BTS_RELEASE_DISC_GATE_MO;
    ledger.release.disc_ack_valid = 1u;
    ledger.release.disc_ack_source_seq = 32u;
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_RELEASE_DELIVERED);
}

static void test_cell_and_tuple_ranges(void)
{
    GsmBtsRegistrationObserver observer;
    GsmBtsRegistrationLedger ledger = base_ledger();

    gsm_bts_registration_observer_init(&observer);
    ledger.bts_locked = 0u;
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_UNKNOWN);

    ledger.bts_locked = 1u;
    gsm_bts_registration_observer_init(&observer);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_CELL_CURRENT);
    install_assignment(&ledger, 10u);
    ledger.assignment.channel_type = 2u;
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_UNKNOWN);

    /* Receiver epochs are legitimately zero; the model-neutral BTS
     * observer must not reject a valid lifecycle for that reason. */
    ledger = base_ledger();
    gsm_bts_registration_observer_init(&observer);
    advance_to_lu(&observer, &ledger);
    assert(ledger.assignment.native_config_epoch == 0u);
    assert(ledger.lu_accept.native_config_epoch == 0u);
    install_release_ack(&ledger, 40u, 31u);
    assert(ledger.release.native_config_epoch == 0u);
    mark_release_delivered(&ledger);
    install_release_ack_of_release(&ledger, 32u);
    mark_disc_delivered(&ledger, 50u, 33u);
    assert(ledger.disc.native_config_epoch == 0u);
}

static void test_replacement_ledgers_fail_closed(void)
{
    GsmBtsRegistrationObserver observer;
    GsmBtsRegistrationLedger ledger = base_ledger();

    gsm_bts_registration_observer_init(&observer);
    advance_to_lu(&observer, &ledger);
    install_release_ack(&ledger, 40u, 31u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_HANDSET_RR_ACK);
    install_release_ack(&ledger, 41u, 32u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_CELL_CURRENT);
}

static void test_repeated_lu_and_reassignment(void)
{
    GsmBtsRegistrationObserver observer;
    GsmBtsRegistrationLedger ledger = base_ledger();

    gsm_bts_registration_observer_init(&observer);
    advance_to_lu(&observer, &ledger);
    ledger.lu_accept.seq = 21u;
    ledger.lu_accept.source_seq = 31u;
    ledger.lu_accept.delivered = 0u;
    ledger.lu_accept.pending = 1u;
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_CELL_CURRENT);
    ledger.lu_accept.pending = 0u;
    ledger.lu_accept.delivered = 1u;
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_ASSIGNMENT_CURRENT);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_LU_DELIVERED);
    install_assignment(&ledger, 11u);
    install_lu(&ledger, 22u, 32u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_CELL_CURRENT);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_ASSIGNMENT_CURRENT);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_LU_DELIVERED);
}

static void test_reused_lu_sequences_after_cell_change(void)
{
    GsmBtsRegistrationObserver observer;
    GsmBtsRegistrationLedger ledger = base_ledger();

    gsm_bts_registration_observer_init(&observer);
    advance_to_lu(&observer, &ledger);

    /* The old LU receipt remains visible while the new cell is acquiring. */
    ledger.config_epoch++;
    ledger.cell.arfcn = 28u;
    ledger.cell.bsic = 13u;
    ledger.assignment.valid = 0u;
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_UNKNOWN);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_CELL_CURRENT);
    install_assignment(&ledger, 11u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_ASSIGNMENT_CURRENT);

    /* Both counters can restart at the same values under the new epoch. */
    install_lu(&ledger, 20u, 30u);
    assert(gsm_bts_registration_observer_step(
               &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER) ==
           GSM_BTS_REGISTRATION_LU_DELIVERED);
}

static void test_lu_current_predicate(void)
{
    /* BTS-visible registration readiness: a delivered, history-valid LU
     * accept on the current cell epoch. Deliberately independent of any
     * dedicated assignment so an idle (post-release) phone still reads
     * registered, and independent of handset MMI bytes. */
    GsmBtsRegistrationLedger ledger = base_ledger();

    assert(gsm_bts_registration_lu_current(NULL) == 0);
    assert(gsm_bts_lu_accept_current(NULL, ledger.config_epoch) == 0);
    assert(gsm_bts_registration_lu_current(&ledger) == 0);

    /* Delivered LU, no dedicated channel up: still registered. */
    install_lu(&ledger, 22u, 32u);
    ledger.assignment.valid = 0u;
    ledger.assignment.generation = 0u;
    assert(gsm_bts_registration_lu_current(&ledger) == 1);

    /* Stale epoch: a reconfigure genuinely deregisters. */
    ledger.lu_accept.cfg_epoch = ledger.config_epoch - 1u;
    assert(gsm_bts_registration_lu_current(&ledger) == 0);
    ledger.lu_accept.cfg_epoch = ledger.config_epoch;

    /* Undelivered / invalid history / zero seq: not registered. */
    ledger.lu_accept.delivered = 0u;
    assert(gsm_bts_registration_lu_current(&ledger) == 0);
    ledger.lu_accept.delivered = 1u;
    ledger.lu_accept.history_valid = 0u;
    assert(gsm_bts_registration_lu_current(&ledger) == 0);
    ledger.lu_accept.history_valid = 1u;
    ledger.lu_accept.seq = 0u;
    assert(gsm_bts_registration_lu_current(&ledger) == 0);
    ledger.lu_accept.seq = 22u;
    ledger.lu_accept.source_seq = 0u;
    assert(gsm_bts_registration_lu_current(&ledger) == 0);
    ledger.lu_accept.source_seq = 32u;

    /* The owner-side read needs no cached ledger. A reset/reconfigure,
     * fresh accept, then history invalidation is visible immediately. */
    GsmBtsState bts = {0};
    bts.epoch = ledger.config_epoch;
    bts.lu_accept = ledger.lu_accept;
    assert(gsm_bts_lu_accept_current(&bts.lu_accept, bts.epoch) == 1);
    bts.epoch++;
    assert(gsm_bts_lu_accept_current(&bts.lu_accept, bts.epoch) == 0);
    bts.lu_accept.cfg_epoch = bts.epoch;
    bts.lu_accept.seq = UINT64_C(1) << 40;
    bts.lu_accept.source_seq = UINT64_C(1) << 48;
    assert(gsm_bts_lu_accept_current(&bts.lu_accept, bts.epoch) == 1);
    bts.lu_accept.history_valid = 0u;
    assert(gsm_bts_lu_accept_current(&bts.lu_accept, bts.epoch) == 0);
    assert(gsm_bts_registration_lu_current(&ledger) == 1);

    /* Zero cell epoch: fail closed. */
    ledger.config_epoch = 0u;
    assert(gsm_bts_registration_lu_current(&ledger) == 0);
}

static void test_served_cell_evident_key_fields(void)
{
    /* Contract for the tools/boot_trace.c serving-valid fallback cache:
     * served_cell_evident() is a pure function of seven slow-moving
     * scalars (epoch, arfcn, bsic, timeline, assignment.valid+generation,
     * lu.seq). Every key field is load-bearing (1->0 direction), and no
     * non-key field can flip a 0 verdict to 1 (0->1 direction). If this
     * predicate ever reads another ledger field, the cache key in
     * boot_trace_reg_serving_valid() must grow with it. */
    GsmBtsRegistrationLedger ledger = base_ledger();
    install_assignment(&ledger, 9u);
    install_lu(&ledger, 22u, 32u);
    /* Zero every non-key field: a 1 verdict here proves none of them
     * are read, so the tools/ cache key omits nothing load-bearing. */
    ledger.cell.lac = 0u;
    ledger.cell.cid = 0u;
    memset(ledger.cell.plmn, 0, sizeof ledger.cell.plmn);
    ledger.bts_locked = 0u;
    ledger.bts_cfg_frozen = 0u;
    ledger.assignment.config_epoch = 0u;
    ledger.assignment.locked = 0u;
    ledger.assignment.config_frozen = 0u;
    ledger.assignment.channel_type = 0u;
    ledger.assignment.tn = 0u;
    ledger.assignment.subslot = 0u;
    ledger.assignment.tsc = 0u;
    ledger.lu_accept.delivered = 0u;
    ledger.lu_accept.history_valid = 0u;
    ledger.lu_accept.source_seq = 0u;
    ledger.lu_accept.cfg_epoch = 0u;
    ledger.master_cycle = 0u;
    assert(gsm_bts_registration_served_cell_evident(&ledger) == 1);

    /* 1->0: each key field alone sustains the verdict. */
    ledger.config_epoch = 0u;
    assert(gsm_bts_registration_served_cell_evident(&ledger) == 0);
    ledger.config_epoch = 7u;
    ledger.cell.arfcn = 0u;
    assert(gsm_bts_registration_served_cell_evident(&ledger) == 0);
    ledger.cell.arfcn = 1u;
    ledger.cell.bsic = 64u;
    assert(gsm_bts_registration_served_cell_evident(&ledger) == 0);
    ledger.cell.bsic = 5u;
    ledger.bts_timeline = 0u;
    assert(gsm_bts_registration_served_cell_evident(&ledger) == 0);
    ledger.bts_timeline = 1u;
    ledger.assignment.valid = 0u;
    assert(gsm_bts_registration_served_cell_evident(&ledger) == 0);
    ledger.assignment.valid = 1u;
    ledger.assignment.generation = 0u;
    assert(gsm_bts_registration_served_cell_evident(&ledger) == 0);
    ledger.assignment.generation = 9u;
    ledger.lu_accept.seq = 0u;
    assert(gsm_bts_registration_served_cell_evident(&ledger) == 0);
    ledger.lu_accept.seq = 22u;
    assert(gsm_bts_registration_served_cell_evident(&ledger) == 1);

    /* 0->1: non-key fields cannot flip a zero verdict. Start from a
     * zero verdict (lu.seq == 0) and set every other field to its most
     * valid-looking value. */
    ledger.lu_accept.seq = 0u;
    ledger.cell.lac = 234u;
    ledger.cell.cid = 5678u;
    ledger.cell.plmn[0] = 0x21u;
    ledger.cell.plmn[1] = 0x43u;
    ledger.cell.plmn[2] = 0x65u;
    ledger.bts_locked = 1u;
    ledger.bts_cfg_frozen = 1u;
    ledger.assignment.config_epoch = ledger.config_epoch;
    ledger.assignment.locked = 1u;
    ledger.assignment.config_frozen = 1u;
    ledger.assignment.channel_type = 8u;
    ledger.assignment.tn = 1u;
    ledger.assignment.subslot = 0u;
    ledger.assignment.tsc = 5u;
    ledger.lu_accept.delivered = 1u;
    ledger.lu_accept.history_valid = 1u;
    ledger.lu_accept.source_seq = 44u;
    ledger.lu_accept.cfg_epoch = ledger.config_epoch;
    ledger.master_cycle = 12345678u;
    assert(gsm_bts_registration_served_cell_evident(&ledger) == 0);
}

static void test_tch_assignment_same_cell_stable(void)
{
    GsmBtsRegistrationLedger ledger = base_ledger();
    GsmBtsRegistrationObserver observer;
    GsmBtsRegistrationStage stage;

    memset(&observer, 0, sizeof observer);
    advance_to_lu(&observer, &ledger);
    /* A TCH voice assignment on the same cell/epoch replaces the SDCCH/8
     * one for the call: identity holds, the MM chain drops one level, and
     * the stage must stay put instead of flapping UNKNOWN/CELL_CURRENT. */
    install_assignment(&ledger, 11u);
    ledger.assignment.channel_type = 1u;
    stage = gsm_bts_registration_observer_step(
        &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER);
    assert(stage == GSM_BTS_REGISTRATION_CELL_CURRENT);
    for (int i = 0; i < 5; i++) {
        stage = gsm_bts_registration_observer_step(
            &observer, &ledger, GSM_BTS_REGISTRATION_NO_BARRIER);
        assert(stage == GSM_BTS_REGISTRATION_CELL_CURRENT);
    }
    assert(gsm_bts_registration_lu_current(&ledger) == 1);
}

int main(void)
{
    test_reused_lu_sequences_after_cell_change();
    test_lu_current_predicate();
    test_served_cell_evident_key_fields();
    test_tch_assignment_same_cell_stable();
    test_first_terminal_snapshot_rejected();
    test_normal_order_and_post_disc_clear();
    test_atomic_disc_teardown_completes();
    test_disc_requires_cleared_release_gate();
    test_boundaries_and_identity();
    test_assignment_and_missing_edges_fail_closed();
    test_cell_and_tuple_ranges();
    test_replacement_ledgers_fail_closed();
    test_repeated_lu_and_reassignment();
    puts("registration BTS observer tests: ok");
    return 0;
}
