#include "harness/provenance/registration_run.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* Locks the R0 exit-gate verdict behavior: REGISTERED only on a joined BTS
 * exchange plus writer-backed stable handset state plus GUI plus no reset;
 * serving loss, cell change, reset, and unresolved sources never verdict. */

typedef struct ReadFixture {
    uint8_t value;
    int fail;
} ReadFixture;

typedef struct ServingFixture {
    uint8_t valid;
    int fail;
} ServingFixture;

static int read_byte(void *ctx, uint32_t address, uint8_t *value)
{
    ReadFixture *fixture = ctx;
    (void)address;
    if (fixture->fail)
        return 0;
    *value = fixture->value;
    return 1;
}

static int serving_valid(void *ctx, uint8_t *valid)
{
    ServingFixture *fixture = ctx;
    if (fixture->fail)
        return 0;
    *valid = fixture->valid;
    return 1;
}

static RegistrationSourceConfig bound_config(ReadFixture *read,
                                             ServingFixture *serving)
{
    RegistrationSourceConfig cfg;

    memset(&cfg, 0, sizeof cfg);
    cfg.backend = REGISTRATION_BACKEND_NATIVE;
    cfg.source_epoch = 7u;
    cfg.serving_addr = 0x00109B7Du;
    cfg.serving_value = 0x80u;
    cfg.read_byte = read_byte;
    cfg.read_ctx = read;
    cfg.serving_valid = serving_valid;
    cfg.serving_ctx = serving;
    return cfg;
}

/* Ordered BTS fixture progression, mirrored from the BTS observer contract:
 * cell -> assignment -> LU -> RR ACK -> release -> release ACK -> DISC ->
 * clear into COMPLETE. */

static GsmBtsRegistrationLedger base_ledger(void)
{
    GsmBtsRegistrationLedger ledger;

    memset(&ledger, 0, sizeof ledger);
    ledger.config_epoch = 7u;
    ledger.bts_timeline = 1u;
    ledger.bts_locked = 1u;
    ledger.bts_cfg_frozen = 1u;
    ledger.cell.lac = 1u;
    ledger.cell.cid = 2u;
    ledger.cell.arfcn = 600u;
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
    assignment->arfcn = ledger->cell.arfcn;
    assignment->bsic = ledger->cell.bsic;
}

static void install_lu(GsmBtsRegistrationLedger *ledger, uint64_t seq,
                       uint64_t source_seq)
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
    ledger->release.await_disc = 1u;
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
}

/* Drive one run to BTS COMPLETE on the ledger's current cell. */
static void drive_bts_complete(RegistrationRun *run,
                               GsmBtsRegistrationLedger *ledger,
                               uint64_t *step)
{
    registration_run_step(run, ledger, 0, ++*step);
    install_assignment(ledger, 10u);
    registration_run_step(run, ledger, 0, ++*step);
    install_lu(ledger, 20u, 30u);
    registration_run_step(run, ledger, 0, ++*step);
    install_release_ack(ledger, 40u, 31u);
    registration_run_step(run, ledger, 0, ++*step);
    mark_release_delivered(ledger);
    registration_run_step(run, ledger, 0, ++*step);
    install_release_ack_of_release(ledger, 32u);
    registration_run_step(run, ledger, 0, ++*step);
    registration_run_step(run, ledger, 0, ++*step);
    ledger->release.await_disc = 0u;
    mark_disc_delivered(ledger, 50u, 33u);
    registration_run_step(run, ledger, 0, ++*step);
    memset(&ledger->assignment, 0, sizeof ledger->assignment);
    ledger->release.await_disc = 0u;
    ledger->release.pending = 0u;
    ledger->release.air_pending = 0u;
    ledger->disc.pending = 0u;
    ledger->disc.air_pending = 0u;
    registration_run_step(run, ledger, 0, ++*step);
}

static void test_radio_before_cell(void)
{
    RegistrationRun run;
    GsmBtsRegistrationLedger ledger = base_ledger();
    ledger.bts_locked = 0u;
    registration_run_init(&run, 2u, 0u);
    registration_run_step(&run, &ledger, 0, 1u);
    assert(registration_run_pre_cell_unchanged(&run, &ledger, 0, 0));
    assert(!registration_run_pre_cell_unchanged(&run, &ledger, 1, 0));
    assert(!registration_run_pre_cell_unchanged(&run, &ledger, 0, 1));
    assert(!registration_run_pre_cell_unchanged(&run, &ledger, 0, UINT64_C(1) << 32));

    /* A new assignment alone leaves the trace unchanged. An LU on the
     * same assignment can then acquire a cell without a host lock. */
    RegistrationRun before;
    memcpy(&before, &run, sizeof run);
    install_assignment(&ledger, 1u);
    registration_run_step(&run, &ledger, 0, 2u);
    assert(!memcmp(&before, &run, sizeof run));
    ledger.lu_accept.seq = 1u;
    assert(!registration_run_pre_cell_unchanged(&run, &ledger, 0, 0));
    registration_run_step(&run, &ledger, 0, 3u);
    assert(run.bts.observer.have_identity);
    ledger.lu_accept.seq = 0u;
    assert(!registration_run_pre_cell_unchanged(&run, &ledger, 0, 0));

    registration_run_init(&run, 2u, 0u);
    ledger.bts_locked = 1u;
    assert(!registration_run_pre_cell_unchanged(&run, &ledger, 0, 0));
    registration_run_step(&run, &ledger, 0, 4u);
    assert(run.bts.observer.have_identity);
    ledger.bts_locked = 0u;
    assert(!registration_run_pre_cell_unchanged(&run, &ledger, 0, 0));

    registration_run_init(&run, 2u, 0u);
    run.have_completion = 1u;
    assert(!registration_run_pre_cell_unchanged(&run, &ledger, 0, 0));
}

static void test_unresolved_source_never_registers(void)
{
    RegistrationRun run;
    GsmBtsRegistrationLedger ledger = base_ledger();
    uint64_t step = 0;

    /* No source bound: fail-closed UNKNOWN even with BTS COMPLETE. */
    registration_run_init(&run, 3u, 0u);
    drive_bts_complete(&run, &ledger, &step);
    assert(registration_run_verdict(&run) != REGISTRATION_REGISTERED);
    registration_run_finish(&run, 0, 0, ++step);
    assert(registration_run_verdict(&run) == REGISTRATION_TIMED_OUT);
}

static void test_bound_but_unsampled_census_remains_unknown(void)
{
    RegistrationRun run;
    ReadFixture read = {0x80u, 0};
    ServingFixture serving = {1u, 0};
    RegistrationSourceConfig cfg = bound_config(&read, &serving);

    registration_run_init(&run, 3u, 0u);
    registration_run_bind_source(&run, &cfg);
    registration_run_finish(&run, 0, 0, 50000000u);
    assert(registration_run_verdict(&run) == REGISTRATION_UNKNOWN);
}

static void test_message_only_never_registers(void)
{
    RegistrationRun run;
    GsmBtsRegistrationLedger ledger = base_ledger();
    ReadFixture read = {0x00u, 0};
    ServingFixture serving = {1u, 0};
    RegistrationSourceConfig cfg = bound_config(&read, &serving);
    uint64_t step = 0;

    /* BTS COMPLETE with the handset never showing registered: no verdict. */
    registration_run_init(&run, 3u, 0u);
    registration_run_bind_source(&run, &cfg);
    drive_bts_complete(&run, &ledger, &step);
    for (unsigned i = 0; i < 8u; ++i)
        registration_run_step(&run, &ledger, 0, ++step);
    assert(registration_run_verdict(&run) != REGISTRATION_REGISTERED);
}

static void drive_handset_stable(RegistrationRun *run,
                                 GsmBtsRegistrationLedger *ledger,
                                 ReadFixture *read, uint64_t *step,
                                 unsigned stable_needed)
{
    /* One known non-registered sample arms the observer first. */
    read->value = 0x02u;
    registration_run_step(run, ledger, 0, ++*step);
    read->value = 0x80u;
    for (unsigned i = 0; i < stable_needed + 1u; ++i)
        registration_run_step(run, ledger, 1, ++*step);
}

static void test_full_join_registers(void)
{
    RegistrationRun run;
    GsmBtsRegistrationLedger ledger = base_ledger();
    ReadFixture read = {0x00u, 0};
    ServingFixture serving = {1u, 0};
    RegistrationSourceConfig cfg = bound_config(&read, &serving);
    uint64_t step = 0;

    registration_run_init(&run, 3u, 1u);
    registration_run_bind_source(&run, &cfg);
    drive_bts_complete(&run, &ledger, &step);
    assert(registration_run_verdict(&run) != REGISTRATION_REGISTERED);
    drive_handset_stable(&run, &ledger, &read, &step, 3u);
    assert(registration_run_verdict(&run) == REGISTRATION_REGISTERED);
    registration_run_finish(&run, 0, 0, ++step);
    assert(registration_run_verdict(&run) == REGISTRATION_REGISTERED);
}

static void test_idle_snapshot_reproves_registration(void)
{
    RegistrationRun run;
    GsmBtsRegistrationLedger ledger = base_ledger();
    ReadFixture read = {0x80u, 0};
    ServingFixture serving = {1u, 0};
    RegistrationSourceConfig cfg = bound_config(&read, &serving);
    uint64_t step = 0;

    registration_run_init(&run, 3u, 1u);
    registration_run_bind_source(&run, &cfg);
    drive_bts_complete(&run, &ledger, &step);
    ledger.lu_accept.block_start_qs = 100u;
    ledger.release.block_start_qs = 200u;
    ledger.disc.block_start_qs = 300u;
    ledger.bts_locked = 0u; /* ROM6 acquires through the DSP. */

    registration_run_barrier(&run, GSM_BTS_REGISTRATION_LOAD_BARRIER, ++step);
    registration_run_bind_source(&run, &cfg);
    GsmBtsRegistrationLedger invalid = ledger;
    invalid.disc.release_ack_source_seq++;
    registration_run_restore_idle(&run, &invalid, step);
    assert(!run.have_completion && !registration_observer_is_armed(&run.handset));

    const uint64_t sequence = run.bts.next_sequence;
    registration_run_restore_idle(&run, &ledger, step);
    assert(run.have_completion && run.bts.next_sequence == sequence);
    assert(registration_run_verdict(&run) == REGISTRATION_SEARCHING);
    registration_run_step(&run, &ledger, 1, ++step);
    registration_run_step(&run, &ledger, 1, ++step);
    assert(registration_run_verdict(&run) == REGISTRATION_SEARCHING);
    registration_run_step(&run, &ledger, 1, ++step);
    assert(registration_run_verdict(&run) == REGISTRATION_REGISTERED);
    assert(run.bts.next_sequence == sequence);
}

static void test_active_snapshot_requires_matching_completed_lu(void)
{
    RegistrationRun run;
    GsmBtsRegistrationLedger ledger = base_ledger();
    ReadFixture read = {0x80u, 0};
    ServingFixture serving = {1u, 0};
    RegistrationSourceConfig cfg = bound_config(&read, &serving);
    uint64_t step = 0;

    registration_run_init(&run, 3u, 1u);
    registration_run_bind_source(&run, &cfg);
    drive_bts_complete(&run, &ledger, &step);
    const RegistrationCompletion saved = run.completion;
    assert(saved.step && saved.lu_seq && saved.lu_source_seq);
    install_assignment(&ledger, 21u);
    memset(&ledger.release, 0, sizeof ledger.release);
    memset(&ledger.disc, 0, sizeof ledger.disc);

    ++step;
    registration_run_barrier(&run, GSM_BTS_REGISTRATION_LOAD_BARRIER, step);
    registration_run_bind_source(&run, &cfg);
    registration_run_restore_idle(&run, &ledger, step);
    assert(!run.have_completion);

    RegistrationCompletion invalid = saved;
    invalid.lu_source_seq++;
    registration_run_restore_completion(&run, &invalid, &ledger, step);
    assert(!run.have_completion && !registration_observer_is_armed(&run.handset));
    invalid = saved;
    invalid.config_epoch++;
    registration_run_restore_completion(&run, &invalid, &ledger, step);
    assert(!run.have_completion && !registration_observer_is_armed(&run.handset));

    registration_run_restore_completion(&run, &saved, &ledger, step);
    assert(run.have_completion && run.completion.step == saved.step);
    assert(registration_run_verdict(&run) == REGISTRATION_SEARCHING);
    registration_run_step(&run, &ledger, 1, ++step);
    registration_run_step(&run, &ledger, 1, ++step);
    assert(registration_run_verdict(&run) == REGISTRATION_SEARCHING);
    registration_run_step(&run, &ledger, 1, ++step);
    assert(registration_run_verdict(&run) == REGISTRATION_REGISTERED);
}

/* Atomic DISC delivery + teardown in one sample (the production same-tick
 * path) still joins to REGISTERED once the handset proves stability. */
static void test_atomic_disc_teardown_registers(void)
{
    RegistrationRun run;
    GsmBtsRegistrationLedger ledger = base_ledger();
    ReadFixture read = {0x00u, 0};
    ServingFixture serving = {1u, 0};
    RegistrationSourceConfig cfg = bound_config(&read, &serving);
    uint64_t step = 0;

    registration_run_init(&run, 3u, 0u);
    registration_run_bind_source(&run, &cfg);
    registration_run_step(&run, &ledger, 0, ++step);
    install_assignment(&ledger, 10u);
    registration_run_step(&run, &ledger, 0, ++step);
    install_lu(&ledger, 20u, 30u);
    registration_run_step(&run, &ledger, 0, ++step);
    install_release_ack(&ledger, 40u, 31u);
    registration_run_step(&run, &ledger, 0, ++step);
    mark_release_delivered(&ledger);
    registration_run_step(&run, &ledger, 0, ++step);
    install_release_ack_of_release(&ledger, 32u);
    registration_run_step(&run, &ledger, 0, ++step);
    registration_run_step(&run, &ledger, 0, ++step);
    ledger.release.await_disc = 0u;
    mark_disc_delivered(&ledger, 50u, 33u);
    ledger.disc.pending = 0u;
    ledger.disc.air_pending = 0u;
    ledger.release.pending = 0u;
    ledger.release.air_pending = 0u;
    memset(&ledger.assignment, 0, sizeof ledger.assignment);
    registration_run_step(&run, &ledger, 0, ++step);
    drive_handset_stable(&run, &ledger, &read, &step, 3u);
    assert(registration_run_verdict(&run) == REGISTRATION_REGISTERED);
}

static void test_serving_loss_drops_and_reproves(void)
{
    RegistrationRun run;
    GsmBtsRegistrationLedger ledger = base_ledger();
    ReadFixture read = {0x00u, 0};
    ServingFixture serving = {1u, 0};
    RegistrationSourceConfig cfg = bound_config(&read, &serving);
    uint64_t step = 0;

    registration_run_init(&run, 3u, 0u);
    registration_run_bind_source(&run, &cfg);
    drive_bts_complete(&run, &ledger, &step);
    drive_handset_stable(&run, &ledger, &read, &step, 3u);
    assert(registration_run_verdict(&run) == REGISTRATION_REGISTERED);
    /* Real serving loss clears the retained verdict immediately. */
    read.value = 0x02u;
    registration_run_step(&run, &ledger, 0, ++step);
    assert(registration_run_verdict(&run) == REGISTRATION_LOST_SERVICE);
    /* Recovery needs a new uninterrupted stability interval. */
    read.value = 0x80u;
    registration_run_step(&run, &ledger, 0, ++step);
    assert(registration_run_verdict(&run) == REGISTRATION_LOST_SERVICE);
    drive_handset_stable(&run, &ledger, &read, &step, 3u);
    assert(registration_run_verdict(&run) == REGISTRATION_REGISTERED);
}

static void test_reset_is_sticky(void)
{
    RegistrationRun run;
    GsmBtsRegistrationLedger ledger = base_ledger();
    ReadFixture read = {0x00u, 0};
    ServingFixture serving = {1u, 0};
    RegistrationSourceConfig cfg = bound_config(&read, &serving);
    uint64_t step = 0;

    registration_run_init(&run, 3u, 0u);
    registration_run_bind_source(&run, &cfg);
    drive_bts_complete(&run, &ledger, &step);
    drive_handset_stable(&run, &ledger, &read, &step, 3u);
    assert(registration_run_verdict(&run) == REGISTRATION_REGISTERED);
    registration_run_note_reset_request(&run, 2u, ++step);
    assert(registration_run_verdict(&run) == REGISTRATION_RESET);
    registration_run_barrier(&run, GSM_BTS_REGISTRATION_RESET_BARRIER,
                             ++step);
    /* The ledger invalidates the capture even if the layers re-converge. */
    drive_bts_complete(&run, &ledger, &step);
    drive_handset_stable(&run, &ledger, &read, &step, 3u);
    assert(registration_run_verdict(&run) == REGISTRATION_RESET);
    registration_run_finish(&run, 0, 0, ++step);
    assert(registration_run_verdict(&run) == REGISTRATION_RESET);
}

static void test_cell_change_blocks_verdict(void)
{
    RegistrationRun run;
    GsmBtsRegistrationLedger ledger = base_ledger();
    ReadFixture read = {0x00u, 0};
    ServingFixture serving = {1u, 0};
    RegistrationSourceConfig cfg = bound_config(&read, &serving);
    uint64_t step = 0;

    registration_run_init(&run, 3u, 0u);
    registration_run_bind_source(&run, &cfg);
    drive_bts_complete(&run, &ledger, &step);
    /* Cell invalidation before the handset proves stability: no verdict. */
    ledger.cell.cid = 9u;
    ledger.config_epoch = 8u;
    drive_handset_stable(&run, &ledger, &read, &step, 3u);
    assert(registration_run_verdict(&run) != REGISTRATION_REGISTERED);
}

static void test_blocked_never_registers(void)
{
    RegistrationRun run;
    GsmBtsRegistrationLedger ledger = base_ledger();
    ReadFixture read = {0x80u, 0};
    ServingFixture serving = {1u, 0};
    RegistrationSourceConfig cfg = bound_config(&read, &serving);
    uint64_t step = 0;

    registration_run_init(&run, 3u, 0u);
    registration_run_bind_source(&run, &cfg);
    registration_run_mark_blocked(&run, "no-backend");
    drive_bts_complete(&run, &ledger, &step);
    for (unsigned i = 0; i < 8u; ++i)
        registration_run_step(&run, &ledger, 1, ++step);
    assert(registration_run_verdict(&run) == REGISTRATION_BLOCKED);
}

static void test_gui_required_gates_verdict(void)
{
    RegistrationRun run;
    GsmBtsRegistrationLedger ledger = base_ledger();
    ReadFixture read = {0x00u, 0};
    ServingFixture serving = {1u, 0};
    RegistrationSourceConfig cfg = bound_config(&read, &serving);
    uint64_t step = 0;

    registration_run_init(&run, 3u, 1u);
    registration_run_bind_source(&run, &cfg);
    drive_bts_complete(&run, &ledger, &step);
    read.value = 0x02u;
    registration_run_step(&run, &ledger, 0, ++step);
    read.value = 0x80u;
    /* No GUI latched: stability alone must not verdict. */
    for (unsigned i = 0; i < 5u; ++i)
        registration_run_step(&run, &ledger, 0, ++step);
    assert(registration_run_verdict(&run) != REGISTRATION_REGISTERED);
    registration_run_note_gui_observed(&run);
    registration_run_step(&run, &ledger, 0, ++step);
    assert(registration_run_verdict(&run) == REGISTRATION_REGISTERED);
}

int main(void)
{
    test_radio_before_cell();
    test_unresolved_source_never_registers();
    test_bound_but_unsampled_census_remains_unknown();
    test_message_only_never_registers();
    test_full_join_registers();
    test_idle_snapshot_reproves_registration();
    test_active_snapshot_requires_matching_completed_lu();
    test_atomic_disc_teardown_registers();
    test_serving_loss_drops_and_reproves();
    test_reset_is_sticky();
    test_cell_change_blocks_verdict();
    test_blocked_never_registers();
    test_gui_required_gates_verdict();
    printf("registration-run: 12 tests passed\n");
    return 0;
}
