#include "harness/provenance/registration_bts_trace.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct TraceCapture {
    RegistrationBtsTraceDelta deltas[16];
    unsigned count;
} TraceCapture;

static void capture_delta(const RegistrationBtsTraceDelta *delta, void *ctx)
{
    TraceCapture *capture = ctx;

    assert(capture->count < sizeof capture->deltas / sizeof capture->deltas[0]);
    capture->deltas[capture->count++] = *delta;
}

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

static void install_assignment(GsmBtsRegistrationLedger *ledger)
{
    GsmBtsRxAssignment *assignment = &ledger->assignment;

    assignment->generation = 10u;
    assignment->config_epoch = ledger->config_epoch;
    assignment->valid = 1u;
    assignment->locked = 1u;
    assignment->config_frozen = 1u;
    assignment->channel_type = 8u;
    assignment->tn = 1u;
    assignment->tsc = 5u;
    assignment->arfcn = ledger->cell.arfcn;
    assignment->bsic = ledger->cell.bsic;
}

static void install_lu(GsmBtsRegistrationLedger *ledger)
{
    GsmBtsLuAccept *lu = &ledger->lu_accept;

    lu->delivered = 1u;
    lu->history_valid = 1u;
    lu->seq = 20u;
    lu->source_seq = 30u;
    lu->cfg_epoch = ledger->config_epoch;
    lu->assignment_generation = ledger->assignment.generation;
    lu->arfcn = ledger->assignment.arfcn;
    lu->bsic = ledger->assignment.bsic;
    lu->tn = ledger->assignment.tn;
    lu->subslot = ledger->assignment.subslot;
    lu->tsc = ledger->assignment.tsc;
}

static void install_release_ack(GsmBtsRegistrationLedger *ledger)
{
    GsmBtsRelease *release = &ledger->release;

    release->ack_valid = 1u;
    release->seq = 40u;
    release->source_seq = 31u;
    release->ack_source_seq = 31u;
    release->cfg_epoch = ledger->config_epoch;
    release->assignment_generation = ledger->assignment.generation;
    release->arfcn = ledger->assignment.arfcn;
    release->bsic = ledger->assignment.bsic;
    release->tn = ledger->assignment.tn;
    release->subslot = ledger->assignment.subslot;
    release->tsc = ledger->assignment.tsc;
}

static void mark_release_delivered(GsmBtsRegistrationLedger *ledger)
{
    ledger->release.delivered = 1u;
    ledger->release.history_valid = 1u;
}

static void install_release_handset_ack(GsmBtsRegistrationLedger *ledger)
{
    ledger->release.disc_ack_valid = 1u;
    ledger->release.await_disc = GSM_BTS_RELEASE_DISC_GATE_RR;
    ledger->release.disc_ack_source_seq = 32u;
}

static void mark_disc_delivered(GsmBtsRegistrationLedger *ledger)
{
    GsmBtsDisc *disc = &ledger->disc;

    disc->delivered = 1u;
    disc->history_valid = 1u;
    disc->seq = 50u;
    disc->source_seq = 33u;
    disc->release_ack_source_seq = 32u;
    disc->cfg_epoch = ledger->config_epoch;
    disc->assignment_generation = ledger->assignment.generation;
    disc->arfcn = ledger->assignment.arfcn;
    disc->bsic = ledger->assignment.bsic;
    disc->tn = ledger->assignment.tn;
    disc->subslot = ledger->assignment.subslot;
    disc->tsc = ledger->assignment.tsc;
}

static void expect_stage(const TraceCapture *capture, unsigned index,
                         GsmBtsRegistrationStage stage)
{
    assert(index < capture->count);
    assert(capture->deltas[index].sequence == (uint64_t)index + 1u);
    assert(capture->deltas[index].stage == stage);
}

static int step_unchanged(RegistrationBtsTrace *trace,
                          GsmBtsRegistrationLedger *ledger,
                          GsmBtsRegistrationBarrier barrier)
{
    GsmBtsRegistrationLedger before;
    int result;

    if (ledger) {
        before = *ledger;
        result = registration_bts_trace_step(trace, ledger, barrier);
        assert(memcmp(&before, ledger, sizeof before) == 0);
    } else {
        result = registration_bts_trace_step(trace, NULL, barrier);
    }
    return result;
}

static void test_ordered_deltas(void)
{
    RegistrationBtsTrace trace;
    TraceCapture capture;
    GsmBtsRegistrationLedger ledger = base_ledger();

    memset(&capture, 0, sizeof capture);
    registration_bts_trace_init(&trace, capture_delta, &capture);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    assert(capture.count == 1u);
    expect_stage(&capture, 0u, GSM_BTS_REGISTRATION_CELL_CURRENT);
    assert(capture.deltas[0].cell_epoch == 7u);
    assert(capture.deltas[0].source_epoch == 0u);
    assert(capture.deltas[0].assignment_epoch == 0u);
    assert(capture.deltas[0].source_token == 0u);
    assert(capture.deltas[0].assignment_token == 0u);
    assert(capture.deltas[0].stage_token == 0u);

    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 0);
    install_assignment(&ledger);
    ledger.assignment.source_seq = 11u;
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 1u, GSM_BTS_REGISTRATION_ASSIGNMENT_CURRENT);
    assert(capture.deltas[1].source_epoch == 7u);
    assert(capture.deltas[1].assignment_epoch == 7u);
    assert(capture.deltas[1].cell_epoch == 7u);
    assert(capture.deltas[1].source_token == 11u);
    assert(capture.deltas[1].assignment_token == 10u);
    assert(capture.deltas[1].stage_token == 10u);

    install_lu(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 2u, GSM_BTS_REGISTRATION_LU_DELIVERED);
    assert(capture.deltas[2].source_epoch == 7u);
    assert(capture.deltas[2].assignment_epoch == 7u);
    assert(capture.deltas[2].cell_epoch == 7u);
    assert(capture.deltas[2].source_token == 30u);
    assert(capture.deltas[2].assignment_token == 10u);
    assert(capture.deltas[2].stage_token == 20u);

    install_release_ack(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 3u, GSM_BTS_REGISTRATION_HANDSET_RR_ACK);
    assert(capture.deltas[3].source_epoch == 7u);
    assert(capture.deltas[3].assignment_epoch == 7u);
    assert(capture.deltas[3].cell_epoch == 7u);
    assert(capture.deltas[3].source_token == 31u);
    assert(capture.deltas[3].assignment_token == 10u);
    assert(capture.deltas[3].stage_token == 40u);
    mark_release_delivered(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 4u, GSM_BTS_REGISTRATION_RELEASE_DELIVERED);
    assert(capture.deltas[4].source_epoch == 7u);
    assert(capture.deltas[4].assignment_epoch == 7u);
    assert(capture.deltas[4].cell_epoch == 7u);
    assert(capture.deltas[4].source_token == 31u);
    assert(capture.deltas[4].assignment_token == 10u);
    assert(capture.deltas[4].stage_token == 40u);

    install_release_handset_ack(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 5u, GSM_BTS_REGISTRATION_HANDSET_RELEASE_ACK);
    assert(capture.deltas[5].source_epoch == 7u);
    assert(capture.deltas[5].assignment_epoch == 7u);
    assert(capture.deltas[5].cell_epoch == 7u);
    assert(capture.deltas[5].source_token == 32u);
    assert(capture.deltas[5].assignment_token == 10u);
    assert(capture.deltas[5].stage_token == 40u);

    ledger.release.await_disc = 0u;
    mark_disc_delivered(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 6u, GSM_BTS_REGISTRATION_DISC_DELIVERED);
    assert(capture.deltas[6].source_epoch == 7u);
    assert(capture.deltas[6].assignment_epoch == 7u);
    assert(capture.deltas[6].cell_epoch == 7u);
    assert(capture.deltas[6].source_token == 33u);
    assert(capture.deltas[6].assignment_token == 10u);
    assert(capture.deltas[6].stage_token == 50u);

    memset(&ledger.assignment, 0, sizeof ledger.assignment);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 7u, GSM_BTS_REGISTRATION_COMPLETE);
    assert(capture.deltas[7].source_epoch == 7u);
    assert(capture.deltas[7].assignment_epoch == 7u);
    assert(capture.deltas[7].cell_epoch == 7u);
    assert(capture.deltas[7].source_token == 33u);
    assert(capture.deltas[7].assignment_token == 10u);
    assert(capture.deltas[7].stage_token == 50u);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 0);
}

static void test_barriers_and_null_sink(void)
{
    RegistrationBtsTrace trace;
    TraceCapture capture;
    GsmBtsRegistrationLedger ledger = base_ledger();

    memset(&capture, 0, sizeof capture);
    registration_bts_trace_init(&trace, capture_delta, &capture);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_RESET_BARRIER) == 1);
    expect_stage(&capture, 0u, GSM_BTS_REGISTRATION_BARRIER);
    assert(capture.deltas[0].barrier == GSM_BTS_REGISTRATION_RESET_BARRIER);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_RESET_BARRIER) == 0);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_LOAD_BARRIER) == 1);
    expect_stage(&capture, 1u, GSM_BTS_REGISTRATION_BARRIER);
    assert(capture.deltas[1].barrier == GSM_BTS_REGISTRATION_LOAD_BARRIER);
    assert(capture.deltas[1].source_epoch == 0u);
    assert(capture.deltas[1].assignment_epoch == 0u);
    assert(capture.deltas[1].cell_epoch == 0u);
    assert(capture.deltas[1].source_token == 0u);
    assert(capture.deltas[1].assignment_token == 0u);
    assert(capture.deltas[1].stage_token == 0u);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_LOAD_BARRIER) == 0);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 2u, GSM_BTS_REGISTRATION_CELL_CURRENT);

    assert(step_unchanged(
               &trace, &ledger, (GsmBtsRegistrationBarrier)99) == 1);
    expect_stage(&capture, 3u, GSM_BTS_REGISTRATION_UNKNOWN);
    assert(capture.deltas[3].barrier == GSM_BTS_REGISTRATION_NO_BARRIER);
    assert(step_unchanged(
               &trace, &ledger, (GsmBtsRegistrationBarrier)99) == 0);
    assert(step_unchanged(&trace, NULL,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 0);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 4u, GSM_BTS_REGISTRATION_CELL_CURRENT);

    registration_bts_trace_init(&trace, NULL, NULL);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    assert(registration_bts_trace_step(NULL, &ledger,
                                       GSM_BTS_REGISTRATION_NO_BARRIER) == -1);
}

static void test_stale_identity_and_epoch_edges(void)
{
    RegistrationBtsTrace trace;
    TraceCapture capture;
    GsmBtsRegistrationLedger ledger = base_ledger();

    memset(&capture, 0, sizeof capture);
    registration_bts_trace_init(&trace, capture_delta, &capture);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);

    ledger.config_epoch++;
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 1u, GSM_BTS_REGISTRATION_UNKNOWN);
    ledger = base_ledger();
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 2u, GSM_BTS_REGISTRATION_CELL_CURRENT);

    ledger.cell.cid++;
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 3u, GSM_BTS_REGISTRATION_UNKNOWN);
    ledger = base_ledger();
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);

    install_assignment(&ledger);
    ledger.assignment.config_epoch++;
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 5u, GSM_BTS_REGISTRATION_UNKNOWN);

    ledger = base_ledger();
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    install_assignment(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    install_lu(&ledger);
    ledger.lu_accept.cfg_epoch++;
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 0);
    ledger.lu_accept.cfg_epoch = ledger.config_epoch;
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 8u, GSM_BTS_REGISTRATION_LU_DELIVERED);

    install_release_ack(&ledger);
    ledger.release.cfg_epoch++;
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 0);
    ledger.release.cfg_epoch = ledger.config_epoch;
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 9u, GSM_BTS_REGISTRATION_HANDSET_RR_ACK);
}

static void test_replaced_tokens_fail_closed(void)
{
    RegistrationBtsTrace trace;
    TraceCapture capture;
    GsmBtsRegistrationLedger ledger = base_ledger();

    memset(&capture, 0, sizeof capture);
    registration_bts_trace_init(&trace, capture_delta, &capture);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    install_assignment(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    install_lu(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    ledger.lu_accept.seq++;
    ledger.lu_accept.source_seq++;
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 3u, GSM_BTS_REGISTRATION_CELL_CURRENT);

    ledger = base_ledger();
    registration_bts_trace_init(&trace, capture_delta, &capture);
    memset(&capture, 0, sizeof capture);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    install_assignment(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    install_lu(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    install_release_ack(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    ledger.release.seq++;
    ledger.release.source_seq++;
    ledger.release.ack_source_seq++;
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 4u, GSM_BTS_REGISTRATION_CELL_CURRENT);

    ledger = base_ledger();
    registration_bts_trace_init(&trace, capture_delta, &capture);
    memset(&capture, 0, sizeof capture);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    install_assignment(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    install_lu(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    install_release_ack(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    mark_release_delivered(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    install_release_handset_ack(&ledger);
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    ledger.disc.seq = 50u;
    ledger.disc.source_seq = 33u;
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 0);
    ledger.disc.seq++;
    ledger.disc.source_seq++;
    assert(step_unchanged(&trace, &ledger,
                          GSM_BTS_REGISTRATION_NO_BARRIER) == 1);
    expect_stage(&capture, 6u, GSM_BTS_REGISTRATION_CELL_CURRENT);
}

int main(void)
{
    test_ordered_deltas();
    test_barriers_and_null_sink();
    test_stale_identity_and_epoch_edges();
    test_replaced_tokens_fail_closed();
    puts("registration BTS trace tests: ok");
    return 0;
}
