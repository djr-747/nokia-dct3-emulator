#include "harness/provenance/registration_bts_trace.h"

#include <string.h>

static int barrier_valid(GsmBtsRegistrationBarrier barrier)
{
    return barrier == GSM_BTS_REGISTRATION_NO_BARRIER ||
           barrier == GSM_BTS_REGISTRATION_RESET_BARRIER ||
           barrier == GSM_BTS_REGISTRATION_LOAD_BARRIER;
}

static uint32_t event_assignment_epoch(
    const GsmBtsRegistrationLedger *ledger, uint32_t source_epoch)
{
    return ledger->assignment.config_epoch != 0u
               ? ledger->assignment.config_epoch
               : source_epoch;
}

static void delta_for_stage(RegistrationBtsTraceDelta *delta,
                            GsmBtsRegistrationStage stage,
                            GsmBtsRegistrationBarrier barrier,
                            const GsmBtsRegistrationLedger *ledger)
{
    memset(delta, 0, sizeof *delta);
    delta->stage = stage;
    delta->barrier = barrier;

    if (!ledger || barrier != GSM_BTS_REGISTRATION_NO_BARRIER ||
        stage == GSM_BTS_REGISTRATION_UNKNOWN ||
        stage == GSM_BTS_REGISTRATION_BARRIER)
        return;

    delta->cell_epoch = ledger->config_epoch;
    switch (stage) {
    case GSM_BTS_REGISTRATION_CELL_CURRENT:
        break;
    case GSM_BTS_REGISTRATION_ASSIGNMENT_CURRENT:
        delta->source_epoch = ledger->assignment.config_epoch;
        delta->assignment_epoch = ledger->assignment.config_epoch;
        delta->source_token = ledger->assignment.source_seq;
        delta->assignment_token = ledger->assignment.generation;
        delta->stage_token = ledger->assignment.generation;
        break;
    case GSM_BTS_REGISTRATION_LU_DELIVERED:
        delta->source_epoch = ledger->lu_accept.cfg_epoch;
        delta->assignment_epoch =
            event_assignment_epoch(ledger, ledger->lu_accept.cfg_epoch);
        delta->source_token = ledger->lu_accept.source_seq;
        delta->assignment_token = ledger->lu_accept.assignment_generation;
        delta->stage_token = ledger->lu_accept.seq;
        break;
    case GSM_BTS_REGISTRATION_HANDSET_RR_ACK:
        delta->source_epoch = ledger->release.cfg_epoch;
        delta->assignment_epoch =
            event_assignment_epoch(ledger, ledger->release.cfg_epoch);
        delta->source_token = ledger->release.ack_source_seq;
        delta->assignment_token = ledger->release.assignment_generation;
        delta->stage_token = ledger->release.seq;
        break;
    case GSM_BTS_REGISTRATION_RELEASE_DELIVERED:
        delta->source_epoch = ledger->release.cfg_epoch;
        delta->assignment_epoch =
            event_assignment_epoch(ledger, ledger->release.cfg_epoch);
        delta->source_token = ledger->release.source_seq;
        delta->assignment_token = ledger->release.assignment_generation;
        delta->stage_token = ledger->release.seq;
        break;
    case GSM_BTS_REGISTRATION_HANDSET_RELEASE_ACK:
        delta->source_epoch = ledger->release.cfg_epoch;
        delta->assignment_epoch =
            event_assignment_epoch(ledger, ledger->release.cfg_epoch);
        delta->source_token = ledger->release.disc_ack_source_seq;
        delta->assignment_token = ledger->release.assignment_generation;
        delta->stage_token = ledger->release.seq;
        break;
    case GSM_BTS_REGISTRATION_DISC_DELIVERED:
    case GSM_BTS_REGISTRATION_COMPLETE:
        delta->source_epoch = ledger->disc.cfg_epoch;
        delta->assignment_epoch =
            event_assignment_epoch(ledger, ledger->disc.cfg_epoch);
        delta->source_token = ledger->disc.source_seq;
        delta->assignment_token = ledger->disc.assignment_generation;
        delta->stage_token = ledger->disc.seq;
        break;
    case GSM_BTS_REGISTRATION_UNKNOWN:
    case GSM_BTS_REGISTRATION_BARRIER:
        break;
    }
}

static int delta_same(const RegistrationBtsTraceDelta *a,
                      const RegistrationBtsTraceDelta *b)
{
    return a->stage == b->stage && a->barrier == b->barrier &&
           a->source_epoch == b->source_epoch &&
           a->assignment_epoch == b->assignment_epoch &&
           a->cell_epoch == b->cell_epoch &&
           a->source_token == b->source_token &&
           a->assignment_token == b->assignment_token &&
           a->stage_token == b->stage_token;
}

void registration_bts_trace_init(RegistrationBtsTrace *trace,
                                 RegistrationBtsTraceSink sink,
                                 void *sink_ctx)
{
    if (!trace)
        return;
    memset(trace, 0, sizeof *trace);
    trace->sink = sink;
    trace->sink_ctx = sink_ctx;
    gsm_bts_registration_observer_init(&trace->observer);
    trace->next_sequence = 1u;
}

int registration_bts_trace_restore_idle(RegistrationBtsTrace *trace,
                                        const GsmBtsRegistrationLedger *ledger)
{
    if (!trace || !trace->have_last ||
        trace->last_delta.barrier != GSM_BTS_REGISTRATION_LOAD_BARRIER ||
        !gsm_bts_registration_observer_restore_idle(&trace->observer, ledger))
        return 0;
    delta_for_stage(&trace->last_delta, trace->observer.stage,
                    GSM_BTS_REGISTRATION_NO_BARRIER, ledger);
    trace->have_last = 1u;
    return 1;
}

int registration_bts_trace_step(RegistrationBtsTrace *trace,
                                const GsmBtsRegistrationLedger *ledger,
                                GsmBtsRegistrationBarrier barrier)
{
    RegistrationBtsTraceDelta delta;
    GsmBtsRegistrationStage stage;
    GsmBtsRegistrationBarrier normalized_barrier =
        barrier_valid(barrier) ? barrier : GSM_BTS_REGISTRATION_NO_BARRIER;

    if (!trace)
        return -1;

    stage = gsm_bts_registration_observer_step(&trace->observer, ledger,
                                               barrier);
    delta_for_stage(&delta, stage, normalized_barrier, ledger);
    if (trace->have_last && delta_same(&delta, &trace->last_delta))
        return 0;

    delta.sequence = trace->next_sequence++;
    trace->last_delta = delta;
    trace->have_last = 1u;
    if (trace->sink)
        trace->sink(&delta, trace->sink_ctx);
    return 1;
}
