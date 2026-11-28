#include "harness/scenarios/gsm_call_adapter.h"
#include <assert.h>
#include <string.h>

static int permit_target;
static unsigned promotions;
static unsigned retirements;

void cobba_rf_bts_rx_assignment_clear(CobbaRfOwner *o)
{
    CobbaRadio *radio = o->radio;
    ++retirements; radio->rx_assignment.valid = 0u;
}



int cobba_rf_bts_rx_assignment_target_valid(
    const GsmBtsState *bts, const CobbaRadio *radio,
    const CobbaRfTxTargetStamp *c, uint32_t generation)
{
    (void)bts; (void)radio;
    return permit_target && c && c->valid && generation == 8u &&
           c->serving_generation == 7u && c->serving_config_epoch == 2u &&
           c->source_seq == 11u && c->transaction_seq == 12u;
}

int cobba_rf_bts_rx_assignment_promote_target(CobbaRfOwner *o, const CobbaRfTxTargetStamp *c, uint32_t generation)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    (void)handset; (void)obs;
    if (!cobba_rf_bts_rx_assignment_target_valid(bts, radio, c, generation))
        return 0;
    ++promotions;
    return 1;
}

void test_gsm_call_target(void)
{
    static CobbaRfState rf;
    GsmCallP1Adapter a;
    GsmCallP1Evidence e, bad;
    CobbaRfP1Event input;
    memset(&a, 0, sizeof a); memset(&input, 0, sizeof input);
    a.rf = &rf; a.assigned = a.setup_queued = 1u;
    a.assignment_generation = 7u; a.config_epoch = 2u; a.bsic = 5u;
    a.call.stage = GSM_CALL_ALERTING;
    a.mt_call.state = GSM_MT_CALL_WAIT_ASSIGNMENT;
    a.mt_call.tch_valid = 1u; a.mt_call.tch_arfcn = 1u;
    a.mt_call.tch_tn = 1u; a.mt_call.tch_tsc = 5u;
    input.type = COBBA_RF_P1_ASSIGNMENT; input.valid = 1u;
    input.assignment_generation = 7u; input.target_generation = 8u;
    input.config_epoch = 2u; input.source_seq = 11u; input.transaction_seq = 12u;
    input.assignment_valid = input.config_valid = 1u;
    input.arfcn_valid = input.bsic_valid = input.channel_type_valid = 1u;
    input.tn_valid = input.subslot_valid = input.tsc_valid = 1u;
    input.arfcn = 1u; input.bsic = 5u; input.channel_type = 1u;
    input.tn = 1u; input.tsc = 5u;
    assert(gsm_call_p1_from_event(&input, &e));
    assert(e.target_generation == 8u && e.source_seq == 11u && e.transaction_seq == 12u);
    assert(!gsm_call_p1_target_admit(&a, &e));
    permit_target = 1;
    bad = e; bad.transaction_seq++;
    assert(!gsm_call_p1_target_admit(&a, &bad));
    bad = e; bad.assignment_generation++;
    assert(!gsm_call_p1_target_admit(&a, &bad));
    bad = e; bad.tsc++;
    assert(!gsm_call_p1_target_admit(&a, &bad));
    bad = e; bad.assignment_valid = 0u;
    assert(!gsm_call_p1_target_admit(&a, &bad));
    assert(gsm_call_p1_target_admit(&a, &e));
    assert(a.assignment_generation == 7u && !promotions);
    assert(gsm_call_p1_target_pending(&a));
    assert(gsm_call_p1_target_matches(&a, &e));
    bad = e; bad.source_seq++;
    assert(!gsm_call_p1_target_matches(&a, &bad));
    assert(!gsm_call_p1_target_promote(&a));
    a.bts_ua_seen = 1u; a.mt_call.traffic_link_admitted = 1u;
    permit_target = 0;
    assert(!gsm_call_p1_target_promote(&a) && a.assignment_generation == 7u);
    permit_target = 1;
    assert(gsm_call_p1_target_promote(&a) && a.assignment_generation == 8u);
    assert(promotions == 1u && gsm_call_p1_target_matches(&a, &e));
    assert(gsm_call_p1_target_promote(&a) && promotions == 1u);
    rf.radio.rx_assignment.valid = 1u;
    rf.radio.rx_assignment.generation = 8u;
    rf.radio.rx_assignment.config_epoch = 2u;
    gsm_call_p1_assignment_retire(&a); assert(!retirements);
    a.mt_call.state = GSM_MT_CALL_RELEASED; a.release_ua.pending = 1u;
    gsm_call_p1_assignment_retire(&a); assert(!retirements);
    a.release_ua.pending = 0u; rf.radio.rx_assignment.generation = 9u;
    gsm_call_p1_assignment_retire(&a); assert(!retirements);
    rf.radio.rx_assignment.generation = 8u;
    rf.radio.native_channel.valid = 1u;
    rf.radio.native_channel.generation = 8u;
    gsm_call_p1_assignment_retire(&a);
    assert(retirements == 1u && !rf.radio.rx_assignment.valid);
    /* Receiver retire only: the dedicated tune's lifecycle is BTS-owned
     * (channel-release UA delivery), so retire must leave it untouched. */
    assert(rf.radio.native_channel.valid == 1u &&
           rf.radio.native_channel.generation == 8u);
}

int test_gsm_call_adapter(void);
int main(void)
{
    test_gsm_call_target();
    return test_gsm_call_adapter();
}
