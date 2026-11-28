#include "harness/scenarios/gsm_mo_call_adapter.h"

#include <string.h>

extern int cobba_rf_bts_rx_assignment_promote_target(CobbaRfOwner *o, const CobbaRfTxTargetStamp *, uint32_t) __attribute__((weak));

static int target_tuple_valid(const CobbaRfP1Event *e)
{
    return e && e->assignment_valid && e->config_valid &&
           e->assignment_generation && e->config_epoch && e->arfcn_valid &&
           e->bsic_valid && e->channel_type_valid && e->tn_valid &&
           e->subslot_valid && e->tsc_valid && e->arfcn <= 1023u &&
           e->bsic < 64u && e->channel_type < 16u && e->tn < 8u &&
           e->subslot < 8u && e->tsc < 8u;
}

static int target_assignment_match(const GsmMoCallP1Adapter *a,
                                   const CobbaRfP1Event *e)
{
    return a && e && a->assigned && target_tuple_valid(e) &&
           e->assignment_generation == a->assignment_generation &&
           e->config_epoch == a->config_epoch && e->arfcn == a->arfcn &&
           e->bsic == a->bsic && e->channel_type == a->channel_type &&
           e->tn == a->tn && e->subslot == a->subslot && e->tsc == a->tsc;
}

int gsm_mo_call_p1_target_from_event(const CobbaRfP1Event *e,
                                     GsmMoCallTarget *target)
{
    if (!target || !target_tuple_valid(e) || e->channel_type != 1u ||
        e->subslot != 0u || !e->target_generation ||
        e->target_generation == e->assignment_generation ||
        !e->source_seq || !e->transaction_seq)
        return 0;
    memset(target, 0, sizeof *target);
    target->valid = 1u;
    target->channel_type = e->channel_type;
    target->tn = e->tn;
    target->tsc = e->tsc;
    target->bsic = e->bsic;
    target->logical_channel = (uint8_t)(0xc0u | e->tn);
    target->arfcn = e->arfcn;
    target->target_generation = e->target_generation;
    target->serving_generation = e->assignment_generation;
    target->serving_config_epoch = e->config_epoch;
    target->native_config_epoch = e->native_config_epoch;
    target->source_seq = e->source_seq;
    target->transaction_seq = e->transaction_seq;
    return gsm_mo_call_target_valid(target);
}

int gsm_mo_call_p1_target_event_valid(const GsmMoCallP1Adapter *a,
                                      const CobbaRfP1Event *e,
                                      GsmMoCallTarget *target)
{
    const GsmUlBlockMeta *m;

    if (!a || !e || !a->traffic_assigned ||
        !gsm_mo_call_p1_target_from_event(e, target) ||
        !gsm_mo_call_target_matches(&a->call, target) ||
        !target_assignment_match(a, e))
        return 0;
    m = &e->ul.meta;
    return m->source_seq == target->source_seq &&
           m->cfg_epoch == target->serving_generation &&
           m->arfcn == target->arfcn && m->bsic == target->bsic &&
           m->tn == target->tn && m->subslot == target->subslot &&
           m->tsc == target->tsc;
}

/* A missed downlink UA leaves the handset retransmitting the same SABM.
 * Retain the prepared target result, but pair the next physical UA with the
 * latest validated uplink block rather than the first missed attempt.  The
 * original anchor is latched once: when the retry outruns the first BTS UA
 * round trip, that already-queued UA must still be acceptable (the UA check
 * admits either anchor). */
int gsm_mo_call_p1_target_sabm_retry(GsmMoCallP1Adapter *a,
                                      const CobbaRfP1Event *e)
{
    if (!a || !e || !a->traffic_sabm_seen ||
        !a->traffic_sabm_result_pending || a->traffic_bts_ua_seen ||
        a->call.state != GSM_MO_CALL_WAIT_ASSIGNMENT ||
        a->call.target_stage != GSM_MO_CALL_TARGET_STAGE_SABM ||
        memcmp(a->traffic_sabm_l2, e->ul.l2, sizeof a->traffic_sabm_l2))
        return 0;
    if (!a->traffic_sabm_retry_seen) {
        a->traffic_sabm_first_block_fn = a->traffic_sabm_block_fn;
        a->traffic_sabm_retry_seen = 1u;
    }
    a->traffic_sabm_block_fn = e->ul.meta.block_fn;
    return 1;
}

int gsm_mo_call_p1_target_promote(GsmMoCallP1Adapter *a,
                                  const GsmMoCallResult *result,
                                  const GsmMoCallTarget *target)
{
    return a && result && target &&
           gsm_mo_call_admit_target_promotion(&a->call, result, target);
}

int gsm_mo_call_p1_target_promote_physical(
    GsmMoCallP1Adapter *a, const GsmMoCallTarget *target)
{
    CobbaRfTxTargetStamp cookie;

    if (!a || !target)
        return 0;
    if (a->assignment_generation == target->target_generation &&
        a->config_epoch == target->serving_config_epoch &&
        a->native_config_epoch == target->native_config_epoch &&
        a->channel_type == target->channel_type && a->tn == target->tn &&
        a->subslot == target->subslot && a->tsc == target->tsc &&
        a->arfcn == target->arfcn && a->bsic == target->bsic)
        return 1;
    if (!a->rf || !cobba_rf_bts_rx_assignment_promote_target)
        return 0;
    memset(&cookie, 0, sizeof cookie);
    cookie.valid = 1u;
    cookie.channel_type = target->channel_type;
    cookie.tn = target->tn;
    cookie.subslot = target->subslot;
    cookie.tsc = target->tsc;
    cookie.bsic = target->bsic;
    cookie.logical_channel = target->logical_channel;
    cookie.arfcn = target->arfcn;
    cookie.serving_generation = target->serving_generation;
    cookie.serving_config_epoch = target->serving_config_epoch;
    cookie.native_config_epoch = target->native_config_epoch;
    cookie.source_seq = target->source_seq;
    cookie.transaction_seq = target->transaction_seq;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    if (!cobba_rf_bts_rx_assignment_promote_target(&cobba_owner,
            &cookie, target->target_generation))
        return 0;
    a->assignment_generation = target->target_generation;
    a->config_epoch = target->serving_config_epoch;
    a->native_config_epoch = target->native_config_epoch;
    a->assignment_valid = a->config_valid = a->native_config_valid = 1u;
    a->arfcn = target->arfcn;
    a->bsic = target->bsic;
    a->channel_type = target->channel_type;
    a->tn = target->tn;
    a->subslot = target->subslot;
    a->tsc = target->tsc;
    a->arfcn_valid = a->bsic_valid = a->channel_type_valid = 1u;
    a->tn_valid = a->subslot_valid = a->tsc_valid = 1u;
    return 1;
}
