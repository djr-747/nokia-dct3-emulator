#include "gsm/l3/gsm_mo_call_internal.h"
#include "gsm/l3/gsm_mo_call_lapdm.h"

#include <string.h>

static int target_cookie_equal(const GsmMoCallTarget *a,
                               const GsmMoCallTarget *b)
{
    return a && b && a->valid == b->valid &&
           a->channel_type == b->channel_type && a->tn == b->tn &&
           a->subslot == b->subslot && a->tsc == b->tsc &&
           a->bsic == b->bsic && a->logical_channel == b->logical_channel &&
           a->arfcn == b->arfcn &&
           a->target_generation == b->target_generation &&
           a->serving_generation == b->serving_generation &&
           a->serving_config_epoch == b->serving_config_epoch &&
           a->native_config_epoch == b->native_config_epoch &&
           a->source_seq == b->source_seq &&
           a->transaction_seq == b->transaction_seq;
}

int gsm_mo_call_target_valid(const GsmMoCallTarget *target)
{
    return target && target->valid && target->channel_type == 1u &&
           target->tn < 8u && target->subslot == 0u && target->tsc < 8u &&
           target->bsic < 64u && target->logical_channel ==
               (uint8_t)(0xc0u | target->tn) && target->arfcn != 0u &&
           target->arfcn <= 1023u && target->serving_generation != 0u &&
           target->target_generation != 0u &&
           target->target_generation != target->serving_generation &&
           target->serving_config_epoch != 0u && target->source_seq != 0u &&
           target->transaction_seq != 0u;
}

int gsm_mo_call_target_matches(const GsmMoCall *call,
                               const GsmMoCallTarget *target)
{
    return call && call->target_stage != GSM_MO_CALL_TARGET_STAGE_NONE &&
           target_cookie_equal(&call->target, target);
}

int gsm_mo_call_admit_target_assignment(
    GsmMoCall *call, const GsmMoCallTarget *target)
{
    if (!call || call->state != GSM_MO_CALL_WAIT_ASSIGNMENT ||
        call->traffic_link_admitted ||
        call->target_stage != GSM_MO_CALL_TARGET_STAGE_NONE ||
        !call->tch_valid || !gsm_mo_call_target_valid(target) ||
        target->arfcn != call->tch_arfcn || target->tsc != call->tch_tsc ||
        target->tn != call->tch_tn)
        return 0;
    call->target = *target;
    call->target_stage = GSM_MO_CALL_TARGET_STAGE_ASSIGNMENT;
    call->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_admit_target_sabm(GsmMoCall *call,
                                  const GsmMoCallTarget *target)
{
    if (!call || call->state != GSM_MO_CALL_WAIT_ASSIGNMENT ||
        call->target_stage != GSM_MO_CALL_TARGET_STAGE_ASSIGNMENT ||
        !gsm_mo_call_target_matches(call, target))
        return 0;
    call->target_stage = GSM_MO_CALL_TARGET_STAGE_SABM;
    call->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_admit_target_ua(GsmMoCall *call,
                                const GsmMoCallTarget *target)
{
    if (!call || call->state != GSM_MO_CALL_WAIT_ASSIGNMENT ||
        call->target_stage != GSM_MO_CALL_TARGET_STAGE_SABM ||
        !gsm_mo_call_target_matches(call, target))
        return 0;
    call->target_stage = GSM_MO_CALL_TARGET_STAGE_UA;
    call->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_invalidate_target(GsmMoCall *call)
{
    if (!call || call->target_stage == GSM_MO_CALL_TARGET_STAGE_NONE ||
        call->target_stage == GSM_MO_CALL_TARGET_STAGE_COMPLETE)
        return 0;
    memset(&call->target, 0, sizeof call->target);
    call->target_stage = GSM_MO_CALL_TARGET_STAGE_NONE;
    call->traffic_link_admitted = 0u;
    call->tx_ns = 0u;
    call->rx_ns = 0u;
    call->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_prepare_target_sabm(
    const GsmMoCall *call,
    const uint8_t uplink[GSM_MO_CALL_FRAME_BYTES],
    const GsmMoCallTarget *target, GsmMoCallResult *result)
{
    if (!call || !uplink || !target || !result)
        return 0;
    gsm_mo_call_i_init_result(call, result);
    if (call->state != GSM_MO_CALL_WAIT_ASSIGNMENT ||
        call->target_stage != GSM_MO_CALL_TARGET_STAGE_SABM ||
        !gsm_mo_call_target_matches(call, target)) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    if (!gsm_mo_lapdm_traffic_sabm_valid(uplink)) {
        result->reason = GSM_MO_CALL_REASON_BAD_MESSAGE;
        return 0;
    }
    if (!gsm_mo_call_build_ua(uplink, result->outbound)) {
        result->reason = GSM_MO_CALL_REASON_BAD_MESSAGE;
        return 0;
    }
    result->outbound_valid = 1u;
    result->rebase_traffic = 1u;
    result->target_action = GSM_MO_CALL_TARGET_ACTION_SABM;
    result->target = *target;
    result->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_prepare_target_assignment_complete(
    const GsmMoCall *call,
    const uint8_t uplink[GSM_MO_CALL_FRAME_BYTES],
    const GsmMoCallTarget *target, GsmMoCallResult *result)
{
    if (!call || !uplink || !target || !result)
        return 0;
    gsm_mo_call_i_init_result(call, result);
    if (call->state != GSM_MO_CALL_WAIT_ASSIGNMENT ||
        !call->traffic_link_admitted ||
        call->target_stage != GSM_MO_CALL_TARGET_STAGE_UA ||
        !gsm_mo_call_target_matches(call, target)) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    result->reason = gsm_mo_call_i_assignment_complete(call, uplink, result);
    if (result->reason != GSM_MO_CALL_REASON_NONE)
        return 0;
    result->target_action = GSM_MO_CALL_TARGET_ACTION_ASSIGNMENT_COMPLETE;
    result->target_promote = 1u;
    result->target = *target;
    return 1;
}

/* Validate the promoted bearer before sharing the held-call exchange. */
int gsm_mo_call_prepare_target_held_uplink(
    const GsmMoCall *call,
    const uint8_t uplink[GSM_MO_CALL_FRAME_BYTES],
    const GsmMoCallTarget *target, GsmMoCallResult *result)
{
    if (!call || !uplink || !target || !result)
        return 0;
    gsm_mo_call_i_init_result(call, result);
    if (call->state != GSM_MO_CALL_WAIT_ASSIGNMENT ||
        !call->traffic_link_admitted || !call->answer_hold ||
        call->target_stage != GSM_MO_CALL_TARGET_STAGE_COMPLETE ||
        !gsm_mo_call_target_matches(call, target)) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    result->reason = gsm_mo_call_i_held_uplink(call, uplink, result);
    return result->reason == GSM_MO_CALL_REASON_NONE;
}

int gsm_mo_call_admit_target_promotion(
    GsmMoCall *call, const GsmMoCallResult *result,
    const GsmMoCallTarget *target)
{
    if (!call || !result || !target ||
        result->target_action != GSM_MO_CALL_TARGET_ACTION_ASSIGNMENT_COMPLETE ||
        result->target_promote == 0u || result->reason != GSM_MO_CALL_REASON_NONE ||
        result->before != call->state ||
        (result->after != GSM_MO_CALL_WAIT_CONNECT_ACK &&
         !(result->after == GSM_MO_CALL_WAIT_ASSIGNMENT &&
           call->answer_hold)) ||
        call->state != GSM_MO_CALL_WAIT_ASSIGNMENT ||
        call->target_stage != GSM_MO_CALL_TARGET_STAGE_UA ||
        !gsm_mo_call_target_matches(call, target) ||
        !target_cookie_equal(&result->target, target))
        return 0;
    call->target_stage = GSM_MO_CALL_TARGET_STAGE_COMPLETE;
    call->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_target_result_valid(const GsmMoCall *call,
                                    const GsmMoCallResult *result)
{
    if (!call || !result)
        return 0;
    if (result->target_action == GSM_MO_CALL_TARGET_ACTION_NONE)
        return 1;
    if (!gsm_mo_call_target_valid(&result->target) ||
        !gsm_mo_call_target_matches(call, &result->target))
        return 0;
    if (result->target_action == GSM_MO_CALL_TARGET_ACTION_SABM)
        return result->target_promote == 0u && result->rebase_traffic &&
               call->target_stage == GSM_MO_CALL_TARGET_STAGE_UA;
    if (result->target_action ==
        GSM_MO_CALL_TARGET_ACTION_ASSIGNMENT_COMPLETE)
        return result->target_promote != 0u &&
               call->target_stage == GSM_MO_CALL_TARGET_STAGE_COMPLETE;
    return 0;
}
