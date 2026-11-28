#include "gsm/l3/gsm_mo_call.h"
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

static unsigned next_sequence(const GsmMoCall *call)
{
    unsigned sequence = call->source_sequence + 1u;
    return sequence ? sequence : 1u;
}

static void fill(uint8_t *frame)
{
    memset(frame, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
}

static void i_frame(uint8_t *frame, unsigned ns, unsigned nr,
                    const uint8_t *info, unsigned length)
{
    fill(frame);
    frame[0] = 0x03u;
    frame[1] = (uint8_t)(((ns & 7u) << 1) | ((nr & 7u) << 5));
    frame[2] = (uint8_t)((length << 2) | 1u);
    memcpy(frame + 3u, info, length);
}

static int sabm_traffic_valid(const uint8_t *frame)
{
    if (!frame || frame[0] != 0x01u || frame[1] != 0x3fu ||
        frame[2] != 0x01u)
        return 0;
    for (unsigned i = 3u; i < GSM_MO_CALL_FRAME_BYTES; ++i) {
        if (frame[i] != GSM_MO_CALL_FILL)
            return 0;
    }
    return 1;
}

static int assignment_complete_valid(const uint8_t *info, unsigned length)
{
    return length == 3u && info[0] == 0x06u && info[1] == 0x29u &&
           info[2] == 0x00u;
}

static int connect_ack_valid(const GsmMoCall *call, const uint8_t *info,
                             unsigned length)
{
    return call && call->cc_ti_pd_valid && length == 2u &&
           info[0] == call->cc_mobile_ti_pd && info[1] == 0x0fu;
}

static int disconnect_valid(const GsmMoCall *call, const uint8_t *info,
                            unsigned length)
{
    return call && call->cc_ti_pd_valid && info && length == 5u &&
           info[0] == call->cc_mobile_ti_pd && info[1] == 0x65u &&
           info[2] == 0x02u && info[3] == 0xe0u && info[4] == 0x90u;
}

static void build_release(const GsmMoCall *call, unsigned ns, unsigned nr,
                          unsigned pf, uint8_t *frame)
{
    uint8_t info[] = {0x00u, 0x2du};
    info[0] = (uint8_t)(call->cc_mobile_ti_pd ^ 0x80u);
    i_frame(frame, ns, nr, info, sizeof info);
    if (pf)
        frame[1] |= 0x10u;
}

static void build_cc(unsigned ns, unsigned nr, uint8_t network_ti_pd,
                     uint8_t type, uint8_t *frame)
{
    const uint8_t info[] = { network_ti_pd, type };
    i_frame(frame, ns, nr, info, sizeof info);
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
    memset(result, 0, sizeof *result);
    result->before = call->state;
    result->after = call->state;
    result->source_sequence = next_sequence(call);
    if (call->state != GSM_MO_CALL_WAIT_ASSIGNMENT ||
        call->target_stage != GSM_MO_CALL_TARGET_STAGE_SABM ||
        !gsm_mo_call_target_matches(call, target)) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    if (!sabm_traffic_valid(uplink)) {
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
    unsigned ns = 0u, nr = 0u, length = 0u, pf = 0u;
    GsmMoCallReason why;

    if (!call || !uplink || !target || !result)
        return 0;
    memset(result, 0, sizeof *result);
    result->before = call->state;
    result->after = call->state;
    result->source_sequence = next_sequence(call);
    if (call->state != GSM_MO_CALL_WAIT_ASSIGNMENT ||
        !call->traffic_link_admitted ||
        call->target_stage != GSM_MO_CALL_TARGET_STAGE_UA ||
        !gsm_mo_call_target_matches(call, target)) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    why = gsm_mo_lapdm_parse_i(uplink, &ns, &nr, &length, &pf);
    if (why == GSM_MO_CALL_REASON_NONE && (ns != 0u || nr != 0u))
        why = GSM_MO_CALL_REASON_BAD_SEQUENCE;
    if (why == GSM_MO_CALL_REASON_NONE &&
        !assignment_complete_valid(uplink + 3u, length))
        why = GSM_MO_CALL_REASON_BAD_MESSAGE;
    if (why != GSM_MO_CALL_REASON_NONE) {
        result->reason = why;
        return 0;
    }
    /* Under answer hold the RF target promotion still happens (physical
     * reality), but the network CONNECT waits for the service.  The
     * assignment still needs its LAPDm acknowledgement (GSM 04.06
     * section 5.5.2): the RR frame below acks the COMPLETE independently
     * so a long ringing period does not drive the handset into T200
     * recovery. */
    if (call->answer_hold) {
        gsm_mo_lapdm_rr_response(result->outbound, 1u, pf);
        result->outbound_valid = 1u;
        result->after = GSM_MO_CALL_WAIT_ASSIGNMENT;
    } else {
        build_cc(0u, 1u, (uint8_t)(call->cc_mobile_ti_pd ^ 0x80u),
                 0x07u, result->outbound);
        result->outbound_valid = 1u;
        result->after = GSM_MO_CALL_WAIT_CONNECT_ACK;
    }
    result->target_action = GSM_MO_CALL_TARGET_ACTION_ASSIGNMENT_COMPLETE;
    result->target_promote = 1u;
    result->target = *target;
    result->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

/* Uplink handling while the retuned bearer stands under answer hold
 * (WAIT_ASSIGNMENT, traffic admitted, target promotion complete).  Mirrors
 * the same-timeslot held branch in gsm_mo_call_prepare: the promoted RF
 * reality is untouched, supervisory RR acks and retransmitted ASSIGNMENT
 * COMPLETEs are absorbed, handset pre-answer clearing runs the normal
 * DISCONNECT/RELEASE exchange, and an early CONNECT ACK is rejected as
 * out of order rather than malformed.  The cookie binds the uplink to the
 * promoted bearer exactly like the completing path. */
int gsm_mo_call_prepare_target_held_uplink(
    const GsmMoCall *call,
    const uint8_t uplink[GSM_MO_CALL_FRAME_BYTES],
    const GsmMoCallTarget *target, GsmMoCallResult *result)
{
    unsigned ns = 0u, nr = 0u, length = 0u, pf = 0u;
    GsmMoCallReason why;

    if (!call || !uplink || !target || !result)
        return 0;
    memset(result, 0, sizeof *result);
    result->before = call->state;
    result->after = call->state;
    result->source_sequence = next_sequence(call);
    if (call->state != GSM_MO_CALL_WAIT_ASSIGNMENT ||
        !call->traffic_link_admitted || !call->answer_hold ||
        call->target_stage != GSM_MO_CALL_TARGET_STAGE_COMPLETE ||
        !gsm_mo_call_target_matches(call, target)) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    if (uplink[0] == 0x03u) {
        why = gsm_mo_lapdm_parse_rr(uplink, &nr, &pf);
        if (why == GSM_MO_CALL_REASON_NONE && nr != call->tx_ns)
            why = GSM_MO_CALL_REASON_BAD_SEQUENCE;
        if (why == GSM_MO_CALL_REASON_NONE) {
            result->supervisory = 1u;
            result->source_sequence = call->source_sequence;
            result->after = GSM_MO_CALL_WAIT_ASSIGNMENT;
            result->reason = GSM_MO_CALL_REASON_NONE;
            return 1;
        }
        result->reason = why;
        return 0;
    }
    why = gsm_mo_lapdm_parse_i(uplink, &ns, &nr, &length, &pf);
    if (why == GSM_MO_CALL_REASON_NONE && ns == 0u && nr == 0u &&
        assignment_complete_valid(uplink + 3u, length)) {
        /* Retransmitted ASSIGNMENT COMPLETE on the promoted bearer:
         * answer each repost with the LAPDm RR acknowledgement
         * (GSM 04.06 section 5.5.2); the bearer and the hold are
         * unchanged. */
        gsm_mo_lapdm_rr_response(result->outbound, 1u, pf);
        result->outbound_valid = 1u;
        result->after = GSM_MO_CALL_WAIT_ASSIGNMENT;
    } else if (why == GSM_MO_CALL_REASON_NONE &&
               ns == call->rx_ns && nr == call->tx_ns &&
               disconnect_valid(call, uplink + 3u, length)) {
        build_release(call, call->tx_ns, (unsigned)(ns + 1u) & 7u, pf,
                      result->outbound);
        result->outbound_valid = 1u;
        result->delivery = GSM_MO_CALL_DELIVERY_RELEASE;
        result->after = GSM_MO_CALL_WAIT_RELEASE_DELIVERY;
    } else if (why == GSM_MO_CALL_REASON_NONE &&
               connect_ack_valid(call, uplink + 3u, length)) {
        why = GSM_MO_CALL_REASON_OUT_OF_ORDER;
    } else if (why == GSM_MO_CALL_REASON_NONE) {
        why = GSM_MO_CALL_REASON_BAD_MESSAGE;
    }
    if (why != GSM_MO_CALL_REASON_NONE) {
        result->reason = why;
        return 0;
    }
    result->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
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
