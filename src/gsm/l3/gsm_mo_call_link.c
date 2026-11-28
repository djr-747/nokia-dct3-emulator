#include "gsm/l3/gsm_mo_call.h"

int gsm_mo_call_result_is_link_ack(const GsmMoCall *call,
                                         const GsmMoCallResult *result)
{
    return call && result && result->reason == GSM_MO_CALL_REASON_NONE &&
        result->before == call->state && result->outbound_valid &&
        result->delivery == GSM_MO_CALL_DELIVERY_NONE &&
        result->outbound[0] == 0x01u && result->outbound[2] == 0x01u &&
        (result->outbound[1] & 0x0fu) == 0x01u &&
        ((result->after == GSM_MO_CALL_WAIT_ASSIGNMENT && call->answer_hold) ||
         ((result->before == GSM_MO_CALL_WAIT_CONNECT_ACK ||
           result->before == GSM_MO_CALL_WAIT_NETWORK_RELEASE) &&
          result->after == result->before));
}

int gsm_mo_call_admit_physical_delivery(GsmMoCall *call,
                                        GsmMoCallDelivery delivery,
                                        unsigned source_sequence)
{
    if (!call || source_sequence == 0u || delivery == GSM_MO_CALL_DELIVERY_NONE ||
        call->pending_delivery != (uint8_t)delivery ||
        call->pending_delivery_sequence != source_sequence)
        return 0;

    switch (delivery) {
    case GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT:
        if (call->state != GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY)
            return 0;
        call->state = GSM_MO_CALL_WAIT_NETWORK_RELEASE;
        break;
    case GSM_MO_CALL_DELIVERY_NETWORK_RELEASE_COMPLETE:
        if (call->state != GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY)
            return 0;
        call->state = GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE;
        break;
    case GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE:
        if (call->state != GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY)
            return 0;
        call->state = GSM_MO_CALL_WAIT_DISC;
        break;
    case GSM_MO_CALL_DELIVERY_RELEASE:
        if (call->state != GSM_MO_CALL_WAIT_RELEASE_DELIVERY)
            return 0;
        call->state = GSM_MO_CALL_WAIT_RELEASE_COMPLETE;
        break;
    case GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE:
        if (call->state != GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY)
            return 0;
        call->state = GSM_MO_CALL_WAIT_DISC;
        break;
    case GSM_MO_CALL_DELIVERY_UA:
        if (call->state != GSM_MO_CALL_WAIT_UA_DELIVERY)
            return 0;
        call->state = GSM_MO_CALL_RELEASED;
        call->traffic_link_admitted = 0u;
        break;
    default:
        return 0;
    }
    call->pending_delivery = GSM_MO_CALL_DELIVERY_NONE;
    call->pending_delivery_sequence = 0u;
    call->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_admit_release_delivery(GsmMoCall *call,
                                       unsigned source_sequence)
{
    return gsm_mo_call_admit_physical_delivery(
        call, GSM_MO_CALL_DELIVERY_RELEASE, source_sequence);
}

int gsm_mo_call_admit_channel_release_delivery(GsmMoCall *call,
                                               unsigned source_sequence)
{
    return gsm_mo_call_admit_physical_delivery(
        call, GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE, source_sequence);
}

/* Local BTS deactivation is distinct from any mobile/physical ack. */
static int deactivate_release(GsmMoCall *call)
{
    call->state = GSM_MO_CALL_RELEASED;
    call->pending_delivery = GSM_MO_CALL_DELIVERY_NONE;
    call->pending_delivery_sequence = 0u;
    call->traffic_link_admitted = 0u;
    call->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_admit_channel_release_guard(GsmMoCall *call)
{
    if (!call || call->state != GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY)
        return 0;
    return deactivate_release(call);
}

int gsm_mo_call_admit_disc_quiet_guard(GsmMoCall *call)
{
    if (!call || call->state != GSM_MO_CALL_WAIT_DISC) return 0;
    return deactivate_release(call);
}

int gsm_mo_call_admit_ua_guard(GsmMoCall *call)
{
    if (!call || call->state != GSM_MO_CALL_WAIT_UA_DELIVERY) return 0;
    return deactivate_release(call);
}

int gsm_mo_call_admit_release_timeout(GsmMoCall *call)
{
    if (!call) return 0;
    switch (call->state) {
    case GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE:
    case GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY:
    case GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY:
    case GSM_MO_CALL_WAIT_DISC:
    case GSM_MO_CALL_WAIT_UA_DELIVERY:
        return deactivate_release(call);
    default:
        return 0;
    }
}

int gsm_mo_call_admit_ua_delivery(GsmMoCall *call,
                                  unsigned source_sequence)
{
    return gsm_mo_call_admit_physical_delivery(
        call, GSM_MO_CALL_DELIVERY_UA, source_sequence);
}
