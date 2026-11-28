#include "gsm/l3/gsm_mo_call.h"
#include <string.h>

static int clearing_state(GsmMoCallState s)
{
    return s == GSM_MO_CALL_WAIT_CONNECT_ACK ||
        s == GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY ||
        s == GSM_MO_CALL_WAIT_NETWORK_RELEASE ||
        s == GSM_MO_CALL_WAIT_RELEASE_DELIVERY ||
        s == GSM_MO_CALL_WAIT_RELEASE_COMPLETE ||
        s == GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY;
}

int gsm_mo_call_prepare_timeout(const GsmMoCall *c, GsmCallTimeout t,
                                 GsmMoCallResult *r)
{
    unsigned ns, cause = 0u;
    if (!c || !r || !c->cc_ti_pd_valid) return 0;
    memset(r, 0, sizeof *r);
    r->before = c->state;
    r->source_sequence = c->source_sequence + 1u;
    if (!r->source_sequence) r->source_sequence = 1u;
    if (t == GSM_CALL_TIMEOUT_CONNECT) {
        if (!gsm_mo_call_prepare_network_disconnect_early(c, r) ||
            c->state != GSM_MO_CALL_WAIT_CONNECT_ACK) return 0;
        r->outbound[7] = 0xe6u; /* cause 102, recovery on timer expiry */
        return 1;
    }
    ns = c->tx_ns;
    if (t == GSM_CALL_TIMEOUT_DISCONNECT) {
        if (c->state != GSM_MO_CALL_WAIT_NETWORK_RELEASE &&
            c->state != GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY) return 0;
        cause = c->timeout_disconnect_cause ? c->timeout_disconnect_cause : 16u;
    } else if (t == GSM_CALL_TIMEOUT_RELEASE_RETRY) {
        if (c->state != GSM_MO_CALL_WAIT_RELEASE_COMPLETE &&
            c->state != GSM_MO_CALL_WAIT_RELEASE_DELIVERY) return 0;
        if (!c->release_acknowledged) ns = (ns - 1u) & 7u;
        cause = c->timeout_release_cause;
    } else if (t == GSM_CALL_TIMEOUT_RELEASE_EXHAUSTED) {
        if (!clearing_state(c->state)) return 0;
        memset(r->outbound, GSM_MO_CALL_FILL, sizeof r->outbound);
        r->outbound[0] = 0x03u; r->outbound[1] = 0x02u;
        r->outbound[2] = 0x0du; r->outbound[3] = 0x06u;
        r->outbound[4] = 0x0du; r->outbound[5] = 0u;
        r->delivery = GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE;
        r->after = GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY;
        r->outbound_valid = 1u;
        return 1;
    } else return 0;
    memset(r->outbound, GSM_MO_CALL_FILL, sizeof r->outbound);
    r->outbound[0] = 0x03u;
    r->outbound[1] = (uint8_t)((ns << 1) | (c->rx_ns << 5));
    r->outbound[2] = cause ? 0x19u : 0x09u;
    r->outbound[3] = (uint8_t)(c->cc_mobile_ti_pd ^ 0x80u);
    r->outbound[4] = 0x2du;
    if (cause) {
        r->outbound[5] = 0x08u; r->outbound[6] = 0x02u;
        r->outbound[7] = 0xe0u; r->outbound[8] = (uint8_t)(0x80u | cause);
    }
    r->outbound_valid = 1u;
    r->delivery = GSM_MO_CALL_DELIVERY_RELEASE;
    r->after = GSM_MO_CALL_WAIT_RELEASE_DELIVERY;
    return 1;
}

int gsm_mo_call_commit_timeout(GsmMoCall *c, GsmCallTimeout t,
                                const GsmMoCallResult *r)
{
    GsmMoCallResult expected;
    if (!r || !gsm_mo_call_prepare_timeout(c, t, &expected) ||
        memcmp(r, &expected, sizeof expected)) return 0;
    if (t != GSM_CALL_TIMEOUT_RELEASE_RETRY || c->release_acknowledged)
        c->tx_ns = (uint8_t)((c->tx_ns + 1u) & 7u);
    if (t == GSM_CALL_TIMEOUT_CONNECT) c->timeout_disconnect_cause = 102u;
    if (t == GSM_CALL_TIMEOUT_DISCONNECT)
        c->timeout_release_cause = c->timeout_disconnect_cause
            ? c->timeout_disconnect_cause : 16u;
    c->release_acknowledged = 0u;
    c->source_sequence = r->source_sequence;
    c->pending_delivery = r->delivery;
    c->pending_delivery_sequence = r->source_sequence;
    c->state = r->after;
    c->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_admit_cc_radio_timeout(GsmMoCall *c)
{
    if (!c || !clearing_state(c->state)) return 0;
    c->state = GSM_MO_CALL_RELEASED;
    c->traffic_link_admitted = c->pending_delivery = 0u;
    c->pending_delivery_sequence = 0u;
    c->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}
