#include "gsm/l3/gsm_mt_call.h"
#include <string.h>

int gsm_mt_call_prepare_timeout(const GsmMtCall *c, GsmCallTimeout t,
                                 GsmMtCallResult *r)
{
    unsigned ns, cause = 0u;
    if (!c || !r) return 0;
    memset(r, 0, sizeof *r);
    r->before = c->state;
    r->source_sequence = c->source_sequence + 1u;
    if (!r->source_sequence) r->source_sequence = 1u;
    ns = c->tx_ns;
    if (t == GSM_CALL_TIMEOUT_DISCONNECT) {
        if (c->state != GSM_MT_CALL_WAIT_NETWORK_RELEASE) return 0;
        cause = c->clear_cause_valid ? c->clear_cause : 16u;
    } else if (t == GSM_CALL_TIMEOUT_RELEASE_RETRY) {
        if (c->state != GSM_MT_CALL_WAIT_RELEASE_COMPLETE) return 0;
        if (!c->release_acknowledged) ns = (ns - 1u) & 7u;
        cause = c->timeout_release_cause;
    } else if (t == GSM_CALL_TIMEOUT_RELEASE_EXHAUSTED) {
        if (c->state != GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
            c->state != GSM_MT_CALL_WAIT_NETWORK_RELEASE) return 0;
        memset(r->outbound, GSM_MT_CALL_FILL, sizeof r->outbound);
        r->outbound[0] = 0x03u; r->outbound[1] = 0x02u;
        r->outbound[2] = 0x0du; r->outbound[3] = 0x06u;
        r->outbound[4] = 0x0du; r->outbound[5] = 0u;
        r->after = GSM_MT_CALL_WAIT_CHANNEL_RELEASE;
        r->outbound_valid = 1u;
        return 1;
    } else return 0;
    memset(r->outbound, GSM_MT_CALL_FILL, sizeof r->outbound);
    r->outbound[0] = 0x03u;
    r->outbound[1] = (uint8_t)((ns << 1) | (c->rx_ns << 5));
    r->outbound[2] = cause ? 0x19u : 0x09u;
    r->outbound[3] = 0x03u; r->outbound[4] = 0x2du;
    if (cause) {
        r->outbound[5] = 0x08u; r->outbound[6] = 0x02u;
        r->outbound[7] = 0xe0u; r->outbound[8] = (uint8_t)(0x80u | cause);
    }
    r->outbound_valid = 1u;
    r->after = GSM_MT_CALL_WAIT_RELEASE_COMPLETE;
    return 1;
}

int gsm_mt_call_commit_timeout(GsmMtCall *c, GsmCallTimeout t,
                                const GsmMtCallResult *r)
{
    GsmMtCallResult expected;
    if (!r || !gsm_mt_call_prepare_timeout(c, t, &expected) ||
        memcmp(r, &expected, sizeof expected)) return 0;
    if (t != GSM_CALL_TIMEOUT_RELEASE_RETRY || c->release_acknowledged)
        c->tx_ns = (uint8_t)((c->tx_ns + 1u) & 7u);
    if (t == GSM_CALL_TIMEOUT_DISCONNECT)
        c->timeout_release_cause = c->clear_cause_valid ? c->clear_cause : 16u;
    c->release_acknowledged = 0u;
    c->source_sequence = r->source_sequence;
    c->state = r->after;
    c->reason = GSM_MT_CALL_REASON_NONE;
    return 1;
}

int gsm_mt_call_admit_cc_radio_timeout(GsmMtCall *c)
{
    if (!c || (c->state != GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               c->state != GSM_MT_CALL_WAIT_RELEASE_COMPLETE)) return 0;
    c->state = GSM_MT_CALL_RELEASED;
    c->traffic_link_admitted = 0u;
    c->reason = GSM_MT_CALL_REASON_NONE;
    return 1;
}
