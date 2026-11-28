#include "gsm/l3/gsm_mt_call.h"

int gsm_mt_call_admit_traffic_link(GsmMtCall *c)
{
    if (!c || c->state != GSM_MT_CALL_WAIT_ASSIGNMENT || !c->tch_valid ||
        c->traffic_link_admitted)
        return 0;
    c->traffic_link_admitted = 1u;
    /* The handset's empty SABM starts a new LAPDm link on FACCH.  Neither
     * sequence number carries over from the SDCCH used for Assignment
     * Command. */
    c->tx_ns = 0u;
    c->rx_ns = 0u;
    c->reason = GSM_MT_CALL_REASON_NONE;
    return 1;
}

int gsm_mt_call_admit_ua_delivery(GsmMtCall *c)
{
    if (!c || c->state != GSM_MT_CALL_WAIT_UA_DELIVERY)
        return 0;
    c->state = GSM_MT_CALL_RELEASED;
    c->traffic_link_admitted = 0u;
    c->reason = GSM_MT_CALL_REASON_NONE;
    return 1;
}

/* A BTS timer can end its own release procedure without claiming a
 * transmitted frame or a handset acknowledgement. */
int gsm_mt_call_admit_release_timeout(GsmMtCall *c)
{
    if (!c || (c->state != GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               c->state != GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               c->state != GSM_MT_CALL_WAIT_UA_DELIVERY)) return 0;
    c->state = GSM_MT_CALL_RELEASED;
    c->traffic_link_admitted = 0u;
    c->reason = GSM_MT_CALL_REASON_NONE;
    return 1;
}
