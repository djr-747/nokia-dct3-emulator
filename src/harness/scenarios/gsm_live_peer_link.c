/* Live-peer internet-leg intake.  See gsm_live_peer_link.h.  This TU is
 * QUIC-free: the owner-bundle pump lives in gsm_live_peer_link_pump.c. */
#include "harness/scenarios/gsm_live_peer_link.h"

#include <string.h>

/* Bounded from_net drain per poll. */
#define PEER_LINK_DRAIN_MAX 8u

static void link_notify_network_clear(const GsmLivePeer *peer, int leg, int origin, int cause)
{
    if (peer->service_ops.notify_network_clear)
        peer->service_ops.notify_network_clear(peer->service_ops.ctx, leg, origin, cause);
    else /* Preserve legacy service observers, including radio-less endpoints. */
        gsm_live_peer_notify_disconnected(peer, leg, origin, cause);
}

static int link_send_to_net(GsmLivePeer *peer,
                            const GsmLinkCtrlRecord *record)
{
    if (!peer)
        return 0;
    return gsm_link_ctrl_send(&peer->link_endpoint, record) ? 1 : 0;
}

static int link_answer_connected(GsmLivePeer *peer)
{
    GsmLinkCtrlRecord rec;

    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_STATUS;
    rec.payload[0] = GSM_LINK_NOTIFY_CONNECTED;
    rec.payload_len = 1u;
    if (!link_send_to_net(peer, &rec))
        return 0;
    peer->link_mt_offer_pending = 0u;
    memset(peer->link_mt_offer_request, 0,
           sizeof peer->link_mt_offer_request);
    return 1;
}

static int link_clear_mt_offer(GsmLivePeer *peer, int gsm_cause)
{
    GsmLinkCtrlRecord rec;

    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_CLEAR;
    rec.payload[0] = 1u;
    rec.payload[1] = (uint8_t)gsm_cause;
    rec.payload_len = 2u;
    if (!link_send_to_net(peer, &rec))
        return 0;
    /* No voice reset: the offer never carried media, and the agent's
     * END_ACK echo drives the consumer-side reset. */
    peer->link_mt_offer_pending = 0u;
    memset(peer->link_mt_offer_request, 0,
           sizeof peer->link_mt_offer_request);
    return 1;
}

/* Flush one retained busy-out/reject CLEAR straight at the endpoint
 * (the same transport the intake sends answer on, not the milestone
 * notify path: a retained response is owed to a received PAGE even
 * with no radio attached).  Clears the flag only on delivery; the
 * caller retries every poll until the control queue accepts it. */
int gsm_live_peer_link_flush_busy_out(GsmLivePeer *peer)
{
    GsmLinkCtrlRecord rec;

    if (!peer || !peer->link_mt_busy_out_wanted)
        return 1;
    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_CLEAR;
    rec.payload[0] = 1u;
    rec.payload[1] = peer->link_mt_busy_cause;
    rec.payload_len = 2u;
    if (!link_send_to_net(peer, &rec))
        return 0;
    peer->link_mt_busy_out_wanted = 0u;
    return 1;
}

/* Returns 1 to keep draining, 0 to stop (backpressure). */
static int link_intake_record(GsmLivePeer *peer,
                              const GsmLinkCtrlRecord *rec)
{
    if (!peer || !rec)
        return 1;
    switch (rec->kind) {
    case GSM_LINK_CTRL_PAGE:
        if (rec->payload_len != 17u)
            return 1;
        if (rec->payload[0] == 0u) {
            /* Withdrawn: a held offer dies terminally.  No media ever
             * flowed (DL needs an active call), so no voice reset.
             * A not-yet-started handoff is cancelled outright so the
             * next poll cannot resurrect the withdrawn call, and a
             * retained busy-out for that same page is moot — the relay
             * already forgot it, so there is nothing to answer.
             * A pending busy-out means the withdraw names that refused
             * page, not an active leg: cancel the response and leave a
             * link-owned call alone.  Only with no busy-out outstanding
             * does the withdraw name the forgotten link-owned leg,
             * which is released at the poll boundary the same way a
             * locally cleared one is (the agent drops the echoed CLEAR
             * for the forgotten call). */
            int busy_owed = peer->link_mt_busy_out_wanted ? 1 : 0;
            peer->link_mt_offer_pending = 0u;
            memset(peer->link_mt_offer_request, 0,
                   sizeof peer->link_mt_offer_request);
            peer->link_mt_adapter_wanted = 0u;
            peer->link_mt_busy_out_wanted = 0u;
            if (!busy_owed && peer->link_mt_link_owned &&
                peer->state == GSM_LIVE_PEER_MT_CALL)
                peer->link_mt_release_wanted = 1u;
            return 1;
        }
        if (rec->payload[0] != 1u)
            return 1;
        /* A radio leg already owns the single call slot: retain a
         * busy-out for the poll boundary rather than double-answering
         * (matches the agent's own busy rule; SMS states do not block
         * voice).  The record is already consumed, so the response
         * itself is retained until its CLEAR is delivered. */
        if (peer->state == GSM_LIVE_PEER_MT_CALL ||
            peer->state == GSM_LIVE_PEER_MO_CALL) {
            peer->link_mt_busy_out_wanted = 1u;
            peer->link_mt_busy_cause = 17u;
            return 1;
        }
        /* Consult the service with a NULL caller: the wire page
         * carries no caller identity, which is not the same as the
         * radio path's withheld-CLI admit rule (the helper would
         * admit without asking).  No installed callback admits. */
        {
            GsmLinkDecision d = GSM_LINK_DECISION_ADMIT;
            if (peer->service_ops.decide_mt_call)
                d = peer->service_ops.decide_mt_call(
                    peer->service_ops.ctx, NULL);
            if (d == GSM_LINK_DECISION_REJECT) {
                /* Retained like the busy-out above: progress() owns
                 * the CLEAR and retries it until delivered, so a
                 * full control queue cannot lose the reject. */
                peer->link_mt_busy_out_wanted = 1u;
                peer->link_mt_busy_cause = 17u;
                return 1;
            }
            if (d == GSM_LINK_DECISION_DEFER) {
                /* Preserve the offer for the operator: a later
                 * answer_mt / reject_mt resolves it.  Nothing
                 * starts until then, radio or not. */
                memcpy(peer->link_mt_offer_request, rec->payload + 1u,
                       16u);
                peer->link_mt_offer_pending = 1u;
                return 1;
            }
        }
        if (peer->ports.bts && peer->ports.radio) {
            /* Production radio: hand the offer to the poll boundary,
             * which runs the real MT adapter (paging, setup,
             * alerting over the emulated air interface) with unknown
             * CLI.  The offer is consumed by the handoff (a held
             * DEFER offer it supersedes dies with it); the handset
             * answers through MMI and the notify edge posts STATUS
             * connected when audio connects. */
            peer->link_mt_adapter_wanted = 1u;
            peer->link_mt_offer_pending = 0u;
            memset(peer->link_mt_offer_request, 0,
                   sizeof peer->link_mt_offer_request);
            return 1;
        }
        /* Bare-endpoint fixtures (no radio): hold the offer for the
         * operator.  MANUAL waits for link_answer_mt; anything else
         * answers immediately. */
        memcpy(peer->link_mt_offer_request, rec->payload + 1u, 16u);
        peer->link_mt_offer_pending = 1u;
        if (peer->service_ops.answer_policy == GSM_LINK_ANSWER_MANUAL)
            return 1;
        return link_answer_connected(peer);
    case GSM_LINK_CTRL_CALL_STATUS:
        if (rec->payload_len < 1u)
            return 1;
        if (rec->payload_len >= 2u && rec->payload[1] == 0u) {
            peer->link_mo_echo_bits |= rec->payload[0];
            /* A relay echo proves the MO leg is internet-routed (a
             * radio MO leg carries no relay progress). */
            peer->link_mo_link_owned = 1u;
            /* Internet-owned handsets leave on Channel Release
             * without a DISC; let the adapter close that wait. */
            peer->mo_call.proactive_dup_close = 1u;
        } else if (rec->payload_len >= 2u && rec->payload[1] == 1u)
            peer->link_mt_echo_bits |= rec->payload[0];
        return 1;
    case GSM_LINK_CTRL_CALL_CLEAR: {
        int leg = 0, origin = 0, cause = 0;
        if (rec->payload_len < 2u)
            return 1;
        origin = rec->payload[0];
        cause = rec->payload[1];
        if (rec->payload_len >= 3u)
            leg = rec->payload[2] ? 1 : 0;
        if (leg)
            peer->mo_call.link_clear_remote = 1u;
        else
            peer->mt_call.link_clear_remote = 1u;
        link_notify_network_clear(peer, leg, origin, cause);
        if (!leg) {
            /* MT-leg clear: a held offer dies with the call (answering
             * it afterwards must refuse), and a not-yet-started
             * handoff is cancelled outright so the next poll cannot
             * resurrect the cleared call. */
            peer->link_mt_offer_pending = 0u;
            memset(peer->link_mt_offer_request, 0,
                   sizeof peer->link_mt_offer_request);
            peer->link_mt_adapter_wanted = 0u;
        }
        /* A link-started adapter call is released at the poll
         * boundary through the normal handset-clear path (the relay
         * already knows; the agent drops the echoed CLEAR for the
         * forgotten call). */
        if (!leg && peer->link_mt_link_owned &&
            peer->state == GSM_LIVE_PEER_MT_CALL)
            peer->link_mt_release_wanted = 1u;
        /* Consumer-side voice reset on the peer owner.  The agent
         * dropped this call's context (and fenced its staged
         * datagrams) before delivering this record, so the reset is
         * ordered after its last DL delivery. */
        gsm_link_voice_reset_dl(&peer->link_endpoint);
        return 1;
    }
    case GSM_LINK_CTRL_CALL_END_ACK:
        /* Quiescence handshake for a locally-initiated clear: the
         * agent quiesced DL production before emitting this, so the
         * consumer-side reset is ordered.  No state change, no
         * notify — the local side already knows the call ended. */
        gsm_link_voice_reset_dl(&peer->link_endpoint);
        return 1;
    case GSM_LINK_CTRL_SMS_RESULT:
        /* The refused echo comes back with a zero payload and the
         * originating op: surface it for the SMS path.  Anything else
         * (routed ACCEPTED/failed/delivered outcomes) is dropped here
         * until the S5 harness gateway consumes it. */
        if (rec->payload_len >= 1u && rec->payload[0] == 0u) {
            peer->link_sms_refused++;
            memcpy(peer->link_sms_refused_op, rec->op_id,
                   sizeof peer->link_sms_refused_op);
        }
        return 1;
    default:
        /* to_net PAGE/WAKE have no producer yet; anything else is not
         * an agent product. */
        return 1;
    }
}

int gsm_live_peer_link_answer_mt(GsmLivePeer *peer)
{
    if (!peer || !peer->link_mt_offer_pending)
        return 0;
    if (peer->ports.bts && peer->ports.radio) {
        /* Production radio: the operator answer runs the real MT
         * adapter at the poll boundary (unknown CLI, like the
         * intake handoff); STATUS connected follows from the notify
         * edge once audio connects, never from here. */
        peer->link_mt_adapter_wanted = 1u;
        peer->link_mt_offer_pending = 0u;
        memset(peer->link_mt_offer_request, 0,
               sizeof peer->link_mt_offer_request);
        return 1;
    }
    return link_answer_connected(peer);
}

int gsm_live_peer_link_reject_mt(GsmLivePeer *peer, int gsm_cause)
{
    if (!peer || !peer->link_mt_offer_pending)
        return 0;
    return link_clear_mt_offer(peer, gsm_cause);
}

unsigned gsm_live_peer_link_drain(GsmLivePeer *peer)
{
    unsigned n;

    if (!peer)
        return 0u;
    for (n = 0u; n < PEER_LINK_DRAIN_MAX; n++) {
        GsmLinkCtrlRecord rec;

        if (!gsm_link_ctrl_recv(&peer->link_endpoint, &rec))
            break;
        if (!link_intake_record(peer, &rec))
            break;
    }
    /* A response retained during this drain goes out now, ahead of
     * the next poll's records.  On a full control queue it stays
     * retained (and later records in this same drain already saw the
     * pre-delivery state, so intra-drain cancellation stays exact);
     * the poll boundary retries until it is accepted. */
    (void)gsm_live_peer_link_flush_busy_out(peer);
    return n;
}
