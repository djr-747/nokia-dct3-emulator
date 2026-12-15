/* Live-peer internet-leg intake (harness side of the endpoint).
 *
 * The composition owner pumps the agent and QUIC; this TU routes what
 * comes back.  from_net records drain here and drive the service
 * interface, never the radio machines: a relay PAGE is not a radio
 * page, so no RF setup runs for the internet leg — the call lives in
 * the agent and the relay, and the harness observes, decides and
 * answers through to_net records:
 *
 * - PAGE offer: the service decides (decide_mt_call, no caller number
 *   rides the wire page, so NULL decides admit-by-default).  REJECT
 *   and busy retain a CLEAR, flushed at the end of the drain and
 *   retried at the poll boundary until the control queue accepts it;
 *   DEFER and MANUAL hold the offer for the operator
 *   (gsm_live_peer_link_answer_mt / _reject_mt, radio answers run the
 *   MT adapter); AUTO_KEEP answers connected straight away.
 *   A withdraw clears a held offer, cancels a pending handoff, and
 *   cancels a retained busy-out for the same page (leaving an active
 *   link-owned leg alone); an MT-leg CLEAR does the same except it
 *   always releases the active leg it names.  Holding is
 *   terminal-safe (a late restore never resurrects).
 * - PAGE while an offer pends supersedes it (re-page): the newest
 *   offer wins and is decided fresh.
 * - CALL_STATUS echoes only record what the relay actually sent, in
 *   leg-indexed bitmasks the MO hold release reads back.  Nothing is
 *   answered here: the agent already bound the answer.
 * - CALL_CLEAR notifies the service (leg/origin/cause) and marks the
 *   matching adapter's remote-clear flag so terminal attribution stays
 *   consistent if the radio machines also run.
 * - SMS_RESULT with a zero payload is the legacy routed-SMS refusal:
 *   counted with the originating op for the SMS path to observe.  The
 *   agent now forwards routed outcomes (ACCEPTED/failed) and DELIVER
 *   records instead; this drain drops them until the S5 harness
 *   gateway consumes them.
 *
 * to_net answers that do not fit a full control queue stay retained:
 * the drain flushes them after consuming its bounded batch (so records
 * in one drain observe consistent pre-delivery state) and the poll
 * boundary retries until the queue accepts them.  All work per call
 * is bounded.
 */
#ifndef GSM_LIVE_PEER_LINK_H
#define GSM_LIVE_PEER_LINK_H

#include <stdint.h>

#include "gsm/bts/gsm_link_endpoint.h"
#include "harness/scenarios/gsm_live_peer.h"

/* Forward-declared: only pointers cross this header, so including the
 * owner (and its QUIC/TLS stack) here would drag TLS into every
 * harness TU.  gsm_live_peer_link.c includes net/gsm_link_owner.h
 * directly for the pump. */
struct GsmLinkOwner;

#ifdef __cplusplus
extern "C" {
#endif

/* One bounded pump: owner (agent + QUIC), then the from_net drain.
 * Returns nonzero while the link is live.  owner may be NULL (drain
 * only); a disabled owner is inert and the drain finds nothing. */
int gsm_live_peer_link_poll(GsmLivePeer *peer, struct GsmLinkOwner *owner,
                            uint64_t now_ms);
/* Read-only counterpart to the control drain. The network worker
 * publishes with a release store. A retained CLEAR also needs a poll,
 * even if there is no new inbound record. */
static inline int gsm_live_peer_link_drain_pending(const GsmLivePeer *peer)
{
    const GsmLinkCtrlQueue *queue = &peer->link_endpoint.from_net;
    const uint64_t read = __atomic_load_n(&queue->read, __ATOMIC_RELAXED);
    return peer->link_mt_busy_out_wanted ||
           read != __atomic_load_n(&queue->write, __ATOMIC_ACQUIRE);
}

/* from_net intake drain only, for the worker topology: the network
 * worker thread pumps the owner bundle, and the peer's execution owner
 * calls this at its control boundary to route arrived records through
 * the service ops.  Returns the number of records consumed. */
/* Counts records removed from the receive queue, including a refused record. */
unsigned gsm_live_peer_link_drain(GsmLivePeer *peer);
/* Flush one retained busy-out/reject CLEAR at the endpoint, clearing
 * the flag only on delivery (same-poll makeup for a handoff the poll
 * boundary itself just refused; the next drain retries otherwise).
 * Returns nonzero when nothing is retained or the CLEAR was sent. */
int gsm_live_peer_link_flush_busy_out(GsmLivePeer *peer);
/* Answer or reject a held MT offer (MANUAL/DEFERRED).  Answer sends
 * STATUS connected; reject sends CLEAR (handset origin) with cause.
 * Returns nonzero when an offer was actually held. */
int gsm_live_peer_link_answer_mt(GsmLivePeer *peer);
int gsm_live_peer_link_reject_mt(GsmLivePeer *peer, int gsm_cause);

#ifdef __cplusplus
}
#endif

#endif /* GSM_LIVE_PEER_LINK_H */
