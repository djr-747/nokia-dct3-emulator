/* Live-peer internet-leg composition pump (needs the owner bundle,
 * hence QUIC/TLS headers).  Split from gsm_live_peer_link.c so the
 * intake/drain/answer TU stays QUIC-free for binaries that only route
 * from_net records (test_mad2, fixtures, boot_trace link usage).
 * See gsm_live_peer_link.h. */
#include "harness/scenarios/gsm_live_peer_link.h"

#include "net/gsm_link_owner.h"

int gsm_live_peer_link_poll(GsmLivePeer *peer, GsmLinkOwner *owner,
                            uint64_t now_ms)
{
    int live = 0;

    if (!peer)
        return 0;
    if (owner)
        live = gsm_link_owner_poll(owner, &peer->link_endpoint, now_ms);
    (void)gsm_live_peer_link_drain(peer);
    return live;
}
