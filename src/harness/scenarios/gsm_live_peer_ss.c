#include "harness/scenarios/gsm_live_peer_internal.h"

#include <string.h>

static int matches_imsi(const char *imsi, const uint8_t *identity)
{
    /* CM SERVICE REQUEST was already checked for IMSI type, length and
     * BCD. Its first digit shares the type byte. */
    unsigned digits = (identity[0] & 8) ? 15 : 14;
    for (unsigned i = 0; i < digits; ++i) {
        unsigned byte = identity[(i + 1u) / 2u];
        unsigned digit = (i & 1) ? byte & 15 : byte >> 4;
        if (imsi[i] != '0' + (int)digit)
            return 0;
    }
    return imsi[digits] == 0;
}

static int slot(const GsmLivePeer *peer)
{
    int free_slot = -1;
    for (unsigned i = 0; i < sizeof peer->ss.entries / sizeof peer->ss.entries[0]; ++i) {
        const GsmLiveSubscription *entry = &peer->ss.entries[i];
        if (!entry->imsi[0]) {
            if (free_slot < 0)
                free_slot = (int)i;
        } else if (!strncmp(entry->imsi, peer->imsi, sizeof entry->imsi)) {
            return (int)i;
        }
    }
    return free_slot;
}

const GsmSsSubscriber *gsm_live_peer_subscription(const GsmLivePeer *peer)
{
    int i = peer ? slot(peer) : -1;
    return i < 0 || !peer->ss.entries[i].imsi[0] ? NULL : &peer->ss.entries[i].settings;
}

int gsm_live_peer_i_ss_begin(GsmLivePeer *peer, const uint8_t *sabm)
{
    int i = slot(peer);
    if (i < 0 || !matches_imsi(peer->imsi, sabm + 11))
        return 0;
    GsmMoCall *leg = &peer->mo_call.call;
    leg->ss.reply.subscriber = peer->ss.entries[i].settings;
    return 1;
}

void gsm_live_peer_i_ss_finish(GsmLivePeer *peer)
{
    const GsmMoSs *ss = &peer->mo_call.call.ss;
    const GsmSsResult *r = &ss->reply;
    int i = slot(peer);
    if (i < 0 || !ss->sent || ss->sent != r->length)
        return;
    peer->ss.completed++;
    peer->ss.operation = r->operation;
    peer->ss.service = r->service;
    peer->ss.error = r->error;
    if (r->error)
        return;
    GsmLiveSubscription *entry = &peer->ss.entries[i];
    /* Empty entries cost no slots. Interrogating an unconfigured
     * service cannot fill up the switch. */
    if (!memcmp(&r->subscriber, &(GsmSsSubscriber){0}, sizeof r->subscriber)) {
        *entry = (GsmLiveSubscription){0};
    } else {
        memcpy(entry->imsi, peer->imsi, sizeof entry->imsi);
        entry->settings = r->subscriber;
    }
}
