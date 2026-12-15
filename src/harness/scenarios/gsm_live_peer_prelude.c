#include "harness/scenarios/gsm_live_peer_prelude.h"

#include "gsm/l2/gsm_ua.h"

#include <string.h>

static int tuple_event(const CobbaRfP1Event *event)
{
    return event && event->valid && event->assignment_valid && event->config_valid &&
           event->assignment_generation && event->config_epoch &&
           event->arfcn_valid && event->bsic_valid && event->channel_type_valid &&
           event->tn_valid && event->subslot_valid && event->tsc_valid;
}

static int live_assignment_matches(const GsmLivePeer *peer,
                                   const CobbaRfP1Event *event)
{
    const GsmBtsState *bts;
    const GsmBtsRxAssignment *rx;

    if (!peer || !peer->ports.bts || !peer->ports.radio ||
        !tuple_event(event))
        return 0;
    bts = peer->ports.bts;
    rx = &peer->ports.radio->rx_assignment;
    return bts->frozen && bts->epoch == event->config_epoch &&
           bts->assignment_generation == event->assignment_generation &&
           rx->valid && rx->locked && rx->config_frozen &&
           rx->generation == event->assignment_generation &&
           rx->config_epoch == bts->epoch && rx->source_seq &&
           rx->transaction_seq && rx->arfcn == event->arfcn &&
           rx->bsic == event->bsic && rx->channel_type == event->channel_type &&
           rx->tn == event->tn && rx->subslot == event->subslot &&
           rx->tsc == event->tsc;
}

void gsm_live_peer_clear_mo_prelude(GsmLivePeer *peer)
{
    if (!peer)
        return;
    peer->mo_prelude_count = 0u;
    memset(peer->mo_prelude, 0, sizeof peer->mo_prelude);
}

int gsm_live_peer_mo_prelude_has_type(const GsmLivePeer *peer,
                                      CobbaRfP1EventType type)
{
    if (!peer)
        return 0;
    for (unsigned i = 0; i < peer->mo_prelude_count; ++i)
        if (peer->mo_prelude[i].type == type)
            return 1;
    return 0;
}

int gsm_live_peer_mo_prelude_store_assignment(GsmLivePeer *peer,
                                              const CobbaRfP1Event *event)
{
    if (!peer || !event)
        return 0;
    for (unsigned i = 0; i < peer->mo_prelude_count; ++i) {
        if (peer->mo_prelude[i].type == COBBA_RF_P1_ASSIGNMENT) {
            peer->mo_prelude[i] = *event;
            return 1;
        }
    }
    if (peer->mo_prelude_count >= GSM_LIVE_PEER_MO_PRELUDE_MAX)
        return 0;
    peer->mo_prelude[peer->mo_prelude_count++] = *event;
    return 1;
}

static const CobbaRfP1Event *mo_prelude_assignment(const GsmLivePeer *peer)
{
    if (!peer)
        return NULL;
    for (unsigned i = peer->mo_prelude_count; i; --i) {
        const CobbaRfP1Event *event = &peer->mo_prelude[i - 1u];
        if (event->type == COBBA_RF_P1_ASSIGNMENT && tuple_event(event))
            return event;
    }
    return NULL;
}

/* The handset has not identified the service until its SAPI-0 SABM.
 * A local, ready peer cannot claim this assignment on an empty poll.
 * Match all three current access events and leave the first UL to P1. */
bool gsm_live_peer_waiting_for_sabm(const GsmLivePeer *peer)
{
    if (!peer || !peer->initialized || peer->state != GSM_LIVE_PEER_READY ||
        peer->mo_owner != GSM_LIVE_PEER_MO_NONE || peer->mo_prelude_count != 3u ||
        peer->mo_prelude[0].type != COBBA_RF_P1_RACH ||
        peer->mo_prelude[1].type != COBBA_RF_P1_AGCH ||
        peer->mo_prelude[2].type != COBBA_RF_P1_ASSIGNMENT)
        return false;
    const CobbaRfP1Event *assignment = &peer->mo_prelude[2];
    return peer->mo_prelude[0].valid && peer->mo_prelude[0].decoded &&
           peer->mo_prelude[1].valid &&
           peer->mo_prelude[0].sequence < peer->mo_prelude[1].sequence &&
           peer->mo_prelude[1].sequence < assignment->sequence &&
           peer->p1_sequence == assignment->sequence && assignment->channel_type == 8u &&
           live_assignment_matches(peer, assignment);
}

int gsm_live_peer_mo_prelude_pending(const GsmLivePeer *peer)
{
    if (!peer || !peer->mo_prelude_count)
        return 0;
    const CobbaRfP1Event *assignment = mo_prelude_assignment(peer);
    if (!assignment || !peer->ports.bts || !peer->ports.radio ||
        peer->ports.radio->rx_assignment.valid)
        return 1;

    /* Registration uses the same access prelude. Once its exact assignment
     * completes DISC and is retired, none of that prelude can claim a SABM. */
    const GsmBtsDisc *disc = &peer->ports.bts->disc;
    const GsmBtsRelease *release = &peer->ports.bts->release;
    return !(disc->delivered && disc->history_valid && !disc->pending &&
             !disc->air_pending && !disc->deferred_teardown_seq &&
             disc->assignment_generation == assignment->assignment_generation &&
             disc->cfg_epoch == assignment->config_epoch &&
             disc->arfcn == assignment->arfcn && disc->bsic == assignment->bsic &&
             disc->tn == assignment->tn && disc->subslot == assignment->subslot &&
             disc->tsc == assignment->tsc && release->delivered && release->history_valid &&
             !release->pending && !release->air_pending && !release->await_disc &&
             release->disc_ack_valid &&
             release->disc_ack_source_seq != 0u &&
             release->disc_ack_source_seq == disc->release_ack_source_seq &&
             release->assignment_generation == disc->assignment_generation &&
             release->cfg_epoch == disc->cfg_epoch);
}

static int fn_strictly_after(uint32_t newer, uint32_t older)
{
    uint32_t delta;

    if (newer >= GSM_UA_FN_MODULUS || older >= GSM_UA_FN_MODULUS)
        return 0;
    delta = (newer + GSM_UA_FN_MODULUS - older) % GSM_UA_FN_MODULUS;
    return delta != 0u && delta < GSM_UA_FN_MODULUS / 2u;
}

static int sabm_is_causal(const CobbaRfP1Event *assignment,
                          const CobbaRfP1Event *event)
{
    uint32_t anchor_fn;
    uint32_t sabm_fn;

    if (!assignment || !event || !assignment->sequence || !event->sequence ||
        event->sequence <= assignment->sequence)
        return 0;
    sabm_fn = event->ul.meta.block_fn;
    if (sabm_fn >= GSM_UA_FN_MODULUS)
        return 0;
    /* The assignment's delivery endpoint is the earliest point at which a
     * handset SABM can belong to it.  Old fixtures omit delivery_fn, so use
     * the assignment block as their explicit causal anchor. */
    anchor_fn = assignment->delivery_fn < GSM_UA_FN_MODULUS &&
                assignment->delivery_fn != 0u
                  ? assignment->delivery_fn : assignment->block_fn;
    if (!fn_strictly_after(sabm_fn, anchor_fn))
        return 0;
    if (assignment->timing_qs && event->timing_qs &&
        event->timing_qs <= assignment->timing_qs)
        return 0;
    return 1;
}

int gsm_live_peer_mo_prelude_tuple_match(const GsmLivePeer *peer,
                                         const CobbaRfP1Event *event)
{
    const CobbaRfP1Event *assignment = mo_prelude_assignment(peer);
    return assignment && live_assignment_matches(peer, assignment) &&
           tuple_event(event) && sabm_is_causal(assignment, event) &&
           assignment->assignment_generation == event->assignment_generation &&
           assignment->config_epoch == event->config_epoch &&
           assignment->arfcn == event->arfcn && assignment->bsic == event->bsic &&
           assignment->channel_type == event->channel_type &&
           assignment->tn == event->tn && assignment->subslot == event->subslot &&
           assignment->tsc == event->tsc && event->ul.meta.source_seq &&
           event->ul.meta.cfg_epoch == assignment->assignment_generation &&
           event->ul.meta.arfcn == assignment->arfcn &&
           event->ul.meta.bsic == assignment->bsic &&
           event->ul.meta.tn == assignment->tn &&
           event->ul.meta.subslot == assignment->subslot &&
           event->ul.meta.tsc == assignment->tsc &&
           event->ul.meta.block_fn < GSM_UA_FN_MODULUS &&
           (!event->block_fn || event->block_fn == event->ul.meta.block_fn);
}
