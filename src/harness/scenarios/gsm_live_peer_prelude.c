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
