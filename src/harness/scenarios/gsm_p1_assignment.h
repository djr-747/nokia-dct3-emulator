#ifndef HARNESS_SCENARIOS_GSM_P1_ASSIGNMENT_H
#define HARNESS_SCENARIOS_GSM_P1_ASSIGNMENT_H

#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/radio.h"

/* The handset's native epoch, event sequence and delivery evidence belong
 * to the adapter. Only these fields identify the serving assignment. */
typedef struct {
    uint32_t generation, config_epoch;
    uint16_t arfcn;
    uint8_t bsic, channel_type, tn, subslot, tsc;
} GsmP1AssignmentId;

/* A call release timer can outlive its receiver. Ignore retired RX
 * fields, but always require the call to own the BTS epoch and generation.
 * A stale release must leave a replacement receiver untouched. */
static inline int gsm_p1_call_owns_epoch(const GsmBtsState *bts,
                                         const GsmBtsRxAssignment *rx,
                                         uint32_t generation, uint32_t config_epoch)
{
    return bts->epoch == config_epoch &&
           bts->assignment_generation == generation &&
           (!rx->valid || (rx->generation == generation &&
                           rx->config_epoch == config_epoch));
}

static inline int gsm_p1_assignment_valid(const CobbaRfP1Event *e)
{
    return e && e->assignment_valid && e->config_valid &&
           e->assignment_generation && e->config_epoch && e->arfcn_valid &&
           e->bsic_valid && e->channel_type_valid && e->tn_valid &&
           e->subslot_valid && e->tsc_valid && e->arfcn && e->arfcn <= 1023u &&
           e->bsic < 64u && e->channel_type < 16u && e->tn < 8u &&
           e->subslot < 8u && e->tsc < 8u;
}

/* Both SMS scenarios use SDCCH/8 subchannel zero. Calls may change to TCH. */
static inline int gsm_p1_sms_assignment_valid(const CobbaRfP1Event *e)
{
    return gsm_p1_assignment_valid(e) && e->channel_type == 8u && e->subslot == 0u;
}

static inline int gsm_p1_assignment_matches(const CobbaRfP1Event *e, GsmP1AssignmentId id)
{
    return e && e->assignment_generation == id.generation &&
           e->config_epoch == id.config_epoch &&
           e->arfcn == id.arfcn && e->bsic == id.bsic &&
           e->channel_type == id.channel_type && e->tn == id.tn &&
           e->subslot == id.subslot && e->tsc == id.tsc;
}

static inline int gsm_p1_sms_assignment_matches(const CobbaRfP1Event *e,
                                                GsmP1AssignmentId id)
{
    return gsm_p1_sms_assignment_valid(e) && gsm_p1_assignment_matches(e, id);
}

/* Once the event matches the serving assignment, verify that the decoder
 * used the same channel and frame. Its cfg_epoch is the assignment
 * generation. Each adapter still decides which event types to accept. */
static inline int gsm_p1_sms_uplink_matches(const CobbaRfP1Event *e)
{
    const GsmUlBlockMeta *m = &e->ul.meta;
    return e->ul.decode_result == GSM_UL_DECODE_OK && m->source_seq &&
           m->cfg_epoch == e->assignment_generation &&
           m->block_fn < GSM_UA_FN_MODULUS && m->block_fn == e->block_fn &&
           m->arfcn == e->arfcn && m->bsic == e->bsic &&
           m->tn == e->tn && m->subslot == e->subslot && m->tsc == e->tsc;
}

#endif
