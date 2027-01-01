#ifndef GSM_MO_CALL_INTERNAL_H
#define GSM_MO_CALL_INTERNAL_H

#include "gsm/l3/gsm_mo_call.h"

#include <string.h>

/* Zero marks an absent delivery. Never allocate it, even at wrap. */
static inline unsigned gsm_mo_call_i_next_sequence(const GsmMoCall *call)
{
    unsigned sequence = call->source_sequence + 1u;
    return sequence ? sequence : 1u;
}

static inline void gsm_mo_call_i_init_result(const GsmMoCall *call,
                                              GsmMoCallResult *result)
{
    memset(result, 0, sizeof *result);
    result->before = call->state;
    result->after = call->state;
    result->source_sequence = gsm_mo_call_i_next_sequence(call);
}

GsmMoCallReason gsm_mo_call_i_prepare_setup(const GsmMoCall *call,
    const uint8_t *uplink, GsmMoCallResult *result);
GsmMoCallReason gsm_mo_call_i_prepare_ss_ack(const GsmMoCall *call,
    const uint8_t *uplink, GsmMoCallResult *result);
int gsm_mo_call_i_ss_valid(const GsmMoCall *call, const GsmMoCallResult *r);

/* After SABM/UA, either bearer starts with N(S) and N(R) at zero.
 * The target path owns the separate radio promotion record. */
GsmMoCallReason gsm_mo_call_i_assignment_complete(const GsmMoCall *call,
    const uint8_t uplink[GSM_MO_CALL_FRAME_BYTES], GsmMoCallResult *result);

/* Both entry points first initialise the result and establish that this
 * uplink belongs to an admitted traffic link waiting for an answer. */
GsmMoCallReason gsm_mo_call_i_held_uplink(const GsmMoCall *call,
    const uint8_t uplink[GSM_MO_CALL_FRAME_BYTES], GsmMoCallResult *result);

#endif
