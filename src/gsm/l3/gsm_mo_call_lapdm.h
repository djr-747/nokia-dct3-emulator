#ifndef GSM_MO_CALL_LAPDM_H
#define GSM_MO_CALL_LAPDM_H

/* Pure MO link parsing and acknowledgements, shared by both bearers.
 * These helpers validate/acknowledge LAPDm; the call FSM owns CC progress. */
#include "gsm/l3/gsm_mo_call.h"
#include <string.h>

void gsm_mo_lapdm_channel_release(unsigned ns, unsigned nr, unsigned pf,
                                  uint8_t *frame);

static inline void gsm_mo_lapdm_i_frame(uint8_t *frame, unsigned ns, unsigned nr,
                                        const uint8_t *info, unsigned length)
{
    memset(frame, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
    frame[0] = 0x03u; /* network-side SAPI-0 address */
    frame[1] = (uint8_t)(((ns & 7u) << 1) | ((nr & 7u) << 5));
    frame[2] = (uint8_t)((length << 2) | 1u);
    memcpy(frame + 3u, info, length);
}

static inline int gsm_mo_lapdm_traffic_sabm_valid(const uint8_t *frame)
{
    if (!frame || frame[0] != 0x01u || frame[1] != 0x3fu || frame[2] != 0x01u)
        return 0;
    for (unsigned i = 3u; i < GSM_MO_CALL_FRAME_BYTES; ++i) {
        if (frame[i] != GSM_MO_CALL_FILL)
            return 0;
    }
    return 1;
}

static inline GsmMoCallReason gsm_mo_lapdm_parse_i_segment(
    const uint8_t *frame, unsigned *ns, unsigned *nr, unsigned *length,
    unsigned *pf, unsigned *more)
{
    if (!frame || !ns || !nr || !length || !pf || !more)
        return GSM_MO_CALL_REASON_BAD_ARGUMENT;
    if (frame[0] != 0x01u)
        return GSM_MO_CALL_REASON_BAD_ADDRESS;
    if ((frame[1] & 1u) != 0u)
        return GSM_MO_CALL_REASON_BAD_CONTROL;
    /* One-octet LAPDm length with EA set. Non-final segments fill N201. */
    if (!(frame[2] & 1u))
        return GSM_MO_CALL_REASON_BAD_LENGTH;
    *length = frame[2] >> 2;
    *more = (frame[2] >> 1) & 1u;
    if (*length > GSM_MO_CALL_LAPDM_INFO_BYTES ||
        (*more && *length != GSM_MO_CALL_LAPDM_INFO_BYTES))
        return GSM_MO_CALL_REASON_BAD_LENGTH;
    *ns = (frame[1] >> 1) & 7u;
    *nr = (frame[1] >> 5) & 7u;
    *pf = (frame[1] >> 4) & 1u;
    for (unsigned i = 3u + *length; i < GSM_MO_CALL_FRAME_BYTES; ++i) {
        if (frame[i] != GSM_MO_CALL_FILL)
            return GSM_MO_CALL_REASON_BAD_LENGTH;
    }
    return GSM_MO_CALL_REASON_NONE;
}

static inline GsmMoCallReason gsm_mo_lapdm_parse_i(const uint8_t *frame,
    unsigned *ns, unsigned *nr, unsigned *length, unsigned *pf)
{
    unsigned more;
    GsmMoCallReason why = gsm_mo_lapdm_parse_i_segment(frame, ns, nr, length, pf, &more);
    return why == GSM_MO_CALL_REASON_NONE && more ? GSM_MO_CALL_REASON_BAD_LENGTH : why;
}

static inline GsmMoCallReason gsm_mo_lapdm_parse_rr(const uint8_t *frame, unsigned *nr,
                                unsigned *pf)
{
    if (!frame || !nr || !pf)
        return GSM_MO_CALL_REASON_BAD_ARGUMENT;
    /* Mobile RR travels on the SAPI-0 acknowledged address (0x03). */
    if (frame[0] != 0x03u)
        return GSM_MO_CALL_REASON_BAD_ADDRESS;
    if ((frame[1] & 3u) != 1u || ((frame[1] >> 2) & 3u) != 0u)
        return GSM_MO_CALL_REASON_BAD_CONTROL;
    if (frame[2] != 0x01u)
        return GSM_MO_CALL_REASON_BAD_LENGTH;
    for (unsigned i = 3u; i < GSM_MO_CALL_FRAME_BYTES; ++i) {
        if (frame[i] != GSM_MO_CALL_FILL)
            return GSM_MO_CALL_REASON_BAD_LENGTH;
    }
    *nr = (frame[1] >> 5) & 7u;
    *pf = (frame[1] >> 4) & 1u;
    return GSM_MO_CALL_REASON_NONE;
}

/* Network-side SAPI-0 RR RESPONSE (address 0x01).  Only a response with
 * F=1 advances the handset V(A) out of GSM 04.06 timer-recovery; an
 * I-frame or RR command (address 0x03) can never exit that state. */
static inline void gsm_mo_lapdm_rr_response(uint8_t *frame, unsigned nr, unsigned final)
{
    memset(frame, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
    frame[0] = 0x01u;
    frame[1] = (uint8_t)(0x01u | ((nr & 7u) << 5) |
                         (final ? 0x10u : 0u));
    frame[2] = 0x01u;
}

/* RR messages can arrive while CC awaits CONNECT ACK or RELEASE.  A
 * retransmission acknowledges the old receive frontier; a new message
 * consumes exactly one slot when its physical response is committed. */
static inline GsmMoCallReason gsm_mo_lapdm_ack_rr_i(const GsmMoCall *call,
    unsigned ns, unsigned nr, unsigned pf, GsmMoCallResult *result)
{
    if ((nr != call->tx_ns && nr != ((call->tx_ns - 1u) & 7u)) ||
        (ns != call->rx_ns && ns != ((call->rx_ns - 1u) & 7u)))
        return GSM_MO_CALL_REASON_BAD_SEQUENCE;
    gsm_mo_lapdm_rr_response(result->outbound,
        ns == call->rx_ns ? ((ns + 1u) & 7u) : call->rx_ns, pf);
    result->outbound_valid = 1u;
    result->after = call->state;
    return GSM_MO_CALL_REASON_NONE;
}

/* A bare mobile RR acknowledges the current send sequence during answer
 * hold or clearing. It consumes no receive slot or source sequence. */
static inline GsmMoCallReason gsm_mo_lapdm_supervisory_rr(const GsmMoCall *call,
    const uint8_t *uplink, GsmMoCallResult *result)
{
    unsigned nr, pf;
    GsmMoCallReason why = gsm_mo_lapdm_parse_rr(uplink, &nr, &pf);
    if (why == GSM_MO_CALL_REASON_NONE && nr != call->tx_ns)
        why = GSM_MO_CALL_REASON_BAD_SEQUENCE;
    if (why == GSM_MO_CALL_REASON_NONE) {
        result->supervisory = 1u;
        result->source_sequence = call->source_sequence;
        result->after = call->state;
    }
    return why;
}

#endif
