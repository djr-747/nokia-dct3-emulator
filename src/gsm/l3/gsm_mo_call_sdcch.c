/* SAPI-0 signalling before traffic channel assignment. Both a SETUP
 * and an SS REGISTER can span several LAPDm I frames. */
#include "gsm/l3/gsm_mo_call_internal.h"
#include "gsm/l3/gsm_mo_call_lapdm.h"
#include "gsm/l3/gsm_mo_call_setup.h"

static void build_call_proceeding(unsigned ns, unsigned nr, uint8_t mobile_ti_pd,
                                  const uint8_t csd_bearer[GSM_MO_CALL_CSD_BEARER_BYTES],
                                  uint8_t *frame)
{
    uint8_t info[4u + GSM_MO_CALL_CSD_BEARER_BYTES];
    gsm_mo_call_network_info(info, mobile_ti_pd, 0x02u);
    if (csd_bearer[0]) {
        info[2] = 0x04u;
        info[3] = GSM_MO_CALL_CSD_BEARER_BYTES;
        memcpy(info + 4u, csd_bearer, GSM_MO_CALL_CSD_BEARER_BYTES);
    }
    gsm_mo_lapdm_i_frame(frame, ns, nr, info, csd_bearer[0] ? sizeof info : 2u);
}

int gsm_mo_call_build_call_proceeding(const GsmMoCall *call,
                                      uint8_t frame[GSM_MO_CALL_FRAME_BYTES])
{
    if (!call || !frame || call->state != GSM_MO_CALL_WAIT_PROCEEDING_ACK)
        return 0;
    if (!call->cc_ti_pd_valid)
        return 0;
    build_call_proceeding((call->tx_ns + 7u) & 7u, call->rx_ns,
                          call->cc_mobile_ti_pd, call->csd_bearer, frame);
    return 1;
}

/* One acknowledged frame in flight. 'sent' includes that frame until
 * the mobile acknowledges it. Retries use the original N(S). */
static void ss_segment(GsmMoCallResult *result, unsigned tx, unsigned rx,
                       unsigned offset)
{
    GsmMoSs *ss = &result->ss;
    unsigned n = ss->reply.length - offset;
    if (n > GSM_MO_CALL_LAPDM_INFO_BYTES)
        n = GSM_MO_CALL_LAPDM_INFO_BYTES;
    gsm_mo_lapdm_i_frame(result->outbound, tx, rx, ss->reply.l3 + offset, n);
    ss->sent = offset + n;
    if (ss->sent < ss->reply.length)
        result->outbound[2] |= 2u;
    result->outbound_valid = 1u;
    result->after = GSM_MO_CALL_WAIT_SS_ACK;
}

GsmMoCallReason gsm_mo_call_i_prepare_setup(const GsmMoCall *call,
    const uint8_t *uplink, GsmMoCallResult *result)
{
    uint8_t info[GSM_MO_CALL_SETUP_MAX_BYTES];
    unsigned ns, nr, length, pf, more;
    GsmMoCallReason why = gsm_mo_lapdm_parse_i_segment(
        uplink, &ns, &nr, &length, &pf, &more);
    const uint8_t *segment = uplink + 3u;

    if (why != GSM_MO_CALL_REASON_NONE)
        return why;
    if (nr != call->tx_ns)
        return GSM_MO_CALL_REASON_BAD_SEQUENCE;
    if (ns != call->rx_ns) {
        /* A retransmission after a lost RR acknowledges the same frontier. */
        if (!more || ns != ((call->rx_ns + 7u) & 7u) ||
            call->setup_len < length || call->setup_len > sizeof info ||
            memcmp(call->setup + call->setup_len - length, segment, length))
            return GSM_MO_CALL_REASON_BAD_SEQUENCE;
        gsm_mo_lapdm_rr_response(result->outbound, call->rx_ns, pf);
        result->outbound_valid = 1u;
        return GSM_MO_CALL_REASON_NONE;
    }
    if (!length || call->setup_len + length > sizeof info ||
        (more && call->setup_len + length == sizeof info))
        return GSM_MO_CALL_REASON_BAD_LENGTH;
    if (more) {
        memcpy(result->setup_segment, segment, length);
        result->setup_segment_len = (uint8_t)length;
        gsm_mo_lapdm_rr_response(result->outbound, (ns + 1u) & 7u, pf);
        result->outbound_valid = 1u;
        return GSM_MO_CALL_REASON_NONE;
    }

    memcpy(info, call->setup, call->setup_len);
    memcpy(info + call->setup_len, segment, length);
    const unsigned info_length = call->setup_len + length;
    if (call->ss_enabled) {
        if (!gsm_ss_register(&call->ss.reply.subscriber, info, info_length,
                             &result->ss.reply))
            return GSM_MO_CALL_REASON_BAD_MESSAGE;
        memcpy(result->ss.last, uplink, sizeof result->ss.last);
        ss_segment(result, call->tx_ns, ns + 1u, 0);
        return GSM_MO_CALL_REASON_NONE;
    }
    if (call->emergency) {
        if (!gsm_mo_call_decode_emergency_setup(info, info_length,
                                                &result->cc_mobile_ti_pd))
            return GSM_MO_CALL_REASON_BAD_MESSAGE;
    } else if (!gsm_mo_call_decode_setup(info, info_length,
                                  result->called_number, &result->called_number_len,
                                  &result->cc_mobile_ti_pd, call->expected_called_number,
                                  result->csd_bearer))
        return GSM_MO_CALL_REASON_BAD_MESSAGE;
    build_call_proceeding(call->tx_ns, (ns + 1u) & 7u,
                          result->cc_mobile_ti_pd, result->csd_bearer, result->outbound);
    result->outbound_valid = 1u;
    result->called_number_valid = !call->emergency;
    result->cc_ti_pd_valid = 1u;
    result->after = GSM_MO_CALL_WAIT_PROCEEDING_ACK;
    return GSM_MO_CALL_REASON_NONE;
}

GsmMoCallReason gsm_mo_call_i_prepare_ss_ack(const GsmMoCall *call,
    const uint8_t *uplink, GsmMoCallResult *result)
{
    const GsmMoSs *ss = &call->ss;
    if (!call->ss_enabled || !ss->sent || ss->sent > ss->reply.length ||
        ss->reply.length > sizeof ss->reply.l3)
        return GSM_MO_CALL_REASON_OUT_OF_ORDER;

    unsigned nr, pf;
    GsmMoCallReason why = gsm_mo_lapdm_parse_rr(uplink, &nr, &pf);
    if (why != GSM_MO_CALL_REASON_NONE) {
        /* A lost first response leads to retransmission of the final
         * REGISTER segment, possibly with the poll bit set. */
        if (ss->sent > GSM_MO_CALL_LAPDM_INFO_BYTES ||
            uplink[0] != ss->last[0] || ((uplink[1] ^ ss->last[1]) & ~0x10u) ||
            memcmp(uplink + 2, ss->last + 2, sizeof ss->last - 2))
            return why;
        nr = (call->tx_ns + 7u) & 7u;
        pf = 0;
    }
    if (nr == ((call->tx_ns + 7u) & 7u)) {
        result->ss = *ss;
        unsigned offset = (ss->sent - 1u) / GSM_MO_CALL_LAPDM_INFO_BYTES;
        ss_segment(result, nr, call->rx_ns, offset * GSM_MO_CALL_LAPDM_INFO_BYTES);
    } else if (nr != call->tx_ns) {
        return GSM_MO_CALL_REASON_BAD_SEQUENCE;
    } else if (ss->sent < ss->reply.length) {
        result->ss = *ss;
        ss_segment(result, call->tx_ns, call->rx_ns, ss->sent);
    } else {
        gsm_mo_lapdm_channel_release(call->tx_ns, call->rx_ns, pf, result->outbound);
        result->outbound_valid = 1u;
        result->delivery = GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE;
        result->after = GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY;
    }
    return GSM_MO_CALL_REASON_NONE;
}

/* The delivery token covers exactly one segment. Do not publish
 * subscriber changes here; the switch owns the subscription. */
int gsm_mo_call_i_ss_valid(const GsmMoCall *call, const GsmMoCallResult *r)
{
    if (!call->ss_enabled || r->delivery || r->cc_ti_pd_valid ||
        r->called_number_valid || r->setup_segment_len || r->rebase_traffic)
        return 0;
    GsmMoCallResult expected = {0};
    if (call->state == GSM_MO_CALL_WAIT_SETUP) {
        if (gsm_mo_call_i_prepare_setup(call, r->ss.last, &expected) != GSM_MO_CALL_REASON_NONE)
            return 0;
    } else if (call->state == GSM_MO_CALL_WAIT_SS_ACK) {
        const GsmMoSs *ss = &call->ss;
        if (!ss->sent || ss->sent > ss->reply.length || ss->reply.length > sizeof ss->reply.l3)
            return 0;
        expected.ss = *ss;
        if (r->ss.sent == ss->sent) {
            unsigned offset = (ss->sent - 1u) / GSM_MO_CALL_LAPDM_INFO_BYTES;
            ss_segment(&expected, (call->tx_ns + 7u) & 7u, call->rx_ns,
                       offset * GSM_MO_CALL_LAPDM_INFO_BYTES);
        } else if (ss->sent < ss->reply.length) {
            ss_segment(&expected, call->tx_ns, call->rx_ns, ss->sent);
        }
    } else {
        return 0;
    }
    return expected.after == GSM_MO_CALL_WAIT_SS_ACK &&
           !memcmp(&r->ss, &expected.ss, sizeof r->ss) &&
           !memcmp(r->outbound, expected.outbound, sizeof r->outbound);
}
