#include "gsm/l3/gsm_mo_call.h"
#include "gsm/l3/gsm_mo_call_lapdm.h"
#include "gsm/l3/gsm_mo_call_setup.h"
#include "gsm/l2/gsm_ua.h"

#include <string.h>

static void fill(uint8_t *frame)
{
    memset(frame, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
}

static void i_frame(uint8_t *frame, unsigned ns, unsigned nr,
                    const uint8_t *info, unsigned length)
{
    fill(frame);
    frame[0] = 0x03u; /* network-side SAPI-0 address */
    frame[1] = (uint8_t)(((ns & 7u) << 1) | ((nr & 7u) << 5));
    frame[2] = (uint8_t)((length << 2) | 1u);
    memcpy(frame + 3u, info, length);
}

static int sabm_traffic_valid(const uint8_t *frame)
{
    if (!frame || frame[0] != 0x01u || frame[1] != 0x3fu ||
        frame[2] != 0x01u)
        return 0;
    for (unsigned i = 3u; i < GSM_MO_CALL_FRAME_BYTES; ++i) {
        if (frame[i] != GSM_MO_CALL_FILL)
            return 0;
    }
    return 1;
}

static int cm_complete_valid(const uint8_t *info, unsigned length)
{
    return length == 2u && info[0] == 0x06u && info[1] == 0x32u;
}

static int assignment_complete_valid(const uint8_t *info, unsigned length)
{
    return length == 3u && info[0] == 0x06u && info[1] == 0x29u &&
           info[2] == 0x00u;
}

static int connect_ack_valid(const GsmMoCall *call, const uint8_t *info,
                             unsigned length)
{
    return call && call->cc_ti_pd_valid && length == 2u &&
           info[0] == call->cc_mobile_ti_pd && info[1] == 0x0fu;
}

static int disconnect_valid(const GsmMoCall *call, const uint8_t *info,
                            unsigned length)
{
    /* As with RELEASE (see release_valid): the mobile-send direction
     * bit (0x40) may or may not be set in the CC message type.  The
     * stock 3310 emits the canonical base form 0x25; the 0x65 form is
     * the same DISCONNECT message. */
    return call && call->cc_ti_pd_valid && info && length == 5u &&
           info[0] == call->cc_mobile_ti_pd &&
           (info[1] & 0xbfu) == 0x25u &&
           info[2] == 0x02u && info[3] == 0xe0u && info[4] == 0x90u;
}

static int release_complete_valid(const GsmMoCall *call, const uint8_t *info,
                                  unsigned length)
{
    /* NSE-1 emits 0x46 for the first response and 0x56 (P=1) on T200
     * retry.  The transaction direction and normal-clearing cause remain
     * exact; only LAPDm P/F differs.  As with RELEASE, the CC direction
     * bit (0x40) may or may not be set in the message type: the stock
     * 3310 emits 0x6A, the canonical base form is 0x2A — both are the
     * same RELEASE COMPLETE message. */
    return call && call->cc_ti_pd_valid && info && length == 2u &&
           info[0] == call->cc_mobile_ti_pd &&
           (info[1] & 0xbfu) == 0x2au;
}

static int release_valid(const GsmMoCall *call, const uint8_t *info,
                         unsigned length)
{
    /* GSM 04.08 carries the mobile-send direction in octet bit 7 (0x40) of
     * the CC message type.  The stock handset emits 0x6D here; the canonical
     * base form is 0x2D.  Both are the same RELEASE message, while all other
     * base types remain invalid. */
    return call && call->cc_ti_pd_valid && info && length == 2u &&
           info[0] == call->cc_mobile_ti_pd && (info[1] & 0xbfu) == 0x2du;
}

static void build_release(const GsmMoCall *call, unsigned ns, unsigned nr,
                          unsigned pf,
                          uint8_t *frame)
{
    uint8_t info[] = {0x00u, 0x2du};
    info[0] = (uint8_t)(call->cc_mobile_ti_pd ^ 0x80u);
    i_frame(frame, ns, nr, info, sizeof info);
    if (pf)
        frame[1] |= 0x10u;
}

static void build_channel_release(unsigned ns, unsigned nr, unsigned pf,
                                  uint8_t *frame)
{
    /* RR Channel Release is a UI frame, not an I-frame: the NSE-1 firmware
     * drops the I-frame encoding on the teardown FACCH (194M post-MO-voice
     * wedge: no L3 response, RLF supervision, LOST_SERVICE). Byte-identical
     * to gsm_ua_build_rr_release, which the phone accepts on air. */
    (void)ns; (void)nr; (void)pf;
    fill(frame);
    frame[0] = 0x03u; /* network-side SAPI-0 address */
    frame[1] = 0x02u; /* U-frame command, P/F=0 */
    frame[2] = 0x0du; /* three information octets + EA */
    frame[3] = 0x06u; /* RR protocol discriminator */
    frame[4] = 0x0du; /* Channel Release */
    frame[5] = 0x00u; /* normal release cause */
}

static void build_ciphering(unsigned ns, unsigned nr, uint8_t algorithm,
                            uint8_t *frame)
{
    uint8_t info[] = {0x06u, 0x35u, 0x00u};
    info[2] = algorithm;
    i_frame(frame, ns, nr, info, sizeof info);
}

void gsm_mo_call_network_info(uint8_t out[2], uint8_t mobile_ti_pd,
                              uint8_t type) {
    if (!out)
        return;
    out[0] = (uint8_t)(mobile_ti_pd ^ 0x80u);
    out[1] = type;
}

static void build_cc(unsigned ns, unsigned nr, uint8_t network_ti_pd,
                     uint8_t type,
                     uint8_t *frame)
{
    const uint8_t info[] = {network_ti_pd, type};
    i_frame(frame, ns, nr, info, sizeof info);
}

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
    i_frame(frame, ns, nr, info, csd_bearer[0] ? sizeof info : 2u);
}

static void build_network_disconnect(unsigned ns, unsigned nr,
                                     uint8_t network_ti_pd, uint8_t *frame)
{
    /* Network-originated DISCONNECT uses the base message type (0x25).
     * 0x65 sets the MS-only N(SD) bit and is not a valid network-originated
     * encoding. */
    const uint8_t info[] = { network_ti_pd, 0x25u, 0x02u, 0xe0u, 0x90u };
    i_frame(frame, ns, nr, info, sizeof info);
}

static void build_assignment(unsigned ns, unsigned nr, const GsmMoCall *call,
                             uint8_t *frame)
{
    uint8_t info[8];

    info[0] = 0x06u;
    info[1] = 0x2eu;
    info[2] = (uint8_t)(0x08u | call->tch_tn); /* TCH/F + ACCHs */
    info[3] = (uint8_t)((call->tch_tsc << 5) |
                        ((call->tch_arfcn >> 8) & 0x03u));
    info[4] = (uint8_t)call->tch_arfcn;
    info[5] = 0x00u; /* power command */
    info[6] = 0x63u; /* channel mode IEI */
    info[7] = call->csd_bearer[0] ? 0x03u : 0x01u; /* 12 kbit/s data or full-rate speech */
    i_frame(frame, ns, nr, info, sizeof info);
}

static unsigned next_sequence(const GsmMoCall *call)
{
    unsigned sequence = call->source_sequence + 1u;
    return sequence ? sequence : 1u;
}

void gsm_mo_call_init(GsmMoCall *call)
{
    if (!call)
        return;
    memset(call, 0, sizeof *call);
}

int gsm_mo_call_configure_called_number(GsmMoCall *call,
                                        const char *digits)
{
    size_t n, i;
    if (!call || call->state != GSM_MO_CALL_READY || !digits)
        return 0;
    n = strlen(digits);
    if (!n || n > 20u)
        return 0;
    for (i = 0u; i < n; ++i)
        if (digits[i] < '0' || digits[i] > '9')
            return 0;
    memcpy(call->expected_called_number, digits, n + 1u);
    return 1;
}

int gsm_mo_call_configure_tch(GsmMoCall *call, uint16_t arfcn,
                              uint8_t tsc, uint8_t tn)
{
    if (!call || call->state != GSM_MO_CALL_READY || arfcn == 0u ||
        arfcn > 1023u || tsc > 7u || tn > 7u)
        return 0;
    call->tch_arfcn = arfcn;
    call->tch_tsc = tsc;
    call->tch_tn = tn;
    call->tch_valid = 1u;
    return 1;
}

int gsm_mo_call_configure_ciphering(GsmMoCall *call,
                                     GsmMoCallCipherAlgorithm algorithm)
{
    if (!call || call->state != GSM_MO_CALL_READY ||
        algorithm > GSM_MO_CALL_CIPHER_A5_1)
        return 0;
    call->cipher_algorithm = (uint8_t)algorithm;
    return 1;
}

int gsm_mo_call_build_ua(
    const uint8_t sabm[GSM_MO_CALL_FRAME_BYTES],
    uint8_t frame[GSM_MO_CALL_FRAME_BYTES])
{
    return sabm && frame && gsm_ua_build_from_sabm(sabm, frame);
}

int gsm_mo_call_build_ciphering_command(const GsmMoCall *call,
                                        uint8_t frame[GSM_MO_CALL_FRAME_BYTES])
{
    if (!call || !frame || call->state != GSM_MO_CALL_WAIT_CIPHER_COMMAND)
        return 0;
    build_ciphering(call->tx_ns, call->rx_ns, call->cipher_algorithm, frame);
    return 1;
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

int gsm_mo_call_build_alerting(const GsmMoCall *call,
                               uint8_t frame[GSM_MO_CALL_FRAME_BYTES])
{
    if (!call || !frame || call->state != GSM_MO_CALL_WAIT_ALERTING_DWELL)
        return 0;
    if (!call->cc_ti_pd_valid)
        return 0;
    build_cc((call->tx_ns + 7u) & 7u, call->rx_ns,
             (uint8_t)(call->cc_mobile_ti_pd ^ 0x80u), 0x01u, frame);
    return 1;
}

int gsm_mo_call_build_assignment(const GsmMoCall *call,
                                 uint8_t frame[GSM_MO_CALL_FRAME_BYTES])
{
    if (!call || !frame || call->state != GSM_MO_CALL_WAIT_ALERTING_DWELL ||
        !call->tch_valid)
        return 0;
    build_assignment(call->tx_ns, call->rx_ns, call, frame);
    return 1;
}

int gsm_mo_call_build_connect(const GsmMoCall *call,
                              uint8_t frame[GSM_MO_CALL_FRAME_BYTES])
{
    if (!call || !frame || call->state != GSM_MO_CALL_WAIT_CONNECT_ACK)
        return 0;
    /* CONNECT was the preceding network I-frame; tx_ns already points at
     * the next slot after prepare/commit. */
    if (!call->cc_ti_pd_valid)
        return 0;
    build_cc((call->tx_ns + 7u) & 7u, call->rx_ns,
             (uint8_t)(call->cc_mobile_ti_pd ^ 0x80u), 0x07u, frame);
    return 1;
}

/* Emit the withheld network ALERTING after remote-progress admission.
 * Pure uplink-free companion to the PROCEEDING-acknowledgement path:
 * requires the held WAIT_PROCEEDING_ACK state.  The hold stays set: it
 * still guards the later CONNECT.  The adapter queues and commits the
 * result exactly like a prepared uplink outcome. */
int gsm_mo_call_prepare_held_alerting(GsmMoCall *call,
                                      GsmMoCallResult *result)
{
    if (!call || !result)
        return 0;
    memset(result, 0, sizeof *result);
    if (call->state != GSM_MO_CALL_WAIT_PROCEEDING_ACK ||
        !call->answer_hold || !call->cc_ti_pd_valid) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    /* Same ALERTING the automatic path would have sent on the PROCEEDING
     * acknowledgement. */
    build_cc(call->tx_ns, call->rx_ns,
             (uint8_t)(call->cc_mobile_ti_pd ^ 0x80u), 0x01u,
             result->outbound);
    result->outbound_valid = 1u;
    result->source_sequence = next_sequence(call);
    result->before = call->state;
    result->after = GSM_MO_CALL_WAIT_ALERTING_DWELL;
    result->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_prepare_held_connect(GsmMoCall *call,
                                     GsmMoCallResult *result)
{
    if (!call || !result)
        return 0;
    memset(result, 0, sizeof *result);
    if (call->state != GSM_MO_CALL_WAIT_ASSIGNMENT ||
        !call->traffic_link_admitted || call->answer_hold ||
        (call->target_stage != GSM_MO_CALL_TARGET_STAGE_NONE &&
         call->target_stage != GSM_MO_CALL_TARGET_STAGE_COMPLETE) ||
        !call->cc_ti_pd_valid) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    /* Same CONNECT the assignment-complete path would have sent: N(S)
     * follows the (rebased, untouched) transmit counter and N(R)=1
     * acknowledges the consumed assignment (N(S)=0), however many
     * intervening RR acknowledgements the held link has aired. */
    build_cc(call->tx_ns, 1u,
             (uint8_t)(call->cc_mobile_ti_pd ^ 0x80u), 0x07u,
             result->outbound);
    result->outbound_valid = 1u;
    result->source_sequence = next_sequence(call);
    result->before = call->state;
    result->after = GSM_MO_CALL_WAIT_CONNECT_ACK;
    result->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_build_network_disconnect(const GsmMoCall *call,
                                         uint8_t frame[GSM_MO_CALL_FRAME_BYTES])
{
    if (!call || !frame || call->state != GSM_MO_CALL_ACTIVE ||
        !call->cc_ti_pd_valid)
        return 0;
    build_network_disconnect(call->tx_ns, call->rx_ns,
                             (uint8_t)(call->cc_mobile_ti_pd ^ 0x80u), frame);
    return 1;
}

int gsm_mo_call_build_network_channel_release(
    const GsmMoCall *call, uint8_t frame[GSM_MO_CALL_FRAME_BYTES])
{
    if (!call || !frame ||
        call->state != GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE ||
        !call->cc_ti_pd_valid)
        return 0;
    build_channel_release(call->tx_ns, call->rx_ns, 0u, frame);
    return 1;
}

int gsm_mo_call_prepare_ciphering(const GsmMoCall *call,
                                  GsmMoCallResult *result)
{
    if (!call || !result)
        return 0;
    memset(result, 0, sizeof *result);
    result->before = call->state;
    result->after = call->state;
    result->source_sequence = next_sequence(call);
    if (call->state != GSM_MO_CALL_WAIT_CIPHER_COMMAND) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    build_ciphering(call->tx_ns, call->rx_ns, call->cipher_algorithm,
                    result->outbound);
    result->outbound_valid = 1u;
    result->after = GSM_MO_CALL_WAIT_CIPHER_COMPLETE;
    result->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_prepare_assignment(const GsmMoCall *call,
                                   GsmMoCallResult *result)
{
    if (!call || !result)
        return 0;
    memset(result, 0, sizeof *result);
    result->before = call->state;
    result->after = call->state;
    result->source_sequence = next_sequence(call);
    if (call->state != GSM_MO_CALL_WAIT_ALERTING_DWELL || !call->tch_valid) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    build_assignment(call->tx_ns, call->rx_ns, call, result->outbound);
    result->outbound_valid = 1u;
    result->after = GSM_MO_CALL_WAIT_ASSIGNMENT;
    result->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_prepare_network_disconnect(const GsmMoCall *call,
                                           GsmMoCallResult *result)
{
    if (!call || !result)
        return 0;
    memset(result, 0, sizeof *result);
    result->before = call->state;
    result->after = call->state;
    result->source_sequence = next_sequence(call);
    if (call->state != GSM_MO_CALL_ACTIVE || !call->cc_ti_pd_valid) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    build_network_disconnect(call->tx_ns, call->rx_ns,
                             (uint8_t)(call->cc_mobile_ti_pd ^ 0x80u),
                             result->outbound);
    result->outbound_valid = 1u;
    result->delivery = GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT;
    result->after = GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY;
    result->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

/* Pre-answer network clearing: originate the same normal CC DISCONNECT
 * cause 16 once SETUP fixed the transaction identity (ti_pd valid) but
 * before the call goes ACTIVE — proceeding acknowledgement, alerting
 * dwell, assignment, or CONNECT acknowledgement wait.  Non-mutating
 * like the ACTIVE prepare;
 * commit only after the adapter admits the queued block. */
int gsm_mo_call_prepare_network_disconnect_early(const GsmMoCall *call,
                                                 GsmMoCallResult *result)
{
    if (!call || !result)
        return 0;
    memset(result, 0, sizeof *result);
    result->before = call->state;
    result->after = call->state;
    result->source_sequence = next_sequence(call);
    if ((call->state != GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
         call->state != GSM_MO_CALL_WAIT_ALERTING_DWELL &&
         call->state != GSM_MO_CALL_WAIT_ASSIGNMENT &&
         call->state != GSM_MO_CALL_WAIT_CONNECT_ACK) ||
        !call->cc_ti_pd_valid) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    build_network_disconnect(call->tx_ns, call->rx_ns,
                             (uint8_t)(call->cc_mobile_ti_pd ^ 0x80u),
                             result->outbound);
    result->outbound_valid = 1u;
    result->delivery = GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT;
    result->after = GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY;
    result->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_prepare_network_channel_release(const GsmMoCall *call,
                                                GsmMoCallResult *result)
{
    if (!call || !result)
        return 0;
    memset(result, 0, sizeof *result);
    result->before = call->state;
    result->after = call->state;
    result->source_sequence = next_sequence(call);
    if (call->state != GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE ||
        !call->cc_ti_pd_valid) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    build_channel_release(call->tx_ns, call->rx_ns, 0u, result->outbound);
    result->outbound_valid = 1u;
    result->delivery = GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE;
    result->after = GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY;
    result->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

/* Proactive UA after the Channel Release duplicate delivers: the handset
 * took a copy and released its link locally (no DISC), or its DISC is
 * still in flight.  Same bytes as the DISC-answered UA; only the trigger
 * differs (delivery completion instead of the uplinked DISC). */
int gsm_mo_call_prepare_proactive_ua(GsmMoCall *call, GsmMoCallResult *result)
{
    if (!call || !result)
        return 0;
    memset(result, 0, sizeof *result);
    result->before = call->state;
    result->after = call->state;
    result->source_sequence = next_sequence(call);
    if (call->state != GSM_MO_CALL_WAIT_DISC) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    gsm_ua_build_disc_ua(result->outbound);
    result->outbound_valid = 1u;
    result->delivery = GSM_MO_CALL_DELIVERY_UA;
    result->after = GSM_MO_CALL_WAIT_UA_DELIVERY;
    result->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_prepare_network_channel_release_from_active(
    const GsmMoCall *call, GsmMoCallResult *result)
{
    if (!call || !result)
        return 0;
    memset(result, 0, sizeof *result);
    result->before = call->state;
    result->after = call->state;
    result->source_sequence = next_sequence(call);
    if (call->state != GSM_MO_CALL_ACTIVE || !call->cc_ti_pd_valid) {
        result->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        return 0;
    }
    build_channel_release(call->tx_ns, call->rx_ns, 0u, result->outbound);
    result->outbound_valid = 1u;
    result->delivery = GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE;
    result->after = GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY;
    result->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

static GsmMoCallReason prepare_setup(const GsmMoCall *call,
                                     const uint8_t *uplink,
                                     GsmMoCallResult *result)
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
    if (!gsm_mo_call_decode_setup(info, call->setup_len + length,
                                  result->called_number, &result->called_number_len,
                                  &result->cc_mobile_ti_pd, call->expected_called_number,
                                  result->csd_bearer))
        return GSM_MO_CALL_REASON_BAD_MESSAGE;
    build_call_proceeding(call->tx_ns, (ns + 1u) & 7u,
                          result->cc_mobile_ti_pd, result->csd_bearer, result->outbound);
    result->outbound_valid = 1u;
    result->called_number_valid = 1u;
    result->cc_ti_pd_valid = 1u;
    result->after = GSM_MO_CALL_WAIT_PROCEEDING_ACK;
    return GSM_MO_CALL_REASON_NONE;
}

int gsm_mo_call_prepare(const GsmMoCall *call,
                        const uint8_t uplink[GSM_MO_CALL_FRAME_BYTES],
                        GsmMoCallResult *result)
{
    unsigned ns = 0u, nr = 0u, length = 0u, pf = 0u;
    GsmMoCallReason why = GSM_MO_CALL_REASON_NONE;

    if (!call || !uplink || !result)
        return 0;
    memset(result, 0, sizeof *result);
    result->before = call->state;
    result->after = call->state;
    result->source_sequence = next_sequence(call);

    switch (call->state) {
    case GSM_MO_CALL_READY:
        if (!gsm_mo_call_service_request_valid(uplink))
            why = GSM_MO_CALL_REASON_BAD_MESSAGE;
        else {
            gsm_mo_call_build_ua(uplink, result->outbound);
            result->outbound_valid = 1u;
            result->after = GSM_MO_CALL_WAIT_CIPHER_COMMAND;
        }
        break;

    case GSM_MO_CALL_WAIT_CIPHER_COMPLETE:
        why = gsm_mo_lapdm_parse_i(uplink, &ns, &nr, &length, &pf);
        if (why == GSM_MO_CALL_REASON_NONE &&
            (ns != 0u || nr != 1u || !cm_complete_valid(uplink + 3u, length)))
            why = GSM_MO_CALL_REASON_BAD_MESSAGE;
        if (why == GSM_MO_CALL_REASON_NONE) {
            gsm_mo_lapdm_rr_response(result->outbound, 1u, pf);
            result->outbound_valid = 1u;
            result->after = GSM_MO_CALL_WAIT_SETUP;
        }
        break;

    case GSM_MO_CALL_WAIT_SETUP:
        why = prepare_setup(call, uplink, result);
        break;

    case GSM_MO_CALL_WAIT_PROCEEDING_ACK: {
        /* The handset may end the call before any ringing (fresh
         * DISCONNECT while CALL PROCEEDING is still in flight): run
         * the normal DISCONNECT/RELEASE exchange. */
        {
            unsigned dns, dnr, dlength, dpf;
            if (gsm_mo_lapdm_parse_i(uplink, &dns, &dnr, &dlength, &dpf) ==
                    GSM_MO_CALL_REASON_NONE &&
                dns == call->rx_ns && dnr == call->tx_ns &&
                disconnect_valid(call, uplink + 3u, dlength)) {
                build_release(call, call->tx_ns,
                              (call->rx_ns + 1u) & 7u, dpf,
                              result->outbound);
                result->outbound_valid = 1u;
                result->delivery = GSM_MO_CALL_DELIVERY_RELEASE;
                result->after = GSM_MO_CALL_WAIT_RELEASE_DELIVERY;
                break;
            }
        }
        why = gsm_mo_lapdm_parse_rr(uplink, &nr, &pf);
        if (why == GSM_MO_CALL_REASON_NONE && nr != 2u)
            why = GSM_MO_CALL_REASON_BAD_SEQUENCE;
        if (why == GSM_MO_CALL_REASON_NONE) {
            if (call->answer_hold) {
                /* MANUAL policy: the PROCEEDING acknowledgement is
                 * consumed, but the network ALERTING (caller-side
                 * ringing) waits for explicit remote-progress admission
                 * (gsm_mo_call_emit_held_alerting).  The handset may
                 * repost the RR; each repost absorbs the same way. */
                result->outbound_valid = 0u;
                result->after = GSM_MO_CALL_WAIT_PROCEEDING_ACK;
                break;
            }
            build_cc(call->tx_ns, call->rx_ns,
                     (uint8_t)(call->cc_mobile_ti_pd ^ 0x80u),
                     0x01u, result->outbound);
            result->outbound_valid = 1u;
            result->after = GSM_MO_CALL_WAIT_ALERTING_DWELL;
        }
        break;
    }

    case GSM_MO_CALL_WAIT_ALERTING_DWELL: {
        /* The handset may end the call while it is still ringing
         * (alerting dwell): a fresh DISCONNECT runs the normal
         * DISCONNECT/RELEASE exchange, exactly as in ACTIVE.  Any
         * other frame remains out of order in this state. */
        why = gsm_mo_lapdm_parse_i(uplink, &ns, &nr, &length, &pf);
        if (why == GSM_MO_CALL_REASON_NONE &&
            ns == call->rx_ns && nr == call->tx_ns &&
            disconnect_valid(call, uplink + 3u, length)) {
            build_release(call, call->tx_ns, (call->rx_ns + 1u) & 7u, pf,
                          result->outbound);
            result->outbound_valid = 1u;
            result->delivery = GSM_MO_CALL_DELIVERY_RELEASE;
            result->after = GSM_MO_CALL_WAIT_RELEASE_DELIVERY;
            why = GSM_MO_CALL_REASON_NONE;
        } else {
            why = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        }
        break;
    }

    case GSM_MO_CALL_WAIT_ASSIGNMENT:
        if (call->target_stage != GSM_MO_CALL_TARGET_STAGE_NONE) { why = GSM_MO_CALL_REASON_OUT_OF_ORDER; break; }
        if (!call->traffic_link_admitted) {
            if (sabm_traffic_valid(uplink)) {
                gsm_mo_call_build_ua(uplink, result->outbound);
                result->outbound_valid = 1u;
                result->rebase_traffic = 1u;
                result->after = GSM_MO_CALL_WAIT_ASSIGNMENT;
            } else {
                /* Same-timeslot assignment (live NSE-1, as in the MT leg):
                 * the handset skips the TCH SABM/UA and completes on the
                 * SDCCH FACCH with N(S)=0/N(R)=0.  Accept it as the
                 * traffic link, mirroring the retuned-channel path below. */
                why = gsm_mo_lapdm_parse_i(uplink, &ns, &nr, &length, &pf);
                if (why == GSM_MO_CALL_REASON_NONE &&
                    ns == call->rx_ns && nr == call->tx_ns &&
                    disconnect_valid(call, uplink + 3u, length)) {
                    /* The handset ends the call before the assignment
                     * completes: run the normal DISCONNECT/RELEASE
                     * exchange on the setup bearer. */
                    build_release(call, call->tx_ns,
                                  (call->rx_ns + 1u) & 7u, pf,
                                  result->outbound);
                    result->outbound_valid = 1u;
                    result->delivery = GSM_MO_CALL_DELIVERY_RELEASE;
                    result->after = GSM_MO_CALL_WAIT_RELEASE_DELIVERY;
                } else if (why == GSM_MO_CALL_REASON_NONE && ns == 0u &&
                    nr == 0u &&
                    assignment_complete_valid(uplink + 3u, length)) {
                    /* The commit applies the rebase (admits the traffic
                     * link, zeroes both sequence spaces).  Under answer
                     * hold the bearer is real but the remote has not
                     * answered, so the network CONNECT waits for the
                     * service release (gsm_mo_call_emit_held_connect).
                     * The assignment still needs its LAPDm acknowledgement
                     * (GSM 04.06 section 5.5.2): the RR frame below acks
                     * the COMPLETE independently so a long ringing period
                     * does not drive the handset into T200 recovery. */
                    result->rebase_traffic = 1u;
                    if (call->answer_hold) {
                        gsm_mo_lapdm_rr_response(result->outbound, 1u, pf);
                        result->outbound_valid = 1u;
                        result->after = GSM_MO_CALL_WAIT_ASSIGNMENT;
                    } else {
                        build_cc(0u, 1u,
                                 (uint8_t)(call->cc_mobile_ti_pd ^ 0x80u),
                                 0x07u, result->outbound);
                        result->outbound_valid = 1u;
                        result->after = GSM_MO_CALL_WAIT_CONNECT_ACK;
                    }
                } else if (why == GSM_MO_CALL_REASON_NONE) {
                    why = GSM_MO_CALL_REASON_BAD_MESSAGE;
                }
            }
            break;
        }
        if (!call->answer_hold) {
            why = gsm_mo_lapdm_parse_i(uplink, &ns, &nr, &length, &pf);
            if (why == GSM_MO_CALL_REASON_NONE && (ns != 0u || nr != 0u))
                why = GSM_MO_CALL_REASON_BAD_SEQUENCE;
            if (why == GSM_MO_CALL_REASON_NONE &&
                !assignment_complete_valid(uplink + 3u, length))
                why = GSM_MO_CALL_REASON_BAD_MESSAGE;
            if (why == GSM_MO_CALL_REASON_NONE) {
                build_cc(0u, 1u,
                         (uint8_t)(call->cc_mobile_ti_pd ^ 0x80u),
                         0x07u, result->outbound);
                result->outbound_valid = 1u;
                result->after = GSM_MO_CALL_WAIT_CONNECT_ACK;
            }
            break;
        }
        /* Answer hold with an admitted bearer: assignment completion and
         * waiting for the remote answer are distinct conditions (TS 24.008
         * section 5.2.1.9 keeps the RR assignment separate from CC state).
         * The bearer stands while the network CONNECT waits for the
         * service release, and the held link stays live: supervisory
         * RR acks are absorbed, retransmitted ASSIGNMENT COMPLETEs are
         * absorbed, and handset pre-answer clearing runs the normal
         * DISCONNECT/RELEASE exchange.  A valid CC message that has no
         * business arriving before CONNECT (e.g. an early CONNECT ACK)
         * is rejected as out of order, not as a malformed frame. */
        if (uplink[0] == 0x03u) {
            why = gsm_mo_lapdm_parse_rr(uplink, &nr, &pf);
            if (why == GSM_MO_CALL_REASON_NONE && nr != call->tx_ns)
                why = GSM_MO_CALL_REASON_BAD_SEQUENCE;
            if (why == GSM_MO_CALL_REASON_NONE) {
                result->supervisory = 1u;
                result->source_sequence = call->source_sequence;
                result->after = GSM_MO_CALL_WAIT_ASSIGNMENT;
            }
            break;
        }
        why = gsm_mo_lapdm_parse_i(uplink, &ns, &nr, &length, &pf);
        if (why == GSM_MO_CALL_REASON_NONE && ns == 0u && nr == 0u &&
            assignment_complete_valid(uplink + 3u, length)) {
            /* Retransmitted ASSIGNMENT COMPLETE: the handset repeats it
             * because no CONNECT has aired yet.  Answer each repost with
             * the LAPDm RR acknowledgement (GSM 04.06 section 5.5.2); the
             * bearer and the hold are unchanged. */
            gsm_mo_lapdm_rr_response(result->outbound, 1u, pf);
            result->outbound_valid = 1u;
            result->after = GSM_MO_CALL_WAIT_ASSIGNMENT;
        } else if (why == GSM_MO_CALL_REASON_NONE &&
                   ns == call->rx_ns && nr == call->tx_ns &&
                   disconnect_valid(call, uplink + 3u, length)) {
            /* Assignment was already acknowledged.  DISCONNECT consumes
             * the current receive slot, as on the ACTIVE exchange. */
            build_release(call, call->tx_ns, (unsigned)(ns + 1u) & 7u, pf,
                          result->outbound);
            result->outbound_valid = 1u;
            result->delivery = GSM_MO_CALL_DELIVERY_RELEASE;
            result->after = GSM_MO_CALL_WAIT_RELEASE_DELIVERY;
        } else if (why == GSM_MO_CALL_REASON_NONE &&
                   connect_ack_valid(call, uplink + 3u, length)) {
            why = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        } else if (why == GSM_MO_CALL_REASON_NONE) {
            why = GSM_MO_CALL_REASON_BAD_MESSAGE;
        }
        break;

    case GSM_MO_CALL_WAIT_CONNECT_ACK:
        if (uplink[0] == 0x03u) {
            why = gsm_mo_lapdm_parse_rr(uplink, &nr, &pf);
            if (why == GSM_MO_CALL_REASON_NONE && nr != call->tx_ns &&
                nr != ((call->tx_ns - 1u) & 7u))
                why = GSM_MO_CALL_REASON_BAD_SEQUENCE;
            if (why == GSM_MO_CALL_REASON_NONE) {
                result->supervisory = 1u;
                result->source_sequence = call->source_sequence;
                result->after = call->state;
            }
            break;
        }
        why = gsm_mo_lapdm_parse_i(uplink, &ns, &nr, &length, &pf);
        if (why == GSM_MO_CALL_REASON_NONE && length >= 2u &&
            uplink[3] == 0x06u) {
            /* LAPDm is independent of CC progress. A missed assignment RR
             * can leave COMPLETE in timer recovery after CONNECT is sent.
             * Re-ack its old N(S), or consume a new RR message once; only
             * the subsequent genuine CONNECT ACK can complete CC. */
            why = gsm_mo_lapdm_ack_rr_i(call, ns, nr, pf, result);
            break;
        }
        if (why == GSM_MO_CALL_REASON_NONE &&
            (ns != call->rx_ns || nr != call->tx_ns))
            why = GSM_MO_CALL_REASON_BAD_SEQUENCE;
        if (why == GSM_MO_CALL_REASON_NONE &&
            disconnect_valid(call, uplink + 3u, length)) {
            /* Cancellation is valid before CONNECT ACK too. */
            build_release(call, call->tx_ns, (ns + 1u) & 7u, pf,
                          result->outbound);
            result->outbound_valid = 1u;
            result->delivery = GSM_MO_CALL_DELIVERY_RELEASE;
            result->after = GSM_MO_CALL_WAIT_RELEASE_DELIVERY;
            break;
        }
        if (why == GSM_MO_CALL_REASON_NONE &&
            !connect_ack_valid(call, uplink + 3u, length))
            why = GSM_MO_CALL_REASON_BAD_MESSAGE;
        if (why == GSM_MO_CALL_REASON_NONE) {
            /* Keep CONNECT ACK pending until its RR/F response is delivered. */
            gsm_mo_lapdm_rr_response(result->outbound, (call->rx_ns + 1u) & 7u, pf);
            result->outbound_valid = 1u;
            result->after = GSM_MO_CALL_ACTIVE;
        }
        break;

    case GSM_MO_CALL_ACTIVE:
        /* Handset-initiated normal clearing.  DISCONNECT is consumed on the
         * established traffic link; RELEASE remains pending until its exact
         * physical network delivery is reported by the adapter. */
        why = gsm_mo_lapdm_parse_i(uplink, &ns, &nr, &length, &pf);
        if (why == GSM_MO_CALL_REASON_NONE &&
            (ns != call->rx_ns || nr != call->tx_ns ||
             !disconnect_valid(call, uplink + 3u, length)))
            why = GSM_MO_CALL_REASON_DUPLICATE;
        if (why == GSM_MO_CALL_REASON_NONE) {
            build_release(call, call->tx_ns, (call->rx_ns + 1u) & 7u, pf,
                          result->outbound);
            result->outbound_valid = 1u;
            result->delivery = GSM_MO_CALL_DELIVERY_RELEASE;
            result->after = GSM_MO_CALL_WAIT_RELEASE_DELIVERY;
        } else if (why == GSM_MO_CALL_REASON_DUPLICATE &&
                   (ns == call->rx_ns ||
                    ns == ((call->rx_ns - 1u) & 7u))) {
            /* Steady-state RR ack (live 3310 voice DTMF `03 75 2C 31`).
             * L3 needs no CC action, but LAPDm still owes the RR or the
             * handset V(A) wedges behind the unacked I-frame and a queued
             * DISCONNECT never transmits.  RR RESPONSE (addr 0x01, F
             * mirrors P) is the timer-recovery form; N(R) consumes a new
             * N(S), re-acks a duplicate.  Counters move only on commit. */
            gsm_mo_lapdm_rr_response(result->outbound,
                              ns == call->rx_ns ? ((ns + 1u) & 7u)
                                                 : call->rx_ns,
                              pf);
            result->outbound_valid = 1u;
            result->delivery = GSM_MO_CALL_DELIVERY_RR_ACK;
            result->after = GSM_MO_CALL_ACTIVE;
            why = GSM_MO_CALL_REASON_NONE;
        }
        break;

    case GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY:
        why = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        break;

    case GSM_MO_CALL_WAIT_NETWORK_RELEASE:
        /* The handset may acknowledge the network DISCONNECT with a
         * supervisory RR (the live NSE-1 form is `03 41 01`).  This is a
         * transport-only observation: it does not answer/consume a CC
         * transaction or advance either LAPDm sequence space. */
        if (uplink[0] == 0x03u) {
            why = gsm_mo_lapdm_parse_rr(uplink, &nr, &pf);
            if (why == GSM_MO_CALL_REASON_NONE && nr != call->tx_ns)
                why = GSM_MO_CALL_REASON_BAD_SEQUENCE;
            if (why == GSM_MO_CALL_REASON_NONE) {
                result->supervisory = 1u;
                result->source_sequence = call->source_sequence;
                result->after = GSM_MO_CALL_WAIT_NETWORK_RELEASE;
            }
        } else {
            /* Network-initiated clearing consumes a handset RELEASE (N(S)=rx,
             * N(R)=tx).  Only after that exact frame is admitted do we queue
             * the network RELEASE COMPLETE at the next network sequence slot. */
            why = gsm_mo_lapdm_parse_i(uplink, &ns, &nr, &length, &pf);
            if (why == GSM_MO_CALL_REASON_NONE && length >= 2u &&
                uplink[3] == 0x06u) {
                why = gsm_mo_lapdm_ack_rr_i(call, ns, nr, pf, result);
                break;
            }
            if (why == GSM_MO_CALL_REASON_NONE &&
                (ns != call->rx_ns || nr != call->tx_ns ||
                 !release_valid(call, uplink + 3u, length)))
                why = GSM_MO_CALL_REASON_BAD_MESSAGE;
            if (why == GSM_MO_CALL_REASON_NONE) {
                /* RELEASE COMPLETE acknowledges the handset RELEASE: N(R)
                 * advances one slot even though rx_ns is advanced transactionally
                 * only by commit below. */
                build_cc(call->tx_ns, (call->rx_ns + 1u) & 7u,
                         (uint8_t)(call->cc_mobile_ti_pd ^ 0x80u),
                         0x2au, result->outbound);
                result->outbound_valid = 1u;
                result->delivery = GSM_MO_CALL_DELIVERY_NETWORK_RELEASE_COMPLETE;
                result->after = GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY;
            }
        }
        break;

    case GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY:
        why = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        break;

    case GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE:
        why = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        break;

    case GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY:
        why = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        break;

    case GSM_MO_CALL_WAIT_RELEASE_DELIVERY:
        if (uplink[0] == 0x03u) {
            why = gsm_mo_lapdm_release_rr(call, uplink, result);
            break;
        }
        /* LAPDm checkpoint recovery: the handset T200-reposts DISCONNECT
         * (duplicate of the consumed N(S), P=1: NSE-1 emits 0x54) while
         * our RELEASE I-frame is still unacknowledged.  A P=1 poll may
         * find the handset in GSM 04.06 timer-recovery, where V(A)
         * advances ONLY on an F=1 RESPONSE: answer it with RR
         * response (addr 0x01, N(R)=rx, F=1), routed behind the same
         * RELEASE delivery token so the teardown DL keeps its
         * clean-span policy.  A P=0 duplicate re-air keeps the
         * I-frame retransmit (N(S)/N(R) unchanged, F mirrors P).
         * LAPDm counters do not advance on a duplicate.  Anything
         * else is rejected until physical delivery. */
        why = gsm_mo_lapdm_parse_i(uplink, &ns, &nr, &length, &pf);
        if (why == GSM_MO_CALL_REASON_NONE &&
            ns == ((call->rx_ns - 1u) & 7u) &&
            nr == call->tx_ns &&
            disconnect_valid(call, uplink + 3u, length)) {
            if (pf)
                gsm_mo_lapdm_rr_response(result->outbound, call->rx_ns, pf);
            else
                build_release(call, (call->tx_ns - 1u) & 7u,
                              call->rx_ns, pf, result->outbound);
            result->outbound_valid = 1u;
            result->delivery = GSM_MO_CALL_DELIVERY_RELEASE;
            result->after = GSM_MO_CALL_WAIT_RELEASE_DELIVERY;
        } else if (why == GSM_MO_CALL_REASON_NONE &&
                   ns == call->rx_ns && nr == call->tx_ns &&
                   (release_complete_valid(call, uplink + 3u, length) ||
                    release_valid(call, uplink + 3u, length))) {
            /* Valid RELEASE COMPLETE advances V(A) even though the DL
             * books still show RELEASE unacknowledged: N(R)==tx acks
             * our RELEASE N(S).  Answer with Channel Release behind a
             * fresh delivery token; the stale RELEASE token dies. */
            build_channel_release(call->tx_ns, (call->rx_ns + 1u) & 7u,
                                  pf, result->outbound);
            result->outbound_valid = 1u;
            result->delivery = GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE;
            result->after = GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY;
        } else if (why == GSM_MO_CALL_REASON_NONE) {
            why = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        }
        break;

    case GSM_MO_CALL_WAIT_RELEASE_COMPLETE:
        if (uplink[0] == 0x03u) {
            why = gsm_mo_lapdm_release_rr(call, uplink, result);
            break;
        }
        /* RELEASE COMPLETE is accepted only after physical RELEASE
         * delivery.  Its retry differs solely in P/F (0x46 -> 0x56).
         * A T200-reposted DISCONNECT (duplicate of the consumed N(S),
         * P=1: NSE-1 emits 0x54) is LAPDm checkpoint recovery: the
         * RELEASE it answers went air but left the handset V(A)
         * stuck, so answer a P=1 poll with RR response (addr 0x01,
         * N(R)=rx, F=1) and step back behind its delivery token; a
         * P=0 duplicate re-air keeps the RELEASE retransmit
         * (N(S)/N(R) unchanged, F mirrors P).  Counters do not
         * advance on a duplicate. */
        why = gsm_mo_lapdm_parse_i(uplink, &ns, &nr, &length, &pf);
        if (why == GSM_MO_CALL_REASON_NONE &&
            ns == ((call->rx_ns - 1u) & 7u) &&
            nr == call->tx_ns &&
            disconnect_valid(call, uplink + 3u, length)) {
            if (pf)
                gsm_mo_lapdm_rr_response(result->outbound, call->rx_ns, pf);
            else
                build_release(call, (call->tx_ns - 1u) & 7u,
                              call->rx_ns, pf, result->outbound);
            result->outbound_valid = 1u;
            result->delivery = GSM_MO_CALL_DELIVERY_RELEASE;
            result->after = GSM_MO_CALL_WAIT_RELEASE_DELIVERY;
            break;
        }
        if (why == GSM_MO_CALL_REASON_NONE &&
            (ns != call->rx_ns ||
             (nr != call->tx_ns && !(nr == ((call->tx_ns - 1u) & 7u) &&
                                    release_valid(call, uplink + 3u, length))) ||
             (!release_complete_valid(call, uplink + 3u, length) &&
              !release_valid(call, uplink + 3u, length))))
            why = GSM_MO_CALL_REASON_BAD_MESSAGE;
        if (why == GSM_MO_CALL_REASON_NONE) {
            build_channel_release(call->tx_ns, (call->rx_ns + 1u) & 7u,
                                  pf, result->outbound);
            result->outbound_valid = 1u;
            result->delivery = GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE;
            result->after = GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY;
        }
        break;

    case GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY:
        /* LAPDm checkpoint recovery: the handset T200-reposts RELEASE
         * COMPLETE (duplicate of the consumed N(S), P=1: NSE-1 emits
         * 0x56) while our Channel Release is still undelivered.
         * Answer the poll by re-airing the same UI frame
         * (byte-identical; UI carries no N(S)/N(R) or P/F echo).
         * LAPDm counters do not advance on a duplicate.  Anything else
         * is rejected until physical delivery. */
        why = gsm_mo_lapdm_parse_i(uplink, &ns, &nr, &length, &pf);
        if (why == GSM_MO_CALL_REASON_NONE &&
            (ns != ((call->rx_ns - 1u) & 7u) ||
             nr != ((call->tx_ns - 1u) & 7u) ||
             (!release_complete_valid(call, uplink + 3u, length) &&
              !release_valid(call, uplink + 3u, length))))
            why = GSM_MO_CALL_REASON_BAD_MESSAGE;
        if (why == GSM_MO_CALL_REASON_NONE) {
            build_channel_release((call->tx_ns - 1u) & 7u, call->rx_ns,
                                  pf, result->outbound);
            result->outbound_valid = 1u;
            result->delivery = GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE;
            result->after = GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY;
        }
        break;

    case GSM_MO_CALL_WAIT_DISC:
        /* The optional handset RR poll is a pure supervisory event.  It
         * neither consumes a source sequence nor changes the teardown
         * state; malformed/stale polls fail closed. */
        if (gsm_ua_disc_valid(uplink)) {
            gsm_ua_build_disc_ua(result->outbound);
            result->outbound_valid = 1u;
            result->delivery = GSM_MO_CALL_DELIVERY_UA;
            result->after = GSM_MO_CALL_WAIT_UA_DELIVERY;
            break;
        }
        why = gsm_mo_lapdm_parse_rr(uplink, &nr, &pf);
        if (why == GSM_MO_CALL_REASON_NONE) {
            if (nr != call->tx_ns)
                why = GSM_MO_CALL_REASON_BAD_SEQUENCE;
            else {
                result->source_sequence = call->source_sequence;
                result->supervisory = 1u;
                result->after = GSM_MO_CALL_WAIT_DISC;
            }
        }
        if (why != GSM_MO_CALL_REASON_NONE)
            break;
        break;

    case GSM_MO_CALL_WAIT_UA_DELIVERY:
        /* T200 DISC repost while our UA is still unacknowledged: the UA
         * crossed a downlink the handset missed while exiting voice
         * (live 3310), so answer with a fresh UA (same bytes) behind a
         * fresh delivery token.  The repost advances the guard-relevant
         * source sequence, so a live UA exchange always wins over the
         * quiet guard.  Anything else still fails closed until the UA
         * delivery (or the guard) releases the call. */
        if (gsm_ua_disc_valid(uplink)) {
            gsm_ua_build_disc_ua(result->outbound);
            result->outbound_valid = 1u;
            result->delivery = GSM_MO_CALL_DELIVERY_UA;
            result->after = GSM_MO_CALL_WAIT_UA_DELIVERY;
            break;
        }
        why = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        break;

    case GSM_MO_CALL_RELEASED:
        why = GSM_MO_CALL_REASON_DUPLICATE;
        break;

    case GSM_MO_CALL_FAILED:
    default:
        why = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        break;
    }

    result->reason = why;
    return why == GSM_MO_CALL_REASON_NONE;
}

int gsm_mo_call_admit_alerting_dwell(GsmMoCall *call)
{
    if (!call || call->state != GSM_MO_CALL_WAIT_ALERTING_DWELL)
        return 0;
    call->alerting_dwell_admitted = 1u;
    return 1;
}

int gsm_mo_call_admit_traffic_link(GsmMoCall *call,
                                   const uint8_t sabm[GSM_MO_CALL_FRAME_BYTES])
{
    if (!call || call->state != GSM_MO_CALL_WAIT_ASSIGNMENT ||
        call->traffic_link_admitted || call->target_stage != GSM_MO_CALL_TARGET_STAGE_NONE ||
        !sabm_traffic_valid(sabm))
        return 0;
    call->traffic_link_admitted = 1u;
    call->tx_ns = 0u;
    call->rx_ns = 0u;
    call->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_commit(GsmMoCall *call, const GsmMoCallResult *result)
{
    if (!call || !result || result->reason != GSM_MO_CALL_REASON_NONE ||
        result->before != call->state)
        return 0;
    if (result->supervisory) {
        if ((result->before != GSM_MO_CALL_WAIT_DISC &&
             result->before != GSM_MO_CALL_WAIT_NETWORK_RELEASE &&
             result->before != GSM_MO_CALL_WAIT_CONNECT_ACK &&
             result->before != GSM_MO_CALL_WAIT_RELEASE_COMPLETE &&
             result->before != GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
             !(result->before == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               call->answer_hold)) ||
            result->after != result->before || result->outbound_valid ||
            result->delivery != GSM_MO_CALL_DELIVERY_NONE ||
            result->source_sequence != call->source_sequence)
            return 0;
        if (call->state == GSM_MO_CALL_WAIT_RELEASE_COMPLETE ||
            call->state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY)
            call->release_acknowledged = 1u;
        call->reason = GSM_MO_CALL_REASON_NONE;
        return 1;
    }
    if (result->source_sequence == 0u ||
        result->source_sequence != next_sequence(call))
        return 0;
    if (!gsm_mo_call_target_result_valid(call, result)) return 0;
    if (call->state == GSM_MO_CALL_WAIT_ALERTING_DWELL &&
        result->after == GSM_MO_CALL_WAIT_ASSIGNMENT &&
        !call->alerting_dwell_admitted)
        return 0;
    /* Only the held stays may commit without a network frame: the
     * PROCEEDING acknowledgement absorbed while ALERTING waits for
     * remote-progress admission.  (Held ASSIGNMENT COMPLETEs always
     * carry their RR acknowledgement now.) */
    if (result->outbound_valid == 0u && result->after != GSM_MO_CALL_ACTIVE &&
        !(result->after == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
          result->before == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
          call->answer_hold))
        return 0;
    if (result->delivery != GSM_MO_CALL_DELIVERY_NONE) {
        if (!result->outbound_valid ||
            (result->delivery != GSM_MO_CALL_DELIVERY_RELEASE &&
             result->delivery != GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE &&
             result->delivery != GSM_MO_CALL_DELIVERY_UA &&
             result->delivery != GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT &&
             result->delivery != GSM_MO_CALL_DELIVERY_NETWORK_RELEASE_COMPLETE &&
             result->delivery != GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE &&
             result->delivery != GSM_MO_CALL_DELIVERY_RR_ACK) ||
            (result->after == GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
             result->delivery != GSM_MO_CALL_DELIVERY_RELEASE) ||
            (result->after == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
             result->delivery != GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE) ||
            (result->after == GSM_MO_CALL_WAIT_UA_DELIVERY &&
             result->delivery != GSM_MO_CALL_DELIVERY_UA) ||
            (result->after == GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY &&
             result->delivery != GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT) ||
            (result->after == GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY &&
             result->delivery != GSM_MO_CALL_DELIVERY_NETWORK_RELEASE_COMPLETE) ||
            (result->after == GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY &&
             result->delivery != GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE))
            return 0;
    }
    if ((result->after == GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
         result->delivery != GSM_MO_CALL_DELIVERY_RELEASE) ||
        (result->after == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
         result->delivery != GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE) ||
        (result->after == GSM_MO_CALL_WAIT_UA_DELIVERY &&
         result->delivery != GSM_MO_CALL_DELIVERY_UA) ||
        (result->after == GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY &&
         result->delivery != GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT) ||
        (result->after == GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY &&
         result->delivery != GSM_MO_CALL_DELIVERY_NETWORK_RELEASE_COMPLETE) ||
        (result->after == GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY &&
         result->delivery != GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE) ||
        (result->delivery != GSM_MO_CALL_DELIVERY_NONE &&
         result->delivery != GSM_MO_CALL_DELIVERY_RR_ACK &&
         result->after != GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
         result->after != GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
         result->after != GSM_MO_CALL_WAIT_UA_DELIVERY &&
         result->after != GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY &&
         result->after != GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY &&
         result->after != GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY) ||
        (result->delivery == GSM_MO_CALL_DELIVERY_RR_ACK &&
         result->after != GSM_MO_CALL_ACTIVE))
        return 0;
    if (result->after != GSM_MO_CALL_WAIT_CIPHER_COMMAND &&
        result->after != GSM_MO_CALL_WAIT_CIPHER_COMPLETE &&
        result->after != GSM_MO_CALL_WAIT_SETUP &&
        result->after != GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
        result->after != GSM_MO_CALL_WAIT_ALERTING_DWELL &&
        result->after != GSM_MO_CALL_WAIT_ASSIGNMENT &&
        result->after != GSM_MO_CALL_WAIT_CONNECT_ACK &&
        result->after != GSM_MO_CALL_ACTIVE &&
        result->after != GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
        result->after != GSM_MO_CALL_WAIT_RELEASE_COMPLETE &&
        result->after != GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
        result->after != GSM_MO_CALL_WAIT_DISC &&
        result->after != GSM_MO_CALL_WAIT_UA_DELIVERY &&
        result->after != GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY &&
        result->after != GSM_MO_CALL_WAIT_NETWORK_RELEASE &&
        result->after != GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY &&
        result->after != GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
        result->after != GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY &&
        result->after != GSM_MO_CALL_RELEASED)
        return 0;

    if (result->setup_segment_len &&
        (call->state != GSM_MO_CALL_WAIT_SETUP || result->after != GSM_MO_CALL_WAIT_SETUP ||
         result->setup_segment_len != sizeof result->setup_segment ||
         call->setup_len + result->setup_segment_len >= sizeof call->setup))
        return 0;

    call->source_sequence = result->source_sequence;
    if (result->called_number_valid)
        memcpy(call->called_number, result->called_number,
               sizeof call->called_number);
    if (result->cc_ti_pd_valid) {
        call->cc_ti_pd_valid = 1u;
        call->cc_mobile_ti_pd = result->cc_mobile_ti_pd;
    }

    if (result->rebase_traffic) {
        call->traffic_link_admitted = 1u;
        call->tx_ns = 0u;
        call->rx_ns = 0u;
    } else if (call->state == GSM_MO_CALL_WAIT_CIPHER_COMMAND &&
               result->after == GSM_MO_CALL_WAIT_CIPHER_COMPLETE) {
        call->tx_ns = (uint8_t)((call->tx_ns + 1u) & 7u);
    } else if (call->state == GSM_MO_CALL_WAIT_CIPHER_COMPLETE &&
               result->after == GSM_MO_CALL_WAIT_SETUP) {
        call->rx_ns = 1u;
    } else if (result->setup_segment_len) {
        memcpy(call->setup + call->setup_len, result->setup_segment,
               result->setup_segment_len);
        call->setup_len += result->setup_segment_len;
        call->rx_ns = (uint8_t)((call->rx_ns + 1u) & 7u);
    } else if (call->state == GSM_MO_CALL_WAIT_SETUP &&
               result->after == GSM_MO_CALL_WAIT_PROCEEDING_ACK) {
        call->setup_len = 0u;
        memcpy(call->csd_bearer, result->csd_bearer, sizeof call->csd_bearer);
        call->tx_ns = (uint8_t)((call->tx_ns + 1u) & 7u);
        call->rx_ns = (uint8_t)((call->rx_ns + 1u) & 7u);
    } else if (call->state == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
               result->after == GSM_MO_CALL_WAIT_ALERTING_DWELL) {
        call->tx_ns = (uint8_t)((call->tx_ns + 1u) & 7u);
    } else if (call->state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               result->after == GSM_MO_CALL_WAIT_CONNECT_ACK) {
        call->tx_ns = 1u;
        call->rx_ns = 1u;
    } else if (call->state == GSM_MO_CALL_WAIT_CONNECT_ACK &&
               result->after == GSM_MO_CALL_ACTIVE) {
        call->rx_ns = (uint8_t)((call->rx_ns + 1u) & 7u);
    } else if (call->state == GSM_MO_CALL_ACTIVE &&
               result->after == GSM_MO_CALL_WAIT_RELEASE_DELIVERY) {
        /* DISCONNECT consumes handset N(S)=rx and RELEASE is network
         * N(S)=tx.  Reserve its physical-delivery token now; only delivery
         * (below) crosses into WAIT_RELEASE_COMPLETE. */
        call->tx_ns = (uint8_t)((call->tx_ns + 1u) & 7u);
        call->rx_ns = (uint8_t)((call->rx_ns + 1u) & 7u);
    } else if ((call->state == GSM_MO_CALL_WAIT_PROCEEDING_ACK ||
                call->state == GSM_MO_CALL_WAIT_ALERTING_DWELL ||
                call->state == GSM_MO_CALL_WAIT_ASSIGNMENT ||
                call->state == GSM_MO_CALL_WAIT_CONNECT_ACK) &&
               result->after == GSM_MO_CALL_WAIT_RELEASE_DELIVERY) {
        /* Pre-answer handset clearing (proceeding, alerting dwell, or
         * assignment not yet admitted): the DISCONNECT consumes the
         * handset N(S)=rx slot and RELEASE takes the next transmit
         * slot, mirroring the ACTIVE exchange. */
        call->tx_ns = (uint8_t)((call->tx_ns + 1u) & 7u);
        call->rx_ns = (uint8_t)((call->rx_ns + 1u) & 7u);
    } else if (call->state == GSM_MO_CALL_ACTIVE &&
               result->after == GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY) {
        /* Network DISCONNECT is the first outbound I-frame in this clear;
         * reserve only its N(S).  The handset RELEASE will consume N(R) on
         * the following transition. */
        call->tx_ns = (uint8_t)((call->tx_ns + 1u) & 7u);
    } else if ((call->state == GSM_MO_CALL_WAIT_PROCEEDING_ACK ||
                call->state == GSM_MO_CALL_WAIT_ALERTING_DWELL ||
                call->state == GSM_MO_CALL_WAIT_ASSIGNMENT ||
                call->state == GSM_MO_CALL_WAIT_CONNECT_ACK) &&
               result->after == GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY) {
        /* Pre-answer network DISCONNECT consumes the send slot the same
         * way; N(R) follows the handset RELEASE below. */
        call->tx_ns = (uint8_t)((call->tx_ns + 1u) & 7u);
    } else if (call->state == GSM_MO_CALL_ACTIVE &&
               result->after == GSM_MO_CALL_ACTIVE &&
               result->delivery == GSM_MO_CALL_DELIVERY_RR_ACK) {
        /* Steady-state RR ack consumes nothing but the acknowledged N(S):
         * V(R) follows the RR N(R) we just emitted (consume on new N(S),
         * re-ack on a duplicate retransmit). */
        call->rx_ns = (uint8_t)((result->outbound[1] >> 5) & 7u);
    } else if (call->state == GSM_MO_CALL_WAIT_NETWORK_RELEASE &&
               result->after == GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY) {
        /* Handset RELEASE consumes the receive slot and the network RELEASE
         * COMPLETE reserves the next transmit slot. */
        call->tx_ns = (uint8_t)((call->tx_ns + 1u) & 7u);
        call->rx_ns = (uint8_t)((call->rx_ns + 1u) & 7u);
    } else if (call->state == GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               result->after == GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY) {
        call->tx_ns = (uint8_t)((call->tx_ns + 1u) & 7u);
    } else if (call->state == GSM_MO_CALL_WAIT_RELEASE_COMPLETE &&
               result->after == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY) {
        /* RELEASE COMPLETE consumes handset N(S)=rx and Channel Release is
         * network N(S)=tx. */
        call->tx_ns = (uint8_t)((call->tx_ns + 1u) & 7u);
        call->rx_ns = (uint8_t)((call->rx_ns + 1u) & 7u);
    } else if (call->state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
               result->after == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY) {
        /* Early RELEASE COMPLETE (N(R) acked RELEASE before the DL
         * ledger caught up): same reservation as above.  The stale
         * RELEASE token is superseded by the Channel Release token. */
        call->tx_ns = (uint8_t)((call->tx_ns + 1u) & 7u);
        call->rx_ns = (uint8_t)((call->rx_ns + 1u) & 7u);
    }

    /* A committed held or post-CONNECT RR acknowledges the real receive slot,
     * including the same-bearer rebase.  SABM/UA consumes no I-frame;
     * duplicate COMPLETEs re-acknowledge the same N(R).  Network clearing
     * must use this V(R) even when CONNECT has never been sent. */
    if (gsm_mo_call_result_is_link_ack(call, result))
        call->rx_ns = (uint8_t)((result->outbound[1] >> 5) & 7u);

    if (result->delivery != GSM_MO_CALL_DELIVERY_NONE) {
        call->pending_delivery = result->delivery;
        call->pending_delivery_sequence = result->source_sequence;
    }

    call->state = result->after;
    call->reason = GSM_MO_CALL_REASON_NONE;
    return 1;
}

int gsm_mo_call_step(GsmMoCall *call,
                     const uint8_t uplink[GSM_MO_CALL_FRAME_BYTES],
                     GsmMoCallResult *result)
{
    if (!call || !uplink || !result)
        return 0;
    if (!gsm_mo_call_prepare(call, uplink, result)) {
        call->reason = result->reason;
        return 0;
    }
    if (!gsm_mo_call_commit(call, result)) {
        call->reason = GSM_MO_CALL_REASON_OUT_OF_ORDER;
        result->reason = call->reason;
        result->after = call->state;
        return 0;
    }
    return 1;
}

const char *gsm_mo_call_reason_name(GsmMoCallReason reason)
{
    static const char *names[] = {
        "none", "bad-argument", "bad-address", "bad-control",
        "bad-length", "bad-message", "bad-sequence", "duplicate",
        "out-of-order"
    };
    return reason <= GSM_MO_CALL_REASON_OUT_OF_ORDER ? names[reason] :
                                                          "unknown";
}

const char *gsm_mo_call_state_name(GsmMoCallState state)
{
    static const char *names[] = {
        "ready", "wait-cipher-command", "wait-cipher-complete",
        "wait-setup", "wait-proceeding-ack", "wait-alerting-dwell",
        "wait-assignment", "wait-connect-ack", "active",
        "wait-network-disconnect-delivery", "wait-network-release",
        "wait-network-release-complete-delivery",
        "wait-network-channel-release", "wait-network-channel-release-delivery",
        "wait-release-delivery", "wait-release-complete",
        "wait-channel-release-delivery", "wait-disc", "wait-ua-delivery",
        "released", "failed"
    };
    return state <= GSM_MO_CALL_FAILED ? names[state] : "unknown";
}
