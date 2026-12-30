#include "gsm/l3/gsm_mo_sms.h"

#include <string.h>

static void fill_frame(uint8_t frame[GSM_MO_SMS_L2_BYTES])
{
    memset(frame, 0x2bu, GSM_MO_SMS_L2_BYTES);
}

static int endpoint_valid(const GsmMoSms *s)
{
    return s && (unsigned)s->state <= GSM_MO_SMS_FAILED &&
           s->generation != 0u && s->tx_ns < 8u && s->rx_next < 8u &&
           s->cp_len <= sizeof s->cp && s->result_pending <= 1u && s->rr_final <= 1u &&
           (unsigned)s->payload_kind <= GSM_MO_SMS_MEMORY_AVAILABLE &&
           (s->outcome == GSM_MO_SMS_OUTCOME_SUCCESS ||
            (s->outcome == GSM_MO_SMS_OUTCOME_RP_ERROR &&
             (s->rp_error_cause & 0x80u) == 0u));
}

static int parse_frame(const uint8_t frame[GSM_MO_SMS_L2_BYTES],
                       GsmMoSmsRx *rx)
{
    uint8_t c, l;
    unsigned n;

    if (!frame || !rx)
        return GSM_SMS_BAD_ARGUMENT;
    if (frame[0] != 0x0du && frame[0] != 0x0fu)
        return GSM_SMS_INVALID;
    memset(rx, 0, sizeof *rx);
    rx->address = frame[0];
    c = frame[1]; l = frame[2];
    if (c == 0x3fu || c == 0x73u) {
        if (l != 1u || (c != 0x3fu && c != 0x73u))
            return GSM_SMS_INVALID;
        for (unsigned i = 3; i < GSM_MO_SMS_L2_BYTES; ++i)
            if (frame[i] != 0x2bu) return GSM_SMS_INVALID;
        rx->kind = c == 0x3fu ? GSM_MO_SMS_FRAME_SABM : GSM_MO_SMS_FRAME_UA;
        return GSM_SMS_OK;
    }
    if ((c & 0x0fu) == 0x01u) {
        if (l != 1u || (c & 0x1fu) != 0x01u)
            return GSM_SMS_INVALID;
        for (unsigned i = 3; i < GSM_MO_SMS_L2_BYTES; ++i)
            if (frame[i] != 0x2bu) return GSM_SMS_INVALID;
        rx->kind = GSM_MO_SMS_FRAME_RR;
        rx->nr = (uint8_t)((c >> 5) & 7u);
        return GSM_SMS_OK;
    }
    if (!(c & 1u)) {
        if ((l & 1u) == 0u)
            return GSM_SMS_INVALID;
        n = (unsigned)(l >> 2);
        if (n > GSM_SMS_LAPDM_PAYLOAD_MAX || 3u + n > GSM_MO_SMS_L2_BYTES)
            return GSM_SMS_INVALID;
        for (unsigned i = 3u + n; i < GSM_MO_SMS_L2_BYTES; ++i)
            if (frame[i] != 0x2bu) return GSM_SMS_INVALID;
        rx->kind = GSM_MO_SMS_FRAME_I;
        rx->ns = (uint8_t)((c >> 1) & 7u);
        rx->nr = (uint8_t)((c >> 5) & 7u);
        rx->more = (uint8_t)((l >> 1) & 1u);
        rx->info_len = (uint8_t)n;
        memcpy(rx->info, frame + 3u, n);
        return GSM_SMS_OK;
    }
    return GSM_SMS_INVALID;
}

static int decode_payload(const uint8_t *payload, size_t payload_len,
                          uint8_t *cp_ti, GsmSmsRpData *rp,
                          GsmSmsSubmit *submit, enum gsm_mo_sms_payload_kind *kind)
{
    uint8_t rpdu[GSM_SMS_MAX_RPDU_BYTES], iei = 0;
    size_t rpdu_len;
    int rc;

    if (!payload || !cp_ti || !rp || !submit || !kind)
        return GSM_SMS_INVALID;
    rc = gsm_sms_cp_data_decode_ex(payload, payload_len, cp_ti, rpdu,
                                   sizeof rpdu, &rpdu_len, &iei);
    /* M1 production traffic is the compact NSE-1 form.  Normative IEI is
     * deliberately rejected until an explicit interop mode is added. */
    if (rc != GSM_SMS_OK || iei != 0u || *cp_ti > 6u)
        return GSM_SMS_INVALID;
    memset(rp, 0, sizeof *rp);
    memset(submit, 0, sizeof *submit);
    *kind = GSM_MO_SMS_SUBMIT;
    /* TS24.011 7.3.2/8.2.2: RP-SMMA has only type6 and the MS's MR.
     * It shares the deferred CP/LAPDm reply transport, never a fake TPDU. */
    if (rpdu_len == 2u && rpdu[0] == 6u) {
        rp->mti = rpdu[0]; rp->mr = rpdu[1];
        *kind = GSM_MO_SMS_MEMORY_AVAILABLE;
        return GSM_SMS_OK;
    }
    rc = gsm_sms_rp_data_decode(rpdu, rpdu_len, rp);
    if (rc != GSM_SMS_OK || rp->mti != 0x00u || rp->oa_len != 0u ||
        rp->da_len < 2u)
        return GSM_SMS_INVALID;
    rc = gsm_sms_submit_decode(rp->ud, rp->ud_len, submit);
    return rc == GSM_SMS_OK ? GSM_SMS_OK : GSM_SMS_INVALID;
}

int gsm_mo_sms_init(GsmMoSms *sms)
{
    GsmMoSmsConfig config;
    config.outcome = GSM_MO_SMS_OUTCOME_SUCCESS;
    config.rp_error_cause = 0u;
    return gsm_mo_sms_init_config(sms, &config);
}

int gsm_mo_sms_init_config(GsmMoSms *sms, const GsmMoSmsConfig *config)
{
    if (!sms || !config ||
        (config->outcome != GSM_MO_SMS_OUTCOME_SUCCESS &&
         config->outcome != GSM_MO_SMS_OUTCOME_RP_ERROR) ||
        (config->outcome == GSM_MO_SMS_OUTCOME_SUCCESS && config->rp_error_cause != 0u) ||
        (config->outcome == GSM_MO_SMS_OUTCOME_RP_ERROR &&
         (config->rp_error_cause & 0x80u) != 0u))
        return GSM_SMS_BAD_ARGUMENT;
    memset(sms, 0, sizeof *sms);
    sms->state = GSM_MO_SMS_WAIT_SABM;
    sms->generation = 1u;
    sms->outcome = config->outcome;
    sms->rp_error_cause = config->rp_error_cause;
    gsm_sms_lapdm_reassembler_init(&sms->reassembler);
    return GSM_SMS_OK;
}

int gsm_mo_sms_hold_result(GsmMoSms *sms)
{
    if (!endpoint_valid(sms) || sms->state != GSM_MO_SMS_WAIT_SABM ||
        sms->result_pending)
        return GSM_SMS_INVALID;
    sms->result_pending = 1u;
    ++sms->generation;
    return GSM_SMS_OK;
}

int gsm_mo_sms_resolve_result(GsmMoSms *sms,
                             enum gsm_mo_sms_outcome outcome, uint8_t cause)
{
    if (!endpoint_valid(sms) || !sms->result_pending || !sms->payload_valid ||
        sms->state != GSM_MO_SMS_SEND_RP_ACK ||
        (outcome != GSM_MO_SMS_OUTCOME_SUCCESS &&
         outcome != GSM_MO_SMS_OUTCOME_RP_ERROR) ||
        (outcome == GSM_MO_SMS_OUTCOME_SUCCESS && cause != 0u) ||
        (outcome == GSM_MO_SMS_OUTCOME_RP_ERROR && (cause & 0x80u) != 0u))
        return GSM_SMS_INVALID;
    sms->outcome = outcome;
    sms->rp_error_cause = cause;
    sms->result_pending = 0u;
    ++sms->generation;
    return GSM_SMS_OK;
}

const char *gsm_mo_sms_state_name(enum gsm_mo_sms_state state)
{
    static const char *const names[] = {
        "wait-sabm", "send-ua", "wait-i", "send-rr", "send-cp-ack",
        "wait-cp-ack-rr", "send-rp-ack", "wait-rp-ack-rr",
        "wait-final-cp-ack", "send-final-rr", "complete", "failed"
    };
    return (unsigned)state < sizeof names / sizeof names[0] ? names[state]
                                                               : "invalid";
}

int gsm_mo_sms_done(const GsmMoSms *sms)
{
    return sms && sms->state == GSM_MO_SMS_COMPLETE;
}

int gsm_mo_sms_success(const GsmMoSms *sms)
{
    return gsm_mo_sms_done(sms) && sms->outcome == GSM_MO_SMS_OUTCOME_SUCCESS;
}

enum gsm_mo_sms_outcome gsm_mo_sms_get_outcome(const GsmMoSms *sms)
{
    return sms && sms->outcome == GSM_MO_SMS_OUTCOME_RP_ERROR
               ? GSM_MO_SMS_OUTCOME_RP_ERROR : GSM_MO_SMS_OUTCOME_SUCCESS;
}

int gsm_mo_sms_prepare_tx(const GsmMoSms *sms, GsmMoSmsTx *tx)
{
    if (!tx)
        return GSM_SMS_BAD_ARGUMENT;
    if (!endpoint_valid(sms))
        return GSM_SMS_INVALID;
    if (sms->state == GSM_MO_SMS_SEND_RP_ACK && sms->result_pending)
        return GSM_SMS_INCOMPLETE;
    memset(tx, 0, sizeof *tx);
    tx->generation = sms->generation;
    tx->state = sms->state;
    fill_frame(tx->frame);
    tx->frame[0] = 0x0du;
    if (sms->state == GSM_MO_SMS_SEND_UA) {
        tx->kind = GSM_MO_SMS_FRAME_UA;
        tx->frame[1] = 0x73u; tx->frame[2] = 1u;
        return GSM_SMS_OK;
    }
    if (sms->state == GSM_MO_SMS_SEND_RR || sms->state == GSM_MO_SMS_SEND_FINAL_RR) {
        tx->kind = GSM_MO_SMS_FRAME_RR;
        tx->frame[1] = (uint8_t)(1u | (sms->rx_next << 5) | (sms->rr_final ? 0x10u : 0u));
        tx->frame[2] = 1u;
        return GSM_SMS_OK;
    }
    if (sms->state == GSM_MO_SMS_SEND_CP_ACK || sms->state == GSM_MO_SMS_SEND_RP_ACK) {
        /* The network replies with the TI flag inverted from the value the
         * MS allocated.  The handset's final CP-ACK returns on its original
         * TI; WAIT_FINAL_CP_ACK therefore compares against cp_ti itself. */
        uint8_t info[8], rp[4], ti = (uint8_t)(sms->cp_ti ^ 8u);
        size_t info_len, rp_len;
        if (sms->state == GSM_MO_SMS_SEND_CP_ACK) {
            if (gsm_sms_cp_ack_encode(ti, info, &info_len) != GSM_SMS_OK)
                return GSM_SMS_INVALID;
        } else {
            if (sms->outcome == GSM_MO_SMS_OUTCOME_SUCCESS) {
                GsmSmsRpAck ack = { .mti = 0x03u, .mr = sms->rp_mr };
                if (gsm_sms_rp_ack_encode(&ack, rp, sizeof rp, &rp_len) != GSM_SMS_OK)
                    return GSM_SMS_INVALID;
            } else {
                GsmSmsRpError error = {
                    .mti = 0x05u, .mr = sms->rp_mr, .cause = sms->rp_error_cause
                };
                if (gsm_sms_rp_error_encode(&error, rp, sizeof rp, &rp_len) != GSM_SMS_OK)
                    return GSM_SMS_INVALID;
            }
            if (gsm_sms_cp_data_encode(ti, rp, rp_len, info, sizeof info,
                                       &info_len) != GSM_SMS_OK)
                return GSM_SMS_INVALID;
        }
        tx->kind = GSM_MO_SMS_FRAME_I;
        tx->frame[0] = 0x0fu;
        tx->frame[1] = (uint8_t)((sms->tx_ns << 1) | (sms->rx_next << 5));
        tx->frame[2] = (uint8_t)((info_len << 2) | 1u);
        memcpy(tx->frame + 3u, info, info_len);
        return GSM_SMS_OK;
    }
    return GSM_SMS_INCOMPLETE;
}

int gsm_mo_sms_commit_tx(GsmMoSms *sms, const GsmMoSmsTx *tx)
{
    GsmMoSmsTx expected;
    if (!endpoint_valid(sms) || !tx || tx->generation != sms->generation ||
        tx->state != sms->state || gsm_mo_sms_prepare_tx(sms, &expected) != GSM_SMS_OK ||
        expected.kind != tx->kind || memcmp(expected.frame, tx->frame,
                                            GSM_MO_SMS_L2_BYTES) != 0)
        return GSM_SMS_INVALID;
    switch (sms->state) {
    case GSM_MO_SMS_SEND_UA: sms->state = GSM_MO_SMS_WAIT_I; break;
    case GSM_MO_SMS_SEND_RR:
        sms->state = sms->payload_valid ? GSM_MO_SMS_SEND_CP_ACK : GSM_MO_SMS_WAIT_I;
        break;
    case GSM_MO_SMS_SEND_CP_ACK:
        sms->tx_ns = (uint8_t)((sms->tx_ns + 1u) & 7u);
        sms->state = GSM_MO_SMS_WAIT_CP_ACK_RR; break;
    case GSM_MO_SMS_SEND_RP_ACK:
        sms->tx_ns = (uint8_t)((sms->tx_ns + 1u) & 7u);
        sms->state = GSM_MO_SMS_WAIT_RP_ACK_RR; break;
    case GSM_MO_SMS_SEND_FINAL_RR: sms->state = GSM_MO_SMS_COMPLETE; break;
    default: return GSM_SMS_INVALID;
    }
    ++sms->generation;
    return GSM_SMS_OK;
}

int gsm_mo_sms_prepare_rx(const GsmMoSms *sms,
                          const uint8_t frame[GSM_MO_SMS_L2_BYTES],
                          GsmMoSmsRx *rx)
{
    GsmSmsLapdmReassembler tmp;
    uint8_t assembled[GSM_MO_SMS_MAX_CP_BYTES];
    size_t assembled_len = 0;
    int rc;
    if (!frame || !rx || !endpoint_valid(sms))
        return !frame || !rx ? GSM_SMS_BAD_ARGUMENT : GSM_SMS_INVALID;
    rc = parse_frame(frame, rx);
    if (rc != GSM_SMS_OK)
        return rc;
    memcpy(rx->frame, frame, GSM_MO_SMS_L2_BYTES);
    rx->generation = sms->generation; rx->state = sms->state;
    if (sms->state == GSM_MO_SMS_WAIT_SABM)
        return rx->kind == GSM_MO_SMS_FRAME_SABM && rx->address == 0x0du
                   ? GSM_SMS_OK : GSM_SMS_INVALID;
    if (sms->state == GSM_MO_SMS_WAIT_I) {
        if (rx->kind != GSM_MO_SMS_FRAME_I || rx->address != 0x0du ||
            rx->ns != sms->rx_next || rx->nr != sms->tx_ns)
            return GSM_SMS_INVALID;
        tmp = sms->reassembler;
        rc = gsm_sms_lapdm_reassemble(&tmp, rx->info, rx->info_len, rx->more,
                                      assembled, sizeof assembled, &assembled_len);
        if (rc != GSM_SMS_INCOMPLETE && rc != GSM_SMS_OK)
            return rc;
        if (rc == GSM_SMS_OK) {
            if (decode_payload(assembled, assembled_len, &(uint8_t){0},
                               &(GsmSmsRpData){0}, &(GsmSmsSubmit){0},
                               &(enum gsm_mo_sms_payload_kind){0}) != GSM_SMS_OK)
                return GSM_SMS_INVALID;
        }
        return GSM_SMS_OK;
    }
    if (sms->state == GSM_MO_SMS_WAIT_CP_ACK_RR || sms->state == GSM_MO_SMS_WAIT_RP_ACK_RR)
        return rx->kind == GSM_MO_SMS_FRAME_RR && rx->address == 0x0fu &&
               rx->nr == sms->tx_ns ? GSM_SMS_OK : GSM_SMS_INVALID;
    if (sms->state == GSM_MO_SMS_WAIT_FINAL_CP_ACK) {
        uint8_t ti;
        if (rx->kind != GSM_MO_SMS_FRAME_I || rx->address != 0x0du ||
            rx->ns != sms->rx_next || rx->nr != sms->tx_ns || rx->more ||
            gsm_sms_cp_ack_decode(rx->info, rx->info_len, &ti) != GSM_SMS_OK ||
            ti != sms->cp_ti)
            return GSM_SMS_INVALID;
        return GSM_SMS_OK;
    }
    return GSM_SMS_INVALID;
}

int gsm_mo_sms_commit_rx(GsmMoSms *sms, const GsmMoSmsRx *rx)
{
    GsmMoSmsRx parsed;
    if (!endpoint_valid(sms) || !rx || rx->generation != sms->generation ||
        rx->state != sms->state || parse_frame(rx->frame, &parsed) != GSM_SMS_OK ||
        parsed.kind != rx->kind || parsed.address != rx->address ||
        parsed.ns != rx->ns || parsed.nr != rx->nr || parsed.more != rx->more ||
        parsed.info_len != rx->info_len ||
        (rx->info_len && memcmp(parsed.info, rx->info, rx->info_len) != 0))
        return GSM_SMS_INVALID;
    if (sms->state == GSM_MO_SMS_WAIT_SABM) {
        if (rx->kind != GSM_MO_SMS_FRAME_SABM || rx->address != 0x0du)
            return GSM_SMS_INVALID;
        sms->state = GSM_MO_SMS_SEND_UA;
    } else if (sms->state == GSM_MO_SMS_WAIT_I) {
        GsmSmsLapdmReassembler tmp = sms->reassembler;
        uint8_t assembled[GSM_MO_SMS_MAX_CP_BYTES], ti;
        size_t n = 0;
        GsmSmsRpData rp; GsmSmsSubmit submit;
        enum gsm_mo_sms_payload_kind kind;
        int rc;
        if (rx->kind != GSM_MO_SMS_FRAME_I || rx->address != 0x0du ||
            rx->ns != sms->rx_next || rx->nr != sms->tx_ns)
            return GSM_SMS_INVALID;
        rc = gsm_sms_lapdm_reassemble(&tmp, rx->info, rx->info_len, rx->more,
                                      assembled, sizeof assembled, &n);
        if (rc != GSM_SMS_INCOMPLETE && rc != GSM_SMS_OK)
            return rc;
        if (rc == GSM_SMS_OK) {
            if (n == 0u || n > sizeof sms->cp ||
                decode_payload(assembled, n, &ti, &rp, &submit, &kind) != GSM_SMS_OK)
                return GSM_SMS_INVALID;
            sms->reassembler = tmp;
            sms->cp_len = n; memcpy(sms->cp, assembled, n);
            sms->cp_ti = ti; sms->rp_mr = rp.mr;
            sms->rp = rp; sms->submit = submit; sms->payload_valid = 1u;
            sms->payload_kind = kind;
            sms->state = GSM_MO_SMS_SEND_RR;
        } else {
            sms->reassembler = tmp;
            sms->state = GSM_MO_SMS_SEND_RR;
        }
        sms->rx_next = (uint8_t)((sms->rx_next + 1u) & 7u);
        sms->rr_final = (rx->frame[1] & 0x10u) != 0u;
    } else if (sms->state == GSM_MO_SMS_WAIT_CP_ACK_RR) {
        if (rx->kind != GSM_MO_SMS_FRAME_RR || rx->address != 0x0fu || rx->nr != sms->tx_ns)
            return GSM_SMS_INVALID;
        sms->state = GSM_MO_SMS_SEND_RP_ACK;
    } else if (sms->state == GSM_MO_SMS_WAIT_RP_ACK_RR) {
        if (rx->kind != GSM_MO_SMS_FRAME_RR || rx->address != 0x0fu || rx->nr != sms->tx_ns)
            return GSM_SMS_INVALID;
        sms->state = GSM_MO_SMS_WAIT_FINAL_CP_ACK;
    } else if (sms->state == GSM_MO_SMS_WAIT_FINAL_CP_ACK) {
        uint8_t ti;
        if (rx->kind != GSM_MO_SMS_FRAME_I || rx->address != 0x0du || rx->ns != sms->rx_next ||
            rx->nr != sms->tx_ns || rx->more || gsm_sms_cp_ack_decode(rx->info, rx->info_len, &ti) != GSM_SMS_OK ||
            ti != sms->cp_ti) return GSM_SMS_INVALID;
        sms->rx_next = (uint8_t)((sms->rx_next + 1u) & 7u);
        sms->rr_final = (rx->frame[1] & 0x10u) != 0u;
        sms->state = GSM_MO_SMS_SEND_FINAL_RR;
    } else return GSM_SMS_INVALID;
    ++sms->generation;
    return GSM_SMS_OK;
}
