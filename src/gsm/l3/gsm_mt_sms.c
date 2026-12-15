#include "gsm/l3/gsm_mt_sms.h"

#include <string.h>

static int digit_value(char c)
{
    return c >= '0' && c <= '9' ? c - '0' : -1;
}

/* Convert a printable number to [TOA, semi-octets]. */
static int pack_number(const GsmMtSmsAddress *a, uint8_t *out, uint8_t *len,
                       uint8_t *digits)
{
    char d[20];
    size_t n = 0;
    uint8_t toa;

    if (!a || !out || !len || !digits)
        return GSM_SMS_BAD_ARGUMENT;
    if (a->raw) {
        if (a->raw_len < 2u || a->raw_len > GSM_SMS_MAX_RP_ADDRESS_BYTES)
            return GSM_SMS_INVALID;
        if (!(a->raw[0] & 0x80u))
            return GSM_SMS_INVALID;
        if ((a->raw[0] & 0x70u) == 0x50u)
            return GSM_SMS_UNSUPPORTED;
        for (size_t i = 1; i < a->raw_len; ++i) {
            uint8_t lo = a->raw[i] & 0x0fu, hi = a->raw[i] >> 4;
            if (lo > 9u || (hi > 9u && !(i + 1u == a->raw_len && hi == 0x0fu)))
                return GSM_SMS_INVALID;
        }
        memcpy(out, a->raw, a->raw_len);
        *len = a->raw_len;
        *digits = (uint8_t)((a->raw_len - 1u) * 2u);
        if ((out[a->raw_len - 1u] >> 4) == 0x0fu)
            --*digits;
        return GSM_SMS_OK;
    }
    if (!a->digits)
        return GSM_SMS_BAD_ARGUMENT;
    for (const char *p = a->digits; *p; ++p) {
        int v;
        if (*p == '+' && p == a->digits)
            continue;
        v = digit_value(*p);
        if (v < 0 || n >= 20u)
            return GSM_SMS_INVALID;
        d[n++] = (char)v;
    }
    if (n == 0u)
        return GSM_SMS_INVALID;
    toa = a->toa ? a->toa : ((a->digits[0] == '+') ? 0x91u : 0x81u);
    if (!(toa & 0x80u))
        return GSM_SMS_INVALID;
    if ((toa & 0x70u) == 0x50u)
        return GSM_SMS_UNSUPPORTED;
    out[0] = toa;
    for (size_t i = 0; i < (n + 1u) / 2u; ++i) {
        uint8_t lo = (uint8_t)d[2u * i];
        uint8_t hi = (2u * i + 1u < n) ? (uint8_t)d[2u * i + 1u] : 0x0fu;
        out[1u + i] = (uint8_t)(lo | (hi << 4));
    }
    *len = (uint8_t)(1u + (n + 1u) / 2u);
    *digits = (uint8_t)n;
    return GSM_SMS_OK;
}

static void fill_frame(uint8_t frame[GSM_MT_SMS_L2_BYTES])
{
    memset(frame, 0x2bu, GSM_MT_SMS_L2_BYTES);
}

static int endpoint_valid(const GsmMtSms *sms)
{
    return sms && (unsigned)sms->state <= GSM_MT_SMS_FAILED &&
           sms->cp_ti <= 6u && sms->tx_ns < 8u && sms->tx_next < 8u &&
           sms->rx_next < 8u && sms->cp_len <= sizeof sms->cp &&
           sms->tx_offset <= sms->cp_len && sms->cp_data_normative_iei <= 1u &&
           sms->rr_stage <= GSM_MT_SMS_RR_STAGE_RP_SEGMENT &&
           sms->rp_rx_len <= sizeof sms->rp_rx &&
           sms->rp_diagnostic_present <= 1u && sms->rp_user_data.present <= 1u &&
           sms->rp_user_data.len <= GSM_SMS_RP_RESULT_UD_MAX &&
           (sms->rp_user_data.present || !sms->rp_user_data.len) &&
           sms->rp_error_cause <= 127u &&
           (sms->rr_stage == GSM_MT_SMS_RR_STAGE_RP_ERROR || !sms->rp_error_cause);
}

static int parse_frame(const uint8_t frame[GSM_MT_SMS_L2_BYTES],
                       GsmMtSmsRx *rx)
{
    uint8_t c, l;
    unsigned n;

    if (!frame || !rx || (frame[0] != 0x0fu && frame[0] != 0x0du))
        return GSM_SMS_INVALID;
    memset(rx, 0, sizeof *rx);
    rx->address = frame[0];
    c = frame[1];
    l = frame[2];
    if (c == 0x73u) {
        if (l != 0x01u)
            return GSM_SMS_INVALID;
        for (unsigned i = 3; i < GSM_MT_SMS_L2_BYTES; ++i)
            if (frame[i] != 0x2bu) return GSM_SMS_INVALID;
        rx->kind = GSM_MT_SMS_FRAME_UA;
        return GSM_SMS_OK;
    }
    if ((c & 0x0fu) == 0x01u) {
        /* A polled RR response carries F=1 in the control octet. */
        if (l != 0x01u)
            return GSM_SMS_INVALID;
        for (unsigned i = 3; i < GSM_MT_SMS_L2_BYTES; ++i)
            if (frame[i] != 0x2bu) return GSM_SMS_INVALID;
        rx->kind = GSM_MT_SMS_FRAME_RR;
        rx->nr = (uint8_t)((c >> 5) & 7u);
        return GSM_SMS_OK;
    }
    if (!(c & 1u)) {
        if ((l & 1u) == 0u)
            return GSM_SMS_INVALID;
        n = (unsigned)(l >> 2);
        if (n > GSM_SMS_LAPDM_PAYLOAD_MAX || 3u + n > GSM_MT_SMS_L2_BYTES)
            return GSM_SMS_INVALID;
        for (unsigned i = 3u + n; i < GSM_MT_SMS_L2_BYTES; ++i)
            if (frame[i] != 0x2bu) return GSM_SMS_INVALID;
        rx->kind = GSM_MT_SMS_FRAME_I;
        rx->ns = (uint8_t)((c >> 1) & 7u);
        rx->nr = (uint8_t)((c >> 5) & 7u);
        rx->more = (uint8_t)((l >> 1) & 1u);
        rx->info_len = (uint8_t)n;
        memcpy(rx->info, frame + 3u, n);
        return GSM_SMS_OK;
    }
    return GSM_SMS_INVALID;
}

typedef struct RpResult {
    size_t len;
    uint8_t cp[GSM_MT_SMS_MAX_CP_BYTES];
    uint8_t stage, cause, diagnostic_present, diagnostic;
    GsmSmsRpUserData user_data;
} RpResult;

/* Preview the whole candidate without mutating the retained prefix. A
 * LAPDm segment is not an RP verdict; only the final, fully decoded CP/RP
 * message can establish that. */
static int rp_result_info_valid(const GsmMtSms *sms, const GsmMtSmsRx *rx,
                                RpResult *result)
{
    RpResult next = {0};
    GsmSmsRpAck ack;
    GsmSmsRpError error;
    uint8_t ti, rpdu[GSM_SMS_MAX_RPDU_BYTES];
    size_t rpdu_len;
    next.len = sms->rp_rx_len+rx->info_len;
    if (!rx->info_len || next.len > sizeof next.cp ||
        (rx->more && rx->info_len != GSM_SMS_LAPDM_PAYLOAD_MAX)) return 0;
    memcpy(next.cp, sms->rp_rx, sms->rp_rx_len);
    memcpy(next.cp+sms->rp_rx_len, rx->info, rx->info_len);
    if (next.len < 2u || next.cp[0] != (uint8_t)(((sms->cp_ti^8u)<<4)|9u) ||
        next.cp[1] != 1u) return 0;
    if (rx->more) {
        next.stage = GSM_MT_SMS_RR_STAGE_RP_SEGMENT;
    } else {
        if (gsm_sms_cp_data_decode(next.cp, next.len, &ti, rpdu,
                                  sizeof rpdu, &rpdu_len) != GSM_SMS_OK ||
            ti != (uint8_t)(sms->cp_ti^8u)) return 0;
        if (gsm_sms_rp_ack_decode(rpdu, rpdu_len, &ack) == GSM_SMS_OK &&
            ack.mti == 2u && ack.mr == sms->rp_mr) {
            next.stage = GSM_MT_SMS_RR_STAGE_RP_ACK;
            next.user_data = ack.user_data;
        } else if (gsm_sms_rp_error_decode(rpdu, rpdu_len, &error) == GSM_SMS_OK &&
                   error.mti == 4u && error.mr == sms->rp_mr) {
            next.stage = GSM_MT_SMS_RR_STAGE_RP_ERROR; next.cause = error.cause;
            next.diagnostic_present = error.diagnostic_present;
            next.diagnostic = error.diagnostic; next.user_data = error.user_data;
        } else return 0;
        next.len = 0u;
    }
    if (result) *result = next;
    return next.stage;
}

static int commit_rp_result(GsmMtSms *sms, const GsmMtSmsRx *rx)
{
    RpResult result;
    if (!rp_result_info_valid(sms, rx, &result)) return GSM_SMS_INVALID;
    sms->rp_rx_len = result.len;
    memset(sms->rp_rx, 0, sizeof sms->rp_rx);
    if (result.len) memcpy(sms->rp_rx, result.cp, result.len);
    sms->rr_stage = result.stage; sms->rp_error_cause = result.cause;
    sms->rp_diagnostic_present = result.diagnostic_present;
    sms->rp_diagnostic = result.diagnostic; sms->rp_user_data = result.user_data;
    sms->rx_next = (uint8_t)((sms->rx_next+1u)&7u);
    sms->state = GSM_MT_SMS_SEND_RR;
    return GSM_SMS_OK;
}

static int cp_ack_info_valid(const GsmMtSms *sms, const GsmMtSmsRx *rx)
{
    uint8_t ti;
    return sms && rx && rx->info_len == 2u &&
           gsm_sms_cp_ack_decode(rx->info, rx->info_len, &ti) == GSM_SMS_OK &&
           ti == (uint8_t)(sms->cp_ti ^ 8u);
}

int gsm_mt_sms_init_tpdu(GsmMtSms *sms, const GsmMtSmsConfig *cfg,
                         const uint8_t *tpdu, size_t tpdu_len)
{
    GsmSmsRpData rp;
    GsmMtSms next;
    uint8_t sca[GSM_SMS_MAX_RP_ADDRESS_BYTES], sca_len, ignored_digits;
    uint8_t rpdu[GSM_SMS_MAX_RPDU_BYTES];
    size_t rpdu_len;
    int rc;

    if (!sms || !cfg || !tpdu || !tpdu_len ||
        tpdu_len > GSM_SMS_MAX_TPDU_BYTES || cfg->cp_ti > 6u ||
        cfg->cp_data_normative_iei > 1u)
        return GSM_SMS_BAD_ARGUMENT;
    rc = gsm_sms_mt_tpdu_validate(tpdu, tpdu_len);
    if (rc != GSM_SMS_OK)
        return rc;
    rc = pack_number(&cfg->smsc, sca, &sca_len, &ignored_digits);
    if (rc != GSM_SMS_OK || sca_len < 2u)
        return rc;
    memset(&rp, 0, sizeof rp);
    rp.mti = 0x01u;
    rp.mr = cfg->rp_mr;
    rp.oa_len = sca_len;
    memcpy(rp.oa, sca, sca_len);
    rp.ud_len = (uint8_t)tpdu_len;
    memcpy(rp.ud, tpdu, tpdu_len);
    rc = gsm_sms_rp_data_encode(&rp, rpdu, sizeof rpdu, &rpdu_len);
    if (rc != GSM_SMS_OK)
        return rc;
    memset(&next, 0, sizeof next);
    rc = gsm_sms_cp_data_encode_ex(cfg->cp_ti, rpdu, rpdu_len,
                                   cfg->cp_data_normative_iei,
                                   next.cp, sizeof next.cp, &next.cp_len);
    if (rc != GSM_SMS_OK)
        return rc;
    next.state = GSM_MT_SMS_IDLE;
    next.generation = 1u;
    next.cp_ti = cfg->cp_ti;
    next.cp_data_normative_iei = cfg->cp_data_normative_iei;
    next.rp_mr = cfg->rp_mr;
    *sms = next;
    return GSM_SMS_OK;
}

int gsm_mt_sms_deliver_set_originator(GsmSmsDeliver *deliver,
                                      const GsmMtSmsAddress *originator)
{
    uint8_t address[GSM_SMS_MAX_RP_ADDRESS_BYTES], length, digits;
    if (!deliver)
        return GSM_SMS_BAD_ARGUMENT;
    int result = pack_number(originator, address, &length, &digits);
    if (result != GSM_SMS_OK)
        return result;
    deliver->oa_digits = digits;
    deliver->oa_toa = address[0];
    deliver->oa_len = (uint8_t)(length - 1u);
    memcpy(deliver->oa, address + 1u, deliver->oa_len);
    return GSM_SMS_OK;
}

int gsm_mt_sms_init(GsmMtSms *sms, const GsmMtSmsConfig *cfg)
{
    GsmSmsDeliver deliver;
    uint8_t tpdu[GSM_SMS_MAX_TPDU_BYTES];
    size_t tpdu_len;
    int rc;
    if (!sms || !cfg || (cfg->septet_count && !cfg->septets) ||
        cfg->septet_count > GSM_SMS_MAX_SEPTETS || cfg->cp_ti > 6u ||
        cfg->cp_data_normative_iei > 1u)
        return GSM_SMS_BAD_ARGUMENT;
    memset(&deliver, 0, sizeof deliver);
    rc = gsm_mt_sms_deliver_set_originator(&deliver, &cfg->originator);
    if (rc != GSM_SMS_OK)
        return rc;
    deliver.first_octet = 0x04u; /* TP-MMS=1, final queued message. */
    memcpy(deliver.scts, cfg->scts, sizeof deliver.scts);
    deliver.ud_len = (uint8_t)cfg->septet_count;
    if (cfg->septet_count)
        memcpy(deliver.ud, cfg->septets, cfg->septet_count);
    rc = gsm_sms_deliver_encode(&deliver, tpdu, sizeof tpdu, &tpdu_len);
    return rc == GSM_SMS_OK ? gsm_mt_sms_init_tpdu(sms, cfg, tpdu, tpdu_len) : rc;
}

const char *gsm_mt_sms_state_name(enum gsm_mt_sms_state state)
{
    static const char *const names[] = {
        "idle", "wait-ua", "send-i", "wait-i-ack", "wait-cp-ack", "wait-rp-ack",
        "send-rr", "send-cp-ack", "wait-final-rr", "complete", "failed"
    };
    return (unsigned)state < sizeof names / sizeof names[0]
               ? names[state] : "invalid";
}

int gsm_mt_sms_done(const GsmMtSms *sms)
{
    return sms && sms->state == GSM_MT_SMS_COMPLETE;
}

int gsm_mt_sms_handset_acked(const GsmMtSms *sms)
{
    return endpoint_valid(sms) && sms->rr_stage == GSM_MT_SMS_RR_STAGE_RP_ACK;
}

int gsm_mt_sms_handset_error(const GsmMtSms *sms, uint8_t *cause)
{
    if (!endpoint_valid(sms) || sms->rr_stage != GSM_MT_SMS_RR_STAGE_RP_ERROR) return 0;
    if (cause) *cause = sms->rp_error_cause;
    return 1;
}

int gsm_mt_sms_prepare_tx(const GsmMtSms *sms, GsmMtSmsTx *tx)
{
    size_t n;
    uint8_t more;

    if (!tx)
        return GSM_SMS_BAD_ARGUMENT;
    if (!endpoint_valid(sms))
        return GSM_SMS_INVALID;
    memset(tx, 0, sizeof *tx);
    tx->generation = sms->generation;
    tx->state = sms->state;
    fill_frame(tx->frame);
    tx->frame[0] = 0x0fu;
    if (sms->state == GSM_MT_SMS_IDLE) {
        tx->kind = GSM_MT_SMS_FRAME_SABM;
        tx->frame[1] = 0x3fu; tx->frame[2] = 0x01u;
        return GSM_SMS_OK;
    }
    if (sms->state == GSM_MT_SMS_SEND_I) {
        n = sms->cp_len - sms->tx_offset;
        if (n > GSM_SMS_LAPDM_PAYLOAD_MAX) n = GSM_SMS_LAPDM_PAYLOAD_MAX;
        more = (uint8_t)(sms->tx_offset + n < sms->cp_len);
        tx->kind = GSM_MT_SMS_FRAME_I;
        tx->frame[1] = (uint8_t)((sms->tx_ns << 1) | (sms->rx_next << 5));
        tx->frame[2] = (uint8_t)((n << 2) | (more ? 2u : 0u) | 1u);
        memcpy(tx->frame + 3u, sms->cp + sms->tx_offset, n);
        return GSM_SMS_OK;
    }
    if (sms->state == GSM_MT_SMS_SEND_RR) {
        tx->kind = GSM_MT_SMS_FRAME_RR;
        tx->frame[0] = 0x0du; /* response to handset-originated SAPI3 I */
        tx->frame[1] = (uint8_t)(0x01u | (sms->rx_next << 5));
        tx->frame[2] = 0x01u;
        return GSM_SMS_OK;
    }
    if (sms->state == GSM_MT_SMS_SEND_CP_ACK) {
        uint8_t cp[2], cp_len;
        if (gsm_sms_cp_ack_encode(sms->cp_ti, cp, &n) != GSM_SMS_OK)
            return GSM_SMS_INVALID;
        cp_len = (uint8_t)n;
        tx->kind = GSM_MT_SMS_FRAME_I;
        tx->frame[1] = (uint8_t)((sms->tx_ns << 1) | (sms->rx_next << 5));
        tx->frame[2] = (uint8_t)((cp_len << 2) | 1u);
        memcpy(tx->frame + 3u, cp, cp_len);
        return GSM_SMS_OK;
    }
    return GSM_SMS_INCOMPLETE;
}

int gsm_mt_sms_commit_tx(GsmMtSms *sms, const GsmMtSmsTx *tx)
{
    size_t n;
    GsmMtSmsTx expected;
    if (!endpoint_valid(sms) || !tx || tx->generation != sms->generation ||
        tx->state != sms->state ||
        gsm_mt_sms_prepare_tx(sms, &expected) != GSM_SMS_OK ||
        expected.kind != tx->kind || memcmp(expected.frame, tx->frame,
                                             GSM_MT_SMS_L2_BYTES) != 0)
        return GSM_SMS_INVALID;
    if (sms->state == GSM_MT_SMS_IDLE) sms->state = GSM_MT_SMS_WAIT_UA;
    else if (sms->state == GSM_MT_SMS_SEND_I) {
        n = sms->cp_len - sms->tx_offset; if (n > 20u) n = 20u;
        sms->tx_offset += n; sms->tx_ns = (uint8_t)((sms->tx_ns + 1u) & 7u);
        sms->tx_next = sms->tx_ns;
        sms->state = GSM_MT_SMS_WAIT_I_ACK;
    } else if (sms->state == GSM_MT_SMS_SEND_RR) {
        if (sms->rr_stage == GSM_MT_SMS_RR_STAGE_CP_ACK ||
            sms->rr_stage == GSM_MT_SMS_RR_STAGE_RP_SEGMENT)
            sms->state = GSM_MT_SMS_WAIT_RP_ACK;
        else if (sms->rr_stage == GSM_MT_SMS_RR_STAGE_RP_ACK ||
                 sms->rr_stage == GSM_MT_SMS_RR_STAGE_RP_ERROR)
            sms->state = GSM_MT_SMS_SEND_CP_ACK;
        else
            return GSM_SMS_INVALID;
    }
    else if (sms->state == GSM_MT_SMS_SEND_CP_ACK) {
        sms->tx_ns = (uint8_t)((sms->tx_ns + 1u) & 7u); sms->tx_next = sms->tx_ns;
        sms->state = GSM_MT_SMS_WAIT_FINAL_RR;
    } else return GSM_SMS_INVALID;
    ++sms->generation;
    return GSM_SMS_OK;
}

int gsm_mt_sms_prepare_rx(const GsmMtSms *sms,
                          const uint8_t frame[GSM_MT_SMS_L2_BYTES],
                          GsmMtSmsRx *rx)
{
    int rc;
    if (!frame || !rx)
        return GSM_SMS_BAD_ARGUMENT;
    if (!endpoint_valid(sms))
        return GSM_SMS_INVALID;
    rc = parse_frame(frame, rx);
    if (rc != GSM_SMS_OK)
        return rc;
    memcpy(rx->frame, frame, GSM_MT_SMS_L2_BYTES);
    rx->generation = sms->generation;
    rx->state = sms->state;
    if (sms->state == GSM_MT_SMS_WAIT_UA)
        return rx->kind == GSM_MT_SMS_FRAME_UA && rx->address == 0x0fu
                   ? GSM_SMS_OK : GSM_SMS_INVALID;
    if (sms->state == GSM_MT_SMS_WAIT_I_ACK) {
        if (rx->nr != sms->tx_next ||
            (rx->kind == GSM_MT_SMS_FRAME_RR && rx->address != 0x0fu) ||
            (rx->kind != GSM_MT_SMS_FRAME_RR &&
             (!(!sms->cp_data_normative_iei && rx->kind == GSM_MT_SMS_FRAME_I &&
                 sms->tx_offset == sms->cp_len && rx->address == 0x0du &&
                 rx->ns == sms->rx_next &&
                 rp_result_info_valid(sms, rx, NULL)))))
            return GSM_SMS_INVALID;
        return GSM_SMS_OK;
    }
    if (sms->state == GSM_MT_SMS_WAIT_CP_ACK) {
        return rx->kind == GSM_MT_SMS_FRAME_I && rx->address == 0x0du &&
               rx->ns == sms->rx_next && rx->nr == sms->tx_next && !rx->more &&
               cp_ack_info_valid(sms, rx) ? GSM_SMS_OK : GSM_SMS_INVALID;
    }
    if (sms->state == GSM_MT_SMS_WAIT_RP_ACK) {
        if (rx->kind != GSM_MT_SMS_FRAME_I || rx->address != 0x0du ||
            rx->ns != sms->rx_next ||
            rx->nr != sms->tx_next || !rp_result_info_valid(sms, rx, NULL))
            return GSM_SMS_INVALID;
        return GSM_SMS_OK;
    }
    if (sms->state == GSM_MT_SMS_WAIT_FINAL_RR)
        return rx->kind == GSM_MT_SMS_FRAME_RR && rx->address == 0x0fu &&
                   rx->nr == sms->tx_next
                   ? GSM_SMS_OK : GSM_SMS_INVALID;
    return GSM_SMS_INVALID;
}

int gsm_mt_sms_commit_rx(GsmMtSms *sms, const GsmMtSmsRx *rx)
{
    GsmMtSmsRx parsed;
    if (!endpoint_valid(sms) || !rx || rx->generation != sms->generation ||
        rx->state != sms->state ||
        rx->info_len > GSM_SMS_LAPDM_PAYLOAD_MAX || rx->more > 1u ||
        parse_frame(rx->frame, &parsed) != GSM_SMS_OK ||
        parsed.kind != rx->kind || parsed.address != rx->address ||
        parsed.ns != rx->ns || parsed.nr != rx->nr || parsed.more != rx->more ||
        parsed.info_len != rx->info_len ||
        (rx->info_len && memcmp(parsed.info, rx->info, rx->info_len) != 0))
        return GSM_SMS_INVALID;
    if (sms->state == GSM_MT_SMS_WAIT_UA) {
        if (rx->kind != GSM_MT_SMS_FRAME_UA || rx->address != 0x0fu)
            return GSM_SMS_INVALID;
        sms->state = GSM_MT_SMS_SEND_I;
    }
    else if (sms->state == GSM_MT_SMS_WAIT_I_ACK) {
        if (rx->nr != sms->tx_next ||
            (rx->kind == GSM_MT_SMS_FRAME_RR && rx->address != 0x0fu) ||
            (rx->kind != GSM_MT_SMS_FRAME_RR &&
             (!(!sms->cp_data_normative_iei && rx->kind == GSM_MT_SMS_FRAME_I &&
                 sms->tx_offset == sms->cp_len && rx->address == 0x0du &&
                 rx->ns == sms->rx_next &&
                 rp_result_info_valid(sms, rx, NULL)))))
            return GSM_SMS_INVALID;
        if (rx->kind == GSM_MT_SMS_FRAME_I) {
            if (commit_rp_result(sms, rx) != GSM_SMS_OK) return GSM_SMS_INVALID;
            ++sms->generation;
            return GSM_SMS_OK;
        }
        if (sms->tx_offset < sms->cp_len) sms->state = GSM_MT_SMS_SEND_I;
        else sms->state = GSM_MT_SMS_WAIT_CP_ACK;
    } else if (sms->state == GSM_MT_SMS_WAIT_CP_ACK) {
        if (rx->kind != GSM_MT_SMS_FRAME_I || rx->address != 0x0du ||
            rx->ns != sms->rx_next || rx->nr != sms->tx_next || rx->more ||
            !cp_ack_info_valid(sms, rx))
            return GSM_SMS_INVALID;
        sms->rx_next = (uint8_t)((sms->rx_next + 1u) & 7u);
        sms->rr_stage = GSM_MT_SMS_RR_STAGE_CP_ACK;
        sms->state = GSM_MT_SMS_SEND_RR;
    } else if (sms->state == GSM_MT_SMS_WAIT_RP_ACK) {
        if (rx->kind != GSM_MT_SMS_FRAME_I || rx->address != 0x0du ||
            rx->ns != sms->rx_next || rx->nr != sms->tx_next ||
            commit_rp_result(sms, rx) != GSM_SMS_OK) return GSM_SMS_INVALID;
    } else if (sms->state == GSM_MT_SMS_WAIT_FINAL_RR) {
        if (rx->kind != GSM_MT_SMS_FRAME_RR || rx->address != 0x0fu ||
            rx->nr != sms->tx_next)
            return GSM_SMS_INVALID;
        sms->state = GSM_MT_SMS_COMPLETE;
    }
    else return GSM_SMS_INVALID;
    ++sms->generation;
    return GSM_SMS_OK;
}
