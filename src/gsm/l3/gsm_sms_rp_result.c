/* RP result wire codecs, including optional diagnostic/user-data fields. */
#include "gsm/l3/gsm_sms.h"
#include <string.h>

static int rp_mti_ack_valid(uint8_t mti)
{
    return mti == 0x02u || mti == 0x03u;
}

static int rp_user_data_valid(const GsmSmsRpUserData *ud)
{
    return ud->present <= 1u && ud->len <= GSM_SMS_RP_RESULT_UD_MAX &&
        (ud->present || !ud->len);
}

static size_t rp_user_data_encode(const GsmSmsRpUserData *ud, uint8_t *out)
{
    if (!ud->present) return 0u;
    out[0] = 0x41u; out[1] = ud->len;
    memcpy(out+2u, ud->data, ud->len);
    return 2u+ud->len;
}

static int rp_user_data_decode(const uint8_t *in, size_t n, GsmSmsRpUserData *ud)
{
    if (!n) return GSM_SMS_OK;
    if (in[0] != 0x41u) return GSM_SMS_INVALID;
    if (n < 2u) return GSM_SMS_TRUNCATED;
    if (in[1] > GSM_SMS_RP_RESULT_UD_MAX) return GSM_SMS_TOO_LARGE;
    if (n < 2u+in[1]) return GSM_SMS_TRUNCATED;
    if (n != 2u+in[1]) return GSM_SMS_INVALID;
    ud->present = 1u; ud->len = in[1];
    memcpy(ud->data, in+2u, ud->len);
    return GSM_SMS_OK;
}

int gsm_sms_rp_ack_encode(const GsmSmsRpAck *ack, uint8_t *out,
                          size_t out_cap, size_t *out_len)
{
    if (!ack || !out || !out_len)
        return GSM_SMS_BAD_ARGUMENT;
    if (!rp_mti_ack_valid(ack->mti) || !rp_user_data_valid(&ack->user_data))
        return GSM_SMS_INVALID;
    if (out_cap < 2u+(ack->user_data.present ? 2u+ack->user_data.len : 0u))
        return GSM_SMS_TOO_LARGE;
    out[0] = ack->mti;
    out[1] = ack->mr;
    *out_len = 2u+rp_user_data_encode(&ack->user_data, out+2u);
    return GSM_SMS_OK;
}

int gsm_sms_rp_ack_decode(const uint8_t *in, size_t in_len,
                          GsmSmsRpAck *ack)
{
    GsmSmsRpAck next = {0};
    int rc;
    if (!in || !ack)
        return GSM_SMS_BAD_ARGUMENT;
    if (in_len < 2u)
        return GSM_SMS_TRUNCATED;
    if (!rp_mti_ack_valid(in[0]))
        return GSM_SMS_INVALID;
    next.mti = in[0]; next.mr = in[1];
    rc = rp_user_data_decode(in+2u, in_len-2u, &next.user_data);
    if (rc != GSM_SMS_OK) return rc;
    *ack = next;
    return GSM_SMS_OK;
}

static int rp_mti_error_valid(uint8_t mti)
{
    return mti == 0x04u || mti == 0x05u;
}

int gsm_sms_rp_error_encode(const GsmSmsRpError *error, uint8_t *out,
                            size_t out_cap, size_t *out_len)
{
    if (!error || !out || !out_len)
        return GSM_SMS_BAD_ARGUMENT;
    if (!rp_mti_error_valid(error->mti) || (error->cause & 0x80u) != 0u ||
        error->diagnostic_present > 1u || !rp_user_data_valid(&error->user_data))
        return GSM_SMS_INVALID;
    if (out_cap < 4u+error->diagnostic_present+
        (error->user_data.present ? 2u+error->user_data.len : 0u))
        return GSM_SMS_TOO_LARGE;
    out[0] = error->mti;
    out[1] = error->mr;
    out[2] = (uint8_t)(1u+error->diagnostic_present);
    out[3] = error->cause;
    if (error->diagnostic_present) out[4] = error->diagnostic;
    *out_len = 4u+error->diagnostic_present+
        rp_user_data_encode(&error->user_data, out+4u+error->diagnostic_present);
    return GSM_SMS_OK;
}

int gsm_sms_rp_error_decode(const uint8_t *in, size_t in_len,
                            GsmSmsRpError *error)
{
    GsmSmsRpError next = {0};
    size_t end;
    int rc;
    if (!in || !error)
        return GSM_SMS_BAD_ARGUMENT;
    if (in_len < 4u)
        return GSM_SMS_TRUNCATED;
    if (!rp_mti_error_valid(in[0]) || (in[2] != 1u && in[2] != 2u) ||
        (in[3] & 0x80u) != 0u)
        return GSM_SMS_INVALID;
    end = 3u+in[2];
    if (in_len < end) return GSM_SMS_TRUNCATED;
    next.mti = in[0]; next.mr = in[1]; next.cause = in[3];
    if (in[2] == 2u) { next.diagnostic_present = 1u; next.diagnostic = in[4]; }
    rc = rp_user_data_decode(in+end, in_len-end, &next.user_data);
    if (rc != GSM_SMS_OK) return rc;
    *error = next;
    return GSM_SMS_OK;
}
