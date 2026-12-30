// Pure GSM SMS protocol codecs (GSM 04.11 / 03.40).

#include "gsm/l3/gsm_sms_internal.h"

#include <string.h>

static size_t packed_len_for_septets(size_t count)
{
    return (count * 7u + 7u) / 8u;
}

int gsm_sms_gsm7_pack(const uint8_t *septets, size_t count, uint8_t *out,
                     size_t out_cap, size_t *out_len)
{
    size_t n;

    if (!out || !out_len || (count != 0u && !septets))
        return GSM_SMS_BAD_ARGUMENT;
    if (count > GSM_SMS_MAX_SEPTETS)
        return GSM_SMS_TOO_LARGE;
    n = packed_len_for_septets(count);
    if (out_cap < n)
        return GSM_SMS_TOO_LARGE;
    memset(out, 0, n);
    for (size_t i = 0; i < count; i++) {
        if (septets[i] > 0x7fu)
            return GSM_SMS_INVALID;
        for (unsigned b = 0; b < 7u; b++) {
            if (septets[i] & (uint8_t)(1u << b)) {
                size_t bit = i * 7u + b;
                out[bit / 8u] |= (uint8_t)(1u << (bit % 8u));
            }
        }
    }
    *out_len = n;
    return GSM_SMS_OK;
}

int gsm_sms_gsm7_unpack(const uint8_t *packed, size_t packed_len,
                        size_t septet_count, uint8_t *septets,
                        size_t septet_cap)
{
    size_t expected;

    if (!septets || (septet_count != 0u && !packed))
        return GSM_SMS_BAD_ARGUMENT;
    if (septet_count > GSM_SMS_MAX_SEPTETS)
        return GSM_SMS_TOO_LARGE;
    expected = packed_len_for_septets(septet_count);
    if (packed_len < expected)
        return GSM_SMS_TRUNCATED;
    if (packed_len != expected)
        return GSM_SMS_INVALID;
    if (septet_cap < septet_count)
        return GSM_SMS_TOO_LARGE;
    for (size_t i = 0; i < septet_count; i++) {
        uint8_t value = 0;
        for (unsigned b = 0; b < 7u; b++) {
            size_t bit = i * 7u + b;
            value |= (uint8_t)(((packed[bit / 8u] >> (bit % 8u)) & 1u) << b);
        }
        septets[i] = value;
    }
    return GSM_SMS_OK;
}

int gsm_sms_cp_data_encode_ex(uint8_t ti, const uint8_t *rpdu, size_t rpdu_len,
                              uint8_t user_data_iei, uint8_t *out,
                              size_t out_cap, size_t *out_len)
{
    size_t need, data_offset;

    if (!out || !out_len || (rpdu_len != 0u && !rpdu))
        return GSM_SMS_BAD_ARGUMENT;
    if (ti > 0x0fu || (ti & 7u) == 7u || user_data_iei > 1u)
        return GSM_SMS_INVALID;
    if (rpdu_len > GSM_SMS_MAX_RPDU_BYTES)
        return GSM_SMS_TOO_LARGE;
    data_offset = user_data_iei ? 4u : 3u;
    need = data_offset + rpdu_len;
    if (out_cap < need)
        return GSM_SMS_TOO_LARGE;
    out[0] = (uint8_t)((ti << 4) | 0x09u);
    out[1] = 0x01u; /* CP-DATA */
    if (user_data_iei) {
        out[2] = 0x01u; /* CP-User-Data IEI */
        out[3] = (uint8_t)rpdu_len;
    } else {
        out[2] = (uint8_t)rpdu_len;
    }
    if (rpdu_len)
        memcpy(out + data_offset, rpdu, rpdu_len);
    *out_len = need;
    return GSM_SMS_OK;
}

int gsm_sms_cp_data_encode(uint8_t ti, const uint8_t *rpdu, size_t rpdu_len,
                           uint8_t *out, size_t out_cap, size_t *out_len)
{
    return gsm_sms_cp_data_encode_ex(ti, rpdu, rpdu_len, 0u, out, out_cap,
                                      out_len);
}

int gsm_sms_cp_data_decode(const uint8_t *in, size_t in_len, uint8_t *ti,
                           uint8_t *rpdu, size_t rpdu_cap, size_t *rpdu_len)
{
    return gsm_sms_cp_data_decode_ex(in, in_len, ti, rpdu, rpdu_cap,
                                     rpdu_len, NULL);
}

int gsm_sms_cp_data_decode_ex(const uint8_t *in, size_t in_len, uint8_t *ti,
                              uint8_t *rpdu, size_t rpdu_cap, size_t *rpdu_len,
                              uint8_t *user_data_iei)
{
    size_t n;

    if (!in || !ti || !rpdu_len)
        return GSM_SMS_BAD_ARGUMENT;
    if (in_len < 3u)
        return GSM_SMS_TRUNCATED;
    if ((in[0] & 0x0fu) != 0x09u || ((in[0] >> 4) & 7u) == 7u || in[1] != 0x01u)
        return GSM_SMS_INVALID;
    if (user_data_iei) *user_data_iei = 0u;
    /* Normative CP-User-Data IEI envelope is [01,len,rpdu].  The compact
     * legacy form is [len,rpdu]; the exact total length disambiguates them. */
    if (in_len >= 4u && in[2] == 0x01u && in_len == 4u + in[3]) {
        if (user_data_iei) *user_data_iei = 1u;
        n = in[3];
        if (n > GSM_SMS_MAX_RPDU_BYTES) return GSM_SMS_TOO_LARGE;
        if (n != 0u && (!rpdu || rpdu_cap < n)) return GSM_SMS_TOO_LARGE;
        if (n) memcpy(rpdu, in + 4u, n);
        *ti = (uint8_t)(in[0] >> 4); *rpdu_len = n;
        return GSM_SMS_OK;
    }
    n = in[2];
    if (n > GSM_SMS_MAX_RPDU_BYTES)
        return GSM_SMS_TOO_LARGE;
    if (in_len < 3u + n)
        return GSM_SMS_TRUNCATED;
    if (in_len != 3u + n)
        return GSM_SMS_INVALID;
    if (n != 0u && (!rpdu || rpdu_cap < n))
        return GSM_SMS_TOO_LARGE;
    if (n)
        memcpy(rpdu, in + 3u, n);
    *ti = (uint8_t)(in[0] >> 4);
    *rpdu_len = n;
    return GSM_SMS_OK;
}

int gsm_sms_cp_ack_encode(uint8_t ti, uint8_t out[2], size_t *out_len)
{
    if (!out || !out_len)
        return GSM_SMS_BAD_ARGUMENT;
    if (ti > 0x0fu || (ti & 7u) == 7u)
        return GSM_SMS_INVALID;
    out[0] = (uint8_t)((ti << 4) | 0x09u);
    out[1] = 0x04u; /* CP-ACK */
    *out_len = 2u;
    return GSM_SMS_OK;
}

int gsm_sms_cp_ack_decode(const uint8_t *in, size_t in_len, uint8_t *ti)
{
    if (!in || !ti)
        return GSM_SMS_BAD_ARGUMENT;
    if (in_len < 2u)
        return GSM_SMS_TRUNCATED;
    if (in_len != 2u || (in[0] & 0x0fu) != 0x09u ||
        ((in[0] >> 4) & 7u) == 7u || in[1] != 0x04u)
        return GSM_SMS_INVALID;
    *ti = (uint8_t)(in[0] >> 4);
    return GSM_SMS_OK;
}

static int rp_mti_data_valid(uint8_t mti)
{
    return mti == 0x00u || mti == 0x01u;
}

int gsm_sms_rp_data_encode(const GsmSmsRpData *rp, uint8_t *out,
                           size_t out_cap, size_t *out_len)
{
    size_t need;
    size_t p = 0;

    if (!rp || !out || !out_len)
        return GSM_SMS_BAD_ARGUMENT;
    if (!rp_mti_data_valid(rp->mti))
        return GSM_SMS_INVALID;
    if (rp->da_len > GSM_SMS_MAX_RP_ADDRESS_BYTES ||
        rp->oa_len > GSM_SMS_MAX_RP_ADDRESS_BYTES ||
        rp->ud_len > GSM_SMS_MAX_RP_USER_DATA_BYTES)
        return GSM_SMS_TOO_LARGE;
    if (rp->ud_len == 0u)
        return GSM_SMS_INVALID;
    if ((rp->mti == 0x01u && (rp->da_len != 0u || rp->oa_len < 2u)) ||
        (rp->mti == 0x00u && (rp->oa_len != 0u || rp->da_len < 2u)))
        return GSM_SMS_INVALID;
    need = 5u + rp->da_len + rp->oa_len + rp->ud_len;
    if (need > GSM_SMS_MAX_RPDU_BYTES)
        return GSM_SMS_TOO_LARGE;
    if (out_cap < need)
        return GSM_SMS_TOO_LARGE;
    out[p++] = rp->mti;
    out[p++] = rp->mr;
    out[p++] = rp->oa_len;
    if (rp->oa_len) { memcpy(out + p, rp->oa, rp->oa_len); p += rp->oa_len; }
    out[p++] = rp->da_len;
    if (rp->da_len) { memcpy(out + p, rp->da, rp->da_len); p += rp->da_len; }
    out[p++] = rp->ud_len;
    if (rp->ud_len) { memcpy(out + p, rp->ud, rp->ud_len); p += rp->ud_len; }
    *out_len = p;
    return GSM_SMS_OK;
}

int gsm_sms_rp_data_decode(const uint8_t *in, size_t in_len,
                           GsmSmsRpData *rp)
{
    size_t p = 0;
    size_t n;

    if (!in || !rp)
        return GSM_SMS_BAD_ARGUMENT;
    if (in_len > GSM_SMS_MAX_RPDU_BYTES)
        return GSM_SMS_TOO_LARGE;
    if (in_len < 5u)
        return GSM_SMS_TRUNCATED;
    if (!rp_mti_data_valid(in[0]))
        return GSM_SMS_INVALID;
    memset(rp, 0, sizeof *rp);
    rp->mti = in[p++];
    rp->mr = in[p++];
    /* TS 100 559 Tables 7.4/7.5 put RP-OA before RP-DA on the wire. */
    n = in[p++];
    if (n > GSM_SMS_MAX_RP_ADDRESS_BYTES)
        return GSM_SMS_TOO_LARGE;
    if (p + n > in_len)
        return GSM_SMS_TRUNCATED;
    rp->oa_len = (uint8_t)n;
    if (n) { memcpy(rp->oa, in + p, n); p += n; }
    if (p >= in_len)
        return GSM_SMS_TRUNCATED;
    n = in[p++];
    if (n > GSM_SMS_MAX_RP_ADDRESS_BYTES)
        return GSM_SMS_TOO_LARGE;
    if (p + n > in_len)
        return GSM_SMS_TRUNCATED;
    rp->da_len = (uint8_t)n;
    if (n) { memcpy(rp->da, in + p, n); p += n; }
    if (p >= in_len)
        return GSM_SMS_TRUNCATED;
    n = in[p++];
    if (n == 0u)
        return GSM_SMS_INVALID;
    if (n > GSM_SMS_MAX_RP_USER_DATA_BYTES)
        return GSM_SMS_TOO_LARGE;
    if (p + n > in_len)
        return GSM_SMS_TRUNCATED;
    if (p + n != in_len)
        return GSM_SMS_INVALID;
    rp->ud_len = (uint8_t)n;
    if ((rp->mti == 0x01u && (rp->da_len != 0u || rp->oa_len < 2u)) ||
        (rp->mti == 0x00u && (rp->oa_len != 0u || rp->da_len < 2u)))
        return GSM_SMS_INVALID;
    if (n)
        memcpy(rp->ud, in + p, n);
    return GSM_SMS_OK;
}

int gsm_sms_deliver_encode(const GsmSmsDeliver *sms, uint8_t *out,
                           size_t out_cap, size_t *out_len)
{
    uint8_t field[GSM_SMS_MAX_TPDU_BYTES];
    size_t field_len;
    size_t wire_udl;
    size_t need;
    size_t p = 0;
    int rc;

    if (!sms || !out || !out_len)
        return GSM_SMS_BAD_ARGUMENT;
    if ((sms->first_octet & 0x03u) != 0u)
        return GSM_SMS_INVALID;
    if (((sms->first_octet & 0x40u) != 0u) != (sms->udh_len != 0u))
        return GSM_SMS_INVALID; /* UDHI bit must match the header */
    if (sms->oa_digits == 0u || sms->oa_digits > 20u)
        return GSM_SMS_INVALID;
    if ((sms->oa_toa & 0x70u) == 0x50u) /* alphanumeric TON is septet-coded */
        return GSM_SMS_UNSUPPORTED;
    if (sms->oa_len != (uint8_t)((sms->oa_digits + 1u) / 2u))
        return GSM_SMS_INVALID;
    rc = gsm_sms_i_ud_encode(sms->dcs, sms->udh, sms->udh_len, sms->ud, sms->ud_len,
                   field, sizeof field, &field_len, &wire_udl);
    if (rc != GSM_SMS_OK)
        return rc;
    need = 1u + 1u + 1u + sms->oa_len + 2u + 7u + 1u + field_len;
    if (out_cap < need)
        return GSM_SMS_TOO_LARGE;
    out[p++] = sms->first_octet;
    out[p++] = sms->oa_digits;
    out[p++] = sms->oa_toa;
    memcpy(out + p, sms->oa, sms->oa_len); p += sms->oa_len;
    out[p++] = sms->pid;
    out[p++] = sms->dcs;
    memcpy(out + p, sms->scts, 7u); p += 7u;
    out[p++] = (uint8_t)wire_udl;
    if (field_len) { memcpy(out + p, field, field_len); p += field_len; }
    *out_len = p;
    return GSM_SMS_OK;
}

int gsm_sms_deliver_decode(const uint8_t *in, size_t in_len,
                           GsmSmsDeliver *sms)
{
    size_t p = 0;
    size_t oa_len;
    int rc;

    if (!in || !sms)
        return GSM_SMS_BAD_ARGUMENT;
    if (in_len < 13u)
        return GSM_SMS_TRUNCATED;
    if ((in[0] & 0x03u) != 0u)
        return GSM_SMS_INVALID;
    memset(sms, 0, sizeof *sms);
    sms->first_octet = in[p++];
    sms->oa_digits = in[p++];
    if (sms->oa_digits == 0u || sms->oa_digits > 20u)
        return GSM_SMS_INVALID;
    sms->oa_toa = in[p++];
    if ((sms->oa_toa & 0x70u) == 0x50u)
        return GSM_SMS_UNSUPPORTED;
    oa_len = (sms->oa_digits + 1u) / 2u;
    if (p + oa_len + 2u + 7u + 1u > in_len)
        return GSM_SMS_TRUNCATED;
    sms->oa_len = (uint8_t)oa_len;
    memcpy(sms->oa, in + p, oa_len); p += oa_len;
    sms->pid = in[p++];
    sms->dcs = in[p++];
    memcpy(sms->scts, in + p, 7u); p += 7u;
    {
        size_t wire_udl = in[p++];
        size_t field_len;
        size_t udh_len = 0u;
        size_t ud_len = 0u;

        rc = gsm_sms_i_ud_wire_size(sms->dcs, wire_udl, &field_len);
        if (rc != GSM_SMS_OK)
            return rc;
        if (p + field_len > in_len)
            return GSM_SMS_TRUNCATED;
        if (p + field_len != in_len)
            return GSM_SMS_INVALID;
        rc = gsm_sms_i_ud_decode(sms->dcs, (sms->first_octet & 0x40u) != 0,
                       in + p, field_len, wire_udl,
                       sms->udh, sizeof sms->udh, &udh_len,
                       sms->ud, sizeof sms->ud, &ud_len);
        if (rc != GSM_SMS_OK)
            return rc;
        sms->udh_len = (uint8_t)udh_len;
        sms->ud_len = (uint8_t)ud_len;
        return GSM_SMS_OK;
    }
}

/* Validate the numeric TP-Destination-Address while retaining the wire
 * representation.  Digits are low-nibble first; an odd final digit uses the
 * mandated 0xf high-nibble fill. */
static int submit_validate_address(const GsmSmsSubmit *sms)
{
    size_t expected_len;

    if (sms->da_digits == 0u || sms->da_digits > 20u)
        return GSM_SMS_INVALID;
    if ((sms->da_toa & 0x80u) == 0u)
        return GSM_SMS_INVALID; /* TOA extension bit must terminate octet */
    if ((sms->da_toa & 0x70u) == 0x50u)
        return GSM_SMS_UNSUPPORTED; /* alphanumeric TON is not semi-octet */
    expected_len = (sms->da_digits + 1u) / 2u;
    if (sms->da_len != expected_len || sms->da_len > GSM_SMS_MAX_ADDRESS_BYTES)
        return GSM_SMS_INVALID;
    for (size_t i = 0; i < expected_len; i++) {
        uint8_t low = (uint8_t)(sms->da[i] & 0x0fu);
        uint8_t high = (uint8_t)(sms->da[i] >> 4);

        if (low > 9u)
            return GSM_SMS_INVALID;
        if (i * 2u + 1u < sms->da_digits) {
            if (high > 9u)
                return GSM_SMS_INVALID;
        } else if (high != 0x0fu) {
            return GSM_SMS_INVALID;
        }
    }
    return GSM_SMS_OK;
}

int gsm_sms_submit_destination(const GsmSmsSubmit *sms, char *out, size_t out_cap)
{
    if (!sms || !out)
        return GSM_SMS_BAD_ARGUMENT;
    int rc = submit_validate_address(sms);
    if (rc != GSM_SMS_OK)
        return rc;

    size_t prefix = (sms->da_toa & 0x70u) == 0x10u;
    if (out_cap <= prefix + sms->da_digits)
        return GSM_SMS_TOO_LARGE;
    if (prefix)
        out[0] = '+';
    for (size_t i = 0; i < sms->da_digits; ++i) {
        uint8_t octet = sms->da[i / 2u];
        unsigned digit = (i & 1u) ? octet >> 4 : octet & 0x0fu;
        out[prefix + i] = (char)('0' + digit);
    }
    out[prefix + sms->da_digits] = '\0';
    return GSM_SMS_OK;
}

static int submit_validate_first_octet(uint8_t first_octet)
{
    uint8_t vpf;

    if ((first_octet & 0x03u) != 0x01u)
        return GSM_SMS_INVALID;
    vpf = (uint8_t)(first_octet & 0x18u);
    if (vpf != 0u && vpf != 0x10u)
        return GSM_SMS_UNSUPPORTED; /* enhanced/absolute VP */
    return GSM_SMS_OK;
}

/* TS 23.038 section 4: in the message-class group, bit 2 selects
 * GSM-7 or 8-bit data and bit 3 is reserved. Keep the original DCS
 * on the TPDU so the message class survives encoding and decoding. */
int gsm_sms_i_dcs_supported(uint8_t dcs)
{
    return dcs == 0x00u || dcs == 0x04u || dcs == 0x08u ||
           (dcs & 0xf8u) == 0xf0u;
}

static int sms_dcs_gsm7(uint8_t dcs)
{
    return dcs == 0x00u || (dcs & 0xfcu) == 0xf0u;
}

int gsm_sms_i_ud_wire_size(uint8_t dcs, size_t wire_udl, size_t *field_len)
{
    if (!gsm_sms_i_dcs_supported(dcs))
        return GSM_SMS_UNSUPPORTED;
    if (sms_dcs_gsm7(dcs)) {
        if (wire_udl > GSM_SMS_MAX_SEPTETS)
            return GSM_SMS_TOO_LARGE;
        *field_len = packed_len_for_septets(wire_udl);
    } else {
        if (wire_udl > GSM_SMS_MAX_UD_BYTES)
            return GSM_SMS_TOO_LARGE;
        *field_len = wire_udl;
    }
    return GSM_SMS_OK;
}

/* User-data-header structure walk: returns the header octet count
 * (UDHL+1), or -1 when the header overruns the field, an IE does, or
 * the header would not fit the retained representation. */
static int udh_octets(const uint8_t *field, size_t field_len)
{
    size_t p;

    if (!field || field_len < 1u || field[0] >= GSM_SMS_MAX_UDH_BYTES)
        return -1;
    if ((size_t)field[0] + 1u > field_len)
        return -1;
    p = 1u;
    while (p < (size_t)field[0] + 1u) {
        unsigned iel;

        if (p + 2u > (size_t)field[0] + 1u)
            return -1;
        iel = field[p + 1u];
        if (p + 2u + iel > (size_t)field[0] + 1u)
            return -1;
        p += 2u + iel;
    }
    return (int)(field[0] + 1u);
}

/* Septets consumed by a header of `head` octets under 7-bit packing. */
static size_t header_septets(size_t head)
{
    return (head * 8u + 6u) / 7u;
}

/* Encode struct user data to a UD field.  Sets the wire TP-UDL
 * (septet count including header septets for GSM-7, octet count
 * including the header for 8-bit/UCS2). */
int gsm_sms_i_ud_encode(uint8_t dcs, const uint8_t *udh, size_t udh_len,
                     const uint8_t *ud, size_t ud_len,
                     uint8_t *field, size_t field_cap,
                     size_t *field_len, size_t *wire_udl)
{
    if ((!udh && udh_len) || (!ud && ud_len) || !field || !field_len ||
        !wire_udl)
        return GSM_SMS_BAD_ARGUMENT;
    if (!gsm_sms_i_dcs_supported(dcs))
        return GSM_SMS_UNSUPPORTED;
    if (sms_dcs_gsm7(dcs)) {
        size_t head = udh_len;
        size_t hs = head ? header_septets(head) : 0u;
        size_t wire;
        size_t fill;
        size_t total_bits;
        uint8_t data_packed[(GSM_SMS_MAX_SEPTETS * 7u + 7u) / 8u];
        size_t data_len = 0u;
        size_t i;
        int rc;

        if (head > GSM_SMS_MAX_UDH_BYTES || ud_len > GSM_SMS_MAX_SEPTETS)
            return GSM_SMS_TOO_LARGE;
        wire = hs + ud_len;
        if (wire > GSM_SMS_MAX_SEPTETS)
            return GSM_SMS_TOO_LARGE;
        fill = head ? (7u - (head * 8u) % 7u) % 7u : 0u;
        if (ud_len == 0u && head != 0u && fill != 0u)
            return GSM_SMS_INVALID; /* fill bits would have no home */
        if (ud_len != 0u) {
            rc = gsm_sms_gsm7_pack(ud, ud_len, data_packed,
                                   sizeof data_packed, &data_len);
            if (rc != GSM_SMS_OK)
                return rc;
        }
        total_bits = head * 8u + fill + ud_len * 7u;
        *field_len = (total_bits + 7u) / 8u;
        *wire_udl = wire;
        if (*field_len > field_cap)
            return GSM_SMS_TOO_LARGE;
        memset(field, 0, *field_len);
        if (head)
            memcpy(field, udh, head);
        for (i = 0u; i < data_len * 8u; i++) {
            if (data_packed[i / 8u] & (uint8_t)(1u << (i % 8u))) {
                size_t dst = head * 8u + fill + i;
                field[dst / 8u] |= (uint8_t)(1u << (dst % 8u));
            }
        }
        return GSM_SMS_OK;
    }
    if (udh_len > GSM_SMS_MAX_UDH_BYTES || ud_len > GSM_SMS_MAX_UD_BYTES ||
        udh_len + ud_len > GSM_SMS_MAX_UD_BYTES)
        return GSM_SMS_TOO_LARGE;
    *wire_udl = udh_len + ud_len;
    *field_len = udh_len + ud_len;
    if (*field_len > field_cap)
        return GSM_SMS_TOO_LARGE;
    if (udh_len)
        memcpy(field, udh, udh_len);
    if (ud_len)
        memcpy(field + udh_len, ud, ud_len);
    return GSM_SMS_OK;
}

/* Decode a UD field to struct user data.  `udhi` names the header
 * bit; the header rides through opaquely in `udh`. */
int gsm_sms_i_ud_decode(uint8_t dcs, int udhi, const uint8_t *field,
                     size_t field_len, size_t wire_udl,
                     uint8_t *udh, size_t udh_cap, size_t *udh_len,
                     uint8_t *ud, size_t ud_cap, size_t *ud_len)
{
    if (!field || !udh || !udh_len || !ud || !ud_len)
        return GSM_SMS_BAD_ARGUMENT;
    if (!gsm_sms_i_dcs_supported(dcs))
        return GSM_SMS_UNSUPPORTED;
    *udh_len = 0u;
    *ud_len = 0u;
    if (sms_dcs_gsm7(dcs)) {
        long head = 0L;
        size_t hs = 0u;
        size_t d;
        uint8_t shifted[(GSM_SMS_MAX_SEPTETS * 7u + 7u) / 8u];
        size_t shift;
        size_t i;
        size_t n;
        int rc;

        if (wire_udl > GSM_SMS_MAX_SEPTETS)
            return GSM_SMS_TOO_LARGE;
        if (field_len != packed_len_for_septets(wire_udl))
            return GSM_SMS_INVALID;
        if (wire_udl == 0u)
            return udhi ? GSM_SMS_INVALID : GSM_SMS_OK;
        if (udhi) {
            head = udh_octets(field, field_len);
            if (head < 0 || (size_t)head > udh_cap)
                return GSM_SMS_INVALID;
            memcpy(udh, field, (size_t)head);
            *udh_len = (size_t)head;
        }
        /* Header octets plus alignment fill consume whole septets:
         * head*8+fill == 7*hs, so data starts at bit 7*hs and the
         * UDL names hs data septets. */
        hs = head ? header_septets((size_t)head) : 0u;
        if (wire_udl < hs)
            return GSM_SMS_INVALID;
        d = wire_udl - hs;
        if (d > ud_cap)
            return GSM_SMS_TOO_LARGE;
        /* Alignment fill after the header must be zero. */
        for (i = (size_t)head * 8u; i < hs * 7u; i++) {
            if (field[i / 8u] & (uint8_t)(1u << (i % 8u)))
                return GSM_SMS_INVALID;
        }
        /* Trailing bits past the septet stream must be zero. */
        for (i = wire_udl * 7u; i < field_len * 8u; i++) {
            if (field[i / 8u] & (uint8_t)(1u << (i % 8u)))
                return GSM_SMS_INVALID;
        }
        shift = hs * 7u;
        n = (d * 7u + 7u) / 8u;
        memset(shifted, 0, sizeof shifted);
        for (i = 0u; i < d * 7u; i++) {
            if (field[(shift + i) / 8u] &
                (uint8_t)(1u << ((shift + i) % 8u)))
                shifted[i / 8u] |= (uint8_t)(1u << (i % 8u));
        }
        rc = gsm_sms_gsm7_unpack(shifted, n, d, ud, ud_cap);
        if (rc != GSM_SMS_OK)
            return rc;
        *ud_len = d;
        return GSM_SMS_OK;
    }
    if (wire_udl > GSM_SMS_MAX_UD_BYTES)
        return GSM_SMS_TOO_LARGE;
    if (field_len != wire_udl)
        return GSM_SMS_INVALID;
    if (udhi) {
        int head = udh_octets(field, field_len);
        if (head < 0 || (size_t)head > udh_cap)
            return GSM_SMS_INVALID;
        memcpy(udh, field, (size_t)head);
        *udh_len = (size_t)head;
        if (field_len - *udh_len > ud_cap)
            return GSM_SMS_TOO_LARGE;
        memcpy(ud, field + *udh_len, field_len - *udh_len);
        *ud_len = field_len - *udh_len;
        return GSM_SMS_OK;
    }
    if (field_len > ud_cap)
        return GSM_SMS_TOO_LARGE;
    memcpy(ud, field, field_len);
    *ud_len = field_len;
    return GSM_SMS_OK;
}

int gsm_sms_submit_encode(const GsmSmsSubmit *sms, uint8_t *out,
                          size_t out_cap, size_t *out_len)
{
    uint8_t field[GSM_SMS_MAX_TPDU_BYTES];
    size_t field_len;
    size_t wire_udl;
    size_t need;
    size_t p = 0;
    int has_relative_vp;
    int rc;

    if (!sms || !out || !out_len)
        return GSM_SMS_BAD_ARGUMENT;
    rc = submit_validate_first_octet(sms->first_octet);
    if (rc != GSM_SMS_OK)
        return rc;
    rc = submit_validate_address(sms);
    if (rc != GSM_SMS_OK)
        return rc;
    has_relative_vp = (sms->first_octet & 0x18u) == 0x10u;
    if (!has_relative_vp && sms->validity_period != 0u)
        return GSM_SMS_INVALID;
    if (((sms->first_octet & 0x40u) != 0u) != (sms->udh_len != 0u))
        return GSM_SMS_INVALID; /* UDHI bit must match the header */
    rc = gsm_sms_i_ud_encode(sms->dcs, sms->udh, sms->udh_len, sms->ud, sms->ud_len,
                   field, sizeof field, &field_len, &wire_udl);
    if (rc != GSM_SMS_OK)
        return rc;
    need = 1u + 1u + 1u + 1u + sms->da_len + 2u +
           (has_relative_vp ? 1u : 0u) + 1u + field_len;
    if (need > GSM_SMS_MAX_TPDU_BYTES || out_cap < need)
        return GSM_SMS_TOO_LARGE;
    out[p++] = sms->first_octet;
    out[p++] = sms->message_ref;
    out[p++] = sms->da_digits;
    out[p++] = sms->da_toa;
    if (sms->da_len) {
        memcpy(out + p, sms->da, sms->da_len);
        p += sms->da_len;
    }
    out[p++] = sms->pid;
    out[p++] = sms->dcs;
    if (has_relative_vp)
        out[p++] = sms->validity_period;
    out[p++] = (uint8_t)wire_udl;
    if (field_len)
        memcpy(out + p, field, field_len);
    p += field_len;
    *out_len = p;
    return GSM_SMS_OK;
}

int gsm_sms_submit_decode(const uint8_t *in, size_t in_len,
                          GsmSmsSubmit *sms)
{
    size_t p = 0;
    size_t vp_len;
    int rc;

    if (!in || !sms)
        return GSM_SMS_BAD_ARGUMENT;
    /* FO, MR, DAL, TOA, PID, DCS and UDL; DA itself may be absent only so the
     * length checks below can return the more useful truncated result. */
    if (in_len < 7u)
        return GSM_SMS_TRUNCATED;
    rc = submit_validate_first_octet(in[0]);
    if (rc != GSM_SMS_OK)
        return rc;
    vp_len = ((in[0] & 0x18u) == 0x10u) ? 1u : 0u;
    memset(sms, 0, sizeof *sms);
    sms->first_octet = in[p++];
    sms->message_ref = in[p++];
    sms->da_digits = in[p++];
    sms->da_toa = in[p++];
    if (sms->da_digits == 0u || sms->da_digits > 20u)
        return GSM_SMS_INVALID;
    if ((sms->da_toa & 0x70u) == 0x50u)
        return GSM_SMS_UNSUPPORTED;
    sms->da_len = (uint8_t)((sms->da_digits + 1u) / 2u);
    if (p + sms->da_len + 3u + vp_len > in_len)
        return GSM_SMS_TRUNCATED;
    memcpy(sms->da, in + p, sms->da_len);
    p += sms->da_len;
    rc = submit_validate_address(sms);
    if (rc != GSM_SMS_OK)
        return rc;
    sms->pid = in[p++];
    sms->dcs = in[p++];
    if (vp_len)
        sms->validity_period = in[p++];
    {
        size_t wire_udl = in[p++];
        size_t field_len;
        size_t udh_len = 0u;
        size_t ud_len = 0u;

        rc = gsm_sms_i_ud_wire_size(sms->dcs, wire_udl, &field_len);
        if (rc != GSM_SMS_OK)
            return rc;
        if (p + field_len > in_len)
            return GSM_SMS_TRUNCATED;
        if (p + field_len != in_len)
            return GSM_SMS_INVALID;
        rc = gsm_sms_i_ud_decode(sms->dcs, (sms->first_octet & 0x40u) != 0,
                       in + p, field_len, wire_udl,
                       sms->udh, sizeof sms->udh, &udh_len,
                       sms->ud, sizeof sms->ud, &ud_len);
        if (rc != GSM_SMS_OK)
            return rc;
        sms->udh_len = (uint8_t)udh_len;
        sms->ud_len = (uint8_t)ud_len;
        return GSM_SMS_OK;
    }
}

int gsm_sms_lapdm_segment(const uint8_t *payload, size_t payload_len,
                          size_t offset, uint8_t out[GSM_SMS_LAPDM_PAYLOAD_MAX],
                          size_t *segment_len, uint8_t *more)
{
    size_t n;

    if ((!payload && payload_len != 0u) || !out || !segment_len || !more)
        return GSM_SMS_BAD_ARGUMENT;
    if (offset > payload_len)
        return GSM_SMS_INVALID;
    n = payload_len - offset;
    if (n > GSM_SMS_LAPDM_PAYLOAD_MAX)
        n = GSM_SMS_LAPDM_PAYLOAD_MAX;
    if (n)
        memcpy(out, payload + offset, n);
    *segment_len = n;
    *more = (uint8_t)((offset + n < payload_len) ? 1u : 0u);
    return GSM_SMS_OK;
}

void gsm_sms_lapdm_reassembler_init(GsmSmsLapdmReassembler *r)
{
    if (r)
        memset(r, 0, sizeof *r);
}

int gsm_sms_lapdm_reassemble(GsmSmsLapdmReassembler *r, const uint8_t *segment,
                             size_t segment_len, uint8_t more, uint8_t *out,
                             size_t out_cap, size_t *out_len)
{
    size_t total;

    if (!r || (segment_len != 0u && !segment) || !out_len)
        return GSM_SMS_BAD_ARGUMENT;
    if (more > 1u)
        return GSM_SMS_INVALID;
    if (segment_len > GSM_SMS_LAPDM_PAYLOAD_MAX)
        return GSM_SMS_TOO_LARGE;
    if (r->len > GSM_SMS_LAPDM_REASSEMBLY_MAX - segment_len)
        return GSM_SMS_TOO_LARGE;
    total = r->len + segment_len;
    /* A short destination must be retryable with the same final segment;
     * do not append it until the complete payload can be returned. */
    if (!more && (!out || out_cap < total))
        return GSM_SMS_TOO_LARGE;
    if (segment_len)
        memcpy(r->data + r->len, segment, segment_len);
    r->len = total;
    if (more) {
        *out_len = 0u;
        return GSM_SMS_INCOMPLETE;
    }
    if (total)
        memcpy(out, r->data, total);
    *out_len = total;
    memset(r, 0, sizeof *r);
    return GSM_SMS_OK;
}
