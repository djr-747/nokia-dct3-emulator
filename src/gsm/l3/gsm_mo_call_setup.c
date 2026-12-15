/* Pure CM Service Request validation and SETUP called-party decoding. */
#include "gsm/l3/gsm_mo_call_setup.h"
#include "gsm/l3/gsm_mo_call.h"
#include <string.h>

static int mobile_identity_imsi_valid(const uint8_t *identity, unsigned octets) {
    unsigned i, odd, digits; /* Pure FSM has no SIM identity: caller binds subscribers. */
    if (!identity || octets != 8u || (identity[0] & 0x07u) != 1u || (identity[0] >> 4) > 9u) return 0;
    odd = (identity[0] & 0x08u) != 0u;
    digits = 2u * octets - (odd ? 1u : 2u);
    for (i = 1u; i < digits; ++i) if (((i & 1u) ? (identity[(i + 1u) / 2u] & 0x0Fu) : (identity[(i + 1u) / 2u] >> 4)) > 9u) return 0;
    return odd || (identity[octets - 1u] >> 4) == 0x0Fu;
}

static int classmark2_valid(const uint8_t *cm)
{
    /* GSM 04.08 10.5.1.6 (fig 10.5.6/24.008): classmark 2 advertises
     * capabilities (octet 3 = 0|Revision|ES IND|A5/1|RF power, octet 5
     * bit 8 = CM3), so the 6150's ES IND + CM3 bits are negotiated,
     * not rejected; only spare-0 bit 8 of octet 3, and of octet 4
     * unless octet-3 bits 8-6 are 000 (spec NOTE), gate acceptance. */
    if (!cm || (cm[0] & 0x80u))
        return 0;
    if ((cm[0] & 0xe0u) && (cm[1] & 0x80u))
        return 0;
    return 1;
}

GsmMoService gsm_mo_call_service_request(const uint8_t *frame)
{
    /* Both calls use CM SERVICE REQUEST in a SAPI-0 SABM. Validate
     * framing and identity before classifying the service octet. */
    static const uint8_t prefix[] = {0x01u, 0x3fu, 0x41u, 0x05u, 0x24u};
    if (!frame || memcmp(frame, prefix, sizeof prefix) ||
        (frame[5] != GSM_MO_SERVICE_ORDINARY && frame[5] != GSM_MO_SERVICE_EMERGENCY) ||
        frame[6] != 0x03u || !classmark2_valid(frame + 7u) || frame[10] != 0x08u ||
        !mobile_identity_imsi_valid(frame + 11u, 8u))
        return GSM_MO_SERVICE_INVALID;
    for (unsigned i = 19u; i < GSM_MO_CALL_FRAME_BYTES; ++i) {
        if (frame[i] != GSM_MO_CALL_FILL)
            return GSM_MO_SERVICE_INVALID;
    }
    return (GsmMoService)frame[5];
}

int gsm_mo_call_decode_emergency_setup(const uint8_t *info, unsigned length,
                                       uint8_t *mobile_ti_pd)
{
    /* 3GPP TS 24.008 9.3.8. GSM permits speech with no Bearer
     * Capability IE. EMERGENCY SETUP has no Called Party Number IE. */
    if (length < 2u || (info[0] & 0x0fu) != 0x03u ||
        (info[1] & 0xbfu) != 0x0eu)
        return 0;
    unsigned offset = 2u;
    while (offset < length) {
        const uint8_t tag = info[offset++];
        if (offset == length)
            return 0;
        const unsigned size = info[offset++];
        if (!size || size > length - offset)
            return 0;
        switch (tag) {
        case 0x04u: /* Bearer Capability */
            if (size > 9u || (info[offset] & 0x0fu))
                return 0;
            break;
        case 0x2du: /* Stream Identifier */
        case 0x2eu: /* Emergency Category */
            if (size != 1u)
                return 0;
            break;
        case 0x40u: /* Supported Codec List */
            if (size < 3u)
                return 0;
            break;
        default:
            return 0;
        }
        offset += size;
    }
    *mobile_ti_pd = info[0];
    return 1;
}

int gsm_mo_call_decode_setup(const uint8_t *info, unsigned length, char out[21],
                         uint8_t *out_len, uint8_t *mobile_ti_pd,
                         const char *expected, uint8_t *csd_bearer)
{
    /* GSM 24.008 §10.5.4.5: full-rate asynchronous UDI over a 9.6 kbit/s
     * non-transparent bearer. Other data modes require their own radio codec. */
    static const uint8_t csd96[GSM_MO_CALL_CSD_BEARER_BYTES] = {
        0xa1u, 0x88u, 0x89u, 0x21u, 0x15u, 0x63u, 0xa0u,
    };
    unsigned offset = 2u;
    int found = 0;

    /* Stock 5110 SETUP uses PD/TI=0x03 and message type 0x45.  The
     * high 0x40 flag on the type octet is legal and is ignored by the
     * ROM6 endpoint (`cc_type = type & 0xBF`).  Keep the predicate narrow
     * to CC/SETUP while accepting the canonical test form 0x93/0x05 too. */
    if (length < 2u || (info[0] & 0x0fu) != 0x03u ||
        (info[1] & 0xbfu) != 0x05u || !mobile_ti_pd || !expected)
        return 0;
    *mobile_ti_pd = info[0];
    while (offset < length) {
        unsigned ie_length;
        uint8_t iei = info[offset++];
        /* 24.008 table 9.70a defines CLIR suppression as a tag-only IE. */
        if (iei == 0xa1u)
            continue;
        if (offset >= length)
            return 0;
        ie_length = info[offset++];
        if (!ie_length || offset + ie_length > length)
            return 0;
        if (iei == 0x04u && (info[offset] & 0x0fu)) {
            if (ie_length != sizeof csd96 || memcmp(info + offset, csd96, sizeof csd96))
                return 0;
            memcpy(csd_bearer, info + offset, sizeof csd96);
        }
        if (iei == 0x5eu) {
            /* Called-party BCD: TON/NPI octet plus 1..10 BCD octets
             * (1..20 digits).  Nibbles must be decimal; only the final
             * high nibble of an odd-length number may be the F filler.
             * An optional scenario expectation restricts the digits. */
            char digits[21];
            unsigned n = 0u, i;
            if (found || ie_length < 2u || ie_length > 11u ||
                (info[offset] != 0x81u && info[offset] != 0x91u &&
                 info[offset] != 0xa1u))
                return 0;
            for (i = 1u; i < ie_length; ++i) {
                unsigned lo = info[offset + i] & 0x0fu;
                unsigned hi = (info[offset + i] >> 4) & 0x0fu;
                if (lo > 9u)
                    return 0;
                digits[n++] = (char)('0' + lo);
                if (i + 1u == ie_length && hi == 0x0fu)
                    break;
                if (hi > 9u)
                    return 0;
                digits[n++] = (char)('0' + hi);
            }
            digits[n] = '\0';
            if (*expected && strcmp(digits, expected) != 0)
                return 0;
            memcpy(out, digits, n + 1u);
            *out_len = (uint8_t)n;
            found = 1;
        }
        offset += ie_length;
    }
    return found;
}
