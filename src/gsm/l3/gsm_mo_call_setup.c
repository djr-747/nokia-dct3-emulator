/* Pure CM Service Request validation and SETUP called-party decoding. */
#include "gsm/l3/gsm_mo_call_setup.h"
#include "gsm/l3/gsm_mm.h"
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

GsmMoService gsm_mo_call_service_request(const uint8_t *frame)
{
    /* Calls and supplementary services use CM SERVICE REQUEST in a SAPI-0 SABM. Validate
     * framing and identity before classifying the service octet. */
    static const uint8_t prefix[] = {0x01u, 0x3fu, 0x41u, 0x05u, 0x24u};
    if (!frame || memcmp(frame, prefix, sizeof prefix) ||
        (frame[5] != GSM_MO_SERVICE_ORDINARY && frame[5] != GSM_MO_SERVICE_EMERGENCY &&
         frame[5] != GSM_MO_SERVICE_SS) ||
        frame[6] != 0x03u || !gsm_mm_classmark2_valid(frame + 7u) || frame[10] != 0x08u ||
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

/* GSM 04.08 10.5.4.5. These are the 9.6 kbit/s asynchronous data
 * and synchronous Group 3 fax configurations. In particular octet 4 and the connection element
 * in octet 6c must agree on transparent operation. */
static int supports_csd96(const uint8_t *bc, unsigned length)
{
    static const uint8_t digital[] = {0xa1, 0x88, 0x89, 0x21, 0x15, 0x63, 0xa0};
    static const uint8_t modem[] = {0xa2, 0x88, 0x81, 0x21, 0x15, 0x63};
    static const uint8_t v110[] = {0xa1, 0xb8, 0x89, 0x21, 0x15, 0x63, 0x80};
    static const uint8_t v32[] = {0xa2, 0xb8, 0x81, 0x21, 0x15, 0x63, 0x86};
    static const uint8_t fax[] = {0xa3, 0xb8, 0x81, 0x20, 0x15, 0x63, 0x80};
    if (length != GSM_MO_CALL_CSD_BEARER_BYTES)
        return 0;
    return !memcmp(bc, digital, sizeof digital) ||
           !memcmp(bc, v110, sizeof v110) ||
           !memcmp(bc, v32, sizeof v32) ||
           !memcmp(bc, fax, sizeof fax) ||
           (!memcmp(bc, modem, sizeof modem) &&
            (bc[6] == 0xa6 || bc[6] == 0xa8)); /* V.32 or autobauding type 1 */
}

int gsm_mo_call_decode_setup(const uint8_t *info, unsigned length, char out[21],
                         uint8_t *out_len, uint8_t *mobile_ti_pd,
                         const char *expected, uint8_t *csd_bearer)
{
    unsigned offset = 2u;
    int found = 0, clir = 0;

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
        /* GSM 04.08 9.3.23.2.11-12. CLIR suppression and invocation
         * are mutually exclusive one-octet IEs. The following byte
         * can already be the CC capabilities tag. */
        if (iei == 0xa1u || iei == 0xa2u) {
            if (clir)
                return 0;
            clir = 1;
            continue;
        }
        if (offset >= length)
            return 0;
        ie_length = info[offset++];
        if (!ie_length || offset + ie_length > length)
            return 0;
        if (iei == 0x04u && (info[offset] & 0x0fu)) {
            if (!supports_csd96(info + offset, ie_length))
                return 0;
            memcpy(csd_bearer, info + offset, ie_length);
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
