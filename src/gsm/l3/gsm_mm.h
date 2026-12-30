#ifndef MAD2_GSM_MM_H
#define MAD2_GSM_MM_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

/* GSM 04.08 Mobility Management wire fields. The caller supplies any
 * clock or handset data needed to build the messages. */

#ifdef __cplusplus
extern "C" {
#endif

/* Classmark 2 in a CM Service Request (GSM 04.08, 10.5.1.6).
 * ES IND and CM3 describe capabilities. Octet 3 bit 8 is spare. Octet
 * 4 bit 8 is also spare unless octet 3 bits 8 through 6 are all zero. */
static inline int gsm_mm_classmark2_valid(const uint8_t cm[3])
{
    if (!cm || (cm[0] & 0x80u))
        return 0;
    if ((cm[0] & 0xe0u) && (cm[1] & 0x80u))
        return 0;
    return 1;
}

/* MM INFORMATION (0x32) with the Universal-time IE (0x47): fixed 10 bytes.
 * The trailing 0x00 is the zero quarter-hour offset the UTC sampling in
 * the HLE caller truthfully advertises. */
#define GSM_MM_INFORMATION_BYTES 10u

/* Service-centre timestamp: 7 swapped-BCD octets + timezone (03.40
 * 9.2.3.11). The INFORMATION time octets share this layout with tz 0x00. */
#define GSM_MM_SCTS_BYTES 7u
#define GSM_MM_RAND_BYTES 16u
#define GSM_MM_SRES_BYTES 4u
#define GSM_MM_AUTH_REQUEST_BYTES 19u

/* L3 Authentication Request. The key sequence number identifies the new
 * key and is in the range 0..6 (7 means no key available). */
static inline int gsm_mm_build_auth_request(uint8_t out[GSM_MM_AUTH_REQUEST_BYTES],
                              unsigned cksn,
                              const uint8_t rand[GSM_MM_RAND_BYTES])
{
    if (!out || !rand || cksn >= 7u)
        return 0;

    out[0] = 0x05u;
    out[1] = 0x12u;
    out[2] = (uint8_t)cksn;
    memcpy(out + 3u, rand, GSM_MM_RAND_BYTES);
    return 1;
}

static inline int gsm_mm_parse_auth_response(const uint8_t *l3, size_t len,
                               uint8_t sres[GSM_MM_SRES_BYTES])
{
    /* Uplink MM carries N(SD) in bit 7 of the message-type octet.
     * This circuit-switched path expects the four-octet GSM response. */
    if (!l3 || !sres || len != 2u + GSM_MM_SRES_BYTES ||
        l3[0] != 0x05u || (l3[1] & 0xbfu) != 0x14u)
        return 0;

    memcpy(sres, l3 + 2u, GSM_MM_SRES_BYTES);
    return 1;
}

/* Broken-down network time feeding the INFORMATION builder. Plain calendar
 * values: two-digit year, 1-based month, day, hour, minute, second. */
typedef struct GsmMmNetworkTime {
    uint8_t year2;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t min;
    uint8_t sec;
} GsmMmNetworkTime;

void gsm_mm_build_information(uint8_t out[GSM_MM_INFORMATION_BYTES],
                              const GsmMmNetworkTime *t);

void gsm_mm_scts_encode(uint8_t out[GSM_MM_SCTS_BYTES],
                        const GsmMmNetworkTime *t, uint8_t tz);

#ifdef __cplusplus
}
#endif

#endif /* MAD2_GSM_MM_H */
