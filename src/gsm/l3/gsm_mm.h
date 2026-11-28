#ifndef MAD2_GSM_MM_H
#define MAD2_GSM_MM_H

#include <stdint.h>

/* GSM 04.08 Mobility Management network-originated encoders (refactor
 * Phase 8.6). Pure protocol: stdint-only, no clock/environment/host-I/O.
 * The caller samples wall time; this module owns only the wire layout. */

#ifdef __cplusplus
extern "C" {
#endif

/* MM INFORMATION (0x32) with the Universal-time IE (0x47): fixed 10 bytes.
 * The trailing 0x00 is the zero quarter-hour offset the UTC sampling in
 * the HLE caller truthfully advertises. */
#define GSM_MM_INFORMATION_BYTES 10u

/* Service-centre timestamp: 7 swapped-BCD octets + timezone (03.40
 * 9.2.3.11). The INFORMATION time octets share this layout with tz 0x00. */
#define GSM_MM_SCTS_BYTES 7u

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
