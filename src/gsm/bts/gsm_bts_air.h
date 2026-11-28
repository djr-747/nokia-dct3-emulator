#ifndef GSM_BTS_AIR_H
#define GSM_BTS_AIR_H

/* Normalized air-interface events and blocks (refactor Phase 7.3). Pure
 * protocol types: stdint-only, no hardware/DSP/env/host-I/O/global
 * dependencies. Events are immutable once constructed (const callers pass
 * them by value or const pointer); every event carries the configuration
 * generation it was issued under so consumers reject stale events via
 * gsm_bts_event_current() (Phase 7.2) instead of re-deriving freshness.
 */

#include <stdint.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_si.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum GsmAirDirection {
    GSM_AIR_UL = 0,
    GSM_AIR_DL = 1
} GsmAirDirection;

/* Logical channels the BTS routes. Values are tags only (never serialized
 * raw onto the air; each channel has its own wire encoding elsewhere). */
typedef enum GsmAirChannel {
    GSM_AIR_BCCH = 0,
    GSM_AIR_CCCH_PCH,
    GSM_AIR_CCCH_AGCH,
    GSM_AIR_CCCH_RACH,
    GSM_AIR_SDCCH,
    GSM_AIR_SACCH,
    GSM_AIR_FACCH,
    GSM_AIR_TCH
} GsmAirChannel;

/* One immutable air-interface event: something crossed the BTS air
 * boundary in a direction, on a channel, at an absolute frame number,
 * under a configuration generation. Payload lives with the channel
 * codecs (L1/L2/L3); the event only identifies and orders. */
typedef struct GsmAirEvent {
    GsmAirDirection direction;
    GsmAirChannel channel;
    uint32_t fn;
    uint8_t tn;
    uint32_t epoch;
} GsmAirEvent;

/* Normalized downlink block: 23-octet L2 payload plus its air identity.
 * Uplink already has GsmUlBlock (gsm_ul.h); this mirrors its identity
 * half so both directions route through GsmAirEvent uniformly. */
typedef struct GsmDlBlock {
    uint32_t fn;
    uint8_t tn;
    GsmAirChannel channel;
    uint8_t l2[GSM_BTS_SI_L2_BYTES];
} GsmDlBlock;

void gsm_air_event_init(GsmAirEvent *ev, GsmAirDirection direction,
                        GsmAirChannel channel, uint32_t fn, uint8_t tn,
                        uint32_t epoch);

/* Nonzero iff the event is current against the live BTS generation. */
int gsm_air_event_current(const GsmBtsState *st, const GsmAirEvent *ev);

#ifdef __cplusplus
}
#endif

#endif /* GSM_BTS_AIR_H */
