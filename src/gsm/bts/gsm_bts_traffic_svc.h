#ifndef GSM_BTS_TRAFFIC_SVC_H
#define GSM_BTS_TRAFFIC_SVC_H

#include <stdint.h>

/* Network-side traffic-service ledger (refactor Phase 9.4g). Pure protocol
 * data: stdint-only, no hardware, DSP, environment, host-I/O, or global
 * dependencies. Relocated verbatim from the handset RF state so the BTS
 * package owns network-side session state; layout is field-identical
 * (same V-list position, snapshot-transparent).
 *
 * The continuing-service identity bound to the active BTS traffic
 * assignment: issue sequence, assignment generation, and channel tuple.
 * The generation occupies the legacy native-epoch word to preserve this
 * transient snapshot layout; it is never sourced from MDI. */

typedef struct GsmBtsTrafficSvc {
    uint64_t seq;
    uint32_t assignment_generation;
    uint16_t arfcn;
    uint8_t bsic, channel_type, tn, subslot, tsc;
} GsmBtsTrafficSvc;

#endif /* GSM_BTS_TRAFFIC_SVC_H */
