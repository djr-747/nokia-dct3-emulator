#ifndef GSM_BTS_TRAFFIC_ASSIGNMENT_H
#define GSM_BTS_TRAFFIC_ASSIGNMENT_H

#include <stdint.h>

#include "gsm/bts/gsm_bts_rx_assignment.h"

/* Network-side pending traffic assignment (refactor Phase 9.4m). Pure
 * protocol data: stdint-only, no hardware, DSP, environment, host-I/O, or
 * global dependencies. Relocated verbatim from the handset RF state so
 * tests speak the BTS-owned type; layout is field-identical. (The
 * enclosing session State moves separately: it pairs this ledger with a
 * receiver-assignment snapshot whose ownership is resolved with the
 * receiver decode path.)
 *
 * Populated only from an exact RR Assignment Command admitted to the
 * generic SDCCH transport, then marked delivered only after all four
 * downlink bursts have crossed the air interval. A matching native
 * traffic op02 may bind it exactly once. */

/* Payload geometry as a local constant so this header stays
 * self-contained (assignment command carried over SDCCH/8: 23 octets). */
#define GSM_BTS_TRAFFIC_ASSIGNMENT_L2_BYTES 23u

typedef struct GsmBtsTrafficAssignment {
    unsigned pending;
    unsigned physically_delivered;
    unsigned queued;
    unsigned delivered;
    unsigned bound;
    unsigned rejected;
    unsigned invalidated;
    unsigned history_valid;
    uint64_t source_seq;
    uint32_t block_fn;
    uint64_t block_start_qs;
    uint64_t block_end_qs;
    uint32_t cfg_epoch;
    uint32_t serving_assignment_generation;
    uint32_t serving_native_config_epoch;
    uint32_t bound_assignment_generation;
    uint32_t bound_native_config_epoch;
    uint16_t arfcn;
    uint8_t bsic;
    uint8_t channel_type;
    uint8_t tn;
    uint8_t subslot;
    uint8_t tsc;
    uint8_t logical_channel;
    uint8_t source;
    uint8_t provenance;
    uint8_t l2[GSM_BTS_TRAFFIC_ASSIGNMENT_L2_BYTES];
} GsmBtsTrafficAssignment;

/* Pending traffic-assignment session (refactor Phase 9.4o). Relocated
 * verbatim from the handset RF state; layout is field-identical (same
 * V-list position, snapshot-transparent). The ledger carries the
 * admitted RR Assignment Command; the target is the frozen receiver
 * assignment snapshot it binds against. */
typedef struct GsmBtsTrafficAssignmentState {
    GsmBtsTrafficAssignment pub;
    GsmBtsRxAssignment target;
    /* A target receiver keeps the serving generation above for all native
     * FACCH/collector work.  This separate BTS-owned identity is allocated
     * only after the cookie-valid physical target SABM and survives target
     * invalidation so a later target can never reuse it. */
    uint32_t target_generation;
    uint32_t last_target_generation;
} GsmBtsTrafficAssignmentState;

/* Native DSP channel identifiers for the supported TCH/F modes. */
static inline uint8_t gsm_bts_traffic_logical_channel(uint8_t mode, uint8_t tn)
{
    return (uint8_t)((mode == 0x03u ? 0xD8u : 0xC0u) | tn);
}

static inline int gsm_bts_traffic_is_csd(const GsmBtsTrafficAssignment *ledger,
                                         uint32_t generation)
{
    return generation && ledger->history_valid &&
           ledger->bound_assignment_generation == generation &&
           ledger->l2[10] == 0x03u;
}

/* Allocate or retrieve the distinct BTS-owned identity for one exact,
 * physically delivered target cookie.  The target assignment itself keeps
 * the serving generation used by the native radio path. */
int rf_traffic_assignment_target_generation(
    GsmBtsTrafficAssignmentState *s,
    const GsmBtsRxAssignment *serving,
    const GsmBtsRxAssignment *target,
    uint32_t *out_generation);

#endif /* GSM_BTS_TRAFFIC_ASSIGNMENT_H */
