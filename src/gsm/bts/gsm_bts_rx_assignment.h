#ifndef GSM_BTS_RX_ASSIGNMENT_H
#define GSM_BTS_RX_ASSIGNMENT_H

#include <stdint.h>

/* Receiver-owned assignment (refactor Phase 9.4o). Pure protocol data:
 * stdint-only, no hardware, DSP, environment, host-I/O, or global
 * dependencies. Relocated verbatim from the handset RF state; layout is
 * field-identical. The BTS installs this frozen assignment after its own
 * IA path; until then the physical receive service fails closed.
 *
 * This record is intentionally separate from the AGCH/RACH fixture
 * fields: a transmitter must never infer its deadline or decode metadata
 * from an AGCH alias. */

typedef struct GsmBtsRxAssignment {
    uint32_t generation;
    uint32_t config_epoch;
    /* Native handset op02 configuration epoch for the legacy/HLE receive
     * seam. Native AGCH delivery initially leaves this zero (the BTS owns
     * the IA but has not yet observed the handset's matching op02).
     * Exactly one structurally matching native op02 binds the assignment
     * to its generation; until then the physical receiver must fail
     * closed. */
    uint32_t native_config_epoch;
    uint8_t valid;
    uint8_t locked;
    uint8_t config_frozen;
    uint8_t channel_type;
    uint8_t tn;
    uint8_t subslot;
    uint8_t tsc;
    uint16_t arfcn;
    uint8_t bsic;
    /* Native BTS/AGCH provenance. These fields are zero for an assignment
     * installed by the HLE MDI receive path. A native AGCH assignment is
     * populated from the exact emitted IA and carries the RACH source,
     * AGCH transaction, and physical CCCH block that delivered it. They
     * are metadata only; the TX scheduler never uses them to choose a
     * deadline. */
    uint64_t source_seq;
    uint64_t transaction_seq;
    uint32_t block_fn;
    uint32_t delivery_fn;
} GsmBtsRxAssignment;

#endif /* GSM_BTS_RX_ASSIGNMENT_H */
