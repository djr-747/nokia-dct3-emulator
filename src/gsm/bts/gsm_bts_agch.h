#ifndef GSM_BTS_AGCH_H
#define GSM_BTS_AGCH_H

#include <stdint.h>

#include "gsm/bts/gsm_bts_rx_assignment.h"
#include "gsm/l1/gsm_agch.h"

/* Network-side AGCH (access grant) session ledger (refactor Phase 9.4f).
 * Pure protocol data: stdint-only, no hardware, DSP, environment, host-I/O,
 * or global dependencies. Relocated verbatim from the handset RF state so
 * the BTS package owns network-side session state; layout is field-identical
 * (this family is not snapshotted).
 *
 * One access grant in flight: outcome counters, the originating RACH frame,
 * the scheduled AGCH block, the assignment, the L2 payload, and its four
 * 148-bit burst encodings. The staged successor (next IA to emit) rides
 * along: it is the only snapshotted part (same V-list position,
 * snapshot-transparent). */

typedef struct GsmBtsAgch {
    unsigned pending;
    unsigned air_pending;
    unsigned emitted;
    unsigned delivered;
    unsigned request_count;
    unsigned duplicate_count;
    unsigned invalid_lock_count;
    unsigned invalidated_count;
    unsigned missed_count;
    unsigned assignment_pending;
    unsigned assignment_activated;
    unsigned assignment_rejected;
    uint64_t seq;
    uint64_t source_seq;
    unsigned cfg_epoch;
    uint32_t rach_fn;
    uint32_t block_fn;
    uint32_t delivery_fn;
    uint64_t block_start_qs;
    uint64_t block_active_end_qs;
    uint64_t block_slot_end_qs;
    uint8_t ra;
    uint8_t bsic;
    uint8_t ts;
    uint8_t assignment_tn;
    uint8_t assignment_subslot;
    uint8_t assignment_tsc;
    uint16_t assignment_arfcn;
    uint8_t l2[GSM_AGCH_L2_BYTES];
    uint8_t burst_bits[GSM_AGCH_BURSTS][GSM_AGCH_BURST_BITS];
    GsmBtsRxAssignment staged_assignment;
    int staged_valid;
    /* Sequence generator for seq (refactor Phase 9.6m, relocated from the
     * handset RF state). Transient, never serialized. */
    uint64_t seq_next;
} GsmBtsAgch;

#endif /* GSM_BTS_AGCH_H */
