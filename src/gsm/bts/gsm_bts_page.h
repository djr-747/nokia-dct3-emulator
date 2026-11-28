#ifndef GSM_BTS_PAGE_H
#define GSM_BTS_PAGE_H

#include <stdint.h>

/* Network-side paging ledger (refactor Phase 9.4b). Pure protocol data:
 * stdint-only, no hardware, DSP, environment, host-I/O, or global
 * dependencies. Relocated verbatim from the handset RF state so the BTS
 * package owns network-side session state; layout is field-identical to
 * preserve the snapshot byte stream (same V-list position).
 *
 * One addressed page in flight: outcome counters, issue generation, the
 * scheduled CCCH block, and the addressed subscriber identity.
 *
 * Pending policy: an in-flight request (pending/air_pending) is kept
 * undisturbed until consumed (delivered into the done ring, answered, or
 * lock/epoch-invalidated). A re-arm queue for the same subscriber while its
 * request is outstanding coalesces onto the kept request (success, no new
 * block); a re-arm for a different subscriber is rejected. Real BTSs re-page
 * every paging cycle until RACH; the harness adapter owns that cadence by
 * re-arming after each unanswered delivery. */

typedef struct GsmBtsPage {
    unsigned pending;
    unsigned air_pending;
    unsigned emitted;
    unsigned delivered;
    unsigned request_count;
    unsigned duplicate_count;
    unsigned invalid_count;
    unsigned missed_count;
    uint64_t seq;
    unsigned cfg_epoch;
    uint32_t block_fn;
    uint64_t block_start_qs;
    uint64_t block_active_end_qs;
    uint64_t block_slot_end_qs;
    uint8_t mobid[8];
    char imsi[16];
} GsmBtsPage;

#endif /* GSM_BTS_PAGE_H */
