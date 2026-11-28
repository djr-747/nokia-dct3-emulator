#ifndef GSM_BTS_DISC_H
#define GSM_BTS_DISC_H

#include <stdint.h>

#include "gsm/l2/gsm_ua.h"

/* Network-side DISC (disconnect) session ledger (refactor Phase 9.4c).
 * Pure protocol data: stdint-only, no hardware, DSP, environment, host-I/O,
 * or global dependencies. Relocated verbatim from the handset RF state so
 * the BTS package owns network-side session state; layout is field-identical
 * to preserve the snapshot byte stream (same V-list position).
 *
 * One disconnect transaction in flight: outcome counters, issue and
 * provenance generations, the scheduled blocks, the assigned channel, the
 * L2 payload, and its four 148-bit burst encodings (the GSM burst:
 * 4 x 148, cf. the AGCH burst constants). */

/* Burst geometry as local constants so this header stays self-contained
 * (values match the GSM burst: 4 x 148, cf. the AGCH burst constants). */
#define GSM_BTS_DISC_BURSTS 4u
#define GSM_BTS_DISC_BURST_BITS 148u

typedef struct GsmBtsDisc {
    unsigned pending;
    unsigned air_pending;
    unsigned emitted;
    unsigned delivered;
    unsigned request_count;
    unsigned duplicate_count;
    unsigned rejected_count;
    unsigned invalidated_count;
    unsigned missed_count;
    unsigned wave_valid;
    unsigned history_valid;
    uint64_t seq;
    uint64_t source_seq;
    uint64_t release_ack_source_seq;
    unsigned cfg_epoch;
    unsigned assignment_generation;
    unsigned native_config_epoch;
    uint32_t uplink_block_fn;
    uint32_t block_fn;
    uint32_t delivery_fn;
    uint64_t block_start_qs;
    uint64_t block_active_end_qs;
    uint64_t block_slot_end_qs;
    uint8_t bsic;
    uint8_t tn;
    uint8_t subslot;
    uint8_t tsc;
    uint16_t arfcn;
    uint8_t l2[GSM_UA_L2_BYTES];
    uint8_t burst_bits[GSM_BTS_DISC_BURSTS][GSM_BTS_DISC_BURST_BITS];
    /* One-shot teardown waits on the BTS-owned FACCH UA state. Zero means no
     * wait is armed; a nonzero value is the DISC sequence that armed it.
     * Keeping the token with the ledger prevents cross-machine process state
     * and lets reset/snapshot boundaries carry the real transaction. */
    uint64_t deferred_teardown_seq;
} GsmBtsDisc;

#endif /* GSM_BTS_DISC_H */
