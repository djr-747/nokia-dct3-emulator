#ifndef GSM_BTS_RACH_H
#define GSM_BTS_RACH_H

#include <stdint.h>

#include "gsm/l1/gsm_rach.h"

/* Network-side RACH (random access) observation ledger (refactor Phase
 * 9.4f). Pure protocol data: stdint-only, no hardware, DSP, environment,
 * host-I/O, or global dependencies. Relocated verbatim from the handset RF
 * state so the BTS package owns network-side session state; layout is
 * field-identical (this family is not snapshotted).
 *
 * Observed uplink bursts awaiting decode: outcome counters, the request
 * words, frame bookkeeping, measurement fields, and the raw burst bits. */

typedef struct GsmBtsRach {
    unsigned pending;
    unsigned air_pending;
    unsigned emitted;
    unsigned air_emitted;
    unsigned air_consumed;
    unsigned decoded;
    unsigned request_count;
    unsigned rejected_count;
    unsigned duplicate_count;
    unsigned invalid_lock_count;
    unsigned missed_lock_count;
    unsigned missed_count;
    unsigned config_invalidated_count;
    uint16_t request_w1838;
    uint16_t request_ra_word;
    uint16_t request_delta_word;
    uint16_t request_base_word;
    uint16_t target_low16;
    uint32_t request_now_fn;
    uint32_t target_fn;
    uint32_t op84_fn;
    uint32_t emitted_fn;
    uint32_t air_fn; /* Frame label of the received uplink burst. */
    uint64_t air_start_qs;
    uint64_t air_active_end_qs;
    uint64_t air_slot_end_qs;
    uint64_t air_end_qs;
    uint32_t decoded_fn;
    unsigned request_cfg_epoch;
    uint8_t request_ra;
    uint8_t emitted_ra;
    uint8_t decoded_ra;
    uint8_t serving_bsic;
    uint8_t emitted_bsic;
    uint8_t decoded_bsic;
    uint8_t emitted_ts;
    uint8_t air_ts;
    unsigned active_bits;
    unsigned guard_bits;
    unsigned sync_errors;
    unsigned bit_errors;
    int decode_result;
    uint64_t decoded_seq;
    /* Sequence generator for decoded_seq (refactor Phase 9.6m, relocated
     * from the handset RF state). Transient, never serialized. */
    uint64_t decode_seq_next;
    uint8_t burst_bits[GSM_RACH_BURST_BITS];
    uint8_t air_bits[GSM_RACH_BURST_BITS];
} GsmBtsRach;

#endif /* GSM_BTS_RACH_H */
