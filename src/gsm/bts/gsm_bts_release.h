#ifndef GSM_BTS_RELEASE_H
#define GSM_BTS_RELEASE_H

#include <stdint.h>

/* `await_disc` is a small persisted lifecycle latch.  Keep the historical
 * RR release-ack value stable for MT/LU callers; value 2 identifies the
 * observed MO Channel Release edge and is consumed by the DISC owner. */
#define GSM_BTS_RELEASE_DISC_GATE_RR 1u
#define GSM_BTS_RELEASE_DISC_GATE_MO 2u
/* The handset op02 clear was observed after an MO DISC was queued.  Keep the
 * existing latch field as the bounded owner marker until DISC air delivery;
 * this adds no serialized fields or snapshot layout changes. */
#define GSM_BTS_RELEASE_DISC_DEFERRED_MO 3u
/* Provenance carried by the queued, call-owned Channel Release FACCH.  Keep
 * this in the BTS/RF layer so admission validates the producer identity
 * supplied by the adapter rather than embedding a harness-only literal. */
#define GSM_BTS_MO_CHANNEL_RELEASE_PROVENANCE 0x44u

#include "gsm/l2/gsm_ua.h"

/* Network-side channel-release session ledger (refactor Phase 9.4e).
 * Pure protocol data: stdint-only, no hardware, DSP, environment, host-I/O,
 * or global dependencies. Relocated verbatim from the handset RF state so
 * the BTS package owns network-side session state; layout is field-identical
 * to preserve the snapshot byte stream (same V-list position).
 *
 * One release transaction in flight: outcome counters, the DISC-window
 * latches, issue and provenance generations, the scheduled blocks, the
 * assigned channel, the L2 payload, and its four 148-bit burst
 * encodings. */

/* Burst geometry as local constants so this header stays self-contained
 * (values match the GSM burst: 4 x 148, cf. the AGCH burst constants). */
#define GSM_BTS_RELEASE_BURSTS 4u
#define GSM_BTS_RELEASE_BURST_BITS 148u

typedef struct GsmBtsRelease {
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
    unsigned ack_valid;
    /* Set only after the physically decoded 03 41 01 acknowledgement.  No
     * downlink is emitted at this edge; it opens the one-shot DISC window. */
    unsigned await_disc;
    unsigned disc_ack_valid;
    uint64_t seq;
    uint64_t source_seq;
    uint64_t ack_source_seq;
    uint64_t disc_ack_source_seq;
    unsigned cfg_epoch;
    unsigned assignment_generation;
    unsigned native_config_epoch;
    uint32_t uplink_block_fn;
    uint32_t block_fn;
    uint32_t delivery_fn;
    uint32_t disc_ack_block_fn;
    uint64_t block_start_qs;
    uint64_t block_active_end_qs;
    uint64_t block_slot_end_qs;
    uint8_t bsic;
    uint8_t tn;
    uint8_t subslot;
    uint8_t tsc;
    uint16_t arfcn;
    uint8_t l2[GSM_UA_L2_BYTES];
    uint8_t burst_bits[GSM_BTS_RELEASE_BURSTS][GSM_BTS_RELEASE_BURST_BITS];
} GsmBtsRelease;

#endif /* GSM_BTS_RELEASE_H */
