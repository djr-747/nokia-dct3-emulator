#ifndef GSM_BTS_FACCH_DL_H
#define GSM_BTS_FACCH_DL_H

#include <stdint.h>

/* Network-side FACCH downlink block ledger (refactor Phase 9.4k). Pure
 * protocol data: stdint-only, no hardware, DSP, environment, host-I/O, or
 * global dependencies. Relocated verbatim from the handset RF state so
 * adapters and tests speak the BTS-owned type; layout is field-identical.
 * (The enclosing session State moves separately with its composite
 * dependencies; it already embeds this type.)
 *
 * One downlink block in flight: outcome counters, the scheduled frame,
 * generation guards, the assigned channel, provenance, the stealing mask,
 * the 23-octet L2 payload, and its eight 148-bit burst encodings. */

/* Block geometry as local constants so this header stays self-contained
 * (FACCH: 23-octet L2 over 8 bursts). */
#define GSM_BTS_FACCH_DL_BURSTS 8u
#define GSM_BTS_FACCH_DL_L2_BYTES 23u
#define GSM_BTS_FACCH_DL_BURST_BITS 148u

typedef struct GsmBtsFacchDl {
    unsigned pending;
    unsigned air_pending;
    unsigned emitted;
    unsigned delivered;
    unsigned request_count;
    unsigned duplicate_count;
    unsigned rejected_count;
    unsigned invalidated_count;
    unsigned missed_count;
    unsigned history_valid;
    uint64_t seq;
    /* Uplink producer identity.  For target FACCH-UA this pair is copied
     * from the immutable BTS target cookie; legacy producers leave the
     * transaction member zero.  Both fields travel through facch_done_ring. */
    uint64_t source_seq;
    uint64_t transaction_seq;
    uint32_t cfg_epoch;
    uint32_t assignment_generation;
    uint32_t native_config_epoch;
    uint32_t uplink_block_fn;
    uint32_t block_fn;
    uint32_t delivery_fn;
    uint64_t block_start_qs;
    uint64_t block_active_end_qs;
    uint64_t capture_deadline_qs;
    uint16_t arfcn;
    uint8_t bsic;
    uint8_t channel_type;
    uint8_t tn;
    uint8_t subslot;
    uint8_t tsc;
    uint8_t source;
    uint8_t provenance;
    uint8_t steal_mask;
    uint32_t burst_fn[GSM_BTS_FACCH_DL_BURSTS];
    uint8_t l2[GSM_BTS_FACCH_DL_L2_BYTES];
    uint8_t burst_bits[GSM_BTS_FACCH_DL_BURSTS][GSM_BTS_FACCH_DL_BURST_BITS];
} GsmBtsFacchDl;

/* Network-side FACCH downlink session (refactor Phase 9.4l). Relocated
 * verbatim from the handset RF state so the BTS package owns the
 * network-side session; layout is field-identical (same V-list position,
 * snapshot-transparent).
 *
 * The ledger tracks one downlink block in flight and its delivered
 * history; the state pairs both with the captured air waveforms and
 * validity flags. */
typedef struct GsmBtsFacchDlState {
    GsmBtsFacchDl pub;
    GsmBtsFacchDl history;
    int16_t wave[GSM_BTS_FACCH_DL_BURSTS][336][2];
    int16_t history_wave[GSM_BTS_FACCH_DL_BURSTS][336][2];
    uint8_t valid;
    uint8_t wave_valid;
    uint8_t history_wave_valid;
    uint8_t trace_burst_mask;
    uint8_t data_mix_mask;
} GsmBtsFacchDlState;

#endif /* GSM_BTS_FACCH_DL_H */
