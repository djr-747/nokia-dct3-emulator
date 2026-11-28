#ifndef GSM_BTS_SACCH_DL_H
#define GSM_BTS_SACCH_DL_H

#include <stdint.h>

/* Network-side SACCH downlink session (refactor Phase 9.4h). Pure protocol
 * data: stdint-only, no hardware, DSP, environment, host-I/O, or global
 * dependencies. Relocated verbatim from the handset RF state so the BTS
 * package owns network-side session state; layout is field-identical
 * (same V-list position, snapshot-transparent).
 *
 * The ledger tracks one downlink block in flight; the state pairs it with
 * the captured air waveform and validity flags. */

/* Block geometry as local constants so this header stays self-contained
 * (SACCH: 23-octet L2 over 4 bursts). */
#define GSM_BTS_SACCH_DL_BURSTS 4u
#define GSM_BTS_SACCH_DL_L2_BYTES 23u

typedef struct GsmBtsSacchDl {
    unsigned pending, air_pending, delivered;
    unsigned request_count, duplicate_count, rejected_count;
    unsigned invalidated_count, missed_count, emitted;
    unsigned sampled_burst_mask;
    uint64_t seq, source_seq;
    uint32_t assignment_generation, cfg_epoch, native_config_epoch;
    uint32_t uplink_block_fn, block_fn;
    uint32_t burst_fn[GSM_BTS_SACCH_DL_BURSTS];
    uint64_t burst_qs[GSM_BTS_SACCH_DL_BURSTS];
    uint64_t block_start_qs, capture_deadline_qs;
    uint16_t arfcn;
    uint8_t bsic, channel_type, tn, subslot, tsc;
    uint8_t source, provenance;
    uint8_t l2[GSM_BTS_SACCH_DL_L2_BYTES];
} GsmBtsSacchDl;

typedef struct GsmBtsSacchDlState {
    GsmBtsSacchDl pub;
    int16_t wave[GSM_BTS_SACCH_DL_BURSTS][336][2];
    unsigned valid;
    unsigned wave_valid;
} GsmBtsSacchDlState;

#endif /* GSM_BTS_SACCH_DL_H */
