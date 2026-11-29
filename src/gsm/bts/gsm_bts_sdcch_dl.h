#ifndef GSM_BTS_SDCCH_DL_H
#define GSM_BTS_SDCCH_DL_H

#include <stdint.h>

/* Network-side SDCCH downlink block ledger (refactor Phase 9.4i). Pure
 * protocol data: stdint-only, no hardware, DSP, environment, host-I/O, or
 * global dependencies. Relocated verbatim from the handset RF state so
 * adapters and tests speak the BTS-owned type; layout is field-identical.
 * (The enclosing session State moves separately with its composite
 * dependencies; it already embeds this type.)
 *
 * One downlink block in flight: outcome counters, the scheduled frame,
 * generation guards, the assigned channel, provenance, the 23-octet L2
 * payload, and its four 148-bit burst encodings. */

/* Block geometry as local constants so this header stays self-contained
 * (SDCCH: 23-octet L2 over 4 bursts). */
#define GSM_BTS_SDCCH_DL_BURSTS 4u
#define GSM_BTS_SDCCH_DL_L2_BYTES 23u
#define GSM_BTS_SDCCH_DL_BURST_BITS 148u
#define GSM_BTS_SDCCH_DL_SOURCE_REGISTRATION 0xa0u

/* SDCCH/8 downlink block starts in the 51-multiframe.  Subslots 5..7 follow
 * the SACCH gap, so this cannot be reduced to subslot*4.  Defined by the RF
 * hub TU; read by the capture and paging paths. */
extern const uint8_t rf_sdcch8_start_mod51[8];

typedef struct GsmBtsSdcchDl {
    unsigned pending;
    unsigned air_pending;
    unsigned emitted;
    unsigned activated;
    unsigned delivered;
    unsigned missed;
    unsigned rejected;
    unsigned duplicate;
    unsigned overflow;
    unsigned invalidated;
    unsigned history_valid;
    uint64_t source_seq;
    uint32_t block_fn;
    uint64_t block_start_qs;
    uint64_t block_end_qs;
    uint32_t cfg_epoch;
    uint32_t assignment_generation;
    uint32_t native_config_epoch;
    uint16_t arfcn;
    uint8_t bsic;
    uint8_t tn;
    uint8_t subslot;
    uint8_t tsc;
    uint8_t source;
    uint8_t provenance;
    uint8_t l2[GSM_BTS_SDCCH_DL_L2_BYTES];
    uint8_t burst_bits[GSM_BTS_SDCCH_DL_BURSTS][GSM_BTS_SDCCH_DL_BURST_BITS];
} GsmBtsSdcchDl;

/* Network-side SDCCH downlink session (refactor Phase 9.4j). Relocated
 * verbatim from the handset RF state so the BTS package owns the
 * network-side session; layout is field-identical (same V-list position,
 * snapshot-transparent).
 *
 * The ledger tracks one downlink block in flight; the state pairs it with
 * the captured air waveform and validity flags. */
typedef struct GsmBtsSdcchDlState {
    GsmBtsSdcchDl pub;
    int16_t wave[GSM_BTS_SDCCH_DL_BURSTS][336][2];
    uint64_t start_qs;
    uint64_t end_qs;
    uint8_t valid;
    uint8_t air;
    /* Last-service QS guard for the downlink path (refactor Phase 9.6k,
     * relocated from the handset RF state). Same V-list position,
     * snapshot-transparent. */
    uint64_t last_qs;
    uint8_t have_qs;
} GsmBtsSdcchDlState;

#endif /* GSM_BTS_SDCCH_DL_H */
