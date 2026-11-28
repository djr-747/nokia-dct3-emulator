#ifndef GSM_BTS_UA_H
#define GSM_BTS_UA_H

#include <stdint.h>

#include "gsm/l2/gsm_ua.h"

/* Network-side UA (unnumbered acknowledgement) session ledger (refactor
 * Phase 9.4f). Pure protocol data: stdint-only, no hardware, DSP,
 * environment, host-I/O, or global dependencies. Relocated verbatim from
 * the handset RF state so the BTS package owns network-side session state;
 * layout is field-identical (this family is not snapshotted).
 *
 * One UA transaction in flight: outcome counters, issue and provenance
 * generations, the scheduled blocks, the assigned channel, the L2 payload,
 * and its four 148-bit burst encodings. */

/* Burst geometry as local constants so this header stays self-contained
 * (values match the GSM burst: 4 x 148, cf. the AGCH burst constants). */
#define GSM_BTS_UA_BURSTS 4u
#define GSM_BTS_UA_BURST_BITS 148u

typedef struct GsmBtsUa {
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
    uint8_t burst_bits[GSM_BTS_UA_BURSTS][GSM_BTS_UA_BURST_BITS];
} GsmBtsUa;

#endif /* GSM_BTS_UA_H */
