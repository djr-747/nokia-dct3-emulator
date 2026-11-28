#ifndef GSM_BTS_LU_ACCEPT_H
#define GSM_BTS_LU_ACCEPT_H

#include <stdint.h>

#include "gsm/l2/gsm_ua.h"

/* Network-side location-update-accept session ledger (refactor Phase 9.4d).
 * Pure protocol data: stdint-only, no hardware, DSP, environment, host-I/O,
 * or global dependencies. Relocated verbatim from the handset RF state so
 * the BTS package owns network-side session state; layout is field-identical
 * to preserve the snapshot byte stream (same V-list position).
 *
 * One LU-accept transaction in flight: outcome counters, issue and
 * provenance generations, the scheduled blocks, the assigned channel, the
 * L2 payload, and its four 148-bit burst encodings. */

/* Burst geometry as local constants so this header stays self-contained
 * (values match the GSM burst: 4 x 148, cf. the AGCH burst constants). */
#define GSM_BTS_LU_ACCEPT_BURSTS 4u
#define GSM_BTS_LU_ACCEPT_BURST_BITS 148u

typedef struct GsmBtsLuAccept {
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
    uint32_t ua_block_fn;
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
    uint8_t burst_bits[GSM_BTS_LU_ACCEPT_BURSTS][GSM_BTS_LU_ACCEPT_BURST_BITS];
} GsmBtsLuAccept;

/* Read on the BTS execution owner. A delivered LU remains current after
 * dedicated-channel release; only its delivery history and cell epoch
 * determine readiness. No radio service or ledger copy is needed. */
static inline int gsm_bts_lu_accept_current(const GsmBtsLuAccept *lu,
                                           uint32_t config_epoch)
{
    return lu && config_epoch != 0u && lu->delivered != 0u &&
           lu->history_valid != 0u && lu->seq != 0u &&
           lu->source_seq != 0u && lu->cfg_epoch == config_epoch;
}

#endif /* GSM_BTS_LU_ACCEPT_H */
