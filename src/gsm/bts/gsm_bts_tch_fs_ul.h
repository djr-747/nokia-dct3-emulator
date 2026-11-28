#ifndef GSM_BTS_TCH_FS_UL_H
#define GSM_BTS_TCH_FS_UL_H

#include <stdint.h>

#include "gsm/l1/gsm_dl.h"

/* Uplink GSM-FR speech observation (refactor Phase 9.4p). Pure protocol
 * data: BTS-owned UL speech frames plus stdint-only queue bookkeeping.
 * Relocated verbatim from the handset RF state; layout is
 * field-identical.
 *
 * Observer-only GSM-FR frames reconstructed by the BTS from consecutive
 * groups of four physical non-stolen TCH/F bursts. The eight FNs preserve
 * the exact diagonal: [0..3] supplied rows 0..3, [4..7] supplied rows
 * 4..7. Slow observers lose their oldest record; this ring cannot
 * backpressure RF. Transient across snapshot boundaries (never
 * serialized). */

/* Queue depth as a local constant so this header stays self-contained. */
#define GSM_BTS_TCH_FS_UL_QUEUE 8u

typedef struct GsmBtsTchFsUlFrame {
    uint64_t seq;
    uint64_t source_generation;
    uint32_t config_epoch; /* BTS receiver configuration, not source-lane era */
    uint32_t assignment_generation;
    uint32_t native_config_epoch;
    uint32_t burst_fn[GSM_TCH_FS_BURSTS];
    uint16_t arfcn;
    uint8_t bsic;
    uint8_t tn;
    uint8_t subslot;
    uint8_t tsc;
    uint8_t codec[GSM_TCH_FS_CODEC_BYTES];
    GsmTchFsDecodeStats decode;
} GsmBtsTchFsUlFrame;

typedef struct GsmBtsTchFsUl {
    GsmBtsTchFsUlFrame frames[GSM_BTS_TCH_FS_UL_QUEUE];
    unsigned head;
    unsigned count;
    unsigned overflow;
    uint64_t next_seq;
} GsmBtsTchFsUl;

#endif /* GSM_BTS_TCH_FS_UL_H */
