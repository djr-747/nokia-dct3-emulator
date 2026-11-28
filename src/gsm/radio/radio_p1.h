/* P1 observation-stream state types (refactor Phase 9B-14): the event,
 * queue, cursor, and observer-config records owned by the normalized P1
 * stream. Extracted verbatim from gsm/radio/radio.h; the umbrella still
 * includes this header, so no consumer changes in this slice. */
#ifndef GSM_RADIO_P1_H
#define GSM_RADIO_P1_H

#include <stdint.h>
#include "gsm/l1/gsm_ul.h"
#include "gsm/bts/gsm_bts_rx_assignment.h"
#include "gsm/radio/radio_tx.h"

typedef enum {
    COBBA_RF_P1_PAGE = 1, COBBA_RF_P1_RACH, COBBA_RF_P1_AGCH,
    COBBA_RF_P1_ASSIGNMENT,
    /* One immutable decoded SAPI-0 uplink block (SABM/I/RR/etc.).  The
     * historical SABM spelling is an ABI/source-compatible alias: SABM is
     * delivered as this same typed event, never as a duplicate event. */
    COBBA_RF_P1_UL_BLOCK,
    COBBA_RF_P1_UL_SABM = COBBA_RF_P1_UL_BLOCK,
    COBBA_RF_P1_UA,
    /* One immutable traffic downlink whose complete eight-burst waveform was
     * consumed by the handset DSP.  `ul.l2` is the normalized LAPDm payload;
     * the UL spelling is retained only to avoid resizing the v3 event record. */
    COBBA_RF_P1_FACCH_DL,
    /* Generic continuing dedicated-channel RF block service marker: the DSP
     * block clock serviced one more block under the frozen traffic descriptor
     * family.  This carries no L2 content and no call policy; consumers join
     * it to their own frozen-tuple state by identity alone. */
    COBBA_RF_P1_TRAFFIC_SVC,
    /* One immutable dedicated-mode downlink SACCH block whose complete
     * four-burst waveform was consumed by the handset DSP.  `ul.l2` is the
     * normalized LAPDm payload; the UL spelling is retained only to avoid
     * resizing the v3 event record. */
    COBBA_RF_P1_SACCH_DL
} CobbaRfP1EventType;
typedef struct CobbaRfP1Event {
    CobbaRfP1EventType type;
    uint64_t sequence;
    uint8_t valid;
    uint8_t decoded;
    uint32_t assignment_generation, config_epoch, native_config_epoch;
    uint8_t assignment_valid, config_valid, native_config_valid;
    uint16_t arfcn; uint8_t bsic, channel_type, tn, subslot, tsc;
    uint8_t arfcn_valid, bsic_valid, channel_type_valid;
    uint8_t tn_valid, subslot_valid, tsc_valid;
    uint32_t block_fn, delivery_fn;
    uint64_t timing_qs;
    /* Target-TCH events retain the serving assignment_generation for native
     * RF tuple checks and carry this distinct BTS-owned identity for the MO
     * protocol join.  Legacy events leave it zero. */
    uint32_t target_generation;
    GsmUlBlock ul;
    /* Target-TCH P1 events carry the BTS ledger cookie explicitly.  Legacy
     * events leave these fields zero; target assignment, UL SABM, and its
     * completed FACCH-UA share the same delivered source/transaction pair. */
    uint64_t source_seq, transaction_seq;
} CobbaRfP1Event;



enum CobbaRfSynthPath {
    COBBA_RF_SYNTH_PATH_UNKNOWN = 0,
    COBBA_RF_SYNTH_PATH_RX,
    COBBA_RF_SYNTH_PATH_TX,
};


#define COBBA_RF_P1_UL_QUEUE 8u

typedef struct {
    GsmUlBlock block;
    GsmBtsRxAssignment assignment;
} CobbaRfP1UlRecord;



#define RF_SYNTH_QUEUE_TAGS 16u

typedef struct {
    uint16_t pair_addr;
    uint8_t path;
    uint8_t valid;
} CobbaRfSynthQueueTag;



typedef struct {
    CobbaRfP1UlRecord records[COBBA_RF_P1_UL_QUEUE];
    unsigned head, count, overflow, poisoned;
} CobbaRfP1UlQueue;

typedef struct {
    int valid;
    int log_on;
    int xcchmap_on;
    int bcch_trace_window_on;
    uint32_t bcch_trace_window_lo, bcch_trace_window_hi;
    int servetrace_on;
    uint32_t servetrace_lo, servetrace_hi;
    int reentrytrace_on;
    uint32_t reentrytrace_lo[2], reentrytrace_hi[2];
} CobbaRfObserverCfg;

typedef struct {
    /* `facch_ua` reuses the dormant v3 `assignment` cursor slot.  Its type
     * and position deliberately remain unchanged so registered-idle v3/v4
     * snapshot prefixes keep their exact binary layout. */
    uint64_t page, rach, agch, facch_ua, ua, ul, emit_seq;
    uint64_t traffic_svc, sacch_dl;
    /* Assignment generation alone is not a sufficient cursor: native AGCH
     * delivery first exposes the frozen assignment with native epoch zero,
     * then the matching handset op02 binds that same generation in place.
     * Remember the epoch too so the bind is observable exactly once. */
    uint32_t assignment_generation;
    uint32_t assignment_native_config_epoch;
    uint8_t target_pending;
    uint8_t target_generation_announced;
    CobbaRfTxTargetStamp target_stamp;
    GsmUlBlock target_block;
    unsigned poisoned;
    /* Loss acknowledgements for the immutable BTS completion queues.  These
     * survive acquisition reset and move only when a provisioning baseline
     * explicitly fences the consumer. */
    uint64_t page_done_dropped_seen;
    uint64_t agch_done_dropped_seen;
    uint64_t facch_done_dropped_seen;
} CobbaRfP1Stream;


typedef struct {
    CobbaRfSynthQueueTag tag[RF_SYNTH_QUEUE_TAGS];
    uint16_t pending_addr;
    uint16_t tx_arfcn;
    uint8_t builder_path;
    uint8_t pending_path;
    uint8_t next_tag;
    uint8_t tx_valid;
} CobbaRfSynthProvenance;

#endif
