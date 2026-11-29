/* TX-owned RF state types (refactor Phase 9B-10): transmit lanes, timing,
 * receiver snapshots, scheduler/traffic control, and trace records.
 * Extracted verbatim from gsm/radio/radio.h; the umbrella still includes
 * this header, so no consumer changes in this slice. Scalar-only. */
#ifndef GSM_RADIO_TX_H
#define GSM_RADIO_TX_H

#include <stdint.h>
#include "gsm/l1/gsm_dl.h"


#define COBBA_RF_TX_LANES        4u
#define COBBA_RF_TX_FACCH_BURSTS 8u
#define COBBA_RF_TX_LANE_WORDS   8u
#define COBBA_RF_TX_RECORDS     16u
#define COBBA_RF_TX_AIR_EVENTS  16u
#define COBBA_RF_TX_EMISSIONS   16u
#define COBBA_RF_TX_SOURCE_CODED_XCCH 0xD1u
#define COBBA_RF_TX_SOURCE_CSD_PHYSICAL 0xD2u
/* Compatibility spelling for older observer fixtures.  Coded xCCH is now a
 * normal typed producer, not a diagnostic scheduler source. */
#define COBBA_RF_TX_SOURCE_DIAGNOSTIC_CODED_XCCH COBBA_RF_TX_SOURCE_CODED_XCCH

/* Immutable BTS-owned target identity copied into each parallel FACCH
 * publication.  It is populated only after the exact SDCCH Assignment
 * Command has crossed the air, and lets later scheduler/receiver stages
 * reject an invalidated or relabelled target. */
typedef struct CobbaRfTxTargetStamp {
    uint8_t  valid;
    uint8_t  channel_type;
    uint8_t  tn;
    uint8_t  subslot;
    uint8_t  tsc;
    uint8_t  bsic;
    uint8_t  logical_channel;
    uint8_t  reserved;
    uint16_t arfcn;
    uint32_t serving_generation;
    uint32_t serving_config_epoch;
    uint32_t native_config_epoch;
    uint64_t source_seq;
    uint64_t transaction_seq;
} CobbaRfTxTargetStamp;

typedef struct CobbaRfTxLaneRecord {
    uint64_t generation;
    uint32_t config_epoch;
    /* Coded xCCH records copy the serving snapshot; native P39 records retain
     * their channel kind alongside the immutable first-write phase origin. */
    uint32_t assignment_generation;
    uint32_t assignment_config_epoch;
    uint32_t native_config_epoch;
    uint64_t host_cycle;
    uint64_t local_qs;
    uint32_t local_frame;
    uint32_t local_pos;
    /* Immutable local-to-air origin captured at native P39 first write or
     * coded xCCH publication. */
    uint32_t air_origin_qs;
    uint8_t  air_origin_valid;
    uint8_t  source_channel_type;
    uint8_t  lane;
    uint8_t  phase;
    uint8_t  p39_words;
    /* Bit 0 = resident 0x0200/H_l commit, bit 1 = 0x0400/H_u commit. */
    uint8_t  steal_mask;
    /* Zero is the legacy active-assignment stream; one is the parallel
     * pending-TCH candidate stream. */
    uint8_t  stream;
    /* Source tag for a coded xCCH record or a native data burst whose
     * stealing edge lacks a complete FACCH block identity. */
    uint8_t  reserved;
    CobbaRfTxTargetStamp target;
    uint16_t words[COBBA_RF_TX_LANE_WORDS];
} CobbaRfTxLaneRecord;


typedef struct CobbaRfTxTiming {
    uint64_t now_cycle;
    /* RF-counter providers expose both physical edges.  `frame_next` remains
     * the scheduling edge: compare for RF, wrap for CTSI. */
    uint64_t frame_next;
    uint64_t frame_wrap_cycle;
    uint64_t compare_edge_cycle;
    uint64_t frame_period_cycles;
    uint64_t timing_generation;
    /* Stable across periodic frame rolls; changes only on a handset-local
     * CTSI/SCH rephase and invalidates pending physical events. */
    uint64_t anchor_generation;
    uint32_t cycles_per_qs;
    uint32_t frame_phase_qs;
    uint16_t compare_value;
    uint8_t unified_valid;
    uint8_t phase_valid;
    uint8_t rephase;
    uint8_t compare_valid;
    uint8_t compare_armed;
} CobbaRfTxTiming;

/* Value-only view of the exact active-assignment gate used by TX service. */
typedef struct CobbaRfTxAssignmentSnapshot {
    unsigned bts_frozen;
    unsigned valid;
    unsigned locked;
    unsigned config_frozen;
    uint32_t bts_epoch;
    uint32_t generation;
    uint32_t config_epoch;
    uint32_t native_config_epoch;
    uint64_t source_seq;
    uint64_t transaction_seq;
    uint16_t arfcn;
    uint8_t bsic;
    uint8_t channel_type;
    uint8_t tn;
    uint8_t subslot;
    uint8_t tsc;
} CobbaRfTxAssignmentSnapshot;



typedef struct CobbaRfTxReceiverState {
    uint8_t valid;
    uint8_t locked;
    uint8_t config_frozen;
    uint8_t reserved;
    uint64_t master_cycle;
    uint32_t bts_phase_qs;
    uint32_t assignment_generation;
    uint32_t assignment_config_epoch;
    uint32_t assignment_native_config_epoch;
    uint16_t arfcn;
    uint8_t bsic;
    uint8_t channel_type;
    uint8_t tn;
    uint8_t subslot;
    uint8_t tsc;
} CobbaRfTxReceiverState;



enum CobbaRfTxTraceReason {
    COBBA_RF_TX_REASON_NONE = 0,
    COBBA_RF_TX_REASON_P39_OVERFLOW,
    COBBA_RF_TX_REASON_LANE_INVALID,
    COBBA_RF_TX_REASON_NO_CONFIG,
    COBBA_RF_TX_REASON_BAD_GENERATION,
    COBBA_RF_TX_REASON_BAD_TIMING,
    COBBA_RF_TX_REASON_DUPLICATE_DEADLINE,
    COBBA_RF_TX_REASON_PENDING_OVERFLOW,
    COBBA_RF_TX_REASON_LATE,
    COBBA_RF_TX_REASON_AIR_OVERFLOW,
    COBBA_RF_TX_REASON_AIR_INVALID,
    COBBA_RF_TX_REASON_RECEIVER_CONTEXT,
    COBBA_RF_TX_REASON_RECEIVER_ASSIGNMENT,
    COBBA_RF_TX_REASON_RECEIVER_TIMING,
    COBBA_RF_TX_REASON_RECEIVER_DECODE,
    COBBA_RF_TX_REASON_RECEIVER_MISSED,
    COBBA_RF_TX_REASON_COLLECTOR_POISON,
    COBBA_RF_TX_REASON_COLLECTOR_RESET,
    COBBA_RF_TX_REASON_STALE_ANCHOR,
    COBBA_RF_TX_REASON_ASSIGNMENT_UNBOUND,
    COBBA_RF_TX_REASON_ASSIGNMENT_MALFORMED,
    COBBA_RF_TX_REASON_ASSIGNMENT_MISMATCH,
    COBBA_RF_TX_REASON_ASSIGNMENT_ALREADY_BOUND,
    COBBA_RF_TX_REASON_ASSIGNMENT_STALE,
};

/* `assignment-snapshot-reject` detail bits for RECEIVER_CONTEXT only. */
enum CobbaRfTxReceiverContextDetail {
    COBBA_RF_TX_RECEIVER_CONTEXT_BTS_ON = 1u << 0,
    COBBA_RF_TX_RECEIVER_CONTEXT_BTS_FROZEN = 1u << 2,
    COBBA_RF_TX_RECEIVER_CONTEXT_ASSIGNMENT_VALID = 1u << 3,
    COBBA_RF_TX_RECEIVER_CONTEXT_ASSIGNMENT_LOCKED = 1u << 4,
    COBBA_RF_TX_RECEIVER_CONTEXT_ASSIGNMENT_CONFIG_FROZEN = 1u << 5,
};

enum CobbaRfTxTraceEvent {
    COBBA_RF_TX_EVENT_NONE = 0,
    COBBA_RF_TX_EVENT_P39_ARM,
    COBBA_RF_TX_EVENT_LANE_PUBLISH,
    COBBA_RF_TX_EVENT_LANE_POP,
    COBBA_RF_TX_EVENT_SCHEDULE_ACCEPT,
    COBBA_RF_TX_EVENT_SCHEDULE_REJECT,
    COBBA_RF_TX_EVENT_AIR_ENQUEUE,
    COBBA_RF_TX_EVENT_BTS_CONSUME,
    COBBA_RF_TX_EVENT_BTS_REJECT,
    COBBA_RF_TX_EVENT_BTS_DECODE,
    COBBA_RF_TX_EVENT_DATA_CALLBACK,
    COBBA_RF_TX_EVENT_COLLECTOR_POISON,
    COBBA_RF_TX_EVENT_COLLECTOR_RESET,
    COBBA_RF_TX_EVENT_ASSIGNMENT_ACTIVE,
    COBBA_RF_TX_EVENT_ASSIGNMENT_BIND,
    COBBA_RF_TX_EVENT_ASSIGNMENT_INVALIDATE,
    COBBA_RF_TX_EVENT_ASSIGNMENT_SNAPSHOT_REJECT,
    /* Trace-only address-level collector write; never changes serialized
     * bridge state and is bounded by DSP54_RF_TX_TRACE_MAX. */
    COBBA_RF_TX_EVENT_COLLECTOR_WRITE,
    COBBA_RF_TX_EVENT_CIPHER_RX,
};

/* Observer-only reasons for a coded xCCH candidate or publication being
 * dropped.  These are deliberately separate from scheduler policy reasons:
 * the DSP candidate path must remain a transparent producer when tracing is
 * disabled. */
enum CobbaRfTxCodedDropKind {
    COBBA_RF_TX_CODED_DROP_CANDIDATE = 1,
    COBBA_RF_TX_CODED_DROP_PUBLISH = 2,
    COBBA_RF_TX_CODED_DROP_POST_PUBLISH_COMMIT = 3,
};

enum CobbaRfTxCodedDropReason {
    COBBA_RF_TX_CODED_DROP_OWNER = 1,
    COBBA_RF_TX_CODED_DROP_LANES,
    COBBA_RF_TX_CODED_DROP_GENERATION,
    COBBA_RF_TX_CODED_DROP_ASSIGNMENT_GENERATION,
    COBBA_RF_TX_CODED_DROP_ASSIGNMENT_CONFIG,
    COBBA_RF_TX_CODED_DROP_STAMP,
    COBBA_RF_TX_CODED_DROP_AIR_ORIGIN,
    COBBA_RF_TX_CODED_DROP_BTS_UNFROZEN,
    COBBA_RF_TX_CODED_DROP_ASSIGNMENT_MISSING,
    COBBA_RF_TX_CODED_DROP_ASSIGNMENT_INVALID,
    COBBA_RF_TX_CODED_DROP_ASSIGNMENT_UNLOCKED,
    COBBA_RF_TX_CODED_DROP_ASSIGNMENT_CONFIG_UNFROZEN,
    COBBA_RF_TX_CODED_DROP_ASSIGNMENT_GENERATION_ZERO,
    COBBA_RF_TX_CODED_DROP_ASSIGNMENT_CONFIG_ZERO,
    COBBA_RF_TX_CODED_DROP_ASSIGNMENT_EPOCH,
    COBBA_RF_TX_CODED_DROP_ASSIGNMENT_TYPE,
    COBBA_RF_TX_CODED_DROP_QUEUE_FULL,
    COBBA_RF_TX_CODED_DROP_DUPLICATE,
    COBBA_RF_TX_CODED_DROP_LANE_BIT,
    COBBA_RF_TX_CODED_DROP_LANES_NOT_READY,
    COBBA_RF_TX_CODED_DROP_POST_PUBLISH_COMMIT_FAILURE,
};

typedef struct CobbaRfTxCodedDrop {
    unsigned kind;
    unsigned reason;
    uint64_t generation;
    uint32_t requested_assignment_generation;
    uint32_t requested_config_epoch;
    uint32_t requested_native_config_epoch;
    uint32_t assignment_generation;
    uint32_t assignment_config_epoch;
    uint32_t assignment_native_config_epoch;
    uint32_t bts_epoch;
    uint32_t air_origin_qs;
    unsigned bts_frozen;
    unsigned assignment_valid;
    unsigned assignment_locked;
    unsigned assignment_config_frozen;
    unsigned assignment_channel_type;
    unsigned stamp_valid;
    unsigned stamp_air_origin_valid;
    unsigned peek_status;
    unsigned published_count;
    uint64_t cycle;
} CobbaRfTxCodedDrop;

typedef struct CobbaRfTxBridgeStats {
    uint64_t scheduled;
    uint64_t emitted;
    uint64_t missed;
    uint64_t config_rejected;
    uint64_t receiver_rejected;
    uint64_t timing_rejected;
    uint64_t overflow;
    uint64_t last_deadline;
    uint64_t last_source_seq;
    uint64_t pending;
    uint64_t air_pending;
    uint64_t air_queued;
    uint64_t air_received;
    uint64_t next_deadline;
    /* Boundary counters used by the native transaction ledger.  The legacy
     * counters above remain intact for existing callers. */
    uint64_t p39_arms;
    uint64_t lane_published;
    uint64_t lane_popped;
    uint64_t schedule_accepted;
    uint64_t schedule_rejected;
    uint64_t air_enqueued;
    uint64_t bts_consumed;
    uint64_t bts_rejected;
    uint64_t bts_decoded;
    uint64_t measurement_reports;
    uint8_t last_measurement_rxlev_full;
    uint8_t last_measurement_rxlev_sub;
    uint8_t last_measurement_rxqual_full;
    uint8_t last_measurement_rxqual_sub;
    uint8_t last_measurement_valid;
    /* Receiver-snapshot attempts count every call which had an air event to
     * inspect.  `receiver_snapshot_rejects` also counts every rejection even
     * when identical diagnostic lines are coalesced; the final counter makes
     * those suppressed repeats queryable without spending trace quota. */
    uint64_t receiver_snapshot_attempts;
    uint64_t receiver_snapshot_rejects;
    uint64_t receiver_snapshot_coalesced;
    uint64_t trace_events;
    uint64_t last_generation;
    uint64_t last_cycle;
    uint64_t data_write_callbacks;
    uint64_t collector_poisoned;
    uint64_t collector_resets;
    uint64_t collector_last_generation;
    uint16_t collector_last_address;
    uint8_t collector_last_stage;
    uint8_t collector_last_event;
    uint8_t collector_last_reason;
    uint16_t last_address;
    uint8_t last_stage;
    uint8_t last_lane;
    uint8_t last_event;
    uint8_t last_reason;
    int last_result;
} CobbaRfTxBridgeStats;


typedef struct {
    CobbaRfTxLaneRecord record;
    uint64_t deadline_cycle;
    uint64_t timing_generation;
    uint64_t anchor_generation;
    uint32_t cycles_per_qs;
} CobbaRfTxPending;

enum {
    COBBA_RF_TX_TRAFFIC_SACCH = 0,
    COBBA_RF_TX_TRAFFIC_FACCH,
    COBBA_RF_TX_TRAFFIC_STREAMS
};


enum {
    COBBA_RF_TX_FORMAT_UNKNOWN = 0,
    COBBA_RF_TX_FORMAT_XCCH4,
    COBBA_RF_TX_FORMAT_FACCH8,
};


enum {
    COBBA_RF_TX_PHASE_OVERLAP = 0x80u,
    COBBA_RF_TX_PHASE_DELTA_MASK = 0x7fu,
};


typedef struct {
    unsigned on;
    unsigned wave_ready;
    /* Sticky per-instance override set by explicit lifecycle disable.  The
     * radio composition edge may auto-arm a frozen traffic assignment, but
     * must not undo that override until an explicit enable is requested. */
    unsigned explicit_disable;
    unsigned tsc;
    int16_t wave[4][336][2];
    /* Codec block whose odd diagonal half is carried by the next physical
     * four-burst group.  GSM TCH/FS interleaving is stateful across groups:
     * each group combines rows [4..7] from this predecessor with rows [0..3]
     * from the newly selected block.  The first block is paired with the
     * canonical silence frame. */
    uint8_t previous_codec[33];
    unsigned previous_valid;
    /* Traffic-burst speech-frame group the current waves encode, or UINT32_MAX
     * when unknown.  SACCH holes (FN12/FN25) do not advance this group. */
    uint32_t fr_group;
    uint32_t data_idle_generation;
    GsmTchF96Tx data_tx;
    uint8_t data_pending[GSM_TCH_F96_INFO_BITS];
    /* Clear interleaved payload for the current speech or data group.
     * Ciphered traffic uses a fresh stream for each physical frame. */
    uint8_t data_bits[GSM_TCH_F96_GROUP_BURSTS][GSM_TCH_F96_BURST_BITS];
    int16_t cipher_wave[336][2];
    uint64_t cipher_wave_frame;
    uint32_t cipher_wave_generation;
    uint8_t data_queued;
    uint8_t data_dynamic;
} CobbaRfTchFill;


typedef struct {
    CobbaRfTxLaneRecord record;
    uint64_t start_cycle;
    uint64_t end_cycle;
    uint64_t timing_generation;
    uint64_t anchor_generation;
    uint32_t cycles_per_qs;
} CobbaRfTxAirEvent;

/* Passive history of accepted handset RF-power intervals.  This is an
 * observation of physical uplink scheduling: consumers may render effects
 * from it, but it never feeds back into GSM timing or receiver decisions. */
typedef struct {
    uint64_t sequence;
    uint64_t start_cycle;
    uint64_t end_cycle;
    uint8_t lane;
    uint8_t steal_mask;
} CobbaRfTxEmission;

typedef struct {
    CobbaRfTxEmission events[COBBA_RF_TX_EMISSIONS];
    uint64_t next_sequence;
    unsigned head;
    unsigned count;
} CobbaRfTxEmissionLedger;

typedef struct {
    uint64_t host_cycle;
    uint64_t local_qs;
    uint32_t local_frame;
    uint32_t local_pos;
    uint32_t air_origin_qs;
    uint8_t air_origin_valid;
    uint8_t valid;
} CobbaRfTxCandidateStamp;

typedef struct {
    uint16_t shadow[COBBA_RF_TX_LANE_WORDS];
    uint8_t  shadow_valid[COBBA_RF_TX_LANE_WORDS];
    uint16_t candidate[COBBA_RF_TX_LANE_WORDS];
    uint16_t ready_old;
    unsigned stage;
    unsigned stage_index;
    /* Block shape selected by the first physical stealing-bit commit.
     * This replaces the formerly-unused prefix_index without changing the
     * serialized collector layout; existing snapshots contain zero here. */
    unsigned format;
    unsigned lane_count;
    uint64_t generation;
    uint32_t config_epoch;
    /* Native P39 arms keep one ordinary four-lane block alive across the
     * four independent 12-word transactions. */
    uint8_t  p39_block_start_valid;
    uint8_t  p39_block_channel_type;
    uint16_t p39_block_start_pos;
    uint32_t p39_block_start_frame;
    uint32_t p39_block_start_origin_qs;
    uint64_t p39_block_start_local_qs;
    uint32_t p39_block_assignment_generation;
    uint32_t p39_block_assignment_config_epoch;
    uint32_t p39_block_native_config_epoch;
    CobbaRfTxLaneRecord published[COBBA_RF_TX_RECORDS];
    unsigned published_head;
    unsigned published_count;
    unsigned overflow;
    int      armed;
    int      poisoned;
    /* Loose-pass mode (BTS-side tolerance, traffic-gated): a benign
     * deviation from the strict two-pass/repack ritual freezes the stage
     * machine and bags words by address instead of poisoning.  Full bags
     * publish at the next 0x028B boundary.  Cleared per P39 arm epoch. */
    uint8_t  loose;
    /* Previous loose-lane host cycle: the DSP dumps consecutive passes
     * within one frame, but the air interface carries one burst per frame.
     * Spacing restamped hosts by whole frames serializes the block. */
    uint64_t loose_prev_host;
    /* ROM6 shares its hardware-consumed TX aperture with an ascending
     * receive-sample DMA sweep.  While the strict TX ritual is idle, retain
     * the exact next address so that a complete 0x0284..0x028B sweep updates
     * the resident-word shadow without becoming a transmitted burst. */
    uint16_t shared_rx_next;
} CobbaRfTxLaneCollector;

typedef struct {
    uint64_t generation;
    uint32_t config_epoch;
    uint8_t next_lane;
    uint8_t valid;
} CobbaRfTxLogicalBlock;

/* The pending-TCH FACCH stream shares the handset's eight DARAM words with
 * ordinary P39 traffic, but it must not share the ordinary collector's
 * timing/poison state.  Keep a complete, target-local transaction here. */
typedef struct {
    uint16_t shadow[COBBA_RF_TX_LANE_WORDS];
    uint8_t shadow_valid[COBBA_RF_TX_LANE_WORDS];
    uint16_t candidate[COBBA_RF_TX_LANE_WORDS];
    uint16_t ready_old;
    unsigned stage;
    unsigned stage_index;
    unsigned lane_count;
    uint64_t generation;
    uint8_t poisoned;
    uint8_t block_start_valid;
    uint16_t block_start_pos;
    uint32_t block_start_frame;
    uint32_t block_start_origin_qs;
    uint64_t block_start_local_qs;
    CobbaRfTxCandidateStamp stamp;
} CobbaRfTxTargetP39Collector;

/* Target publications have an independent FIFO and FACCH collector.  The
 * target-local P39 mirror is fed at the same DARAM edge, while only complete
 * stealing-bit commits enter this queue. */
typedef struct {
    CobbaRfTxLaneRecord published[COBBA_RF_TX_RECORDS];
    unsigned published_head;
    unsigned published_count;
    unsigned overflow;
    CobbaRfTxLogicalBlock collect;
    CobbaRfTxTargetStamp target;
    CobbaRfTxTargetP39Collector p39;
} CobbaRfTxTargetLaneCollector;

typedef struct {
    CobbaRfTxPending pending[COBBA_RF_TX_RECORDS];
    unsigned count;
    uint64_t last_service_cycle;
    uint64_t last_generation;
    uint64_t last_timing_generation;
    uint64_t last_anchor_generation;
    uint64_t last_receive_cycle;
    uint64_t last_deadline;
    uint8_t last_lane;
    uint8_t have_last_service;
    uint8_t have_generation;
    uint8_t have_timing;
    uint8_t have_receive_cycle;
    uint8_t snapshot_reject_valid;
    uint8_t snapshot_reject_reason;
    uint64_t snapshot_reject_generation;
    uint64_t snapshot_reject_config_generation;
    uint64_t snapshot_reject_value;
    CobbaRfTxBridgeStats stats;
} CobbaRfTxScheduler;

/* BTS-owned candidate state stays grouped with TX types; the aggregate only
 * carries one target slot beside the legacy serving scheduler. */
typedef struct {
    CobbaRfTxScheduler scheduler;
    CobbaRfTxTargetLaneCollector lanes;
    CobbaRfTxLogicalBlock schedule;
} CobbaRfTxTargetState;

typedef struct {
    CobbaRfTxLogicalBlock collect[COBBA_RF_TX_TRAFFIC_STREAMS];
    CobbaRfTxLogicalBlock schedule[COBBA_RF_TX_TRAFFIC_STREAMS];
    uint64_t pending_generation;
    uint32_t pending_config_epoch;
    uint8_t pending_valid;
} CobbaRfTxTrafficControl;

typedef struct {
    int tx_on;
    int ua_on;
    int ua_vector_on;
    unsigned tx_max_events;
    unsigned ua_vector_max_windows_arg;
} RfTxTraceCfg;

#endif
