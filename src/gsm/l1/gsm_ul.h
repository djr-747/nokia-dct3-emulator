// GSM xCCH/SDCCH uplink bit decoder — pure lane collector and LAPDm seam.
//
// The physical producer supplies one immutable 114-bit lane at a time.  This
// module owns neither RF time nor a BTS response; it only joins four lanes,
// decodes GSM 05.03, and queues the resulting 23-byte LAPDm block.
#ifndef MAD2_GSM_UL_H
#define MAD2_GSM_UL_H

#include <stdint.h>

#include "gsm/l1/gsm_dl.h"

#define GSM_UL_LANES             4u
#define GSM_UL_FACCH_BURSTS      8u
#define GSM_UL_LANE_BITS       114u
#define GSM_UL_CODED_BITS      456u
#define GSM_UL_UNCODED_BITS    228u
#define GSM_UL_L2_BYTES         23u
#define GSM_UL_PENDING_BLOCKS    4u
#define GSM_UL_COMPLETED_BLOCKS  8u
#define GSM_UL_RECENT_BLOCKS     8u

enum { GSM_SCH_CODED_BITS = 78 };

/* Decode the two 39-symbol data fields in wire order. Positive soft
 * values favour zero. The ROM4 soft receiver keeps the higher predecessor
 * on a metric tie and retains the decoded bits even when parity fails.
 * Return SCH validity. */
int gsm_sch_decode_soft(const int8_t coded[GSM_SCH_CODED_BITS], uint32_t *fn, uint8_t *bsic,
                        uint8_t decoded[35]);

/* Takes 148 hard symbols. On success, optionally returns the 35 decoded
 * information and parity bits used by the receiver's report. */
int gsm_sch_decode_burst(const uint8_t burst[148], uint32_t *fn, uint8_t *bsic,
                         uint8_t decoded[35]);

typedef struct GsmTchF96Rx {
    uint64_t newest;
    uint64_t stamp[GSM_TCH_F96_BURSTS];
    int8_t soft[GSM_TCH_F96_BURSTS][GSM_TCH_F96_BURST_BITS];
} GsmTchF96Rx;

/* Supply bursts in fixed air order on an unwrapped GSM frame clock. Steal
 * bit 1 erases even symbols and bit 0 erases odd symbols. Returns one when
 * a data block is due. The RLP peer owns FCS validation. Zero-init per leg. */
int gsm_tch_f96_rx_burst(GsmTchF96Rx *rx, uint64_t air_frame,
                        const uint8_t bits[GSM_TCH_F96_BURST_BITS],
                        unsigned steal_mask, uint8_t frame[GSM_TCH_F96_INFO_BITS]);

/* Retain demodulator confidence. A NULL burst advances the air clock with
 * a full erasure, including a missing burst at a block's final boundary. */
int gsm_tch_f96_rx_soft_burst(GsmTchF96Rx *rx, uint64_t air_frame,
                             const int8_t soft[GSM_TCH_F96_BURST_BITS],
                             unsigned steal_mask,
                             uint8_t frame[GSM_TCH_F96_INFO_BITS]);

enum GsmUlSource {
    GSM_UL_SOURCE_NATIVE = 0,
    GSM_UL_SOURCE_CODED_XCCH,
    GSM_UL_SOURCE_COUNT,
};

/* Metadata which is immutable for one physical four-burst block.  The
 * producer supplies the block identity explicitly; the decoder never derives
 * it from a DSP address, opcode, descriptor, or BTS cursor. */
typedef struct GsmUlBlockMeta {
    uint32_t block_fn;
    uint32_t cfg_epoch;
    uint64_t source_seq;
    uint16_t arfcn;
    uint8_t  bsic;
    uint8_t  tn;
    uint8_t  subslot;
    uint8_t  tsc;
    uint8_t  source;
} GsmUlBlockMeta;

typedef struct GsmUlLaneMeta {
    GsmUlBlockMeta block;
    uint32_t burst_fn;
    uint8_t lane;
} GsmUlLaneMeta;

enum gsm_ul_decode_result {
    GSM_UL_DECODE_OK = 0,
    GSM_UL_DECODE_BAD_ARGUMENT = -1,
    GSM_UL_DECODE_BAD_VITERBI = -2,
    GSM_UL_DECODE_BAD_TAIL = -3,
    GSM_UL_DECODE_BAD_FIRE = -4,
};

enum gsm_ul_submit_result {
    GSM_UL_SUBMIT_ACCEPTED = 0,
    GSM_UL_SUBMIT_COMPLETE = 1,
    GSM_UL_SUBMIT_DUPLICATE = 2,
    GSM_UL_SUBMIT_DECODE_REJECT = 3,
    GSM_UL_SUBMIT_BAD_ARGUMENT = -1,
    GSM_UL_SUBMIT_METADATA_MISMATCH = -2,
    GSM_UL_SUBMIT_CONFLICT = -3,
    GSM_UL_SUBMIT_FULL = -4,
    GSM_UL_SUBMIT_QUEUE_FULL = -5,
};

enum gsm_ul_lapdm_kind {
    GSM_UL_LAPDM_UNKNOWN = 0,
    GSM_UL_LAPDM_FILL,
    GSM_UL_LAPDM_SABM,
    GSM_UL_LAPDM_DISC,
    GSM_UL_LAPDM_UA,
    GSM_UL_LAPDM_I,
    GSM_UL_LAPDM_RR,
    GSM_UL_LAPDM_UI,
};

typedef struct GsmUlLapdmInfo {
    enum gsm_ul_lapdm_kind kind;
    uint8_t sapi;
    uint8_t info_len;
} GsmUlLapdmInfo;

typedef struct GsmUlMeasurementReport {
    uint8_t rxlev_full;
    uint8_t rxlev_sub;
    uint8_t rxqual_full;
    uint8_t rxqual_sub;
    uint8_t valid;
    uint8_t ba_used;
    uint8_t dtx_used;
} GsmUlMeasurementReport;

/* One decoded physical block.  `l2` is retained even when it is not SABM;
 * the classification tells the later BTS/LAPDm owner what it received. */
typedef struct GsmUlBlock {
    GsmUlBlockMeta meta;
    uint8_t lane_mask;
    uint32_t burst_fn[GSM_UL_LANES];
    uint8_t l2[GSM_UL_L2_BYTES];
    unsigned bit_errors;
    unsigned tail_errors;
    unsigned fire_errors;
    enum gsm_ul_decode_result decode_result;
    GsmUlLapdmInfo lapdm;
} GsmUlBlock;

/* One decoded FACCH block.  FACCH uses all eight normal bursts, with bursts
 * 0..3 carrying the lower 57-bit half and bursts 4..7 carrying the upper
 * half.  Keep this separate from GsmUlBlock: a four-lane lane_mask cannot
 * honestly represent an eight-burst physical block. */
typedef struct GsmUlFacchBlock {
    uint8_t burst_mask;
    uint8_t facch_half_mask;
    uint8_t l2[GSM_UL_L2_BYTES];
    unsigned bit_errors;
    unsigned tail_errors;
    unsigned fire_errors;
    enum gsm_ul_decode_result decode_result;
    GsmUlLapdmInfo lapdm;
} GsmUlFacchBlock;

typedef struct GsmUlPendingBlock {
    uint8_t valid;
    uint8_t decoded;
    GsmUlBlockMeta meta;
    uint8_t lane_mask;
    uint32_t burst_fn[GSM_UL_LANES];
    int8_t soft[GSM_UL_LANES][GSM_UL_LANE_BITS];
    GsmUlBlock decoded_block;
} GsmUlPendingBlock;

typedef struct GsmUlRecentBlock {
    uint8_t valid;
    GsmUlBlockMeta meta;
    uint32_t burst_fn[GSM_UL_LANES];
} GsmUlRecentBlock;

typedef struct GsmUlCollector {
    GsmUlPendingBlock pending[GSM_UL_PENDING_BLOCKS];
    GsmUlBlock completed[GSM_UL_COMPLETED_BLOCKS];
    GsmUlRecentBlock recent[GSM_UL_RECENT_BLOCKS];
    GsmUlBlock last_completed;
    unsigned completed_head;
    unsigned completed_tail;
    unsigned completed_count;
    unsigned recent_next;
    uint8_t last_completed_valid;
} GsmUlCollector;

void gsm_ul_collector_init(GsmUlCollector *collector);
void gsm_ul_collector_reset(GsmUlCollector *collector);

/* Decode one complete set directly.  The lane order is [0..3], and each
 * signed soft value follows the project convention: positive favours bit 0,
 * negative favours bit 1. */
int gsm_ul_decode_lanes(const int8_t soft[GSM_UL_LANES][GSM_UL_LANE_BITS],
                        GsmUlBlock *out);

/* Decode the eight-burst FACCH diagonal.  Only the half selected by the
 * burst ordinal is consumed (burst 0..3: index low bit; burst 4..7: index
 * high bit), so callers may leave the traffic half untouched/zero. */
int gsm_ul_decode_facch(
    const int8_t soft[GSM_UL_FACCH_BURSTS][GSM_UL_LANE_BITS],
    GsmUlFacchBlock *out);

/* Convenience hard-bit adapter for fixture/RF consumers. */
int gsm_ul_decode_facch_bits(
    const uint8_t bits[GSM_UL_FACCH_BURSTS][GSM_UL_LANE_BITS],
    GsmUlFacchBlock *out);

/* Submit signed soft values from the physical lane producer. */
int gsm_ul_submit_soft(GsmUlCollector *collector, const GsmUlLaneMeta *meta,
                       const int8_t soft[GSM_UL_LANE_BITS]);

/* Convenience hard-bit adapter: bits must be unpacked 0/1. */
int gsm_ul_submit_bits(GsmUlCollector *collector, const GsmUlLaneMeta *meta,
                       const uint8_t bits[GSM_UL_LANE_BITS]);

/* Pop one valid, physical-decoded L2 block.  Returns 1 when a block was
 * returned, 0 when empty, and -1 for a null argument. */
int gsm_ul_take_block(GsmUlCollector *collector, GsmUlBlock *out);

/* Inspect the most recently completed block without consuming the completion
 * FIFO.  This is an observational seam for the RF trace; it has no effect on
 * delivery order or queue ownership. */
int gsm_ul_last_completed(const GsmUlCollector *collector, GsmUlBlock *out);

/* Classify a complete 23-byte LAPDm block without generating a response. */
int gsm_ul_classify_l2(const uint8_t l2[GSM_UL_L2_BYTES],
                       GsmUlLapdmInfo *out);

/* Recognize the RR Measurement Report carried by an uplink SACCH I-frame. */
int gsm_ul_lapdm_measurement_report(const uint8_t l2[GSM_UL_L2_BYTES]);
int gsm_ul_decode_measurement_report(const uint8_t l2[GSM_UL_L2_BYTES],
                                     GsmUlMeasurementReport *out);

#endif
