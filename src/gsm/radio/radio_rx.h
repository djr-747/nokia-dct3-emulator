/* RX-owned RF state types (refactor Phase 9B-11): receiver-side channel
 * records (native channel, FACCH-RX, TCH-FS groups) consumed on narrowed
 * call tuples. Extracted verbatim from gsm/radio/radio.h; the umbrella
 * still includes this header, so no consumer changes in this slice. */
#ifndef GSM_RADIO_RX_H
#define GSM_RADIO_RX_H

#include <stdint.h>
#include "gsm/l1/gsm_ul.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/radio/radio_tx.h"

typedef struct CobbaRfNativeChannelState {
    uint32_t generation;
    uint8_t valid;
    uint8_t channel_type;
    uint8_t tn;
    uint8_t subslot;
    uint8_t tsc_valid;
    uint8_t arfcn_valid;
    uint8_t logical_channel;
    uint8_t reserved;
    uint16_t arfcn;
} CobbaRfNativeChannelState;

/* Typed MDI CHANNEL_CONFIGURE projection.  The MDI transport owns framing;
 * the radio model receives only the immutable channel identity that was
 * accepted at the producer-tail seam. */
typedef struct CobbaRfNativeChannelConfig {
    uint8_t logical_channel;
    uint8_t channel_type;
    uint8_t tn;
    uint8_t subslot;
    uint16_t arfcn;
} CobbaRfNativeChannelConfig;


typedef struct {
    uint8_t valid;
    uint8_t burst_mask;
    uint8_t steal_mask;
    uint8_t completed_valid;
    uint64_t source_generation;
    uint64_t anchor_generation;
    uint32_t assignment_generation;
    uint32_t assignment_config_epoch;
    uint32_t assignment_native_config_epoch;
    uint32_t cycles_per_qs;
    GsmUlBlockMeta meta;
    uint32_t burst_fn[GSM_UL_FACCH_BURSTS];
    uint8_t bits[GSM_UL_FACCH_BURSTS][GSM_UL_LANE_BITS];
    GsmUlBlock completed;
} CobbaRfFacchRxState;

typedef struct {
    uint32_t generation;
    uint8_t valid;
    uint8_t channel_type;
    uint8_t tn;
    uint8_t subslot;
    uint8_t tsc_valid;
    uint8_t arfcn_valid;
} CobbaRfNativeChannel;

typedef struct {
    uint16_t arfcn;
    uint8_t logical_channel;
    uint8_t arfcn_valid;
} CobbaRfNativeChannelExt;


typedef struct {
    uint8_t valid;
    uint8_t burst_mask;
    uint8_t stolen_halves;
    uint8_t coded_traffic;
    uint64_t generation;
    uint32_t config_epoch;
    uint32_t assignment_generation;
    uint32_t native_config_epoch;
    uint16_t arfcn;
    uint8_t bsic;
    uint8_t tn;
    uint8_t subslot;
    uint8_t tsc;
    uint32_t burst_fn[COBBA_RF_TX_LANES];
    uint8_t bits[COBBA_RF_TX_LANES][GSM_TCH_FS_BURST_BITS];
} CobbaRfTchFsRxGroup;

/* Receive continuity follows the radio through snapshots and retunes. */
typedef struct {
    int armed;
    uint16_t arfcn;
    uint8_t bts_source;
    uint8_t measuring; /* Temporary PLL excursion, including the first sample back. */
    uint32_t bts_epoch;
    uint32_t phase_qs;
    uint32_t rpf;
} CobbaRfRetuneAnchor;

typedef struct {
    uint16_t carrier;
    uint32_t streak;
    uint32_t other_run;
    uint32_t last_fn;
} CobbaRfDwellHoldover;

typedef struct {
    uint16_t carrier;
    uint32_t first_fn;
    uint32_t hold_start_streak;
    uint32_t hold_idx;
    uint8_t armed;
    uint8_t active;
} CobbaRfBcchHold;

typedef struct {
    uint32_t fn;
    uint32_t pos;
    uint32_t gain_q15;
    char burst;
    uint8_t valid;
} CobbaRfBurstGainLatch;

#endif
