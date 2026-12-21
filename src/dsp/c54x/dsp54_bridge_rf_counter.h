#ifndef DSP54_BRIDGE_RF_COUNTER_H
#define DSP54_BRIDGE_RF_COUNTER_H

#include <stdint.h>

#include "dsp/host/dsp54_rf_schedule_trace.h"
#include "dsp54_rf_counter.h"
#include "gsm/radio/clocks.h"
#include "models/dsp54_model_contract.h"

/* Register latches around the pure handset counter.  This is per bridge
 * instance and snapshot-safe; it carries no bridge pointers or RF state. */
typedef struct Dsp54BridgeRfCounter {
    Dsp54RfCounter counter;
    uint16_t compare;
    uint16_t coarse_compare;
    uint64_t fine_deadline;    /* absolute MCU cycles, zero is legal when armed */
    uint64_t last_match_plus_one; /* suppress repeated equality on the same tick */
    uint64_t coarse_deadline;  /* absolute MCU cycles, 0 if unreachable */
    uint8_t compare_valid;
    uint8_t compare_armed;
    /* A live frame trim changes the comparator epoch while preserving
     * the channel's time origin. Zero selects the raw counter epoch. */
    uint32_t frame_anchor_epoch;
    uint64_t timing_generation;
    uint64_t fine_matches;     /* diagnostic, independent of PA1 acknowledgement */
    uint16_t trace_n;
    uint8_t rejected_write_n;
    uint8_t unbound_read_n;
} Dsp54BridgeRfCounter;

/* Only a receiver with no programmed counter uses the nominal cadence.
 * An inclusive top of zero is a period of one. */
static inline uint32_t dsp54_bridge_frame_period_qs(const Dsp54BridgeRfCounter *state)
{
    return state->counter.configured ? state->counter.top + 1u : GSM_QS_PER_FRAME;
}

static inline uint32_t dsp54_bridge_rf_anchor_epoch(const Dsp54BridgeRfCounter *state)
{
    return state->frame_anchor_epoch ? state->frame_anchor_epoch
                                     : state->counter.epoch_generation;
}

/* Scalar bridge context for timestamped observations and scheduling.  The
 * adapter receives no machine/core pointer; callers project these values at
 * the port or tick boundary. */
typedef struct Dsp54BridgeRfCounterStamp {
    uint8_t selected_protocol;
    uint8_t selected_protocol_valid;
    uint8_t active_armed;
    uint64_t rtc_mono;
    uint64_t host_cycle;
    uint64_t dsp_steps;
    uint64_t active_deadline;
} Dsp54BridgeRfCounterStamp;

/* P0E is an inclusive terminal and P0F an absolute phase. Include
 * equality on writes and advance strictly past a consumed match. */
void dsp54_bridge_rf_counter_init(Dsp54BridgeRfCounter *state);
int dsp54_bridge_rf_counter_selected(uint8_t protocol,
                                     uint8_t protocol_valid);
int dsp54_bridge_rom4_selected(uint8_t protocol,
                                           uint8_t protocol_valid);
Dsp54RfCounterStatus dsp54_bridge_rf_counter_write_top(
    Dsp54BridgeRfCounter *state, uint32_t top, uint64_t rtc_mono);
Dsp54RfCounterStatus dsp54_bridge_rf_counter_write_load(
    Dsp54BridgeRfCounter *state, uint32_t count, uint64_t rtc_mono);
void dsp54_bridge_rf_counter_write_compare(Dsp54BridgeRfCounter *state,
                                           uint16_t compare);
Dsp54RfCounterStatus dsp54_bridge_rf_counter_read(
    const Dsp54BridgeRfCounter *state, uint64_t rtc_mono, uint16_t *count);
Dsp54RfCounterStatus dsp54_bridge_rf_counter_deadline(
    const Dsp54BridgeRfCounter *state, uint64_t rtc_mono,
    Dsp54RfCounterEqualityPolicy policy, uint64_t *deadline_rtc_mono);
/* The PA09 capture comparator uses the provisional signed-phase encoding
 * with a target independent of the P0F interrupt comparator. */
Dsp54RfCounterStatus dsp54_rf_counter_capture_deadline(
    const Dsp54RfCounter *counter, uint16_t target, uint64_t rtc_mono,
    Dsp54RfCounterEqualityPolicy policy, uint64_t *deadline_rtc_mono);
void dsp54_bridge_rf_counter_trace(
    Dsp54BridgeRfCounter *state, Dsp54BridgeRfCounterStamp stamp,
    Dsp54RfCounterEventKind kind, Dsp54RfCounterOp operation,
    int trace_enabled, uint16_t write_value,
    Dsp54RfCounterStatus write_status);
void dsp54_bridge_rf_counter_trace_p01(
    Dsp54BridgeRfCounter *state, Dsp54BridgeRfCounterStamp stamp,
    Dsp54RfCounterP01Cause cause, uint32_t cell_addr, uint16_t old_value,
    uint16_t input_value, uint16_t effective_value, int trace_enabled,
    const Dsp54RfCounterRequestDetail *request_detail);
void dsp54_bridge_rf_counter_reject(
    Dsp54BridgeRfCounter *state, Dsp54BridgeRfCounterStamp stamp,
    Dsp54RfCounterOp operation,
    uint16_t value,
    Dsp54RfCounterStatus status);
void dsp54_bridge_rf_counter_unbound_read(
    Dsp54BridgeRfCounter *state, Dsp54BridgeRfCounterStamp stamp);

#endif /* DSP54_BRIDGE_RF_COUNTER_H */
