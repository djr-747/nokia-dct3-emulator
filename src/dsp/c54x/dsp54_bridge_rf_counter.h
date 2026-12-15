#ifndef DSP54_BRIDGE_RF_COUNTER_H
#define DSP54_BRIDGE_RF_COUNTER_H

#include <stdint.h>

#include "dsp/host/dsp54_rf_schedule_trace.h"
#include "dsp54_rf_counter.h"
#include "models/dsp54_model_contract.h"

/* Register latches around the pure handset counter.  This is per bridge
 * instance and snapshot-safe; it carries no bridge pointers or RF state. */
typedef struct Dsp54BridgeRfCounter {
    Dsp54RfCounter counter;
    uint16_t compare;
    uint8_t compare_valid;
    uint8_t compare_armed;
    /* A live frame trim changes the comparator epoch while preserving
     * the channel's time origin. Zero selects the raw counter epoch. */
    uint32_t frame_anchor_epoch;
    uint64_t timing_generation;
    uint32_t epoch_scale;
    uint16_t trace_n;
    uint8_t rejected_write_n;
    uint8_t unbound_read_n;
    /* A3: cached next wrap/compare deadlines (absolute qs ticks).
     * Exact while every key field matches the live counter state and
     * both deadlines remain strictly in the future; the absolute
     * next-equality ticks are pure functions of that state. */
    uint64_t cache_wrap_qs;
    uint64_t cache_compare_qs;
    uint64_t cache_timing_generation;
    uint64_t cache_anchor_tick;
    uint32_t cache_epoch_generation;
    uint16_t cache_top;
    uint16_t cache_loaded_count;
    uint16_t cache_compare;
    uint8_t cache_compare_valid;
    uint8_t cache_compare_armed;
    uint8_t cache_valid;
} Dsp54BridgeRfCounter;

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
    uint8_t timer_enabled;
    uint8_t active_armed;
    uint64_t rtc_mono;
    uint64_t host_cycle;
    uint64_t dsp_steps;
    uint64_t active_deadline;
} Dsp54BridgeRfCounterStamp;

typedef struct Dsp54BridgeRfCounterSchedule {
    uint64_t deadline_rtc_mono;
    uint32_t slottimer_qs;
    uint8_t compare_armed;
    uint8_t p0e_armed;
    Dsp54RfCounterStatus match_status;
} Dsp54BridgeRfCounterSchedule;

/* ROM6 port semantics currently model P0E as an inclusive top and P0F as an
 * absolute count compare.  New writes include equality; a matching compare
 * stays armed for the next modulus, with expiry re-armed strictly in the
 * future to avoid repeating the current tick. These timer semantics remain
 * model assumptions pending handset validation, not proven silicon facts. */
void dsp54_bridge_rf_counter_init(Dsp54BridgeRfCounter *state);
void dsp54_bridge_rf_counter_note_scale(Dsp54BridgeRfCounter *state,
                                        uint32_t scale);
int dsp54_bridge_rf_counter_selected(uint8_t protocol,
                                     uint8_t protocol_valid);
int dsp54_bridge_rf_counter_legacy_selected(uint8_t protocol,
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
/* Update the bridge-owned one-shot deadline and optionally emit a bounded
 * observer row. The pure counter remains independent of timer delivery. */
Dsp54RfCounterStatus dsp54_bridge_rf_counter_schedule(
    Dsp54BridgeRfCounter *state, Dsp54BridgeRfCounterStamp stamp,
    Dsp54RfCounterEqualityPolicy policy,
    int trace_enabled, Dsp54RfCounterOp operation,
    uint16_t write_value, Dsp54RfCounterStatus write_status,
    Dsp54BridgeRfCounterSchedule *schedule);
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
