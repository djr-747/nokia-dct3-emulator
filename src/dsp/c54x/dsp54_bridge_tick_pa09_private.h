#ifndef DSP54_BRIDGE_TICK_PA09_PRIVATE_H
#define DSP54_BRIDGE_TICK_PA09_PRIVATE_H

#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_rf_edge.h"

typedef struct Dsp54Pa09FifoEntry {
    uint16_t word;
    uint16_t arfcn;
    uint64_t qs;
    uint32_t fn;
    uint32_t pos;
    uint32_t block;
    uint32_t capture_epoch;
    uint32_t capture_index;
    uint8_t from_capture;
    uint8_t fcch_already_observed;
    char burst;
    char lane;
    uint32_t diagnostic_provider;
    uint32_t diagnostic_window;
    uint64_t diagnostic_offset;
} Dsp54Pa09FifoEntry;

void pa09_test_publish_confirmed_edge(
    CobbaRadioAcquisition *acquisition, CobbaRfOwner *owner);
void pa09_phase_trace_origin_latch_event(
    const Dsp54RfProducerRequest *request, const Dsp54BridgeCtx *bridge,
    CobbaRfOwner *owner, const Dsp54Pa09AcquisitionBlock *block,
    Dsp54Pa09AcquisitionBlockResult result,
    uint8_t acquisition_invalid_before, uint8_t acquisition_pending_before,
    uint8_t acquisition_valid_before, uint8_t phase_capture_pending,
    uint64_t bts_clock_qs, uint64_t bts_phase_qs, uint64_t bts_emit_qs,
    uint64_t source_window_qs, uint64_t source_current_qs,
    int source_window_valid);
uint8_t pa09_live_edge_trace_reason_code(const char *reason);
int pa09_acquisition_window_collect(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner,
    const Dsp54Pa09AcquisitionBlock *block,
    const Dsp54Pa09AcquisitionWord *words,
    Dsp54Pa09AcquisitionBlockResult result, uint16_t previous_words);
void pa09_phase_trace_query_event(
    Dsp54MachineStamp now, uint64_t host_cycle, CobbaRfOwner *owner,
    uint64_t request_qs, uint64_t origin_qs, int origin_valid,
    uint64_t source_window_qs, uint64_t target_qs,
    uint64_t fifo_first_qs, uint64_t fifo_last_qs, uint32_t fifo_generation,
    int source_ok, int query_ok, const CobbaRfFcchPhaseAnchor *anchor,
    const CobbaRfPhaseRequest *request,
    const CobbaRfPhaseProjection *projection,
    CobbaRfFcchPhaseQueryFailure failure, const char *reason);
void pa09_phase_trace_fifo_event(
    Dsp54FcchPhaseTraceKind kind, Dsp54MachineStamp now,
    uint64_t host_cycle, const Dsp54Pa09CompareState *state,
    uint64_t origin_qs, uint64_t source_window_qs,
    const CobbaRfFcchPhaseAnchor *anchor,
    const CobbaRfPhaseProjection *projection, uint64_t target_qs,
    uint64_t first_qs, uint64_t last_qs, uint32_t generation,
    Dsp54FcchPhaseDisposition disposition, const char *reason);
void pa09_phase_trace_defer_event(
    Dsp54FcchPhaseTraceKind kind, Dsp54MachineStamp now,
    uint64_t host_cycle, uint64_t window_qs,
    const Dsp54Pa09CompareState *state, const char *reason);

int pa09_phase_queued_anchor_continuous(
    const Dsp54Pa09CompareState *state,
    const CobbaRfFcchPhaseAnchor *anchor, uint16_t channel,
    uint64_t window_qs);
int pa09_phase_request_identity(
    const Dsp54BridgeCtx *bridge, uint64_t *request_qs,
    uint64_t *owner_epoch, uint32_t *counter_epoch,
    uint32_t *stream_epoch, uint16_t *arfcn);
int pa09_phase_lift_to_window(
    CobbaRfPhaseProjection *projection, uint64_t request_qs,
    uint64_t origin_qs, uint64_t window_qs, uint64_t period_qs,
    uint64_t valid_until_qs, uint64_t *target_qs,
    CobbaRfFcchPhaseQueryFailure *failure);
int pa09_phase_capture_arm(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner, uint64_t window_qs);
int pa09_phase_capture_roll(
    Dsp54Pa09CompareState *state, uint64_t master_qs);
Dsp54Pa09FifoEntry pa09_phase_fifo_entry_save(
    const CobbaHandset *handset, unsigned slot);
void pa09_phase_fifo_entry_restore(
    CobbaHandset *handset, unsigned slot, const Dsp54Pa09FifoEntry *entry);
void pa09_acquisition_window_load(
    Dsp54Pa09FifoEntry *dst, const Dsp54Pa09AcquisitionWord *src);
int pa09_phase_capture_service(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle,
    CobbaRfOwner *owner, Dsp54RfProducerResult *result);
int pa09_phase_ordinary_recover(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle,
    CobbaRfOwner *owner, uint64_t window_qs, uint64_t origin_qs,
    uint64_t origin_owner_epoch, uint32_t origin_counter_epoch,
    uint32_t origin_stream_epoch, uint16_t channel,
    Dsp54RfProducerResult *result);
Dsp54RfProducerOwnership dsp54_bridge_rf_emit_producer(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner,
    const Dsp54RfProducerRequest *request,
    Dsp54RfRxBlockGateVector producer_gates);
const char *pa09_acquisition_block_result_name(
    Dsp54Pa09AcquisitionBlockResult result);
Dsp54Pa09OriginLifecycleReason
pa09_origin_lifecycle_reason_from_live_edge(const char *reason);
int pa09_phase_live_edge_attempt(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle,
    CobbaRfOwner *owner, uint16_t channel, Dsp54RfProducerResult *result);

#if defined(DSP54_TEST_HOOKS)
extern unsigned g_test_fifo_counter_fault;
extern uint64_t g_test_confirmed_edge_qs;
extern uint64_t g_test_hidden_feed_count;
extern int g_test_confirmed_edge_pending;
extern int g_test_hidden_feed_failure;
extern int g_test_fifo_source_gap;
extern int16_t g_test_sch_window[DSP54_PA09_ACQUISITION_WINDOW_WORDS];
extern unsigned g_test_sch_window_offset;
extern int g_test_sch_window_active;
#endif

#endif
