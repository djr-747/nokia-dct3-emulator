#ifndef DSP54_BRIDGE_RF_EDGE_H
#define DSP54_BRIDGE_RF_EDGE_H

#include "dsp/host/dsp_services.h"
#include "dsp/host/dsp54_rf_schedule_trace.h"
#include "dsp54_machine_stamp.h"
#include "dsp54_rf_counter.h"
#include "dsp54_rf_producer_contract.h"
#include "models/dsp54_model_contract.h"

struct Dsp54BridgeCtx;
struct CobbaRfOwner;
struct CobbaRfPhaseProjection;

enum {
    DSP54_PA09_ACQUISITION_WINDOW_WORDS = 31u * 32u
};

/* Exact FIFO tuple retained only while an acquisition window is classified
 * and, on a strong SCH match, replayed through real later producer dues. */
typedef struct Dsp54Pa09AcquisitionWord {
    uint64_t source_qs;
    uint32_t source_fn;
    uint32_t source_pos;
    uint32_t source_block;
    uint32_t capture_epoch;
    uint32_t capture_index;
    uint16_t word;
    uint16_t source_arfcn;
    uint8_t from_capture;
    char burst;
    char lane;
} Dsp54Pa09AcquisitionWord;

struct Dsp54RfBlockAdvance;
Dsp54RfRxBlockGateVector ctsi_rx_block_gate_vector(int rf_enabled);
Dsp54RfProducerOwnership dsp54_bridge_rf_produce_window_with_gates(
    struct CobbaRfOwner *owner, uint16_t channel, uint64_t elapsed_qs,
    Dsp54RfProducerTrigger trigger,
    Dsp54RfRxBlockGateVector producer_gates, Dsp54MachineStamp now,
    const struct Dsp54RfBlockAdvance *advance);

/* HAGAR PA09 compare cadence is available only after the handset RF counter
 * has been loaded. PLUSSA retains its separate legacy timer ownership. */
typedef struct Dsp54Pa09CompareState {
    uint64_t generation;
    uint64_t deadline_rtc_mono;
    uint64_t opportunity_index; /* Actual attempts in this PA09 generation. */
    uint64_t skipped_opportunities; /* Missed slots, including rejected attempts. */
    uint16_t target;
    Dsp54Pa09ProbeMode mode;
    Dsp54Pa09ProbeCancelReason cancel_reason;
    uint64_t phase_request_qs;
    uint64_t phase_projected_qs;
    uint64_t phase_target_qs;
    uint64_t phase_period_qs;
    uint64_t phase_valid_until_qs;
    uint64_t phase_request_residual_qs;
    int64_t phase_delta_qs;
    uint64_t phase_owner_epoch;
    uint64_t phase_reset_generation;
    uint32_t phase_counter_epoch;
    uint32_t phase_stream_epoch;
    uint16_t phase_arfcn;
    uint8_t pending;
    uint8_t inflight;
    uint8_t phase_queued;
    uint8_t phase_deferred;
    /* A future signal-derived opportunity is served by a separate one-shot
     * physical capture.  It must not hold the ordinary PA09 compare inflight
     * or let the P27 direct path expose an early block. */
    uint8_t phase_capture_pending;
    /* Live-edge acquisition has explicit waiting and armed states. A waiting
     * request has no target yet; an armed request owns one exact edge target. */
    uint8_t live_edge_state;
    /* Set for the most recently produced block when live-edge admission kept
     * it out of the guest FIFO.  The scheduled producer consumes this before
     * deciding whether to request INT0. */
    uint8_t live_edge_block_hidden;
    /* Default-off phase-trace payload for the last P03 live-edge decision. */
    uint8_t live_edge_trace_reason;
    uint64_t live_edge_trace_host_cycle;
    uint64_t live_edge_trace_mono_cycles;
    uint64_t live_edge_trace_dsp_steps;
    uint64_t live_edge_trace_staged_first_qs;
    uint32_t live_edge_trace_staged_generation;
    uint32_t live_edge_trace_fifo_count_before;
    uint32_t live_edge_trace_fifo_count_after;
    uint32_t live_edge_trace_fifo_dropped_before;
    uint32_t live_edge_trace_fifo_dropped_after;
    uint32_t live_edge_trace_fifo_underruns_before;
    uint32_t live_edge_trace_fifo_underruns_after;

    /* One P03 receive lifetime owns one immutable acquisition origin.  The
     * origin is latched from the first ordinary physical producer block, not
     * from the moving 32-qS source-window probe.  These fields are bridge
     * state (and therefore snapshot-safe), while the source coordinates stay
     * owned by the COBBA FIFO. */
    uint64_t acquisition_generation;
    uint64_t acquisition_origin_qs;
    uint64_t acquisition_residual_qs;
    uint64_t acquisition_detector_generation;
    uint64_t acquisition_owner_epoch;
    uint32_t acquisition_counter_epoch;
    uint32_t acquisition_stream_epoch;
    uint16_t acquisition_arfcn;
    uint32_t acquisition_last_block_generation;
    uint64_t acquisition_last_source_qs;
    uint16_t acquisition_words;
    uint8_t acquisition_origin_pending;
    uint8_t acquisition_origin_valid;
    uint8_t acquisition_complete;
    /* Acquisition lifecycle value: 0=active, 1=invalid/waiting for P09,
     * 2=P09 rearmed but only a PA09 producer may latch. */
    uint8_t acquisition_invalid;
    uint16_t acquisition_window_count;
    uint16_t acquisition_replay_offset;
    uint8_t acquisition_replay_active;
    Dsp54Pa09AcquisitionWord acquisition_window[
        DSP54_PA09_ACQUISITION_WINDOW_WORDS];
} Dsp54Pa09CompareState;

enum {
    DSP54_PA09_ACQUISITION_ACTIVE = 0u,
    DSP54_PA09_ACQUISITION_INVALID = 1u,
    DSP54_PA09_ACQUISITION_P09_REARMED = 2u
};

typedef enum Dsp54Pa09LiveEdgeTraceReason {
    DSP54_PA09_LIVE_EDGE_TRACE_NONE = 0,
    DSP54_PA09_LIVE_EDGE_TRACE_CONTINUITY,
    DSP54_PA09_LIVE_EDGE_TRACE_IDENTITY,
    DSP54_PA09_LIVE_EDGE_TRACE_RESET,
    DSP54_PA09_LIVE_EDGE_TRACE_OVERRUN,
    DSP54_PA09_LIVE_EDGE_TRACE_FEED,
    DSP54_PA09_LIVE_EDGE_TRACE_CLOSE,
    DSP54_PA09_LIVE_EDGE_TRACE_RELEASE
} Dsp54Pa09LiveEdgeTraceReason;

typedef enum Dsp54Pa09LiveEdgeState {
    DSP54_PA09_LIVE_EDGE_NONE = 0,
    DSP54_PA09_LIVE_EDGE_WAITING,
    DSP54_PA09_LIVE_EDGE_ARMED
} Dsp54Pa09LiveEdgeState;

/* A physical producer block is 32 qS.  Phase correction may hold only the
 * residual part of one such block; a measured-period target beyond that is a
 * queued opportunity and must not park the PA09 compare inflight. */
enum { DSP54_PA09_PRODUCER_CADENCE_QS = 32u };
int dsp54_bridge_pa09_target_round_to_producer_lattice(
    uint64_t request_origin_qs, uint64_t desired_qs, uint64_t *target_qs);
int dsp54_bridge_pa09_live_edge_reachable_target(
    uint64_t request_origin_qs, uint64_t confirmed_edge_qs,
    uint64_t request_residual_qs, uint64_t measured_period_qs,
    uint64_t current_window_qs, uint64_t valid_until_qs,
    uint64_t *target_qs);

/* Only loaded HAGAR hardware owns PA09 cadence; unknown/unloaded and PLUSSA
 * topologies remain on their existing block/timed-output paths. */
void dsp54_bridge_pa09_probe_configure(struct Dsp54BridgeCtx *ctx,
                                       Dsp54RfTopology topology);
int dsp54_bridge_pa09_scheduler_owned(const struct Dsp54BridgeCtx *ctx);
Dsp54RfCounterStatus dsp54_bridge_pa09_probe_arm(
    struct Dsp54BridgeCtx *ctx, uint16_t target, Dsp54MachineStamp now,
    uint64_t host_cycle);
void dsp54_bridge_pa09_probe_counter_reprogrammed(
    struct Dsp54BridgeCtx *ctx, Dsp54MachineStamp now, uint64_t host_cycle);
void dsp54_bridge_pa09_probe_cancel(
    struct Dsp54BridgeCtx *ctx, Dsp54MachineStamp now, uint64_t host_cycle,
    Dsp54Pa09ProbeCancelReason reason);
/* Clears pending and marks one inflight attempt BEFORE returning true.
 * ONE_SHOT ends after this attempt. CADENCE finish advances the same grid
 * strictly beyond now, skips missed slots and never catches up with a loop. */
int dsp54_bridge_pa09_probe_take_due(
    struct Dsp54BridgeCtx *ctx, Dsp54MachineStamp now, uint64_t host_cycle);
void dsp54_bridge_pa09_probe_finish(
    struct Dsp54BridgeCtx *ctx, Dsp54MachineStamp now, uint64_t host_cycle,
    Dsp54RfProducerResult result);
/* Tick adapter owns the existing physical producer and normal INT0 request.
 * It returns NOT_DUE without touching hardware when no compare is due. */
Dsp54RfProducerResult dsp54_bridge_pa09_probe_service(
    struct Dsp54BridgeCtx *ctx, Dsp54MachineStamp now, uint64_t host_cycle,
    struct CobbaRfOwner *owner);
Dsp54RfProducerResult dsp54_bridge_rf_probe_produce(
    struct Dsp54BridgeCtx *ctx, struct CobbaRfOwner *owner,
    Dsp54MachineStamp now);

/* Host-local phase fixture seam. The caller supplies a projection already
 * validated by the physical detector; this reducer never queries BTS/model
 * state and never clocks or retimes RF. A far target is queued while the
 * ordinary cadence runs; it returns nonzero only for the final bounded
 * residual hold before that target. */
int dsp54_bridge_pa09_probe_phase_defer(
    struct Dsp54BridgeCtx *ctx, uint64_t request_qs,
    const struct CobbaRfPhaseProjection *projection, uint64_t period_qs,
    uint64_t owner_epoch, uint32_t counter_epoch, uint32_t stream_epoch,
    uint16_t arfcn);
int dsp54_bridge_pa09_probe_phase_defer_until(
    struct Dsp54BridgeCtx *ctx, uint64_t request_qs,
    const struct CobbaRfPhaseProjection *projection, uint64_t period_qs,
    uint64_t valid_until_qs, uint64_t owner_epoch, uint32_t counter_epoch,
    uint32_t stream_epoch, uint16_t arfcn);
void dsp54_bridge_pa09_probe_phase_invalidate(struct Dsp54BridgeCtx *ctx);
int dsp54_bridge_pa09_probe_phase_ready(
    struct Dsp54BridgeCtx *ctx, uint64_t window_qs,
    uint64_t owner_epoch, uint32_t counter_epoch, uint32_t stream_epoch,
    uint16_t arfcn);
int dsp54_bridge_pa09_probe_phase_deferred(
    const struct Dsp54BridgeCtx *ctx);
int dsp54_bridge_pa09_probe_phase_queued(
    const struct Dsp54BridgeCtx *ctx);
int dsp54_bridge_pa09_probe_phase_capture_pending(
    const struct Dsp54BridgeCtx *ctx);
int dsp54_bridge_pa09_probe_phase_arm_live_edge(
    struct Dsp54BridgeCtx *ctx, uint64_t request_origin_qs,
    uint64_t request_residual_qs, uint64_t confirmed_edge_qs,
    uint64_t measured_period_qs,
    uint64_t current_window_qs, uint64_t valid_until_qs,
    uint64_t owner_epoch, uint32_t counter_epoch, uint32_t stream_epoch,
    uint64_t reset_generation, uint16_t arfcn);
void dsp54_bridge_pa09_probe_live_edge_wait(
    struct Dsp54BridgeCtx *ctx, uint64_t request_origin_qs,
    uint64_t request_residual_qs, uint64_t owner_epoch,
    uint32_t counter_epoch, uint32_t stream_epoch, uint64_t reset_generation,
    uint16_t arfcn);
#if defined(DSP54_TEST_HOOKS)
/* Test-only seam: publish a synthetic, provenance-bound detector confirmation
 * after the next live hidden block has been fed. */
void dsp54_bridge_pa09_test_confirm_edge_on_next_hidden_feed(uint64_t edge_qs);
uint64_t dsp54_bridge_pa09_test_hidden_feed_count(void);
void dsp54_bridge_pa09_test_fail_next_hidden_feed(void);
void dsp54_bridge_pa09_test_load_sch_window(const int16_t *window,
                                            unsigned count);
void dsp54_bridge_pa09_test_clear_sch_window(void);
void dsp54_bridge_test_rf_fifo_source_gap(void);
void dsp54_bridge_pa09_origin_lifecycle_trace_test_reset(void);
#endif

/* Default-off, capped observability for the PA09 SCH-window collector and
 * replay admission. Emission is routed through the diagnostic edge. */
void dsp54_bridge_pa09_acquisition_trace(
    const Dsp54Pa09CompareState *state, const char *event,
    uint16_t count, uint64_t first_qs, uint64_t last_qs,
    int classifier_result, uint32_t classifier_offset,
    uint16_t confidence_q15, uint16_t margin_q15,
    uint8_t orientation, uint8_t sample_phase,
    uint32_t reject_mask, uint16_t fifo_before, uint16_t fifo_after);
void dsp54_bridge_pa09_probe_phase_clear(Dsp54Pa09CompareState *state);

/* Acquisition-origin lifecycle.  P03 open only arms the pending latch;
 * the first physical producer block supplies the absolute source coordinate.
 * All functions are state-only and never clock, rewind, or relabel RF. */
typedef enum Dsp54Pa09OriginLifecycleReason {
    DSP54_PA09_ORIGIN_LIFECYCLE_REOPEN = 1,
    DSP54_PA09_ORIGIN_LIFECYCLE_CLOSE,
    DSP54_PA09_ORIGIN_LIFECYCLE_EXPLICIT_INVALIDATE,
    DSP54_PA09_ORIGIN_LIFECYCLE_DRAIN_WRAP,
    DSP54_PA09_ORIGIN_LIFECYCLE_DRAIN_COMPLETE,
    DSP54_PA09_ORIGIN_LIFECYCLE_BLOCK_PROVENANCE,
    DSP54_PA09_ORIGIN_LIFECYCLE_BLOCK_CAPTURE,
    DSP54_PA09_ORIGIN_LIFECYCLE_BLOCK_DIAGNOSTIC,
    DSP54_PA09_ORIGIN_LIFECYCLE_FIFO_ACCOUNTING,
    DSP54_PA09_ORIGIN_LIFECYCLE_SOURCE_OVERFLOW,
    DSP54_PA09_ORIGIN_LIFECYCLE_OWNER_IDENTITY,
    DSP54_PA09_ORIGIN_LIFECYCLE_COUNTER_IDENTITY,
    DSP54_PA09_ORIGIN_LIFECYCLE_STREAM_IDENTITY,
    DSP54_PA09_ORIGIN_LIFECYCLE_RESET_IDENTITY,
    DSP54_PA09_ORIGIN_LIFECYCLE_ARFCN_IDENTITY,
    DSP54_PA09_ORIGIN_LIFECYCLE_NO_PERIOD,
    DSP54_PA09_ORIGIN_LIFECYCLE_SOURCE_CONTINUITY,
    DSP54_PA09_ORIGIN_LIFECYCLE_GENERATION_CONTINUITY,
    DSP54_PA09_ORIGIN_LIFECYCLE_PHASE_REQUEST_IDENTITY,
    DSP54_PA09_ORIGIN_LIFECYCLE_CAPTURE_SERVICE_IDENTITY,
    DSP54_PA09_ORIGIN_LIFECYCLE_LIVE_EDGE_ADMISSION,
    DSP54_PA09_ORIGIN_LIFECYCLE_TARGET,
    DSP54_PA09_ORIGIN_LIFECYCLE_EXPIRY,
    DSP54_PA09_ORIGIN_LIFECYCLE_OVERRUN,
    DSP54_PA09_ORIGIN_LIFECYCLE_P03_SERVICE_FAILURE,
    DSP54_PA09_ORIGIN_LIFECYCLE_PA09_SERVICE_FAILURE,
    DSP54_PA09_ORIGIN_LIFECYCLE_DIAGNOSTIC_CLAIM,
    DSP54_PA09_ORIGIN_LIFECYCLE_HIDDEN_FEED_FAILURE
} Dsp54Pa09OriginLifecycleReason;
void dsp54_bridge_pa09_origin_lifecycle_trace(
    const Dsp54Pa09CompareState *state,
    Dsp54Pa09OriginLifecycleReason reason);
#if defined(DSP54_TEST_HOOKS)
const char *dsp54_bridge_pa09_origin_lifecycle_reason_name_test(
    Dsp54Pa09OriginLifecycleReason reason);
#endif
void dsp54_bridge_pa09_probe_acquisition_open(
    struct Dsp54BridgeCtx *ctx, const struct CobbaRfOwner *owner);
int dsp54_bridge_pa09_probe_acquisition_identity_sync(
    struct Dsp54BridgeCtx *ctx, const struct CobbaRfOwner *owner);
int dsp54_bridge_pa09_probe_acquisition_close(struct Dsp54BridgeCtx *ctx);
int dsp54_bridge_pa09_probe_acquisition_replay_close_complete(
    struct Dsp54BridgeCtx *ctx, struct CobbaRfOwner *owner);
/* A guest P09 arm may start the next origin only while P03 is still open.
 * P0D/P0E counter reprogramming deliberately never calls this seam. */
void dsp54_bridge_pa09_probe_guest_arm(
    struct Dsp54BridgeCtx *ctx, const struct CobbaRfOwner *owner,
    int p03_open);
void dsp54_bridge_pa09_probe_acquisition_invalidate(
    struct Dsp54BridgeCtx *ctx,
    Dsp54Pa09OriginLifecycleReason reason);
typedef struct Dsp54Pa09AcquisitionBlock {
    uint64_t source_qs;
    uint16_t source_arfcn;
    uint32_t fifo_generation;
    uint32_t fifo_count_before;
    uint32_t fifo_count_after;
    uint32_t fifo_dropped_before;
    uint32_t fifo_dropped_after;
    uint32_t fifo_underruns_before;
    uint32_t fifo_underruns_after;
    Dsp54RfProducerTrigger trigger;
    uint8_t physical;
    uint8_t capture;
    uint8_t diagnostic;
    /* Explicit FIFO/CAPTURE identity for the metadata-only FCCH holdover
     * validation.  Values are CobbaRfFcchPhysicalSource ordinals. */
    uint8_t source_type;
} Dsp54Pa09AcquisitionBlock;

typedef enum Dsp54Pa09AcquisitionBlockResult {
    DSP54_PA09_ACQUISITION_BLOCK_INACTIVE = 0,
    DSP54_PA09_ACQUISITION_BLOCK_ORIGIN_LATCHED,
    DSP54_PA09_ACQUISITION_BLOCK_CONTINUED,
    DSP54_PA09_ACQUISITION_BLOCK_SKIP_CAPTURE_PENDING,
    DSP54_PA09_ACQUISITION_BLOCK_SKIP_TRIGGER,
    DSP54_PA09_ACQUISITION_BLOCK_REJECT_PHYSICAL,
    DSP54_PA09_ACQUISITION_BLOCK_REJECT_CAPTURE,
    DSP54_PA09_ACQUISITION_BLOCK_REJECT_DIAGNOSTIC,
    DSP54_PA09_ACQUISITION_BLOCK_REJECT_FIFO_ACCOUNTING,
    DSP54_PA09_ACQUISITION_BLOCK_REJECT_OWNER_EPOCH,
    DSP54_PA09_ACQUISITION_BLOCK_REJECT_COUNTER_EPOCH,
    DSP54_PA09_ACQUISITION_BLOCK_REJECT_STREAM_EPOCH,
    DSP54_PA09_ACQUISITION_BLOCK_REJECT_RESET_GENERATION,
    DSP54_PA09_ACQUISITION_BLOCK_REJECT_ARFCN,
    DSP54_PA09_ACQUISITION_BLOCK_REJECT_SOURCE_OVERFLOW,
    DSP54_PA09_ACQUISITION_BLOCK_REJECT_NO_PERIOD,
    DSP54_PA09_ACQUISITION_BLOCK_REJECT_SOURCE_CONTINUITY,
    DSP54_PA09_ACQUISITION_BLOCK_REJECT_GENERATION_CONTINUITY
} Dsp54Pa09AcquisitionBlockResult;

typedef struct Dsp54Pa09LiveEdgeFifoState {
    unsigned fifo_head;
    uint32_t fifo_count;
    uint32_t fifo_generation;
    uint32_t fifo_dropped;
    uint32_t fifo_underruns;
    int fifo_clocked;
    uint8_t live_edge_active;
    uint8_t acquisition_origin_valid;
    uint8_t acquisition_origin_pending;
    uint8_t acquisition_complete;
    uint8_t live_edge_state;
    uint16_t acquisition_words;
    uint64_t acquisition_origin_qs;
    uint64_t acquisition_last_source_qs;
    uint32_t acquisition_last_block_generation;
    uint64_t acquisition_owner_epoch;
    uint64_t acquisition_reset_generation;
    uint32_t acquisition_counter_epoch;
    uint32_t acquisition_stream_epoch;
    uint16_t acquisition_arfcn;
} Dsp54Pa09LiveEdgeFifoState;

/* Shared post-production admission for PA09 and scheduled P03 blocks.  The
 * snapshot is taken immediately before the physical producer runs.  Returns
 * 0 when no live-edge owner is active, 1 when the block was hidden, 2 when
 * the exact target block was released, and -1 on fail-closed rejection. */
void dsp54_bridge_pa09_live_edge_fifo_snapshot(
    const struct Dsp54BridgeCtx *ctx, const struct CobbaRfOwner *owner,
    Dsp54Pa09LiveEdgeFifoState *snapshot);
int dsp54_bridge_pa09_live_edge_admit_block(
    struct Dsp54BridgeCtx *ctx, Dsp54MachineStamp now, uint64_t host_cycle,
    struct CobbaRfOwner *owner, uint16_t channel,
    const Dsp54Pa09LiveEdgeFifoState *before,
    Dsp54RfProducerResult *result);
void dsp54_bridge_pa09_live_edge_trace_event(
    struct Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
    uint64_t host_cycle, struct CobbaRfOwner *owner,
    const Dsp54Pa09LiveEdgeFifoState *before,
    uint64_t staged_first_qs, uint32_t staged_generation,
    const char *reason, int committed);
void dsp54_bridge_pa09_live_edge_transition_trace(
    struct Dsp54BridgeCtx *ctx, uint64_t host_cycle, uint64_t window_qs,
    uint8_t old_state, uint8_t new_state, uint64_t old_target_qs,
    uint64_t new_target_qs, const char *reason);

Dsp54Pa09AcquisitionBlockResult dsp54_bridge_pa09_probe_acquisition_block(
    struct Dsp54BridgeCtx *ctx, const struct CobbaRfOwner *owner,
    const Dsp54Pa09AcquisitionBlock *block);
void dsp54_bridge_pa09_probe_acquisition_drain(
    struct Dsp54BridgeCtx *ctx, const struct CobbaRfOwner *owner);
int dsp54_bridge_pa09_probe_acquisition_origin(
    const struct Dsp54BridgeCtx *ctx, uint64_t *origin_qs,
    uint64_t *owner_epoch, uint32_t *counter_epoch,
    uint32_t *stream_epoch, uint16_t *arfcn);

typedef struct Dsp54RfScheduleFifoSnapshot {
    Dsp54RfScheduleSnapshot schedule;
    uint32_t fifo_count;
    uint32_t fifo_generation;
    uint8_t valid;
} Dsp54RfScheduleFifoSnapshot;

typedef enum Dsp54RfBlockService {
    DSP54_RF_BLOCK_SERVICE_TICK = 0,
    DSP54_RF_BLOCK_SERVICE_ASYNC,
} Dsp54RfBlockService;

typedef struct Dsp54RfBlockAdvance {
    Dsp54RfScheduleSnapshot before;
    Dsp54RfScheduleReason reason;
    uint64_t deadline;
    uint64_t events;
    uint64_t elapsed_qs;
} Dsp54RfBlockAdvance;

/* The RF-edge scheduler is the only production writer of rf_block_next.
 * These operations leave generation and trace publication to the caller so
 * each existing edge keeps its current event ordering. */
void dsp54_bridge_rf_block_deadline_set(struct Dsp54BridgeCtx *bc,
                                        uint64_t deadline);
int dsp54_bridge_rf_block_deadline_advance_due(
    struct Dsp54BridgeCtx *bc, uint64_t rtc_now,
    Dsp54RfBlockService service, Dsp54RfBlockAdvance *advance);

Dsp54RfScheduleSnapshot dsp54_bridge_rf_schedule_snapshot(
    const struct Dsp54BridgeCtx *bc);
void dsp54_bridge_rf_schedule_emit(struct Dsp54BridgeCtx *bc,
                                   Dsp54RfScheduleEvent event);
void dsp54_bridge_rf_schedule_edge(
    struct Dsp54BridgeCtx *bc, Dsp54RfScheduleReason reason,
    Dsp54RfScheduleSnapshot before, uint64_t host_cycle, uint64_t rtc_mono,
    uint64_t dsp_steps, uint64_t consumed_deadline,
    uint64_t consumed_events, int consumed_valid);
void dsp54_bridge_rf_schedule_fifo(
    struct Dsp54BridgeCtx *bc, Dsp54RfScheduleReason reason,
    Dsp54RfScheduleSnapshot before,
    uint64_t host_cycle, uint64_t rtc_mono, uint64_t dsp_steps,
    uint32_t fifo_id, uint32_t fifo_count_before,
    uint32_t fifo_count_after, uint32_t fifo_generation_before,
    uint32_t fifo_generation_after, uint64_t consumed_deadline,
    uint64_t consumed_events, int consumed_valid, int fifo_valid,
    int fifo_generation_valid);
Dsp54RfScheduleFifoSnapshot dsp54_bridge_rf_schedule_fifo_snapshot(
    const struct Dsp54BridgeCtx *bc, uint32_t fifo_count,
    uint32_t fifo_generation, int fifo_valid);
void dsp54_bridge_rf_schedule_fifo_producer(
    struct Dsp54BridgeCtx *bc, Dsp54RfScheduleReason reason,
    Dsp54RfScheduleFifoSnapshot before, uint32_t fifo_count_after,
    uint32_t fifo_generation_after,
    uint64_t host_cycle, uint64_t rtc_mono, uint64_t dsp_steps,
    uint64_t consumed_deadline, uint64_t consumed_events, int consumed_valid,
    Dsp54RfProducerTrigger trigger, Dsp54RfProducerMode mode,
    Dsp54RfWindowReason window_reason,
    Dsp54RfRxBlockGateVector producer_gates);
void dsp54_bridge_rf_schedule_boundary(
    struct Dsp54BridgeCtx *bc, Dsp54RfScheduleEventKind kind,
    Dsp54RfScheduleReason reason);

typedef enum Dsp54RfEdgeEntry {
    DSP54_RF_EDGE_PORT_WRITE = 0,
    DSP54_RF_EDGE_TICK,
} Dsp54RfEdgeEntry;

void dsp54_bridge_rf_edge_p03_transition(
    struct Dsp54BridgeCtx *bc, DspClock svc_clk, Dsp54MachineStamp now,
    DspRadioPort svc_radio, uint16_t old_rxstream);

/* Returns handled after a fault, including when a test termination hook
 * returns.  Supported edges have no diagnostic or hardware side effects. */
int dsp54_bridge_rf_edge_preflight(struct Dsp54BridgeCtx *bridge,
                                   const DspRadioPort *radio, DspClock clock,
                                   uint16_t old_value, uint16_t new_value,
                                   Dsp54RfEdgeEntry entry);
int dsp54_bridge_rf_edge_preflight_with_pc(
                                   struct Dsp54BridgeCtx *bridge,
                                   const DspRadioPort *radio, DspClock clock,
                                   uint16_t old_value, uint16_t new_value,
                                   Dsp54RfEdgeEntry entry, uint16_t pc);

/* Private write body; the public wrapper resolves identity and rejects the
 * unsupported edge before this dispatcher can mutate peripheral state. */
void dsp54_bridge_port_write_dispatch(void *opaque,
                                      struct Dsp54BridgeCtx *bridge,
                                      uint16_t port, uint16_t value,
                                      int writer_pc_available,
                                      uint16_t writer_pc);

#endif /* DSP54_BRIDGE_RF_EDGE_H */
