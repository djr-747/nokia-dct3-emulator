#ifndef DSP_HOST_DSP54_RF_SCHEDULE_TRACE_H
#define DSP_HOST_DSP54_RF_SCHEDULE_TRACE_H

#include <stdint.h>
#include "dsp/host/dsp54_rf_producer_types.h"

/* One synchronous, scalar-only observation of an RF schedule edge.  The
 * snapshots are observational copies; they never authorize a state change.
 * RESET and RESTORE events invalidate joins between adjacent snapshots. */
typedef enum Dsp54RfScheduleEventKind {
    DSP54_RF_SCHEDULE_EVENT_EDGE = 0,
    DSP54_RF_SCHEDULE_EVENT_RESET,
    DSP54_RF_SCHEDULE_EVENT_RESTORE,
    /* BEGIN, END, and OVERFLOW are synthesized by the trace gate. */
    DSP54_RF_SCHEDULE_EVENT_BEGIN,
    DSP54_RF_SCHEDULE_EVENT_END,
    DSP54_RF_SCHEDULE_EVENT_OVERFLOW,
} Dsp54RfScheduleEventKind;

typedef enum Dsp54RfScheduleReason {
    DSP54_RF_SCHEDULE_REASON_UNKNOWN = 0,
    DSP54_RF_SCHEDULE_REASON_FCCH_SEED,
    DSP54_RF_SCHEDULE_REASON_ASYNC_CATCHUP,
    DSP54_RF_SCHEDULE_REASON_P03_RESET,
    /* Value 4 is reserved; keep later reason values stable. */
    DSP54_RF_SCHEDULE_REASON_P03_DEFAULT_ARM = 5,
    DSP54_RF_SCHEDULE_REASON_P03_DISARM = 7,
    DSP54_RF_SCHEDULE_REASON_BLOCK_ADVANCE,
    DSP54_RF_SCHEDULE_REASON_SHARED_FRAME_HANDOFF,
    DSP54_RF_SCHEDULE_REASON_DEFERRED_P0F_START,
    DSP54_RF_SCHEDULE_REASON_RETUNE_RESEED,
    DSP54_RF_SCHEDULE_REASON_P03_GENERATION_COMMIT,
    DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER,
    DSP54_RF_SCHEDULE_REASON_FIFO_CONSUMER,
    DSP54_RF_SCHEDULE_REASON_RESET,
    DSP54_RF_SCHEDULE_REASON_RESTORE,
    DSP54_RF_SCHEDULE_REASON_P04_DEFERRED_ARM,
} Dsp54RfScheduleReason;

/* The selected receive timing branch. Exact scheduler-decision reasons carry
 * their profile; producer events remain UNKNOWN because producer predicates
 * do not prove which branch was selected. */
typedef enum Dsp54RfTimingProfile {
    DSP54_RF_TIMING_PROFILE_UNKNOWN = 0,
    DSP54_RF_TIMING_PROFILE_TIMED,
    DSP54_RF_TIMING_PROFILE_IMMEDIATE = 3,
    /* Value 4 is reserved; keep deferred at value 5. */
    DSP54_RF_TIMING_PROFILE_DEFERRED = 5,
} Dsp54RfTimingProfile;

/* Decision reasons are emitted at the branch that took them. This mapper
 * deliberately leaves producer and bookkeeping reasons unselected. */
static inline Dsp54RfTimingProfile dsp54_rf_timing_profile_for_reason(
    Dsp54RfScheduleReason reason)
{
    switch (reason) {
    case DSP54_RF_SCHEDULE_REASON_FCCH_SEED:
    case DSP54_RF_SCHEDULE_REASON_SHARED_FRAME_HANDOFF:
    case DSP54_RF_SCHEDULE_REASON_RETUNE_RESEED:
        return DSP54_RF_TIMING_PROFILE_TIMED;
    case DSP54_RF_SCHEDULE_REASON_P03_DEFAULT_ARM:
        return DSP54_RF_TIMING_PROFILE_IMMEDIATE;
    case DSP54_RF_SCHEDULE_REASON_P04_DEFERRED_ARM:
    case DSP54_RF_SCHEDULE_REASON_DEFERRED_P0F_START:
        return DSP54_RF_TIMING_PROFILE_DEFERRED;
    case DSP54_RF_SCHEDULE_REASON_P03_RESET:
    case DSP54_RF_SCHEDULE_REASON_P03_DISARM:
    case DSP54_RF_SCHEDULE_REASON_P03_GENERATION_COMMIT:
    case DSP54_RF_SCHEDULE_REASON_ASYNC_CATCHUP:
    case DSP54_RF_SCHEDULE_REASON_BLOCK_ADVANCE:
    case DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER:
    case DSP54_RF_SCHEDULE_REASON_FIFO_CONSUMER:
    case DSP54_RF_SCHEDULE_REASON_RESET:
    case DSP54_RF_SCHEDULE_REASON_RESTORE:
    case DSP54_RF_SCHEDULE_REASON_UNKNOWN:
    default:
        return DSP54_RF_TIMING_PROFILE_UNKNOWN;
    }
}

static inline const char *dsp54_rf_timing_profile_name(
    Dsp54RfTimingProfile profile)
{
    switch (profile) {
    case DSP54_RF_TIMING_PROFILE_TIMED: return "timed";
    case DSP54_RF_TIMING_PROFILE_IMMEDIATE: return "immediate";
    case DSP54_RF_TIMING_PROFILE_DEFERRED: return "deferred";
    case DSP54_RF_TIMING_PROFILE_UNKNOWN:
    default: return "unknown";
    }
}

typedef struct Dsp54RfScheduleSnapshot {
    uint64_t active_deadline;
    uint32_t rf_block_generation;
} Dsp54RfScheduleSnapshot;

/* By-value inputs and result for the RX block-clock producer gate. Profile
 * fields describe the current P04/P29 state; active uses the shared
 * local-epoch predicate, and due is set only after deadline advance succeeds. */
typedef struct Dsp54RfRxBlockGateVector {
    uint8_t rx_enabled;
    uint8_t rf_enabled;
    uint8_t short_profile;
    uint8_t p04_scan_profile;
    uint8_t p29_pending;
    uint8_t local_epoch_valid;
    uint8_t deadline_armed;
    uint8_t active;
    uint8_t due;
} Dsp54RfRxBlockGateVector;

/* Shared production/observer predicate for an armed local-epoch RX block. */
static inline int dsp54_rf_rx_block_active(
    const Dsp54RfRxBlockGateVector *g)
{
    return g && g->rx_enabled && g->rf_enabled && g->deadline_armed &&
           g->local_epoch_valid;
}

typedef struct Dsp54RfScheduleEvent {
    Dsp54RfScheduleEventKind kind;
    Dsp54RfScheduleReason reason;
    Dsp54RfScheduleSnapshot before;
    Dsp54RfScheduleSnapshot after;
    uint64_t host_cycle;
    uint64_t rtc_mono;
    uint64_t dsp_steps;
    uint64_t consumed_deadline;
    uint64_t consumed_events;
    /* EDGE requires valid timestamp and schedule state. RESET/RESTORE may be
     * kind-only; they invalidate joins between surrounding snapshots. With
     * state_valid=0, zero-filled snapshots and rf_block_generation are
     * unavailable rather than measured zero. */
    uint8_t state_valid;
    uint8_t timestamp_valid;
    /* Validity is independent of value: zero can be a measured observation. */
    uint8_t consumed_valid;
    /* FIFO id/count snapshots are valid for producer or consumer events.
     * Producers require fifo_valid=1. Consumers may lack FIFO identity, e.g.
     * on empty/underrun or when the source word has no FIFO provenance;
     * consumed_valid independently reports whether a source word was read. */
    uint8_t fifo_valid;
    uint32_t fifo_id;
    uint32_t fifo_count_before;
    uint32_t fifo_count_after;
    /* FIFO generation is separate from fifo_id and may be unavailable. Trace
     * completeness requires it for producers; consumers can omit it. */
    uint8_t fifo_generation_valid;
    uint32_t fifo_generation_before;
    uint32_t fifo_generation_after;
    /* Present only on FIFO_PRODUCER edges. fifo_id above is the emitted
     * block identity; these fields explain why and how it was produced. */
    uint8_t producer_valid;
    Dsp54RfProducerTrigger producer_trigger;
    Dsp54RfProducerMode producer_mode;
    Dsp54RfWindowReason producer_window_reason;
    uint8_t producer_gates_valid;
    Dsp54RfRxBlockGateVector producer_gates;
    /* Set only for actual scheduler-decision reasons. Producer, consumer, and
     * bookkeeping events stay UNKNOWN unless they carry a direct selection. */
    Dsp54RfTimingProfile timing_profile;
} Dsp54RfScheduleEvent;

/* A scalar-only observation of the profile-selected RF counter boundary.  The
 * event is descriptive: it carries no callback, bridge pointer, or permission
 * to read or mutate DSP state.  Validity bits are independent of the value so
 * a measured zero remains distinguishable from an unavailable field. */
typedef enum Dsp54RfCounterEventKind {
    DSP54_RF_COUNTER_EVENT_UNKNOWN = 0,
    DSP54_RF_COUNTER_EVENT_WRITE,
    DSP54_RF_COUNTER_EVENT_SCHEDULE,
    DSP54_RF_COUNTER_EVENT_EXPIRY,
    DSP54_RF_COUNTER_EVENT_REJECTED,
    DSP54_RF_COUNTER_EVENT_UNBOUND,
    DSP54_RF_COUNTER_EVENT_REARM_ERROR,
    DSP54_RF_COUNTER_EVENT_P01,
} Dsp54RfCounterEventKind;

typedef enum Dsp54RfCounterP01Cause {
    DSP54_RF_COUNTER_P01_CAUSE_NONE = 0,
    DSP54_RF_COUNTER_P01_CAUSE_API_PAYLOAD_WRITE,
    DSP54_RF_COUNTER_P01_CAUSE_TIMER_ASSERT,
    DSP54_RF_COUNTER_P01_CAUSE_MCU_FIQ_ACK_STROBE = 4,
    DSP54_RF_COUNTER_P01_CAUSE_DSP_PA1_ACK,
    DSP54_RF_COUNTER_P01_CAUSE_OUTPUT_TRANSFER_COMPLETE,
} Dsp54RfCounterP01Cause;

typedef struct Dsp54RfCounterRequestDetail {
    uint16_t mask;
    uint8_t mask_valid;
    uint8_t fiq_ack_valid;
    uint8_t fiq_written_mask;
    uint8_t fiq_cleared_mask;
} Dsp54RfCounterRequestDetail;

typedef enum Dsp54RfCounterOp {
    DSP54_RF_COUNTER_OP_UNKNOWN = 0,
    DSP54_RF_COUNTER_OP_TOP,
    DSP54_RF_COUNTER_OP_LOAD,
    DSP54_RF_COUNTER_OP_COMPARE,
    DSP54_RF_COUNTER_OP_READ,
    DSP54_RF_COUNTER_OP_SCHEDULE,
    DSP54_RF_COUNTER_OP_EXPIRY,
    DSP54_RF_COUNTER_OP_REARM,
} Dsp54RfCounterOp;

typedef struct Dsp54RfCounterEvent {
    Dsp54RfCounterEventKind kind;
    Dsp54RfCounterOp op;
    uint8_t selected_protocol;
    uint8_t selected_protocol_valid;
    uint8_t timestamp_valid;
    uint64_t rtc_mono;
    uint64_t host_cycle;
    uint64_t dsp_steps;
    uint16_t port_value;
    uint16_t port_status;
    uint8_t port_valid;
    uint16_t count;
    uint16_t read_status;
    uint8_t count_valid;
    uint16_t top;
    uint8_t configured;
    uint8_t loaded;
    uint16_t target;
    uint8_t target_valid;
    uint16_t match_status;
    uint64_t candidate_deadline;
    uint8_t candidate_armed;
    uint64_t active_deadline;
    uint8_t active_armed;
    uint8_t p01_valid;
    Dsp54RfCounterP01Cause p01_cause;
    uint32_t p01_cell_addr;
    uint16_t p01_old;
    uint16_t p01_input;
    uint16_t p01_effective;
    uint8_t p01_request_detail_valid;
    uint16_t p01_mask;
    uint8_t p01_mask_valid;
    uint8_t p01_fiq_ack_valid;
    uint8_t p01_fiq_written_mask;
    uint8_t p01_fiq_cleared_mask;
} Dsp54RfCounterEvent;

typedef enum Dsp54RfRequestFaultReason {
    DSP54_RF_REQUEST_FAULT_MASK_UNINITIALIZED = 1,
    DSP54_RF_REQUEST_FAULT_UNSUPPORTED_SOURCE,
} Dsp54RfRequestFaultReason;

/* Fail-closed reports for independent ROM6 request state. These scalar events
 * never fall back to or reinterpret the shared API HPI cells. */
typedef struct Dsp54RfRequestFault {
    uint8_t selected_protocol;
    uint8_t selected_protocol_valid;
    Dsp54RfRequestFaultReason reason;
    uint64_t rtc_mono;
    uint64_t dsp_steps;
    uint16_t pending;
    uint16_t source_bits;
} Dsp54RfRequestFault;

/* Host-side gate/formatter for the opt-in PORT0F trace.  The caller supplies
 * one fully scalar event; this function never dereferences a bridge or DSP
 * object and silently drops malformed records. Error kinds have their own
 * bounded path so they remain visible when normal PORT0F rows are disabled. */
int dsp54_diag_rf_counter_trace_window_open(uint64_t dsp_steps);
void dsp54_diag_rf_counter_trace_observe(const Dsp54RfCounterEvent *event);
void dsp54_diag_rf_request_fault(const Dsp54RfRequestFault *event);

/* Default-off, native diagnostic app option. Hardware never reads the host
 * environment. UNFAITHFULL: PA09's compare domain/window semantics are inferred. */
typedef enum Dsp54Pa09ProbeEventKind {
    DSP54_PA09_PROBE_ARM = 0,
    DSP54_PA09_PROBE_REPLACE,
    DSP54_PA09_PROBE_REPROGRAM,
    DSP54_PA09_PROBE_DUE,
    DSP54_PA09_PROBE_CANCEL,
    DSP54_PA09_PROBE_RESULT,
    DSP54_PA09_PROBE_REJECT
} Dsp54Pa09ProbeEventKind;


typedef struct Dsp54Pa09ProbeEvent {
    Dsp54Pa09ProbeEventKind kind;
    uint64_t host_cycle, rtc_mono, dsp_steps;
    uint64_t generation, deadline_rtc_mono;
    uint64_t opportunity_index, skipped_opportunities;
    Dsp54Pa09ProbeMode mode;
    Dsp54Pa09ProbeCancelReason cancel_reason;
    uint32_t period;
    uint32_t produced_words, fifo_generation, fifo_count;
    uint32_t air_fn, air_pos;
    uint16_t target, phase, writer_pc, resident_mode, resident_desc;
    Dsp54RfProbeProducerStatus result_status;
    uint8_t phase_valid, counter_status, irq_requested, rx_enabled;
    char air_burst;
} Dsp54Pa09ProbeEvent;

/* One live receiver owns its quota and any selected generation. No host
 * filter or counter is part of the guest snapshot. */
typedef struct Dsp54Pa09TraceSelection {
    uint64_t generation, omitted_events, omitted_misses;
    uint64_t after_host, until_host;
    uint64_t max_events;
    uint16_t target;
    unsigned emitted, successes;
    uint8_t configured, target_set, selected, retired, all_events;
    uint8_t until_host_set;
    uint8_t due_seen, failure_seen, reprogram_seen;
} Dsp54Pa09TraceSelection;

/* Reserve an output row before reading diagnostic DSP or radio state. */
int dsp54_diag_pa09_probe_admit(Dsp54Pa09TraceSelection *selection,
                                const Dsp54Pa09ProbeEvent *event);
void dsp54_diag_pa09_probe_emit(const Dsp54Pa09TraceSelection *selection,
                                const Dsp54Pa09ProbeEvent *event);

#endif /* DSP_HOST_DSP54_RF_SCHEDULE_TRACE_H */
