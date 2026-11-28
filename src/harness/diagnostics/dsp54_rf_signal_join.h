#ifndef HARNESS_DIAGNOSTICS_DSP54_RF_SIGNAL_JOIN_H
#define HARNESS_DIAGNOSTICS_DSP54_RF_SIGNAL_JOIN_H

#include <stdint.h>

typedef enum Dsp54RfSignalJoinRequestKind {
    DSP54_RF_SIGNAL_JOIN_REQUEST_UNKNOWN = 0,
    DSP54_RF_SIGNAL_JOIN_REQUEST_PHYSICAL,
    DSP54_RF_SIGNAL_JOIN_REQUEST_PA09_COMPARE
} Dsp54RfSignalJoinRequestKind;

/* A pure host-side contract for correlating one RF request, its passive
 * producer decision, and the P27 samples consumed from that FIFO generation.
 * No member is a pointer into emulated state and none of these functions can
 * advance a clock, read a FIFO, or alter a sample. */
typedef struct Dsp54RfSignalJoinRequest {
    uint64_t owner_epoch;
    uint32_t counter_epoch;
    uint32_t fifo_generation;
    uint64_t request_mono;
    uint64_t request_host_cycle;
    uint16_t requested_arfcn;
    uint8_t kind;
} Dsp54RfSignalJoinRequest;

typedef struct Dsp54RfSignalJoinProducer {
    uint64_t owner_epoch;
    uint32_t counter_epoch;
    uint32_t fifo_generation;
    uint64_t source_qs;
    uint16_t source_arfcn;
    uint16_t read_arfcn;
    uint32_t source_fn;
    uint32_t source_pos;
    uint64_t producer_mono;
    char lane;
    uint8_t physical;
    uint8_t fifo_dropped;
    uint8_t fifo_underrun;
} Dsp54RfSignalJoinProducer;

typedef struct Dsp54RfSignalJoinSample {
    uint64_t owner_epoch;
    uint32_t counter_epoch;
    uint32_t fifo_generation;
    uint64_t source_qs;
    uint16_t source_arfcn;
    uint16_t read_arfcn;
    uint32_t source_fn;
    uint32_t source_pos;
    char lane;
    uint8_t fifo_dropped;
    uint8_t fifo_underrun;
    uint8_t physical;
} Dsp54RfSignalJoinSample;

typedef enum Dsp54RfSignalJoinInvalid {
    DSP54_RF_SIGNAL_JOIN_INVALID_NONE = 0,
    DSP54_RF_SIGNAL_JOIN_INVALID_REQUEST_KEY,
    DSP54_RF_SIGNAL_JOIN_INVALID_OWNER_EPOCH,
    DSP54_RF_SIGNAL_JOIN_INVALID_COUNTER_EPOCH,
    DSP54_RF_SIGNAL_JOIN_INVALID_FIFO_GENERATION,
    DSP54_RF_SIGNAL_JOIN_INVALID_PRODUCER_MISSING,
    DSP54_RF_SIGNAL_JOIN_INVALID_NONPHYSICAL,
    DSP54_RF_SIGNAL_JOIN_INVALID_FIFO_DROP,
    DSP54_RF_SIGNAL_JOIN_INVALID_ARFCN,
    DSP54_RF_SIGNAL_JOIN_INVALID_SOURCE_QS,
    DSP54_RF_SIGNAL_JOIN_INVALID_LANE,
    DSP54_RF_SIGNAL_JOIN_INVALID_SAMPLE_KEY
} Dsp54RfSignalJoinInvalid;

typedef struct Dsp54RfSignalJoinProjection {
    Dsp54RfSignalJoinRequest request;
    Dsp54RfSignalJoinProducer producer;
    uint32_t sample_count;
    uint64_t first_source_qs;
    uint64_t last_source_qs;
    uint32_t first_source_fn;
    uint32_t last_source_fn;
    uint32_t first_source_pos;
    uint32_t last_source_pos;
    uint16_t source_arfcn;
    char first_lane;
    char last_lane;
} Dsp54RfSignalJoinProjection;

typedef struct Dsp54RfSignalJoinResult {
    uint8_t valid;
    Dsp54RfSignalJoinInvalid invalid;
    Dsp54RfSignalJoinProjection projection;
} Dsp54RfSignalJoinResult;

typedef struct Dsp54RfSignalJoin {
    Dsp54RfSignalJoinRequest request;
    Dsp54RfSignalJoinProducer producer;
    Dsp54RfSignalJoinProjection projection;
    uint8_t request_valid;
    uint8_t producer_valid;
    uint8_t invalid;
    Dsp54RfSignalJoinInvalid invalid_reason;
} Dsp54RfSignalJoin;

void dsp54_rf_signal_join_init(Dsp54RfSignalJoin *join);
Dsp54RfSignalJoinResult dsp54_rf_signal_join_request(
    Dsp54RfSignalJoin *join, const Dsp54RfSignalJoinRequest *request);
Dsp54RfSignalJoinResult dsp54_rf_signal_join_producer(
    Dsp54RfSignalJoin *join, const Dsp54RfSignalJoinProducer *producer);
Dsp54RfSignalJoinResult dsp54_rf_signal_join_sample(
    Dsp54RfSignalJoin *join, const Dsp54RfSignalJoinSample *sample);
const char *dsp54_rf_signal_join_invalid_name(
    Dsp54RfSignalJoinInvalid invalid);

/* Explicit, default-off observer switch.  The integration seam additionally
 * requires DSP54_PRIVATE_OBS=1 before it calls this observer. */
int dsp54_rf_signal_join_trace_enabled(void);
/* Inclusive host-cycle admission window.  The text-taking form is pure and
 * is used by focused tests; NULL means the corresponding bound is absent.
 * Malformed or reversed explicit bounds fail closed. */
int dsp54_rf_signal_join_in_window(uint64_t request_host_cycle,
                                   const char *after_text,
                                   const char *until_text);
int dsp54_rf_signal_join_admitted(uint64_t request_host_cycle);
void dsp54_rf_signal_join_trace(const Dsp54RfSignalJoin *join,
                                uint32_t source_block, const char *phase);

/* Default-off observer for the production-owned FCCH/PA09 lifecycle.  The
 * producer supplies scalar values only; this observer never owns detector,
 * FIFO, clock, or phase state.  Call prepare() from a lifecycle/setup seam,
 * not from a per-sample path, before publishing events. */
typedef enum Dsp54FcchPhaseTraceKind {
    DSP54_FCCH_PHASE_TRACE_DETECTOR_RESET = 0,
    DSP54_FCCH_PHASE_TRACE_CANDIDATE,
    DSP54_FCCH_PHASE_TRACE_ANCHOR_PUBLISHED,
    DSP54_FCCH_PHASE_TRACE_ANCHOR_INVALIDATED,
    DSP54_FCCH_PHASE_TRACE_PA09_QUERY,
    DSP54_FCCH_PHASE_TRACE_DEFER_ARM,
    DSP54_FCCH_PHASE_TRACE_DEFER_ROLL,
    DSP54_FCCH_PHASE_TRACE_DEFER_RELEASE,
    DSP54_FCCH_PHASE_TRACE_DEFER_INVALIDATE,
    DSP54_FCCH_PHASE_TRACE_PA09_STAGE,
    DSP54_FCCH_PHASE_TRACE_PA09_COMMIT,
    DSP54_FCCH_PHASE_TRACE_ORIGIN_LATCH
} Dsp54FcchPhaseTraceKind;

typedef enum Dsp54FcchPhaseDisposition {
    DSP54_FCCH_PHASE_DISPOSITION_NONE = 0,
    DSP54_FCCH_PHASE_DISPOSITION_QUERY_VALID,
    DSP54_FCCH_PHASE_DISPOSITION_STAGED,
    DSP54_FCCH_PHASE_DISPOSITION_COMMITTED,
    DSP54_FCCH_PHASE_DISPOSITION_DEFERRED,
    DSP54_FCCH_PHASE_DISPOSITION_FALLBACK,
    DSP54_FCCH_PHASE_DISPOSITION_REJECTED,
    DSP54_FCCH_PHASE_DISPOSITION_PENDING,
    DSP54_FCCH_PHASE_DISPOSITION_INVALIDATED,
    DSP54_FCCH_PHASE_DISPOSITION_ROLLED
} Dsp54FcchPhaseDisposition;

typedef struct Dsp54FcchPhaseTraceEvent {
    Dsp54FcchPhaseTraceKind kind;
    uint64_t host_cycle;
    uint64_t mono_cycles;
    uint64_t dsp_steps;
    uint64_t qs;
    uint64_t window_qs;
    uint64_t request_qs;
    uint64_t origin_qs;
    uint64_t source_window_qs;
    uint64_t projected_qs;
    uint64_t target_qs;
    uint64_t old_target_qs;
    uint64_t fifo_first_qs;
    uint64_t fifo_last_qs;
    uint32_t fifo_generation;
    uint64_t request_owner_epoch;
    uint32_t request_counter_epoch;
    uint32_t request_stream_epoch;
    uint16_t request_arfcn;
    uint8_t request_identity_valid;
    uint8_t origin_valid;
    uint64_t valid_until_qs;
    uint64_t period_qs;
    int64_t residual_qs;
    int64_t delta_qs;
    uint64_t owner_epoch;
    uint32_t counter_epoch;
    uint32_t stream_epoch;
    uint16_t arfcn;
    uint64_t live_owner_epoch;
    uint32_t live_counter_epoch;
    uint32_t live_stream_epoch;
    uint16_t live_arfcn;
    uint64_t bts_clock_qs;
    uint64_t bts_phase_qs;
    uint64_t bts_emit_qs;
    uint64_t source_current_qs;
    uint64_t acquisition_generation;
    uint64_t detector_generation;
    uint32_t fifo_count_before;
    uint32_t fifo_count_after;
    uint32_t fifo_dropped_before;
    uint32_t fifo_dropped_after;
    uint32_t fifo_underruns_before;
    uint32_t fifo_underruns_after;
    uint8_t block_physical;
    uint8_t block_capture;
    uint8_t block_diagnostic;
    uint8_t block_source_type;
    uint8_t source_window_valid;
    int32_t phase_residual_q4;
    uint32_t confidence;
    int32_t status;
    Dsp54FcchPhaseDisposition disposition;
    uint8_t valid;
    uint8_t physical;
    const char *reason;
    const char *failure_reason;
} Dsp54FcchPhaseTraceEvent;

/* Configuration is deliberately explicit so no getenv() occurs in the
 * physical sample path. It is cached for the process lifetime. Optional
 * DSP54_FCCH_PHASE_TRACE_KINDS is a comma-separated list of exact event names;
 * unset means all kinds, while malformed lists disable this observer. */
void dsp54_rf_signal_join_fcch_phase_trace_prepare(void);
#if defined(DSP54_TEST_HOOKS)
void dsp54_rf_signal_join_fcch_phase_trace_test_reset(void);
#endif
int dsp54_rf_signal_join_fcch_phase_trace_enabled(void);
int dsp54_rf_signal_join_fcch_phase_trace_in_window(
    uint64_t host_cycle, const char *after_text, const char *until_text);
int dsp54_rf_signal_join_fcch_phase_trace_admitted(uint64_t host_cycle);
void dsp54_rf_signal_join_fcch_phase_trace_observe(
    const Dsp54FcchPhaseTraceEvent *event);

/* Detailed first-failure observation for the production FCCH provenance
 * gate.  It is strictly opt-in (DSP54_PRIVATE_OBS=1 plus
 * DSP54_FCCH_ELIGIBILITY_TRACE=1), bounded, deduplicated, and admits the
 * inclusive DSP54_FCCH_ELIGIBILITY_TRACE_AFTER/UNTIL host-step window.  The
 * producer passes scalar sample metadata so this observer cannot retain or
 * mutate the emulated sample/FIFO. */
typedef struct Dsp54FcchEligibilityEvent {
    const char *reason;
    uint64_t host_cycle;
    uint64_t owner_epoch;
    uint32_t counter_epoch;
    uint32_t capture_epoch;
    uint32_t fifo_generation;
    uint32_t fifo_dropped;
    uint32_t fifo_underruns;
    uint64_t source_qs;
    uint16_t arfcn;
    uint16_t source_arfcn;
    uint16_t status;
    uint8_t source;
    char burst;
    char lane;
} Dsp54FcchEligibilityEvent;

int dsp54_rf_signal_join_fcch_eligibility_in_window(
    uint64_t host_cycle, const char *after_text, const char *until_text);
int dsp54_rf_signal_join_fcch_eligibility_trace_enabled(void);
void dsp54_rf_signal_join_fcch_eligibility_observe(
    const Dsp54FcchEligibilityEvent *event);

#endif /* HARNESS_DIAGNOSTICS_DSP54_RF_SIGNAL_JOIN_H */
