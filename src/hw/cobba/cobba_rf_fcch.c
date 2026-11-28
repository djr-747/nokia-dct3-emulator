#include "hw/cobba/cobba_rf_fcch.h"
#include "hw/cobba/cobba_rf_fcch_internal.h"

#include <limits.h>
#include <string.h>

#include "mad2/cobba.h"
#include "harness/diagnostics/dsp54_rf_signal_join.h"

enum {
    COBBA_RF_FCCH_REQUIRED_STEPS = 64u,
    COBBA_RF_FCCH_MIN_ENERGY = 1u,
    COBBA_RF_FCCH_PHASE_STEP_Q4 = 2,
    COBBA_RF_FCCH_PHASE_TOLERANCE_Q4 = 1,
    /* PA09 can miss the immediately following lattice edge while a
     * producer opportunity is busy.  Retain one additional measured period
     * so the next physical edge remains reachable, but never indefinitely. */
    COBBA_RF_FCCH_VALID_PERIODS = 2u
};

static const GsmRadioFcchDetectorConfig g_fcch_config = {
    COBBA_RF_FCCH_PHASE_STEP_Q4,
    COBBA_RF_FCCH_PHASE_TOLERANCE_Q4,
    COBBA_RF_FCCH_MIN_ENERGY,
    COBBA_RF_FCCH_REQUIRED_STEPS
};

static void fcch_phase_trace_signal(
    Dsp54FcchPhaseTraceKind kind, const CobbaRadioFcchSignal *signal,
    int candidate, int physical, const char *reason,
    const CobbaRfFcchTraceCoordinate *coordinate,
    uint64_t detector_generation, uint32_t fifo_generation)
{
    Dsp54FcchPhaseTraceEvent event = { 0 };
    int use_candidate;

    if (!signal)
        return;
    /* A reset can retire a candidate before an anchor exists.  Keep the
     * pre-reset identity visible in that case; ordinary detector events still
     * use their explicit candidate/anchor selector. */
    use_candidate = candidate || (!signal->anchor_valid &&
                                  signal->candidate_valid);
    event.kind = kind;
    event.qs = use_candidate ? signal->candidate_qs : signal->anchor_qs;
    event.valid_until_qs = 0u;
    event.period_qs = use_candidate ? 0u : signal->lattice_period_qs;
    if (!use_candidate && event.period_qs <= UINT64_MAX / 2u &&
        event.qs <= UINT64_MAX - event.period_qs * 2u)
        event.valid_until_qs = event.qs + event.period_qs * 2u;
    event.residual_qs = use_candidate ? signal->candidate_residual_qs
                                  : signal->anchor_residual_qs;
    event.owner_epoch = use_candidate ? signal->candidate_owner_epoch
                                  : signal->anchor_valid
                                    ? signal->anchor_owner_epoch
                                    : signal->owner_epoch;
    event.counter_epoch = use_candidate ? signal->candidate_counter_epoch
                                    : signal->anchor_valid
                                      ? signal->anchor_counter_epoch
                                      : signal->counter_epoch;
    event.stream_epoch = signal->anchor_valid
                       ? signal->anchor_stream_epoch
                       : signal->counter_epoch;
    event.arfcn = use_candidate ? signal->candidate_arfcn : signal->anchor_arfcn;
    event.phase_residual_q4 = use_candidate
        ? signal->candidate_phase_residual_q4
        : signal->anchor_phase_residual_q4;
    event.detector_generation = detector_generation;
    event.fifo_generation = fifo_generation;
    event.confidence = use_candidate ? signal->candidate_confidence
                                 : signal->anchor_confidence;
    event.valid = (uint8_t)(use_candidate ? signal->candidate_valid
                                      : signal->anchor_valid);
    event.physical = (uint8_t)(physical != 0);
    if (coordinate) {
        event.host_cycle = coordinate->host_cycle;
        event.mono_cycles = coordinate->mono_cycles;
        event.dsp_steps = coordinate->dsp_steps;
        event.window_qs = coordinate->air_qs;
    }
    event.reason = reason;
    dsp54_rf_signal_join_fcch_phase_trace_observe(&event);
}

static void fcch_pending_clear(CobbaRadioFcchSignal *signal)
{
    signal->pending_valid = 0u;
    signal->pending_qs = 0u;
    signal->pending_i = 0;
    signal->pending_q = 0;
    signal->pending_arfcn = 0xFFFFu;
    signal->pending_capture_epoch = 0u;
    signal->pending_source_block = 0u;
    signal->pending_source = 0u;
    signal->pending_lane = '-';
}

static void fcch_last_sample_clear(CobbaRadioFcchSignal *signal)
{
    signal->last_sample_qs = 0u;
    signal->last_sample_capture_epoch = 0u;
    signal->last_sample_source_block = 0u;
    signal->last_sample_arfcn = 0xFFFFu;
    signal->last_sample_source = 0u;
    signal->last_sample_lane = '-';
    signal->last_sample_valid = 0u;
}

void fcch_hidden_feed_clear(CobbaRadioFcchSignal *signal)
{
    signal->hidden_feed_first_qs = 0u;
    signal->hidden_feed_capture_epoch = 0u;
    signal->hidden_feed_source_block = 0u;
    signal->hidden_feed_owner_epoch = 0u;
    signal->hidden_feed_counter_epoch = 0u;
    signal->hidden_feed_arfcn = 0xFFFFu;
    signal->hidden_feed_source = 0u;
    signal->hidden_feed_mask = 0u;
}

static void fcch_candidate_clear(CobbaRadioFcchSignal *signal)
{
    signal->candidate_qs = 0u;
    signal->candidate_phase_residual_q4 = 0;
    signal->candidate_residual_qs = 0;
    signal->candidate_confidence = 0u;
    signal->candidate_arfcn = 0xFFFFu;
    signal->candidate_capture_epoch = 0u;
    signal->candidate_source_block = 0u;
    signal->candidate_owner_epoch = 0u;
    signal->candidate_counter_epoch = 0u;
    signal->candidate_source = 0u;
    signal->candidate_valid = 0u;
}

static void fcch_conflict_clear(CobbaRadioFcchSignal *signal)
{
    if (!signal)
        return;
    signal->conflict_qs = 0u;
    signal->conflict_period_qs = 0u;
    signal->conflict_phase_residual_q4 = 0;
    signal->conflict_residual_qs = 0;
    signal->conflict_confidence = 0u;
    signal->conflict_arfcn = 0xFFFFu;
    signal->conflict_capture_epoch = 0u;
    signal->conflict_owner_epoch = 0u;
    signal->conflict_counter_epoch = 0u;
    signal->conflict_source = 0u;
    signal->conflict_valid = 0u;
}

static void fcch_anchor_clear(CobbaRadioFcchSignal *signal)
{
    signal->anchor_qs = 0u;
    signal->lattice_period_qs = 0u;
    signal->anchor_phase_residual_q4 = 0;
    signal->anchor_residual_qs = 0;
    signal->anchor_confidence = 0u;
    signal->anchor_arfcn = 0xFFFFu;
    signal->anchor_capture_epoch = 0u;
    signal->anchor_stream_epoch = 0u;
    signal->anchor_owner_epoch = 0u;
    signal->anchor_counter_epoch = 0u;
    signal->anchor_source = 0u;
    signal->anchor_valid = 0u;
}

static uint64_t fcch_reset_generation_next(uint64_t generation)
{
    /* Zero is reserved for never initialized; wrap to one rather than
     * allowing a reset identity to become zero. */
    return generation == 0u || generation == UINT64_MAX
        ? 1u : generation + 1u;
}

static int fcch_physical_source(uint8_t source)
{
    return source == COBBA_RF_SAMPLE_SOURCE_FIFO ||
           source == COBBA_RF_SAMPLE_SOURCE_CAPTURE;
}

void fcch_holdover_clear(CobbaRadioFcchSignal *signal)
{
    if (!signal)
        return;
    signal->holdover_anchor_qs = 0u;
    signal->holdover_period_qs = 0u;
    signal->holdover_phase_residual_q4 = 0;
    signal->holdover_residual_qs = 0;
    signal->holdover_confidence = 0u;
    signal->holdover_arfcn = 0xFFFFu;
    signal->holdover_lattice_epoch = 0u;
    signal->holdover_last_source_qs = 0u;
    signal->holdover_source = 0u;
    signal->holdover_validation_owner_epoch = 0u;
    signal->holdover_validation_counter_epoch = 0u;
    signal->holdover_valid = 0u;
}

/* Same measured lattice means the new observed edge differs from the held
 * edge by an integral number of measured periods.  The modulo relation is
 * signal-derived; it is not a GSM frame or model phase assumption. */
static int fcch_holdover_edge_compatible(
    const CobbaRadioFcchSignal *signal, uint64_t edge_qs,
    uint64_t period_qs, uint16_t arfcn, uint8_t source)
{
    uint64_t delta;

    if (!signal || !signal->holdover_valid || period_qs == 0u ||
        signal->holdover_period_qs != period_qs ||
        signal->holdover_arfcn != arfcn ||
        signal->holdover_source != source)
        return 0;
    delta = edge_qs >= signal->holdover_anchor_qs
          ? edge_qs - signal->holdover_anchor_qs
          : signal->holdover_anchor_qs - edge_qs;
    return delta % period_qs == 0u;
}

typedef struct FcchTrustedLattice {
    uint64_t edge_qs;
    uint64_t period_qs;
    int32_t phase_residual_q4;
    int64_t residual_qs;
    uint32_t confidence;
    uint16_t arfcn;
    uint8_t source;
} FcchTrustedLattice;

/* Active evidence wins over holdover.  A held lattice is otherwise the
 * trusted origin during the empty interval after a tuner-only reset. */
static int fcch_trusted_lattice_get(
    const CobbaRadioFcchSignal *signal, FcchTrustedLattice *lattice)
{
    if (!signal || !lattice)
        return 0;
    memset(lattice, 0, sizeof *lattice);
    if (signal->anchor_valid && signal->lattice_period_qs != 0u) {
        lattice->edge_qs = signal->anchor_qs;
        lattice->period_qs = signal->lattice_period_qs;
        lattice->phase_residual_q4 = signal->anchor_phase_residual_q4;
        lattice->residual_qs = signal->anchor_residual_qs;
        lattice->confidence = signal->anchor_confidence;
        lattice->arfcn = signal->anchor_arfcn;
        lattice->source = signal->anchor_source;
        return 1;
    }
    if (signal->holdover_valid && signal->holdover_period_qs != 0u) {
        lattice->edge_qs = signal->holdover_anchor_qs;
        lattice->period_qs = signal->holdover_period_qs;
        lattice->phase_residual_q4 = signal->holdover_phase_residual_q4;
        lattice->residual_qs = signal->holdover_residual_qs;
        lattice->confidence = signal->holdover_confidence;
        lattice->arfcn = signal->holdover_arfcn;
        lattice->source = signal->holdover_source;
        return 1;
    }
    return 0;
}

/* Only a strictly later edge on the measured lattice is a missed-detection
 * continuation.  In particular, do not compare against the latest
 * conflicting candidate: the confirmed origin is the authority. */
static int fcch_trusted_edge_matches(
    const CobbaRadioFcchSignal *signal, uint64_t edge_qs,
    int64_t residual_qs,
    uint16_t arfcn, uint8_t source, uint64_t *period_qs)
{
    FcchTrustedLattice lattice;
    uint64_t delta;

    if (!period_qs || !fcch_trusted_lattice_get(signal, &lattice) ||
        lattice.period_qs == 0u || lattice.arfcn != arfcn ||
        lattice.source != source ||
        lattice.residual_qs != residual_qs || edge_qs <= lattice.edge_qs)
        return 0;
    delta = edge_qs - lattice.edge_qs;
    if (delta < lattice.period_qs || delta % lattice.period_qs != 0u)
        return 0;
    *period_qs = lattice.period_qs;
    return 1;
}

static int fcch_conflict_matches(
    const CobbaRadioFcchSignal *signal,
    const GsmRadioFcchObservation *observation, uint32_t capture_epoch,
    uint16_t arfcn, uint8_t source, int64_t residual_qs)
{
    uint32_t confidence;

    if (!signal || !observation || !signal->conflict_valid)
        return 0;
    confidence = observation->confidence;
    return signal->conflict_owner_epoch == signal->owner_epoch &&
           signal->conflict_counter_epoch == signal->counter_epoch &&
           signal->conflict_capture_epoch == capture_epoch &&
           signal->conflict_arfcn == arfcn &&
           signal->conflict_source == source &&
           signal->conflict_residual_qs == residual_qs &&
           confidence >= signal->conflict_confidence &&
           observation->first_air_qs > signal->conflict_qs;
}

static void fcch_counter_bump(CobbaRadioFcchSignal *signal)
{
    if (signal->counter_epoch == 0u ||
        signal->counter_epoch == UINT32_MAX)
        signal->counter_epoch = 1u;
    else
        ++signal->counter_epoch;
}

static void fcch_full_invalidate(
    CobbaRadioFcchSignal *signal, const char *reason,
    const CobbaRfFcchTraceCoordinate *coordinate);

/* Validate producer metadata against the retained physical source floor.
 * `span_words` is one for a consumed P27 word and 32 for a producer block;
 * checking the complete span keeps a near-uint64 source from wrapping while
 * preserving the existing holdover floor (the producer block is not yet
 * consumed when this check runs). */
int fcch_holdover_source_metadata_valid(
    CobbaRadioFcchSignal *signal, uint8_t source, uint16_t source_arfcn,
    uint64_t source_qs, uint64_t owner_epoch, uint32_t counter_epoch,
    unsigned span_words, const char *reason,
    const CobbaRfFcchTraceCoordinate *coordinate)
{
    if (!signal || !signal->holdover_valid)
        return 0;
    if (!fcch_physical_source(source) || source_arfcn > 1023u ||
        source_qs == UINT64_MAX || span_words == 0u ||
        source_qs > UINT64_MAX - (uint64_t)(span_words - 1u) ||
        owner_epoch == 0u || owner_epoch == UINT64_MAX ||
        counter_epoch == 0u || counter_epoch == UINT32_MAX ||
        owner_epoch != signal->owner_epoch ||
        counter_epoch != signal->counter_epoch ||
        signal->holdover_arfcn > 1023u ||
        source_arfcn != signal->holdover_arfcn ||
        source != signal->holdover_source ||
        signal->holdover_last_source_qs == UINT64_MAX ||
        source_qs <= signal->holdover_last_source_qs) {
        fcch_full_invalidate(signal, reason, coordinate);
        return 0;
    }
    return 1;
}

/* Snapshot only confirmed physical evidence before a tuner-only reset.  The
 * last component is the monotonicity floor for the next source run; keeping
 * it separate from the active detector's epochs prevents a retune from
 * masquerading as a continuation of the old acquisition. */
static void fcch_holdover_capture(CobbaRadioFcchSignal *signal)
{
    uint64_t source_floor;

    if (!signal || !signal->anchor_valid ||
        !fcch_physical_source(signal->anchor_source) ||
        signal->anchor_arfcn > 1023u || signal->lattice_period_qs == 0u ||
        signal->anchor_qs == UINT64_MAX) {
        if (signal && signal->anchor_valid)
            fcch_holdover_clear(signal);
        return;
    }

    /* A delivery gap may have cleared the active run's last component while
     * leaving the accepted anchor intact.  The anchor itself is then the
     * conservative physical floor; a known later component tightens it. */
    source_floor = signal->anchor_qs;
    if (signal->last_sample_valid) {
        if (!fcch_physical_source(signal->last_sample_source) ||
            signal->last_sample_source != signal->anchor_source ||
            signal->last_sample_arfcn != signal->anchor_arfcn ||
            signal->last_sample_qs < signal->anchor_qs) {
            fcch_holdover_clear(signal);
            return;
        }
        source_floor = signal->last_sample_qs;
    }

    if (signal->holdover_valid &&
        (!fcch_holdover_edge_compatible(
             signal, signal->anchor_qs, signal->lattice_period_qs,
             signal->anchor_arfcn, signal->anchor_source) ||
         signal->holdover_last_source_qs > source_floor)) {
        fcch_holdover_clear(signal);
    }

    signal->holdover_anchor_qs = signal->anchor_qs;
    signal->holdover_period_qs = signal->lattice_period_qs;
    signal->holdover_phase_residual_q4 = signal->anchor_phase_residual_q4;
    signal->holdover_residual_qs = signal->anchor_residual_qs;
    signal->holdover_confidence = signal->anchor_confidence;
    signal->holdover_arfcn = signal->anchor_arfcn;
    signal->holdover_lattice_epoch = signal->counter_epoch;
    signal->holdover_last_source_qs = source_floor;
    signal->holdover_source = signal->anchor_source;
    signal->holdover_valid = 1u;
}

/* A physical sample either advances the held source floor or proves that the
 * source has rebound/rolled back.  The caller retires all active evidence on
 * the latter path; no stale lattice is allowed to cross it. */
static int fcch_holdover_observe(
    CobbaRadioFcchSignal *signal, const CobbaRfSampleResult *sample,
    const CobbaRfFcchTraceCoordinate *coordinate)
{
    if (!signal || !sample || !signal->holdover_valid)
        return 1;
    if (!fcch_holdover_source_metadata_valid(
            signal, (uint8_t)sample->source, sample->source_arfcn,
            sample->source_qs, signal->owner_epoch, signal->counter_epoch,
            1u, "holdover-source-rebind", coordinate)) {
        return 0;
    }
    signal->holdover_last_source_qs = sample->source_qs;
    signal->holdover_validation_owner_epoch = signal->owner_epoch;
    signal->holdover_validation_counter_epoch = signal->counter_epoch;
    return 1;
}

/* A delivery gap is not an acquisition-lifetime boundary.  Throw away only
 * the half-pair/continuity and pure detector accumulation; an accepted
 * candidate or lattice remains evidence for the next clean physical run. */
static void fcch_run_reset(
    CobbaRadioFcchSignal *signal, const char *reason,
    const CobbaRfFcchTraceCoordinate *coordinate)
{
    if (!signal)
        return;
    fcch_phase_trace_signal(DSP54_FCCH_PHASE_TRACE_DETECTOR_RESET,
                            signal, 0, 0, reason, coordinate, 0u, 0u);
    if (signal->detector_ready)
        gsm_radio_fcch_detector_reset(&signal->detector);
    fcch_pending_clear(signal);
    fcch_last_sample_clear(signal);
    fcch_conflict_clear(signal);
}

/* Explicit rebind/rollback boundary.  Only this path retires the accepted
 * candidate and lattice, and advances the stable stream epoch used by the
 * phase query. */
static void fcch_full_invalidate(CobbaRadioFcchSignal *signal,
                                 const char *reason,
                                 const CobbaRfFcchTraceCoordinate *coordinate)
{
    if (!signal)
        return;
    if (signal->anchor_valid)
        fcch_phase_trace_signal(DSP54_FCCH_PHASE_TRACE_ANCHOR_INVALIDATED,
                                signal, 0, 1, reason, coordinate, 0u, 0u);
    fcch_phase_trace_signal(DSP54_FCCH_PHASE_TRACE_DETECTOR_RESET,
                            signal, 0, 0, reason, coordinate, 0u, 0u);
    if (signal->detector_ready)
        gsm_radio_fcch_detector_reset(&signal->detector);
    fcch_counter_bump(signal);
    fcch_pending_clear(signal);
    fcch_last_sample_clear(signal);
    fcch_candidate_clear(signal);
    fcch_conflict_clear(signal);
    fcch_anchor_clear(signal);
    fcch_holdover_clear(signal);
}

void cobba_rf_fcch_reset_at(
    CobbaRadioAcquisition *acquisition,
    const CobbaRfFcchTraceCoordinate *coordinate)
{
    CobbaRadioFcchSignal *signal;
    uint64_t owner_epoch;
    uint32_t stream_epoch;
    uint64_t reset_generation;

    if (!acquisition)
        return;
    dsp54_rf_signal_join_fcch_phase_trace_prepare();
    reset_generation = fcch_reset_generation_next(
        acquisition->fcch_reset_generation);
    signal = &acquisition->fcch_signal;
    owner_epoch = signal->owner_epoch;
    if (owner_epoch == UINT64_MAX || owner_epoch == 0u)
        owner_epoch = 1u;
    else
        ++owner_epoch;
    stream_epoch = signal->counter_epoch;
    if (stream_epoch == 0u || stream_epoch == UINT32_MAX)
        stream_epoch = 1u;
    else
        ++stream_epoch;
    if (signal->anchor_valid)
        fcch_phase_trace_signal(DSP54_FCCH_PHASE_TRACE_ANCHOR_INVALIDATED,
                                signal, 0, 1, "acquisition-reset",
                                coordinate, reset_generation, 0u);
    fcch_phase_trace_signal(DSP54_FCCH_PHASE_TRACE_DETECTOR_RESET,
                            signal, 0,
                            signal->anchor_valid || signal->candidate_valid,
                            "acquisition-reset", coordinate,
                            reset_generation, 0u);
    memset(signal, 0, sizeof *signal);
    memset(&acquisition->physical_consumption, 0,
           sizeof acquisition->physical_consumption);
    acquisition->fcch_reset_generation = reset_generation;
    signal->owner_epoch = owner_epoch;
    signal->counter_epoch = stream_epoch;
    signal->anchor_arfcn = 0xFFFFu;
    signal->pending_arfcn = 0xFFFFu;
    signal->last_sample_arfcn = 0xFFFFu;
    signal->candidate_arfcn = 0xFFFFu;
    signal->holdover_arfcn = 0xFFFFu;
    signal->pending_lane = '-';
    signal->last_sample_lane = '-';
    gsm_radio_fcch_detector_init(&signal->detector, &g_fcch_config);
    signal->detector_ready = 1u;
}

void cobba_rf_fcch_tune_reset_at(
    CobbaRadioAcquisition *acquisition,
    const CobbaRfFcchTraceCoordinate *coordinate)
{
    CobbaRadioFcchSignal *signal;
    CobbaRadioFcchSignal previous;
    uint64_t owner_epoch;
    uint32_t stream_epoch;
    uint64_t reset_generation;

    if (!acquisition)
        return;
    dsp54_rf_signal_join_fcch_phase_trace_prepare();
    reset_generation = fcch_reset_generation_next(
        acquisition->fcch_reset_generation);
    signal = &acquisition->fcch_signal;

    /* Capture the confirmed lattice before retiring the active detector.
     * If this run already carried a held lattice, a conflicting new period
     * is cleared by fcch_holdover_capture rather than silently overwritten. */
    fcch_holdover_capture(signal);
    previous = *signal;
    owner_epoch = signal->owner_epoch;
    if (owner_epoch == UINT64_MAX) {
        /* Do not let an owner identity wrap and reuse a held lattice. */
        fcch_holdover_clear(&previous);
        owner_epoch = 1u;
    } else if (owner_epoch == 0u) {
        owner_epoch = 1u;
    } else {
        ++owner_epoch;
    }
    stream_epoch = signal->counter_epoch;
    if (stream_epoch == UINT32_MAX) {
        /* The lattice epoch is part of the evidence identity; wrapping it is
         * a source discontinuity, not a valid retune continuation. */
        fcch_holdover_clear(&previous);
        stream_epoch = 1u;
    } else if (stream_epoch == 0u) {
        stream_epoch = 1u;
    } else {
        ++stream_epoch;
    }
    if (signal->anchor_valid)
        fcch_phase_trace_signal(DSP54_FCCH_PHASE_TRACE_ANCHOR_INVALIDATED,
                                signal, 0, 1, "tune-reset", coordinate,
                                reset_generation, 0u);
    fcch_phase_trace_signal(DSP54_FCCH_PHASE_TRACE_DETECTOR_RESET,
                            signal, 0,
                            signal->anchor_valid || signal->candidate_valid,
                            "tune-reset", coordinate, reset_generation, 0u);
    memset(signal, 0, sizeof *signal);
    memset(&acquisition->physical_consumption, 0,
           sizeof acquisition->physical_consumption);
    acquisition->fcch_reset_generation = reset_generation;
    signal->owner_epoch = owner_epoch;
    signal->counter_epoch = stream_epoch;
    signal->anchor_arfcn = 0xFFFFu;
    signal->pending_arfcn = 0xFFFFu;
    signal->last_sample_arfcn = 0xFFFFu;
    signal->candidate_arfcn = 0xFFFFu;
    signal->holdover_arfcn = 0xFFFFu;
    signal->pending_lane = '-';
    signal->last_sample_lane = '-';
    gsm_radio_fcch_detector_init(&signal->detector, &g_fcch_config);
    signal->detector_ready = 1u;

    /* Holdover is host acquisition evidence, not an active epoch.  Copy only
     * its fields across the reset; all current P03/counter/run state stays
     * freshly initialized. */
    signal->holdover_anchor_qs = previous.holdover_anchor_qs;
    signal->holdover_period_qs = previous.holdover_period_qs;
    signal->holdover_phase_residual_q4 = previous.holdover_phase_residual_q4;
    signal->holdover_residual_qs = previous.holdover_residual_qs;
    signal->holdover_confidence = previous.holdover_confidence;
    signal->holdover_arfcn = previous.holdover_arfcn;
    signal->holdover_lattice_epoch = previous.holdover_lattice_epoch;
    signal->holdover_last_source_qs = previous.holdover_last_source_qs;
    signal->holdover_source = previous.holdover_source;
    /* The held lattice must be revalidated by a physical sample in this new
     * owner/counter lifetime; never carry validation across a tune reset. */
    signal->holdover_validation_owner_epoch = 0u;
    signal->holdover_validation_counter_epoch = 0u;
    signal->holdover_valid = previous.holdover_valid;
}

void gsm_radio_fcch_tune_reset(CobbaRadioAcquisition *acquisition,
                               uint64_t host_cycle, uint64_t air_qs)
{
    CobbaRfFcchTraceCoordinate coordinate = {
        .host_cycle = host_cycle,
        .mono_cycles = host_cycle,
        .dsp_steps = 0u,
        .air_qs = air_qs,
    };

    cobba_rf_fcch_tune_reset_at(acquisition, &coordinate);
}

void cobba_rf_fcch_reset(CobbaRadioAcquisition *acquisition)
{
    cobba_rf_fcch_reset_at(acquisition, NULL);
}

static int fcch_candidate_matches(const CobbaRadioFcchSignal *signal,
                                  uint16_t arfcn, uint8_t source)
{
    return signal->candidate_valid &&
           signal->candidate_owner_epoch == signal->owner_epoch &&
           signal->candidate_counter_epoch == signal->counter_epoch &&
           signal->candidate_arfcn == arfcn &&
           signal->candidate_source == source;
}

static int64_t fcch_positional_residual_qs(
    const CobbaRadioAcquisition *acquisition, uint64_t first_air_qs)
{
    uint64_t rpf;

    if (!acquisition || acquisition->rpf <= 0)
        return 0;
    rpf = (uint64_t)(unsigned)acquisition->rpf;
    return (int64_t)(first_air_qs % rpf);
}

static void fcch_candidate_store(CobbaRadioFcchSignal *signal,
                                 const CobbaRadioAcquisition *acquisition,
                                 const GsmRadioFcchObservation *observation,
                                 uint32_t capture_epoch,
                                 uint32_t fifo_generation,
                                 uint16_t arfcn,
                                 uint8_t source,
                                 const CobbaRfFcchTraceCoordinate *coordinate)
{
    signal->candidate_qs = observation->first_air_qs;
    signal->candidate_phase_residual_q4 = observation->phase_residual_q4;
    signal->candidate_residual_qs =
        fcch_positional_residual_qs(acquisition, observation->first_air_qs);
    signal->candidate_confidence = observation->confidence;
    signal->candidate_arfcn = arfcn;
    signal->candidate_capture_epoch = capture_epoch;
    signal->candidate_source_block = fifo_generation;
    signal->candidate_owner_epoch = signal->owner_epoch;
    signal->candidate_counter_epoch = signal->counter_epoch;
    signal->candidate_source = source;
    signal->candidate_valid = 1u;
    fcch_phase_trace_signal(DSP54_FCCH_PHASE_TRACE_CANDIDATE,
                            signal, 1, 1, "detector-candidate", coordinate,
                            acquisition->fcch_reset_generation,
                            fifo_generation);
}

static void fcch_conflict_store(
    CobbaRadioFcchSignal *signal,
    const GsmRadioFcchObservation *observation, uint32_t capture_epoch,
    uint16_t arfcn, uint8_t source, int64_t residual_qs,
    uint64_t period_qs)
{
    signal->conflict_qs = observation->first_air_qs;
    signal->conflict_period_qs = period_qs;
    signal->conflict_phase_residual_q4 = observation->phase_residual_q4;
    signal->conflict_residual_qs = residual_qs;
    signal->conflict_confidence = observation->confidence;
    signal->conflict_arfcn = arfcn;
    signal->conflict_capture_epoch = capture_epoch;
    signal->conflict_owner_epoch = signal->owner_epoch;
    signal->conflict_counter_epoch = signal->counter_epoch;
    signal->conflict_source = source;
    signal->conflict_valid = 1u;
}

static void fcch_anchor_store(
    CobbaRadioFcchSignal *signal,
    const GsmRadioFcchObservation *observation, uint32_t capture_epoch,
    uint64_t detector_generation, uint32_t fifo_generation,
    uint16_t arfcn, uint8_t source, int64_t residual_qs,
    uint64_t period_qs, const char *reason,
    const CobbaRfFcchTraceCoordinate *coordinate)
{
    signal->anchor_qs = observation->first_air_qs;
    signal->anchor_phase_residual_q4 = observation->phase_residual_q4;
    signal->anchor_residual_qs = residual_qs;
    signal->anchor_confidence = observation->confidence;
    signal->anchor_arfcn = arfcn;
    signal->anchor_capture_epoch = capture_epoch;
    signal->anchor_stream_epoch = signal->counter_epoch;
    signal->anchor_owner_epoch = signal->owner_epoch;
    signal->anchor_counter_epoch = signal->counter_epoch;
    signal->anchor_source = source;
    signal->lattice_period_qs = period_qs;
    signal->anchor_valid = 1u;
    fcch_phase_trace_signal(DSP54_FCCH_PHASE_TRACE_ANCHOR_PUBLISHED,
                            signal, 0, 1, reason, coordinate,
                            detector_generation,
                            fifo_generation);
}

/* If a confirmed new period was observed while a tuner holdover existed, the
 * new evidence is now strong enough to replace that retained lattice too.
 * This is an atomic replacement: query cannot mix the old period with the
 * new active anchor after this point. */
static void fcch_holdover_replace_from_anchor(CobbaRadioFcchSignal *signal)
{
    uint64_t source_floor;

    if (!signal || !signal->holdover_valid || !signal->anchor_valid)
        return;
    if (!fcch_physical_source(signal->anchor_source) ||
        signal->anchor_arfcn > 1023u)
        return;
    source_floor = signal->anchor_qs;
    if (signal->last_sample_valid &&
        signal->last_sample_source == signal->anchor_source &&
        signal->last_sample_arfcn == signal->anchor_arfcn &&
        signal->last_sample_qs >= source_floor)
        source_floor = signal->last_sample_qs;
    signal->holdover_anchor_qs = signal->anchor_qs;
    signal->holdover_period_qs = signal->lattice_period_qs;
    signal->holdover_phase_residual_q4 = signal->anchor_phase_residual_q4;
    signal->holdover_residual_qs = signal->anchor_residual_qs;
    signal->holdover_confidence = signal->anchor_confidence;
    signal->holdover_arfcn = signal->anchor_arfcn;
    signal->holdover_lattice_epoch = signal->counter_epoch;
    signal->holdover_last_source_qs = source_floor;
    signal->holdover_source = signal->anchor_source;
    signal->holdover_validation_owner_epoch = signal->owner_epoch;
    signal->holdover_validation_counter_epoch = signal->counter_epoch;
}

static void fcch_publish(CobbaRadioFcchSignal *signal,
                         const CobbaRadioAcquisition *acquisition,
                         const GsmRadioFcchObservation *observation,
                         uint32_t capture_epoch,
                         uint32_t fifo_generation,
                         uint16_t arfcn,
                         uint8_t source,
                         const CobbaRfFcchTraceCoordinate *coordinate)
{
    int64_t positional_residual;
    uint64_t period;
    FcchTrustedLattice trusted;

    positional_residual = fcch_positional_residual_qs(
        acquisition, observation->first_air_qs);

    /* Compare every new edge with the confirmed physical origin before
     * consulting candidate_*.  A missed edge is therefore a multiple of the
     * measured period, even if an intervening detector episode was late or
     * contradictory. */
    if (fcch_trusted_edge_matches(
            signal, observation->first_air_qs, positional_residual,
            arfcn, source, &period)) {
        fcch_conflict_clear(signal);
        fcch_anchor_store(signal, observation, capture_epoch,
                          acquisition->fcch_reset_generation,
                          fifo_generation, arfcn, source,
                          positional_residual, period, "trusted-lattice",
                          coordinate);
        fcch_candidate_store(signal, acquisition, observation, capture_epoch,
                             fifo_generation, arfcn, source, coordinate);
        return;
    }

    if (fcch_trusted_lattice_get(signal, &trusted) &&
        trusted.arfcn == arfcn && trusted.source == source) {
        /* This is a physical edge on the same receiver identity, but it is
         * not phase-consistent with the trusted lattice.  Keep the trusted
         * answer intact while requiring two independent matching edges to
         * establish a replacement period. */
        if (!signal->conflict_valid) {
            if (observation->first_air_qs <= trusted.edge_qs) {
                fcch_conflict_clear(signal);
                return;
            }
            period = observation->first_air_qs - trusted.edge_qs;
            if (period == 0u) {
                fcch_conflict_clear(signal);
                return;
            }
            fcch_conflict_store(signal, observation, capture_epoch, arfcn,
                                source, positional_residual, period);
            return;
        }
        if (!fcch_conflict_matches(signal, observation, capture_epoch, arfcn,
                                   source, positional_residual)) {
            /* Identity, residual, confidence, or ordering changed: discard
             * the incomplete replacement rather than mixing evidence. */
            fcch_conflict_clear(signal);
            return;
        }
        period = observation->first_air_qs - signal->conflict_qs;
        if (period == 0u) {
            fcch_conflict_clear(signal);
            return;
        }
        if (period != signal->conflict_period_qs) {
            /* Keep this edge untrusted, but use the observed interval as the
             * next independent candidate.  A later equal interval may still
             * establish a real new lattice without accepting this mismatch. */
            fcch_conflict_store(signal, observation, capture_epoch, arfcn,
                                source, positional_residual, period);
            return;
        }
        fcch_anchor_store(signal, observation, capture_epoch,
                          acquisition->fcch_reset_generation,
                          fifo_generation, arfcn, source,
                          positional_residual, period,
                          "period-change-confirmed", coordinate);
        fcch_candidate_store(signal, acquisition, observation, capture_epoch,
                             fifo_generation, arfcn, source, coordinate);
        fcch_conflict_clear(signal);
        fcch_holdover_replace_from_anchor(signal);
        return;
    }

    /* No confirmed lattice exists in this acquisition.  Preserve the
     * original two-observation candidate behavior. */
    if (!fcch_candidate_matches(signal, arfcn, source) ||
        signal->candidate_residual_qs != positional_residual ||
        observation->first_air_qs <= signal->candidate_qs) {
        if (signal->anchor_valid)
            fcch_phase_trace_signal(
                DSP54_FCCH_PHASE_TRACE_ANCHOR_INVALIDATED, signal, 0, 1,
                "candidate-reseed", coordinate,
                acquisition->fcch_reset_generation, fifo_generation);
        fcch_anchor_clear(signal);
        fcch_conflict_clear(signal);
        fcch_candidate_store(signal, acquisition, observation, capture_epoch,
                             fifo_generation, arfcn, source, coordinate);
        return;
    }

    period = observation->first_air_qs - signal->candidate_qs;
    fcch_anchor_store(signal, observation, capture_epoch,
                      acquisition->fcch_reset_generation,
                      fifo_generation, arfcn, source,
                      positional_residual, period, "two-anchor-lattice",
                      coordinate);
    fcch_candidate_store(signal, acquisition, observation, capture_epoch,
                         fifo_generation, arfcn, source, coordinate);
}

void cobba_rf_fcch_feed_at(
    CobbaRadioAcquisition *acquisition,
    const struct CobbaRfSampleResult *sample_arg,
    uint32_t current_capture_epoch,
    uint32_t current_fifo_generation,
    const CobbaRfFcchTraceCoordinate *coordinate)
{
    const CobbaRfSampleResult *sample = sample_arg;
    CobbaRadioFcchSignal *signal;
    GsmRadioFcchDetectorSample detector_sample;
    GsmRadioFcchObservation observation;
    uint32_t capture_epoch;
    uint32_t fifo_generation;
    CobbaRfFcchEligibilityReason eligibility_reason;

    if (!acquisition || !sample)
        return;
    signal = &acquisition->fcch_signal;
    if (!signal->detector_ready)
        cobba_rf_fcch_reset(acquisition);
    signal = &acquisition->fcch_signal;

    /* A hidden PA09 block was already fed at physical production time.  Its
     * later consumer read still returns the original sample unchanged; only
     * detector ingestion is suppressed, once per exact source coordinate. */
    if (signal->hidden_feed_mask &&
        (sample->source_qs < signal->hidden_feed_first_qs ||
         sample->source_qs - signal->hidden_feed_first_qs >= 32u ||
         signal->owner_epoch != signal->hidden_feed_owner_epoch ||
         signal->counter_epoch != signal->hidden_feed_counter_epoch ||
         sample->source_arfcn != signal->hidden_feed_arfcn ||
         sample->source != (enum CobbaRfSampleSource)signal->hidden_feed_source ||
         (sample->capture_epoch ? sample->capture_epoch : current_capture_epoch)
             != signal->hidden_feed_capture_epoch ||
         (sample->source_block ? sample->source_block : current_fifo_generation)
             != signal->hidden_feed_source_block))
        fcch_hidden_feed_clear(signal);
    if (signal->hidden_feed_mask &&
        sample->source_qs >= signal->hidden_feed_first_qs &&
        sample->source_qs - signal->hidden_feed_first_qs < 32u &&
        sample->source_arfcn == signal->hidden_feed_arfcn &&
        sample->source == (enum CobbaRfSampleSource)signal->hidden_feed_source &&
        signal->owner_epoch == signal->hidden_feed_owner_epoch &&
        signal->counter_epoch == signal->hidden_feed_counter_epoch &&
        (sample->capture_epoch ? sample->capture_epoch : current_capture_epoch)
            == signal->hidden_feed_capture_epoch &&
        (sample->source_block ? sample->source_block : current_fifo_generation)
            == signal->hidden_feed_source_block) {
        unsigned offset = (unsigned)(sample->source_qs -
                                     signal->hidden_feed_first_qs);
        uint32_t bit = UINT32_C(1) << offset;
        if (signal->hidden_feed_mask & bit) {
            signal->hidden_feed_mask &= ~bit;
            if (!signal->hidden_feed_mask)
                fcch_hidden_feed_clear(signal);
            return;
        }
    }

    eligibility_reason = cobba_rf_fcch_sample_eligibility_reason(sample);
    if (eligibility_reason != COBBA_RF_FCCH_ELIGIBILITY_NONE) {
        fcch_eligibility_observe(signal, sample, current_capture_epoch,
                                 current_fifo_generation,
                                 eligibility_reason);
        fcch_run_reset(signal, "sample-ineligible", coordinate);
        return;
    }
    if (!signal->counters_valid) {
        signal->seen_fifo_dropped = sample->fifo_dropped;
        signal->seen_fifo_underruns = sample->fifo_underruns;
        signal->counters_valid = 1u;
    } else if (sample->fifo_dropped != signal->seen_fifo_dropped ||
               sample->fifo_underruns != signal->seen_fifo_underruns) {
        int counter_rebind =
            sample->fifo_dropped < signal->seen_fifo_dropped ||
            sample->fifo_underruns < signal->seen_fifo_underruns;

        signal->seen_fifo_dropped = sample->fifo_dropped;
        signal->seen_fifo_underruns = sample->fifo_underruns;
        if (counter_rebind)
            fcch_full_invalidate(signal, "counter-rebind", coordinate);
        else
            fcch_run_reset(signal, "fifo-counter-change", coordinate);
        return;
    }

    /* A retune may have left a confirmed lattice while the active detector
     * is empty.  Advance its physical-source floor before any new detector
     * pairing; a source/type change or qS rollback retires it immediately. */
    (void)fcch_holdover_observe(signal, sample, coordinate);

    capture_epoch = sample->capture_epoch
                  ? sample->capture_epoch : current_capture_epoch;
    fifo_generation = sample->source_block
                    ? sample->source_block : current_fifo_generation;
    if (!signal->last_sample_valid &&
        fcch_preserved_state_rebind(signal, sample))
        fcch_full_invalidate(signal, "physical-rebind", coordinate);
    if (signal->last_sample_valid) {
        FcchSampleRelation relation = fcch_sample_relation(
            signal->last_sample_qs, signal->last_sample_arfcn,
            signal->last_sample_source, signal->last_sample_capture_epoch,
            signal->last_sample_source_block, signal->last_sample_lane,
            sample, capture_epoch, fifo_generation);

        if (relation == FCCH_SAMPLE_FULL_REBIND)
            fcch_full_invalidate(signal, "source-rebind", coordinate);
        else if (relation == FCCH_SAMPLE_RUN_GAP)
            fcch_run_reset(signal, "source-discontinuity", coordinate);
        if (relation != FCCH_SAMPLE_CONTIGUOUS) {
            /* The eligible word starts a fresh physical run; it must not be
             * paired with a word before the gap or rollback. */
            fcch_pending_store(signal, sample, capture_epoch, fifo_generation);
            fcch_last_sample_store(signal, sample, capture_epoch,
                                   fifo_generation);
            return;
        }
    }
    if (!signal->pending_valid) {
        fcch_pending_store(signal, sample, capture_epoch, fifo_generation);
        fcch_last_sample_store(signal, sample, capture_epoch, fifo_generation);
        return;
    }
    {
        FcchSampleRelation relation = fcch_sample_relation(
            signal->pending_qs, signal->pending_arfcn,
            signal->pending_source, signal->pending_capture_epoch,
            signal->pending_source_block, signal->pending_lane, sample,
            capture_epoch, fifo_generation);

        if (relation == FCCH_SAMPLE_FULL_REBIND)
            fcch_full_invalidate(signal, "pair-rebind", coordinate);
        else if (relation == FCCH_SAMPLE_RUN_GAP)
            fcch_run_reset(signal, "pair-discontinuity", coordinate);
        if (relation != FCCH_SAMPLE_CONTIGUOUS) {
            fcch_pending_store(signal, sample, capture_epoch, fifo_generation);
            fcch_last_sample_store(signal, sample, capture_epoch,
                                   fifo_generation);
            return;
        }
    }

    if (signal->pending_lane == 'I') {
        detector_sample.i = signal->pending_i;
        detector_sample.q = (int16_t)sample->value;
        detector_sample.air_qs = signal->pending_qs;
    } else {
        detector_sample.i = (int16_t)sample->value;
        detector_sample.q = signal->pending_q;
        detector_sample.air_qs = sample->source_qs;
    }
    detector_sample.eligible = 1u;
    signal->pending_valid = 0u;
    fcch_last_sample_store(signal, sample, capture_epoch, fifo_generation);
    if (gsm_radio_fcch_detector_push(&signal->detector,
                                     &detector_sample, &observation)) {
        fcch_publish(signal, acquisition, &observation, capture_epoch,
                     fifo_generation, sample->source_arfcn,
                     (uint8_t)sample->source, coordinate);
        /* Keep the detector reported latch set for this continuous tone
         * episode, matching the passive observer.  Subsequent phase-valid
         * windows are ignored; the detector's own phase-break path clears
         * reported and seeds the next physical episode.  No GSM period or
         * model/ROM timing is used to re-arm it. */
    }
}

void cobba_rf_fcch_feed(CobbaRadioAcquisition *acquisition,
                        const struct CobbaRfSampleResult *sample,
                        uint32_t current_capture_epoch,
                        uint32_t current_fifo_generation)
{
    cobba_rf_fcch_feed_at(acquisition, sample, current_capture_epoch,
                          current_fifo_generation, NULL);
}

uint32_t cobba_rf_fcch_stream_epoch(
    const CobbaRadioAcquisition *acquisition)
{
    if (!acquisition || !acquisition->fcch_signal.detector_ready)
        return 0u;
    return acquisition->fcch_signal.counter_epoch;
}
