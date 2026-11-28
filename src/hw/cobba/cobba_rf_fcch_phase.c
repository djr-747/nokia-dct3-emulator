#include "hw/cobba/cobba_rf_fcch.h"
#include "hw/cobba/cobba_rf_fcch_internal.h"

#include <limits.h>
#include <string.h>

#include "mad2/cobba.h"

enum { COBBA_RF_FCCH_VALID_PERIODS = 2u };

static int fcch_physical_source(uint8_t source)
{
    return source == COBBA_RF_SAMPLE_SOURCE_FIFO ||
           source == COBBA_RF_SAMPLE_SOURCE_CAPTURE;
}

static int fcch_anchor_valid_until_qs(uint64_t anchor_qs,
                                      uint64_t period_qs,
                                      uint64_t *valid_until_qs)
{
    uint64_t span;

    if (!valid_until_qs || period_qs == 0u ||
        period_qs > UINT64_MAX / COBBA_RF_FCCH_VALID_PERIODS)
        return 0;
    span = period_qs * COBBA_RF_FCCH_VALID_PERIODS;
    if (anchor_qs > UINT64_MAX - span)
        return 0;
    *valid_until_qs = anchor_qs + span;
    return 1;
}

static int fcch_diagnostic_transport_diverges(
    const struct CobbaRfOwner *owner, unsigned words)
{
    uint64_t start;
    /* The normal physical producer preserves a seeded cursor only when the
     * diagnostic source-contiguous mode is active during SCH capture.  The
     * production query deliberately does not reproduce that knob-dependent
     * cursor; fail closed when it would predict a different source origin. */
    if (!owner || !owner->bts || !owner->radio || !owner->handset ||
        !owner->observer || !owner->bts_on || !owner->bts_phase_qs ||
        !owner->bts_emit_qs || !*owner->bts_on ||
        !owner->observer->source_contig_on ||
        !owner->radio->acquisition.sch_capture_armed ||
        !owner->handset->source_seeded)
        return 0;
    start = owner->bts->clock.qs > (uint64_t)words
          ? owner->bts->clock.qs - (uint64_t)words : 0u;
    return *owner->bts_emit_qs < start;
}
int cobba_rf_fcch_source_window_qs(
    const struct CobbaRfOwner *owner, unsigned words,
    uint64_t *window_qs, uint64_t *current_qs)
{
    uint64_t clock_qs;
    uint64_t phase;
    uint64_t start;
    uint64_t emit;
    if (!owner || !owner->bts || !owner->radio ||
        !window_qs || !current_qs || words != 32u ||
        !owner->bts_phase_qs || !owner->bts_emit_qs)
        return 0;
    /* Capture readout may deliberately re-anchor the producer cursor at a
     * latched image boundary; no PA09 projection may infer a live source
     * coordinate across that transport handoff. */
    if (owner->radio->capture_active || owner->radio->capture_release_anchor)
        return 0;
    clock_qs = owner->bts->clock.qs;
    phase = (uint64_t)*owner->bts_phase_qs;
    if (clock_qs > UINT64_MAX - phase)
        return 0;
    *current_qs = clock_qs + phase;
    start = clock_qs > (uint64_t)words
          ? clock_qs - (uint64_t)words : 0u;
    emit = *owner->bts_emit_qs;
    if (fcch_diagnostic_transport_diverges(owner, words))
        return 0;
    /* Mirror the normal physical 32-word producer's default source-start
     * rule, but keep this read-only query free of observer/source-contiguous
     * knobs.  The producer clamps an unseeded/lagging emit cursor to the
     * current master window and backs up one word when the phase would start
     * current master window and backs up one word when the phase would start
     * on Q; the same parity rule keeps the query at I. */
    if (owner->bts_on && *owner->bts_on && emit < start) {
        emit = start;
        if (((emit & 1u) ^ (phase & 1u)) != 0u && emit != 0u)
            --emit;
    }
    if (emit > UINT64_MAX - phase)
        return 0;
    *window_qs = emit + phase;
    return 1;
}
static void fcch_phase_query_failure_set(
    CobbaRfFcchPhaseQueryFailure *failure,
    CobbaRfFcchPhaseQueryFailure value)
{
    if (failure)
        *failure = value;
}
const char *cobba_rf_fcch_phase_query_failure_name(
    CobbaRfFcchPhaseQueryFailure failure)
{
    static const char *const names[] = {
        "none", "input", "source-unavailable", "no-anchor-holdover",
        "identity-epoch", "source-arfcn", "request-source-floor",
        "period", "overflow", "projection", "validity-expiry"
    };
    return (unsigned)failure < sizeof names / sizeof names[0]
        ? names[failure] : "unknown";
}
static CobbaRfFcchPhaseQueryFailure fcch_projection_failure(
    CobbaRfPhaseStatus status)
{
    if (status == COBBA_RF_PHASE_OVERFLOW)
        return COBBA_RF_FCCH_PHASE_QUERY_FAILURE_OVERFLOW;
    if (status == COBBA_RF_PHASE_STALE)
        return COBBA_RF_FCCH_PHASE_QUERY_FAILURE_VALIDITY_EXPIRY;
    if (status == COBBA_RF_PHASE_EPOCH_MISMATCH)
        return COBBA_RF_FCCH_PHASE_QUERY_FAILURE_IDENTITY_EPOCH;
    if (status == COBBA_RF_PHASE_ARFCN_MISMATCH)
        return COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_ARFCN;
    return COBBA_RF_FCCH_PHASE_QUERY_FAILURE_PROJECTION;
}
int cobba_rf_fcch_phase_query_ex(
    const struct CobbaRfOwner *owner, uint64_t request_qs,
    uint16_t requested_arfcn, CobbaRfFcchPhaseAnchor *anchor,
    CobbaRfPhaseRequest *request, CobbaRfPhaseProjection *projection,
    CobbaRfFcchPhaseQueryFailure *failure)
{
    CobbaRadioFcchSignal *signal;
    uint64_t residual;
    uint64_t valid_until_qs;
    uint64_t rolled_anchor_qs;
    uint64_t roll_count;
    CobbaRfFcchPhaseAnchor holdover_anchor;
    uint32_t stream_epoch;
    CobbaRfFcchPhaseQueryFailure anchor_failure =
        COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NONE;
    fcch_phase_query_failure_set(
        failure, COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NONE);
    if (anchor)
        memset(anchor, 0, sizeof *anchor);
    if (request)
        memset(request, 0, sizeof *request);
    if (projection)
        memset(projection, 0, sizeof *projection);
    if (!owner || !owner->radio || !owner->radio->acquisition.rpf ||
        !anchor || !request || !projection) {
        fcch_phase_query_failure_set(
            failure, COBBA_RF_FCCH_PHASE_QUERY_FAILURE_INPUT);
        return 0;
    }
    if (owner->radio->capture_active || owner->radio->capture_release_anchor ||
        fcch_diagnostic_transport_diverges(owner, 32u)) {
        fcch_phase_query_failure_set(
            failure, COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_UNAVAILABLE);
        return 0;
    }
    signal = &owner->radio->acquisition.fcch_signal;
    stream_epoch = cobba_rf_fcch_stream_epoch(&owner->radio->acquisition);
    if (!signal->detector_ready || stream_epoch == 0u) {
        fcch_phase_query_failure_set(
            failure, COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NO_ANCHOR_HOLDOVER);
        return 0;
    }
    if (signal->anchor_valid &&
        (signal->anchor_owner_epoch == 0u ||
        signal->anchor_counter_epoch == 0u ||
        signal->anchor_stream_epoch == 0u || stream_epoch == 0u ||
        signal->anchor_owner_epoch != signal->owner_epoch ||
        signal->anchor_counter_epoch != signal->counter_epoch ||
        signal->anchor_stream_epoch != stream_epoch ||
        signal->anchor_stream_epoch != signal->anchor_counter_epoch ||
        signal->anchor_arfcn > 1023u ||
        signal->anchor_arfcn != requested_arfcn ||
        (signal->anchor_source != COBBA_RF_SAMPLE_SOURCE_FIFO &&
         signal->anchor_source != COBBA_RF_SAMPLE_SOURCE_CAPTURE) ||
        signal->lattice_period_qs == 0u)) {
        if (signal->anchor_owner_epoch == 0u ||
            signal->anchor_counter_epoch == 0u ||
            signal->anchor_stream_epoch == 0u || stream_epoch == 0u ||
            signal->anchor_owner_epoch != signal->owner_epoch ||
            signal->anchor_counter_epoch != signal->counter_epoch ||
            signal->anchor_stream_epoch != stream_epoch ||
            signal->anchor_stream_epoch != signal->anchor_counter_epoch)
            anchor_failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_IDENTITY_EPOCH;
        else if (signal->anchor_arfcn > 1023u ||
                 signal->anchor_arfcn != requested_arfcn)
            anchor_failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_ARFCN;
        else if (signal->anchor_source != COBBA_RF_SAMPLE_SOURCE_FIFO &&
                 signal->anchor_source != COBBA_RF_SAMPLE_SOURCE_CAPTURE)
            anchor_failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_UNAVAILABLE;
        else
            anchor_failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_PERIOD;
        /* An active anchor is preferred, but a current ARFCN mismatch must
         * not turn it into a cross-channel answer.  A held physical lattice
         * below may still be valid for the requested return channel. */
    } else if (signal->anchor_valid) {
        if (!fcch_anchor_valid_until_qs(signal->anchor_qs,
                                        signal->lattice_period_qs,
                                        &valid_until_qs)) {
            fcch_phase_query_failure_set(
                failure, COBBA_RF_FCCH_PHASE_QUERY_FAILURE_OVERFLOW);
            return 0;
        }
        residual = request_qs % (uint64_t)(unsigned)owner->radio->acquisition.rpf;
        anchor->owner_epoch = signal->anchor_owner_epoch;
        anchor->counter_epoch = signal->anchor_counter_epoch;
        anchor->stream_epoch = signal->anchor_stream_epoch;
        anchor->fcch_qs = signal->anchor_qs;
        anchor->fcch_period_qs = signal->lattice_period_qs;
        anchor->residual_qs = signal->anchor_residual_qs;
        anchor->source_arfcn = signal->anchor_arfcn;
        anchor->confidence = signal->anchor_confidence;
        anchor->valid_until_qs = valid_until_qs;
        anchor->validated = 1u;
        anchor->physical = 1u;
        request->owner_epoch = signal->anchor_owner_epoch;
        request->counter_epoch = signal->anchor_counter_epoch;
        request->stream_epoch = signal->anchor_stream_epoch;
        request->request_qs = request_qs;
        request->residual_qs = (int64_t)residual;
        request->requested_arfcn = requested_arfcn;
        request->min_confidence = 1u;
        *projection = cobba_rf_phase_project(anchor, request);
        if (!projection->valid)
            fcch_phase_query_failure_set(
                failure, fcch_projection_failure(projection->status));
        return projection->valid;
    }
    /* Holdover is only an answer for the same requested physical channel and
     * a strictly later source coordinate.  The caller's request coordinate is
     * the admitted FIFO/CAPTURE origin; no BTS clock or fixed phase is used. */
    if (!signal->holdover_valid ||
        !fcch_physical_source(signal->holdover_source) ||
        signal->holdover_lattice_epoch == 0u ||
        signal->holdover_validation_owner_epoch != signal->owner_epoch ||
        signal->holdover_validation_counter_epoch != signal->counter_epoch ||
        signal->holdover_arfcn > 1023u ||
        requested_arfcn != signal->holdover_arfcn ||
        signal->holdover_period_qs == 0u ||
        request_qs <= signal->holdover_last_source_qs) {
        CobbaRfFcchPhaseQueryFailure holdover_failure =
            COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NO_ANCHOR_HOLDOVER;
        if (!signal->holdover_valid ||
            !fcch_physical_source(signal->holdover_source) ||
            signal->holdover_lattice_epoch == 0u)
            holdover_failure = anchor_failure !=
                COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NONE ? anchor_failure :
                COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NO_ANCHOR_HOLDOVER;
        else if (signal->holdover_validation_owner_epoch != signal->owner_epoch ||
                 signal->holdover_validation_counter_epoch != signal->counter_epoch)
            holdover_failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_IDENTITY_EPOCH;
        else if (signal->holdover_arfcn > 1023u ||
                 requested_arfcn != signal->holdover_arfcn)
            holdover_failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_ARFCN;
        else if (signal->holdover_period_qs == 0u)
            holdover_failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_PERIOD;
        else
            holdover_failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_REQUEST_SOURCE_FLOOR;
        fcch_phase_query_failure_set(failure, holdover_failure);
        return 0;
    }
    rolled_anchor_qs = signal->holdover_anchor_qs;
    roll_count = 0u;
    if (request_qs > rolled_anchor_qs) {
        roll_count = (request_qs - rolled_anchor_qs) /
                     signal->holdover_period_qs;
        if (roll_count >
            (UINT64_MAX - rolled_anchor_qs) /
                signal->holdover_period_qs) {
            fcch_holdover_clear(signal);
            fcch_phase_query_failure_set(
                failure, COBBA_RF_FCCH_PHASE_QUERY_FAILURE_OVERFLOW);
            return 0;
        }
        rolled_anchor_qs += roll_count * signal->holdover_period_qs;
    }
    memset(&holdover_anchor, 0, sizeof holdover_anchor);
    holdover_anchor.owner_epoch = signal->owner_epoch;
    holdover_anchor.counter_epoch = signal->counter_epoch;
    holdover_anchor.stream_epoch = stream_epoch;
    holdover_anchor.fcch_qs = rolled_anchor_qs;
    holdover_anchor.fcch_period_qs = signal->holdover_period_qs;
    holdover_anchor.residual_qs = signal->holdover_residual_qs;
    holdover_anchor.source_arfcn = signal->holdover_arfcn;
    holdover_anchor.confidence = signal->holdover_confidence;
    holdover_anchor.valid_until_qs = UINT64_MAX;
    holdover_anchor.validated = 1u;
    holdover_anchor.physical = 1u;
    residual = request_qs % (uint64_t)(unsigned)owner->radio->acquisition.rpf;
    anchor->owner_epoch = holdover_anchor.owner_epoch;
    anchor->counter_epoch = holdover_anchor.counter_epoch;
    anchor->stream_epoch = holdover_anchor.stream_epoch;
    anchor->fcch_qs = holdover_anchor.fcch_qs;
    anchor->fcch_period_qs = holdover_anchor.fcch_period_qs;
    anchor->residual_qs = holdover_anchor.residual_qs;
    anchor->source_arfcn = holdover_anchor.source_arfcn;
    anchor->confidence = holdover_anchor.confidence;
    anchor->valid_until_qs = holdover_anchor.valid_until_qs;
    anchor->validated = holdover_anchor.validated;
    anchor->physical = holdover_anchor.physical;
    request->owner_epoch = holdover_anchor.owner_epoch;
    request->counter_epoch = holdover_anchor.counter_epoch;
    request->stream_epoch = holdover_anchor.stream_epoch;
    request->request_qs = request_qs;
    request->residual_qs = (int64_t)residual;
    request->requested_arfcn = requested_arfcn;
    request->min_confidence = 1u;
    *projection = cobba_rf_phase_project(&holdover_anchor, request);
    if (!projection->valid) {
        fcch_phase_query_failure_set(
            failure, fcch_projection_failure(projection->status));
        if (projection->status == COBBA_RF_PHASE_OVERFLOW)
            fcch_holdover_clear(signal);
    }
    return projection->valid;
}
int cobba_rf_fcch_phase_query(
    const struct CobbaRfOwner *owner, uint64_t request_qs,
    uint16_t requested_arfcn, CobbaRfFcchPhaseAnchor *anchor,
    CobbaRfPhaseRequest *request, CobbaRfPhaseProjection *projection)
{
    return cobba_rf_fcch_phase_query_ex(
        owner, request_qs, requested_arfcn, anchor, request, projection,
        NULL);
}
