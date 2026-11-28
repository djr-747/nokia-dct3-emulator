#include "cobba_rf_phase_contract.h"

#include <limits.h>

static CobbaRfPhaseProjection phase_result(CobbaRfPhaseStatus status)
{
    CobbaRfPhaseProjection result = {0};

    result.status = status;
    result.valid = status == COBBA_RF_PHASE_VALID;
    return result;
}

static int fits_qs(unsigned __int128 value)
{
    return value <= (unsigned __int128)UINT64_MAX;
}

static unsigned __int128 abs_i128(__int128 value)
{
    return value < 0 ? (unsigned __int128)(-value)
                     : (unsigned __int128)value;
}

static int fits_delta(__int128 value)
{
    return value >= (__int128)INT64_MIN && value <= (__int128)INT64_MAX;
}

CobbaRfPhaseProjection cobba_rf_phase_project(
    const CobbaRfFcchPhaseAnchor *anchor,
    const CobbaRfPhaseRequest *request)
{
    CobbaRfPhaseProjection result;
    __int128 lattice_origin;
    __int128 target;
    __int128 diff;
    __int128 quotient;
    __int128 remainder;
    __int128 lower;
    __int128 upper;
    __int128 chosen;
    __int128 delta;
    unsigned __int128 lower_distance;
    unsigned __int128 upper_distance;
    int lower_fits;
    int upper_fits;

    result = phase_result(COBBA_RF_PHASE_INVALID);
    if (!anchor || !request || !anchor->validated || !anchor->physical ||
        anchor->fcch_period_qs == 0u)
        return result;
    if (anchor->owner_epoch != request->owner_epoch ||
        anchor->counter_epoch != request->counter_epoch ||
        anchor->stream_epoch != request->stream_epoch) {
        result.status = COBBA_RF_PHASE_EPOCH_MISMATCH;
        return result;
    }
    if (anchor->source_arfcn != request->requested_arfcn) {
        result.status = COBBA_RF_PHASE_ARFCN_MISMATCH;
        return result;
    }
    if (anchor->confidence < request->min_confidence) {
        result.status = COBBA_RF_PHASE_LOW_CONFIDENCE;
        return result;
    }
    if (request->request_qs > anchor->valid_until_qs) {
        result.status = COBBA_RF_PHASE_STALE;
        return result;
    }

    /* Normalize the observed anchor to its frame origin, then add the exact
     * request residual.  The resulting candidates are the same-residual
     * members of the signal-observed FCCH lattice; the request's actual
     * source coordinate, not a caller-selected phase cursor, chooses the
     * nearest member. */
    lattice_origin = (__int128)anchor->fcch_qs -
                     (__int128)anchor->residual_qs;
    target = lattice_origin + (__int128)request->residual_qs;
    diff = (__int128)request->request_qs - target;
    quotient = diff / (__int128)anchor->fcch_period_qs;
    remainder = diff % (__int128)anchor->fcch_period_qs;
    if (remainder < 0)
        --quotient;
    lower = target + quotient * (__int128)anchor->fcch_period_qs;
    upper = lower + (__int128)anchor->fcch_period_qs;
    lower_fits = lower >= 0 && fits_qs((unsigned __int128)lower);
    upper_fits = upper >= 0 && fits_qs((unsigned __int128)upper);
    if (!lower_fits && !upper_fits)
        return phase_result(COBBA_RF_PHASE_OVERFLOW);
    if (lower_fits && upper_fits) {
        lower_distance = abs_i128((__int128)request->request_qs - lower);
        upper_distance = abs_i128((__int128)request->request_qs - upper);
        if (lower_distance == upper_distance)
            return phase_result(COBBA_RF_PHASE_AMBIGUOUS);
        chosen = lower_distance < upper_distance ? lower : upper;
    } else {
        chosen = lower_fits ? lower : upper;
    }
    delta = chosen - (__int128)request->request_qs;
    if (!fits_delta(delta))
        return phase_result(COBBA_RF_PHASE_OVERFLOW);

    result = phase_result(COBBA_RF_PHASE_VALID);
    result.projected_qs = (uint64_t)chosen;
    result.delta_qs = (int64_t)delta;
    result.residual_qs = request->residual_qs;
    return result;
}

CobbaRfPhaseStatus cobba_rf_phase_target_from_edge(
    uint64_t edge_qs, uint64_t request_origin_qs,
    uint64_t request_residual_qs, uint64_t *target_qs)
{
    if (target_qs)
        *target_qs = 0u;
    if (!target_qs || edge_qs < request_origin_qs)
        return COBBA_RF_PHASE_INVALID;
    if (edge_qs > UINT64_MAX - request_residual_qs)
        return COBBA_RF_PHASE_OVERFLOW;
    *target_qs = edge_qs + request_residual_qs;
    return COBBA_RF_PHASE_VALID;
}

const char *cobba_rf_phase_status_name(CobbaRfPhaseStatus status)
{
    switch (status) {
    case COBBA_RF_PHASE_VALID: return "valid";
    case COBBA_RF_PHASE_INVALID: return "invalid";
    case COBBA_RF_PHASE_EPOCH_MISMATCH: return "epoch-mismatch";
    case COBBA_RF_PHASE_ARFCN_MISMATCH: return "arfcn-mismatch";
    case COBBA_RF_PHASE_LOW_CONFIDENCE: return "low-confidence";
    case COBBA_RF_PHASE_STALE: return "stale";
    case COBBA_RF_PHASE_AMBIGUOUS: return "ambiguous";
    case COBBA_RF_PHASE_OVERFLOW: return "overflow";
    default: return "unknown";
    }
}
