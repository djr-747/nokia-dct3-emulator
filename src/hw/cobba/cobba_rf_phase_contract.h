#ifndef HW_COBBA_RF_PHASE_CONTRACT_H
#define HW_COBBA_RF_PHASE_CONTRACT_H

#include <stdint.h>

/* Pure projection contract for mapping a PA09/P27 request to a physical
 * FCCH-derived F-frame lattice.  The caller supplies the signal detector's
 * validated anchor, including its measured FCCH period and stable acquisition
 * stream epoch; this module never
 * consults a model, ROM, BTS schedule, clock, FIFO, or environment. */
typedef enum CobbaRfPhaseStatus {
    COBBA_RF_PHASE_VALID = 0,
    COBBA_RF_PHASE_INVALID,
    COBBA_RF_PHASE_EPOCH_MISMATCH,
    COBBA_RF_PHASE_ARFCN_MISMATCH,
    COBBA_RF_PHASE_LOW_CONFIDENCE,
    COBBA_RF_PHASE_STALE,
    COBBA_RF_PHASE_AMBIGUOUS,
    COBBA_RF_PHASE_OVERFLOW
} CobbaRfPhaseStatus;

typedef struct CobbaRfFcchPhaseAnchor {
    uint64_t owner_epoch;
    uint32_t counter_epoch;
    uint32_t stream_epoch; /* Stable acquisition stream epoch. */
    uint64_t fcch_qs;       /* Absolute first FCCH signal coordinate. */
    uint64_t fcch_period_qs; /* Measured FCCH lattice period, not a model knob. */
    int64_t residual_qs;    /* Detector residual carried by fcch_qs. */
    uint16_t source_arfcn;
    uint32_t confidence;
    uint64_t valid_until_qs; /* Inclusive; UINT64_MAX means no expiry. */
    uint8_t validated;      /* Physical detector accepted this anchor. */
    uint8_t physical;       /* Source was a physical RF producer event. */
} CobbaRfFcchPhaseAnchor;

typedef struct CobbaRfPhaseRequest {
    uint64_t owner_epoch;
    uint32_t counter_epoch;
    uint32_t stream_epoch; /* Must match the anchor's stable stream epoch. */
    uint64_t request_qs;     /* Actual PA09/P27 source-window origin. */
    int64_t residual_qs;     /* Must be copied exactly to the projection. */
    uint16_t requested_arfcn;
    uint32_t min_confidence;
} CobbaRfPhaseRequest;

typedef struct CobbaRfPhaseProjection {
    CobbaRfPhaseStatus status;
    uint8_t valid;
    uint64_t projected_qs;
    int64_t delta_qs;        /* signed correction to nearest lattice member. */
    int64_t residual_qs;     /* Exact request residual, never rounded. */
} CobbaRfPhaseProjection;

CobbaRfPhaseProjection cobba_rf_phase_project(
    const CobbaRfFcchPhaseAnchor *anchor,
    const CobbaRfPhaseRequest *request);

/* Live-edge request mapping.  Unlike lattice projection this accepts only a
 * physically confirmed edge at or after the immutable request origin, then
 * adds the request's exact within-frame residual with checked arithmetic. */
CobbaRfPhaseStatus cobba_rf_phase_target_from_edge(
    uint64_t edge_qs, uint64_t request_origin_qs,
    uint64_t request_residual_qs, uint64_t *target_qs);

const char *cobba_rf_phase_status_name(CobbaRfPhaseStatus status);

#endif /* HW_COBBA_RF_PHASE_CONTRACT_H */
