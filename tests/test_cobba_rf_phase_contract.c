#include <stdio.h>

#include "hw/cobba/cobba_rf_phase_contract.h"

static unsigned failures;

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
        ++failures; \
    } \
} while (0)

static CobbaRfFcchPhaseAnchor anchor_base(void)
{
    CobbaRfFcchPhaseAnchor anchor = {
        .owner_epoch = 7u,
        .counter_epoch = 11u,
        .stream_epoch = 19u,
        .fcch_qs = 100125u,
        .fcch_period_qs = 50000u,
        .residual_qs = 125,
        .source_arfcn = 1u,
        .confidence = 64u,
        .valid_until_qs = UINT64_MAX,
        .validated = 1u,
        .physical = 1u,
    };
    return anchor;
}

static CobbaRfPhaseRequest request_base(void)
{
    CobbaRfPhaseRequest request = {
        .owner_epoch = 7u,
        .counter_epoch = 11u,
        .stream_epoch = 19u,
        .request_qs = 100125u,
        .residual_qs = 125,
        .requested_arfcn = 1u,
        .min_confidence = 32u,
    };
    return request;
}

static void test_generic_frame_offsets_and_residual(void)
{
    CobbaRfFcchPhaseAnchor anchor = anchor_base();
    CobbaRfPhaseRequest request = request_base();
    CobbaRfPhaseProjection projection;

    /* Same signal coordinate: no correction. */
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.valid);
    CHECK(projection.status == COBBA_RF_PHASE_VALID);
    CHECK(projection.delta_qs == 0);
    CHECK(projection.projected_qs == 100125u);
    CHECK(projection.residual_qs == 125);

    /* The request is 5000 qS after the nearest F-frame on a 50000-qS FCCH
     * lattice; the source coordinate itself derives the signed -5000 delta. */
    request.request_qs = 105125u;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.valid);
    CHECK(projection.delta_qs == -5000);
    CHECK(projection.projected_qs == 100125u);
    CHECK(projection.residual_qs == 125);

    /* The request is 5000 qS before the nearest F-frame; the same contract returns
     * +5000 without a model- or ROM-specific case. */
    request.request_qs = 95125u;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.valid);
    CHECK(projection.delta_qs == 5000);
    CHECK(projection.projected_qs == 100125u);

    /* A changed residual moves the projected coordinate but is copied
     * exactly; it is never rounded to the anchor residual. */
    request.request_qs = 100177u;
    request.residual_qs = 177;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.valid);
    CHECK(projection.projected_qs == 100177u);
    CHECK(projection.delta_qs == 0);
    CHECK(projection.residual_qs == 177);
}

static void test_tie_is_ambiguous(void)
{
    CobbaRfFcchPhaseAnchor anchor = anchor_base();
    CobbaRfPhaseRequest request = request_base();
    CobbaRfPhaseProjection projection;

    request.request_qs = 125125u;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(!projection.valid);
    CHECK(projection.status == COBBA_RF_PHASE_AMBIGUOUS);
}

static void test_non_adjacent_lattice_cycles(void)
{
    CobbaRfFcchPhaseAnchor anchor = anchor_base();
    CobbaRfPhaseRequest request = request_base();
    CobbaRfPhaseProjection projection;

    /* The contract must retain the measured 50000-qS lattice rather than
     * accidentally treating each 5000-qS GSM frame as an F-frame repeat. */
    request.request_qs = 200125u;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.valid);
    CHECK(projection.projected_qs == 200125u);
    CHECK(projection.delta_qs == 0);

    request.request_qs = 205125u;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.valid);
    CHECK(projection.projected_qs == 200125u);
    CHECK(projection.delta_qs == -5000);
}

static void test_epoch_and_channel_invalidation(void)
{
    CobbaRfFcchPhaseAnchor anchor = anchor_base();
    CobbaRfPhaseRequest request = request_base();
    CobbaRfPhaseProjection projection;

    request.owner_epoch++;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.status == COBBA_RF_PHASE_EPOCH_MISMATCH);
    request = request_base();
    request.counter_epoch++;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.status == COBBA_RF_PHASE_EPOCH_MISMATCH);
    request = request_base();
    request.stream_epoch++;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.status == COBBA_RF_PHASE_EPOCH_MISMATCH);
    request = request_base();
    request.requested_arfcn = 2u;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.status == COBBA_RF_PHASE_ARFCN_MISMATCH);
}

static void test_confidence_stale_and_invalid_anchor(void)
{
    CobbaRfFcchPhaseAnchor anchor = anchor_base();
    CobbaRfPhaseRequest request = request_base();
    CobbaRfPhaseProjection projection;

    anchor.confidence = 31u;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.status == COBBA_RF_PHASE_LOW_CONFIDENCE);

    anchor = anchor_base();
    anchor.valid_until_qs = 100124u;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.status == COBBA_RF_PHASE_STALE);

    anchor = anchor_base();
    anchor.validated = 0u;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.status == COBBA_RF_PHASE_INVALID);
    anchor = anchor_base();
    anchor.physical = 0u;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.status == COBBA_RF_PHASE_INVALID);
    anchor = anchor_base();
    anchor.fcch_period_qs = 0u;
    projection = cobba_rf_phase_project(&anchor, &request);
    CHECK(projection.status == COBBA_RF_PHASE_INVALID);
}

static void test_live_edge_target_is_not_lattice_projection(void)
{
    uint64_t target = 99u;

    /* A speculative old lattice member is intentionally irrelevant: only
     * the next physically confirmed edge at/after origin arms a target. */
    CHECK(cobba_rf_phase_target_from_edge(
              100501u, 100000u, 37u, &target) == COBBA_RF_PHASE_VALID);
    CHECK(target == 100538u);
    CHECK(cobba_rf_phase_target_from_edge(
              99501u, 100000u, 37u, &target) == COBBA_RF_PHASE_INVALID);
    CHECK(target == 0u);
    CHECK(cobba_rf_phase_target_from_edge(
              UINT64_MAX - 10u, UINT64_MAX - 20u, 11u,
              &target) == COBBA_RF_PHASE_OVERFLOW);
    CHECK(target == 0u);
}

int main(void)
{
    test_generic_frame_offsets_and_residual();
    test_tie_is_ambiguous();
    test_non_adjacent_lattice_cycles();
    test_epoch_and_channel_invalidation();
    test_confidence_stale_and_invalid_anchor();
    test_live_edge_target_is_not_lattice_projection();
    if (failures) {
        fprintf(stderr, "COBBA RF phase contract tests: %u failures\n", failures);
        return 1;
    }
    puts("COBBA RF phase contract tests: PASS");
    return 0;
}
