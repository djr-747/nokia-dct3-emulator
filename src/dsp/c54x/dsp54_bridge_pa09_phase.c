#include "dsp54_bridge_rf_edge.h"

#include "dsp54_bridge_diag.h"
#include "dsp54_rf_schedule_trace.h"
#include "dsp54_rf_edge_contract.h"
#include "dsp54_rf_monitor_bridge.h"
#include "dsp54_bridge_prelude.h"
#include "dsp/host/dsp54_synth_trace.h"
#include "dsp54_rf_synth.h"
#include "dsp54_bridge_synth.h"
#include "dsp54_descriptor_oracle.h"
#include "gsm/radio/clocks.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "hw/cobba/cobba_rf_phase_contract.h"
#include "hw/cobba/cobba_rf_fcch.h"
#include "harness/diagnostics/dsp54_diag_edge_io.h"
#include "harness/diagnostics/dsp54_rf_signal_join.h"
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
void dsp54_bridge_pa09_probe_phase_clear(Dsp54Pa09CompareState *state)
{
    if (!state)
        return;
    state->phase_request_qs = 0u;
    state->phase_projected_qs = 0u;
    state->phase_target_qs = 0u;
    state->phase_period_qs = 0u;
    state->phase_valid_until_qs = 0u;
    state->phase_request_residual_qs = 0u;
    state->phase_delta_qs = 0;
    state->phase_owner_epoch = 0u;
    state->phase_reset_generation = 0u;
    state->phase_counter_epoch = 0u;
    state->phase_stream_epoch = 0u;
    state->phase_arfcn = 0u;
    state->phase_queued = 0u;
    state->phase_deferred = 0u;
    state->phase_capture_pending = 0u;
    state->live_edge_state = DSP54_PA09_LIVE_EDGE_NONE;
    state->live_edge_trace_reason = DSP54_PA09_LIVE_EDGE_TRACE_NONE;
}


static int pa09_probe_phase_identity_matches(
    const Dsp54Pa09CompareState *state, uint64_t owner_epoch,
    uint32_t counter_epoch, uint32_t stream_epoch, uint16_t arfcn)
{
    return state && state->phase_owner_epoch == owner_epoch &&
           state->phase_counter_epoch == counter_epoch &&
           state->phase_stream_epoch == stream_epoch &&
           state->phase_arfcn == arfcn;
}

static int pa09_probe_phase_target_after(
    uint64_t projected_qs, uint64_t request_qs, uint64_t period_qs,
    uint64_t *target_qs)
{
    uint64_t target = projected_qs;
    uint64_t distance;
    uint64_t periods;

    if (!target_qs || !period_qs)
        return 0;
    if (target <= request_qs) {
        distance = request_qs - target;
        periods = distance / period_qs;
        /* The selected member must be strictly after the acquisition
         * request.  Exact equality therefore rolls one full measured period
         * too, matching the origin contract used by capture release. */
        if (periods == UINT64_MAX)
            return 0;
        ++periods;
        if (periods > (UINT64_MAX - target) / period_qs)
            return 0;
        target += periods * period_qs;
    }
    if (target <= request_qs)
        return 0;
    *target_qs = target;
    return 1;
}

static int pa09_probe_phase_roll_after(
    Dsp54Pa09CompareState *state, uint64_t request_qs)
{
    uint64_t distance;
    uint64_t periods;

    if (!state || !state->phase_period_qs ||
        request_qs <= state->phase_target_qs)
        return 1;
    distance = request_qs - state->phase_target_qs;
    periods = distance / state->phase_period_qs;
    if (distance % state->phase_period_qs)
        ++periods;
    if (!periods || periods >
            (UINT64_MAX - state->phase_target_qs) /
                state->phase_period_qs)
        return 0;
    state->phase_target_qs += periods * state->phase_period_qs;
    return state->phase_target_qs > request_qs;
}

int dsp54_bridge_pa09_probe_phase_defer_until(
    Dsp54BridgeCtx *ctx, uint64_t request_qs,
    const CobbaRfPhaseProjection *projection,
    uint64_t period_qs, uint64_t valid_until_qs, uint64_t owner_epoch,
    uint32_t counter_epoch, uint32_t stream_epoch, uint16_t arfcn)
{
    Dsp54Pa09CompareState *state;
    uint64_t projected_qs;
    uint64_t target_qs;
    __int128 signed_delta;

    if (!ctx || !ctx->pa09_compare.inflight)
        return 0;
    state = &ctx->pa09_compare;
    if (!projection || !period_qs || !valid_until_qs) {
        dsp54_bridge_pa09_probe_phase_clear(state);
        return 0;
    }

    /* Once a future opportunity has been accepted, an intermediate query can
     * legitimately land on the measured-lattice midpoint.  That projection
     * is ambiguous by contract, but it is not a signal/stream discontinuity;
     * keep the original target and let this ordinary 32-qS attempt finish.
     * Identity/expiry checks below still retire stale queued state. */
    if (state->phase_queued &&
        (projection->status != COBBA_RF_PHASE_VALID || !projection->valid)) {
        if (!pa09_probe_phase_identity_matches(state, owner_epoch,
                                               counter_epoch, stream_epoch,
                                               arfcn) ||
            state->phase_period_qs != period_qs ||
            request_qs > state->phase_valid_until_qs ||
            request_qs > valid_until_qs ||
            projection->status != COBBA_RF_PHASE_AMBIGUOUS) {
            dsp54_bridge_pa09_probe_phase_clear(state);
            return 0;
        }
        if (valid_until_qs < state->phase_valid_until_qs)
            state->phase_valid_until_qs = valid_until_qs;
        if (request_qs == state->phase_target_qs) {
            dsp54_bridge_pa09_probe_phase_clear(state);
            return 0;
        }
        if (request_qs > state->phase_target_qs &&
            !pa09_probe_phase_roll_after(state, request_qs)) {
            dsp54_bridge_pa09_probe_phase_clear(state);
            return 0;
        }
        if (state->phase_target_qs > state->phase_valid_until_qs) {
            dsp54_bridge_pa09_probe_phase_clear(state);
            return 0;
        }
        state->phase_deferred = 0u;
        return 0;
    }
    if (projection->status != COBBA_RF_PHASE_VALID || !projection->valid) {
        dsp54_bridge_pa09_probe_phase_clear(state);
        return 0;
    }
    projected_qs = projection->projected_qs;
    signed_delta = (__int128)projected_qs - (__int128)request_qs;
    if (signed_delta < INT64_MIN || signed_delta > INT64_MAX) {
        dsp54_bridge_pa09_probe_phase_clear(state);
        return 0;
    }

    /* A queued opportunity belongs to one detector/counter/channel lifetime.
     * A discontinuity retires it; the current due attempt then completes by
     * the ordinary producer path and a later due may queue the new anchor. */
    if (state->phase_queued &&
        (!pa09_probe_phase_identity_matches(state, owner_epoch,
                                            counter_epoch, stream_epoch,
                                            arfcn) ||
         state->phase_period_qs != period_qs)) {
        dsp54_bridge_pa09_probe_phase_clear(state);
        return 0;
    }

    if (!state->phase_queued) {
        if (!pa09_probe_phase_target_after(projected_qs, request_qs,
                                           period_qs, &target_qs)) {
            dsp54_bridge_pa09_probe_phase_clear(state);
            return 0;
        }
        state->phase_request_qs = request_qs;
        state->phase_projected_qs = projected_qs;
        state->phase_target_qs = target_qs;
        state->phase_period_qs = period_qs;
        state->phase_delta_qs = (int64_t)signed_delta;
        state->phase_owner_epoch = owner_epoch;
        state->phase_counter_epoch = counter_epoch;
        state->phase_stream_epoch = stream_epoch;
        state->phase_arfcn = arfcn;
        state->phase_valid_until_qs = valid_until_qs;
        state->phase_queued = 1u;
    } else {
        /* Keep the first signal-derived target. Intermediate normal PA09
         * opportunities must not move it toward a new projection. */
        state->phase_request_qs = request_qs;
        state->phase_projected_qs = projected_qs;
        state->phase_delta_qs = (int64_t)signed_delta;
        if (valid_until_qs < state->phase_valid_until_qs)
            state->phase_valid_until_qs = valid_until_qs;
        if (request_qs > state->phase_target_qs &&
            !pa09_probe_phase_roll_after(state, request_qs)) {
            dsp54_bridge_pa09_probe_phase_clear(state);
            return 0;
        }
        /* Exact equality is the queued opportunity. Let the ordinary
         * producer/finish path deliver it and retire the queue. */
        if (request_qs == state->phase_target_qs) {
            dsp54_bridge_pa09_probe_phase_clear(state);
            return 0;
        }
    }

    /* The detector's anchor is only usable through its inclusive validity
     * boundary. Do not hold or queue a target beyond it. */
    if (state->phase_target_qs > state->phase_valid_until_qs) {
        dsp54_bridge_pa09_probe_phase_clear(state);
        return 0;
    }
    if (state->phase_target_qs - request_qs <=
        DSP54_PA09_PRODUCER_CADENCE_QS) {
        state->phase_deferred = 1u;
        return 1;
    }
    state->phase_deferred = 0u;
    return 0;
}

int dsp54_bridge_pa09_probe_phase_defer(
    Dsp54BridgeCtx *ctx, uint64_t request_qs,
    const CobbaRfPhaseProjection *projection, uint64_t period_qs,
    uint64_t owner_epoch, uint32_t counter_epoch, uint32_t stream_epoch,
    uint16_t arfcn)
{
    return dsp54_bridge_pa09_probe_phase_defer_until(
        ctx, request_qs, projection, period_qs, UINT64_MAX, owner_epoch,
        counter_epoch, stream_epoch, arfcn);
}

void dsp54_bridge_pa09_probe_phase_invalidate(Dsp54BridgeCtx *ctx)
{
    if (!ctx)
        return;
    if (ctx->pa09_compare.live_edge_state != DSP54_PA09_LIVE_EDGE_NONE &&
        ctx->pa09_compare.live_edge_trace_reason !=
            DSP54_PA09_LIVE_EDGE_TRACE_RELEASE) {
        Dsp54Pa09CompareState *state = &ctx->pa09_compare;
        CobbaRfOwner owner = cobba_rf_owner_from_state(
            ctx->tick_svc.radio.rf);
        Dsp54Pa09LiveEdgeFifoState before = { 0 };
        const char *reason = "p03-continuity";
        switch (state->live_edge_trace_reason) {
        case DSP54_PA09_LIVE_EDGE_TRACE_IDENTITY:
            reason = "p03-identity"; break;
        case DSP54_PA09_LIVE_EDGE_TRACE_RESET:
            reason = "p03-reset"; break;
        case DSP54_PA09_LIVE_EDGE_TRACE_OVERRUN:
            reason = "p03-overrun"; break;
        case DSP54_PA09_LIVE_EDGE_TRACE_FEED:
            reason = "p03-feed"; break;
        case DSP54_PA09_LIVE_EDGE_TRACE_CLOSE:
            reason = "p03-close"; break;
        case DSP54_PA09_LIVE_EDGE_TRACE_RELEASE:
            reason = "p03-release"; break;
        default: break;
        }
        before.fifo_count = state->live_edge_trace_fifo_count_before;
        before.fifo_dropped = state->live_edge_trace_fifo_dropped_before;
        before.fifo_underruns =
            state->live_edge_trace_fifo_underruns_before;
        if (owner.handset) {
            state->live_edge_trace_fifo_count_after =
                owner.handset->fifo_count;
            state->live_edge_trace_fifo_dropped_after =
                owner.handset->fifo_dropped;
            state->live_edge_trace_fifo_underruns_after =
                owner.handset->fifo_underruns;
        }
        dsp54_bridge_pa09_live_edge_trace_event(
            ctx, (Dsp54MachineStamp){ state->live_edge_trace_mono_cycles,
                                      state->live_edge_trace_dsp_steps },
            state->live_edge_trace_host_cycle, &owner, &before,
            state->live_edge_trace_staged_first_qs,
            state->live_edge_trace_staged_generation, reason,
            state->live_edge_trace_reason ==
                DSP54_PA09_LIVE_EDGE_TRACE_RELEASE);
    }
    dsp54_bridge_pa09_probe_phase_clear(&ctx->pa09_compare);
}

int dsp54_bridge_pa09_probe_phase_ready(
    Dsp54BridgeCtx *ctx, uint64_t window_qs, uint64_t owner_epoch,
    uint32_t counter_epoch, uint32_t stream_epoch, uint16_t arfcn)
{
    Dsp54Pa09CompareState *state;

    if (!ctx)
        return 0;
    state = &ctx->pa09_compare;
    if (!state->phase_deferred)
        return 1;
    if (state->live_edge_state == DSP54_PA09_LIVE_EDGE_ARMED) {
        if (!pa09_probe_phase_identity_matches(state, owner_epoch,
                                               counter_epoch, stream_epoch,
                                               arfcn) ||
            (state->phase_valid_until_qs &&
             window_qs > state->phase_valid_until_qs)) {
            dsp54_bridge_pa09_live_edge_transition_trace(
                ctx, 0u, window_qs, state->live_edge_state,
                DSP54_PA09_LIVE_EDGE_NONE, state->phase_target_qs, 0u,
                window_qs > state->phase_valid_until_qs
                    ? "expiry" : "identity");
            dsp54_bridge_pa09_probe_phase_clear(state);
            return 0;
        }
        if (window_qs > state->phase_target_qs) {
            uint64_t next_target_qs;
            if (!dsp54_bridge_pa09_live_edge_reachable_target(
                    state->acquisition_origin_qs,
                    state->phase_projected_qs,
                    state->phase_request_residual_qs, state->phase_period_qs,
                    window_qs, state->phase_valid_until_qs,
                    &next_target_qs)) {
                dsp54_bridge_pa09_live_edge_transition_trace(
                    ctx, 0u, window_qs, state->live_edge_state,
                    DSP54_PA09_LIVE_EDGE_NONE, state->phase_target_qs, 0u,
                    "expiry");
                dsp54_bridge_pa09_probe_phase_clear(state);
                return 0;
            }
            {
                uint64_t old_target_qs = state->phase_target_qs;
                state->phase_target_qs = next_target_qs;
                dsp54_bridge_pa09_live_edge_transition_trace(
                    ctx, 0u, window_qs, state->live_edge_state,
                    state->live_edge_state, old_target_qs, next_target_qs,
                    "roll");
            }
            if (next_target_qs == window_qs) {
                dsp54_bridge_pa09_live_edge_transition_trace(
                    ctx, 0u, window_qs, state->live_edge_state,
                    DSP54_PA09_LIVE_EDGE_NONE, state->phase_target_qs, 0u,
                    "exact-release");
                dsp54_bridge_pa09_probe_phase_clear(state);
                return 1;
            }
            /* Intermediate recurrence blocks remain hidden. */
            return 0;
        }
        if (window_qs < state->phase_target_qs)
            return 0;
        dsp54_bridge_pa09_live_edge_transition_trace(
            ctx, 0u, window_qs, state->live_edge_state,
            DSP54_PA09_LIVE_EDGE_NONE, state->phase_target_qs, 0u,
            "exact-release");
        dsp54_bridge_pa09_probe_phase_clear(state);
        return 1;
    }
    /* A changed detector lifetime, receiver channel, or anchor expiry retires
     * the bounded hold; the caller then falls back to the ordinary attempt. */
    if (!pa09_probe_phase_identity_matches(state, owner_epoch,
                                           counter_epoch, stream_epoch,
                                           arfcn) ||
        (state->phase_valid_until_qs &&
         window_qs > state->phase_valid_until_qs)) {
        dsp54_bridge_pa09_live_edge_transition_trace(
            ctx, 0u, window_qs, state->live_edge_state,
            DSP54_PA09_LIVE_EDGE_NONE, state->phase_target_qs, 0u,
            window_qs > state->phase_valid_until_qs ? "expiry" : "identity");
        dsp54_bridge_pa09_probe_phase_clear(state);
        return 1;
    }
    if (window_qs < state->phase_target_qs)
        return 0;
    if (window_qs > state->phase_target_qs) {
        /* A bounded hold missed its exact source coordinate. Roll the queued
         * opportunity by the measured period, release this normal attempt,
         * and let finish() preserve the new queue. */
        if (!pa09_probe_phase_roll_after(state, window_qs)) {
            dsp54_bridge_pa09_live_edge_transition_trace(
                ctx, 0u, window_qs, state->live_edge_state,
                DSP54_PA09_LIVE_EDGE_NONE, state->phase_target_qs, 0u,
                "expiry");
            dsp54_bridge_pa09_probe_phase_clear(state);
            return 1;
        }
        if (state->phase_target_qs > state->phase_valid_until_qs) {
            dsp54_bridge_pa09_live_edge_transition_trace(
                ctx, 0u, window_qs, state->live_edge_state,
                DSP54_PA09_LIVE_EDGE_NONE, state->phase_target_qs, 0u,
                "expiry");
            dsp54_bridge_pa09_probe_phase_clear(state);
            return 1;
        }
        dsp54_bridge_pa09_live_edge_transition_trace(
            ctx, 0u, window_qs, state->live_edge_state,
            state->live_edge_state, 0u, state->phase_target_qs, "roll");
        state->phase_deferred = 0u;
        return 1;
    }
    /* Release is exact: the physical source-window origin must equal the
     * projected lattice member, never merely have passed it. */
    if (window_qs != state->phase_target_qs)
        return 0;
    dsp54_bridge_pa09_live_edge_transition_trace(
        ctx, 0u, window_qs, state->live_edge_state,
        DSP54_PA09_LIVE_EDGE_NONE, state->phase_target_qs, 0u,
        "exact-release");
    dsp54_bridge_pa09_probe_phase_clear(state);
    return 1;
}

int dsp54_bridge_pa09_probe_phase_deferred(const Dsp54BridgeCtx *ctx)
{
    return ctx && ctx->pa09_compare.inflight &&
           ctx->pa09_compare.phase_deferred;
}

int dsp54_bridge_pa09_probe_phase_queued(const Dsp54BridgeCtx *ctx)
{
    return ctx && ctx->pa09_compare.phase_queued;
}

int dsp54_bridge_pa09_probe_phase_capture_pending(
    const Dsp54BridgeCtx *ctx)
{
    return ctx && ctx->pa09_compare.phase_capture_pending;
}

int dsp54_bridge_pa09_probe_phase_arm_live_edge(
    Dsp54BridgeCtx *ctx, uint64_t request_origin_qs,
    uint64_t request_residual_qs, uint64_t confirmed_edge_qs,
    uint64_t measured_period_qs,
    uint64_t current_window_qs, uint64_t valid_until_qs,
    uint64_t owner_epoch, uint32_t counter_epoch, uint32_t stream_epoch,
    uint64_t reset_generation, uint16_t arfcn)
{
    Dsp54Pa09CompareState *state;
    uint64_t target_qs;
    uint8_t old_state;
    uint64_t old_target_qs;

    if (!ctx || !owner_epoch || !counter_epoch || !stream_epoch ||
        !reset_generation ||
        arfcn > 1023u || !valid_until_qs ||
        !dsp54_bridge_pa09_live_edge_reachable_target(
            request_origin_qs, confirmed_edge_qs, request_residual_qs,
            measured_period_qs, current_window_qs, valid_until_qs,
            &target_qs))
        return 0;
    state = &ctx->pa09_compare;
    old_state = state->live_edge_state;
    old_target_qs = state->phase_target_qs;
    dsp54_bridge_pa09_probe_phase_clear(state);
    state->phase_request_qs = request_origin_qs;
    state->phase_projected_qs = confirmed_edge_qs;
    state->phase_target_qs = target_qs;
    state->phase_period_qs = measured_period_qs;
    state->phase_valid_until_qs = valid_until_qs;
    state->phase_request_residual_qs = request_residual_qs;
    state->phase_owner_epoch = owner_epoch;
    state->phase_reset_generation = reset_generation;
    state->phase_counter_epoch = counter_epoch;
    state->phase_stream_epoch = stream_epoch;
    state->phase_arfcn = arfcn;
    state->phase_queued = 1u;
    state->phase_deferred = 1u;
    state->live_edge_state = DSP54_PA09_LIVE_EDGE_ARMED;
    dsp54_bridge_pa09_live_edge_transition_trace(
        ctx, 0u, current_window_qs, old_state,
        DSP54_PA09_LIVE_EDGE_ARMED, old_target_qs, target_qs, "arm");
    return 1;
}

int dsp54_bridge_pa09_target_round_to_producer_lattice(
    uint64_t request_origin_qs, uint64_t desired_qs, uint64_t *target_qs)
{
    uint64_t round_qs;

    if (target_qs)
        *target_qs = 0u;
    if (!target_qs || desired_qs < request_origin_qs)
        return 0;
    round_qs = (DSP54_PA09_PRODUCER_CADENCE_QS -
        ((desired_qs - request_origin_qs) %
         DSP54_PA09_PRODUCER_CADENCE_QS)) %
        DSP54_PA09_PRODUCER_CADENCE_QS;
    if (desired_qs > UINT64_MAX - round_qs)
        return 0;
    *target_qs = desired_qs + round_qs;
    return 1;
}

int dsp54_bridge_pa09_live_edge_reachable_target(
    uint64_t request_origin_qs, uint64_t confirmed_edge_qs,
    uint64_t request_residual_qs, uint64_t measured_period_qs,
    uint64_t current_window_qs, uint64_t valid_until_qs,
    uint64_t *target_qs)
{
    uint64_t desired_qs;

    if (target_qs)
        *target_qs = 0u;
    if (!target_qs || !measured_period_qs ||
        measured_period_qs > UINT64_MAX / 2u ||
        confirmed_edge_qs > UINT64_MAX - measured_period_qs * 2u ||
        current_window_qs > valid_until_qs ||
        valid_until_qs > confirmed_edge_qs + measured_period_qs * 2u ||
        cobba_rf_phase_target_from_edge(
            confirmed_edge_qs, request_origin_qs, request_residual_qs,
            &desired_qs) != COBBA_RF_PHASE_VALID)
        return 0;
    for (;;) {
        uint64_t rounded_qs;

        if (desired_qs > valid_until_qs)
            return 0;
        if (!dsp54_bridge_pa09_target_round_to_producer_lattice(
                request_origin_qs, desired_qs, &rounded_qs) ||
            rounded_qs > valid_until_qs)
            return 0;
        if (rounded_qs >= current_window_qs) {
            *target_qs = rounded_qs;
            return 1;
        }
        if (desired_qs > UINT64_MAX - measured_period_qs)
            return 0;
        desired_qs += measured_period_qs;
    }
}

void dsp54_bridge_pa09_probe_live_edge_wait(
    Dsp54BridgeCtx *ctx, uint64_t request_origin_qs,
    uint64_t request_residual_qs, uint64_t owner_epoch,
    uint32_t counter_epoch, uint32_t stream_epoch, uint64_t reset_generation,
    uint16_t arfcn)
{
    Dsp54Pa09CompareState *state;
    uint8_t old_state;
    uint64_t old_target_qs;

    if (!ctx || !owner_epoch || !counter_epoch || !stream_epoch ||
        !reset_generation || arfcn > 1023u)
        return;
    state = &ctx->pa09_compare;
    old_state = state->live_edge_state;
    old_target_qs = state->phase_target_qs;
    dsp54_bridge_pa09_probe_phase_clear(state);
    state->phase_request_qs = request_origin_qs;
    state->phase_request_residual_qs = request_residual_qs;
    state->phase_owner_epoch = owner_epoch;
    state->phase_counter_epoch = counter_epoch;
    state->phase_stream_epoch = stream_epoch;
    state->phase_reset_generation = reset_generation;
    state->phase_arfcn = arfcn;
    state->phase_queued = 1u;
    state->live_edge_state = DSP54_PA09_LIVE_EDGE_WAITING;
    dsp54_bridge_pa09_live_edge_transition_trace(
        ctx, 0u, 0u, old_state, DSP54_PA09_LIVE_EDGE_WAITING,
        old_target_qs, 0u, "wait-open");
}
