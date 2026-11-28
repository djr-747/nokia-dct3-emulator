#include "dsp54_descriptor_oracle.h"
/* dsp54_bridge_tick: canonical tick orchestrator (Unit 11 item 2).
 * Extracted verbatim from the bridge body; owns the documented tick order
 * (cobba master cycle -> CTSI deadline/RX fill -> C54x slice -> TX-lane
 * service -> PCM output).  Diagnostics reached through the diag module;
 * GATELOG/SPLEAK step-seam lands with the facade pass. */
#include "dsp54_rf_edge_contract.h"
#include "dsp54_bridge_rf_edge.h"
#include "dsp/mdi/mdi_trace.h"
#include "mad2/cobba.h"
#include "hw/cobba/cobba_rf_fcch.h"
#include "gsm/radio/clocks.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/radio_acquisition.h"
#include "dsp/host/dsp54_rf_edge_trace.h"
#include "gsm/l1/gsm_dl.h"
#include "dct3_dsp54.h"
#include "calypso_c54x.h"
#include "hw/arm/calypso/calypso_debug.h"
#include "dsp54_bridge_hpi.h"
#include "dsp54_bridge_diag.h"
#include "harness/diagnostics/dsp54_sync_probe.h"
#include "harness/diagnostics/dsp54_rf_signal_join.h"
#include "dsp54_rf_signal_join_bridge.h"
#include "dsp54_bridge_tx_monitor.h"
#include "dsp54_rf_monitor_bridge.h"
#include <stdlib.h>
#include <stdio.h>
#include <limits.h>
#include <string.h>


Dsp54BridgeCtx *dsp54_bridge_active_ctx(void);
#include "dsp54_bridge_prelude.h"

#include "dsp54_bridge_tick_pa09_private.h"

 void pa09_phase_trace_query_event(
    Dsp54MachineStamp now, uint64_t host_cycle, CobbaRfOwner *owner,
    uint64_t request_qs, uint64_t origin_qs, int origin_valid,
    uint64_t source_window_qs, uint64_t target_qs,
    uint64_t fifo_first_qs, uint64_t fifo_last_qs, uint32_t fifo_generation,
    int source_ok, int query_ok, const CobbaRfFcchPhaseAnchor *anchor,
    const CobbaRfPhaseRequest *request,
    const CobbaRfPhaseProjection *projection,
    CobbaRfFcchPhaseQueryFailure failure, const char *reason)
{
    Dsp54FcchPhaseTraceEvent event = { 0 };
    const CobbaRadioFcchSignal *signal = owner && owner->radio
        ? &owner->radio->acquisition.fcch_signal : NULL;
    uint64_t period_qs = 0u, anchor_qs = 0u;

    event.kind = DSP54_FCCH_PHASE_TRACE_PA09_QUERY;
    event.host_cycle = host_cycle;
    event.mono_cycles = now.mono_cycles;
    event.dsp_steps = now.dsp_steps;
    event.window_qs = source_window_qs;
    event.request_qs = request_qs;
    event.origin_qs = origin_qs;
    event.source_window_qs = source_window_qs;
    event.target_qs = target_qs;
    event.fifo_first_qs = fifo_first_qs;
    event.fifo_last_qs = fifo_last_qs;
    event.fifo_generation = fifo_generation;
    event.request_identity_valid = (uint8_t)(request && request->owner_epoch &&
        request->counter_epoch && request->stream_epoch);
    if (event.request_identity_valid) {
        event.request_owner_epoch = request->owner_epoch;
        event.request_counter_epoch = request->counter_epoch;
        event.request_stream_epoch = request->stream_epoch;
        event.request_arfcn = request->requested_arfcn;
    }
    event.origin_valid = (uint8_t)(origin_valid != 0);
    if (signal && owner && owner->radio) {
        event.live_owner_epoch = signal->owner_epoch;
        event.live_counter_epoch = signal->counter_epoch;
        event.live_stream_epoch = cobba_rf_fcch_stream_epoch(
            &owner->radio->acquisition);
        event.live_arfcn = cobba_rf_receiver_channel(owner);
    }
    if (!source_ok)
        event.status = -1;
    else if (!query_ok && projection &&
             projection->status == COBBA_RF_PHASE_VALID)
        event.status = -2;
    else
        event.status = projection ? (int32_t)projection->status : -2;
    event.valid = (uint8_t)(query_ok && projection && projection->valid);
    event.physical = event.valid;
    if (source_ok && anchor) {
        event.qs = anchor->fcch_qs;
        event.valid_until_qs = anchor->valid_until_qs;
        event.period_qs = anchor->fcch_period_qs;
        event.residual_qs = anchor->residual_qs;
        event.owner_epoch = anchor->owner_epoch;
        event.counter_epoch = anchor->counter_epoch;
        event.stream_epoch = anchor->stream_epoch;
        event.arfcn = anchor->source_arfcn;
        event.confidence = anchor->confidence;
    }
    if (!anchor || (!anchor->owner_epoch && !anchor->fcch_period_qs)) {
        if (signal && signal->anchor_valid) {
            event.owner_epoch = signal->anchor_owner_epoch;
            event.counter_epoch = signal->anchor_counter_epoch;
            event.stream_epoch = signal->anchor_stream_epoch;
            event.arfcn = signal->anchor_arfcn;
            anchor_qs = signal->anchor_qs;
            period_qs = signal->lattice_period_qs;
            event.qs = anchor_qs;
            event.period_qs = period_qs;
            event.residual_qs = signal->anchor_residual_qs;
            event.confidence = signal->anchor_confidence;
            if (period_qs && period_qs <= UINT64_MAX / 2u &&
                anchor_qs <= UINT64_MAX - period_qs * 2u)
                event.valid_until_qs = anchor_qs + period_qs * 2u;
        } else if (signal && signal->holdover_valid) {
            event.owner_epoch = signal->holdover_validation_owner_epoch;
            event.counter_epoch = signal->holdover_validation_counter_epoch;
            event.stream_epoch = owner && owner->radio
                ? cobba_rf_fcch_stream_epoch(&owner->radio->acquisition) : 0u;
            event.arfcn = signal->holdover_arfcn;
            event.qs = signal->holdover_anchor_qs;
            event.period_qs = signal->holdover_period_qs;
            event.valid_until_qs = UINT64_MAX;
            event.residual_qs = signal->holdover_residual_qs;
            event.confidence = signal->holdover_confidence;
        }
    }
    if (query_ok && projection)
        event.delta_qs = projection->delta_qs;
    if (query_ok && projection)
        event.projected_qs = projection->projected_qs;
    event.reason = reason;
    event.failure_reason = cobba_rf_fcch_phase_query_failure_name(failure);
    event.disposition = query_ok && projection && projection->valid &&
                        failure == COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NONE
        ? DSP54_FCCH_PHASE_DISPOSITION_QUERY_VALID
        : DSP54_FCCH_PHASE_DISPOSITION_REJECTED;
    dsp54_rf_signal_join_fcch_phase_trace_observe(&event);
}

#if defined(DSP54_TEST_HOOKS)
void dsp54_bridge_test_pa09_origin_latch_trace(
    const Dsp54RfProducerRequest *request,
    const Dsp54BridgeCtx *bridge,
    const Dsp54Pa09AcquisitionBlock *block,
    Dsp54Pa09AcquisitionBlockResult result,
    uint8_t acquisition_invalid_before,
    uint8_t acquisition_pending_before,
    uint8_t acquisition_valid_before,
    uint8_t phase_capture_pending,
    uint64_t bts_clock_qs, uint64_t bts_phase_qs, uint64_t bts_emit_qs,
    uint64_t source_window_qs, uint64_t source_current_qs,
    int source_window_valid)
{
    pa09_phase_trace_origin_latch_event(
        request, bridge, NULL, block, result, acquisition_invalid_before,
        acquisition_pending_before, acquisition_valid_before,
        phase_capture_pending, bts_clock_qs, bts_phase_qs,
        bts_emit_qs, source_window_qs, source_current_qs,
        source_window_valid);
}
#endif

 void pa09_phase_trace_fifo_event(
    Dsp54FcchPhaseTraceKind kind, Dsp54MachineStamp now,
    uint64_t host_cycle, const Dsp54Pa09CompareState *state,
    uint64_t origin_qs, uint64_t source_window_qs,
    const CobbaRfFcchPhaseAnchor *anchor,
    const CobbaRfPhaseProjection *projection, uint64_t target_qs,
    uint64_t first_qs, uint64_t last_qs, uint32_t generation,
    Dsp54FcchPhaseDisposition disposition, const char *reason)
{
    Dsp54FcchPhaseTraceEvent event = { 0 };

    event.kind = kind;
    event.host_cycle = host_cycle;
    event.mono_cycles = now.mono_cycles;
    event.dsp_steps = now.dsp_steps;
    event.qs = anchor ? anchor->fcch_qs : origin_qs;
    event.window_qs = source_window_qs;
    event.request_qs = state ? state->phase_request_qs : origin_qs;
    event.origin_valid = (uint8_t)(state && state->acquisition_origin_valid);
    event.origin_qs = event.origin_valid
        ? state->acquisition_origin_qs : 0u;
    event.source_window_qs = source_window_qs;
    event.projected_qs = projection ? projection->projected_qs : 0u;
    event.target_qs = target_qs;
    event.fifo_first_qs = first_qs;
    event.fifo_last_qs = last_qs;
    event.fifo_generation = generation;
    event.valid_until_qs = anchor ? anchor->valid_until_qs : 0u;
    event.period_qs = anchor ? anchor->fcch_period_qs : 0u;
    event.residual_qs = anchor ? anchor->residual_qs : 0;
    event.delta_qs = projection ? projection->delta_qs : 0;
    event.owner_epoch = anchor ? anchor->owner_epoch :
                                 (state ? state->phase_owner_epoch : 0u);
    event.counter_epoch = anchor ? anchor->counter_epoch :
                                   (state ? state->phase_counter_epoch : 0u);
    event.stream_epoch = anchor ? anchor->stream_epoch :
                                  (state ? state->phase_stream_epoch : 0u);
    event.arfcn = anchor ? anchor->source_arfcn :
                           (state ? state->phase_arfcn : 0u);
    event.request_owner_epoch = state ? state->phase_owner_epoch : 0u;
    event.request_counter_epoch = state ? state->phase_counter_epoch : 0u;
    event.request_stream_epoch = state ? state->phase_stream_epoch : 0u;
    event.request_arfcn = state ? state->phase_arfcn : 0u;
    event.request_identity_valid = (uint8_t)(state &&
        (state->phase_queued || state->phase_deferred ||
         state->phase_capture_pending) && state->phase_owner_epoch &&
        state->phase_counter_epoch && state->phase_stream_epoch);
    event.valid = (uint8_t)(anchor && anchor->validated && anchor->physical);
    event.physical = event.valid;
    event.status = event.valid ? 0 : -1;
    event.disposition = disposition;
    event.reason = reason;
    dsp54_rf_signal_join_fcch_phase_trace_observe(&event);
}

 void pa09_phase_trace_defer_event(
    Dsp54FcchPhaseTraceKind kind, Dsp54MachineStamp now,
    uint64_t host_cycle, uint64_t window_qs,
    const Dsp54Pa09CompareState *state, const char *reason)
{
    Dsp54FcchPhaseTraceEvent event = { 0 };

    event.kind = kind;
    event.host_cycle = host_cycle;
    event.mono_cycles = now.mono_cycles;
    event.dsp_steps = now.dsp_steps;
    event.qs = state ? state->phase_request_qs : 0u;
    event.window_qs = window_qs;
    event.request_qs = state ? state->phase_request_qs : 0u;
    event.origin_valid = (uint8_t)(state && state->acquisition_origin_valid);
    event.origin_qs = event.origin_valid
        ? state->acquisition_origin_qs : 0u;
    event.source_window_qs = window_qs;
    event.target_qs = state ? state->phase_target_qs : 0u;
    event.projected_qs = state ? state->phase_projected_qs : 0u;
    event.valid_until_qs = state ? state->phase_valid_until_qs : 0u;
    event.period_qs = state ? state->phase_period_qs : 0u;
    event.delta_qs = state ? state->phase_delta_qs : 0;
    event.owner_epoch = state ? state->phase_owner_epoch : 0u;
    event.counter_epoch = state ? state->phase_counter_epoch : 0u;
    event.stream_epoch = state ? state->phase_stream_epoch : 0u;
    event.arfcn = state ? state->phase_arfcn : 0u;
    event.request_owner_epoch = state ? state->phase_owner_epoch : 0u;
    event.request_counter_epoch = state ? state->phase_counter_epoch : 0u;
    event.request_stream_epoch = state ? state->phase_stream_epoch : 0u;
    event.request_arfcn = state ? state->phase_arfcn : 0u;
    event.request_identity_valid = (uint8_t)(state &&
        (state->phase_queued || state->phase_deferred ||
         state->phase_capture_pending) && state->phase_owner_epoch &&
        state->phase_counter_epoch && state->phase_stream_epoch);
    event.valid = (uint8_t)(state &&
                            (state->phase_deferred || state->phase_queued));
    event.physical = event.valid;
    event.status = event.valid ? 0 : -1;
    switch (kind) {
    case DSP54_FCCH_PHASE_TRACE_DEFER_ARM:
        event.disposition = DSP54_FCCH_PHASE_DISPOSITION_DEFERRED; break;
    case DSP54_FCCH_PHASE_TRACE_DEFER_ROLL:
        event.disposition = DSP54_FCCH_PHASE_DISPOSITION_ROLLED; break;
    case DSP54_FCCH_PHASE_TRACE_DEFER_RELEASE:
        event.disposition = DSP54_FCCH_PHASE_DISPOSITION_PENDING; break;
    case DSP54_FCCH_PHASE_TRACE_DEFER_INVALIDATE:
        event.disposition = DSP54_FCCH_PHASE_DISPOSITION_INVALIDATED; break;
    default: event.disposition = DSP54_FCCH_PHASE_DISPOSITION_NONE; break;
    }
    event.reason = reason;
    dsp54_rf_signal_join_fcch_phase_trace_observe(&event);
}

#if defined(DSP54_TEST_HOOKS)
void dsp54_bridge_test_pa09_defer_trace(
    const Dsp54Pa09CompareState *state)
{
    Dsp54MachineStamp now = { 0 };

    pa09_phase_trace_defer_event(
        DSP54_FCCH_PHASE_TRACE_DEFER_ARM, now, 0u, 800u, state,
        "queued-after-drain");
}
#endif

 void pa09_phase_trace_origin_latch_event(
    const Dsp54RfProducerRequest *request, const Dsp54BridgeCtx *bridge,
    CobbaRfOwner *owner, const Dsp54Pa09AcquisitionBlock *block,
    Dsp54Pa09AcquisitionBlockResult result,
    uint8_t acquisition_invalid_before,
    uint8_t acquisition_pending_before,
    uint8_t acquisition_valid_before,
    uint8_t phase_capture_pending,
    uint64_t bts_clock_qs, uint64_t bts_phase_qs, uint64_t bts_emit_qs,
    uint64_t source_window_qs, uint64_t source_current_qs,
    int source_window_valid)
{
    Dsp54FcchPhaseTraceEvent event = { 0 };
    char diagnosis[64];
    const Dsp54Pa09CompareState *state = bridge
        ? &bridge->pa09_compare : NULL;
    const CobbaRadioFcchSignal *signal = owner && owner->radio
        ? &owner->radio->acquisition.fcch_signal : NULL;
    uint64_t source_last = block && block->source_qs <=
        UINT64_MAX - (DSP54_PA09_PRODUCER_CADENCE_QS - 1u)
        ? block->source_qs + DSP54_PA09_PRODUCER_CADENCE_QS - 1u : 0u;

    if (!request || !state || !block)
        return;
    snprintf(diagnosis, sizeof diagnosis,
             "cp=%u acq=%u/%u/%u>%u/%u/%u trig=%u",
             (unsigned)phase_capture_pending,
             (unsigned)acquisition_invalid_before,
             (unsigned)acquisition_pending_before,
             (unsigned)acquisition_valid_before,
             (unsigned)state->acquisition_invalid,
             (unsigned)state->acquisition_origin_pending,
             (unsigned)state->acquisition_origin_valid,
             (unsigned)block->trigger);
    event.kind = DSP54_FCCH_PHASE_TRACE_ORIGIN_LATCH;
    event.host_cycle = request->host_cycle;
    event.mono_cycles = request->rtc_mono;
    event.dsp_steps = request->dsp_steps;
    event.qs = state->acquisition_origin_qs;
    event.window_qs = bts_clock_qs;
    event.origin_qs = state->acquisition_origin_qs;
    event.origin_valid = state->acquisition_origin_valid;
    event.source_window_qs = source_window_valid ? source_window_qs : 0u;
    event.source_window_valid = (uint8_t)(source_window_valid != 0);
    event.target_qs = state->acquisition_origin_qs;
    event.fifo_first_qs = block->source_qs;
    event.fifo_last_qs = source_last;
    event.fifo_generation = block->fifo_generation;
    event.owner_epoch = state->acquisition_owner_epoch;
    event.counter_epoch = state->acquisition_counter_epoch;
    event.stream_epoch = state->acquisition_stream_epoch;
    event.arfcn = state->acquisition_arfcn;
    event.live_owner_epoch = signal ? signal->owner_epoch : 0u;
    event.live_counter_epoch = signal ? signal->counter_epoch : 0u;
    event.live_stream_epoch = owner && owner->radio
        ? cobba_rf_fcch_stream_epoch(&owner->radio->acquisition) : 0u;
    event.live_arfcn = owner ? cobba_rf_receiver_channel(owner) : 0u;
    event.bts_clock_qs = bts_clock_qs;
    event.bts_phase_qs = bts_phase_qs;
    event.bts_emit_qs = bts_emit_qs;
    event.source_current_qs = source_window_valid ? source_current_qs : 0u;
    event.acquisition_generation = state->acquisition_generation;
    event.detector_generation = state->acquisition_detector_generation;
    event.fifo_count_before = block->fifo_count_before;
    event.fifo_count_after = block->fifo_count_after;
    event.fifo_dropped_before = block->fifo_dropped_before;
    event.fifo_dropped_after = block->fifo_dropped_after;
    event.fifo_underruns_before = block->fifo_underruns_before;
    event.fifo_underruns_after = block->fifo_underruns_after;
    event.block_physical = block->physical;
    event.block_capture = block->capture;
    event.block_diagnostic = block->diagnostic;
    event.block_source_type = block->source_type;
    /* Reuse the scalar phase slots for acquisition-block diagnosis: status is
     * the single admission result; residual carries producer trigger; valid
     * packs capture-pending and invalid/pending/valid before and after. */
    event.status = (int32_t)result;
    event.residual_qs = (int64_t)block->trigger;
    event.phase_residual_q4 = (phase_capture_pending ? 1 : 0) |
        ((int32_t)(acquisition_invalid_before & 3u) << 1) |
        ((int32_t)(acquisition_pending_before != 0u) << 3) |
        ((int32_t)(acquisition_valid_before != 0u) << 4) |
        ((int32_t)(state->acquisition_invalid & 3u) << 5) |
        ((int32_t)(state->acquisition_origin_pending != 0u) << 7) |
        ((int32_t)(state->acquisition_origin_valid != 0u) << 8);
    event.disposition = DSP54_FCCH_PHASE_DISPOSITION_NONE;
    event.valid = 1u;
    event.physical = block->physical;
    event.reason = pa09_acquisition_block_result_name(result);
    event.failure_reason = diagnosis;
    dsp54_rf_signal_join_fcch_phase_trace_observe(&event);
}

/* A phase queue is metadata for one detector lifetime.  An intermediate
 * request may be exactly halfway between lattice members, so the projection
 * can be ambiguous even though the accepted anchor is still continuous.  In
 * that case retain the original target; only the anchor identity, measured
 * period, or inclusive validity boundary may retire it here. */
 int pa09_phase_queued_anchor_continuous(
    const Dsp54Pa09CompareState *state,
    const CobbaRfFcchPhaseAnchor *anchor, uint16_t channel,
    uint64_t window_qs)
{
    if (!state || !state->phase_queued || !anchor ||
        !anchor->validated || !anchor->physical)
        return 0;
    if (state->phase_owner_epoch != anchor->owner_epoch ||
        state->phase_counter_epoch != anchor->counter_epoch ||
        state->phase_stream_epoch != anchor->stream_epoch ||
        state->phase_arfcn != channel ||
        anchor->source_arfcn != channel ||
        state->phase_period_qs != anchor->fcch_period_qs)
        return 0;
    if (window_qs > state->phase_valid_until_qs ||
        (anchor->valid_until_qs && window_qs > anchor->valid_until_qs))
        return 0;
    return 1;
}

/* Before the first physical block, the acquisition-origin latch is the only
 * authoritative request coordinate.  Once an opportunity is queued, its
 * request coordinate and identity are an immutable snapshot owned by the
 * phase state; the origin tracker may retire after the ordinary FIFO drains
 * while the queued one-shot is waiting for its measured lattice member. */
 int pa09_phase_request_identity(
    const Dsp54BridgeCtx *bridge, uint64_t *request_qs,
    uint64_t *owner_epoch, uint32_t *counter_epoch,
    uint32_t *stream_epoch, uint16_t *arfcn)
{
    const Dsp54Pa09CompareState *state;

    if (!bridge)
        return 0;
    state = &bridge->pa09_compare;
    if (state->phase_queued) {
        if (request_qs)
            *request_qs = state->phase_request_qs;
        if (owner_epoch)
            *owner_epoch = state->phase_owner_epoch;
        if (counter_epoch)
            *counter_epoch = state->phase_counter_epoch;
        if (stream_epoch)
            *stream_epoch = state->phase_stream_epoch;
        if (arfcn)
            *arfcn = state->phase_arfcn;
        return 1;
    }
    return dsp54_bridge_pa09_probe_acquisition_origin(
        bridge, request_qs, owner_epoch, counter_epoch, stream_epoch, arfcn);
}

/* Move only along the observed lattice. This keeps the detector residual and
 * identity intact while making the selected member current-window aware. */
 int pa09_phase_lift_to_window(
    CobbaRfPhaseProjection *projection, uint64_t request_qs,
    uint64_t origin_qs, uint64_t window_qs, uint64_t period_qs,
    uint64_t valid_until_qs, uint64_t *target_qs,
    CobbaRfFcchPhaseQueryFailure *failure)
{
    uint64_t target, distance, periods;
    __int128 delta;

    if (failure)
        *failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_PROJECTION;
    if (!projection || !target_qs)
        return 0;
    *target_qs = 0u;
    if (!projection->valid || projection->status != COBBA_RF_PHASE_VALID)
        return 0;
    if (!period_qs) {
        if (failure)
            *failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_PERIOD;
        return 0;
    }
    target = projection->projected_qs;
    if (target < window_qs) {
        distance = window_qs - target;
        periods = distance / period_qs;
        if (distance % period_qs) {
            if (periods == UINT64_MAX) {
                if (failure)
                    *failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_OVERFLOW;
                return 0;
            }
            ++periods;
        }
        if (periods > (UINT64_MAX - target) / period_qs) {
            if (failure)
                *failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_OVERFLOW;
            return 0;
        }
        target += periods * period_qs;
    }
    *target_qs = target;
    /* A projection exactly at the immutable origin is serviceable when that
     * origin is also the current physical window.  If the source window has
     * advanced, the comparison above lifts it by whole periods first. */
    if (target < origin_qs ||
        (target == origin_qs && window_qs < origin_qs))
        return 0;
    if (target > valid_until_qs) {
        if (failure)
            *failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_VALIDITY_EXPIRY;
        return 0;
    }
    delta = (__int128)target - (__int128)request_qs;
    if (delta < INT64_MIN || delta > INT64_MAX) {
        if (failure)
            *failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_OVERFLOW;
        return 0;
    }
    projection->projected_qs = target;
    projection->delta_qs = (int64_t)delta;
    if (failure)
        *failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NONE;
    return 1;
}

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
int dsp54_bridge_test_pa09_phase_lift_to_window(
    CobbaRfPhaseProjection *projection, uint64_t request_qs,
    uint64_t origin_qs, uint64_t window_qs, uint64_t period_qs,
    uint64_t valid_until_qs, uint64_t *target_qs,
    CobbaRfFcchPhaseQueryFailure *failure)
{
    return pa09_phase_lift_to_window(
        projection, request_qs, origin_qs, window_qs, period_qs,
        valid_until_qs, target_qs, failure);
}
#endif

/* A queued FCCH opportunity is not a reason to park the ordinary PA09
 * compare inflight.  Once the target is far enough away, this bit hands the
 * opportunity to a separate, one-shot physical block.  The block is still
 * emitted by cobba_rf_clock_block(); this adapter only decides when it is
 * safe to invoke that existing producer and when its FIFO provenance is
 * acceptable. */
 int pa09_phase_capture_arm(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner, uint64_t window_qs)
{
    Dsp54Pa09CompareState *state;

    if (!bridge || !owner)
        return 0;
    state = &bridge->pa09_compare;
    if (!state->phase_queued || state->phase_capture_pending ||
        state->phase_deferred || state->phase_target_qs <= window_qs ||
        state->phase_target_qs - window_qs <=
            DSP54_PA09_PRODUCER_CADENCE_QS)
        return 0;
    if (!owner->bts || !owner->radio || !owner->handset || !owner->bts_on ||
        !*owner->bts_on || !g_rxstream_on || !owner->radio->on ||
        owner->handset->fifo_count != 0u ||
        owner->radio->capture_active || owner->radio->capture_release_anchor ||
        dsp54_descriptor_oracle_active(bridge))
        return 0;
    state->phase_capture_pending = 1u;
    return 1;
}

 int pa09_phase_capture_roll(
    Dsp54Pa09CompareState *state, uint64_t master_qs)
{
    uint64_t due_qs, late_qs, periods;

    if (!state || !state->phase_period_qs ||
        state->phase_target_qs > UINT64_MAX -
            DSP54_PA09_PRODUCER_CADENCE_QS)
        return 0;
    due_qs = state->phase_target_qs + DSP54_PA09_PRODUCER_CADENCE_QS;
    if (master_qs <= due_qs)
        return 1;
    late_qs = master_qs - due_qs;
    periods = late_qs / state->phase_period_qs;
    if (late_qs % state->phase_period_qs)
        ++periods;
    if (!periods || periods >
            (UINT64_MAX - state->phase_target_qs) /
                state->phase_period_qs)
        return 0;
    state->phase_target_qs += periods * state->phase_period_qs;
    return state->phase_target_qs <= state->phase_valid_until_qs;
}



 Dsp54Pa09FifoEntry pa09_phase_fifo_entry_save(
    const CobbaHandset *handset, unsigned slot)
{
    return (Dsp54Pa09FifoEntry){
        .word = handset->fifo[slot],
        .arfcn = handset->fifo_src_arfcn[slot],
        .qs = handset->fifo_src_qs[slot],
        .fn = handset->fifo_src_fn[slot],
        .pos = handset->fifo_src_pos[slot],
        .block = handset->fifo_src_block[slot],
        .capture_epoch = handset->fifo_src_capture_epoch[slot],
        .capture_index = handset->fifo_src_capture_index[slot],
        .from_capture = handset->fifo_src_from_capture[slot],
        .fcch_already_observed =
            handset->fifo_fcch_already_observed[slot],
        .burst = handset->fifo_src_burst[slot],
        .lane = handset->fifo_src_lane[slot],
        .diagnostic_provider = handset->fifo_diagnostic_provider[slot],
        .diagnostic_window = handset->fifo_diagnostic_window[slot],
        .diagnostic_offset = handset->fifo_diagnostic_offset[slot],
    };
}

 void pa09_phase_fifo_entry_restore(
    CobbaHandset *handset, unsigned slot, const Dsp54Pa09FifoEntry *entry)
{
    handset->fifo[slot] = entry->word;
    handset->fifo_src_arfcn[slot] = entry->arfcn;
    handset->fifo_src_qs[slot] = entry->qs;
    handset->fifo_src_fn[slot] = entry->fn;
    handset->fifo_src_pos[slot] = entry->pos;
    handset->fifo_src_block[slot] = entry->block;
    handset->fifo_src_capture_epoch[slot] = entry->capture_epoch;
    handset->fifo_src_capture_index[slot] = entry->capture_index;
    handset->fifo_src_from_capture[slot] = entry->from_capture;
    handset->fifo_fcch_already_observed[slot] =
        entry->fcch_already_observed;
    handset->fifo_src_burst[slot] = entry->burst;
    handset->fifo_src_lane[slot] = entry->lane;
    handset->fifo_diagnostic_provider[slot] = entry->diagnostic_provider;
    handset->fifo_diagnostic_window[slot] = entry->diagnostic_window;
    handset->fifo_diagnostic_offset[slot] = entry->diagnostic_offset;
}

 void pa09_acquisition_window_load(
    Dsp54Pa09FifoEntry *dst, const Dsp54Pa09AcquisitionWord *src)
{
    memset(dst, 0, sizeof *dst);
    dst->word = src->word;
    dst->arfcn = src->source_arfcn;
    dst->qs = src->source_qs;
    dst->fn = src->source_fn;
    dst->pos = src->source_pos;
    dst->block = src->source_block;
    dst->capture_epoch = src->capture_epoch;
    dst->capture_index = src->capture_index;
    dst->from_capture = src->from_capture;
    dst->burst = src->burst;
    dst->lane = src->lane;
}

int dsp54_bridge_pa09_probe_acquisition_replay_close_complete(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner)
{
    Dsp54Pa09CompareState *state;
    CobbaRadioAcquisition *acquisition;
    CobbaRadioFcchSignal *signal;
    unsigned head, count, tail;
    uint32_t reject_mask = 0u;
    uint16_t arfcn;
    uint32_t stream_epoch;
    uint32_t source_block = 0u;
    enum {
        CLOSE_REPLAY_REJECT_STATE = 1u << 0,
        CLOSE_REPLAY_REJECT_IDENTITY = 1u << 1,
        CLOSE_REPLAY_REJECT_FIFO = 1u << 2,
        CLOSE_REPLAY_REJECT_PROVENANCE = 1u << 3
    };

    if (!bridge || !owner || !owner->radio || !owner->handset)
        return 0;
    state = &bridge->pa09_compare;
    if (!state->acquisition_replay_active)
        return 0;
    acquisition = &owner->radio->acquisition;
    signal = &acquisition->fcch_signal;
    arfcn = cobba_rf_receiver_channel(owner);
    stream_epoch = cobba_rf_fcch_stream_epoch(acquisition);
    head = owner->handset->fifo_head;
    count = owner->handset->fifo_count;

    if (state->acquisition_window_count !=
            DSP54_PA09_ACQUISITION_WINDOW_WORDS ||
        state->acquisition_replay_offset !=
            DSP54_PA09_ACQUISITION_WINDOW_WORDS -
                DSP54_PA09_PRODUCER_CADENCE_QS)
        reject_mask |= CLOSE_REPLAY_REJECT_STATE;
    if (signal->owner_epoch != state->acquisition_owner_epoch ||
        signal->counter_epoch != state->acquisition_counter_epoch ||
        stream_epoch != state->acquisition_stream_epoch ||
        acquisition->fcch_reset_generation !=
            state->acquisition_detector_generation ||
        arfcn != state->acquisition_arfcn)
        reject_mask |= CLOSE_REPLAY_REJECT_IDENTITY;
    if (count > RF_FIFO_WORDS - DSP54_PA09_PRODUCER_CADENCE_QS)
        reject_mask |= CLOSE_REPLAY_REJECT_FIFO;
    if (state->acquisition_origin_qs > UINT64_MAX -
            (DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u)) {
        reject_mask |= CLOSE_REPLAY_REJECT_PROVENANCE;
    } else {
        for (unsigned i = 0u; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
            const Dsp54Pa09AcquisitionWord *word =
                &state->acquisition_window[
                    state->acquisition_replay_offset + i];
            if (!i)
                source_block = word->source_block;
            if (word->source_qs != state->acquisition_origin_qs +
                    state->acquisition_replay_offset + i ||
                word->source_arfcn != state->acquisition_arfcn ||
                word->from_capture || !word->source_block ||
                word->source_block != source_block ||
                (word->lane != 'I' && word->lane != 'Q')) {
                reject_mask |= CLOSE_REPLAY_REJECT_PROVENANCE;
                break;
            }
        }
    }
    if (reject_mask) {
        dsp54_bridge_pa09_acquisition_trace(
            state, "replay-close-fail-closed",
            state->acquisition_window_count, state->acquisition_origin_qs,
            state->acquisition_origin_qs <= UINT64_MAX -
                    (DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u)
                ? state->acquisition_origin_qs +
                    DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u
                : state->acquisition_last_source_qs,
            0, 0u, 0u, 0u, 0u, 0u, reject_mask,
            (uint16_t)count,
            (uint16_t)(count > UINT16_MAX - DSP54_PA09_PRODUCER_CADENCE_QS
                ? UINT16_MAX : count + DSP54_PA09_PRODUCER_CADENCE_QS));
        return 0;
    }

    tail = (head + count) % RF_FIFO_WORDS;
    for (unsigned i = 0u; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
        Dsp54Pa09FifoEntry replayed;
        pa09_acquisition_window_load(
            &replayed, &state->acquisition_window[
                state->acquisition_replay_offset + i]);
        replayed.fcch_already_observed = 1u;
        pa09_phase_fifo_entry_restore(
            owner->handset, (tail + i) % RF_FIFO_WORDS, &replayed);
    }
    owner->handset->fifo_count = (uint16_t)(count +
        DSP54_PA09_PRODUCER_CADENCE_QS);
    state->acquisition_replay_offset =
        DSP54_PA09_ACQUISITION_WINDOW_WORDS;
    state->acquisition_replay_active = 0u;
    dsp54_bridge_pa09_acquisition_trace(
        state, "replay-complete", state->acquisition_window_count,
        state->acquisition_origin_qs,
        state->acquisition_origin_qs +
            DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u,
        0, 0u, 0u, 0u, 0u, 0u, 0u,
        (uint16_t)count, owner->handset->fifo_count);
    return 1;
}
