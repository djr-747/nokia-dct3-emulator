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

static __attribute__((noinline)) Dsp54RfProducerResult pa09_probe_service_active(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle,
    CobbaRfOwner *owner)
{
    Dsp54RfProducerResult result = { .status = DSP54_RF_PROBE_NOT_DUE };
    CobbaRfFcchPhaseAnchor anchor = { 0 };
    CobbaRfPhaseRequest request = { 0 };
    CobbaRfPhaseProjection projection = { 0 };
    Dsp54RfProducerResult capture_result = {
        .status = DSP54_RF_PROBE_NOT_DUE,
    };
    uint64_t window_qs = 0u;
    uint64_t current_qs = 0u;
    uint64_t phase_request_qs = 0u;
    uint64_t phase_lifted_target_qs = 0u;
    uint64_t phase_owner_epoch = 0u;
    uint32_t phase_counter_epoch = 0u;
    uint32_t phase_stream_epoch = 0u;
    uint16_t phase_arfcn = 0u;
    uint16_t channel;
    CobbaRfFcchPhaseQueryFailure query_failure =
        COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NONE;
    int capture_state;
    int acquisition_reopened = 0;
    int live_edge_before_sync;
    channel = cobba_rf_receiver_channel(owner);
    live_edge_before_sync = bridge->pa09_compare.live_edge_state !=
        DSP54_PA09_LIVE_EDGE_NONE;
    if (g_rxstream_on)
        acquisition_reopened =
            dsp54_bridge_pa09_probe_acquisition_identity_sync(bridge, owner);
    if (live_edge_before_sync && acquisition_reopened) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            bridge, DSP54_PA09_ORIGIN_LIFECYCLE_STREAM_IDENTITY);
        result.status = DSP54_RF_PROBE_NO_PRODUCTION;
        if (bridge->pa09_compare.inflight ||
            dsp54_bridge_pa09_probe_take_due(bridge, now, host_cycle))
            dsp54_bridge_pa09_probe_finish(
                bridge, now, host_cycle, result);
        return result;
    }
    /* Once a classifier match has claimed replay, each subsequent real PA09
     * due owns exactly one stored 32-word slice; do not route it through the
     * phase-query/capture machinery before producing that slice. */
    if (bridge->pa09_compare.acquisition_replay_active) {
        if (!bridge->pa09_compare.inflight &&
            !dsp54_bridge_pa09_probe_take_due(bridge, now, host_cycle))
            return result;
        result = dsp54_bridge_rf_probe_produce(bridge, owner, now);
        if (result.status == DSP54_RF_PROBE_PRODUCED &&
            result.produced_words == DSP54_PA09_PRODUCER_CADENCE_QS) {
            ctsi_int0_deliver(now, "UNFAITHFULL-pa09-rf-compare", 1u);
            result.irq_requested = 1u;
        }
        dsp54_bridge_pa09_probe_finish(bridge, now, host_cycle, result);
        return result;
    }
    /* An ordinary timed-air block can establish P03's immutable source
     * origin before the first PA09 compare is due.  That first PA09-owned due
     * must still use the live detector edge: promote the saved origin and its
     * complete acquisition identity to WAITING before capture or lattice
     * service can query the legacy projection. */
    if (!live_edge_before_sync && g_rxstream_on &&
        bridge->pa09_compare.acquisition_origin_valid &&
        !bridge->pa09_compare.acquisition_invalid &&
        !bridge->pa09_compare.acquisition_complete &&
        (bridge->pa09_compare.inflight ||
         dsp54_bridge_pa09_probe_take_due(bridge, now, host_cycle))) {
        Dsp54Pa09CompareState *state = &bridge->pa09_compare;
        dsp54_bridge_pa09_probe_live_edge_wait(
            bridge, state->acquisition_origin_qs,
            state->acquisition_residual_qs,
            state->acquisition_owner_epoch,
            state->acquisition_counter_epoch,
            state->acquisition_stream_epoch,
            state->acquisition_detector_generation,
            state->acquisition_arfcn);
        if (pa09_phase_live_edge_attempt(
                bridge, now, host_cycle, owner, channel, &result)) {
            dsp54_bridge_pa09_probe_finish(
                bridge, now, host_cycle, result);
            return result;
        }
        /* Once the due is promoted, every failed physical transaction is
         * fail-closed; it must never fall through to a lattice query. */
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            bridge, DSP54_PA09_ORIGIN_LIFECYCLE_PA09_SERVICE_FAILURE);
        result.status = DSP54_RF_PROBE_NO_PRODUCTION;
        result.produced_words = 0u;
        result.irq_requested = 0u;
        dsp54_bridge_pa09_probe_finish(
            bridge, now, host_cycle, result);
        return result;
    }
    /* An active live-edge transaction owns this due before any one-shot
     * capture service can consume or invalidate its exact source target. */
    if (bridge->pa09_compare.live_edge_state !=
        DSP54_PA09_LIVE_EDGE_NONE) {
        if (!bridge->pa09_compare.inflight &&
            !dsp54_bridge_pa09_probe_take_due(bridge, now, host_cycle))
            return result;
        if (pa09_phase_live_edge_attempt(
                bridge, now, host_cycle, owner, channel, &result)) {
            dsp54_bridge_pa09_probe_finish(
                bridge, now, host_cycle, result);
            return result;
        }
        /* Once live-edge mode has begun, losing its physical transaction is
         * fail-closed; never drop through to lattice projection or ordinary
         * P27 publication. */
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            bridge, DSP54_PA09_ORIGIN_LIFECYCLE_P03_SERVICE_FAILURE);
        result.status = DSP54_RF_PROBE_NO_PRODUCTION;
        result.produced_words = 0u;
        result.irq_requested = 0u;
        dsp54_bridge_pa09_probe_finish(
            bridge, now, host_cycle, result);
        return result;
    }
    capture_state = pa09_phase_capture_service(
        bridge, now, host_cycle, owner, &capture_result);
    if (capture_state == 3)
        return capture_result;
    if (capture_state == 4) {
        result.status = DSP54_RF_PROBE_NO_PRODUCTION;
        if (bridge->pa09_compare.inflight ||
            dsp54_bridge_pa09_probe_take_due(bridge, now, host_cycle))
            dsp54_bridge_pa09_probe_finish(
                bridge, now, host_cycle, result);
        return result;
    }
    if (capture_state == 2) {
        /* The physical staging attempt owns this cadence even when its query
         * rejects delivery. Retire any now-due compare before returning so
         * the ordinary producer cannot retry the same boundary. */
        result.status = DSP54_RF_PROBE_NO_PRODUCTION;
        if (bridge->pa09_compare.inflight ||
            dsp54_bridge_pa09_probe_take_due(bridge, now, host_cycle))
            dsp54_bridge_pa09_probe_finish(
                bridge, now, host_cycle, result);
        return result;
    }
    if (dsp54_bridge_pa09_probe_phase_deferred(bridge)) {
        Dsp54Pa09CompareState deferred_before = bridge->pa09_compare;
        int source_window_ok = cobba_rf_fcch_source_window_qs(
            owner, 32u, &window_qs, &current_qs);
        int origin_ok = pa09_phase_request_identity(
            bridge, &phase_request_qs, &phase_owner_epoch,
            &phase_counter_epoch, &phase_stream_epoch, &phase_arfcn);
        int source_ok = source_window_ok && origin_ok &&
            phase_arfcn == channel;
        int query_ok = source_ok && cobba_rf_fcch_phase_query_ex(
            owner, phase_request_qs, channel, &anchor, &request, &projection,
            &query_failure);
        if (!source_ok)
            query_failure = !source_window_ok
                ? COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_UNAVAILABLE
                : !origin_ok
                    ? COBBA_RF_FCCH_PHASE_QUERY_FAILURE_IDENTITY_EPOCH
                    : COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_ARFCN;
        if (query_ok && (anchor.owner_epoch != phase_owner_epoch ||
                         anchor.counter_epoch != phase_counter_epoch ||
                         anchor.stream_epoch != phase_stream_epoch ||
                         anchor.source_arfcn != phase_arfcn)) {
            query_failure = anchor.source_arfcn != phase_arfcn
                ? COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_ARFCN
                : COBBA_RF_FCCH_PHASE_QUERY_FAILURE_IDENTITY_EPOCH;
            query_ok = 0;
        }

        pa09_phase_trace_query_event(
            now, host_cycle, owner, phase_request_qs, phase_request_qs,
            bridge->pa09_compare.acquisition_origin_valid, window_qs,
            deferred_before.phase_target_qs, 0u, 0u, 0u,
            source_ok, query_ok, &anchor, &request,
            &projection, query_failure, query_ok ? "validated" :
            (source_window_ok ? "projection-rejected" :
             "source-window-unavailable"));
        if (!query_ok) {
            pa09_phase_trace_defer_event(
                DSP54_FCCH_PHASE_TRACE_DEFER_INVALIDATE, now, host_cycle,
                window_qs, &deferred_before, "query-invalid");
            dsp54_bridge_pa09_probe_phase_invalidate(bridge);
        } else {
            int ready = dsp54_bridge_pa09_probe_phase_ready(
                bridge, window_qs, anchor.owner_epoch,
                anchor.counter_epoch, anchor.stream_epoch, channel);
            if (!ready) {
                pa09_phase_trace_defer_event(
                    DSP54_FCCH_PHASE_TRACE_DEFER_ROLL, now, host_cycle,
                    window_qs, &bridge->pa09_compare, "target-not-reached");
                return result;
            }
            if (window_qs == deferred_before.phase_target_qs &&
                deferred_before.phase_owner_epoch == anchor.owner_epoch &&
                deferred_before.phase_counter_epoch == anchor.counter_epoch &&
                deferred_before.phase_stream_epoch == anchor.stream_epoch &&
                deferred_before.phase_arfcn == channel)
                pa09_phase_trace_defer_event(
                    DSP54_FCCH_PHASE_TRACE_DEFER_RELEASE, now, host_cycle,
                    window_qs, &deferred_before, "target-reached");
            else
                pa09_phase_trace_defer_event(
                    DSP54_FCCH_PHASE_TRACE_DEFER_INVALIDATE, now, host_cycle,
                    window_qs, &deferred_before, "epoch-or-target-invalid");
        }
    } else {
        if (!dsp54_bridge_pa09_probe_take_due(bridge, now, host_cycle))
            return result;
        {
            int source_window_ok = cobba_rf_fcch_source_window_qs(
                owner, 32u, &window_qs, &current_qs);
            int origin_ok = pa09_phase_request_identity(
                bridge, &phase_request_qs, &phase_owner_epoch,
                &phase_counter_epoch, &phase_stream_epoch, &phase_arfcn);
            /* A non-deferred queue whose lattice member is behind the
             * physical source window has expired. Equality remains serviceable
             * by this exact block; autonomous/deferred targets are untouched. */
            if (source_window_ok && bridge->pa09_compare.phase_queued &&
                !bridge->pa09_compare.phase_deferred &&
                !bridge->pa09_compare.phase_capture_pending &&
                window_qs > bridge->pa09_compare.phase_target_qs) {
                pa09_phase_trace_defer_event(
                    DSP54_FCCH_PHASE_TRACE_DEFER_INVALIDATE, now,
                    host_cycle, window_qs, &bridge->pa09_compare,
                    "target-expired-at-window");
                dsp54_bridge_pa09_probe_phase_invalidate(bridge);
                origin_ok = pa09_phase_request_identity(
                    bridge, &phase_request_qs, &phase_owner_epoch,
                    &phase_counter_epoch, &phase_stream_epoch, &phase_arfcn);
            }
            int source_ok = source_window_ok && origin_ok &&
                phase_arfcn == channel;
            int query_ok = source_ok && cobba_rf_fcch_phase_query_ex(
                owner, phase_request_qs, channel, &anchor, &request,
                &projection, &query_failure);
            if (!source_ok)
                query_failure = !source_window_ok
                    ? COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_UNAVAILABLE
                    : !origin_ok
                        ? COBBA_RF_FCCH_PHASE_QUERY_FAILURE_IDENTITY_EPOCH
                        : COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_ARFCN;
            if (query_ok && (anchor.owner_epoch != phase_owner_epoch ||
                             anchor.counter_epoch != phase_counter_epoch ||
                             anchor.stream_epoch != phase_stream_epoch ||
                             anchor.source_arfcn != phase_arfcn)) {
                query_failure = anchor.source_arfcn != phase_arfcn
                    ? COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_ARFCN
                    : COBBA_RF_FCCH_PHASE_QUERY_FAILURE_IDENTITY_EPOCH;
                query_ok = 0;
            }
            if (query_ok && !pa09_phase_lift_to_window(
                    &projection, request.request_qs, phase_request_qs,
                    window_qs, anchor.fcch_period_qs,
                    anchor.valid_until_qs, &phase_lifted_target_qs,
                    &query_failure)) {
                dsp54_bridge_pa09_probe_phase_invalidate(bridge);
                query_ok = 0;
            }

            pa09_phase_trace_query_event(
                now, host_cycle, owner, phase_request_qs, phase_request_qs,
                bridge->pa09_compare.acquisition_origin_valid, window_qs,
                phase_lifted_target_qs, 0u, 0u, 0u, source_ok, query_ok, &anchor,
                &request, &projection, query_failure, query_ok ? "validated" :
                (source_window_ok && origin_ok ? "projection-rejected" :
                 "source-window-unavailable"));
            if (query_ok) {
                int phase_was_queued =
                    dsp54_bridge_pa09_probe_phase_queued(bridge);
                int phase_was_deferred =
                    dsp54_bridge_pa09_probe_phase_deferred(bridge);
                int phase_capture_was_pending =
                    bridge->pa09_compare.phase_capture_pending;
                int phase_hold = 0;

                if (phase_capture_was_pending) {
                    if (!pa09_phase_queued_anchor_continuous(
                            &bridge->pa09_compare, &anchor, channel,
                            phase_request_qs)) {
                        pa09_phase_trace_defer_event(
                            DSP54_FCCH_PHASE_TRACE_DEFER_INVALIDATE, now,
                            host_cycle, window_qs, &bridge->pa09_compare,
                            "capture-query-discontinuity");
                        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
                    } else {
                        /* The autonomous opportunity owns this receive
                         * lifetime until its exact physical target.  Advance
                         * the ordinary compare grid through finish without
                         * producing a FIFO block or raising INT0 early. */
                        result.status = DSP54_RF_PROBE_NO_PRODUCTION;
                        dsp54_bridge_pa09_probe_finish(
                            bridge, now, host_cycle, result);
                        return result;
                    }
                } else {
                    phase_hold =
                        dsp54_bridge_pa09_probe_phase_defer_until(
                            bridge, phase_request_qs, &projection,
                            anchor.fcch_period_qs, anchor.valid_until_qs,
                            anchor.owner_epoch, anchor.counter_epoch,
                            anchor.stream_epoch, channel);
                }
                if (phase_hold) {
                    pa09_phase_trace_defer_event(
                        DSP54_FCCH_PHASE_TRACE_DEFER_ARM, now, host_cycle,
                        window_qs, &bridge->pa09_compare,
                        phase_was_deferred ? "bounded-lattice" :
                        "future-lattice");
                    result.status = DSP54_RF_PROBE_NO_PRODUCTION;
                    dsp54_bridge_pa09_probe_finish(
                        bridge, now, host_cycle, result);
                    return result;
                }
                if (!phase_capture_was_pending && !phase_was_queued &&
                    dsp54_bridge_pa09_probe_phase_queued(bridge))
                    pa09_phase_trace_defer_event(
                        DSP54_FCCH_PHASE_TRACE_DEFER_ARM, now, host_cycle,
                        window_qs, &bridge->pa09_compare,
                        "future-lattice-queued");
                if (!phase_capture_was_pending &&
                    bridge->pa09_compare.phase_queued &&
                    !bridge->pa09_compare.phase_deferred &&
                    bridge->pa09_compare.phase_target_qs > window_qs &&
                    bridge->pa09_compare.phase_target_qs - window_qs >
                        DSP54_PA09_PRODUCER_CADENCE_QS) {
                    if (pa09_phase_capture_arm(bridge, owner, window_qs)) {
                        pa09_phase_trace_defer_event(
                            DSP54_FCCH_PHASE_TRACE_DEFER_ARM, now,
                            host_cycle, window_qs, &bridge->pa09_compare,
                            "autonomous-capture");
                        result.status = DSP54_RF_PROBE_NO_PRODUCTION;
                        dsp54_bridge_pa09_probe_finish(
                            bridge, now, host_cycle, result);
                        return result;
                    }
                    pa09_phase_trace_defer_event(
                        DSP54_FCCH_PHASE_TRACE_DEFER_INVALIDATE, now,
                        host_cycle, window_qs, &bridge->pa09_compare,
                        "capture-arm-rejected");
                    dsp54_bridge_pa09_probe_phase_invalidate(bridge);
                }
                if (!phase_capture_was_pending &&
                    bridge->pa09_compare.phase_queued &&
                    bridge->pa09_compare.phase_target_qs > window_qs) {
                    result.status = DSP54_RF_PROBE_NO_PRODUCTION;
                    dsp54_bridge_pa09_probe_finish(
                        bridge, now, host_cycle, result);
                    return result;
                }
            } else {
                if (!bridge->pa09_compare.phase_capture_pending &&
                    !bridge->pa09_compare.phase_queued &&
                    ((acquisition_reopened &&
                      bridge->pa09_compare.acquisition_origin_pending &&
                      !bridge->pa09_compare.acquisition_invalid) ||
                     (bridge->pa09_compare.acquisition_origin_pending &&
                      !bridge->pa09_compare.acquisition_origin_valid &&
                      bridge->pa09_compare.acquisition_invalid != 1u) ||
                     (source_ok && !anchor.validated && !anchor.physical &&
                      bridge->pa09_compare.acquisition_origin_valid &&
                      phase_request_qs ==
                          bridge->pa09_compare.acquisition_origin_qs))) {
                    int handled = pa09_phase_ordinary_recover(
                        bridge, now, host_cycle, owner, window_qs,
                        phase_request_qs, phase_owner_epoch,
                        phase_counter_epoch, phase_stream_epoch, channel,
                        &result);
                    if (handled) {
                        dsp54_bridge_pa09_probe_finish(
                            bridge, now, host_cycle, result);
                        return result;
                    }
                }
                /* An ambiguous midpoint is not a discontinuity.  Keep the
                 * accepted future target and service this due normally; the
                 * next valid query will still arm the final residual hold.
                 * Other failures retire only when the saved anchor identity
                 * or inclusive validity boundary can no longer be proved. */
                int retain_queue = pa09_phase_queued_anchor_continuous(
                    &bridge->pa09_compare, &anchor, channel,
                    phase_request_qs);
                if (bridge->pa09_compare.phase_capture_pending &&
                    (projection.status != COBBA_RF_PHASE_AMBIGUOUS ||
                     !retain_queue)) {
                    retain_queue = 0;
                }
                if (bridge->pa09_compare.phase_capture_pending &&
                    retain_queue) {
                    result.status = DSP54_RF_PROBE_NO_PRODUCTION;
                    dsp54_bridge_pa09_probe_finish(
                        bridge, now, host_cycle, result);
                    return result;
                }
                if (!retain_queue && bridge->pa09_compare.phase_queued)
                    pa09_phase_trace_defer_event(
                        DSP54_FCCH_PHASE_TRACE_DEFER_INVALIDATE, now,
                        host_cycle, window_qs, &bridge->pa09_compare,
                        "query-invalid");
                if (!retain_queue)
                    dsp54_bridge_pa09_probe_phase_invalidate(bridge);
            }
        }
    }
    result = dsp54_bridge_rf_probe_produce(bridge, owner, now);
    if (result.status == DSP54_RF_PROBE_PRODUCED &&
        result.produced_words == 32u) {
        ctsi_int0_deliver(now, "UNFAITHFULL-pa09-rf-compare", 1u);
        result.irq_requested = 1u;
    }
    dsp54_bridge_pa09_probe_finish(bridge, now, host_cycle, result);
    return result;
}

Dsp54RfProducerResult dsp54_bridge_pa09_probe_service(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle,
    CobbaRfOwner *owner)
{
    Dsp54RfProducerResult result = { .status = DSP54_RF_PROBE_NOT_DUE };

    if (!bridge || !owner)
        return result;
    /* Keep the common idle return outside the service's large stack frame.
     * The active path copies a compare state for deferred-phase tracing, and
     * native stack probing otherwise touches those pages before this guard. */
    {
        const Dsp54Pa09CompareState *s = &bridge->pa09_compare;
        if (!s->inflight &&
            (!s->pending || now.mono_cycles < s->deadline_rtc_mono) &&
            s->live_edge_state == DSP54_PA09_LIVE_EDGE_NONE &&
            !s->acquisition_origin_pending &&
            !s->acquisition_origin_valid &&
            !s->acquisition_replay_active &&
            !s->phase_capture_pending &&
            !s->phase_deferred &&
            !s->phase_queued)
            return result;
    }

    return pa09_probe_service_active(bridge, now, host_cycle, owner);
}
