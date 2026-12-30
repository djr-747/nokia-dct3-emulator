#include "dsp54_bridge_tick_pa09_private.h"

#include "dsp54_bridge_prelude.h"
#include "hw/cobba/cobba.h"
#include "hw/cobba/cobba_rf_fcch.h"

#include <stdint.h>

/* The FIFO must be visible before INT0. Delivery can re-enter the
 * bridge, so each producer calls here before it retires its own state. */
bool pa09_notify_block(Dsp54MachineStamp now, Dsp54RfProducerResult *result)
{
    if (result->status != DSP54_RF_PROBE_PRODUCED ||
        result->produced_words != DSP54_PA09_PRODUCER_CADENCE_QS)
        return false;
    ctsi_int0_deliver(now, "UNFAITHFULL-pa09-rf-compare", 1u);
    result->irq_requested = 1u;
    return true;
}

static Dsp54RfProducerResult produce_block(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle,
    CobbaRfOwner *owner)
{
    Dsp54RfProducerResult result = dsp54_bridge_rf_probe_produce(bridge, owner, now);
    pa09_notify_block(now, &result);
    dsp54_bridge_pa09_probe_finish(bridge, now, host_cycle, result);
    return result;
}

/* A rejected capture or a block held for a future target consumes any
 * due comparison. The ordinary producer cannot retry it. */
static Dsp54RfProducerResult skip_block(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle)
{
    Dsp54RfProducerResult result = { .status = DSP54_RF_PROBE_NO_PRODUCTION };
    if (bridge->pa09_compare.inflight ||
        dsp54_bridge_pa09_probe_take_due(bridge, now, host_cycle))
        dsp54_bridge_pa09_probe_finish(bridge, now, host_cycle, result);
    return result;
}

static bool hold_for_capture(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner, uint16_t channel,
    uint64_t origin, uint64_t window, const CobbaRfFcchPhaseAnchor *anchor,
    const CobbaRfPhaseProjection *projection)
{
    const Dsp54Pa09CompareState *pa = &bridge->pa09_compare;
    if (pa->phase_capture_pending) {
        if (pa09_phase_queued_anchor_continuous(pa, anchor, channel, origin))
            return true;
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
        return false;
    }
    if (dsp54_bridge_pa09_probe_phase_defer_until(
            bridge, origin, projection, anchor->fcch_period_qs, anchor->valid_until_qs,
            anchor->owner_epoch, anchor->counter_epoch, anchor->stream_epoch, channel))
        return true;
    if (!pa->phase_queued || pa->phase_target_qs <= window)
        return false;
    if (pa->phase_target_qs - window <= DSP54_PA09_PRODUCER_CADENCE_QS ||
        pa09_phase_capture_arm(bridge, owner, window))
        return true;
    dsp54_bridge_pa09_probe_phase_invalidate(bridge);
    return false;
}

static Dsp54RfProducerResult service_acquisition(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle,
    CobbaRfOwner *owner)
{
    Dsp54RfProducerResult result = { .status = DSP54_RF_PROBE_NOT_DUE };
    Dsp54Pa09CompareState *pa = &bridge->pa09_compare;
    const uint16_t channel = cobba_rf_receiver_channel(owner);
    const bool live = pa->live_edge_state != DSP54_PA09_LIVE_EDGE_NONE;
    const bool reopened = bridge->sem.rxstream_on &&
        dsp54_bridge_pa09_probe_acquisition_identity_sync(bridge, owner);
    if (live && reopened) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(bridge);
        return skip_block(bridge, now, host_cycle);
    }
    /* A classifier match releases one stored block per comparison. */
    if (pa->acquisition_replay_active) {
        if (!pa->inflight && !dsp54_bridge_pa09_probe_take_due(bridge, now, host_cycle))
            return result;
        return produce_block(bridge, now, host_cycle, owner);
    }

    /* The first ordinary block may already have established an origin.
     * Promote it before a pending capture can claim this same edge. */
    const bool promote = !live && bridge->sem.rxstream_on &&
        pa->acquisition_origin_valid && !pa->acquisition_invalid &&
        !pa->acquisition_complete &&
        (pa->inflight || dsp54_bridge_pa09_probe_take_due(bridge, now, host_cycle));
    if (promote)
        dsp54_bridge_pa09_probe_live_edge_wait(
            bridge, pa->acquisition_origin_qs, pa->acquisition_residual_qs,
            pa->acquisition_owner_epoch, pa->acquisition_counter_epoch,
            pa->acquisition_stream_epoch, pa->acquisition_detector_generation,
            pa->acquisition_arfcn);
    if (promote || pa->live_edge_state != DSP54_PA09_LIVE_EDGE_NONE) {
        if (!pa->inflight && !dsp54_bridge_pa09_probe_take_due(bridge, now, host_cycle))
            return result;
        if (!pa09_phase_live_edge_attempt(bridge, now, owner, channel, &result)) {
            dsp54_bridge_pa09_probe_acquisition_invalidate(bridge);
            result.status = DSP54_RF_PROBE_NO_PRODUCTION;
            result.produced_words = 0u;
            result.irq_requested = 0u;
        }
        dsp54_bridge_pa09_probe_finish(bridge, now, host_cycle, result);
        return result;
    }

    switch (pa09_phase_capture_service(bridge, now, host_cycle, owner, &result)) {
    case PA09_CAPTURE_PUBLISHED:
        return result;
    case PA09_CAPTURE_CONSUMED:
        return skip_block(bridge, now, host_cycle);
    case PA09_CAPTURE_CONTINUE:
        break;
    }

    const bool deferred = dsp54_bridge_pa09_probe_phase_deferred(bridge);
    if (!deferred && !dsp54_bridge_pa09_probe_take_due(bridge, now, host_cycle))
        return result;

    /* Deferred and ordinary compares require the same physical source.
     * Retire an expired target before selecting the acquisition origin. */
    uint64_t window_qs = 0u, current_qs = 0u, origin = 0u, owner_epoch = 0u;
    uint32_t counter_epoch = 0u, stream_epoch = 0u;
    uint16_t arfcn = 0u;
    const bool window_ok = cobba_rf_fcch_source_window_qs(
        owner, DSP54_PA09_PRODUCER_CADENCE_QS, &window_qs, &current_qs);
    if (window_ok && pa->phase_queued && !pa->phase_deferred &&
        !pa->phase_capture_pending && window_qs > pa->phase_target_qs)
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
    const bool origin_ok = pa09_phase_request_identity(
        bridge, &origin, &owner_epoch, &counter_epoch, &stream_epoch, &arfcn);
    const bool source_ok = window_ok && origin_ok && arfcn == channel;
    CobbaRfFcchPhaseAnchor anchor = {0};
    CobbaRfPhaseRequest request = {0};
    CobbaRfPhaseProjection projection = {0};
    bool valid = source_ok && cobba_rf_fcch_phase_query(
        owner, origin, channel, &anchor, &request, &projection) &&
        anchor.owner_epoch == owner_epoch && anchor.counter_epoch == counter_epoch &&
        anchor.stream_epoch == stream_epoch && anchor.source_arfcn == arfcn;
    if (deferred) {
        if (!valid)
            dsp54_bridge_pa09_probe_phase_invalidate(bridge);
        else if (!dsp54_bridge_pa09_probe_phase_ready(
                     bridge, window_qs, owner_epoch, counter_epoch, stream_epoch, channel))
            return result;
        return produce_block(bridge, now, host_cycle, owner);
    }

    uint64_t target = 0u;
    if (valid && !pa09_phase_lift_to_window(
            &projection, request.request_qs, origin, window_qs, anchor.fcch_period_qs,
            anchor.valid_until_qs, &target, NULL)) {
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
        valid = false;
    }
    if (valid) {
        if (hold_for_capture(bridge, owner, channel, origin, window_qs, &anchor, &projection))
            return skip_block(bridge, now, host_cycle);
    } else {
        const bool acquiring = pa->acquisition_origin_pending &&
            ((reopened && !pa->acquisition_invalid) ||
             (!pa->acquisition_origin_valid &&
              pa->acquisition_invalid != DSP54_PA09_ACQUISITION_INVALID));
        const bool same_origin = source_ok && !anchor.validated && !anchor.physical &&
            pa->acquisition_origin_valid && origin == pa->acquisition_origin_qs;
        if (!pa->phase_capture_pending && !pa->phase_queued && (acquiring || same_origin) &&
            pa09_phase_ordinary_recover(bridge, now, owner, window_qs, origin, owner_epoch,
                                        counter_epoch, stream_epoch, channel, &result)) {
            dsp54_bridge_pa09_probe_finish(bridge, now, host_cycle, result);
            return result;
        }
        /* An ambiguous midpoint can retain a continuous queued target. */
        const bool retain = pa09_phase_queued_anchor_continuous(pa, &anchor, channel, origin) &&
            (!pa->phase_capture_pending || projection.status == COBBA_RF_PHASE_AMBIGUOUS);
        if (pa->phase_capture_pending && retain)
            return skip_block(bridge, now, host_cycle);
        if (!retain)
            dsp54_bridge_pa09_probe_phase_invalidate(bridge);
    }
    return produce_block(bridge, now, host_cycle, owner);
}

Dsp54RfProducerResult dsp54_bridge_pa09_probe_service(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle,
    CobbaRfOwner *owner)
{
    Dsp54RfProducerResult idle = { .status = DSP54_RF_PROBE_NOT_DUE };
    if (!bridge || !owner || !owner->state)
        return idle;
    const Dsp54Pa09CompareState *pa = &bridge->pa09_compare;
    if (dsp54_pa09_busy(pa))
        return service_acquisition(bridge, now, host_cycle, owner);

    /* No pending acquisition work. Both receiver families can go
     * straight from a due compare to the normal FIFO producer. */
    if (!dsp54_pa09_due(pa, now.mono_cycles) ||
        !dsp54_bridge_pa09_probe_take_due(bridge, now, host_cycle))
        return idle;
    return produce_block(bridge, now, host_cycle, owner);
}
