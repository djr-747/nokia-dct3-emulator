#include "dsp54_bridge_tick_pa09_private.h"

#include "dsp54_bridge_prelude.h"
#include "gsm/radio/radio_acquisition.h"
#include "hw/cobba/cobba.h"
#include "hw/cobba/cobba_rf_fcch.h"

#include <stdint.h>
#include <string.h>

Pa09CaptureResult pa09_phase_capture_service(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle,
    CobbaRfOwner *owner, Dsp54RfProducerResult *result)
{
    Dsp54Pa09CompareState *state;
    CobbaRfFcchPhaseAnchor anchor = { 0 };
    CobbaRfPhaseRequest request = { 0 };
    CobbaRfPhaseProjection projection = { 0 };
    uint16_t channel;
    uint64_t master_qs, due_qs, source_qs = 0u, current_qs;
    uint64_t origin_qs, origin_owner_epoch;
    uint32_t origin_counter_epoch, origin_stream_epoch;
    uint16_t origin_arfcn;
    uint64_t expected_target_qs = 0u;
    uint32_t generation_before, generation_after;
    uint32_t dropped_before, underruns_before;
    unsigned head;
    unsigned fifo_head_before, fifo_count_before;
    int fifo_clocked_before;
    unsigned fifo_head_staged, fifo_count_staged;
    int fifo_clocked_staged;
    Dsp54Pa09FifoEntry fifo_before[DSP54_PA09_PRODUCER_CADENCE_QS];
    Dsp54Pa09FifoEntry fifo_staged[DSP54_PA09_PRODUCER_CADENCE_QS];
    CobbaRadioFcchSignal *signal;
    int query_ok;
    int lift_ok;
    Dsp54RfProducerRequest producer_request = { 0 };
    Dsp54RfRxBlockGateVector producer_gates;
    Dsp54RfProducerOwnership producer_ownership;

    if (!bridge || !owner || !result)
        return PA09_CAPTURE_CONTINUE;
    state = &bridge->pa09_compare;
    if (!bridge->pa09_compare.phase_capture_pending)
        return PA09_CAPTURE_CONTINUE;
    if (!pa09_phase_request_identity(
            bridge, &origin_qs, &origin_owner_epoch,
            &origin_counter_epoch, &origin_stream_epoch, &origin_arfcn) ||
        origin_arfcn != cobba_rf_receiver_channel(owner)) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(bridge);
        return PA09_CAPTURE_CONSUMED;
    }
    channel = cobba_rf_receiver_channel(owner);
    signal = &owner->radio->acquisition.fcch_signal;
    if (!state->phase_queued || !state->phase_period_qs ||
        !state->phase_valid_until_qs || !owner->bts || !owner->radio ||
        !owner->handset || !owner->bts_on || !*owner->bts_on ||
        !g_rxstream_on || !owner->radio->on ||
        owner->handset->fifo_count != 0u ||
        owner->radio->capture_active || owner->radio->capture_release_anchor) {
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
        return PA09_CAPTURE_CONSUMED;
    }

    master_qs = owner->bts->clock.qs;
    if (master_qs > state->phase_valid_until_qs ||
        state->phase_target_qs > UINT64_MAX -
            DSP54_PA09_PRODUCER_CADENCE_QS) {
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
        return PA09_CAPTURE_CONSUMED;
    }
    due_qs = state->phase_target_qs + DSP54_PA09_PRODUCER_CADENCE_QS;
    if (master_qs < due_qs)
        return PA09_CAPTURE_CONTINUE;
    if (master_qs > due_qs) {
        if (!pa09_phase_capture_roll(state, master_qs)) {
            dsp54_bridge_pa09_probe_phase_invalidate(bridge);
            return PA09_CAPTURE_CONSUMED;
        }
        return PA09_CAPTURE_CONTINUE;
    }

    /* Re-run the producer's own read-only source-origin calculation at the
     * exact master boundary.  If the ordinary block would not begin at the
     * signal-derived target, do not call it and do not relabel/rebase it. */
    if (!cobba_rf_fcch_source_window_qs(
            owner, DSP54_PA09_PRODUCER_CADENCE_QS, &source_qs,
            &current_qs) || source_qs != state->phase_target_qs) {
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
        return PA09_CAPTURE_CONSUMED;
    }
    fifo_head_before = owner->handset->fifo_head;
    fifo_count_before = owner->handset->fifo_count;
    generation_before = owner->handset->fifo_block_generation;
    dropped_before = owner->handset->fifo_dropped;
    underruns_before = owner->handset->fifo_underruns;
    fifo_clocked_before = owner->handset->fifo_clocked;
    for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
        unsigned slot = (fifo_head_before + fifo_count_before + i) %
                        RF_FIFO_WORDS;
        fifo_before[i] = pa09_phase_fifo_entry_save(owner->handset, slot);
    }
    /* The one-shot must cross the same producer seam as every ordinary RF
     * block.  That seam owns synth admission, diagnostic claims, FIFO
     * schedule publication and detector input;
     * this request only changes the opportunity origin and never retimes the
     * BTS/master clock or PA09 scheduler. */
    producer_request.plan.trigger = DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE;
    producer_request.plan.mode = DSP54_RF_PRODUCER_MODE_TIMED_AIR;
    producer_request.plan.window_reason = DSP54_RF_WINDOW_PA09_COMPARE;
    producer_request.plan.reconcile_elapsed = 0u;
    producer_request.channel = channel;
    producer_request.elapsed_qs = DSP54_PA09_PRODUCER_CADENCE_QS;
    producer_request.host_cycle = host_cycle;
    producer_request.rtc_mono = now.mono_cycles;
    producer_request.dsp_steps = now.dsp_steps;
    producer_request.consumed_deadline = 0u;
    producer_request.consumed_events = 0u;
    producer_request.consumed_valid = 0u;
    producer_gates = ctsi_rx_block_gate_vector(owner->radio->on ? 1 : 0);
    producer_gates.due = 1u;
    producer_ownership = dsp54_bridge_rf_emit_producer(
        bridge, owner, &producer_request, producer_gates);
    if (producer_ownership != DSP54_RF_PRODUCER_PHYSICAL) {
        generation_after = owner->handset->fifo_block_generation;
        for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
            unsigned slot = (fifo_head_before + fifo_count_before + i) %
                            RF_FIFO_WORDS;
            pa09_phase_fifo_entry_restore(owner->handset, slot,
                                          &fifo_before[i]);
        }
        owner->handset->fifo_head = fifo_head_before;
        owner->handset->fifo_count = fifo_count_before;
        owner->handset->fifo_block_generation = generation_after;
        owner->handset->fifo_dropped = dropped_before;
        owner->handset->fifo_underruns = underruns_before;
        owner->handset->fifo_clocked = fifo_clocked_before;
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
        return PA09_CAPTURE_CONSUMED;
    }
    generation_after = owner->handset->fifo_block_generation;
    fifo_head_staged = owner->handset->fifo_head;
    fifo_count_staged = owner->handset->fifo_count;
    fifo_clocked_staged = owner->handset->fifo_clocked;
    head = fifo_head_staged;
    if (owner->handset->fifo_count != DSP54_PA09_PRODUCER_CADENCE_QS ||
        generation_after == generation_before ||
        owner->handset->fifo_dropped != dropped_before ||
        owner->handset->fifo_underruns != underruns_before) {
        goto capture_provenance_mismatch;
    }
    for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
        unsigned slot = (head + i) % RF_FIFO_WORDS;
        fifo_staged[i] = pa09_phase_fifo_entry_save(owner->handset, slot);
    }
    /* Keep the producer's physical/source chronology, detector validation,
     * and schedule ledger.  Only its consumer-visible FIFO
     * publication is staged until the queued query authorizes this block. */
    for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
        unsigned slot = (fifo_head_before + fifo_count_before + i) %
                        RF_FIFO_WORDS;
        pa09_phase_fifo_entry_restore(owner->handset, slot, &fifo_before[i]);
    }
    owner->handset->fifo_head = fifo_head_before;
    owner->handset->fifo_count = fifo_count_before;
    owner->handset->fifo_block_generation = generation_after;
    owner->handset->fifo_dropped = dropped_before;
    owner->handset->fifo_underruns = underruns_before;
    owner->handset->fifo_clocked = fifo_clocked_before;

    /* Query only after a complete physical block has rebound stale holdover
     * validation to the current detector lifetime.  The FIFO remains empty
     * throughout this authorization check. */
    memset(&anchor, 0, sizeof anchor);
    memset(&request, 0, sizeof request);
    memset(&projection, 0, sizeof projection);
    query_ok = cobba_rf_fcch_phase_query(
        owner, state->phase_target_qs, channel,
        &anchor, &request, &projection);
    lift_ok = query_ok && pa09_phase_lift_to_window(
        &projection, request.request_qs, origin_qs, source_qs,
        anchor.fcch_period_qs, anchor.valid_until_qs,
        &expected_target_qs, NULL);
    if (!query_ok || !projection.valid || !anchor.validated ||
        !anchor.physical || anchor.owner_epoch != signal->owner_epoch ||
        anchor.counter_epoch != signal->counter_epoch ||
        anchor.stream_epoch != cobba_rf_fcch_stream_epoch(
            &owner->radio->acquisition) ||
        anchor.source_arfcn != channel ||
        state->phase_arfcn != channel ||
        state->phase_period_qs != anchor.fcch_period_qs ||
        origin_arfcn != channel ||
        origin_owner_epoch == 0u || origin_counter_epoch == 0u ||
        origin_stream_epoch == 0u ||
        origin_qs > state->phase_valid_until_qs ||
        request.request_qs != state->phase_target_qs ||
        request.requested_arfcn != channel ||
        request.owner_epoch != anchor.owner_epoch ||
        request.counter_epoch != anchor.counter_epoch ||
        request.stream_epoch != anchor.stream_epoch) {
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
        return PA09_CAPTURE_CONSUMED;
    }
    if (!lift_ok) {
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
    } else if (expected_target_qs > source_qs) {
        state->phase_request_qs = origin_qs;
        state->phase_projected_qs = projection.projected_qs;
        state->phase_target_qs = expected_target_qs;
        state->phase_period_qs = anchor.fcch_period_qs;
        state->phase_delta_qs = projection.delta_qs;
        state->phase_owner_epoch = anchor.owner_epoch;
        state->phase_counter_epoch = anchor.counter_epoch;
        state->phase_stream_epoch = anchor.stream_epoch;
        state->phase_arfcn = channel;
        state->phase_valid_until_qs = anchor.valid_until_qs;
        state->phase_queued = 1u;
        state->phase_deferred = 0u;
        state->phase_capture_pending = 0u;
        if (expected_target_qs - source_qs >
            DSP54_PA09_PRODUCER_CADENCE_QS)
            (void)pa09_phase_capture_arm(bridge, owner, source_qs);
        result->status = DSP54_RF_PROBE_NO_PRODUCTION;
        result->produced_words = 0u;
        result->irq_requested = 0u;
        return PA09_CAPTURE_CONSUMED;
    } else if (expected_target_qs != source_qs) {
        goto capture_provenance_mismatch;
    }
    /* Publish precisely the staged 32 words and matching FIFO bookkeeping. */
    for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
        unsigned slot = (head + i) % RF_FIFO_WORDS;
        pa09_phase_fifo_entry_restore(owner->handset, slot, &fifo_staged[i]);
    }
    owner->handset->fifo_head = fifo_head_staged;
    owner->handset->fifo_count = fifo_count_staged;
    owner->handset->fifo_block_generation = generation_after;
    owner->handset->fifo_dropped = dropped_before;
    owner->handset->fifo_underruns = underruns_before;
    owner->handset->fifo_clocked = fifo_clocked_staged;
    *result = (Dsp54RfProducerResult){
        .status = DSP54_RF_PROBE_PRODUCED,
        .produced_words = DSP54_PA09_PRODUCER_CADENCE_QS,
        .fifo_generation = generation_after,
    };
    pa09_notify_block(now, result);
    dsp54_bridge_pa09_probe_phase_invalidate(bridge);
    return PA09_CAPTURE_PUBLISHED;

capture_provenance_mismatch:
    for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
        unsigned slot = (fifo_head_before + fifo_count_before + i) %
                        RF_FIFO_WORDS;
        pa09_phase_fifo_entry_restore(owner->handset, slot, &fifo_before[i]);
    }
    owner->handset->fifo_head = fifo_head_before;
    owner->handset->fifo_count = fifo_count_before;
    owner->handset->fifo_block_generation = generation_after;
    owner->handset->fifo_dropped = dropped_before;
    owner->handset->fifo_underruns = underruns_before;
    owner->handset->fifo_clocked = fifo_clocked_before;
    dsp54_bridge_pa09_probe_phase_invalidate(bridge);
    return PA09_CAPTURE_CONSUMED;
}
