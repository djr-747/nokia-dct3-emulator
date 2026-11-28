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

 int pa09_phase_ordinary_recover(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle,
    CobbaRfOwner *owner, uint64_t window_qs, uint64_t origin_qs,
    uint64_t origin_owner_epoch, uint32_t origin_counter_epoch,
    uint32_t origin_stream_epoch, uint16_t channel,
    Dsp54RfProducerResult *result)
{
    Dsp54Pa09FifoEntry before[DSP54_PA09_PRODUCER_CADENCE_QS];
    Dsp54Pa09FifoEntry staged[DSP54_PA09_PRODUCER_CADENCE_QS];
    CobbaRfFcchPhaseAnchor anchor = { 0 };
    CobbaRfPhaseRequest request = { 0 };
    CobbaRfPhaseProjection projection = { 0 };
    CobbaRadioFcchSignal *signal;
    CobbaRfFcchPhaseAnchor staged_identity = { 0 };
    unsigned head = owner->handset->fifo_head;
    uint32_t count = owner->handset->fifo_count;
    uint32_t generation = owner->handset->fifo_block_generation;
    uint32_t dropped = owner->handset->fifo_dropped;
    uint32_t underruns = owner->handset->fifo_underruns;
    int clocked = owner->handset->fifo_clocked;
    unsigned staged_head, staged_count;
    int staged_clocked, query_ok, lift_ok = 0;
    int future = 0, corruption = 0, hidden_fed = 0;
    CobbaRfFcchPhaseQueryFailure query_failure =
        COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NONE;
    uint16_t origin_arfcn = channel;
    int latch_origin = bridge &&
        bridge->pa09_compare.acquisition_origin_pending &&
        !bridge->pa09_compare.acquisition_origin_valid;
    uint64_t expected_target = 0u;
    uint64_t anchor_qs_before = 0u;

    if (!bridge || !owner || !owner->handset || !owner->radio || !result)
        return 0;
    signal = &owner->radio->acquisition.fcch_signal;
    anchor_qs_before = signal->anchor_qs;
    for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
        before[i] = pa09_phase_fifo_entry_save(
            owner->handset, (head + i) % RF_FIFO_WORDS);
    *result = dsp54_bridge_rf_probe_produce(bridge, owner, now);
    if (result->status != DSP54_RF_PROBE_PRODUCED ||
        result->produced_words != DSP54_PA09_PRODUCER_CADENCE_QS ||
        result->fifo_generation == generation ||
        owner->handset->fifo_count != DSP54_PA09_PRODUCER_CADENCE_QS ||
        owner->handset->fifo_dropped != dropped ||
        owner->handset->fifo_underruns != underruns) {
        corruption = result->status == DSP54_RF_PROBE_PRODUCED ||
                     owner->handset->fifo_block_generation != generation;
        goto recover_discard;
    }
    staged_head = owner->handset->fifo_head;
    staged_count = owner->handset->fifo_count;
    staged_clocked = owner->handset->fifo_clocked;
    for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
        unsigned slot = (staged_head + i) % RF_FIFO_WORDS;
        staged[i] = pa09_phase_fifo_entry_save(owner->handset, slot);
        if (staged[i].qs != window_qs + i || staged[i].arfcn != channel ||
            staged[i].block != result->fifo_generation ||
            staged[i].from_capture || staged[i].diagnostic_provider ||
            (staged[i].lane != 'I' && staged[i].lane != 'Q'))
            corruption = 1;
    }
    staged_identity.owner_epoch = signal->owner_epoch;
    staged_identity.counter_epoch = signal->counter_epoch;
    staged_identity.stream_epoch = cobba_rf_fcch_stream_epoch(
        &owner->radio->acquisition);
    staged_identity.fcch_qs = origin_qs;
    staged_identity.source_arfcn = channel;
    staged_identity.validated = 1u;
    staged_identity.physical = 1u;
    pa09_phase_trace_fifo_event(
        DSP54_FCCH_PHASE_TRACE_PA09_STAGE, now, host_cycle,
        &bridge->pa09_compare, origin_qs, window_qs, &staged_identity, NULL,
        bridge->pa09_compare.phase_target_qs, staged[0].qs,
        staged[DSP54_PA09_PRODUCER_CADENCE_QS - 1u].qs,
        result->fifo_generation, DSP54_FCCH_PHASE_DISPOSITION_STAGED,
        "ordinary-stage-hidden");
    if (corruption)
        goto recover_discard;

    /* An identity-boundary reopen intentionally leaves P03 origin pending.
     * The first complete producer block has now latched it at word zero; use
     * that exact new origin for the same staged validation/query transaction. */
    if (latch_origin) {
        if (!dsp54_bridge_pa09_probe_acquisition_origin(
                bridge, &origin_qs, &origin_owner_epoch,
                &origin_counter_epoch, &origin_stream_epoch, &origin_arfcn) ||
            origin_qs != window_qs || origin_arfcn != channel ||
            origin_owner_epoch == 0u || origin_counter_epoch == 0u ||
            origin_stream_epoch == 0u)
            corruption = 1;
    }
    if (corruption)
        goto recover_discard;

    /* The producer itself can latch the first immutable P03 origin.  Once
     * that happens this due is already part of live-edge mode: feed the exact
     * physical words to the detector once, hide them from P27, and never ask
     * the speculative lattice-projection query for this request. */
    if (bridge->pa09_compare.live_edge_state ==
        DSP54_PA09_LIVE_EDGE_WAITING) {
        CobbaRfSampleResult samples[DSP54_PA09_PRODUCER_CADENCE_QS];
        CobbaRfFcchTraceCoordinate coordinate = {
            .host_cycle = host_cycle,
            .mono_cycles = now.mono_cycles,
            .dsp_steps = now.dsp_steps,
            .air_qs = window_qs,
        };
        uint64_t target_qs;
        int edge_advanced;

        for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
            samples[i] = (CobbaRfSampleResult){
                .source_qs = staged[i].qs,
                .source_fn = staged[i].fn,
                .source_pos = staged[i].pos,
                .source_block = staged[i].block,
                .capture_epoch = staged[i].capture_epoch,
                .capture_index = staged[i].capture_index,
                .fifo_dropped = dropped,
                .fifo_underruns = underruns,
                .source_arfcn = staged[i].arfcn,
                .arfcn = owner->handset->synth_arfcn,
                .value = staged[i].word,
                .status = COBBA_RF_SAMPLE_STATUS_FIFO |
                          COBBA_RF_SAMPLE_STATUS_PROVENANCE,
                .reason = COBBA_RF_SAMPLE_REASON_FIFO,
                .source = COBBA_RF_SAMPLE_SOURCE_FIFO,
                .burst = staged[i].burst,
                .lane = staged[i].lane,
            };
        }
        if (!cobba_rf_fcch_feed_hidden_block(
                &owner->radio->acquisition, samples,
                DSP54_PA09_PRODUCER_CADENCE_QS,
                owner->radio->capture_epoch, result->fifo_generation,
                &coordinate))
            goto recover_discard;
        hidden_fed = 1;
        if (signal->owner_epoch != bridge->pa09_compare.phase_owner_epoch ||
            signal->counter_epoch != bridge->pa09_compare.phase_counter_epoch ||
            cobba_rf_fcch_stream_epoch(&owner->radio->acquisition) !=
                bridge->pa09_compare.phase_stream_epoch ||
            owner->radio->acquisition.fcch_reset_generation !=
                bridge->pa09_compare.phase_reset_generation ||
            cobba_rf_receiver_channel(owner) != channel)
            goto recover_discard;
#if defined(DSP54_TEST_HOOKS)
        ++g_test_hidden_feed_count;
        pa09_test_publish_confirmed_edge(&owner->radio->acquisition, owner);
#endif

        for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
            pa09_phase_fifo_entry_restore(
                owner->handset, (head + i) % RF_FIFO_WORDS, &before[i]);
        owner->handset->fifo_head = head;
        owner->handset->fifo_count = count;
        owner->handset->fifo_block_generation = result->fifo_generation;
        owner->handset->fifo_dropped = dropped;
        owner->handset->fifo_underruns = underruns;
        owner->handset->fifo_clocked = clocked;

        edge_advanced = signal->anchor_valid &&
            signal->anchor_qs > anchor_qs_before &&
            signal->anchor_qs >= origin_qs &&
            signal->anchor_owner_epoch == signal->owner_epoch &&
            signal->anchor_counter_epoch == signal->counter_epoch &&
            signal->anchor_stream_epoch == bridge->pa09_compare.phase_stream_epoch &&
            signal->anchor_capture_epoch == owner->radio->capture_epoch &&
            signal->anchor_arfcn == channel &&
            signal->anchor_source == COBBA_RF_SAMPLE_SOURCE_FIFO &&
            signal->anchor_confidence >= 32u &&
            signal->lattice_period_qs != 0u;
        if (signal->anchor_valid && signal->anchor_qs > anchor_qs_before &&
            !edge_advanced)
            goto recover_discard;
        if (edge_advanced) {
            uint64_t period = signal->lattice_period_qs;
            uint64_t valid_until;
            if (period > UINT64_MAX / 2u ||
                signal->anchor_qs > UINT64_MAX - period * 2u)
                goto recover_discard;
            valid_until = signal->anchor_qs + period * 2u;
            if (cobba_rf_phase_target_from_edge(
                    signal->anchor_qs, origin_qs,
                    bridge->pa09_compare.acquisition_residual_qs,
                    &target_qs) != COBBA_RF_PHASE_VALID ||
                !dsp54_bridge_pa09_probe_phase_arm_live_edge(
                    bridge, origin_qs,
                    bridge->pa09_compare.acquisition_residual_qs,
                    signal->anchor_qs, period, window_qs, valid_until,
                    signal->owner_epoch, signal->counter_epoch,
                    bridge->pa09_compare.phase_stream_epoch,
                    owner->radio->acquisition.fcch_reset_generation,
                    channel))
                goto recover_discard;
            target_qs = bridge->pa09_compare.phase_target_qs;
            if (target_qs == window_qs) {
                for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
                    pa09_phase_fifo_entry_restore(
                        owner->handset, (staged_head + i) % RF_FIFO_WORDS,
                        &staged[i]);
                owner->handset->fifo_head = staged_head;
                owner->handset->fifo_count = staged_count;
                owner->handset->fifo_block_generation = result->fifo_generation;
                owner->handset->fifo_dropped = dropped;
                owner->handset->fifo_underruns = underruns;
                owner->handset->fifo_clocked = staged_clocked;
                ctsi_int0_deliver(now, "UNFAITHFULL-pa09-rf-compare", 1u);
                result->irq_requested = 1u;
                bridge->pa09_compare.live_edge_state =
                    DSP54_PA09_LIVE_EDGE_NONE;
                dsp54_bridge_pa09_probe_phase_invalidate(bridge);
                return 1;
            }
        }
        if (!cobba_rf_fcch_retire_hidden_block(
                &owner->radio->acquisition, staged[0].qs,
                DSP54_PA09_PRODUCER_CADENCE_QS,
                staged[0].capture_epoch ? staged[0].capture_epoch
                                        : owner->radio->capture_epoch,
                staged[0].block, staged_identity.owner_epoch,
                staged_identity.counter_epoch, channel,
                COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO)) {
            corruption = 1;
            goto recover_discard;
        }
        hidden_fed = 0;
        result->status = DSP54_RF_PROBE_NO_PRODUCTION;
        result->produced_words = 0u;
        result->irq_requested = 0u;
        return 1;
    }

    for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
        pa09_phase_fifo_entry_restore(
            owner->handset, (head + i) % RF_FIFO_WORDS, &before[i]);
    owner->handset->fifo_head = head;
    owner->handset->fifo_count = count;
    owner->handset->fifo_block_generation = result->fifo_generation;
    owner->handset->fifo_dropped = dropped;
    owner->handset->fifo_underruns = underruns;
    owner->handset->fifo_clocked = clocked;

    query_ok = cobba_rf_fcch_phase_query_ex(
        owner, origin_qs, channel, &anchor, &request, &projection,
        &query_failure);
    if (query_ok && (!projection.valid || !anchor.validated ||
        !anchor.physical || anchor.owner_epoch != signal->owner_epoch ||
        anchor.counter_epoch != signal->counter_epoch ||
        anchor.stream_epoch != cobba_rf_fcch_stream_epoch(
            &owner->radio->acquisition) || anchor.source_arfcn != channel ||
        request.request_qs != origin_qs ||
        request.requested_arfcn != channel ||
        request.owner_epoch != anchor.owner_epoch ||
        request.counter_epoch != anchor.counter_epoch ||
        request.stream_epoch != anchor.stream_epoch ||
        origin_owner_epoch == 0u || origin_counter_epoch == 0u ||
        origin_stream_epoch == 0u || origin_qs > anchor.valid_until_qs)) {
        if (query_ok && anchor.source_arfcn != channel)
            query_failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_SOURCE_ARFCN;
        else if (query_ok && origin_qs > anchor.valid_until_qs)
            query_failure =
                COBBA_RF_FCCH_PHASE_QUERY_FAILURE_VALIDITY_EXPIRY;
        else if (query_ok)
            query_failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_IDENTITY_EPOCH;
        corruption = 1;
    }
    if (query_ok && !corruption)
        lift_ok = pa09_phase_lift_to_window(
            &projection, request.request_qs, origin_qs, window_qs,
            anchor.fcch_period_qs, anchor.valid_until_qs,
            &expected_target, &query_failure);
    if (query_ok && !corruption && !lift_ok) {
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
    }
    pa09_phase_trace_query_event(
        now, host_cycle, owner, origin_qs, origin_qs,
        bridge->pa09_compare.acquisition_origin_valid, window_qs,
        expected_target, staged[0].qs,
        staged[DSP54_PA09_PRODUCER_CADENCE_QS - 1u].qs,
        result->fifo_generation, 1, query_ok && !corruption,
        &anchor, &request, &projection, query_failure,
        query_ok && !corruption && lift_ok ? "ordinary-postquery-validated" :
                                             "ordinary-postquery-rejected");
    if (query_ok && !corruption && lift_ok &&
        expected_target > window_qs) {
        (void)dsp54_bridge_pa09_probe_phase_defer_until(
            bridge, origin_qs, &projection, anchor.fcch_period_qs,
            anchor.valid_until_qs, anchor.owner_epoch, anchor.counter_epoch,
            anchor.stream_epoch, channel);
        if (bridge->pa09_compare.phase_queued &&
            bridge->pa09_compare.phase_target_qs == expected_target) {
            future = 1;
            (void)pa09_phase_capture_arm(bridge, owner, window_qs);
        } else {
            corruption = 1;
        }
    }
    if (!corruption && !future) {
        for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
            pa09_phase_fifo_entry_restore(
                owner->handset, (staged_head + i) % RF_FIFO_WORDS,
                &staged[i]);
        owner->handset->fifo_head = staged_head;
        owner->handset->fifo_count = staged_count;
        owner->handset->fifo_block_generation = result->fifo_generation;
        owner->handset->fifo_dropped = dropped;
        owner->handset->fifo_underruns = underruns;
        owner->handset->fifo_clocked = staged_clocked;
        pa09_phase_trace_fifo_event(
            DSP54_FCCH_PHASE_TRACE_PA09_COMMIT, now, host_cycle,
            &bridge->pa09_compare, origin_qs, window_qs, &anchor,
            &projection, window_qs, staged[0].qs,
            staged[DSP54_PA09_PRODUCER_CADENCE_QS - 1u].qs,
            result->fifo_generation, DSP54_FCCH_PHASE_DISPOSITION_COMMITTED,
            "ordinary-commit");
        ctsi_int0_deliver(now, "UNFAITHFULL-pa09-rf-compare", 1u);
        result->irq_requested = 1u;
        return 1;
    }
    if (future) {
        pa09_phase_trace_fifo_event(
            DSP54_FCCH_PHASE_TRACE_PA09_STAGE, now, host_cycle,
            &bridge->pa09_compare, origin_qs, window_qs, &anchor,
            &projection, expected_target, staged[0].qs,
            staged[DSP54_PA09_PRODUCER_CADENCE_QS - 1u].qs,
            result->fifo_generation, DSP54_FCCH_PHASE_DISPOSITION_DEFERRED,
            "future-target-discard");
        result->status = DSP54_RF_PROBE_NO_PRODUCTION;
    } else
        result->status = DSP54_RF_PROBE_NO_PRODUCTION;
recover_discard:
    if (hidden_fed) {
        if (!cobba_rf_fcch_retire_hidden_block(
                &owner->radio->acquisition, staged[0].qs,
                DSP54_PA09_PRODUCER_CADENCE_QS,
                staged[0].capture_epoch ? staged[0].capture_epoch
                                        : owner->radio->capture_epoch,
                staged[0].block, staged_identity.owner_epoch,
                staged_identity.counter_epoch, channel,
                COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO))
            corruption = 1;
        hidden_fed = 0;
    }
    for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
        pa09_phase_fifo_entry_restore(
            owner->handset, (head + i) % RF_FIFO_WORDS, &before[i]);
    owner->handset->fifo_head = head;
    owner->handset->fifo_count = count;
    if (owner->handset->fifo_block_generation < result->fifo_generation)
        owner->handset->fifo_block_generation = result->fifo_generation;
    owner->handset->fifo_dropped = dropped;
    owner->handset->fifo_underruns = underruns;
    owner->handset->fifo_clocked = clocked;
    if (corruption)
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
    result->status = DSP54_RF_PROBE_NO_PRODUCTION;
    result->produced_words = 0u;
    result->irq_requested = 0u;
    (void)host_cycle;
    return 1;
}

/* Live-edge requests own each PA09 due block from the first valid origin
 * until one exact FCCH-edge-plus-residual source window is committed.  Every
 * intermediate physical block advances the production detector once while
 * its FIFO words remain invisible to P27. */
