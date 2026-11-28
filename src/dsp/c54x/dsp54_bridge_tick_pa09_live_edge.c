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

int pa09_phase_live_edge_attempt(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle,
    CobbaRfOwner *owner, uint16_t channel, Dsp54RfProducerResult *result)
{
    Dsp54Pa09CompareState *state;
    Dsp54Pa09FifoEntry before[DSP54_PA09_PRODUCER_CADENCE_QS];
    Dsp54Pa09FifoEntry staged[DSP54_PA09_PRODUCER_CADENCE_QS];
    CobbaRfSampleResult samples[DSP54_PA09_PRODUCER_CADENCE_QS];
    CobbaRadioAcquisition *acquisition;
    CobbaRadioFcchSignal *signal;
    uint64_t window_qs = 0u, current_qs = 0u;
    uint64_t first_anchor_qs;
    uint64_t owner_epoch, reset_generation;
    uint32_t counter_epoch, stream_epoch;
    uint16_t arfcn;
    unsigned fifo_head;
    uint32_t fifo_count, fifo_generation, dropped, underruns;
    int fifo_clocked;
    unsigned staged_head;
    uint32_t generation_after;
    int fifo_clocked_after;
    int release = 0;
    int invalid = 0, hidden_fed = 0;

    if (!bridge || !owner || !owner->handset || !owner->radio || !result)
        return 0;
    state = &bridge->pa09_compare;
    if (state->live_edge_state == DSP54_PA09_LIVE_EDGE_NONE)
        return 0;
    acquisition = &owner->radio->acquisition;
    signal = &acquisition->fcch_signal;
    owner_epoch = signal->owner_epoch;
    counter_epoch = signal->counter_epoch;
    stream_epoch = cobba_rf_fcch_stream_epoch(acquisition);
    reset_generation = acquisition->fcch_reset_generation;
    arfcn = cobba_rf_receiver_channel(owner);

    {
        int window_ok = cobba_rf_fcch_source_window_qs(
            owner, DSP54_PA09_PRODUCER_CADENCE_QS,
            &window_qs, &current_qs);
        if (!window_ok ||
            owner_epoch != state->phase_owner_epoch ||
            counter_epoch != state->phase_counter_epoch ||
            stream_epoch != state->phase_stream_epoch ||
            reset_generation != state->phase_reset_generation ||
            state->phase_request_qs != state->acquisition_origin_qs ||
            arfcn != state->phase_arfcn || arfcn != channel ||
            owner->handset->fifo_count != 0u ||
            owner->radio->capture_active ||
            owner->radio->capture_release_anchor ||
            dsp54_descriptor_oracle_active(bridge)) {
            invalid = 1;
            goto live_edge_discard_without_produce;
        }
    }
    fifo_head = owner->handset->fifo_head;
    fifo_count = owner->handset->fifo_count;
    fifo_generation = owner->handset->fifo_block_generation;
    dropped = owner->handset->fifo_dropped;
    underruns = owner->handset->fifo_underruns;
    fifo_clocked = owner->handset->fifo_clocked;
    for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
        before[i] = pa09_phase_fifo_entry_save(
            owner->handset, (fifo_head + i) % RF_FIFO_WORDS);

    *result = dsp54_bridge_rf_probe_produce(bridge, owner, now);
    if (bridge->pa09_compare.acquisition_replay_active &&
        result->status == DSP54_RF_PROBE_PRODUCED &&
        result->produced_words == DSP54_PA09_PRODUCER_CADENCE_QS &&
        result->irq_requested) {
        ctsi_int0_deliver(now, "UNFAITHFULL-pa09-rf-compare", 1u);
        return 1;
    }
    generation_after = owner->handset->fifo_block_generation;
    fifo_clocked_after = owner->handset->fifo_clocked;
    if (result->status != DSP54_RF_PROBE_PRODUCED ||
        result->produced_words != DSP54_PA09_PRODUCER_CADENCE_QS ||
        result->fifo_generation == fifo_generation ||
        owner->handset->fifo_count != DSP54_PA09_PRODUCER_CADENCE_QS ||
        owner->handset->fifo_dropped != dropped ||
        owner->handset->fifo_underruns != underruns) {
        invalid = 1;
        goto live_edge_restore_discard;
    }
    staged_head = owner->handset->fifo_head;
    first_anchor_qs = signal->anchor_qs;
    for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
        unsigned slot = (staged_head + i) % RF_FIFO_WORDS;
        staged[i] = pa09_phase_fifo_entry_save(owner->handset, slot);
        if (staged[i].qs != window_qs + i ||
            staged[i].arfcn != channel ||
            staged[i].block != result->fifo_generation ||
            staged[i].from_capture || staged[i].diagnostic_provider ||
            (staged[i].lane != 'I' && staged[i].lane != 'Q')) {
            invalid = 1;
            goto live_edge_restore_discard;
        }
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
    {
        CobbaRfFcchTraceCoordinate coordinate = {
            .host_cycle = host_cycle,
            .mono_cycles = now.mono_cycles,
            .dsp_steps = now.dsp_steps,
            .air_qs = window_qs,
        };
        if (!cobba_rf_fcch_feed_hidden_block(
                acquisition, samples, DSP54_PA09_PRODUCER_CADENCE_QS,
                owner->radio->capture_epoch, result->fifo_generation,
                &coordinate)) {
            invalid = 1;
            goto live_edge_restore_discard;
        }
        hidden_fed = 1;
#if defined(DSP54_TEST_HOOKS)
        ++g_test_hidden_feed_count;
        pa09_test_publish_confirmed_edge(acquisition, owner);
#endif
    }

    if (signal->owner_epoch != owner_epoch ||
        signal->counter_epoch != counter_epoch ||
        cobba_rf_fcch_stream_epoch(acquisition) != stream_epoch ||
        acquisition->fcch_reset_generation != reset_generation ||
        cobba_rf_receiver_channel(owner) != arfcn) {
        invalid = 1;
        goto live_edge_restore_discard;
    }

    /* Hide the generated block before examining detector state. Keep the
     * physical FIFO generation: the next producer block belongs after it. */
    for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
        pa09_phase_fifo_entry_restore(
            owner->handset, (fifo_head + i) % RF_FIFO_WORDS, &before[i]);
    owner->handset->fifo_head = fifo_head;
    owner->handset->fifo_count = fifo_count;
    owner->handset->fifo_block_generation = generation_after;
    owner->handset->fifo_dropped = dropped;
    owner->handset->fifo_underruns = underruns;
    owner->handset->fifo_clocked = fifo_clocked;

    if (state->live_edge_state == DSP54_PA09_LIVE_EDGE_WAITING) {
        uint64_t target_qs;
        int anchor_advanced = signal->anchor_valid &&
            signal->anchor_qs > first_anchor_qs;
        int new_edge = anchor_advanced &&
            signal->anchor_qs > first_anchor_qs &&
            signal->anchor_qs >= state->phase_request_qs &&
            signal->anchor_owner_epoch == owner_epoch &&
            signal->anchor_counter_epoch == counter_epoch &&
            signal->anchor_stream_epoch == stream_epoch &&
            signal->anchor_capture_epoch == owner->radio->capture_epoch &&
            signal->anchor_arfcn == arfcn &&
            signal->anchor_source == COBBA_RF_SAMPLE_SOURCE_FIFO &&
            signal->anchor_confidence >= 32u &&
            signal->lattice_period_qs != 0u;

        if (anchor_advanced && !new_edge) {
            invalid = 1;
            goto live_edge_hidden_discard;
        }
        if (new_edge) {
            uint64_t valid_until_qs;
            uint64_t period_qs = signal->lattice_period_qs;

            if (period_qs > UINT64_MAX / 2u ||
                signal->anchor_qs > UINT64_MAX - period_qs * 2u) {
                invalid = 1;
                goto live_edge_hidden_discard;
            }
            valid_until_qs = signal->anchor_qs + period_qs * 2u;
            if (!dsp54_bridge_pa09_live_edge_reachable_target(
                    state->acquisition_origin_qs, signal->anchor_qs,
                    state->phase_request_residual_qs, period_qs,
                    window_qs, valid_until_qs, &target_qs)) {
                invalid = 1;
                goto live_edge_hidden_discard;
            }
            if (target_qs > window_qs) {
                uint8_t old_state = state->live_edge_state;
                uint64_t old_target_qs = state->phase_target_qs;
                state->live_edge_state = DSP54_PA09_LIVE_EDGE_ARMED;
                state->phase_projected_qs = signal->anchor_qs;
                state->phase_target_qs = target_qs;
                state->phase_period_qs = period_qs;
                state->phase_valid_until_qs = valid_until_qs;
                dsp54_bridge_pa09_live_edge_transition_trace(
                    bridge, host_cycle, window_qs, old_state,
                    state->live_edge_state, old_target_qs, target_qs, "arm");
            } else
                release = 1;
        }
    } else {
        if (window_qs == state->phase_target_qs)
            release = 1;
        else if (window_qs > state->phase_target_qs) {
            uint64_t next_target_qs;
            if (!dsp54_bridge_pa09_live_edge_reachable_target(
                    state->acquisition_origin_qs,
                    state->phase_projected_qs,
                    state->phase_request_residual_qs,
                    state->phase_period_qs, window_qs,
                    state->phase_valid_until_qs, &next_target_qs)) {
                invalid = 1;
                state->live_edge_trace_reason =
                    DSP54_PA09_LIVE_EDGE_TRACE_OVERRUN;
                state->live_edge_trace_staged_first_qs = window_qs;
                goto live_edge_hidden_discard;
            }
            {
                uint64_t old_target_qs = state->phase_target_qs;
                state->phase_target_qs = next_target_qs;
                dsp54_bridge_pa09_live_edge_transition_trace(
                    bridge, host_cycle, window_qs, state->live_edge_state,
                    state->live_edge_state, old_target_qs, next_target_qs,
                    "roll");
            }
            if (next_target_qs == window_qs)
                release = 1;
        }
    }

    if (release) {
        dsp54_bridge_pa09_live_edge_transition_trace(
            bridge, host_cycle, window_qs, state->live_edge_state,
            DSP54_PA09_LIVE_EDGE_NONE, state->phase_target_qs, 0u,
            "exact-release");
        /* Exactly this staged block is now consumer-visible. Retire the
         * just-fed hidden block first so the mask gate re-arms. */
        if (!cobba_rf_fcch_retire_hidden_block(
                acquisition, staged[0].qs,
                DSP54_PA09_PRODUCER_CADENCE_QS,
                staged[0].capture_epoch ? staged[0].capture_epoch
                                        : owner->radio->capture_epoch,
                staged[0].block, owner_epoch, counter_epoch, arfcn,
                COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO)) {
            invalid = 1;
            hidden_fed = 0;
            goto live_edge_hidden_discard;
        }
        hidden_fed = 0;
        for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
            pa09_phase_fifo_entry_restore(
                owner->handset, (staged_head + i) % RF_FIFO_WORDS,
                &staged[i]);
        owner->handset->fifo_head = staged_head;
        owner->handset->fifo_count = DSP54_PA09_PRODUCER_CADENCE_QS;
        owner->handset->fifo_block_generation = generation_after;
        owner->handset->fifo_dropped = dropped;
        owner->handset->fifo_underruns = underruns;
        owner->handset->fifo_clocked = fifo_clocked_after;
        *result = (Dsp54RfProducerResult){
            .status = DSP54_RF_PROBE_PRODUCED,
            .produced_words = DSP54_PA09_PRODUCER_CADENCE_QS,
            .fifo_generation = generation_after,
            .irq_requested = 1u,
        };
        ctsi_int0_deliver(now, "UNFAITHFULL-pa09-rf-compare", 1u);
        state->live_edge_state = DSP54_PA09_LIVE_EDGE_NONE;
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
        return 1;
    }
    *result = (Dsp54RfProducerResult){
        .status = DSP54_RF_PROBE_NO_PRODUCTION,
        .produced_words = 0u,
        .fifo_generation = generation_after,
        .irq_requested = 0u,
    };
    goto live_edge_hidden_discard;

live_edge_restore_discard:
    for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
        pa09_phase_fifo_entry_restore(
            owner->handset, (fifo_head + i) % RF_FIFO_WORDS, &before[i]);
    owner->handset->fifo_head = fifo_head;
    owner->handset->fifo_count = fifo_count;
    owner->handset->fifo_block_generation = generation_after;
    owner->handset->fifo_dropped = dropped;
    owner->handset->fifo_underruns = underruns;
    owner->handset->fifo_clocked = fifo_clocked;
    if (hidden_fed) {
        if (!cobba_rf_fcch_retire_hidden_block(
                acquisition, staged[0].qs,
                DSP54_PA09_PRODUCER_CADENCE_QS,
                staged[0].capture_epoch ? staged[0].capture_epoch
                                        : owner->radio->capture_epoch,
                staged[0].block, owner_epoch, counter_epoch, arfcn,
                COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO))
            invalid = 1;
        hidden_fed = 0;
    }
live_edge_discard_without_produce:
    if (invalid) {
        if (bridge->pa09_compare.acquisition_invalid !=
                DSP54_PA09_ACQUISITION_INVALID)
            dsp54_bridge_pa09_probe_acquisition_invalidate(
                bridge, DSP54_PA09_ORIGIN_LIFECYCLE_LIVE_EDGE_ADMISSION);
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
        result->status = DSP54_RF_PROBE_NO_PRODUCTION;
        result->produced_words = 0u;
        result->irq_requested = 0u;
        return 1;
    }
live_edge_hidden_discard:
    if (hidden_fed) {
        if (!cobba_rf_fcch_retire_hidden_block(
                acquisition, staged[0].qs,
                DSP54_PA09_PRODUCER_CADENCE_QS,
                staged[0].capture_epoch ? staged[0].capture_epoch
                                        : owner->radio->capture_epoch,
                staged[0].block, owner_epoch, counter_epoch, arfcn,
                COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO))
            invalid = 1;
        hidden_fed = 0;
    }
    *result = (Dsp54RfProducerResult){
        .status = DSP54_RF_PROBE_NO_PRODUCTION,
        .fifo_generation = generation_after,
    };
    if (invalid) {
        if (bridge->pa09_compare.acquisition_invalid !=
                DSP54_PA09_ACQUISITION_INVALID)
            dsp54_bridge_pa09_probe_acquisition_invalidate(
                bridge, DSP54_PA09_ORIGIN_LIFECYCLE_HIDDEN_FEED_FAILURE);
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
    }
    return 1;
}
