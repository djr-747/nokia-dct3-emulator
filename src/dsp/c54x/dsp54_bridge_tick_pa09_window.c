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

 int pa09_acquisition_window_collect(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner,
    const Dsp54Pa09AcquisitionBlock *block,
    const Dsp54Pa09AcquisitionWord *words,
    Dsp54Pa09AcquisitionBlockResult result, uint16_t previous_words)
{
    Dsp54Pa09CompareState *state;
    CobbaRadioAcquisition *acquisition;
    CobbaRadioFcchSignal *signal;
    int origin;

    if (!bridge || !owner || !owner->radio || !block || !words)
        return -1;
    if (result != DSP54_PA09_ACQUISITION_BLOCK_ORIGIN_LATCHED &&
        result != DSP54_PA09_ACQUISITION_BLOCK_CONTINUED)
        return 0;
    state = &bridge->pa09_compare;
    acquisition = &owner->radio->acquisition;
    signal = &acquisition->fcch_signal;
    if (state->acquisition_replay_active ||
        previous_words >= DSP54_PA09_ACQUISITION_WINDOW_WORDS)
        return 0;
    origin = result == DSP54_PA09_ACQUISITION_BLOCK_ORIGIN_LATCHED;
    if ((!origin && previous_words > DSP54_PA09_ACQUISITION_WINDOW_WORDS -
            DSP54_PA09_PRODUCER_CADENCE_QS) ||
        state->acquisition_window_count != previous_words ||
        !state->acquisition_origin_valid || !block->physical ||
        block->capture || block->diagnostic ||
        block->fifo_dropped_before != block->fifo_dropped_after ||
        block->fifo_underruns_before != block->fifo_underruns_after ||
        block->fifo_count_before > UINT32_MAX -
            DSP54_PA09_PRODUCER_CADENCE_QS ||
        block->fifo_count_after != block->fifo_count_before +
            DSP54_PA09_PRODUCER_CADENCE_QS ||
        block->fifo_generation != state->acquisition_last_block_generation ||
        block->source_qs > UINT64_MAX -
            (DSP54_PA09_PRODUCER_CADENCE_QS - 1u) ||
        state->acquisition_last_source_qs != block->source_qs +
            DSP54_PA09_PRODUCER_CADENCE_QS - 1u ||
        state->acquisition_owner_epoch != signal->owner_epoch ||
        state->acquisition_counter_epoch != signal->counter_epoch ||
        state->acquisition_stream_epoch !=
            cobba_rf_fcch_stream_epoch(acquisition) ||
        state->acquisition_detector_generation !=
            acquisition->fcch_reset_generation ||
        state->acquisition_arfcn != block->source_arfcn ||
        block->source_arfcn != cobba_rf_receiver_channel(owner) ||
        (origin && (previous_words != 0u ||
                    state->acquisition_origin_qs != block->source_qs ||
                    state->acquisition_words !=
                        DSP54_PA09_PRODUCER_CADENCE_QS)) ||
        (!origin && previous_words == 0u))
        return -1;
    if (!origin && (state->acquisition_words !=
            (previous_words + DSP54_PA09_PRODUCER_CADENCE_QS <
                    DSP54_PA09_ACQUISITION_WINDOW_WORDS
                ? previous_words + DSP54_PA09_PRODUCER_CADENCE_QS
                : DSP54_PA09_ACQUISITION_WINDOW_WORDS) ||
        state->acquisition_origin_qs > UINT64_MAX - previous_words ||
        block->source_qs != state->acquisition_origin_qs + previous_words))
        return -1;
    if (!origin) {
        const Dsp54Pa09AcquisitionWord *last =
            &state->acquisition_window[previous_words - 1u];
        if (last->source_qs == UINT64_MAX - 1u ||
            block->source_qs != last->source_qs + 1u ||
            last->source_block == UINT32_MAX ||
            block->fifo_generation != last->source_block + 1u)
            return -1;
    }
    for (unsigned i = 0u; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
        if (words[i].source_qs != block->source_qs + i ||
            words[i].source_arfcn != block->source_arfcn ||
            words[i].source_block != block->fifo_generation ||
            words[i].from_capture ||
            (words[i].lane != 'I' && words[i].lane != 'Q'))
            return -1;
    }
    for (unsigned i = 0u; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
        state->acquisition_window[previous_words + i] = words[i];
#if defined(DSP54_TEST_HOOKS)
    if (g_test_sch_window_active) {
        if (g_test_sch_window_offset >
                DSP54_PA09_ACQUISITION_WINDOW_WORDS -
                    DSP54_PA09_PRODUCER_CADENCE_QS)
            return -1;
        for (unsigned i = 0u; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
            state->acquisition_window[previous_words + i].word =
                (uint16_t)g_test_sch_window[
                    g_test_sch_window_offset + i];
        g_test_sch_window_offset += DSP54_PA09_PRODUCER_CADENCE_QS;
        if (g_test_sch_window_offset >=
                DSP54_PA09_ACQUISITION_WINDOW_WORDS)
            g_test_sch_window_active = 0;
    }
#endif
    state->acquisition_window_count = (uint16_t)(previous_words +
        DSP54_PA09_PRODUCER_CADENCE_QS);
    if (origin)
        dsp54_bridge_pa09_acquisition_trace(
            state, "collector-start", state->acquisition_window_count,
            block->source_qs,
            block->source_qs + DSP54_PA09_PRODUCER_CADENCE_QS - 1u,
            0, 0u, 0u, 0u, 0u, 0u, 0u,
            block->fifo_count_before, block->fifo_count_after);
    if (state->acquisition_window_count ==
            DSP54_PA09_ACQUISITION_WINDOW_WORDS) {
        int16_t serialized[DSP54_PA09_ACQUISITION_WINDOW_WORDS];
        CobbaRfSchMatch match = { 0 };
        int classifier_result;
        int already_consumed = 0;
        for (unsigned i = 0u; i < DSP54_PA09_ACQUISITION_WINDOW_WORDS; ++i)
            serialized[i] = (int16_t)state->acquisition_window[i].word;
        classifier_result = cobba_rf_sch_classify_qs(
            serialized, DSP54_PA09_ACQUISITION_WINDOW_WORDS, &match);
        dsp54_bridge_pa09_acquisition_trace(
            state, "collector-complete", state->acquisition_window_count,
            state->acquisition_origin_qs,
            state->acquisition_origin_qs +
                DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u,
            classifier_result, (uint32_t)match.burst_offset_qs,
            match.confidence_q15, match.margin_q15, match.orientation,
            match.sample_phase, 0u, block->fifo_count_before,
            block->fifo_count_after);
        dsp54_bridge_pa09_acquisition_trace(
            state, "classifier-verdict", state->acquisition_window_count,
            state->acquisition_origin_qs,
            state->acquisition_origin_qs +
                DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u,
            classifier_result, (uint32_t)match.burst_offset_qs,
            match.confidence_q15, match.margin_q15, match.orientation,
            match.sample_phase, 0u, block->fifo_count_before,
            block->fifo_count_after);
        if (classifier_result == COBBA_RF_SCH_MATCH) {
            already_consumed = cobba_rf_physical_consumption_covers(
                acquisition, state->acquisition_origin_qs,
                state->acquisition_origin_qs +
                    DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u,
                state->acquisition_owner_epoch,
                state->acquisition_counter_epoch,
                state->acquisition_stream_epoch,
                state->acquisition_detector_generation,
                state->acquisition_arfcn,
                COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO);
            if (!already_consumed) {
                state->acquisition_replay_active = 1u;
                state->acquisition_replay_offset = 0u;
                dsp54_bridge_pa09_acquisition_trace(
                    state, "replay-active", state->acquisition_window_count,
                    state->acquisition_origin_qs,
                    state->acquisition_origin_qs +
                        DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u,
                    classifier_result, (uint32_t)match.burst_offset_qs,
                    match.confidence_q15, match.margin_q15,
                    match.orientation, match.sample_phase, 0u,
                    block->fifo_count_before, block->fifo_count_after);
            }
        }
    }
    return 1;
}

void dsp54_bridge_pa09_live_edge_fifo_snapshot(
    const Dsp54BridgeCtx *ctx, const CobbaRfOwner *owner,
    Dsp54Pa09LiveEdgeFifoState *snapshot)
{
    if (!snapshot)
        return;
    memset(snapshot, 0, sizeof *snapshot);
    if (!owner || !owner->handset)
        return;
    snapshot->fifo_head = owner->handset->fifo_head;
    snapshot->fifo_count = owner->handset->fifo_count;
    snapshot->fifo_generation = owner->handset->fifo_block_generation;
    snapshot->fifo_dropped = owner->handset->fifo_dropped;
    snapshot->fifo_underruns = owner->handset->fifo_underruns;
    snapshot->fifo_clocked = owner->handset->fifo_clocked;
    if (ctx) {
        const Dsp54Pa09CompareState *state = &ctx->pa09_compare;
        snapshot->acquisition_origin_valid =
            state->acquisition_origin_valid;
        snapshot->acquisition_origin_pending =
            state->acquisition_origin_pending;
        snapshot->acquisition_complete = state->acquisition_complete;
        snapshot->live_edge_state = state->live_edge_state;
        snapshot->acquisition_words = state->acquisition_words;
        snapshot->acquisition_origin_qs = state->acquisition_origin_qs;
        snapshot->acquisition_last_source_qs =
            state->acquisition_last_source_qs;
        snapshot->acquisition_last_block_generation =
            state->acquisition_last_block_generation;
        snapshot->acquisition_owner_epoch =
            state->acquisition_owner_epoch;
        snapshot->acquisition_counter_epoch =
            state->acquisition_counter_epoch;
        snapshot->acquisition_stream_epoch =
            state->acquisition_stream_epoch;
        snapshot->acquisition_reset_generation =
            state->acquisition_detector_generation;
        snapshot->acquisition_arfcn = state->acquisition_arfcn;
    }
    snapshot->live_edge_active = ctx &&
        (ctx->pa09_compare.live_edge_state != DSP54_PA09_LIVE_EDGE_NONE ||
         ctx->pa09_compare.acquisition_replay_active ||
         ctx->pa09_compare.acquisition_origin_pending ||
         (ctx->pa09_compare.acquisition_origin_valid &&
          !ctx->pa09_compare.acquisition_complete));
}

static int pa09_acquisition_replay_admit_block(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle,
    CobbaRfOwner *owner, uint16_t channel,
    const Dsp54Pa09LiveEdgeFifoState *before,
    Dsp54RfProducerResult *result)
{
    Dsp54Pa09CompareState *state = &bridge->pa09_compare;
    CobbaRadioAcquisition *acquisition = &owner->radio->acquisition;
    CobbaRfFcchTraceCoordinate coordinate;
    CobbaRfSampleResult samples[DSP54_PA09_PRODUCER_CADENCE_QS];
    Dsp54Pa09FifoEntry produced[DSP54_PA09_PRODUCER_CADENCE_QS];
    uint64_t owner_epoch, reset_generation, first_qs;
    uint32_t counter_epoch, stream_epoch, generation_after;
    uint16_t arfcn;
    unsigned head, output_head;
    uint32_t expected_count;
    uint32_t reject_mask = 0u;
    int fed = 0;
    int valid = 1;

    enum {
        REPLAY_REJECT_COUNT = 1u << 0,
        REPLAY_REJECT_FIFO = 1u << 1,
        REPLAY_REJECT_IDENTITY = 1u << 2,
        REPLAY_REJECT_CONTINUITY = 1u << 3,
        REPLAY_REJECT_CAPTURE = 1u << 4,
        REPLAY_REJECT_WORD_PROVENANCE = 1u << 5,
        REPLAY_REJECT_FEED = 1u << 6,
        REPLAY_REJECT_RETIRE = 1u << 7
    };

    if (!bridge || !owner || !owner->radio || !owner->handset ||
        !before || !result || !state->acquisition_replay_active)
        return 0;
    generation_after = owner->handset->fifo_block_generation;
    head = owner->handset->fifo_head;
    expected_count = before->fifo_count + DSP54_PA09_PRODUCER_CADENCE_QS;
    first_qs = owner->handset->fifo_src_qs[
        (head + before->fifo_count) % RF_FIFO_WORDS];
    owner_epoch = acquisition->fcch_signal.owner_epoch;
    counter_epoch = acquisition->fcch_signal.counter_epoch;
    stream_epoch = cobba_rf_fcch_stream_epoch(acquisition);
    reset_generation = acquisition->fcch_reset_generation;
    arfcn = cobba_rf_receiver_channel(owner);

    if (state->acquisition_window_count !=
            DSP54_PA09_ACQUISITION_WINDOW_WORDS ||
        state->acquisition_replay_offset >=
            DSP54_PA09_ACQUISITION_WINDOW_WORDS ||
        state->acquisition_replay_offset %
            DSP54_PA09_PRODUCER_CADENCE_QS != 0u)
        reject_mask |= REPLAY_REJECT_COUNT;
    if (before->fifo_count > RF_FIFO_WORDS -
            DSP54_PA09_PRODUCER_CADENCE_QS ||
        head != before->fifo_head ||
        owner->handset->fifo_count != expected_count ||
        expected_count > RF_FIFO_WORDS ||
        generation_after != before->fifo_generation + 1u ||
        owner->handset->fifo_dropped != before->fifo_dropped ||
        owner->handset->fifo_underruns != before->fifo_underruns)
        reject_mask |= REPLAY_REJECT_FIFO;
    if (owner_epoch != state->acquisition_owner_epoch ||
        counter_epoch != state->acquisition_counter_epoch ||
        stream_epoch != state->acquisition_stream_epoch ||
        reset_generation != state->acquisition_detector_generation ||
        arfcn != state->acquisition_arfcn || arfcn != channel)
        reject_mask |= REPLAY_REJECT_IDENTITY;
    if (before->acquisition_last_source_qs >= UINT64_MAX - 32u ||
        first_qs != before->acquisition_last_source_qs + 1u ||
        before->acquisition_last_block_generation == UINT32_MAX ||
        generation_after != before->acquisition_last_block_generation + 1u)
        reject_mask |= REPLAY_REJECT_CONTINUITY;
    if (owner->radio->capture_active || owner->radio->capture_release_anchor ||
        dsp54_descriptor_oracle_active(bridge))
        reject_mask |= REPLAY_REJECT_CAPTURE;
    if (reject_mask)
        valid = 0;

    for (unsigned i = 0u; valid && i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
        unsigned slot = (head + before->fifo_count + i) % RF_FIFO_WORDS;
        produced[i] = pa09_phase_fifo_entry_save(owner->handset, slot);
        if (produced[i].qs != first_qs + i ||
            produced[i].arfcn != channel || produced[i].block != generation_after ||
            produced[i].from_capture || produced[i].diagnostic_provider ||
            (produced[i].lane != 'I' && produced[i].lane != 'Q')) {
            valid = 0;
            reject_mask |= REPLAY_REJECT_WORD_PROVENANCE;
            break;
        }
        samples[i] = (CobbaRfSampleResult){
            .source_qs = produced[i].qs,
            .source_fn = produced[i].fn,
            .source_pos = produced[i].pos,
            .source_block = produced[i].block,
            .capture_epoch = produced[i].capture_epoch,
            .capture_index = produced[i].capture_index,
            .fifo_dropped = before->fifo_dropped,
            .fifo_underruns = before->fifo_underruns,
            .source_arfcn = produced[i].arfcn,
            .arfcn = owner->handset->synth_arfcn,
            .value = produced[i].word,
            .status = COBBA_RF_SAMPLE_STATUS_FIFO |
                      COBBA_RF_SAMPLE_STATUS_PROVENANCE,
            .reason = COBBA_RF_SAMPLE_REASON_FIFO,
            .source = COBBA_RF_SAMPLE_SOURCE_FIFO,
            .burst = produced[i].burst,
            .lane = produced[i].lane,
        };
    }
    if (valid) {
        coordinate = (CobbaRfFcchTraceCoordinate){
            .host_cycle = host_cycle,
            .mono_cycles = now.mono_cycles,
            .dsp_steps = now.dsp_steps,
            .air_qs = first_qs,
        };
        fed = cobba_rf_fcch_feed_hidden_block(
            acquisition, samples, DSP54_PA09_PRODUCER_CADENCE_QS,
            owner->radio->capture_epoch, generation_after, &coordinate);
        valid = fed && acquisition->fcch_reset_generation == reset_generation &&
            acquisition->fcch_signal.owner_epoch == owner_epoch &&
            acquisition->fcch_signal.counter_epoch == counter_epoch &&
            cobba_rf_fcch_stream_epoch(acquisition) == stream_epoch &&
            cobba_rf_receiver_channel(owner) == arfcn;
        if (!valid)
            reject_mask |= REPLAY_REJECT_FEED;
    }

    owner->handset->fifo_block_generation = generation_after;
    owner->handset->fifo_dropped = before->fifo_dropped;
    owner->handset->fifo_underruns = before->fifo_underruns;
    if (!valid) {
        if (fed)
            (void)cobba_rf_fcch_retire_hidden_block(
                acquisition, first_qs, DSP54_PA09_PRODUCER_CADENCE_QS,
                produced[0].capture_epoch ? produced[0].capture_epoch
                                          : owner->radio->capture_epoch,
                generation_after, owner_epoch, counter_epoch, arfcn,
                COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO);
        owner->handset->fifo_head = before->fifo_head;
        owner->handset->fifo_count = before->fifo_count;
        dsp54_bridge_pa09_acquisition_trace(
            state, "replay-fail-closed", state->acquisition_window_count,
            state->acquisition_origin_qs,
            state->acquisition_origin_qs <= UINT64_MAX -
                    (DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u)
                ? state->acquisition_origin_qs +
                    DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u
                : state->acquisition_last_source_qs,
            0, 0u, 0u, 0u, 0u, 0u, reject_mask,
            before->fifo_count, (uint16_t)owner->handset->fifo_count);
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            bridge, DSP54_PA09_ORIGIN_LIFECYCLE_LIVE_EDGE_ADMISSION);
        state->live_edge_block_hidden = 1u;
        *result = (Dsp54RfProducerResult){
            .status = DSP54_RF_PROBE_NO_PRODUCTION,
            .fifo_generation = generation_after,
        };
        return -1;
    }
    if (!cobba_rf_fcch_retire_hidden_block(
            acquisition, first_qs, DSP54_PA09_PRODUCER_CADENCE_QS,
            produced[0].capture_epoch ? produced[0].capture_epoch
                                      : owner->radio->capture_epoch,
            generation_after, owner_epoch, counter_epoch, arfcn,
            COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO)) {
        owner->handset->fifo_head = before->fifo_head;
        owner->handset->fifo_count = before->fifo_count;
        reject_mask |= REPLAY_REJECT_RETIRE;
        dsp54_bridge_pa09_acquisition_trace(
            state, "replay-fail-closed", state->acquisition_window_count,
            state->acquisition_origin_qs,
            state->acquisition_origin_qs <= UINT64_MAX -
                    (DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u)
                ? state->acquisition_origin_qs +
                    DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u
                : state->acquisition_last_source_qs,
            0, 0u, 0u, 0u, 0u, 0u, reject_mask,
            before->fifo_count, (uint16_t)owner->handset->fifo_count);
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            bridge, DSP54_PA09_ORIGIN_LIFECYCLE_LIVE_EDGE_ADMISSION);
        state->live_edge_block_hidden = 1u;
        *result = (Dsp54RfProducerResult){
            .status = DSP54_RF_PROBE_NO_PRODUCTION,
            .fifo_generation = generation_after,
        };
        return -1;
    }

    state->acquisition_last_source_qs = first_qs +
        DSP54_PA09_PRODUCER_CADENCE_QS - 1u;
    state->acquisition_last_block_generation = generation_after;
    output_head = (head + before->fifo_count) % RF_FIFO_WORDS;
    for (unsigned i = 0u; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
        Dsp54Pa09FifoEntry replayed;
        pa09_acquisition_window_load(
            &replayed, &state->acquisition_window[
                state->acquisition_replay_offset + i]);
        replayed.fcch_already_observed = 1u;
        pa09_phase_fifo_entry_restore(
            owner->handset, (output_head + i) % RF_FIFO_WORDS, &replayed);
    }
    owner->handset->fifo_head = head;
    owner->handset->fifo_count = expected_count;
    state->acquisition_replay_offset = (uint16_t)(
        state->acquisition_replay_offset + DSP54_PA09_PRODUCER_CADENCE_QS);
    if (state->acquisition_replay_offset >=
            DSP54_PA09_ACQUISITION_WINDOW_WORDS) {
        dsp54_bridge_pa09_acquisition_trace(
            state, "replay-complete", state->acquisition_window_count,
            state->acquisition_origin_qs,
            state->acquisition_origin_qs <= UINT64_MAX -
                    (DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u)
                ? state->acquisition_origin_qs +
                    DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u
                : state->acquisition_last_source_qs,
            0, 0u, 0u, 0u, 0u, 0u, 0u,
            before->fifo_count, (uint16_t)owner->handset->fifo_count);
        state->acquisition_replay_active = 0u;
        state->acquisition_replay_offset = 0u;
        state->acquisition_window_count = 0u;
        dsp54_bridge_pa09_acquisition_trace(
            state, "replay-inactive-complete", 0u,
            state->acquisition_origin_qs,
            state->acquisition_last_source_qs,
            0, 0u, 0u, 0u, 0u, 0u, 0u,
            before->fifo_count, (uint16_t)owner->handset->fifo_count);
    }
    state->live_edge_block_hidden = 0u;
    *result = (Dsp54RfProducerResult){
        .status = DSP54_RF_PROBE_PRODUCED,
        .produced_words = DSP54_PA09_PRODUCER_CADENCE_QS,
        .fifo_generation = generation_after,
        .irq_requested = 1u,
    };
    return 1;
}

int dsp54_bridge_pa09_live_edge_admit_block(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle,
    CobbaRfOwner *owner, uint16_t channel,
    const Dsp54Pa09LiveEdgeFifoState *before,
    Dsp54RfProducerResult *result)
{
    Dsp54Pa09CompareState *state;
    Dsp54Pa09FifoEntry staged[DSP54_PA09_PRODUCER_CADENCE_QS];
    CobbaRfSampleResult samples[DSP54_PA09_PRODUCER_CADENCE_QS];
    CobbaRadioAcquisition *acquisition;
    CobbaRadioFcchSignal *signal;
    uint64_t window_qs = 0u, first_anchor_qs;
    uint64_t owner_epoch, reset_generation;
    uint32_t counter_epoch, stream_epoch, generation_after;
    uint16_t arfcn;
    unsigned staged_head;
    int fifo_clocked_after, hidden_fed = 0, invalid = 0, release = 0;
    int origin_block, acquisition_advanced = 0;
    const char *invalid_reason = "p03-continuity";

    if (!bridge || !owner || !owner->handset || !owner->radio || !before ||
        !result)
        return 0;
    if (bridge->pa09_compare.acquisition_replay_active)
        return pa09_acquisition_replay_admit_block(
            bridge, now, host_cycle, owner, channel, before, result);
    if (bridge->pa09_compare.live_edge_state ==
            DSP54_PA09_LIVE_EDGE_NONE) {
        if (!before->live_edge_active)
            return 0;
        /* Origin validation can invalidate the acquisition inside the
         * producer; its failed first block must remain hidden too. */
        dsp54_bridge_pa09_live_edge_trace_event(
            bridge, now, host_cycle, owner, before,
            owner->handset->fifo_count
                ? owner->handset->fifo_src_qs[
                    owner->handset->fifo_head % RF_FIFO_WORDS] : 0u,
            owner->handset->fifo_block_generation,
            "p03-origin-invalidation", 0);
        owner->handset->fifo_head = before->fifo_head;
        owner->handset->fifo_count = before->fifo_count;
        bridge->pa09_compare.live_edge_block_hidden = 1u;
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            bridge, DSP54_PA09_ORIGIN_LIFECYCLE_BLOCK_PROVENANCE);
        *result = (Dsp54RfProducerResult){
            .status = DSP54_RF_PROBE_NO_PRODUCTION,
            .fifo_generation = owner->handset->fifo_block_generation,
        };
        return -1;
    }
    state = &bridge->pa09_compare;
    acquisition = &owner->radio->acquisition;
    signal = &acquisition->fcch_signal;
    state->live_edge_trace_host_cycle = host_cycle;
    state->live_edge_trace_mono_cycles = now.mono_cycles;
    state->live_edge_trace_dsp_steps = now.dsp_steps;
    state->live_edge_trace_staged_first_qs = 0u;
    state->live_edge_trace_staged_generation = 0u;
    state->live_edge_trace_fifo_count_before = before->fifo_count;
    state->live_edge_trace_fifo_dropped_before = before->fifo_dropped;
    state->live_edge_trace_fifo_underruns_before = before->fifo_underruns;
    state->live_edge_trace_fifo_count_after = owner->handset->fifo_count;
    state->live_edge_trace_fifo_dropped_after = owner->handset->fifo_dropped;
    state->live_edge_trace_fifo_underruns_after =
        owner->handset->fifo_underruns;
    owner_epoch = signal->owner_epoch;
    counter_epoch = signal->counter_epoch;
    stream_epoch = cobba_rf_fcch_stream_epoch(acquisition);
    reset_generation = acquisition->fcch_reset_generation;
    arfcn = cobba_rf_receiver_channel(owner);
    if (reset_generation != state->phase_reset_generation) {
        invalid = 1;
        invalid_reason = "p03-reset";
    } else if (owner_epoch != state->phase_owner_epoch ||
        counter_epoch != state->phase_counter_epoch ||
        stream_epoch != state->phase_stream_epoch ||
        state->phase_request_qs != state->acquisition_origin_qs ||
        arfcn != state->phase_arfcn || arfcn != channel) {
        invalid = 1;
        invalid_reason = "p03-identity";
    } else if (before->fifo_count != 0u ||
        owner->handset->fifo_count != DSP54_PA09_PRODUCER_CADENCE_QS ||
        owner->handset->fifo_block_generation == before->fifo_generation ||
        owner->handset->fifo_dropped != before->fifo_dropped ||
        owner->handset->fifo_underruns != before->fifo_underruns) {
        invalid = 1;
        invalid_reason = "p03-continuity";
    } else if (owner->radio->capture_active ||
        owner->radio->capture_release_anchor ||
        dsp54_descriptor_oracle_active(bridge)) {
        invalid = 1;
        invalid_reason = "p03-close";
    }
    staged_head = owner->handset->fifo_head;
    generation_after = owner->handset->fifo_block_generation;
    state->live_edge_trace_staged_first_qs =
        owner->handset->fifo_src_qs[staged_head % RF_FIFO_WORDS];
    state->live_edge_trace_staged_generation = generation_after;
    fifo_clocked_after = owner->handset->fifo_clocked;
    first_anchor_qs = signal->anchor_qs;
    if (!invalid) {
        window_qs = owner->handset->fifo_src_qs[staged_head % RF_FIFO_WORDS];
        origin_block = !before->acquisition_origin_valid &&
            before->acquisition_origin_pending;
        if (origin_block) {
            if (!state->acquisition_origin_valid ||
                window_qs != state->acquisition_origin_qs ||
                generation_after != state->acquisition_last_block_generation ||
                state->acquisition_last_source_qs != window_qs +
                    DSP54_PA09_PRODUCER_CADENCE_QS - 1u ||
                state->acquisition_words != DSP54_PA09_PRODUCER_CADENCE_QS ||
                state->acquisition_owner_epoch !=
                    before->acquisition_owner_epoch ||
                state->acquisition_counter_epoch !=
                    before->acquisition_counter_epoch ||
                state->acquisition_stream_epoch !=
                    before->acquisition_stream_epoch ||
                state->acquisition_detector_generation !=
                    before->acquisition_reset_generation ||
                state->acquisition_arfcn != before->acquisition_arfcn)
                invalid = 1;
            else
                acquisition_advanced = 1;
        } else if (!before->acquisition_origin_valid) {
            invalid = 1;
        } else {
            uint64_t expected_last_source_qs = window_qs <= UINT64_MAX -
                    (DSP54_PA09_PRODUCER_CADENCE_QS - 1u)
                ? window_qs + DSP54_PA09_PRODUCER_CADENCE_QS - 1u
                : UINT64_MAX;
            uint16_t expected_words = before->acquisition_words <
                    31u * DSP54_PA09_PRODUCER_CADENCE_QS
                ? (uint16_t)(before->acquisition_words +
                    DSP54_PA09_PRODUCER_CADENCE_QS)
                : before->acquisition_words;
            uint8_t expected_complete = expected_words >=
                31u * DSP54_PA09_PRODUCER_CADENCE_QS;
            int live_advanced =
                state->acquisition_origin_valid &&
                state->acquisition_origin_qs == before->acquisition_origin_qs &&
                state->acquisition_last_source_qs == expected_last_source_qs &&
                state->acquisition_last_block_generation == generation_after &&
                state->acquisition_words == expected_words &&
                state->acquisition_complete == expected_complete;
            if (window_qs > UINT64_MAX -
                    (DSP54_PA09_PRODUCER_CADENCE_QS - 1u) ||
                state->acquisition_owner_epoch !=
                    before->acquisition_owner_epoch ||
                state->acquisition_counter_epoch !=
                    before->acquisition_counter_epoch ||
                state->acquisition_stream_epoch !=
                    before->acquisition_stream_epoch ||
                state->acquisition_detector_generation !=
                    before->acquisition_reset_generation ||
                state->acquisition_arfcn != before->acquisition_arfcn ||
                !live_advanced)
                invalid = 1;
            if (!invalid) {
                if (before->acquisition_last_source_qs == UINT64_MAX ||
                    before->acquisition_last_source_qs == UINT64_MAX - 1u ||
                    window_qs != before->acquisition_last_source_qs + 1u ||
                    before->fifo_generation !=
                        before->acquisition_last_block_generation ||
                    before->acquisition_last_block_generation == UINT32_MAX ||
                    generation_after !=
                        before->acquisition_last_block_generation + 1u)
                    invalid = 1;
                else
                    acquisition_advanced = 1;
            }
        }
        for (unsigned i = 0; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
            unsigned slot = (staged_head + i) % RF_FIFO_WORDS;
            staged[i] = pa09_phase_fifo_entry_save(owner->handset, slot);
            if (invalid || staged[i].qs != window_qs + i ||
                staged[i].arfcn != channel ||
                staged[i].block != generation_after || staged[i].from_capture ||
                staged[i].diagnostic_provider ||
                (staged[i].lane != 'I' && staged[i].lane != 'Q')) {
                invalid = 1;
                break;
            }
            samples[i] = (CobbaRfSampleResult){
                .source_qs = staged[i].qs, .source_fn = staged[i].fn,
                .source_pos = staged[i].pos, .source_block = staged[i].block,
                .capture_epoch = staged[i].capture_epoch,
                .capture_index = staged[i].capture_index,
                .fifo_dropped = before->fifo_dropped,
                .fifo_underruns = before->fifo_underruns,
                .source_arfcn = staged[i].arfcn,
                .arfcn = owner->handset->synth_arfcn, .value = staged[i].word,
                .status = COBBA_RF_SAMPLE_STATUS_FIFO |
                          COBBA_RF_SAMPLE_STATUS_PROVENANCE,
                .reason = COBBA_RF_SAMPLE_REASON_FIFO,
                .source = COBBA_RF_SAMPLE_SOURCE_FIFO,
                .burst = staged[i].burst, .lane = staged[i].lane,
            };
        }
    }
    if (!invalid) {
        CobbaRfFcchTraceCoordinate coordinate = {
            .host_cycle = host_cycle, .mono_cycles = now.mono_cycles,
            .dsp_steps = now.dsp_steps, .air_qs = window_qs,
        };
        int feed_ok;
#if defined(DSP54_TEST_HOOKS)
        if (g_test_hidden_feed_failure) {
            g_test_hidden_feed_failure = 0;
            feed_ok = 0;
        } else
#endif
        {
            feed_ok = cobba_rf_fcch_feed_hidden_block(
                    acquisition, samples, DSP54_PA09_PRODUCER_CADENCE_QS,
                    owner->radio->capture_epoch, generation_after, &coordinate);
        }
        if (!feed_ok)
            invalid = 1;
        if (invalid)
            invalid_reason = "p03-feed";
        else {
            hidden_fed = 1;
#if defined(DSP54_TEST_HOOKS)
            ++g_test_hidden_feed_count;
            pa09_test_publish_confirmed_edge(acquisition, owner);
#endif
        }
    }
    if (!invalid && acquisition->fcch_reset_generation != reset_generation) {
        invalid = 1;
        invalid_reason = "p03-reset";
    } else if (!invalid && (signal->owner_epoch != owner_epoch ||
        signal->counter_epoch != counter_epoch ||
        cobba_rf_fcch_stream_epoch(acquisition) != stream_epoch ||
        cobba_rf_receiver_channel(owner) != arfcn)) {
        invalid = 1;
        invalid_reason = "p03-identity";
    }

    /* All non-target blocks are hidden without rolling back producer identity
     * or its monotonic generation.  The target keeps the original FIFO block. */
    owner->handset->fifo_head = before->fifo_head;
    owner->handset->fifo_count = before->fifo_count;
    owner->handset->fifo_block_generation = generation_after;
    owner->handset->fifo_dropped = before->fifo_dropped;
    owner->handset->fifo_underruns = before->fifo_underruns;
    owner->handset->fifo_clocked = before->fifo_clocked;
    if (!invalid) {
        uint16_t expected_words = before->acquisition_words <
                31u * DSP54_PA09_PRODUCER_CADENCE_QS
            ? (uint16_t)(before->acquisition_words +
                DSP54_PA09_PRODUCER_CADENCE_QS)
            : before->acquisition_words;
        uint8_t expected_complete = expected_words >=
            31u * DSP54_PA09_PRODUCER_CADENCE_QS;
        if (state->acquisition_last_source_qs != window_qs +
                DSP54_PA09_PRODUCER_CADENCE_QS - 1u ||
            state->acquisition_last_block_generation != generation_after ||
            state->acquisition_words != expected_words ||
            state->acquisition_complete != expected_complete ||
            (!origin_block && !acquisition_advanced)) {
            invalid = 1;
            invalid_reason = "p03-continuity";
        }
    }
    if (!invalid && state->live_edge_state == DSP54_PA09_LIVE_EDGE_WAITING) {
        int anchor_advanced = signal->anchor_valid &&
            signal->anchor_qs > first_anchor_qs;
        int matching_edge = anchor_advanced &&
            signal->anchor_qs >= state->phase_request_qs &&
            signal->anchor_owner_epoch == owner_epoch &&
            signal->anchor_counter_epoch == counter_epoch &&
            signal->anchor_stream_epoch == stream_epoch &&
            signal->anchor_capture_epoch == owner->radio->capture_epoch &&
            signal->anchor_arfcn == arfcn &&
            signal->anchor_source == COBBA_RF_SAMPLE_SOURCE_FIFO &&
            signal->anchor_confidence >= 32u && signal->lattice_period_qs;
        if (anchor_advanced && !matching_edge) {
            invalid = 1;
            invalid_reason = "p03-identity";
        }
        else if (matching_edge) {
            uint64_t target_qs, period_qs = signal->lattice_period_qs;
            uint64_t valid_until_qs = 0u;
            if (period_qs > UINT64_MAX / 2u ||
                signal->anchor_qs > UINT64_MAX -
                    period_qs * 2u)
                invalid = 1;
            else {
                valid_until_qs = signal->anchor_qs + period_qs * 2u;
                if (!dsp54_bridge_pa09_live_edge_reachable_target(
                        state->acquisition_origin_qs, signal->anchor_qs,
                        state->phase_request_residual_qs, period_qs,
                        window_qs, valid_until_qs, &target_qs))
                    invalid = 1, invalid_reason = "p03-expiry";
            }
            if (invalid && strcmp(invalid_reason, "p03-expiry") != 0)
                invalid_reason = "p03-continuity";
            else if (target_qs > window_qs) {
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
    } else if (!invalid && window_qs == state->phase_target_qs) {
        release = 1;
    } else if (!invalid &&
               state->live_edge_state == DSP54_PA09_LIVE_EDGE_ARMED &&
               window_qs > state->phase_target_qs) {
        uint64_t next_target_qs;
        if (!dsp54_bridge_pa09_live_edge_reachable_target(
                state->acquisition_origin_qs, state->phase_projected_qs,
                state->phase_request_residual_qs, state->phase_period_qs,
                window_qs, state->phase_valid_until_qs, &next_target_qs)) {
            invalid = 1;
            invalid_reason = "p03-overrun";
        } else {
            uint64_t old_target_qs = state->phase_target_qs;
            state->phase_target_qs = next_target_qs;
            dsp54_bridge_pa09_live_edge_transition_trace(
                bridge, host_cycle, window_qs, state->live_edge_state,
                state->live_edge_state, old_target_qs, next_target_qs, "roll");
            if (next_target_qs == window_qs)
                release = 1;
        }
    }

    if (!invalid && release) {
        dsp54_bridge_pa09_live_edge_transition_trace(
            bridge, host_cycle, window_qs, state->live_edge_state,
            DSP54_PA09_LIVE_EDGE_NONE, state->phase_target_qs, 0u,
            "exact-release");
        if (!cobba_rf_fcch_retire_hidden_block(
                acquisition, staged[0].qs, DSP54_PA09_PRODUCER_CADENCE_QS,
                staged[0].capture_epoch ? staged[0].capture_epoch
                                        : owner->radio->capture_epoch,
                generation_after, owner_epoch, counter_epoch, arfcn,
                COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO)) {
            invalid = 1;
            invalid_reason = "p03-feed";
            hidden_fed = 0;
        }
    }
    if (!invalid && release) {
        hidden_fed = 0;
        owner->handset->fifo_head = staged_head;
        owner->handset->fifo_count = DSP54_PA09_PRODUCER_CADENCE_QS;
        owner->handset->fifo_block_generation = generation_after;
        owner->handset->fifo_dropped = before->fifo_dropped;
        owner->handset->fifo_underruns = before->fifo_underruns;
        owner->handset->fifo_clocked = fifo_clocked_after;
        bridge->pa09_compare.live_edge_block_hidden = 0u;
        bridge->pa09_compare.live_edge_trace_reason =
            DSP54_PA09_LIVE_EDGE_TRACE_RELEASE;
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
        *result = (Dsp54RfProducerResult){
            .status = DSP54_RF_PROBE_PRODUCED,
            .produced_words = DSP54_PA09_PRODUCER_CADENCE_QS,
            .fifo_generation = generation_after, .irq_requested = 1u,
        };
        return 2;
    }
    bridge->pa09_compare.live_edge_block_hidden = 1u;
    *result = (Dsp54RfProducerResult){
        .status = DSP54_RF_PROBE_NO_PRODUCTION,
        .fifo_generation = generation_after,
    };
    if (hidden_fed && !cobba_rf_fcch_retire_hidden_block(
            acquisition, staged[0].qs, DSP54_PA09_PRODUCER_CADENCE_QS,
            staged[0].capture_epoch ? staged[0].capture_epoch
                                    : owner->radio->capture_epoch,
            generation_after, owner_epoch, counter_epoch, arfcn,
            COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO)) {
        invalid = 1;
        invalid_reason = "p03-feed";
    }
    if (invalid) {
        state->live_edge_trace_reason =
            pa09_live_edge_trace_reason_code(invalid_reason);
        state->live_edge_trace_staged_first_qs = window_qs;
        state->live_edge_trace_staged_generation = generation_after;
        if (state->acquisition_invalid != DSP54_PA09_ACQUISITION_INVALID)
            dsp54_bridge_pa09_probe_acquisition_invalidate(
                bridge, pa09_origin_lifecycle_reason_from_live_edge(
                    invalid_reason));
        dsp54_bridge_pa09_probe_phase_invalidate(bridge);
        return -1;
    }
    return 1;
}

/* Return 0 when no one-shot is armed, 1 while it remains queued, 2 when it
 * has been retired (including a fail-closed identity/collision), and 3 when
 * the exact block was produced and INT0 was delivered. */
