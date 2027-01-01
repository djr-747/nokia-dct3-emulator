#include "dsp54_bridge_tick_pa09_private.h"

#include "dct3_dsp54.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_synth.h"
#include "dsp54_descriptor_oracle.h"
#include "dsp54_rf_edge_contract.h"
#include "dsp54_rf_monitor_bridge.h"
#include "gsm/bts/gsm_bts_clock.h"
#include "gsm/radio/clocks.h"
#include "gsm/radio/radio_acquisition.h"
#include "hw/cobba/cobba.h"
#include "hw/cobba/cobba_rf_fcch.h"
#if defined(DSP54_TEST_HOOKS)
#include "mad2/cobba.h"
#endif

#include <stdint.h>
#include <stdlib.h>

static Dsp54RfProducerRequest ctsi_rf_producer_request(
    CobbaRfOwner *owner, uint16_t channel, uint64_t elapsed_qs,
    Dsp54RfProducerTrigger trigger, Dsp54MachineStamp now,
    const Dsp54RfBlockAdvance *advance)
{
    int scan_profile = ctsi_rx_scan_block_profile_active();
    int search_dwell = 0;
    int search_air = 0;
    Dsp54RfProducerRequest request = {
        .channel = channel,
        .elapsed_qs = elapsed_qs,
        .host_cycle = g_host_cycle,
        .rtc_mono = now.mono_cycles,
        .dsp_steps = now.dsp_steps,
        .consumed_deadline = advance ? advance->deadline : 0u,
        .consumed_events = advance ? advance->events : 0u,
        .consumed_valid = advance != NULL,
    };

    /* P04=0032 is a live latch decision, not a sticky scan selection. The
     * subsequent P03-close zero therefore changes the next event's reason. */
    /* Pre-P04 search dwell (NSK/NSB): the serving-cell hunt and out-of-order
     * verify revisit keep timed air; ordinary search dwells retain scan tone. */
    if (!scan_profile && owner && owner->radio && owner->handset &&
        owner->bts_locked &&
        ctsi_rx_search_dwell_profile_active(*owner->bts_locked,
                                             owner->handset->synth_arfcn)) {
        int persistent = 0;
        search_dwell = 1;
        if (g_bc) {
            if (g_bc->search_serve_n < UINT32_MAX)
                g_bc->search_serve_n++;
            persistent =
                g_bc->search_serve_n >= SEARCH_SERVE_PERSIST_BLOCKS;
        }
        search_air = (persistent && owner->bts && owner->radio &&
                      owner->observer &&
                      ctsi_rx_search_audible_dwell_active(
                          channel, owner->bts->cfg.arfcn, owner->radio,
                          owner->observer->noise_dbm)) ||
                     ctsi_rx_search_verify_dwell_active(
                         owner->handset->synth_arfcn);
    }
    request.plan = dsp54_rf_producer_plan(trigger, scan_profile,
                                         search_dwell, search_air);
    return request;
}

/* All RF FIFO blocks cross this bridge owner. The request's typed plan keeps
 * trigger origin, producer mode, and receive-window reason distinct; COBBA
 * owns the FIFO generation and samples, while this bridge owns timing. */
Dsp54RfProducerOwnership dsp54_bridge_rf_emit_producer(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner,
    const Dsp54RfProducerRequest *request,
    Dsp54RfRxBlockGateVector producer_gates)
{
    Dsp54RfScheduleFifoSnapshot fifo_before;
    uint32_t fifo_count_after;
    uint32_t fifo_block_id;
    uint32_t fifo_dropped_before = 0u;
    uint32_t fifo_underruns_before = 0u;
    unsigned fifo_head_before = 0u;
    CobbaRfSampleObserverContext *producer_observer = NULL;
    uint16_t acquisition_words_before = bridge
        ? bridge->pa09_compare.acquisition_words : 0u;

    if (!request || !owner || !owner->radio || !owner->handset)
        return DSP54_RF_PRODUCER_PHYSICAL;

    if (bridge && bridge->dsp && dsp54_diag_private_observation_enabled()) {
        Dsp54BridgeCtx *bound = dsp54_rf_monitor_bridge_from_opaque(
            dsp54_port_opaque(bridge->dsp), &producer_observer);
        if (bound != bridge)
            producer_observer = NULL;
    }
    owner->producer_observer = producer_observer;

    if (request->plan.reconcile_elapsed && request->elapsed_qs > 32u) {
        cobba_rf_skip(owner,
                      (uint32_t)(request->elapsed_qs - 32u));
    }

    /* UNFAITHFULL: one admitted diagnostic window owns one opportunity,
     * independently of whether the DSP has already consumed its FIFO words.
     * Keep the normal source's air/downlink service while replacing its FIFO
     * output; the caller must suppress only this physical block's INT0. */
    if (dsp54_descriptor_oracle_claim_bridge(bridge, request->rtc_mono)) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(bridge);
        cobba_rf_service_bts_air(owner, request->channel, 32u);
        return DSP54_RF_PRODUCER_DIAGNOSTIC_CLAIM;
    }

    /* Only an active physical receive opportunity requires a resolved chip.
     * The explicitly admitted diagnostic window above is a separate shortcut. */
    if (cobba_rf_enabled(owner) && owner->handset->rx_enabled)
        dsp54_rf_synth_require_receiver(bridge, "producer");

    fifo_before = dsp54_bridge_rf_schedule_fifo_snapshot(
        bridge, owner->handset->fifo_count,
        owner->handset->fifo_block_generation, 1);
    fifo_head_before = owner->handset->fifo_head;
    fifo_dropped_before = owner->handset->fifo_dropped;
    fifo_underruns_before = owner->handset->fifo_underruns;
    /* A dedicated timeslot can begin after the P04 strobe. Common
     * channels retain the bank selected by P04 through the first read. */
    if (bridge && ctsi_rx_immediate_block_profile_active() &&
        owner->radio->rx_assignment.valid) {
        const DspRadioPort *radio = &bridge->tick_svc.radio;
        Dsp54RfP04Result profile = dsp54_rf_p04_result_for_topology(
            (Dsp54RfProtocol)radio->dsp_image_protocol, g_port4_latch,
            (Dsp54RfTopology)radio->rf_topology);
        uint64_t streaming_slot = 0u;
        uint64_t ready = cobba_rf_capture_ready_cycle(owner, profile.capture_geometry,
            bridge->rf_frame_counter.fine_deadline, NULL, &streaming_slot);
        /* A streaming slot can have its setup words before P09 signals
         * the first block. Consume that bank on the first edge even if
         * the prefix arrived earlier. Later edges must not restart it. */
        const bool first_stream = streaming_slot &&
            request->plan.trigger == DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE &&
            bridge->pa09_compare.opportunity_index == 1u;
        if (ready && request->rtc_mono >= ready &&
            (first_stream || request->rtc_mono - ready < GSM_QS_PER_MCU_CYCLE)) {
            cobba_rf_latched_capture_setup_invalidate(owner);
            CobbaRfLatchResult result = streaming_slot
                ? cobba_rf_latch_streaming_capture(owner, request->channel,
                      profile.capture_geometry, streaming_slot)
                : cobba_rf_latch_frame_capture(owner, request->channel,
                      profile.capture_geometry);
            if (result == COBBA_RF_LATCH_PUBLISHED)
                (void)cobba_rf_latched_capture_setup_arm(owner);
        }
    }
    if (request->plan.mode == DSP54_RF_PRODUCER_MODE_SCAN)
        cobba_rf_clock_scan_block(owner, request->channel, 32u);
    else if (request->plan.trigger == DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE &&
             request->consumed_valid)
        cobba_rf_clock_block_at(owner, request->channel, DSP54_PA09_PRODUCER_CADENCE_QS,
            gsm_bts_clock_qs_for_cycle(request->consumed_deadline));
    else
        cobba_rf_clock_block(owner, request->channel, 32u);
#if defined(DSP54_TEST_HOOKS)
    if (request->plan.mode == DSP54_RF_PRODUCER_MODE_TIMED_AIR &&
        g_test_fifo_counter_fault) {
        if (g_test_fifo_counter_fault == 1u)
            ++owner->handset->fifo_dropped;
        else
            ++owner->handset->fifo_underruns;
        g_test_fifo_counter_fault = 0u;
    }
#endif

    fifo_count_after = owner->handset->fifo_count;
    fifo_block_id = owner->handset->fifo_block_generation;

    /* The first physical word in the insertion-order block is the only
     * faithful acquisition origin.  Validate the complete 32-word block in
     * FIFO order; never select a minimum FN/pos or modulo-frame coordinate.
     * This read-only check is inert unless a P03 acquisition is pending. */
    if (request->plan.mode == DSP54_RF_PRODUCER_MODE_TIMED_AIR) {
        Dsp54Pa09AcquisitionBlock acquisition_block = { 0 };
        int phase_capture_pending = bridge &&
            bridge->pa09_compare.phase_capture_pending;
        Dsp54Pa09AcquisitionBlockResult acquisition_result =
            DSP54_PA09_ACQUISITION_BLOCK_INACTIVE;
        uint64_t first_source_qs = UINT64_MAX;
        unsigned any_capture = 0u, any_diagnostic = 0u;
        int block_valid = fifo_before.valid &&
            fifo_before.fifo_count <= RF_FIFO_WORDS - 32u &&
            fifo_count_after >= fifo_before.fifo_count + 32u &&
            fifo_count_after <= RF_FIFO_WORDS &&
            owner->handset->fifo_dropped == fifo_dropped_before &&
            owner->handset->fifo_underruns == fifo_underruns_before;
        for (unsigned i = 0u; block_valid && i < 32u; ++i) {
            unsigned slot = (fifo_head_before + fifo_before.fifo_count + i) %
                             RF_FIFO_WORDS;
            uint64_t source_qs = owner->handset->fifo_src_qs[slot];
            any_capture |= owner->handset->fifo_src_from_capture[slot] != 0u;
            any_diagnostic |= owner->handset->fifo_diagnostic_provider[slot] != 0u;
            if (i == 0u)
                first_source_qs = source_qs;
            if (source_qs == UINT64_MAX ||
                (i != 0u && source_qs != first_source_qs + i) ||
                owner->handset->fifo_src_block[slot] != fifo_block_id ||
                owner->handset->fifo_src_arfcn[slot] != request->channel ||
                owner->handset->fifo_src_from_capture[slot] ||
                owner->handset->fifo_diagnostic_provider[slot] != 0u ||
                (owner->handset->fifo_src_lane[slot] != 'I' &&
                 owner->handset->fifo_src_lane[slot] != 'Q'))
                block_valid = 0;
        }
        acquisition_block.source_qs = first_source_qs;
        acquisition_block.source_arfcn = request->channel;
        acquisition_block.fifo_generation = fifo_block_id;
        acquisition_block.fifo_count_before = fifo_before.fifo_count;
        acquisition_block.fifo_count_after = fifo_count_after;
        acquisition_block.fifo_dropped_before = fifo_dropped_before;
        acquisition_block.fifo_dropped_after = owner->handset->fifo_dropped;
        acquisition_block.fifo_underruns_before = fifo_underruns_before;
        acquisition_block.fifo_underruns_after = owner->handset->fifo_underruns;
        acquisition_block.trigger = request->plan.trigger;
        acquisition_block.physical = block_valid ? 1u : 0u;
        acquisition_block.capture = any_capture ? 1u : 0u;
        acquisition_block.diagnostic = any_diagnostic ? 1u : 0u;
        acquisition_block.source_type = any_capture
            ? COBBA_RF_FCCH_PHYSICAL_SOURCE_CAPTURE
            : COBBA_RF_FCCH_PHYSICAL_SOURCE_FIFO;
        /* A scheduled one-shot capture must not relatch or otherwise mutate
         * the immutable P03 acquisition origin. The complete physical block
         * still supplies provenance for a stale held-lattice validation. */
        if (!phase_capture_pending && bridge)
            acquisition_result = dsp54_bridge_pa09_probe_acquisition_block(
                bridge, owner, &acquisition_block);
        /* Collect the logical acquisition at the common physical producer
         * seam.  This runs once for either scheduled P03 or PA09 production,
         * after the complete FIFO tuple and acquisition identity validate. */
        if (block_valid && bridge && owner->radio &&
            (acquisition_result ==
                 DSP54_PA09_ACQUISITION_BLOCK_ORIGIN_LATCHED ||
             acquisition_result ==
                 DSP54_PA09_ACQUISITION_BLOCK_CONTINUED)) {
            Dsp54Pa09AcquisitionWord collected[32];
            unsigned block_head = owner->handset->fifo_head;
            for (unsigned i = 0u; i < 32u; ++i) {
                unsigned slot = (block_head + fifo_before.fifo_count + i) %
                                RF_FIFO_WORDS;
                collected[i] = (Dsp54Pa09AcquisitionWord){
                    .source_qs = owner->handset->fifo_src_qs[slot],
                    .source_fn = owner->handset->fifo_src_fn[slot],
                    .source_pos = owner->handset->fifo_src_pos[slot],
                    .source_block = owner->handset->fifo_src_block[slot],
                    .capture_epoch = owner->handset->fifo_src_capture_epoch[slot],
                    .capture_index = owner->handset->fifo_src_capture_index[slot],
                    .word = owner->handset->fifo[slot],
                    .source_arfcn = owner->handset->fifo_src_arfcn[slot],
                    .from_capture = owner->handset->fifo_src_from_capture[slot],
                    .burst = owner->handset->fifo_src_burst[slot],
                    .lane = owner->handset->fifo_src_lane[slot],
                };
            }
            if (pa09_acquisition_window_collect(
                    bridge, owner, &acquisition_block, collected,
                    acquisition_result, acquisition_words_before) < 0)
                dsp54_bridge_pa09_probe_acquisition_invalidate(bridge);
        }
        /* A tuner-only reset can retain a confirmed physical lattice while
         * P03's acquisition-origin lifetime remains open.  Validate the
         * first complete physical block in that new owner/counter lifetime,
         * including a scheduled one-shot capture.  Once the producer stamps
         * the current epochs, later blocks skip this metadata-only call; the
         * block remains untouched for P27. */
        if (block_valid && bridge && owner->radio) {
            CobbaRadioFcchSignal *signal =
                &owner->radio->acquisition.fcch_signal;
            int holdover_validation_stale = signal->holdover_valid &&
                (signal->holdover_validation_owner_epoch !=
                     signal->owner_epoch ||
                 signal->holdover_validation_counter_epoch !=
                     signal->counter_epoch);
            if (holdover_validation_stale) {
                /* The P03 acquisition snapshot owns phase-origin identity,
                 * but a retained holdover belongs to the detector's current
                 * tuner/counter lifetime.  Capture those epochs together at
                 * the complete-block validation point; never substitute the
                 * older immutable origin snapshot here. */
                uint64_t validation_owner_epoch = signal->owner_epoch;
                uint32_t validation_counter_epoch = signal->counter_epoch;
                (void)cobba_rf_fcch_validate_physical_source(
                    &owner->radio->acquisition,
                    (CobbaRfFcchPhysicalSource)acquisition_block.source_type,
                    acquisition_block.source_arfcn,
                    acquisition_block.source_qs,
                    validation_owner_epoch, validation_counter_epoch);
            }
        }
    }

    dsp54_bridge_rf_schedule_fifo_producer(
        bridge, DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER, fifo_before,
        fifo_count_after, fifo_block_id,
        request->host_cycle, request->rtc_mono, request->dsp_steps,
        request->consumed_deadline, request->consumed_events,
        request->consumed_valid, request->plan.trigger, request->plan.mode,
        request->plan.window_reason, producer_gates);

    if (request->plan.window_reason ==
        DSP54_RF_WINDOW_SEARCH_SCAN_DWELL) {
        cobba_rf_service_bts_air(owner, request->channel, 32u);
    }
    return DSP54_RF_PRODUCER_PHYSICAL;
}

#if defined(DSP54_TEST_HOOKS)
Dsp54RfProducerOwnership dsp54_bridge_rf_produce_window(
    CobbaRfOwner *rf, uint16_t channel, uint64_t elapsed_qs,
    Dsp54RfProducerTrigger trigger)
{
    /* Keep a test invocation's sample tap local to the request. */
    CobbaRfOwner owner = rf ? *rf : (CobbaRfOwner){0};
    return dsp54_bridge_rf_produce_window_with_gates(
        &owner, channel, elapsed_qs, trigger,
        ctsi_rx_block_gate_vector(owner.radio && owner.radio->on),
        (Dsp54MachineStamp){g_bc->tick_svc.clock.rtc_mono, g_bc->tick_svc.clock.dsp_steps}, NULL);
}
#endif

Dsp54RfProducerOwnership dsp54_bridge_rf_produce_window_with_gates(
    struct CobbaRfOwner *owner, uint16_t channel, uint64_t elapsed_qs,
    Dsp54RfProducerTrigger trigger,
    Dsp54RfRxBlockGateVector producer_gates, Dsp54MachineStamp now,
    const Dsp54RfBlockAdvance *advance)
{
    Dsp54RfProducerRequest request = ctsi_rf_producer_request(
        owner, channel, elapsed_qs, trigger, now, advance);
    Dsp54Pa09LiveEdgeFifoState before;
    Dsp54RfProducerOwnership ownership;
    Dsp54RfProducerResult admission_result = { 0 };

    dsp54_bridge_pa09_live_edge_fifo_snapshot(g_bc, owner, &before);
    if (g_bc)
        g_bc->pa09_compare.live_edge_block_hidden = 0u;
    ownership = dsp54_bridge_rf_emit_producer(
        g_bc, owner, &request, producer_gates);
#if defined(DSP54_TEST_HOOKS)
    if (ownership == DSP54_RF_PRODUCER_PHYSICAL &&
        request.plan.mode == DSP54_RF_PRODUCER_MODE_TIMED_AIR &&
        g_test_fifo_source_gap && owner && owner->handset &&
        owner->handset->fifo_count == DSP54_PA09_PRODUCER_CADENCE_QS) {
        unsigned head = owner->handset->fifo_head % RF_FIFO_WORDS;
        if (owner->handset->fifo_src_qs[head] != UINT64_MAX)
            ++owner->handset->fifo_src_qs[head];
        ++owner->handset->fifo_block_generation;
        for (unsigned i = 0u; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i)
            owner->handset->fifo_src_block[
                (head + i) % RF_FIFO_WORDS] =
                    owner->handset->fifo_block_generation;
        g_test_fifo_source_gap = 0;
    }
#endif
    if (ownership == DSP54_RF_PRODUCER_PHYSICAL && g_bc &&
        request.plan.mode == DSP54_RF_PRODUCER_MODE_TIMED_AIR)
        (void)dsp54_bridge_pa09_live_edge_admit_block(
            g_bc, owner, channel, &before, &admission_result);
    return ownership;
}

/* INT0 requires a fresh, complete block on the tuned or untuned path. */
static Dsp54RfProducerResult pa09_block_result(
    const CobbaRfOwner *owner, uint32_t previous, Dsp54RfProducerOwnership source)
{
    Dsp54RfProducerResult result = {
        .fifo_generation = owner->handset->fifo_block_generation,
        .produced_words = owner->handset->fifo_count,
        .status = DSP54_RF_PROBE_NO_PRODUCTION
    };
    if (source != DSP54_RF_PRODUCER_PHYSICAL)
        result.status = DSP54_RF_PROBE_UNAVAILABLE;
    else if (result.produced_words == DSP54_PA09_PRODUCER_CADENCE_QS &&
             result.fifo_generation != previous)
        result.status = DSP54_RF_PROBE_PRODUCED;
    return result;
}

/* P09 clocks the receiver. P04 can still select the power scan source. */
Dsp54RfProducerResult dsp54_bridge_rf_probe_produce(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner, Dsp54MachineStamp now)
{
    Dsp54RfProducerResult result = { .status = DSP54_RF_PROBE_UNAVAILABLE };
    Dsp54RfProducerRequest request = { 0 };
    Dsp54RfRxBlockGateVector gates;
    Dsp54Pa09LiveEdgeFifoState replay_before;
    Dsp54RfProducerResult replay_admission = { 0 };
    uint32_t generation_before;
    Dsp54RfProducerOwnership ownership;

    if (!bridge || bridge != dsp54_bridge_active_ctx() || !owner ||
        !owner->handset || !owner->radio)
        return result;
    result.fifo_generation = owner->handset->fifo_block_generation;
    if (!g_rxstream_on) {
        result.status = DSP54_RF_PROBE_RX_CLOSED;
        return result;
    }
    if (!owner->radio->on) {
        result.status = DSP54_RF_PROBE_RADIO_OFF;
        return result;
    }
    if (dsp54_descriptor_oracle_active(bridge))
        return result;
    generation_before = result.fifo_generation;
    /* The 6110 continues issuing blocks after IFR acknowledgements
     * even when the DSP never selects P27. Each block replaces the last. */
    const bool plussa = bridge->tick_svc.radio.rf_topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU;
    if (plussa && owner->handset->fifo_count)
        cobba_rf_discard_closed_capture(owner);
    if (owner->handset->fifo_count != 0u) {
        result.status = DSP54_RF_PROBE_FIFO_BUSY;
        return result;
    }

    Dsp54RxPath path = dsp54_bridge_rx_path(bridge);
    if (path == DSP54_RX_COBBA_RESET)
        return result;
    if (path == DSP54_RX_UNPROGRAMMED) {
        /* The digital interface clocks even without a carrier. Approximate
         * the untuned analogue residual by zero and give the FIFO no ARFCN.
         * Do not advance a BTS window or infer a successful tune. */
        cobba_rf_clock_quiet_block(owner, DSP54_PA09_PRODUCER_CADENCE_QS);
        return pa09_block_result(owner, generation_before, DSP54_RF_PRODUCER_PHYSICAL);
    }

    request.plan.trigger = DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE;
    request.plan.mode = plussa && ctsi_rx_scan_block_profile_active()
        ? DSP54_RF_PRODUCER_MODE_SCAN : DSP54_RF_PRODUCER_MODE_TIMED_AIR;
    request.plan.window_reason = request.plan.mode == DSP54_RF_PRODUCER_MODE_SCAN
        ? DSP54_RF_WINDOW_P04_SCAN : DSP54_RF_WINDOW_PA09_COMPARE;
    request.plan.reconcile_elapsed = 0u;
    request.channel = cobba_rf_receiver_channel(owner);
    request.elapsed_qs = 32u;
    request.host_cycle = bridge->sem.host_cycle;
    request.rtc_mono = now.mono_cycles;
    request.dsp_steps = now.dsp_steps;
    request.consumed_deadline = bridge->pa09_compare.deadline_rtc_mono;
    request.consumed_events = 1u;
    request.consumed_valid = 1u;
    gates = ctsi_rx_block_gate_vector(owner->radio->on ? 1 : 0);
    gates.due = 1u;

    dsp54_bridge_pa09_live_edge_fifo_snapshot(
        bridge, owner, &replay_before);

    ownership = dsp54_bridge_rf_emit_producer(
        bridge, owner, &request, gates);
    /* The common producer may complete/classify the 992-word window on this
     * very PA09 due. Re-evaluate after production so block zero is released
     * on the same real due instead of waiting for a later producer. */
    if (bridge->pa09_compare.acquisition_replay_active &&
        ownership == DSP54_RF_PRODUCER_PHYSICAL) {
        int admitted = dsp54_bridge_pa09_live_edge_admit_block(
            bridge, owner, request.channel, &replay_before, &replay_admission);
        if (admitted <= 0) {
            result = replay_admission;
            if (!result.status)
                result.status = DSP54_RF_PROBE_NO_PRODUCTION;
            result.produced_words = 0u;
            result.irq_requested = 0u;
            return result;
        }
        result = replay_admission;
        return result;
    }
    return pa09_block_result(owner, generation_before, ownership);
}
