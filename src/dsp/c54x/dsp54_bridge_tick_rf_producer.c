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
    if (!scan_profile && owner && owner->state && owner->handset &&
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
    int source_window_valid);

const char *pa09_acquisition_block_result_name(
    Dsp54Pa09AcquisitionBlockResult result)
{
    switch (result) {
    case DSP54_PA09_ACQUISITION_BLOCK_ORIGIN_LATCHED:
        return "origin-latched";
    case DSP54_PA09_ACQUISITION_BLOCK_CONTINUED:
        return "continued";
    case DSP54_PA09_ACQUISITION_BLOCK_SKIP_CAPTURE_PENDING:
        return "capture-pending";
    case DSP54_PA09_ACQUISITION_BLOCK_SKIP_TRIGGER:
        return "trigger-not-pa09";
    case DSP54_PA09_ACQUISITION_BLOCK_REJECT_PHYSICAL:
        return "reject-not-physical";
    case DSP54_PA09_ACQUISITION_BLOCK_REJECT_CAPTURE:
        return "reject-capture";
    case DSP54_PA09_ACQUISITION_BLOCK_REJECT_DIAGNOSTIC:
        return "reject-diagnostic";
    case DSP54_PA09_ACQUISITION_BLOCK_REJECT_FIFO_ACCOUNTING:
        return "reject-fifo-accounting";
    case DSP54_PA09_ACQUISITION_BLOCK_REJECT_OWNER_EPOCH:
        return "reject-owner-epoch";
    case DSP54_PA09_ACQUISITION_BLOCK_REJECT_COUNTER_EPOCH:
        return "reject-counter-epoch";
    case DSP54_PA09_ACQUISITION_BLOCK_REJECT_STREAM_EPOCH:
        return "reject-stream-epoch";
    case DSP54_PA09_ACQUISITION_BLOCK_REJECT_RESET_GENERATION:
        return "reject-reset-generation";
    case DSP54_PA09_ACQUISITION_BLOCK_REJECT_ARFCN:
        return "reject-arfcn";
    case DSP54_PA09_ACQUISITION_BLOCK_REJECT_SOURCE_OVERFLOW:
        return "reject-source-overflow";
    case DSP54_PA09_ACQUISITION_BLOCK_REJECT_NO_PERIOD:
        return "reject-no-period";
    case DSP54_PA09_ACQUISITION_BLOCK_REJECT_SOURCE_CONTINUITY:
        return "reject-source-continuity";
    case DSP54_PA09_ACQUISITION_BLOCK_REJECT_GENERATION_CONTINUITY:
        return "reject-generation-continuity";
    case DSP54_PA09_ACQUISITION_BLOCK_INACTIVE:
    default:
        return "inactive";
    }
}

void dsp54_bridge_pa09_live_edge_trace_event(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now, uint64_t host_cycle,
    CobbaRfOwner *owner, const Dsp54Pa09LiveEdgeFifoState *before,
    uint64_t staged_first_qs, uint32_t staged_generation,
    const char *reason, int committed)
{
    Dsp54FcchPhaseTraceEvent event = { 0 };
    Dsp54Pa09CompareState *state;
    CobbaRadioAcquisition *acquisition;
    CobbaRadioFcchSignal *signal;
    uint64_t staged_last_qs = 0u;

    if (!bridge || !owner || !owner->radio || !owner->handset || !reason)
        return;
    state = &bridge->pa09_compare;
    acquisition = &owner->radio->acquisition;
    signal = &acquisition->fcch_signal;
    if (staged_generation && staged_first_qs <= UINT64_MAX -
            (DSP54_PA09_PRODUCER_CADENCE_QS - 1u))
        staged_last_qs = staged_first_qs +
            (DSP54_PA09_PRODUCER_CADENCE_QS - 1u);
    event.kind = committed ? DSP54_FCCH_PHASE_TRACE_DEFER_RELEASE
                           : DSP54_FCCH_PHASE_TRACE_DEFER_INVALIDATE;
    event.host_cycle = host_cycle;
    event.mono_cycles = now.mono_cycles;
    event.dsp_steps = now.dsp_steps;
    event.qs = state->acquisition_last_source_qs;
    event.window_qs = staged_first_qs;
    event.request_qs = state->phase_request_qs;
    event.origin_qs = state->acquisition_origin_qs;
    event.origin_valid = state->acquisition_origin_valid;
    event.source_window_qs = staged_first_qs;
    event.target_qs = state->phase_target_qs;
    event.projected_qs = state->acquisition_last_source_qs;
    event.valid_until_qs = state->phase_valid_until_qs;
    event.period_qs = state->phase_period_qs;
    event.residual_qs = (int64_t)state->phase_request_residual_qs;
    event.delta_qs = state->acquisition_last_block_generation;
    event.fifo_first_qs = staged_first_qs;
    event.fifo_last_qs = staged_last_qs;
    event.fifo_generation = staged_generation;
    event.request_owner_epoch = state->phase_owner_epoch;
    event.request_counter_epoch = state->phase_counter_epoch;
    event.request_stream_epoch = state->phase_stream_epoch;
    event.request_arfcn = state->phase_arfcn;
    event.request_identity_valid = 1u;
    event.owner_epoch = state->phase_owner_epoch;
    event.counter_epoch = state->phase_counter_epoch;
    event.stream_epoch = state->phase_stream_epoch;
    event.arfcn = state->phase_arfcn;
    event.live_owner_epoch = signal->owner_epoch;
    event.live_counter_epoch = signal->counter_epoch;
    event.live_stream_epoch = cobba_rf_fcch_stream_epoch(acquisition);
    event.live_arfcn = cobba_rf_receiver_channel(owner);
    event.acquisition_generation = state->acquisition_generation;
    event.detector_generation = state->acquisition_detector_generation;
    event.fifo_count_before = before ? before->fifo_count : 0u;
    event.fifo_count_after = owner->handset->fifo_count;
    event.fifo_dropped_before = before ? before->fifo_dropped
                                       : owner->handset->fifo_dropped;
    event.fifo_dropped_after = owner->handset->fifo_dropped;
    event.fifo_underruns_before = before ? before->fifo_underruns
                                         : owner->handset->fifo_underruns;
    event.fifo_underruns_after = owner->handset->fifo_underruns;
    /* This lifecycle event reuses otherwise-inapplicable phase scalar slots
     * for the previous source generation, expected/live reset generations,
     * and acquisition word/complete counts. */
    event.status = state->live_edge_state;
    event.old_target_qs = state->phase_target_qs;
    event.phase_residual_q4 = 0;
    event.valid = DSP54_PA09_LIVE_EDGE_NONE;
    event.physical = state->acquisition_origin_valid;
    event.disposition = committed
        ? DSP54_FCCH_PHASE_DISPOSITION_COMMITTED
        : DSP54_FCCH_PHASE_DISPOSITION_INVALIDATED;
    event.reason = reason;
    event.failure_reason = reason;
    dsp54_rf_signal_join_fcch_phase_trace_observe(&event);
}

void dsp54_bridge_pa09_live_edge_transition_trace(
    Dsp54BridgeCtx *bridge, uint64_t host_cycle, uint64_t window_qs,
    uint8_t old_state, uint8_t new_state, uint64_t old_target_qs,
    uint64_t new_target_qs, const char *reason)
{
    Dsp54FcchPhaseTraceEvent event = { 0 };
    Dsp54Pa09CompareState *state;
    CobbaRfOwner owner;
    CobbaRadioAcquisition *acquisition;
    CobbaRadioFcchSignal *signal;

    if (!bridge || !reason)
        return;
    state = &bridge->pa09_compare;
    owner = cobba_rf_owner_from_state(bridge->tick_svc.radio.rf);
    if (!owner.radio)
        return;
    acquisition = &owner.radio->acquisition;
    signal = &acquisition->fcch_signal;
    event.kind = strcmp(reason, "wait-open") == 0
        ? DSP54_FCCH_PHASE_TRACE_DEFER_ARM
        : (strcmp(reason, "arm") == 0
            ? DSP54_FCCH_PHASE_TRACE_DEFER_ARM
            : (strcmp(reason, "roll") == 0
                ? DSP54_FCCH_PHASE_TRACE_DEFER_ROLL
                : (strcmp(reason, "exact-release") == 0
                    ? DSP54_FCCH_PHASE_TRACE_DEFER_RELEASE
                    : DSP54_FCCH_PHASE_TRACE_DEFER_INVALIDATE)));
    event.host_cycle = host_cycle ? host_cycle
                                  : state->live_edge_trace_host_cycle;
    event.mono_cycles = state->live_edge_trace_mono_cycles;
    event.dsp_steps = state->live_edge_trace_dsp_steps;
    event.qs = state->acquisition_last_source_qs;
    event.window_qs = window_qs;
    event.request_qs = state->phase_request_qs;
    event.origin_qs = state->acquisition_origin_valid
        ? state->acquisition_origin_qs : state->phase_request_qs;
    event.origin_valid = state->acquisition_origin_valid;
    event.source_window_qs = window_qs;
    event.projected_qs = state->phase_projected_qs;
    event.target_qs = new_target_qs;
    event.old_target_qs = old_target_qs;
    event.valid_until_qs = state->phase_valid_until_qs;
    event.period_qs = state->phase_period_qs;
    event.residual_qs = (int64_t)state->phase_request_residual_qs;
    event.request_owner_epoch = state->phase_owner_epoch;
    event.request_counter_epoch = state->phase_counter_epoch;
    event.request_stream_epoch = state->phase_stream_epoch;
    event.request_arfcn = state->phase_arfcn;
    event.request_identity_valid = 1u;
    event.owner_epoch = state->phase_owner_epoch;
    event.counter_epoch = state->phase_counter_epoch;
    event.stream_epoch = state->phase_stream_epoch;
    event.arfcn = state->phase_arfcn;
    event.live_owner_epoch = signal->owner_epoch;
    event.live_counter_epoch = signal->counter_epoch;
    event.live_stream_epoch = cobba_rf_fcch_stream_epoch(acquisition);
    event.live_arfcn = cobba_rf_receiver_channel(&owner);
    event.acquisition_generation = state->acquisition_generation;
    event.detector_generation = state->acquisition_detector_generation;
    event.status = old_state;
    event.valid = new_state;
    event.disposition = new_state == DSP54_PA09_LIVE_EDGE_NONE
        ? DSP54_FCCH_PHASE_DISPOSITION_INVALIDATED
        : (strcmp(reason, "roll") == 0
            ? DSP54_FCCH_PHASE_DISPOSITION_ROLLED
            : DSP54_FCCH_PHASE_DISPOSITION_DEFERRED);
    event.failure_reason = "live-edge-transition";
    event.reason = reason;
    dsp54_rf_signal_join_fcch_phase_trace_observe(&event);
}

 uint8_t pa09_live_edge_trace_reason_code(const char *reason)
{
    if (!reason) return DSP54_PA09_LIVE_EDGE_TRACE_CONTINUITY;
    if (!strcmp(reason, "p03-identity"))
        return DSP54_PA09_LIVE_EDGE_TRACE_IDENTITY;
    if (!strcmp(reason, "p03-reset"))
        return DSP54_PA09_LIVE_EDGE_TRACE_RESET;
    if (!strcmp(reason, "p03-overrun"))
        return DSP54_PA09_LIVE_EDGE_TRACE_OVERRUN;
    if (!strcmp(reason, "p03-feed"))
        return DSP54_PA09_LIVE_EDGE_TRACE_FEED;
    if (!strcmp(reason, "p03-close"))
        return DSP54_PA09_LIVE_EDGE_TRACE_CLOSE;
    if (!strcmp(reason, "p03-release"))
        return DSP54_PA09_LIVE_EDGE_TRACE_RELEASE;
    return DSP54_PA09_LIVE_EDGE_TRACE_CONTINUITY;
}

Dsp54Pa09OriginLifecycleReason
pa09_origin_lifecycle_reason_from_live_edge(const char *reason)
{
    if (!reason) abort();
    if (!strcmp(reason, "p03-identity"))
        return DSP54_PA09_ORIGIN_LIFECYCLE_STREAM_IDENTITY;
    if (!strcmp(reason, "p03-reset"))
        return DSP54_PA09_ORIGIN_LIFECYCLE_RESET_IDENTITY;
    if (!strcmp(reason, "p03-overrun"))
        return DSP54_PA09_ORIGIN_LIFECYCLE_OVERRUN;
    if (!strcmp(reason, "p03-feed"))
        return DSP54_PA09_ORIGIN_LIFECYCLE_HIDDEN_FEED_FAILURE;
    if (!strcmp(reason, "p03-close"))
        return DSP54_PA09_ORIGIN_LIFECYCLE_CLOSE;
    if (!strcmp(reason, "p03-expiry"))
        return DSP54_PA09_ORIGIN_LIFECYCLE_EXPIRY;
    if (!strcmp(reason, "p03-continuity"))
        return DSP54_PA09_ORIGIN_LIFECYCLE_SOURCE_CONTINUITY;
    abort();
}

/* All RF FIFO blocks cross this bridge owner. The request's typed plan keeps
 * trigger origin, producer mode, and receive-window reason distinct; COBBA
 * owns the FIFO generation and samples, while this bridge owns timing. */
 int pa09_acquisition_window_collect(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner,
    const Dsp54Pa09AcquisitionBlock *block,
    const Dsp54Pa09AcquisitionWord *words,
    Dsp54Pa09AcquisitionBlockResult result, uint16_t previous_words);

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
    int join_enabled;
    int join_admitted;
    int origin_latch_candidate;
    int origin_source_window_valid = 0;
    uint64_t origin_bts_clock_qs = 0u, origin_bts_phase_qs = 0u;
    uint64_t origin_bts_emit_qs = 0u, origin_source_window_qs = 0u;
    uint64_t origin_current_qs = 0u;
    uint16_t acquisition_words_before = bridge
        ? bridge->pa09_compare.acquisition_words : 0u;

    origin_latch_candidate = bridge &&
        bridge->pa09_compare.acquisition_origin_pending &&
        !bridge->pa09_compare.acquisition_origin_valid;

    if (!request || !owner || !owner->state || !owner->handset)
        return DSP54_RF_PRODUCER_PHYSICAL;

    if (bridge && bridge->dsp &&
        dsp54_diag_private_observation_enabled()) {
        if (dsp54_rf_signal_join_trace_enabled()) {
            producer_observer = dsp54_rf_signal_join_observer(
                bridge, bridge->dsp, owner->state,
                bridge->rf_frame_counter.counter.epoch_generation);
        } else {
            Dsp54BridgeCtx *bound = dsp54_rf_monitor_bridge_from_opaque(
                dsp54_port_opaque(bridge->dsp), &producer_observer);
            if (bound != bridge)
                producer_observer = NULL;
        }
    }
    owner->producer_observer = producer_observer;
    join_enabled = producer_observer &&
                   dsp54_rf_signal_join_trace_enabled();
    join_admitted = join_enabled &&
                    dsp54_rf_signal_join_admitted(request->host_cycle);
    if (producer_observer && !join_admitted) {
        /* A prior in-window transaction must not leak into an out-of-window
         * P27 read.  Reset only host observation state; the emulated FIFO and
         * timing path remain untouched. */
        producer_observer->signal_join_armed = 0u;
        producer_observer->producer_latch_pending = 0u;
        producer_observer->producer_latch_seen = 0u;
        dsp54_rf_signal_join_init(&producer_observer->signal_join);
    }

    if (request->plan.reconcile_elapsed && request->elapsed_qs > 32u) {
        cobba_rf_skip(owner,
                      (uint32_t)(request->elapsed_qs - 32u));
    }

    /* UNFAITHFULL: one admitted diagnostic window owns one opportunity,
     * independently of whether the DSP has already consumed its FIFO words.
     * Keep the normal source's air/downlink service while replacing its FIFO
     * output; the caller must suppress only this physical block's INT0. */
    if (dsp54_descriptor_oracle_claim_bridge(bridge, request->rtc_mono)) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            bridge, DSP54_PA09_ORIGIN_LIFECYCLE_DIAGNOSTIC_CLAIM);
        cobba_rf_service_bts_air(owner, request->channel, 32u);
        return DSP54_RF_PRODUCER_DIAGNOSTIC_CLAIM;
    }

    /* Only an active physical receive opportunity requires a resolved chip.
     * The explicitly admitted diagnostic window above is a separate shortcut. */
    if (cobba_rf_enabled(owner) && owner->handset->rx_enabled)
        dsp54_rf_synth_require_receiver(bridge, "producer");

    if (origin_latch_candidate && request->plan.mode ==
            DSP54_RF_PRODUCER_MODE_TIMED_AIR && owner->bts &&
        owner->bts_phase_qs && owner->bts_emit_qs) {
        origin_bts_clock_qs = owner->bts->clock.qs;
        origin_bts_phase_qs = (uint64_t)*owner->bts_phase_qs;
        origin_bts_emit_qs = *owner->bts_emit_qs;
        origin_source_window_valid = cobba_rf_fcch_source_window_qs(
            owner, DSP54_PA09_PRODUCER_CADENCE_QS,
            &origin_source_window_qs, &origin_current_qs);
    }

    /* Passive request half of the RF/P27 join.  The generation is the block
     * that the existing COBBA producer is about to allocate; no FIFO or clock
     * state is changed by this observation. */
    if (join_admitted) {
        Dsp54RfSignalJoinRequest join_request;
        Dsp54RfSignalJoinResult join_result;
        memset(&join_request, 0, sizeof join_request);
        join_request.owner_epoch = producer_observer->owner_epoch;
        join_request.counter_epoch = bridge
            ? bridge->rf_frame_counter.counter.epoch_generation : 0u;
        join_request.fifo_generation = owner->handset->fifo_block_generation ==
            UINT32_MAX ? 0u : owner->handset->fifo_block_generation + 1u;
        join_request.request_mono = request->rtc_mono;
        join_request.request_host_cycle = request->host_cycle;
        join_request.requested_arfcn = request->channel;
        join_request.kind = request->plan.trigger ==
            DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE
            ? DSP54_RF_SIGNAL_JOIN_REQUEST_PA09_COMPARE
            : DSP54_RF_SIGNAL_JOIN_REQUEST_PHYSICAL;
        join_result = dsp54_rf_signal_join_request(
            &producer_observer->signal_join, &join_request);
        producer_observer->signal_join_armed = join_result.valid ? 1u : 0u;
        dsp54_rf_signal_join_trace(&producer_observer->signal_join,
                                   join_request.fifo_generation, "request");
        fifo_dropped_before = owner->handset->fifo_dropped;
        /* Arm the chronological producer latch before the clock enters
         * rf_generate_sample().  The callback records the first absolute-qS
         * event; no post-clock FIFO scan may choose a smaller modulo-frame
         * position at a 4999 -> 0 boundary. */
        memset(&producer_observer->producer_latch, 0,
               sizeof producer_observer->producer_latch);
        producer_observer->producer_latch.owner_epoch =
            join_request.owner_epoch;
        producer_observer->producer_latch.counter_epoch =
            join_request.counter_epoch;
        producer_observer->producer_latch.fifo_generation =
            join_request.fifo_generation;
        producer_observer->producer_latch.source_qs = UINT64_MAX;
        producer_observer->producer_latch.source_arfcn = 0xFFFFu;
        producer_observer->producer_latch.read_arfcn = request->channel;
        producer_observer->producer_latch.source_fn = UINT32_MAX;
        producer_observer->producer_latch.source_pos = UINT32_MAX;
        producer_observer->producer_latch.producer_mono =
            request->rtc_mono;
        producer_observer->producer_latch.lane = '-';
        producer_observer->producer_latch.physical = request->plan.mode !=
            DSP54_RF_PRODUCER_MODE_SCAN;
        producer_observer->producer_latch_pending =
            producer_observer->signal_join_armed;
        producer_observer->producer_latch_seen = 0u;
    }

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
        if (ready && request->rtc_mono >= ready &&
            request->rtc_mono - ready < GSM_QS_PER_MCU_CYCLE) {
            cobba_rf_latched_capture_setup_invalidate(owner->state);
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
        cobba_rf_clock_block_at(owner, request->channel, 32u,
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
        uint8_t acquisition_invalid_before = bridge
            ? bridge->pa09_compare.acquisition_invalid : 0u;
        uint8_t acquisition_pending_before = bridge
            ? bridge->pa09_compare.acquisition_origin_pending : 0u;
        uint8_t acquisition_valid_before = bridge
            ? bridge->pa09_compare.acquisition_origin_valid : 0u;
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
        else if (phase_capture_pending)
            acquisition_result =
                DSP54_PA09_ACQUISITION_BLOCK_SKIP_CAPTURE_PENDING;
        if (origin_latch_candidate && bridge &&
            request->plan.mode == DSP54_RF_PRODUCER_MODE_TIMED_AIR)
            pa09_phase_trace_origin_latch_event(
                request, bridge, owner, &acquisition_block,
                acquisition_result, acquisition_invalid_before,
                acquisition_pending_before, acquisition_valid_before,
                (uint8_t)(phase_capture_pending != 0),
                origin_bts_clock_qs, origin_bts_phase_qs,
                origin_bts_emit_qs, origin_source_window_qs,
                origin_current_qs,
                origin_source_window_valid);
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
                dsp54_bridge_pa09_probe_acquisition_invalidate(
                    bridge, DSP54_PA09_ORIGIN_LIFECYCLE_BLOCK_PROVENANCE);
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

    if (join_admitted && producer_observer->signal_join_armed) {
        Dsp54RfSignalJoinProducer join_producer;
        join_producer = producer_observer->producer_latch;
        producer_observer->producer_latch_pending = 0u;
        if (!producer_observer->producer_latch_seen)
            join_producer.physical = 0u;
        join_producer.owner_epoch = producer_observer->owner_epoch;
        join_producer.counter_epoch = bridge
            ? bridge->rf_frame_counter.counter.epoch_generation : 0u;
        join_producer.fifo_generation = fifo_block_id;
        join_producer.read_arfcn = request->channel;
        join_producer.producer_mono = request->rtc_mono;
        join_producer.fifo_dropped = owner->handset->fifo_dropped !=
            fifo_dropped_before;
        dsp54_rf_signal_join_producer(&producer_observer->signal_join,
                                      &join_producer);
        dsp54_rf_signal_join_trace(&producer_observer->signal_join,
                                   fifo_block_id, "producer");
        producer_observer->producer_latch_seen = 0u;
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
    CobbaRfState *rf, uint16_t channel, uint64_t elapsed_qs,
    Dsp54RfProducerTrigger trigger)
{
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    return dsp54_bridge_rf_produce_window_with_gates(
        &owner, channel, elapsed_qs, trigger,
        ctsi_rx_block_gate_vector(rf && rf->radio.on),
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
            g_bc, now, request.host_cycle, owner, channel, &before,
            &admission_result);
    return ownership;
}

/* PA09 compare is a separate receive opportunity on the ordinary physical
 * timed-air producer; eligibility comes from the board topology contract. */
Dsp54RfProducerResult dsp54_bridge_rf_probe_produce(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner, Dsp54MachineStamp now)
{
    Dsp54RfProducerResult result = { .status = DSP54_RF_PROBE_UNAVAILABLE };
    Dsp54RfProducerRequest request = { 0 };
    Dsp54RfRxBlockGateVector gates;
    Dsp54Pa09LiveEdgeFifoState replay_before;
    Dsp54RfProducerResult replay_admission = { 0 };
    uint32_t fifo_before, generation_before, fifo_after;
    Dsp54RfProducerOwnership ownership;

    if (!bridge || bridge != dsp54_bridge_active_ctx() || !owner ||
        !owner->state || !owner->handset || !owner->radio)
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
    fifo_before = owner->handset->fifo_count;
    generation_before = owner->handset->fifo_block_generation;
    if (fifo_before != 0u) {
        result.status = DSP54_RF_PROBE_FIFO_BUSY;
        return result;
    }

    request.plan.trigger = DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE;
    request.plan.mode = DSP54_RF_PRODUCER_MODE_TIMED_AIR;
    request.plan.window_reason = DSP54_RF_WINDOW_PA09_COMPARE;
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
            bridge, now, request.host_cycle, owner, request.channel,
            &replay_before, &replay_admission);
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
    fifo_after = owner->handset->fifo_count;
    result.fifo_generation = owner->handset->fifo_block_generation;
    result.produced_words = fifo_after >= fifo_before
        ? fifo_after - fifo_before : 0u;
    if (ownership != DSP54_RF_PRODUCER_PHYSICAL) {
        result.status = DSP54_RF_PROBE_UNAVAILABLE;
    } else if (result.produced_words == 32u &&
               result.fifo_generation != generation_before) {
        result.status = DSP54_RF_PROBE_PRODUCED;
    } else {
        result.status = DSP54_RF_PROBE_NO_PRODUCTION;
    }
    return result;
}
