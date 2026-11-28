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
static void pa09_probe_acquisition_clear(Dsp54Pa09CompareState *state,
                                         const char *reset_event)
{
    int replay_was_active;
    if (!state)
        return;
    replay_was_active = state->acquisition_replay_active;
    if (state->acquisition_window_count || state->acquisition_replay_active)
        dsp54_bridge_pa09_acquisition_trace(
            state, reset_event, state->acquisition_window_count,
            state->acquisition_origin_qs,
            state->acquisition_window_count &&
                    state->acquisition_origin_qs <= UINT64_MAX -
                        (state->acquisition_window_count - 1u)
                ? state->acquisition_origin_qs +
                    state->acquisition_window_count - 1u
                : state->acquisition_last_source_qs,
            0, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u);
    state->acquisition_origin_qs = 0u;
    state->acquisition_residual_qs = 0u;
    state->acquisition_detector_generation = 0u;
    state->acquisition_owner_epoch = 0u;
    state->acquisition_counter_epoch = 0u;
    state->acquisition_stream_epoch = 0u;
    state->acquisition_arfcn = 0u;
    state->acquisition_last_block_generation = 0u;
    state->acquisition_last_source_qs = 0u;
    state->acquisition_words = 0u;
    state->acquisition_origin_pending = 0u;
    state->acquisition_origin_valid = 0u;
    state->acquisition_complete = 0u;
    state->acquisition_invalid = 0u;
    state->acquisition_window_count = 0u;
    state->acquisition_replay_offset = 0u;
    state->acquisition_replay_active = 0u;
    if (replay_was_active)
        dsp54_bridge_pa09_acquisition_trace(
            state, "replay-inactive-open", 0u,
            state->acquisition_origin_qs, state->acquisition_last_source_qs,
            0, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u);
}

static void pa09_probe_acquisition_identity(
    const CobbaRfOwner *owner, uint64_t *owner_epoch,
    uint32_t *counter_epoch, uint32_t *stream_epoch, uint16_t *arfcn,
    uint64_t *detector_generation)
{
    const CobbaRadioFcchSignal *signal = NULL;

    if (owner && owner->radio)
        signal = &owner->radio->acquisition.fcch_signal;
    if (owner_epoch)
        *owner_epoch = signal ? signal->owner_epoch : 0u;
    if (counter_epoch)
        *counter_epoch = signal ? signal->counter_epoch : 0u;
    if (stream_epoch)
        *stream_epoch = owner && owner->radio
            ? cobba_rf_fcch_stream_epoch(&owner->radio->acquisition) : 0u;
    if (arfcn)
        *arfcn = owner ? cobba_rf_receiver_channel((CobbaRfOwner *)owner)
                       : 0xFFFFu;
    if (detector_generation)
        *detector_generation = owner && owner->radio
            ? owner->radio->acquisition.fcch_reset_generation : 0u;
}

void dsp54_bridge_pa09_probe_acquisition_open(
    Dsp54BridgeCtx *ctx, const CobbaRfOwner *owner)
{
    Dsp54Pa09CompareState *state;

    if (!ctx || !dsp54_bridge_pa09_scheduler_owned(ctx))
        return;
    state = &ctx->pa09_compare;
    dsp54_bridge_pa09_origin_lifecycle_trace(
        state, DSP54_PA09_ORIGIN_LIFECYCLE_REOPEN);
    dsp54_bridge_pa09_probe_phase_invalidate(ctx);
    pa09_probe_acquisition_clear(state, "collector-reset-open");
    if (state->acquisition_generation == UINT64_MAX)
        state->acquisition_generation = 1u;
    else if (!state->acquisition_generation)
        state->acquisition_generation = 1u;
    else
        ++state->acquisition_generation;
    pa09_probe_acquisition_identity(owner,
                                   &state->acquisition_owner_epoch,
                                   &state->acquisition_counter_epoch,
                                   &state->acquisition_stream_epoch,
                                   &state->acquisition_arfcn,
                                   &state->acquisition_detector_generation);
    state->acquisition_origin_pending = owner ? 1u : 0u;
    state->acquisition_invalid = owner ? 0u : 1u;
}

int dsp54_bridge_pa09_probe_acquisition_identity_sync(
    Dsp54BridgeCtx *ctx, const CobbaRfOwner *owner)
{
    Dsp54Pa09CompareState *state;
    uint64_t owner_epoch;
    uint64_t detector_generation;
    uint32_t counter_epoch, stream_epoch;
    uint16_t arfcn;

    if (!ctx || !owner)
        return 0;
    state = &ctx->pa09_compare;
    if (state->acquisition_invalid != DSP54_PA09_ACQUISITION_ACTIVE ||
        (!state->acquisition_origin_pending &&
         !state->acquisition_origin_valid))
        return 0;
    pa09_probe_acquisition_identity(owner, &owner_epoch, &counter_epoch,
                                    &stream_epoch, &arfcn,
                                    &detector_generation);
    if (owner_epoch == state->acquisition_owner_epoch &&
        counter_epoch == state->acquisition_counter_epoch &&
        stream_epoch == state->acquisition_stream_epoch &&
        detector_generation == state->acquisition_detector_generation &&
        arfcn == state->acquisition_arfcn)
        return 0;

    /* P03 is still open, but this source now belongs to another detector
     * lifetime. Reopen only the bridge origin latch; COBBA holdover and all
     * physical producer/history state remain owned by their normal paths. */
    dsp54_bridge_pa09_probe_acquisition_open(ctx, owner);
    return 1;
}

int dsp54_bridge_pa09_probe_acquisition_close(Dsp54BridgeCtx *ctx)
{
    int replay_completed = 0;
    if (!ctx)
        return 0;
    dsp54_bridge_pa09_origin_lifecycle_trace(
        &ctx->pa09_compare, DSP54_PA09_ORIGIN_LIFECYCLE_CLOSE);
    if (ctx->pa09_compare.acquisition_replay_active) {
        CobbaRfOwner owner = cobba_rf_owner_from_state(
            ctx->tick_svc.radio.rf);
        replay_completed = dsp54_bridge_pa09_probe_acquisition_replay_close_complete(
            ctx, &owner);
    }
    if (ctx->pa09_compare.live_edge_state != DSP54_PA09_LIVE_EDGE_NONE)
        ctx->pa09_compare.live_edge_trace_reason =
            DSP54_PA09_LIVE_EDGE_TRACE_CLOSE;
    dsp54_bridge_pa09_probe_phase_invalidate(ctx);
    pa09_probe_acquisition_clear(&ctx->pa09_compare,
                                 "collector-reset-close");
    return replay_completed;
}

void dsp54_bridge_pa09_probe_guest_arm(
    Dsp54BridgeCtx *ctx, const CobbaRfOwner *owner, int p03_open)
{
    Dsp54Pa09CompareState *state;

    if (!ctx || !owner || !p03_open ||
        !dsp54_bridge_pa09_scheduler_owned(ctx))
        return;
    state = &ctx->pa09_compare;
    if (!state->acquisition_origin_valid &&
        !state->acquisition_origin_pending) {
        dsp54_bridge_pa09_probe_acquisition_open(ctx, owner);
        if (state->acquisition_origin_pending)
            state->acquisition_invalid = DSP54_PA09_ACQUISITION_P09_REARMED;
    }
}

void dsp54_bridge_pa09_probe_acquisition_invalidate(
    Dsp54BridgeCtx *ctx, Dsp54Pa09OriginLifecycleReason reason)
{
    Dsp54Pa09CompareState *state;

    if (!ctx)
        return;
    state = &ctx->pa09_compare;
    if (state->acquisition_window_count || state->acquisition_replay_active)
        dsp54_bridge_pa09_acquisition_trace(
            state, "collector-reset-invalidate",
            state->acquisition_window_count, state->acquisition_origin_qs,
            state->acquisition_window_count &&
                    state->acquisition_origin_qs <= UINT64_MAX -
                        (state->acquisition_window_count - 1u)
                ? state->acquisition_origin_qs +
                    state->acquisition_window_count - 1u
                : state->acquisition_last_source_qs,
            0, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u);
    dsp54_bridge_pa09_origin_lifecycle_trace(
        state, reason);
    {
        int replay_was_active = state->acquisition_replay_active;
        dsp54_bridge_pa09_probe_phase_invalidate(ctx);
        state->acquisition_origin_pending = 0u;
        state->acquisition_origin_valid = 0u;
        state->acquisition_complete = 0u;
        state->acquisition_invalid = DSP54_PA09_ACQUISITION_INVALID;
        state->acquisition_window_count = 0u;
        state->acquisition_replay_offset = 0u;
        state->acquisition_replay_active = 0u;
        if (replay_was_active)
            dsp54_bridge_pa09_acquisition_trace(
                state, "replay-inactive-invalidate", 0u,
                state->acquisition_origin_qs,
                state->acquisition_last_source_qs,
                0, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u);
    }
}

Dsp54Pa09AcquisitionBlockResult dsp54_bridge_pa09_probe_acquisition_block(
    Dsp54BridgeCtx *ctx, const CobbaRfOwner *owner,
    const Dsp54Pa09AcquisitionBlock *block)
{
    Dsp54Pa09CompareState *state;
    uint64_t owner_epoch, source_end;
    uint64_t detector_generation;
    uint32_t counter_epoch, stream_epoch;
    uint16_t arfcn;
    uint64_t rpf;

    if (!ctx || !block)
        return DSP54_PA09_ACQUISITION_BLOCK_INACTIVE;
    state = &ctx->pa09_compare;
    if (state->acquisition_invalid ==
            DSP54_PA09_ACQUISITION_P09_REARMED) {
        if (block->trigger != DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE)
            return DSP54_PA09_ACQUISITION_BLOCK_SKIP_TRIGGER;
        state->acquisition_invalid = DSP54_PA09_ACQUISITION_ACTIVE;
    } else if (state->acquisition_invalid !=
                    DSP54_PA09_ACQUISITION_ACTIVE ||
        (!state->acquisition_origin_pending &&
         !state->acquisition_origin_valid))
        return DSP54_PA09_ACQUISITION_BLOCK_INACTIVE;
    if (!block->physical) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            ctx, DSP54_PA09_ORIGIN_LIFECYCLE_BLOCK_PROVENANCE);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_PHYSICAL;
    }
    if (block->capture) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            ctx, DSP54_PA09_ORIGIN_LIFECYCLE_BLOCK_CAPTURE);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_CAPTURE;
    }
    if (block->diagnostic) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            ctx, DSP54_PA09_ORIGIN_LIFECYCLE_BLOCK_DIAGNOSTIC);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_DIAGNOSTIC;
    }
    if (block->fifo_dropped_after != block->fifo_dropped_before ||
        block->fifo_underruns_after != block->fifo_underruns_before) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            ctx, DSP54_PA09_ORIGIN_LIFECYCLE_FIFO_ACCOUNTING);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_FIFO_ACCOUNTING;
    }
    if (block->source_qs == UINT64_MAX) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            ctx, DSP54_PA09_ORIGIN_LIFECYCLE_SOURCE_OVERFLOW);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_SOURCE_OVERFLOW;
    }
    pa09_probe_acquisition_identity(owner, &owner_epoch, &counter_epoch,
                                   &stream_epoch, &arfcn,
                                   &detector_generation);
    if (owner_epoch != state->acquisition_owner_epoch) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            ctx, DSP54_PA09_ORIGIN_LIFECYCLE_OWNER_IDENTITY);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_OWNER_EPOCH;
    }
    if (counter_epoch != state->acquisition_counter_epoch) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            ctx, DSP54_PA09_ORIGIN_LIFECYCLE_COUNTER_IDENTITY);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_COUNTER_EPOCH;
    }
    if (stream_epoch != state->acquisition_stream_epoch) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            ctx, DSP54_PA09_ORIGIN_LIFECYCLE_STREAM_IDENTITY);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_STREAM_EPOCH;
    }
    if (detector_generation != state->acquisition_detector_generation) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            ctx, DSP54_PA09_ORIGIN_LIFECYCLE_RESET_IDENTITY);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_RESET_GENERATION;
    }
    if (arfcn != state->acquisition_arfcn ||
        block->source_arfcn != arfcn || arfcn > 1023u) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            ctx, DSP54_PA09_ORIGIN_LIFECYCLE_ARFCN_IDENTITY);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_ARFCN;
    }
    if (block->source_qs > UINT64_MAX -
            (uint64_t)(DSP54_PA09_PRODUCER_CADENCE_QS - 1u)) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            ctx, DSP54_PA09_ORIGIN_LIFECYCLE_SOURCE_OVERFLOW);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_SOURCE_OVERFLOW;
    }
    source_end = block->source_qs +
                 (uint64_t)(DSP54_PA09_PRODUCER_CADENCE_QS - 1u);
    rpf = owner && owner->radio && owner->radio->acquisition.rpf > 0
        ? (uint64_t)(unsigned)owner->radio->acquisition.rpf : 0u;
    if (!rpf) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            ctx, DSP54_PA09_ORIGIN_LIFECYCLE_NO_PERIOD);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_NO_PERIOD;
    }
    if (state->acquisition_last_block_generation == UINT32_MAX &&
        block->fifo_generation == 0u) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(
            ctx, DSP54_PA09_ORIGIN_LIFECYCLE_GENERATION_CONTINUITY);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_GENERATION_CONTINUITY;
    }
    if (!state->acquisition_origin_valid) {
        state->acquisition_origin_qs = block->source_qs;
        state->acquisition_residual_qs = block->source_qs % rpf;
        state->acquisition_last_source_qs = source_end;
        state->acquisition_last_block_generation = block->fifo_generation;
        state->acquisition_words = DSP54_PA09_PRODUCER_CADENCE_QS;
        state->acquisition_origin_pending = 0u;
        state->acquisition_origin_valid = 1u;
        if (block->trigger == DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE)
            dsp54_bridge_pa09_probe_live_edge_wait(
                ctx, state->acquisition_origin_qs,
                state->acquisition_residual_qs,
                state->acquisition_owner_epoch,
                state->acquisition_counter_epoch,
                state->acquisition_stream_epoch,
                state->acquisition_detector_generation,
                state->acquisition_arfcn);
        else if (block->trigger == DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE)
            dsp54_bridge_pa09_probe_live_edge_wait(
                ctx, state->acquisition_origin_qs,
                state->acquisition_residual_qs,
                state->acquisition_owner_epoch,
                state->acquisition_counter_epoch,
                state->acquisition_stream_epoch,
                state->acquisition_detector_generation,
                state->acquisition_arfcn);
        return DSP54_PA09_ACQUISITION_BLOCK_ORIGIN_LATCHED;
    }
    {
        if (state->acquisition_last_source_qs == UINT64_MAX ||
            state->acquisition_last_source_qs == UINT64_MAX - 1u ||
            block->source_qs != state->acquisition_last_source_qs + 1u) {
            dsp54_bridge_pa09_probe_acquisition_invalidate(
                ctx, DSP54_PA09_ORIGIN_LIFECYCLE_SOURCE_CONTINUITY);
            return DSP54_PA09_ACQUISITION_BLOCK_REJECT_SOURCE_CONTINUITY;
        }
        if (block->fifo_generation !=
                state->acquisition_last_block_generation + 1u) {
            dsp54_bridge_pa09_probe_acquisition_invalidate(
                ctx, DSP54_PA09_ORIGIN_LIFECYCLE_GENERATION_CONTINUITY);
            return DSP54_PA09_ACQUISITION_BLOCK_REJECT_GENERATION_CONTINUITY;
        }
        if ((block->trigger != DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE &&
             block->trigger != DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE) ||
            block->fifo_count_before > UINT32_MAX -
                DSP54_PA09_PRODUCER_CADENCE_QS ||
            block->fifo_count_after != block->fifo_count_before +
                DSP54_PA09_PRODUCER_CADENCE_QS) {
            dsp54_bridge_pa09_probe_acquisition_invalidate(
                ctx, DSP54_PA09_ORIGIN_LIFECYCLE_FIFO_ACCOUNTING);
            return DSP54_PA09_ACQUISITION_BLOCK_REJECT_FIFO_ACCOUNTING;
        }
        state->acquisition_last_source_qs = source_end;
        state->acquisition_last_block_generation = block->fifo_generation;
        if (state->acquisition_words < 31u *
                DSP54_PA09_PRODUCER_CADENCE_QS) {
            state->acquisition_words = (uint16_t)(state->acquisition_words +
                DSP54_PA09_PRODUCER_CADENCE_QS);
            if (state->acquisition_words >= 31u *
                    DSP54_PA09_PRODUCER_CADENCE_QS) {
                state->acquisition_complete = 1u;
            }
        }
    }
    return DSP54_PA09_ACQUISITION_BLOCK_CONTINUED;
}

void dsp54_bridge_pa09_probe_acquisition_drain(
    Dsp54BridgeCtx *ctx, const CobbaRfOwner *owner)
{
    Dsp54Pa09CompareState *state;

    if (!ctx || !owner)
        return;
    state = &ctx->pa09_compare;
    if (state->acquisition_origin_valid && owner->handset &&
        owner->handset->fifo_count == 0u &&
        state->acquisition_last_block_generation == UINT32_MAX &&
        owner->handset->fifo_block_generation == 0u) {
        /* Wrapped generation becomes a fresh acquisition only on a later
         * guest P09 arm; the drain edge itself never relatches the origin. */
        dsp54_bridge_pa09_origin_lifecycle_trace(
            state, DSP54_PA09_ORIGIN_LIFECYCLE_DRAIN_WRAP);
        dsp54_bridge_pa09_probe_phase_invalidate(ctx);
        state->acquisition_origin_pending = 0u;
        state->acquisition_origin_valid = 0u;
        state->acquisition_complete = 0u;
        state->acquisition_invalid = 1u;
        return;
    }
    if (state->acquisition_complete && owner->handset &&
        owner->handset->fifo_count == 0u &&
        !state->phase_capture_pending &&
        state->live_edge_state == DSP54_PA09_LIVE_EDGE_NONE) {
        dsp54_bridge_pa09_origin_lifecycle_trace(
            state, DSP54_PA09_ORIGIN_LIFECYCLE_DRAIN_COMPLETE);
        dsp54_bridge_pa09_probe_phase_invalidate(ctx);
        state->acquisition_origin_pending = 0u;
        state->acquisition_origin_valid = 0u;
        state->acquisition_complete = 0u;
        /* acquisition_invalid now means closed to background producer
         * latching until the guest's next P09 arm (P03 remains open). */
        state->acquisition_invalid = 1u;
    }
}

int dsp54_bridge_pa09_probe_acquisition_origin(
    const Dsp54BridgeCtx *ctx, uint64_t *origin_qs,
    uint64_t *owner_epoch, uint32_t *counter_epoch,
    uint32_t *stream_epoch, uint16_t *arfcn)
{
    const Dsp54Pa09CompareState *state;

    if (origin_qs)
        *origin_qs = 0u;
    if (owner_epoch)
        *owner_epoch = 0u;
    if (counter_epoch)
        *counter_epoch = 0u;
    if (stream_epoch)
        *stream_epoch = 0u;
    if (arfcn)
        *arfcn = 0u;
    if (!ctx)
        return 0;
    state = &ctx->pa09_compare;
    if (!state->acquisition_origin_valid ||
        state->acquisition_invalid != DSP54_PA09_ACQUISITION_ACTIVE)
        return 0;
    if (origin_qs)
        *origin_qs = state->acquisition_origin_qs;
    if (owner_epoch)
        *owner_epoch = state->acquisition_owner_epoch;
    if (counter_epoch)
        *counter_epoch = state->acquisition_counter_epoch;
    if (stream_epoch)
        *stream_epoch = state->acquisition_stream_epoch;
    if (arfcn)
        *arfcn = state->acquisition_arfcn;
    return 1;
}
