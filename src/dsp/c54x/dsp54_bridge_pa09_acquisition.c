#include "dsp54_bridge_rf_edge.h"

#include "dsp54_bridge_prelude.h"
#include "hw/cobba/cobba_rf_fcch.h"
#include <stdint.h>

static void pa09_probe_acquisition_clear(Dsp54Pa09CompareState *state)
{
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
}

typedef struct Pa09AcquisitionIdentity {
    uint64_t owner_epoch;
    uint64_t detector_generation;
    uint32_t counter_epoch;
    uint32_t stream_epoch;
    uint16_t arfcn;
} Pa09AcquisitionIdentity;

static bool pa09_source_bound(const CobbaRfOwner *owner)
{
    /* A detached DspRadioPort yields a non-null, empty owner view. */
    return owner && owner->state && owner->radio;
}

static Pa09AcquisitionIdentity pa09_acquisition_identity(const CobbaRfOwner *owner)
{
    Pa09AcquisitionIdentity id = { .arfcn = UINT16_MAX };

    if (!pa09_source_bound(owner))
        return id;
    const CobbaRadioFcchSignal *signal = &owner->radio->acquisition.fcch_signal;
    id.owner_epoch = signal->owner_epoch;
    id.counter_epoch = signal->counter_epoch;
    id.stream_epoch = cobba_rf_fcch_stream_epoch(&owner->radio->acquisition);
    id.arfcn = cobba_rf_receiver_channel((CobbaRfOwner *)owner);
    id.detector_generation = owner->radio->acquisition.fcch_reset_generation;
    return id;
}

void dsp54_bridge_pa09_probe_acquisition_open(
    Dsp54BridgeCtx *ctx, const CobbaRfOwner *owner)
{
    Dsp54Pa09CompareState *state;

    if (!ctx || !dsp54_bridge_pa09_scheduler_owned(ctx))
        return;
    state = &ctx->pa09_compare;
    dsp54_bridge_pa09_probe_phase_invalidate(ctx);
    pa09_probe_acquisition_clear(state);
    if (state->acquisition_generation == UINT64_MAX)
        state->acquisition_generation = 1u;
    else
        ++state->acquisition_generation;
    const Pa09AcquisitionIdentity id = pa09_acquisition_identity(owner);
    state->acquisition_owner_epoch = id.owner_epoch;
    state->acquisition_counter_epoch = id.counter_epoch;
    state->acquisition_stream_epoch = id.stream_epoch;
    state->acquisition_arfcn = id.arfcn;
    state->acquisition_detector_generation = id.detector_generation;
    state->acquisition_origin_pending = pa09_source_bound(owner);
    state->acquisition_invalid = state->acquisition_origin_pending
        ? DSP54_PA09_ACQUISITION_ACTIVE : DSP54_PA09_ACQUISITION_INVALID;
}

int dsp54_bridge_pa09_probe_acquisition_identity_sync(
    Dsp54BridgeCtx *ctx, const CobbaRfOwner *owner)
{
    Dsp54Pa09CompareState *state;

    if (!ctx || !pa09_source_bound(owner))
        return 0;
    state = &ctx->pa09_compare;
    if (state->acquisition_invalid != DSP54_PA09_ACQUISITION_ACTIVE ||
        (!state->acquisition_origin_pending &&
         !state->acquisition_origin_valid))
        return 0;
    const Pa09AcquisitionIdentity id = pa09_acquisition_identity(owner);
    if (id.owner_epoch == state->acquisition_owner_epoch &&
        id.counter_epoch == state->acquisition_counter_epoch &&
        id.stream_epoch == state->acquisition_stream_epoch &&
        id.detector_generation == state->acquisition_detector_generation &&
        id.arfcn == state->acquisition_arfcn)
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
    if (ctx->pa09_compare.acquisition_replay_active) {
        CobbaRfOwner owner = cobba_rf_owner_from_radio(&ctx->tick_svc.radio);
        replay_completed = dsp54_bridge_pa09_probe_acquisition_replay_close_complete(
            ctx, &owner);
    }
    dsp54_bridge_pa09_probe_phase_invalidate(ctx);
    pa09_probe_acquisition_clear(&ctx->pa09_compare);
    return replay_completed;
}

void dsp54_bridge_pa09_probe_guest_arm(
    Dsp54BridgeCtx *ctx, const CobbaRfOwner *owner, int p03_open)
{
    Dsp54Pa09CompareState *state;

    if (!ctx || !pa09_source_bound(owner) || !p03_open ||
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

/* A drained FIFO closes the origin latch but can leave replay outstanding.
 * A failed acquisition also discards the queued window. */
static void pa09_close_origin(Dsp54BridgeCtx *ctx)
{
    Dsp54Pa09CompareState *state = &ctx->pa09_compare;
    dsp54_bridge_pa09_probe_phase_invalidate(ctx);
    state->acquisition_origin_pending = 0u;
    state->acquisition_origin_valid = 0u;
    state->acquisition_complete = 0u;
    state->acquisition_invalid = DSP54_PA09_ACQUISITION_INVALID;
}

void dsp54_bridge_pa09_probe_acquisition_invalidate(Dsp54BridgeCtx *ctx)
{
    if (!ctx)
        return;
    pa09_close_origin(ctx);
    ctx->pa09_compare.acquisition_window_count = 0u;
    ctx->pa09_compare.acquisition_replay_offset = 0u;
    ctx->pa09_compare.acquisition_replay_active = 0u;
}

Dsp54Pa09AcquisitionBlockResult dsp54_bridge_pa09_probe_acquisition_block(
    Dsp54BridgeCtx *ctx, const CobbaRfOwner *owner,
    const Dsp54Pa09AcquisitionBlock *block)
{
    Dsp54Pa09CompareState *state;
    uint64_t source_end;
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
        dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_PHYSICAL;
    }
    if (block->capture) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_CAPTURE;
    }
    if (block->diagnostic) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_DIAGNOSTIC;
    }
    if (block->fifo_dropped_after != block->fifo_dropped_before ||
        block->fifo_underruns_after != block->fifo_underruns_before) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_FIFO_ACCOUNTING;
    }
    if (block->source_qs == UINT64_MAX) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_SOURCE_OVERFLOW;
    }
    const Pa09AcquisitionIdentity id = pa09_acquisition_identity(owner);
    if (id.owner_epoch != state->acquisition_owner_epoch) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_OWNER_EPOCH;
    }
    if (id.counter_epoch != state->acquisition_counter_epoch) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_COUNTER_EPOCH;
    }
    if (id.stream_epoch != state->acquisition_stream_epoch) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_STREAM_EPOCH;
    }
    if (id.detector_generation != state->acquisition_detector_generation) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_RESET_GENERATION;
    }
    if (id.arfcn != state->acquisition_arfcn ||
        block->source_arfcn != id.arfcn || id.arfcn > 1023u) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_ARFCN;
    }
    if (block->source_qs > UINT64_MAX -
            (uint64_t)(DSP54_PA09_PRODUCER_CADENCE_QS - 1u)) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_SOURCE_OVERFLOW;
    }
    source_end = block->source_qs +
                 (uint64_t)(DSP54_PA09_PRODUCER_CADENCE_QS - 1u);
    rpf = owner && owner->radio && owner->radio->acquisition.rpf > 0
        ? (uint64_t)(unsigned)owner->radio->acquisition.rpf : 0u;
    if (!rpf) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
        return DSP54_PA09_ACQUISITION_BLOCK_REJECT_NO_PERIOD;
    }
    if (state->acquisition_last_block_generation == UINT32_MAX &&
        block->fifo_generation == 0u) {
        dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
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
        if (block->trigger == DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE ||
            block->trigger == DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE)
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
            dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
            return DSP54_PA09_ACQUISITION_BLOCK_REJECT_SOURCE_CONTINUITY;
        }
        if (block->fifo_generation !=
                state->acquisition_last_block_generation + 1u) {
            dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
            return DSP54_PA09_ACQUISITION_BLOCK_REJECT_GENERATION_CONTINUITY;
        }
        if ((block->trigger != DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE &&
             block->trigger != DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE) ||
            block->fifo_count_before > UINT32_MAX -
                DSP54_PA09_PRODUCER_CADENCE_QS ||
            block->fifo_count_after != block->fifo_count_before +
                DSP54_PA09_PRODUCER_CADENCE_QS) {
            dsp54_bridge_pa09_probe_acquisition_invalidate(ctx);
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

    if (!ctx || !owner || !owner->handset || owner->handset->fifo_count)
        return;
    state = &ctx->pa09_compare;
    /* A generation wrap also closes unfinished acquisitions. In either
     * case only a later guest P09 arm can latch a new origin. */
    if ((state->acquisition_origin_valid &&
         state->acquisition_last_block_generation == UINT32_MAX &&
         owner->handset->fifo_block_generation == 0u) ||
        (state->acquisition_complete && !state->phase_capture_pending &&
         state->live_edge_state == DSP54_PA09_LIVE_EDGE_NONE))
        pa09_close_origin(ctx);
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
