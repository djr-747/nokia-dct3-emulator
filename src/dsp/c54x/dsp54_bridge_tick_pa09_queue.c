#include "dsp54_bridge_tick_pa09_private.h"

#include "dsp54_bridge_prelude.h"
#include "dsp54_descriptor_oracle.h"
#include "gsm/radio/radio_acquisition.h"
#include "hw/cobba/cobba.h"
#include "hw/cobba/cobba_rf_fcch.h"

#include <stdint.h>
#include <string.h>

/* A phase queue is metadata for one detector lifetime.  An intermediate
 * request may be exactly halfway between lattice members, so the projection
 * can be ambiguous even though the accepted anchor is still continuous.  In
 * that case retain the original target; only the anchor identity, measured
 * period, or inclusive validity boundary may retire it here. */
int pa09_phase_queued_anchor_continuous(
    const Dsp54Pa09CompareState *state,
    const CobbaRfFcchPhaseAnchor *anchor, uint16_t channel,
    uint64_t window_qs)
{
    if (!state || !state->phase_queued || !anchor ||
        !anchor->validated || !anchor->physical)
        return 0;
    if (state->phase_owner_epoch != anchor->owner_epoch ||
        state->phase_counter_epoch != anchor->counter_epoch ||
        state->phase_stream_epoch != anchor->stream_epoch ||
        state->phase_arfcn != channel ||
        anchor->source_arfcn != channel ||
        state->phase_period_qs != anchor->fcch_period_qs)
        return 0;
    if (window_qs > state->phase_valid_until_qs ||
        (anchor->valid_until_qs && window_qs > anchor->valid_until_qs))
        return 0;
    return 1;
}

/* Before the first physical block, the acquisition-origin latch is the only
 * authoritative request coordinate.  Once an opportunity is queued, its
 * request coordinate and identity are an immutable snapshot owned by the
 * phase state; the origin tracker may retire after the ordinary FIFO drains
 * while the queued one-shot is waiting for its measured lattice member. */
int pa09_phase_request_identity(
    const Dsp54BridgeCtx *bridge, uint64_t *request_qs,
    uint64_t *owner_epoch, uint32_t *counter_epoch,
    uint32_t *stream_epoch, uint16_t *arfcn)
{
    const Dsp54Pa09CompareState *state;

    if (!bridge)
        return 0;
    state = &bridge->pa09_compare;
    if (state->phase_queued) {
        if (request_qs)
            *request_qs = state->phase_request_qs;
        if (owner_epoch)
            *owner_epoch = state->phase_owner_epoch;
        if (counter_epoch)
            *counter_epoch = state->phase_counter_epoch;
        if (stream_epoch)
            *stream_epoch = state->phase_stream_epoch;
        if (arfcn)
            *arfcn = state->phase_arfcn;
        return 1;
    }
    return dsp54_bridge_pa09_probe_acquisition_origin(
        bridge, request_qs, owner_epoch, counter_epoch, stream_epoch, arfcn);
}

/* Move only along the observed lattice. This keeps the detector residual and
 * identity intact while making the selected member current-window aware. */
int pa09_phase_lift_to_window(
    CobbaRfPhaseProjection *projection, uint64_t request_qs,
    uint64_t origin_qs, uint64_t window_qs, uint64_t period_qs,
    uint64_t valid_until_qs, uint64_t *target_qs,
    CobbaRfFcchPhaseQueryFailure *failure)
{
    uint64_t target, distance, periods;
    __int128 delta;

    if (failure)
        *failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_PROJECTION;
    if (!projection || !target_qs)
        return 0;
    *target_qs = 0u;
    if (!projection->valid || projection->status != COBBA_RF_PHASE_VALID)
        return 0;
    if (!period_qs) {
        if (failure)
            *failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_PERIOD;
        return 0;
    }
    target = projection->projected_qs;
    if (target < window_qs) {
        distance = window_qs - target;
        periods = distance / period_qs;
        if (distance % period_qs) {
            if (periods == UINT64_MAX) {
                if (failure)
                    *failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_OVERFLOW;
                return 0;
            }
            ++periods;
        }
        if (periods > (UINT64_MAX - target) / period_qs) {
            if (failure)
                *failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_OVERFLOW;
            return 0;
        }
        target += periods * period_qs;
    }
    *target_qs = target;
    /* A projection exactly at the immutable origin is serviceable when that
     * origin is also the current physical window.  If the source window has
     * advanced, the comparison above lifts it by whole periods first. */
    if (target < origin_qs ||
        (target == origin_qs && window_qs < origin_qs))
        return 0;
    if (target > valid_until_qs) {
        if (failure)
            *failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_VALIDITY_EXPIRY;
        return 0;
    }
    delta = (__int128)target - (__int128)request_qs;
    if (delta < INT64_MIN || delta > INT64_MAX) {
        if (failure)
            *failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_OVERFLOW;
        return 0;
    }
    projection->projected_qs = target;
    projection->delta_qs = (int64_t)delta;
    if (failure)
        *failure = COBBA_RF_FCCH_PHASE_QUERY_FAILURE_NONE;
    return 1;
}

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
int dsp54_bridge_test_pa09_phase_lift_to_window(
    CobbaRfPhaseProjection *projection, uint64_t request_qs,
    uint64_t origin_qs, uint64_t window_qs, uint64_t period_qs,
    uint64_t valid_until_qs, uint64_t *target_qs,
    CobbaRfFcchPhaseQueryFailure *failure)
{
    return pa09_phase_lift_to_window(
        projection, request_qs, origin_qs, window_qs, period_qs,
        valid_until_qs, target_qs, failure);
}
#endif

/* A queued FCCH opportunity is not a reason to park the ordinary PA09
 * compare inflight.  Once the target is far enough away, this bit hands the
 * opportunity to a separate, one-shot physical block.  The block is still
 * emitted by cobba_rf_clock_block(); this adapter only decides when it is
 * safe to invoke that existing producer and when its FIFO provenance is
 * acceptable. */
int pa09_phase_capture_arm(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner, uint64_t window_qs)
{
    Dsp54Pa09CompareState *state;

    if (!bridge || !owner)
        return 0;
    state = &bridge->pa09_compare;
    if (!state->phase_queued || state->phase_capture_pending ||
        state->phase_deferred || state->phase_target_qs <= window_qs ||
        state->phase_target_qs - window_qs <=
            DSP54_PA09_PRODUCER_CADENCE_QS)
        return 0;
    if (!owner->bts || !owner->radio || !owner->handset || !owner->bts_on ||
        !*owner->bts_on || !g_rxstream_on || !owner->radio->on ||
        owner->handset->fifo_count != 0u ||
        owner->radio->capture_active || owner->radio->capture_release_anchor ||
        dsp54_descriptor_oracle_active(bridge))
        return 0;
    state->phase_capture_pending = 1u;
    return 1;
}

int pa09_phase_capture_roll(
    Dsp54Pa09CompareState *state, uint64_t master_qs)
{
    uint64_t due_qs, late_qs, periods;

    if (!state || !state->phase_period_qs ||
        state->phase_target_qs > UINT64_MAX -
            DSP54_PA09_PRODUCER_CADENCE_QS)
        return 0;
    due_qs = state->phase_target_qs + DSP54_PA09_PRODUCER_CADENCE_QS;
    if (master_qs <= due_qs)
        return 1;
    late_qs = master_qs - due_qs;
    periods = late_qs / state->phase_period_qs;
    if (late_qs % state->phase_period_qs)
        ++periods;
    if (!periods || periods >
            (UINT64_MAX - state->phase_target_qs) /
                state->phase_period_qs)
        return 0;
    state->phase_target_qs += periods * state->phase_period_qs;
    return state->phase_target_qs <= state->phase_valid_until_qs;
}



Dsp54Pa09FifoEntry pa09_phase_fifo_entry_save(
    const CobbaHandset *handset, unsigned slot)
{
    return (Dsp54Pa09FifoEntry){
        .word = handset->fifo[slot],
        .arfcn = handset->fifo_src_arfcn[slot],
        .qs = handset->fifo_src_qs[slot],
        .fn = handset->fifo_src_fn[slot],
        .pos = handset->fifo_src_pos[slot],
        .block = handset->fifo_src_block[slot],
        .capture_epoch = handset->fifo_src_capture_epoch[slot],
        .capture_index = handset->fifo_src_capture_index[slot],
        .from_capture = handset->fifo_src_from_capture[slot],
        .fcch_already_observed =
            handset->fifo_fcch_already_observed[slot],
        .burst = handset->fifo_src_burst[slot],
        .lane = handset->fifo_src_lane[slot],
        .diagnostic_provider = handset->fifo_diagnostic_provider[slot],
        .diagnostic_window = handset->fifo_diagnostic_window[slot],
        .diagnostic_offset = handset->fifo_diagnostic_offset[slot],
    };
}

void pa09_phase_fifo_entry_restore(
    CobbaHandset *handset, unsigned slot, const Dsp54Pa09FifoEntry *entry)
{
    handset->fifo[slot] = entry->word;
    handset->fifo_src_arfcn[slot] = entry->arfcn;
    handset->fifo_src_qs[slot] = entry->qs;
    handset->fifo_src_fn[slot] = entry->fn;
    handset->fifo_src_pos[slot] = entry->pos;
    handset->fifo_src_block[slot] = entry->block;
    handset->fifo_src_capture_epoch[slot] = entry->capture_epoch;
    handset->fifo_src_capture_index[slot] = entry->capture_index;
    handset->fifo_src_from_capture[slot] = entry->from_capture;
    handset->fifo_fcch_already_observed[slot] =
        entry->fcch_already_observed;
    handset->fifo_src_burst[slot] = entry->burst;
    handset->fifo_src_lane[slot] = entry->lane;
    handset->fifo_diagnostic_provider[slot] = entry->diagnostic_provider;
    handset->fifo_diagnostic_window[slot] = entry->diagnostic_window;
    handset->fifo_diagnostic_offset[slot] = entry->diagnostic_offset;
}

void pa09_acquisition_window_load(
    Dsp54Pa09FifoEntry *dst, const Dsp54Pa09AcquisitionWord *src)
{
    memset(dst, 0, sizeof *dst);
    dst->word = src->word;
    dst->arfcn = src->source_arfcn;
    dst->qs = src->source_qs;
    dst->fn = src->source_fn;
    dst->pos = src->source_pos;
    dst->block = src->source_block;
    dst->capture_epoch = src->capture_epoch;
    dst->capture_index = src->capture_index;
    dst->from_capture = src->from_capture;
    dst->burst = src->burst;
    dst->lane = src->lane;
}

int dsp54_bridge_pa09_probe_acquisition_replay_close_complete(
    Dsp54BridgeCtx *bridge, CobbaRfOwner *owner)
{
    Dsp54Pa09CompareState *state;
    CobbaRadioAcquisition *acquisition;
    CobbaRadioFcchSignal *signal;
    unsigned head, count, tail;
    uint16_t arfcn;
    uint32_t stream_epoch;
    uint32_t source_block = 0u;
    if (!bridge || !owner || !owner->radio || !owner->handset)
        return 0;
    state = &bridge->pa09_compare;
    if (!state->acquisition_replay_active)
        return 0;
    acquisition = &owner->radio->acquisition;
    signal = &acquisition->fcch_signal;
    arfcn = cobba_rf_receiver_channel(owner);
    stream_epoch = cobba_rf_fcch_stream_epoch(acquisition);
    head = owner->handset->fifo_head;
    count = owner->handset->fifo_count;

    if (state->acquisition_window_count !=
            DSP54_PA09_ACQUISITION_WINDOW_WORDS ||
        state->acquisition_replay_offset !=
            DSP54_PA09_ACQUISITION_WINDOW_WORDS -
                DSP54_PA09_PRODUCER_CADENCE_QS)
        return 0;
    if (signal->owner_epoch != state->acquisition_owner_epoch ||
        signal->counter_epoch != state->acquisition_counter_epoch ||
        stream_epoch != state->acquisition_stream_epoch ||
        acquisition->fcch_reset_generation !=
            state->acquisition_detector_generation ||
        arfcn != state->acquisition_arfcn)
        return 0;
    if (count > RF_FIFO_WORDS - DSP54_PA09_PRODUCER_CADENCE_QS)
        return 0;
    if (state->acquisition_origin_qs > UINT64_MAX -
            (DSP54_PA09_ACQUISITION_WINDOW_WORDS - 1u))
        return 0;
    for (unsigned i = 0u; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
        const Dsp54Pa09AcquisitionWord *word =
            &state->acquisition_window[
                state->acquisition_replay_offset + i];
        if (!i)
            source_block = word->source_block;
        if (word->source_qs != state->acquisition_origin_qs +
                state->acquisition_replay_offset + i ||
            word->source_arfcn != state->acquisition_arfcn ||
            word->from_capture || !word->source_block ||
            word->source_block != source_block ||
            (word->lane != 'I' && word->lane != 'Q'))
            return 0;
    }

    tail = (head + count) % RF_FIFO_WORDS;
    for (unsigned i = 0u; i < DSP54_PA09_PRODUCER_CADENCE_QS; ++i) {
        Dsp54Pa09FifoEntry replayed;
        pa09_acquisition_window_load(
            &replayed, &state->acquisition_window[
                state->acquisition_replay_offset + i]);
        replayed.fcch_already_observed = 1u;
        pa09_phase_fifo_entry_restore(
            owner->handset, (tail + i) % RF_FIFO_WORDS, &replayed);
    }
    owner->handset->fifo_count = (uint16_t)(count +
        DSP54_PA09_PRODUCER_CADENCE_QS);
    state->acquisition_replay_offset =
        DSP54_PA09_ACQUISITION_WINDOW_WORDS;
    state->acquisition_replay_active = 0u;
    return 1;
}
