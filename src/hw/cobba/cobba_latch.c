/* COBBA p04 latch (refactor Phase 9B-6).
 * Frame-capture latch plus its private slot/phase/store helpers — extracted
 * from cobba_capture.c so the capture TU ratchets back under its size
 * limit. Shared image/generate/reentry/lazy owners stay linked
 * transitionally via the decls below. */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "mad2/cobba.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/l1/gsm_dl.h"
#include "cobba_capture_internal.h"

/* Cross-file helpers arrive via gsm/radio/radio_ports.h above. */
static void rf_capture_pipeline_store_current(CobbaRadio *radio, CobbaHandset *handset);
extern int g_rf_captrace_on;

/* Pure coordinate calculation shared by duplicate detection and publication.
 * A profile may constrain receive-image start without changing the air clock. */
static int rf_capture_first_air_qs(uint64_t frame_air_qs, unsigned lead_qs,
                                    unsigned alignment_qs, uint64_t *first_air_qs)
{
    uint64_t first;

    if (frame_air_qs < lead_qs)
        return 0;
    first = frame_air_qs - lead_qs;
    if (alignment_qs > 1u) {
        uint64_t remainder = first % alignment_qs;
        if (remainder) {
            uint64_t advance = (uint64_t)alignment_qs - remainder;
            if (first > UINT64_MAX - advance)
                return 0;
            first += advance;
        }
    }
    *first_air_qs = first;
    return 1;
}

static int rf_bts_assigned_capture_slot(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset,
                                        int bts_on, int bts_locked, uint64_t air_now,
                                        uint64_t *slot_start_qs,
                                        int *carried_from_previous_frame)
{
    const GsmBtsRxAssignment *assignment = &radio->rx_assignment;
    uint64_t rpf = (uint64_t)(unsigned)radio->acquisition.rpf;
    uint64_t frame;
    uint64_t frame_pos;
    uint64_t slot_offset;
    uint64_t slot_end;
    int traffic = assignment->channel_type == 1u &&
                  assignment->subslot == 0u;
    int sdcch8 = assignment->channel_type >= 8u &&
                 assignment->channel_type <= 15u &&
                 assignment->subslot == assignment->channel_type - 8u;

    /* P04 owns this capture edge.  For a dedicated slot, eligibility comes
     * from the current BTS assignment and the handset's tuned carrier; the
     * separate software xCCH arm is not an RF assignment signal. */
    if (!slot_start_qs || !carried_from_previous_frame || !handset || !rpf ||
        !bts_on || !bts_locked || !bts->frozen ||
        rf_native_channel_idle_configured(radio) ||
        !assignment->valid || !assignment->locked ||
        !assignment->config_frozen || assignment->generation == 0u ||
        assignment->generation != bts->assignment_generation ||
        assignment->config_epoch == 0u ||
        assignment->config_epoch != bts->epoch ||
        (!traffic && !sdcch8) ||
        handset->synth_arfcn != assignment->arfcn ||
        assignment->tn >= 8u || assignment->tsc >= 8u ||
        assignment->arfcn == 0u || assignment->arfcn > 1023u ||
        assignment->arfcn != bts->cfg.arfcn ||
        assignment->bsic >= 64u ||
        assignment->bsic != bts->cfg.bsic)
        return 0;

    *carried_from_previous_frame = 0;

    frame = air_now / rpf;
    frame_pos = air_now % rpf;
    slot_offset = (uint64_t)assignment->tn * RF_SLOT_QS;
    slot_end = slot_offset + RF_SLOT_QS;
    /* p04 latches the last completed assigned slot.  If the current frame's
     * assigned slot has not finished yet, use the preceding frame; frame zero
     * has no preceding finite capture and falls back to the TS0 rule.  A
     * strobe timestamped exactly at the slot-completion boundary also
     * carries: the slot completing at this instant cannot satisfy the
     * strobe's setup time, so the latch retains the last stable (previous)
     * bank.  This ties-to-stable-bank rule keeps frame publication
     * exactly-once under +/-1 qs firmware-timer jitter; resolving the tie
     * the other way skips the boundary frame's publication whenever the
     * strobe lands on the completion instant (5110 call-2 FACCH DL burst 3). */
    if (frame_pos <= slot_end) {
        if (frame == 0u)
            return 0;
        --frame;
        *carried_from_previous_frame = 1;
    }
    if (frame > (UINT64_MAX - slot_offset) / rpf)
        return 0;
    *slot_start_qs = frame * rpf + slot_offset;
    return *slot_start_qs >= 8u;
}
static bool rf_capture_carrier_available(const CobbaRfState *rf)
{
    const uint16_t tuned = rf->handset.synth_arfcn;
    return tuned == rf->bts.cfg.arfcn ||
        (!rf->radio.rx_assignment.valid && rf->bts.scan_cell.arfcn != 0u &&
         tuned == rf->bts.scan_cell.arfcn);
}

/* Use a completed image when it is available before the compare.
 * An early TS0 arm and a tight dedicated window stream after the setup words. */
uint64_t cobba_rf_capture_ready_cycle(
    CobbaRfOwner *owner, GsmRadioCaptureGeometry geometry, uint64_t compare,
    uint64_t *begin, uint64_t *progressive_slot)
{
    CobbaRfState *rf = owner->state;
    const uint64_t rpf = (uint64_t)(unsigned)rf->radio.acquisition.rpf;
    if (!rpf || !rf->bts_on || !rf->bts_locked ||
        !rf_capture_carrier_available(rf))
        return 0u;
    const uint64_t air = rf->bts.clock.qs + rf->bts_phase_qs;
    uint64_t completed = 0u;
    int carried = 0;
    const int assigned = rf_bts_assigned_capture_slot(
        &rf->bts, &rf->radio, &rf->handset, rf->bts_on, rf->bts_locked,
        air, &completed, &carried);
    const uint64_t compare_air = compare / GSM_QS_PER_MCU_CYCLE + rf->bts_phase_qs;
    const uint64_t frame_air = compare_air >= air ? compare_air : air;
    if (!assigned && (rf->radio.rx_assignment.valid || !compare ||
        !rf->radio.capture_count || rf->radio.capture_frame >= compare_air / rpf))
        return 0u;
    const uint64_t slot = frame_air - frame_air % rpf +
        (assigned ? (uint64_t)rf->radio.rx_assignment.tn * RF_SLOT_QS : 0u);
    const unsigned lead = assigned ? geometry.assigned_lead_qs : geometry.ordinary_lead_qs;
    uint64_t first;
    if (!rf_capture_first_air_qs(slot, lead,
                                 geometry.start_alignment_qs, &first))
        return 0u;
    if (first < rf->bts_phase_qs)
        return 0u;
    uint64_t ready = first + RF_CAPTURE_WORDS;
    if (ready <= slot + RF_SLOT_QS)
        ready = slot + RF_SLOT_QS + 1u;
    if (compare && (!assigned || ready >= compare_air)) {
        /* A new bank must supply its setup words in the armed window.
         * A compare before that prefix leaves the completed bank available
         * at the normal producer deadline. Do not postpone its readout to
         * the completion of a different slot. */
        if (first + 64u >= compare_air)
            return 0u;
        ready = first + 64u;
        if (progressive_slot)
            *progressive_slot = slot;
    }
    if (begin)
        *begin = (first - rf->bts_phase_qs) * GSM_QS_PER_MCU_CYCLE;
    return (ready - rf->bts_phase_qs) * GSM_QS_PER_MCU_CYCLE;
}

static int rf_capture_local_frame_phase(int bts_on, int bts_locked,
                                        unsigned rpf, uint64_t lock_read,
                                        uint32_t lock_fn, uint64_t frame_air_qs,
                                        uint8_t *mod51)
{
    uint64_t lock_frame;
    uint64_t capture_frame;
    uint64_t delta;

    if (!mod51 || !bts_on || !bts_locked || !rpf)
        return 0;
    lock_frame = lock_read / rpf;
    capture_frame = frame_air_qs / rpf;
    if (capture_frame < lock_frame)
        return 0;
    delta = capture_frame - lock_frame;
    *mod51 = (uint8_t)(((uint64_t)(lock_fn % 51u) +
                          delta % 51u) % 51u);
    return 1;
}
/* Hold-in-flight snapshot (fix26): the complete in-flight current-bank image
 * plus the current-bank fields the image struct does not own exactly (valid
 * bit, first-air anchor, current block phase). The epoch counter is
 * deliberately NOT restored: it is monotonic, and the stashed fresh image
 * consumed one value. */
typedef struct {
    CobbaRfCaptureImage image;
    int capture_valid;
    uint64_t first_air_qs;
    int first_air_valid;
    uint32_t phase_epoch;
    uint8_t phase_mod51;
    uint8_t phase_valid;
} RfLatchHoldback;

static void rf_latch_holdback_save(CobbaRfState *rf, RfLatchHoldback *hb)
{
    rf_capture_image_save_current(&rf->radio,
                                  rf->handset.fifo_block_generation,
                                  &hb->image);
    /* The image valid flag folds active in; an in-flight readout needs the
     * exact bit back. */
    hb->capture_valid = rf->radio.capture_valid;
    hb->first_air_qs = rf->radio.capture_first_air_qs;
    hb->first_air_valid = rf->radio.capture_first_air_valid;
    hb->phase_epoch = rf->radio.capture_block_phase.current_epoch;
    hb->phase_mod51 = rf->radio.capture_block_phase.current_mod51;
    hb->phase_valid = rf->radio.capture_block_phase.current_valid;
}

static void rf_latch_holdback_restore(CobbaRfState *rf,
                                      const RfLatchHoldback *hb)
{
    CobbaRadio *radio = &rf->radio;

    memcpy(radio->capture, hb->image.words, sizeof radio->capture);
    memcpy(radio->capture_src_qs, hb->image.src_qs,
           sizeof radio->capture_src_qs);
    memcpy(radio->capture_src_fn, hb->image.src_fn,
           sizeof radio->capture_src_fn);
    memcpy(radio->capture_src_pos, hb->image.src_pos,
           sizeof radio->capture_src_pos);
    memcpy(radio->capture_src_burst, hb->image.src_burst,
           sizeof radio->capture_src_burst);
    memcpy(radio->capture_src_lane, hb->image.src_lane,
           sizeof radio->capture_src_lane);
    radio->capture_count = hb->image.count;
    radio->capture_cursor = hb->image.cursor;
    radio->capture_valid = hb->capture_valid;
    radio->capture_active = hb->image.active;
    radio->capture_epoch = hb->image.epoch;
    radio->capture_block_generation = hb->image.block_generation;
    radio->capture_setup_arm_generation = hb->image.setup_arm_generation;
    radio->capture_setup_pending = hb->image.setup_pending;
    radio->capture_token_valid = hb->image.token_valid;
    radio->capture_token_config_epoch = hb->image.token_config_epoch;
    radio->capture_token_assignment_generation =
        hb->image.token_assignment_generation;
    radio->capture_token_native_config_epoch =
        hb->image.token_native_config_epoch;
    radio->capture_token_arfcn = hb->image.token_arfcn;
    radio->capture_token_channel_type = hb->image.token_channel_type;
    radio->capture_token_bsic = hb->image.token_bsic;
    radio->capture_token_tn = hb->image.token_tn;
    radio->capture_token_subslot = hb->image.token_subslot;
    radio->capture_token_tsc = hb->image.token_tsc;
    radio->capture_assigned_slot_carried = hb->image.assigned_slot_carried;
    radio->capture_streaming = hb->image.streaming;
    radio->capture_frame = hb->image.frame;
    radio->capture_first_air_qs = hb->first_air_qs;
    radio->capture_first_air_valid = hb->first_air_valid;
    radio->capture_block_phase.current_epoch = hb->phase_epoch;
    radio->capture_block_phase.current_mod51 = hb->phase_mod51;
    radio->capture_block_phase.current_valid = hb->phase_valid;
}

static CobbaRfLatchResult rf_latch_holdback_reject(CobbaRfState *rf, int hold,
    const RfLatchHoldback *hb, CobbaRfLatchResult code)
{
    if (hold)
        rf_latch_holdback_restore(rf, hb);
    return code;
}

static CobbaRfLatchResult rf_latch_frame_capture(
    CobbaRfOwner *o, uint16_t cell_arfcn,
    GsmRadioCaptureGeometry geometry,
    CobbaRfSampleObserverContext *producer_context, uint64_t progressive_slot) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    /* Monotonic front end: never regress to an older completed slot when
     * a newer finite image is already published. An early P04 edge
     * arriving while the readout still owns the current frame would
     * otherwise overwrite it with the previous bank. This check runs
     * before the transaction reset below clears the image state.
     * Dedicated/assigned captures keep their exact slot selection. */
    if (!progressive_slot && rf->bts_on && rf->bts_locked) {
        uint64_t mono_rpf = (uint64_t)(unsigned)rf->radio.acquisition.rpf;
        if (mono_rpf) {
            uint64_t mono_air = rf->bts.clock.qs + (uint64_t)rf->bts_phase_qs;
            uint64_t mono_slot_start = 0u;
            int mono_carried = 0;
            int mono_assigned = rf_bts_assigned_capture_slot(
                &rf->bts, &rf->radio, &rf->handset,
                rf->bts_on, rf->bts_locked, mono_air,
                &mono_slot_start, &mono_carried);
            if (!mono_assigned) {
                uint64_t mono_frame = mono_air / mono_rpf;
                uint32_t mono_pos = (uint32_t)(mono_air % mono_rpf);
                if (mono_pos < (uint32_t)RF_NORMAL_BURST_END_QS &&
                    mono_frame > 0u)
                    --mono_frame;
                if ((rf->radio.capture_valid || rf->radio.capture_active) &&
                    rf->radio.capture_count == RF_CAPTURE_WORDS &&
                    rf->radio.capture_frame > mono_frame)
                    return COBBA_RF_LATCH_PUBLISHED;
            }
        }
    }
    /* (Exhausted-image advance lives below beside the final selection: it
     * needs the completed `frame` plus a pre-reset image snapshot taken
     * further down.) */
    /* Strobing the P04 latch twice for the same air frame latches the same
     * data: once a readout transaction owns the image (setup pending or
     * active), a duplicate edge is a no-op, not a fresh publication.
     * Compute the candidate window read-only; on a match with the current
     * image, return PUBLISHED touching nothing (no pipeline/history churn,
     * no drain shift, no pending/token/epoch churn) so a re-latch can never
     * corrupt the in-flight readout before the arm guard sees it.  An image
     * no transaction has claimed yet still re-publishes exactly as before
     * (same air, fresh epoch and token). */
    if (!progressive_slot && rf->bts_on && rf->bts_locked && rf->radio.acquisition.rpf &&
        (rf->radio.capture_setup_pending || rf->radio.capture_active) &&
        (rf->radio.capture_valid || rf->radio.capture_active) &&
        rf->radio.capture_count == RF_CAPTURE_WORDS &&
        rf->radio.capture_first_air_valid) {
        uint64_t dup_rpf = (uint64_t)(unsigned)rf->radio.acquisition.rpf;
        uint64_t dup_air_now = rf->bts.clock.qs + (uint64_t)rf->bts_phase_qs;
        uint64_t dup_frame = dup_air_now / dup_rpf;
        uint32_t dup_frame_pos = (uint32_t)(dup_air_now % dup_rpf);
        uint64_t dup_slot_start = 0u;
        int dup_carried = 0;
        int dup_assigned = rf_bts_assigned_capture_slot(&rf->bts, &rf->radio, &rf->handset,
            rf->bts_on, rf->bts_locked, dup_air_now, &dup_slot_start, &dup_carried);
        int dup_window_ok = 1;
        uint64_t dup_frame_air_qs;
        uint64_t dup_first_air_qs = 0u;

        if (!dup_assigned && dup_frame_pos < RF_NORMAL_BURST_END_QS) {
            if (dup_frame == 0u)
                dup_window_ok = 0;
            else
                --dup_frame;
        }
        dup_frame_air_qs = dup_assigned ? dup_slot_start : dup_frame * dup_rpf;
        unsigned dup_lead_qs = dup_assigned
            ? geometry.assigned_lead_qs : geometry.ordinary_lead_qs;
        if (!rf_capture_first_air_qs(dup_frame_air_qs, dup_lead_qs,
                                      geometry.start_alignment_qs,
                                      &dup_first_air_qs))
            dup_window_ok = 0;
        if (dup_window_ok && dup_first_air_qs >= (uint64_t)rf->bts_phase_qs &&
            dup_first_air_qs == rf->radio.capture_first_air_qs &&
            (dup_assigned && dup_carried) ==
                (rf->radio.capture_assigned_slot_carried != 0))
            return COBBA_RF_LATCH_PUBLISHED;
    }
    /* Hold-in-flight (fix26): while a readout transaction owns the current
     * image with words still to serve, the new frame must not disturb it.
     * Real double-buffered capture hardware latches the new frame into the
     * pending bank while the old readout drains, so snapshot the in-flight
     * image, run the standard publish below, then move the fresh image to
     * the pending (previous) bank and restore the in-flight image
     * bit-for-bit; the drain continues to completion and the stashed frame
     * is re-published by the next on-grid edge. Only when no readout is
     * active may the latch publish directly. */
    int hold_inflight = rf->radio.capture_active &&
                        rf->radio.capture_cursor < rf->radio.capture_count;
    RfLatchHoldback holdback;
    if (hold_inflight)
        rf_latch_holdback_save(rf, &holdback);
    if (!hold_inflight && rf->radio.capture_pipeline_on) {
        /* After a delayed P03 handoff the current slot is the image being
         * drained and capture_previous is still the latest P04 image.  Keep
         * that previous image for the next P03 edge; the new P04 overwrite
         * becomes the fresh current slot.  Otherwise rotate current into the
         * two-deep history before replacing it. */
        if (rf->radio.capture_pipeline_swapped)
            rf->radio.capture_pipeline_swapped = 0;
        else if (cobba_rf_previous_stale_unread(&rf->radio))
            cobba_rf_retire_previous(&rf->radio);
        else
            rf_capture_pipeline_store_current(&rf->radio, &rf->handset);
    }
    /* Snapshot the readout state before the transaction reset below: the
     * exhausted-image advance beside the final frame selection needs the
     * pre-edge image (the reset zeroes count/cursor/ownership). */
    uint32_t pre_edge_count = rf->radio.capture_count;
    uint32_t pre_edge_cursor = rf->radio.capture_cursor;
    uint64_t pre_edge_frame = rf->radio.capture_frame;
    int pre_edge_owned = (rf->radio.capture_valid ||
                          rf->radio.capture_active) != 0;
    /* A new P04 edge owns a new finite capture transaction.  Even when the
     * front end rejects the edge because the BTS is not currently usable,
     * an old opt-in setup marker must not survive into a later mode-2 read. */
    rf->radio.capture_setup_pending = 0;
    rf->radio.capture_setup_arm_generation = 0;
    rf->radio.capture_token_valid = 0;
    /* A new P04 edge replaces the prior finite image, even if this edge is
     * rejected before a new image can be published. Under hold-in-flight
     * the in-flight image is restored before any such rejection returns. */
    rf->radio.capture_valid = 0;
    rf->radio.capture_active = 0;
    rf->radio.capture_count = 0;
    rf->radio.capture_cursor = 0;
    rf->radio.capture_streaming = 0;
    rf->radio.capture_block_phase.current_epoch = 0u;
    rf->radio.capture_block_phase.current_mod51 = 0u;
    rf->radio.capture_block_phase.current_valid = 0u;
    if (!rf->bts_on)
        return rf_latch_holdback_reject(rf, hold_inflight, &holdback,
                                        COBBA_RF_LATCH_OFF);
    if (!rf->bts_locked)
        return rf_latch_holdback_reject(rf, hold_inflight, &holdback,
                                        COBBA_RF_LATCH_UNLOCKED);

    /* Port 0x04 is programmed near the end of the radio-control frame, after
     * the slot-0 burst is already available in COBBA's receive buffer.  Keep
     * a finite copy of that completed burst window.  The waveform generator
     * is evaluated at explicit past air positions, then every live cursor and
     * observation field is restored; this is capture history, not BTS
     * retiming. */
    uint64_t air_now = rf->bts.clock.qs + (uint64_t)rf->bts_phase_qs;
    uint64_t frame = air_now / (uint64_t)rf->radio.acquisition.rpf;
    uint32_t frame_pos = (uint32_t)(air_now % (uint64_t)rf->radio.acquisition.rpf);
    uint64_t assigned_slot_start = 0u;
    int assigned_slot_carried = 0;
    int assigned_capture = rf_bts_assigned_capture_slot(&rf->bts, &rf->radio, &rf->handset,
        rf->bts_on, rf->bts_locked,
        air_now, &assigned_slot_start, &assigned_slot_carried);
    if (progressive_slot) {
        if (!assigned_capture && rf->radio.rx_assignment.valid)
            return rf_latch_holdback_reject(rf, hold_inflight, &holdback,
                                            COBBA_RF_LATCH_ASSIGNMENT_LOST);
        assigned_slot_start = progressive_slot;
        frame = progressive_slot / (unsigned)rf->radio.acquisition.rpf;
        assigned_slot_carried = 0;
    }
    /* Content-origin coast across BTS-side assignment flips (ROM4 leg-4
     * one-early root cause): while the assignment is invalid and the DSP
     * has not read since the flip, the DSP's program still targets the
     * previous slot. Recomputing the origin from the ordinary base would
     * step the sub-burst phase under a reader that never reprogrammed
     * (observed +4375 qs at the release edge: AFC 17A9=0x1117, sync
     * 17AD=+1, dfn+1 forever, leg-4 UA window one early). Coast the
     * origin lockstep (+rpf per edge, same phase, same 'D' stream) until
     * a valid assignment moves it; any DSP readout (paging/SI/resume)
     * ends the coast so idle readers get fresh ordinary content. Tokens
     * stay honest (gen-0 while invalid). */
    if (!assigned_capture &&
        rf->radio.capture_token_assignment_generation != 0u)
        rf->radio.capture_coast_armed_epoch = rf->radio.capture_armed_epoch;
    uint64_t coast_rpf = (uint64_t)(unsigned)rf->radio.acquisition.rpf;
    int coast_origin = !progressive_slot && !assigned_capture && coast_rpf &&
        !rf_native_channel_idle_configured(&rf->radio) &&
        rf->radio.capture_first_air_valid &&
        rf->radio.capture_coast_armed_epoch != 0u &&
        rf->radio.capture_armed_epoch == rf->radio.capture_coast_armed_epoch;
    /* p04 latches the most recent completed TS0 receive buffer.  It can be
     * written on either side of a TDMA frame boundary as the handset timer is
     * corrected.  Before the current frame's normal-burst window has ended,
     * the completed buffer still belongs to the preceding frame.  Selecting
     * floor(air_now/frame) unconditionally eventually changed the captured
     * burst index when the local sub-frame phase drifted across that boundary.
     * Keep this a front-end completion rule: it is independent of descriptor,
     * logical channel, and generated payload. */
    int early_edge = 0;
    if (!progressive_slot && !assigned_capture && frame_pos < RF_NORMAL_BURST_END_QS) {
        if (frame == 0u)
            return rf_latch_holdback_reject(rf, hold_inflight, &holdback,
                                            COBBA_RF_LATCH_NO_PRIOR_TS0);
        --frame;
        early_edge = 1;
    }
    /* Catch up only when the early strobe selects the exact image already
     * drained. A drained older image does not qualify: the next completed
     * bank is new, and advancing it would skip a burst in a four-frame
     * BCCH/CCCH block. Fresh/in-flight images and acquisition/dedicated
     * selections retain their ordinary publication rules. */
    if (early_edge &&
        pre_edge_count == RF_CAPTURE_WORDS &&
        pre_edge_cursor >= pre_edge_count && !pre_edge_owned &&
        frame == pre_edge_frame) {
        char sel_type = gsm_ts0_sched((uint32_t)(frame % 51u));
        if (sel_type == 'B' || sel_type == 'C')
            ++frame;
    }
    /* (Monotonic front end lives at the top of this function: the image
     * state below is cleared before the target frame is known.) */
    /* Transfer leads come from the peripheral profile; only this owner
     * selects whether the completed image belongs to an assigned slot.
     * The inherited legacy lead was coupled to UNFAITHFULL waveform
     * position 56. Profile leads are provisional receive-image geometry,
     * not calibrated hardware latency or a BTS phase change. */
    uint64_t frame_air_qs = assigned_capture
                          ? assigned_slot_start
                          : frame * (uint64_t)rf->radio.acquisition.rpf;
    unsigned lead_qs = assigned_capture
        ? geometry.assigned_lead_qs : geometry.ordinary_lead_qs;
    uint64_t first_air_qs;
    if (coast_origin)
        first_air_qs = rf->radio.capture_first_air_qs + coast_rpf;
    else if (!rf_capture_first_air_qs(frame_air_qs, lead_qs,
                                       geometry.start_alignment_qs,
                                       &first_air_qs))
        return rf_latch_holdback_reject(rf, hold_inflight, &holdback,
                                        COBBA_RF_LATCH_FRAME_AIR_BEFORE_LEAD);
    if (first_air_qs < (uint64_t)rf->bts_phase_qs)
        return rf_latch_holdback_reject(rf, hold_inflight, &holdback,
                                        COBBA_RF_LATCH_FIRST_AIR_BEFORE_PHASE);

    uint64_t saved_emit = rf->bts_emit_qs;
    uint32_t saved_fn = rf->radio.fn;
    uint32_t saved_pos = rf->radio.last_sched_pos;
    uint32_t saved_interval = rf->radio.interval_reads;
    uint32_t saved_transport_seq = rf->transport_seq;
    uint32_t saved_transport_last_seq = rf->transport_last_seq;
    uint32_t saved_lcg = rf->lcg;
    unsigned saved_phase = rf->phase;
    unsigned saved_parity = rf->parity;
    uint64_t saved_fcch = rf->radio.acquisition.last_fcch_qs;
    int saved_fcch_valid = rf->radio.acquisition.last_fcch_valid;
    char saved_burst = rf->radio.last_burst;
    int saved_capture_replay = rf->radio.capture_replay;

    rf->bts_emit_qs = first_air_qs - (uint64_t)rf->bts_phase_qs;
    rf->radio.capture_replay = 1;
    for (unsigned i = 0; i < RF_CAPTURE_WORDS; ++i) {
        uint64_t src_qs = first_air_qs + i;
        uint32_t src_fn = (uint32_t)(src_qs / (uint64_t)rf->radio.acquisition.rpf);
        uint32_t src_pos = (uint32_t)(src_qs % (uint64_t)rf->radio.acquisition.rpf);
        char src_burst = (assigned_capture || coast_origin)
            ? 'D' : gsm_ts0_sched(src_fn % 51u);
        rf->radio.capture_src_qs[i] = src_qs;
        rf->radio.capture_src_fn[i] = src_fn;
        rf->radio.capture_src_pos[i] = src_pos;
        rf->radio.capture_src_burst[i] = src_burst;
        rf->radio.capture_src_lane[i] =
            (src_burst == 'S' || src_burst == 'B' || src_burst == 'C' ||
             src_burst == 'D')
                ? rf_serial_lane(&rf->radio, src_pos & 1u) : '-';
        if (progressive_slot && src_qs >= air_now) {
            rf->radio.capture[i] = 0;
            continue;
        }
        if (rf->observer.nocap_fs &&
            (src_burst == 'F' || src_burst == 'S' || src_burst == 'I')) {
            rf->radio.capture[i] = 0;
            continue;
        }
        if (rf->observer.fill_fs &&
            (src_burst == 'F' || src_burst == 'S' || src_burst == 'I')) {
            rf->radio.capture[i] = rf_generate_sample(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg, &rf->bts_locked, &rf->bts_emit_qs, &rf->ctsi_sync_pending, rf->ctsi_release_resync, rf->bts_lock_fn, rf->bts_lock_read, &rf->rf_master_service_dirty, &rf->rf_master_service_qs, &rf->rf_master_service_valid, &rf->transport_seq, &rf->transport_last_seq, &rf->lastch, &rf->phase, &rf->parity, &rf->nlog, cell_arfcn, &rf->radio.capture_src_lane[i], producer_context);
            continue;
        }
            rf->radio.capture[i] = rf_generate_sample(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg, &rf->bts_locked, &rf->bts_emit_qs, &rf->ctsi_sync_pending, rf->ctsi_release_resync, rf->bts_lock_fn, rf->bts_lock_read, &rf->rf_master_service_dirty, &rf->rf_master_service_qs, &rf->rf_master_service_valid, &rf->transport_seq, &rf->transport_last_seq, &rf->lastch, &rf->phase, &rf->parity, &rf->nlog, cell_arfcn, &rf->radio.capture_src_lane[i], producer_context);
    }
    { /* TEMP diagnostic */
      if (g_rf_captrace_on &&
          (rf->observer.capdump_any ||
           (rf->radio.fn >= rf->observer.capdump_lo && rf->radio.fn <= rf->observer.capdump_hi))) {
          uint64_t air_now = rf->bts.clock.qs + (uint64_t)rf->bts_phase_qs;
          fprintf(stderr, "[rf] CAPDUMP fn=%u frame=%u frame_pos=%u phase=%u "
                  "first_air=%llu",
                  (unsigned)rf->radio.fn,
                  (unsigned)(air_now / (uint64_t)rf->radio.acquisition.rpf),
                  (unsigned)(air_now % (uint64_t)rf->radio.acquisition.rpf),
                  rf->bts_phase_qs,
                  (unsigned long long)first_air_qs);
          for (unsigned k = 28u; k < 232u; k++) {
              if ((k - 28u) % 8u == 0u) fprintf(stderr, "\n  w%u:", k);
              fprintf(stderr, " %04x", rf->radio.capture[k]);
          }
          fprintf(stderr, "\n");
      }
    }
    rf->bts_emit_qs = saved_emit;
    rf->radio.fn = saved_fn;
    rf->radio.last_sched_pos = saved_pos;
    rf->radio.interval_reads = saved_interval;
    rf->transport_seq = saved_transport_seq;
    rf->transport_last_seq = saved_transport_last_seq;
    rf->lcg = saved_lcg;
    rf->phase = saved_phase;
    rf->parity = saved_parity;
    rf->radio.acquisition.last_fcch_qs = saved_fcch;
    rf->radio.acquisition.last_fcch_valid = saved_fcch_valid;
    rf->radio.last_burst = saved_burst;
    rf->radio.capture_replay = saved_capture_replay;
    rf->radio.capture_count = RF_CAPTURE_WORDS;
    rf->radio.capture_cursor = 0;
    rf->radio.capture_valid = 1;
    rf->radio.capture_active = 0;
    rf->radio.capture_block_generation = rf->handset.fifo_block_generation;
    rf->radio.capture_first_air_qs = first_air_qs;
    rf->radio.capture_frame = frame;
    /* P04 always publishes the latest completed physical slot.  The assigned
     * helper above already rolls back to the preceding frame when P04 arrives
     * before this frame's assigned slot has completed, so the published image
     * needs no second buffer-bank correction at the following P03 edge. */
    rf->radio.capture_first_air_valid = 1;
    rf->radio.capture_streaming = progressive_slot != 0u;
    ++rf->radio.capture_epoch_counter;
    if (rf->radio.capture_epoch_counter == 0u)
        rf->radio.capture_epoch_counter = 1u;
    rf->radio.capture_epoch = rf->radio.capture_epoch_counter;
    const int assigned_token = rf->radio.rx_assignment.valid &&
        !rf_native_channel_idle_configured(&rf->radio);
    rf->radio.capture_token_config_epoch = rf->bts.epoch;
    rf->radio.capture_token_assignment_generation =
        assigned_token ? rf->radio.rx_assignment.generation : 0u;
    rf->radio.capture_token_native_config_epoch = rf->radio.native_channel.generation;
    rf->radio.capture_token_arfcn = assigned_token
                                       ? rf->radio.rx_assignment.arfcn : 0u;
    rf->radio.capture_token_channel_type = assigned_token
                                              ? rf->radio.rx_assignment.channel_type : 0u;
    rf->radio.capture_token_bsic = assigned_token
                                       ? rf->radio.rx_assignment.bsic : 0u;
    rf->radio.capture_token_tn = assigned_token
                                     ? rf->radio.rx_assignment.tn : 0u;
    rf->radio.capture_token_subslot = assigned_token
                                          ? rf->radio.rx_assignment.subslot : 0u;
    rf->radio.capture_token_tsc = assigned_token
                                      ? rf->radio.rx_assignment.tsc : 0u;
    rf->radio.capture_assigned_slot_carried =
        assigned_capture && assigned_slot_carried;
    rf->radio.capture_token_valid = 1;
    if (assigned_capture &&
        rf_capture_local_frame_phase(rf->bts_on, rf->bts_locked,
                                     rf->radio.acquisition.rpf,
                                     rf->bts_lock_read, rf->bts_lock_fn,
                                     frame_air_qs,
                                     &rf->radio.capture_block_phase.current_mod51)) {
        rf->radio.capture_block_phase.current_epoch = rf->radio.capture_epoch;
        rf->radio.capture_block_phase.current_valid = 1u;
    }
    rf_reentrytrace(&rf->bts, &rf->radio, &rf->handset, &rf->observer, rf->bts_emit_qs, rf->ctsi_sync_pending, rf->ctsi_release_resync, "capture-latch");
    if (hold_inflight) {
        /* The fresh frame goes to the pending bank; the in-flight readout
         * keeps the current bank untouched and drains to completion. The
         * stashed image is a complete fresh publication (own epoch, token,
         * phase) for the next on-grid edge to re-publish. */
        rf_capture_image_save_current(&rf->radio,
                                      rf->handset.fifo_block_generation,
                                      &rf->radio.capture_previous);
        rf->radio.capture_block_phase.previous_epoch =
            rf->radio.capture_block_phase.current_epoch;
        rf->radio.capture_block_phase.previous_mod51 =
            rf->radio.capture_block_phase.current_mod51;
        rf->radio.capture_block_phase.previous_valid =
            rf->radio.capture_block_phase.current_valid;
        rf_latch_holdback_restore(rf, &holdback);
    }
    return COBBA_RF_LATCH_PUBLISHED;
}

CobbaRfLatchResult cobba_rf_latch_frame_capture_with_observer(
    CobbaRfOwner *owner, uint16_t channel, GsmRadioCaptureGeometry geometry,
    CobbaRfSampleObserverContext *observer)
{
    return rf_latch_frame_capture(owner, channel, geometry, observer, 0);
}

uint64_t rf_capture_common_frame_advance(const CobbaRfState *rf,
                                         uint64_t air_now, unsigned words)
{
    const CobbaRadio *radio = &rf->radio;
    const unsigned rpf = (unsigned)radio->acquisition.rpf;
    const unsigned read_index = radio->capture_cursor;

    /* An early common-channel strobe can select the completed bank just
     * before the new frame. At FIFO service the newer bank's corresponding
     * block is eligible once all of its words have arrived. */
    if (!rf->bts_on || !rf->bts_locked || !rpf || words != 32u ||
        !rf_capture_carrier_available(rf) ||
        rf->handset.capture_shifted_drain || !radio->capture_active ||
        radio->capture_streaming ||
        radio->capture_token_assignment_generation ||
        radio->capture_frame + 1u != air_now / rpf ||
        read_index + words > radio->capture_count)
        return 0u;

    const uint64_t end = radio->capture_src_qs[read_index + words - 1u];
    return air_now > rpf && end < air_now - rpf ? rpf : 0u;
}

uint16_t rf_capture_render_word(CobbaRfState *rf, uint64_t source_qs,
                                uint16_t channel, char *lane)
{
    CobbaRadio *radio = &rf->radio;
    const uint64_t emit = rf->bts_emit_qs;
    const uint32_t fn = radio->fn, pos = radio->last_sched_pos;
    const uint32_t reads = radio->interval_reads, lcg = rf->lcg;
    const uint32_t seq = rf->transport_seq, last_seq = rf->transport_last_seq;
    const unsigned phase = rf->phase, parity = rf->parity;
    const int replay = radio->capture_replay;
    const char burst = radio->last_burst;

    rf->bts_emit_qs = source_qs - rf->bts_phase_qs;
    radio->capture_replay = 1;
    const uint16_t value = rf_generate_sample(
        &rf->bts, radio, &rf->handset, &rf->observer,
        &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch,
        &rf->log_on, &rf->lcg, &rf->bts_locked, &rf->bts_emit_qs,
        &rf->ctsi_sync_pending, rf->ctsi_release_resync, rf->bts_lock_fn,
        rf->bts_lock_read, &rf->rf_master_service_dirty, &rf->rf_master_service_qs,
        &rf->rf_master_service_valid, &rf->transport_seq, &rf->transport_last_seq,
        &rf->lastch, &rf->phase, &rf->parity, &rf->nlog, channel, lane, NULL);
    radio->capture_replay = replay;
    rf->bts_emit_qs = emit;
    radio->fn = fn;
    radio->last_sched_pos = pos;
    radio->interval_reads = reads;
    radio->last_burst = burst;
    rf->transport_seq = seq;
    rf->transport_last_seq = last_seq;
    rf->lcg = lcg;
    rf->phase = phase;
    rf->parity = parity;
    return value;
}

CobbaRfLatchResult cobba_rf_latch_streaming_capture(CobbaRfOwner *owner,
    uint16_t channel, GsmRadioCaptureGeometry geometry, uint64_t slot)
{
    return rf_latch_frame_capture(owner, channel, geometry, NULL, slot);
}

CobbaRfLatchResult cobba_rf_latch_frame_capture(CobbaRfOwner *o,
    uint16_t cell_arfcn, GsmRadioCaptureGeometry geometry)
{
    return cobba_rf_latch_frame_capture_with_observer(
        o, cell_arfcn, geometry, NULL);
}
static void rf_capture_pipeline_store_current(CobbaRadio *radio, CobbaHandset *handset)
{
    if (!radio->capture_pipeline_on || radio->capture_pipeline_swapped)
        return;
    /* A rejected P04 must not erase the prior valid image. */
    if ((radio->capture_valid || radio->capture_active) &&
        radio->capture_count >= 64u) {
        rf_capture_image_save_current(radio, handset->fifo_block_generation, &radio->capture_previous);
        radio->capture_block_phase.previous_epoch =
            radio->capture_block_phase.current_epoch;
        radio->capture_block_phase.previous_mod51 =
            radio->capture_block_phase.current_mod51;
        radio->capture_block_phase.previous_valid =
            radio->capture_block_phase.current_valid;
    }
}

/* True when the retained previous bank can never be consumed: no readout
 * owns it (no active drain, no swapped delayed handoff pending) and no
 * receiver assignment exists to consume it under.  Assigned-channel block
 * assembly, the TS0/BCCH path and the SCH path never observe this state,
 * so retiring the bank cannot disturb them. */
int cobba_rf_previous_stale_unread(const CobbaRadio *radio)
{
    if (!radio->capture_previous.valid)
        return 0;
    if (radio->capture_pipeline_swapped)
        return 0;
    if (radio->capture_active &&
        radio->capture_cursor < radio->capture_count)
        return 0;
    if (radio->rx_assignment.valid)
        return 0;
    return 1;
}

/* Drop the stale previous bank and its block-phase shadow so the next
 * completion presents exactly one new bank.  Narrower than
 * rf_capture_pipeline_clear_previous: the swapped flag (known clear here)
 * and the live block transaction are left untouched. */
void cobba_rf_retire_previous(CobbaRadio *radio)
{
    memset(&radio->capture_previous, 0, sizeof radio->capture_previous);
    radio->capture_block_phase.previous_epoch = 0u;
    radio->capture_block_phase.previous_mod51 = 0u;
    radio->capture_block_phase.previous_valid = 0u;
}
