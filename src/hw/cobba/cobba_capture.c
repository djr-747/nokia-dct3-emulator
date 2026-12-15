/* COBBA frame capture and clock owners. */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "mad2/cobba.h"
#include "gsm/radio/radio_ports.h"
#include "cobba_capture_internal.h"
#include "hw/cobba/cobba_rf_fcch.h"
#include "harness/diagnostics/dsp54_diag_edge_io.h"

#if defined(__GNUC__)
#pragma weak dsp54_diag_edge_cobba_producer_word
#endif

/* Cross-file helpers arrive via gsm/radio/radio_ports.h above (the SDCCH
 * start table via gsm/bts/gsm_bts_sdcch_dl.h). */
extern int g_rf_captrace_on;

/* Non-static: shared with cobba_latch.c (Phase 9B-6 extraction). */
char rf_serial_lane(CobbaRadio *radio, unsigned component)
{
    switch (radio->acquisition.iqmode) {
    case 1: case 4: case 5: case 7:
        return component ? 'I' : 'Q';
    default:
        return component ? 'Q' : 'I';
    }
}

/* Return the start of the most recently completed assigned dedicated slot.
 *
 * p04's finite image begins eight quarter-symbols before its selected slot;
 * mode-2's retained offset of eight therefore presents consumer positions
 * 0..663 relative to the slot, with the normal-burst payload at 56..663.
 * The ordinary acquisition path remains anchored to TS0 below.  This helper
 * is intentionally owned by the peripheral state: it requires a frozen,
 * native-bound assignment and, for SDCCH/8, the live xCCH receive arm.  A
 * native-bound TCH/F assignment is itself the traffic receive configuration;
 * its P04 edge must not be gated by the obsolete xCCH-mode flag.  Neither
 * path examines DSP RAM, PCs, opcodes, or response payloads. */

/* Map a completed P04 image into the handset's synchronized 51-frame phase.
 * The mapping anchor is latched once at the validated SCH handoff and then
 * advanced only by elapsed quarter-symbols.  This is the local CTSI frame
 * counter a real timer block can use; the later P03 decision never consults
 * the live BTS cursor or the capture's diagnostic source-FN array. */


int cobba_rf_latched_capture_available(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    return rf->radio.capture_valid && !rf->radio.capture_active &&
           !rf->handset.capture_shifted_drain && rf->radio.capture_count >= 32u;
}

int cobba_rf_latched_capture_setup_pending(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    return rf->radio.capture_setup_pending != 0;
}

int cobba_rf_activate_latched_capture_offset(CobbaRfOwner *o, unsigned offset) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    /* A fresh activation is a new readout transaction for the newly latched
     * image; it abandons any retained drain of the superseded image.  The
     * mid-drain P04 continuation therefore only spans the 32-word service
     * blocks between arms, matching the resident's single-arm window. */
    if (rf->radio.capture_valid)
        rf->handset.capture_shifted_drain = 0;
    if (!rf->radio.capture_valid) {
        rf->radio.capture_setup_pending = 0;
        return 0;
    }
    if (offset >= rf->radio.capture_count)
        offset = 0u;
    rf->radio.capture_cursor = offset;
    rf->radio.capture_active = 1;
    rf->radio.capture_valid = 0;
    rf_reentrytrace(&rf->bts, &rf->radio, &rf->handset, &rf->observer, rf->bts_emit_qs, rf->ctsi_sync_pending, rf->ctsi_release_resync, "capture-activate");
    return 1;
}

void cobba_rf_capture_setup_state(CobbaRfOwner *o, CobbaRfCaptureSetupState *out) {
    CobbaRfState *rf = o->state;
    if (!out)
        return;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    out->capture_epoch = rf->radio.capture_epoch;
    out->capture_block_generation = rf->radio.capture_block_generation;
    out->fifo_block_generation = rf->handset.fifo_block_generation;
    out->capture_setup_arm_generation = rf->radio.capture_setup_arm_generation;
    out->capture_cursor = rf->radio.capture_cursor;

    out->capture_count = rf->radio.capture_count;
    out->fifo_count = rf->handset.fifo_count;
    out->capture_valid = rf->radio.capture_valid != 0;
    out->capture_active = rf->radio.capture_active != 0;
    out->setup_pending = rf->radio.capture_setup_pending != 0;
    out->token_valid = rf->radio.capture_token_valid != 0;
    out->token_config_epoch = rf->radio.capture_token_config_epoch;
    out->token_assignment_generation = rf->radio.capture_token_assignment_generation;
    out->token_native_config_epoch = rf->radio.capture_token_native_config_epoch;
    out->token_arfcn = rf->radio.capture_token_arfcn;
    out->token_channel_type = rf->radio.capture_token_channel_type;
    out->token_bsic = rf->radio.capture_token_bsic;
    out->token_tn = rf->radio.capture_token_tn;
    out->token_subslot = rf->radio.capture_token_subslot;
    out->token_tsc = rf->radio.capture_token_tsc;
    out->assigned_slot_carried = rf->radio.capture_assigned_slot_carried != 0;
    out->previous_valid = rf->radio.capture_previous.valid != 0;
    out->previous_epoch = rf->radio.capture_previous.epoch;
    {
        unsigned pi = rf->radio.capture_previous.cursor < rf->radio.capture_previous.count
                    ? rf->radio.capture_previous.cursor : 0u;
        out->previous_source_fn = out->previous_valid
                                ? rf->radio.capture_previous.src_fn[pi] : 0u;
    out->previous_source_pos = out->previous_valid
                                 ? rf->radio.capture_previous.src_pos[pi] : 0u;
    }
    out->local_phase_valid = rf->radio.capture_block_phase.current_valid != 0u;
    out->local_mod51 = rf->radio.capture_block_phase.current_mod51;
    out->previous_phase_valid =
        rf->radio.capture_block_phase.previous_valid != 0u;
    out->previous_mod51 = rf->radio.capture_block_phase.previous_mod51;
    out->block_phase_active = rf->radio.capture_block_phase.block_active != 0u;
    out->block_phase_index = rf->radio.capture_block_phase.block_index;
    out->block_phase_use_current =
        rf->radio.capture_block_phase.block_use_current != 0u;
    unsigned si = rf->radio.capture_cursor < rf->radio.capture_count
                ? rf->radio.capture_cursor : 0u;
    out->source_valid = rf->radio.capture_count != 0u;
    out->source_qs = out->source_valid ? rf->radio.capture_src_qs[si] : 0u;
    out->source_fn = out->source_valid ? rf->radio.capture_src_fn[si] : 0u;
    out->source_pos = out->source_valid ? rf->radio.capture_src_pos[si] : 0u;
    out->source_burst = out->source_valid ? rf->radio.capture_src_burst[si] : 0;
}

uint16_t cobba_rf_capture_peek_word(CobbaRfOwner *o, unsigned idx)
{
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    if (idx >= RF_CAPTURE_WORDS)
        return 0xFFFFu;
    return rf->radio.capture[idx];
}

uint32_t cobba_rf_capture_peek_fn(CobbaRfOwner *o, unsigned idx) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    if (idx >= RF_CAPTURE_WORDS)
        return 0u;
    return rf->radio.capture_src_fn[idx];
}

int cobba_rf_capture_peek_burst(CobbaRfOwner *o, unsigned idx) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    if (idx >= RF_CAPTURE_WORDS)
        return 0;
    return rf->radio.capture_src_burst[idx];
}

uint32_t cobba_rf_capture_epoch(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    return rf->radio.capture_epoch;
}

/* Re-arm guard: peripheral-owned proof that the candidate image has not
 * already entered a prior readout transaction (the generation comparison
 * promised on the arm entry below).  A second P04 for the same air frame
 * re-latches an identical image under a fresh capture epoch and
 * re-validates the token, so epoch equality alone can never catch the
 * duplicate: the latched air identity (capture_src_qs[0]) is the key.
 * Without this guard the next P03 re-arms the same image, the cursor
 * resets, and the DSP is served a phantom duplicate burst (call-2 FACCH
 * DL blk=18876 burst-0 was read out twice: 608+608 identical pops).
 * A candidate with an epoch below the recorded one is a
 * post-reset/rollback image (every reset path zeroes the epoch counter),
 * so the stale record is ignored and refreshed.  Fail closed only for
 * the duplicate; every fresh bank arms exactly as before. The owner-local
 * identity is reset or restored together with its capture image. */
static int rf_armed_image_duplicate(const CobbaRadio *radio)
{
    if (!radio || radio->capture_count == 0u || radio->capture_epoch == 0u ||
        !radio->capture_armed_valid)
        return 0;
    /* A rewound epoch means the peripheral session restarted (assignment
     * replacement, acquisition reset, release clear, snapshot rollback):
     * the record belongs to a superseded session, not to this image. */
    if (radio->capture_epoch < radio->capture_armed_epoch)
        return 0;
    return radio->capture_src_qs[0] == radio->capture_armed_air_qs;
}

static void rf_armed_image_record(CobbaRadio *radio)
{
    if (!radio || radio->capture_count == 0u || radio->capture_epoch == 0u)
        return;
    radio->capture_armed_epoch = radio->capture_epoch;
    radio->capture_armed_air_qs = radio->capture_src_qs[0];
    radio->capture_armed_valid = 1u;
}

/* Keep the arm guard in one place so the optional observer can report the
 * exact first failing condition without maintaining a second predicate in
 * the DSP bridge.  The strings are diagnostic labels only; the normal arm
 * path still returns the historical boolean result. */
static const char *rf_capture_token_assignment_reason(
    const GsmBtsState *bts, const CobbaRadio *radio,
    const CobbaHandset *handset)
{
    const GsmBtsRxAssignment *a = &radio->rx_assignment;

    if (!radio->capture_token_assignment_generation)
        return a->valid && !rf_native_channel_idle_configured(radio)
            ? "unassigned-live-assignment" : "ok";
    if (!a->valid)
        return "assignment-invalid";
    if (!a->locked || !a->config_frozen)
        return "assignment-unlocked";
    if (a->generation != radio->capture_token_assignment_generation ||
        a->generation != bts->assignment_generation)
        return "assignment-generation";
    if (!a->config_epoch || a->config_epoch != bts->epoch ||
        radio->capture_token_config_epoch != a->config_epoch)
        return "assignment-config-generation";
    if (radio->capture_token_arfcn != a->arfcn ||
        radio->capture_token_channel_type != a->channel_type ||
        radio->capture_token_bsic != a->bsic ||
        radio->capture_token_tn != a->tn ||
        radio->capture_token_subslot != a->subslot ||
        radio->capture_token_tsc != a->tsc)
        return "assignment-tuple";
    if (!handset || handset->synth_arfcn != a->arfcn)
        return "assignment-synth";
    return "ok";
}

static const char *rf_latched_capture_setup_arm_reason(
    GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset,
    int bts_locked)
{
    if (!radio->capture_token_valid || !radio->capture_valid ||
        radio->capture_active || radio->capture_count < 64u ||
        radio->capture_token_config_epoch != bts->epoch ||
        !bts_locked)
        return !radio->capture_token_valid ? "token-invalid" :
               !radio->capture_valid ? "capture-invalid" :
               radio->capture_active ? "capture-active" :
               radio->capture_count < 64u ? "capture-short" :
               radio->capture_token_config_epoch != bts->epoch
                   ? "token-config-generation" :
               "bts-unlocked";
    /* A re-latched duplicate of an already-armed image must not re-enter
     * readout: the second P04 carries a fresh epoch but identical air, and
     * re-arming it would reset the cursor and re-serve an already-consumed
     * burst.  This check precedes the stale-claim early-ok below so idle
     * TS0 duplicates fail closed exactly like assigned ones. */
    if (rf_armed_image_duplicate(radio))
        return "already-armed";
    /* A valid-but-unlocked assignment is a stale phone-side claim, not a live
     * one: its lock died with an unheard release (AGCH installed while the
     * receiver was away, no release path clears it after a stalled TCH
     * teardown).  An idle TS0 image carries no assigned slot, so there is no
     * serving slot to authenticate it against: let it arm instead of vetoing
     * every window with assignment-unlocked.  Genuine dedicated images always
     * latch assigned (the assigned-slot flag requires valid+locked at the P04
     * edge), so they never take this branch; a fresh AGCH store re-locks and
     * returns to the strict path below on its own. */
    if (radio->rx_assignment.valid && !radio->rx_assignment.locked &&
        !radio->capture_assigned_slot_carried)
        return "ok";
    return rf_capture_token_assignment_reason(bts, radio, handset);
}

const char *cobba_rf_latched_capture_setup_arm_reason(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    return rf_latched_capture_setup_arm_reason(&rf->bts, &rf->radio,
                                                &rf->handset, rf->bts_locked);
}

/* Arm the descriptor-neutral setup discriminator at the P03 edge.  Only a
 * completed, inactive P04 image with an empty FIFO and no intervening block
 * producer qualifies.  The generation comparison is the peripheral-owned
 * proof that this image has not already entered a prior readout transaction. */
int cobba_rf_latched_capture_setup_arm(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state;
    const char *reason;

    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    rf->radio.capture_setup_pending = 0;
    reason = rf_latched_capture_setup_arm_reason(&rf->bts, &rf->radio,
                                                  &rf->handset, rf->bts_locked);
    if (reason && strcmp(reason, "ok") != 0)
        return 0;
    /* Before registration, P04 owns an ordinary TS0 image and there is no
     * dedicated assignment to authenticate.  That image still needs the
     * P03/P27 readout token, but it retains the normal offset-32 path.  Once
     * an assignment exists, require the complete receiver generation exactly
     * as before; an assigned token must never degrade to the TS0 case. */
    /* Consume exactly once at the native P03 rising edge.  FIFO blocks
     * clocked after P04 are admissible; they do not change capture ownership. */
    rf_armed_image_record(&rf->radio);
    rf->radio.capture_token_valid = 0;
    rf->radio.capture_setup_arm_generation = rf->handset.fifo_block_generation;
    rf->radio.capture_setup_pending = 1;
    return 1;
}

int cobba_rf_latched_capture_setup_arm_previous(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    if (!rf->radio.capture_pipeline_on || rf->radio.capture_pipeline_swapped ||
        !rf->radio.capture_previous.valid ||
        !rf->radio.capture_previous.token_valid ||
        rf->radio.capture_previous.count < 64u ||
        !rf->radio.capture_epoch ||
        (uint32_t)(rf->radio.capture_previous.epoch + 1u) !=
            rf->radio.capture_epoch)
        return 0;

    /* Exchange the two complete peripheral images so the one canonical arm
     * predicate validates the generation-1 token.  On rejection restore both
     * images byte-for-byte; on success the newest image remains in
     * capture_previous for the next P04 rotation. */
    rf_capture_pipeline_swap_previous(&rf->radio, &rf->handset);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    if (cobba_rf_latched_capture_setup_arm(&cobba_owner)) {
        rf->radio.capture_pipeline_swapped = 1;
        return 1;
    }
    rf_capture_pipeline_swap_previous(&rf->radio, &rf->handset);
    return 0;
}

/* P1 records this cursor only after the physically decoded target SABM has
 * crossed the consumer boundary.  Keep the value local to this peripheral
 * seam so capture code does not depend on the P1 implementation's private
 * enum or alter the live serving assignment. */
enum { RF_CAPTURE_TARGET_LINK_ESTABLISHED = 3u };

static int rf_capture_target_stamp_equal(
    const CobbaRfTxTargetStamp *a, const CobbaRfTxTargetStamp *b)
{
    return a && b && a->valid && b->valid &&
           a->channel_type == b->channel_type && a->tn == b->tn &&
           a->subslot == b->subslot && a->tsc == b->tsc &&
           a->bsic == b->bsic && a->logical_channel == b->logical_channel &&
           a->arfcn == b->arfcn &&
           a->serving_generation == b->serving_generation &&
           a->serving_config_epoch == b->serving_config_epoch &&
           a->native_config_epoch == b->native_config_epoch &&
           a->source_seq == b->source_seq &&
           a->transaction_seq == b->transaction_seq;
}

/* P03 polls are frequent and must not turn a stale target observation into a
 * ledger rejection.  rf_traffic_assignment_match() is the producer/consumer
 * admission helper and increments pub.rejected on failure; this read-only
 * copy is the peripheral arm predicate. */
static int rf_capture_target_assignment_match(
    const GsmBtsTrafficAssignmentState *s,
    const GsmBtsRxAssignment *serving, uint32_t bts_epoch,
    uint8_t logical_channel, uint8_t channel_type, uint8_t tn,
    uint16_t arfcn, uint32_t native_config_epoch,
    GsmBtsRxAssignment *out)
{
    if (!s || !serving || !out || !s->pub.pending ||
        !s->pub.physically_delivered ||
        !serving->valid || !serving->locked || !serving->config_frozen ||
        s->pub.cfg_epoch == 0u || s->pub.cfg_epoch != bts_epoch ||
        s->pub.cfg_epoch != serving->config_epoch ||
        s->pub.serving_assignment_generation != serving->generation ||
        s->pub.serving_native_config_epoch !=
            serving->native_config_epoch ||
        logical_channel != s->pub.logical_channel ||
        channel_type != s->pub.channel_type || tn != s->pub.tn ||
        arfcn != s->pub.arfcn || s->target.channel_type != channel_type ||
        s->pub.bsic != s->target.bsic ||
        s->pub.subslot != s->target.subslot ||
        s->pub.tsc != s->target.tsc ||
        s->target.tn != tn || s->target.arfcn != arfcn)
        return 0;
    *out = s->target;
    out->generation = 0u;
    out->native_config_epoch = native_config_epoch;
    return 1;
}

static int rf_capture_target_identity_valid(
    const GsmBtsState *bts, const CobbaRadio *radio)
{
    const GsmBtsRxAssignment *serving;
    const CobbaRfTxTargetStamp *stamp;
    GsmBtsRxAssignment target;

    if (!bts || !radio)
        return 0;
    serving = &radio->rx_assignment;
    stamp = &radio->target.lanes.target;
    if (radio->p1_stream.target_generation_announced !=
            RF_CAPTURE_TARGET_LINK_ESTABLISHED ||
        !rf_capture_target_stamp_equal(stamp,
                                        &radio->p1_stream.target_stamp) ||
        !serving->valid || !serving->locked || !serving->config_frozen ||
        serving->channel_type == 1u || !serving->generation ||
        serving->generation != bts->assignment_generation ||
        serving->config_epoch == 0u || serving->config_epoch != bts->epoch ||
        !bts->traffic_assignment.target_generation ||
        bts->traffic_assignment.target_generation !=
            bts->traffic_assignment.last_target_generation ||
        bts->traffic_assignment.pub.source_seq != stamp->source_seq ||
        stamp->channel_type != 1u || stamp->subslot != 0u ||
        stamp->tn >= 8u || stamp->tsc >= 8u || stamp->arfcn == 0u ||
        stamp->arfcn > 1023u || stamp->bsic >= 64u ||
        stamp->logical_channel != (uint8_t)(0xc0u | stamp->tn) ||
        stamp->serving_generation != serving->generation ||
        stamp->serving_config_epoch != serving->config_epoch ||
        stamp->native_config_epoch != serving->native_config_epoch ||
        !stamp->source_seq || !stamp->transaction_seq)
        return 0;
    memset(&target, 0, sizeof target);
    if (!rf_capture_target_assignment_match(
            &bts->traffic_assignment, serving, bts->epoch,
            stamp->logical_channel, stamp->channel_type, stamp->tn,
            stamp->arfcn, stamp->native_config_epoch, &target))
        return 0;
    return target.valid && target.locked && target.config_frozen &&
           target.config_epoch == stamp->serving_config_epoch &&
           target.native_config_epoch == stamp->native_config_epoch &&
           target.channel_type == stamp->channel_type &&
           target.tn == stamp->tn && target.subslot == stamp->subslot &&
           target.tsc == stamp->tsc && target.arfcn == stamp->arfcn &&
           target.bsic == stamp->bsic &&
           target.source_seq == stamp->source_seq &&
           target.transaction_seq == stamp->transaction_seq;
}

/* Arm the already latched physical image for a target TCH/F tuple.  The
 * image is keyed by the serving carrier/TN, while the target stamp supplies
 * the distinct FACCH demodulation identity.  Deliberately avoid the normal
 * assignment-tuple guard: it would reject the still-live SDCCH channel type.
 */
static int rf_capture_target_arm(
    GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset,
    int bts_locked)
{
    const GsmBtsRxAssignment *serving;
    const CobbaRfTxTargetStamp *stamp;

    if (!bts || !radio || !handset)
        return 0;
    /* Match the ordinary arm's one-shot failure behavior.  A failed target
     * poll must not leave an earlier setup visible to the P27 consumer. */
    radio->capture_setup_pending = 0;
    if (!rf_capture_target_identity_valid(bts, radio))
        return 0;
    serving = &radio->rx_assignment;
    stamp = &radio->target.lanes.target;
    if (!radio->capture_token_valid || !radio->capture_valid ||
        radio->capture_active || radio->capture_count < 64u ||
        radio->capture_token_config_epoch != bts->epoch ||
        radio->capture_token_assignment_generation != serving->generation ||
        radio->capture_token_native_config_epoch == 0u ||
        radio->capture_token_native_config_epoch !=
            radio->native_channel.generation ||
        radio->capture_token_channel_type != serving->channel_type ||
        radio->capture_token_arfcn != stamp->arfcn ||
        radio->capture_token_bsic != stamp->bsic ||
        radio->capture_token_tn != stamp->tn ||
        radio->capture_token_subslot != stamp->subslot ||
        radio->capture_token_tsc != stamp->tsc ||
        handset->synth_arfcn != stamp->arfcn || !bts_locked)
        return 0;
    /* Same re-arm guard as the ordinary path: a duplicate P04 re-latch of
     * an already-armed image must not start a second readout transaction. */
    if (rf_armed_image_duplicate(radio))
        return 0;
    rf_armed_image_record(radio);
    radio->capture_token_valid = 0;
    radio->capture_setup_arm_generation = handset->fifo_block_generation;
    radio->capture_setup_pending = 1;
    return 1;
}

/* Present the completed assigned slot bank owned by the P04/P03 transaction.
 *
 * An early P04 already had to carry the assigned slot from the preceding air
 * frame, so its current finite image is the completed receiver bank.  A late
 * P04 publishes the next image while the immediately preceding bank remains
 * the completed P03 consumer image.  The choice is made solely from the
 * assigned-slot completion edge captured by P04; the caller cannot see or
 * supply an air frame, BTS cursor, descriptor, DSP PC, or result payload. */
int cobba_rf_latched_capture_setup_arm_completed_frame(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    if (rf_capture_target_arm(&rf->bts, &rf->radio, &rf->handset,
                              rf->bts_locked))
        return 1;
    if (!rf->radio.rx_assignment.valid ||
        !rf->radio.capture_token_assignment_generation ||
        strcmp(rf_capture_token_assignment_reason(&rf->bts,
                                                 &rf->radio,
                                                 &rf->handset), "ok") != 0)
        return 0;
    if (rf->radio.capture_pipeline_on &&
        rf->radio.rx_assignment.channel_type >= 8u &&
        rf->radio.rx_assignment.channel_type <= 15u &&
        rf->radio.rx_assignment.subslot < 8u) {
        uint32_t publication_epoch = rf->radio.capture_epoch;
        unsigned start = rf_sdcch8_start_mod51[
            rf->radio.rx_assignment.subslot];
        int current_starts =
            rf->radio.capture_block_phase.current_valid &&
            rf->radio.capture_block_phase.current_epoch == publication_epoch &&
            rf->radio.capture_block_phase.current_mod51 == start;
        int previous_starts =
            rf->radio.capture_previous.valid &&
            rf->radio.capture_block_phase.previous_valid &&
            rf->radio.capture_block_phase.previous_epoch ==
                rf->radio.capture_previous.epoch &&
            rf->radio.capture_block_phase.previous_mod51 == start;
        int new_block =
            !rf->radio.capture_block_phase.block_active ||
            rf->radio.capture_block_phase.block_assignment_generation !=
                rf->radio.rx_assignment.generation ||
            !rf->radio.capture_block_phase.block_last_publication_epoch ||
            rf->radio.capture_block_phase.block_last_publication_epoch + 1u !=
                publication_epoch ||
            rf->radio.capture_block_phase.block_index >= 4u;

        if (new_block) {
            /* Exactly one physical bank must own the first burst.  Ambiguous
             * or absent phase is an incomplete timer transaction. */
            if (current_starts == previous_starts) {
                rf_capture_block_transaction_reset(&rf->radio);
                return 0;
            }
            rf->radio.capture_block_phase.block_use_current =
                current_starts ? 1u : 0u;
            rf->radio.capture_block_phase.block_assignment_generation =
                rf->radio.rx_assignment.generation;
            rf->radio.capture_block_phase.block_index = 0u;
            rf->radio.capture_block_phase.block_active = 1u;
        }
        {
            uint8_t selected_valid =
                rf->radio.capture_block_phase.block_use_current
                    ? rf->radio.capture_block_phase.current_valid
                    : rf->radio.capture_block_phase.previous_valid;
            uint32_t selected_epoch =
                rf->radio.capture_block_phase.block_use_current
                    ? rf->radio.capture_block_phase.current_epoch
                    : rf->radio.capture_block_phase.previous_epoch;
            uint8_t selected_mod51 =
                rf->radio.capture_block_phase.block_use_current
                    ? rf->radio.capture_block_phase.current_mod51
                    : rf->radio.capture_block_phase.previous_mod51;
            uint32_t image_epoch =
                rf->radio.capture_block_phase.block_use_current
                    ? rf->radio.capture_epoch : rf->radio.capture_previous.epoch;
            unsigned expected = (start +
                rf->radio.capture_block_phase.block_index) % 51u;
            if (!selected_valid || selected_epoch != image_epoch ||
                selected_mod51 != expected) {
                rf_capture_block_transaction_reset(&rf->radio);
                return 0;
            }
        }
        {
            CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);

            int armed = rf->radio.capture_block_phase.block_use_current
                      ? cobba_rf_latched_capture_setup_arm(&cobba_owner)
                      : cobba_rf_latched_capture_setup_arm_previous(&cobba_owner);
            if (!armed) {
                rf_capture_block_transaction_reset(&rf->radio);
                return 0;
            }
        }
        rf->radio.capture_block_phase.block_last_publication_epoch =
            publication_epoch;
        ++rf->radio.capture_block_phase.block_index;
        return 1;
    }
    if (rf->radio.rx_assignment.channel_type == 1u) {
        /* TCH/F has one P03 readout per serviced traffic frame.  It consumes
         * the image just published by that frame's P04 edge.  A reserved
         * mod-26 frame has no P03 consumer; its current image is therefore
         * superseded by the next P04 rather than becoming a delayed FACCH
         * burst.  SDCCH/8 remains the distinct four-edge phase transaction
         * above. */
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
        return cobba_rf_latched_capture_setup_arm(&cobba_owner2);
    }
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(rf);

    return rf->radio.capture_assigned_slot_carried
             ? cobba_rf_latched_capture_setup_arm(&cobba_owner3)
             : cobba_rf_latched_capture_setup_arm_previous(&cobba_owner3);
}

void cobba_rf_latched_capture_setup_invalidate(CobbaRfState *rf) {
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    rf->radio.capture_setup_pending = 0;
    rf->radio.capture_setup_arm_generation = 0;
    rf->radio.capture_token_valid = 0;
}

/* The native mode-2 seam first selects capture offset 32, then consumes one
 * 32-word setup block before the 19-block decoder window.  This diagnostic
 * advances the finite peripheral cursor by that setup block, giving the
 * equivalent effective offset 64 without touching RF time or FIFO timing.
 * It is intentionally a separate opt-in operation; the default readout path
 * remains exactly the historical offset-32 contract. */
int cobba_rf_latched_capture_setup_discard(CobbaRfOwner *o, unsigned words) {
    CobbaRfState *rf = o->state;
    if (!words)
        return 0;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    /* The native mode-2 edge can clock the 32-word setup block and the first
     * consumer block before the first p27 read reaches this bridge.  Those
     * are the two permitted producer generations after a clean arm.  A
     * producer before arm is still rejected above, and anything beyond this
     * finite setup transfer fails closed. */
    uint32_t arm_generation = rf->radio.capture_setup_arm_generation;
    uint32_t producer_generation = rf->handset.fifo_block_generation;
    if (!rf->radio.capture_setup_pending || !rf->radio.capture_active ||
        rf->radio.capture_cursor >= rf->radio.capture_count ||
        !rf->radio.capture_token_assignment_generation ||
        producer_generation < arm_generation ||
        strcmp(rf_capture_token_assignment_reason(&rf->bts,
                                                 &rf->radio,
                                                 &rf->handset), "ok") != 0) {
        rf->radio.capture_setup_pending = 0;
        rf->radio.capture_setup_arm_generation = 0;
        return 0;
    }
    if (words > rf->radio.capture_count - rf->radio.capture_cursor) {
        rf->radio.capture_setup_pending = 0;
        rf->radio.capture_setup_arm_generation = 0;
        return 0;
    }
    rf->radio.capture_cursor += words;
    rf->radio.capture_setup_pending = 0;
    rf->radio.capture_setup_arm_generation = 0;
    return 1;
}

int cobba_rf_diagnostic_window_pending(CobbaRfOwner *o)
{
    return o && o->handset && o->handset->fifo_count != 0u &&
        o->handset->fifo_diagnostic_provider[o->handset->fifo_head] != 0u;
}

int cobba_rf_diagnostic_queue_status(const CobbaRfOwner *o,
    CobbaRfDiagnosticQueueStatus *out)
{
    unsigned head;
    if (!out)
        return 0;
    memset(out, 0, sizeof *out);
    if (!o || !o->handset)
        return 0;
    out->owner_identity = o->handset;
    out->count = o->handset->fifo_count;
    out->generation = o->handset->fifo_block_generation;
    if (!out->count)
        return 1;
    head = o->handset->fifo_head;
    out->head_generation = o->handset->fifo_src_block[head];
    out->provider_id = o->handset->fifo_diagnostic_provider[head];
    out->window_id = o->handset->fifo_diagnostic_window[head];
    out->word_offset = o->handset->fifo_diagnostic_offset[head];
    return 1;
}

CobbaRfWindowAdmission cobba_rf_enqueue_diagnostic_window(
    CobbaRfOwner *o, const CobbaRfDiagnosticWindow *window)
{
    CobbaHandset *handset;
    int16_t words[32];
    uint32_t generation;

    if (!o || !o->handset || !window || !window->words ||
        window->count != 32u || !window->provider_id || !window->window_id ||
        (window->first_word & 1u) || window->first_word > UINT64_MAX - 31u ||
        (window->source_arfcn > 1023u && window->source_arfcn != 0xFFFFu) ||
        !window->burst)
        return COBBA_RF_WINDOW_INVALID;
    handset = o->handset;
    if (handset->fifo_count != 0u)
        return COBBA_RF_WINDOW_BUSY;
    if (handset->fifo_block_generation == UINT32_MAX)
        return COBBA_RF_WINDOW_GENERATION_EXHAUSTED;

    /* Copy before modifying state, including when caller storage aliases an
     * old FIFO image. No lazy receiver initialization or air service here. */
    memcpy(words, window->words, sizeof words);
    generation = ++handset->fifo_block_generation;
    handset->fifo_clocked = 1;
    for (unsigned i = 0; i < 32u; ++i) {
        unsigned tail = (handset->fifo_head + i) % RF_FIFO_WORDS;
        handset->fifo[tail] = (uint16_t)words[i];
        handset->fifo_fcch_already_observed[tail] = 0u;
        handset->fifo_src_arfcn[tail] = window->source_arfcn;
        handset->fifo_src_qs[tail] = UINT64_MAX;
        handset->fifo_src_fn[tail] = UINT32_MAX;
        handset->fifo_src_pos[tail] = UINT32_MAX;
        handset->fifo_src_block[tail] = generation;
        handset->fifo_src_capture_epoch[tail] = 0u;
        handset->fifo_src_capture_index[tail] = UINT32_MAX;
        handset->fifo_src_from_capture[tail] = 0u;
        handset->fifo_src_burst[tail] = window->burst;
        handset->fifo_src_lane[tail] = (i & 1u) ? 'Q' : 'I';
        handset->fifo_diagnostic_provider[tail] = window->provider_id;
        handset->fifo_diagnostic_window[tail] = window->window_id;
        handset->fifo_diagnostic_offset[tail] = window->first_word + i;
    }
    handset->fifo_count = 32u;
    return COBBA_RF_WINDOW_OK;
}

void cobba_rf_clock_block(CobbaRfOwner *o, uint16_t cell_arfcn, unsigned words)
{
    cobba_rf_clock_block_at(o, cell_arfcn, words, o->state->bts.clock.qs);
}

void cobba_rf_clock_block_at(CobbaRfOwner *o, uint16_t cell_arfcn,
                             unsigned words, uint64_t end_qs) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    rf->handset.fifo_clocked = 1;
    /* A source-block generation is an observation identifier only.  It lets
     * the consumer ledger distinguish words produced by separate 32-word
     * hardware edges without coupling the FIFO to the bridge's INT0 state. */
    uint32_t source_block = ++rf->handset.fifo_block_generation;
    rf_reentrytrace(&rf->bts, &rf->radio, &rf->handset, &rf->observer, rf->bts_emit_qs, rf->ctsi_sync_pending, rf->ctsi_release_resync, "fifo-block");
    uint64_t cursor_master = end_qs < rf->bts.clock.qs ? end_qs : rf->bts.clock.qs;
    uint64_t cursor_start = cursor_master > (uint64_t)words
                          ? cursor_master - (uint64_t)words : 0u;
    uint64_t cursor_before = rf->bts_emit_qs;
    unsigned served_capture = 0u;
    int serve_window = 0;
    uint32_t serve_fn = 0u;
    if (rf->observer.servetrace_on && rf->radio.acquisition.rpf) {
        serve_fn = (uint32_t)((cursor_master +
                     (uint64_t)rf->bts_phase_qs) /
                     (uint64_t)(unsigned)rf->radio.acquisition.rpf);
        serve_window = serve_fn >= rf->observer.servetrace_lo &&
                       serve_fn <= rf->observer.servetrace_hi;
    }
    unsigned capv_in = rf->radio.capture_valid ? 1u : 0u;
    unsigned capa_in = rf->radio.capture_active ? 1u : 0u;
    unsigned capc_in = rf->radio.capture_cursor;
    unsigned capn_in = rf->radio.capture_count;
    if (rf->bts_on) {
        /* Expose the newest `words` quarter-symbols ending at the current
         * master-cycle position.  A missed edge can advance the emission
         * cursor, but neither a receive arm nor a timer reconciliation may
         * rewind or choose the BTS air phase. */
        uint64_t start = cursor_start;
        int source_contig = rf->observer.source_contig_on && rf->radio.acquisition.sch_capture_armed;
        int anchored = 0;
        if (rf->radio.capture_release_anchor) {
            /* Post-release serve-phase re-anchor.  Hold the source cursor
             * contiguous for the whole armed interval: a master-time reseed
             * would yank the phase back to live air mid-readout — the exact
             * discontinuity this anchor was introduced to remove. */
            source_contig = 1;
            if (rf->radio.capture_valid && rf->radio.capture_first_air_valid &&
                rf->radio.capture_epoch != rf->radio.capture_anchor_epoch) {
                /* A freshly latched p04 image owns the current readout.
                 * Move the synthesized source cursor to the frozen capture
                 * window phase (frame start minus the 8-qs capture lead),
                 * not to live master time, so the blocks served around the
                 * capture readout carry burst-relative words even while the
                 * resident's sub-frame schedule still holds its SDCCH-detour
                 * drift.  This changes no BTS/master time and no FIFO
                 * cadence. */
                uint64_t want = rf->radio.capture_first_air_qs;
                if (want >= (uint64_t)rf->bts_phase_qs) {
                    rf->bts_emit_qs = want - (uint64_t)rf->bts_phase_qs;
                    rf->radio.capture_anchor_epoch = rf->radio.capture_epoch;
                    anchored = 1;
                }
            }
        }
        int reseeded = 0;
        if (!anchored && (!source_contig || !rf->handset.source_seeded) &&
            rf->bts_emit_qs < start) {
            rf->bts_emit_qs = start;
            reseeded = 1;
        }
        /* COBBA's parallel FIFO serializes complete complex samples as I,Q
         * pairs.  When an RX window catches up to the free-running air stream,
         * start at the preceding I component rather than presenting Q as word
         * zero.  This selects the handset's capture word; it does not move the
         * immutable BTS/master timeline.  Even-sized blocks preserve the lane
         * for the rest of the continuous capture. */
        if (reseeded &&
            ((rf->bts_emit_qs + (uint64_t)rf->bts_phase_qs) & 1u) &&
            rf->bts_emit_qs)
            --rf->bts_emit_qs;
        if (source_contig)
            rf->handset.source_seeded = 1;
        rf_refresh_air_cursor(&rf->bts, &rf->radio, rf->bts_on, rf->bts_phase_qs);
    }
    if (rf->observer.fifocursortrace_on &&
        (rf->observer.fifocursortrace_full || rf->observer.fifocursortrace_n < 256u)) {
        fprintf(stderr,
                "[rf] FIFOCURSOR #%u block=%u master_qs=%llu start=%llu "
                "emit_before=%llu emit_after=%llu phase=%u words=%u "
                "rx=%u locked=%u source_seeded=%u\n",
                ++rf->observer.fifocursortrace_n, source_block,
                (unsigned long long)cursor_master,
                (unsigned long long)cursor_start,
                (unsigned long long)cursor_before,
                (unsigned long long)rf->bts_emit_qs,
                rf->bts_phase_qs, words, rf->handset.rx_enabled ? 1u : 0u,
                rf->bts_locked ? 1u : 0u, rf->handset.source_seeded ? 1u : 0u);
    }
    const uint64_t air_now = cursor_master + rf->bts_phase_qs;
    const uint64_t common_advance = rf_capture_common_frame_advance(rf, air_now, words);
    for (unsigned i = 0; i < words; i++) {
        uint64_t src_qs = 0;
        uint32_t src_fn = 0, src_pos = 0;
        uint32_t src_capture_epoch = 0u;
        uint32_t src_capture_index = UINT32_MAX;
        uint16_t src_arfcn = 0xFFFFu;
        char src_burst = '-', src_lane = '-';
        int from_capture;
        if (rf->handset.capture_shifted_drain) {
            from_capture =
                rf->handset.capture_swap.cursor < rf->handset.capture_swap.count;
        } else {
            from_capture = rf->radio.capture_active &&
                           rf->radio.capture_cursor < rf->radio.capture_count;
        }
        if (from_capture) {
            unsigned ci;
            if (rf->handset.capture_shifted_drain) {
                ci = rf->handset.capture_swap.cursor;
                src_capture_epoch = rf->handset.capture_swap.epoch;
                src_capture_index = ci;
                src_qs = rf->handset.capture_swap.src_qs[ci];
                src_fn = rf->handset.capture_swap.src_fn[ci];
                src_pos = rf->handset.capture_swap.src_pos[ci];
                src_burst = rf->handset.capture_swap.src_burst[ci];
                src_lane = rf->handset.capture_swap.src_lane[ci];
            } else {
                ci = rf->radio.capture_cursor;
                src_capture_epoch = rf->radio.capture_epoch;
                src_capture_index = ci;
                src_qs = rf->radio.capture_src_qs[ci];
                src_fn = rf->radio.capture_src_fn[ci];
                src_pos = rf->radio.capture_src_pos[ci];
                src_burst = rf->radio.capture_src_burst[ci];
                src_lane = rf->radio.capture_src_lane[ci];
            }
        } else {
            uint64_t cursor = rf->bts_on
                            ? rf->bts_emit_qs + (uint64_t)rf->bts_phase_qs
                            : (uint64_t)rf->radio.nreads + rf->radio.sync_advance;
            uint64_t rpf = rf->radio.acquisition.rpf ? (uint64_t)(unsigned)rf->radio.acquisition.rpf : 1u;
            src_qs = cursor;
            src_fn = (uint32_t)(cursor / rpf);
            src_pos = (uint32_t)(cursor % rpf);
            src_burst = gsm_ts0_sched(src_fn % 51u);
        }
        const int streaming = from_capture && (rf->handset.capture_shifted_drain
            ? rf->handset.capture_swap.streaming : rf->radio.capture_streaming);
        if (streaming && src_qs >= air_now)
            break;
        uint16_t value;
        if (from_capture) {
            if (rf->handset.capture_shifted_drain) {
                value = rf->handset.capture_swap.words[rf->handset.capture_swap.cursor++];
                served_capture++;
                if (rf->handset.capture_swap.cursor >= rf->handset.capture_swap.count)
                    rf->handset.capture_shifted_drain = 0;
            } else {
                value = rf->radio.capture[rf->radio.capture_cursor++];
                served_capture++;
                if (rf->radio.capture_cursor >= rf->radio.capture_count)
                    rf->radio.capture_active = 0;
            }
        } else {
            src_arfcn = cobba_rf_sample_source_arfcn(o, cell_arfcn);
            value = rf_generate_sample(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg, &rf->bts_locked, &rf->bts_emit_qs, &rf->ctsi_sync_pending, rf->ctsi_release_resync, rf->bts_lock_fn, rf->bts_lock_read, &rf->rf_master_service_dirty, &rf->rf_master_service_qs, &rf->rf_master_service_valid, &rf->transport_seq, &rf->transport_last_seq, &rf->lastch, &rf->phase, &rf->parity, &rf->nlog, cell_arfcn, &src_lane, o->producer_observer);
        }
        if (from_capture && common_advance) {
            src_qs += common_advance;
            src_burst = gsm_ts0_sched(++src_fn % 51u);
        }
        if (from_capture && (common_advance || streaming))
            value = rf_capture_render_word(rf, src_qs, cell_arfcn, &src_lane);
        if (rf->handset.fifo_count == RF_FIFO_WORDS) {
            /* Hardware has no counted backlog once the DSP misses more than
             * the FIFO depth.  Drop the oldest word and retain current air. */
            rf->handset.fifo_head = (rf->handset.fifo_head + 1u) % RF_FIFO_WORDS;
            rf->handset.fifo_count--;
            rf->handset.fifo_dropped++;
        }
        unsigned tail = (rf->handset.fifo_head + rf->handset.fifo_count) % RF_FIFO_WORDS;
        if (dsp54_diag_edge_cobba_producer_word)
            dsp54_diag_edge_cobba_producer_word(
                src_qs, value, src_lane, src_burst,
                from_capture ? 0xFFFFu : src_arfcn, source_block,
                src_capture_epoch, src_capture_index, from_capture,
                rf->handset.fifo_count, rf->handset.fifo_dropped);
        rf->handset.fifo[tail] = value;
        rf->handset.fifo_fcch_already_observed[tail] = 0u;
        rf->handset.fifo_src_arfcn[tail] = from_capture ? 0xFFFFu
                                                        : src_arfcn;
        rf->handset.fifo_src_qs[tail] = src_qs;
        rf->handset.fifo_src_fn[tail] = src_fn;
        rf->handset.fifo_src_pos[tail] = src_pos;
        rf->handset.fifo_src_block[tail] = source_block;
        rf->handset.fifo_src_capture_epoch[tail] = src_capture_epoch;
        rf->handset.fifo_src_capture_index[tail] = src_capture_index;
        rf->handset.fifo_src_from_capture[tail] = from_capture ? 1u : 0u;
        rf->handset.fifo_src_burst[tail] = src_burst;
        rf->handset.fifo_src_lane[tail] = src_lane;
        rf->handset.fifo_diagnostic_provider[tail] = 0u;
        rf->handset.fifo_diagnostic_window[tail] = 0u;
        rf->handset.fifo_diagnostic_offset[tail] = 0u;
        rf->handset.fifo_count++;
    }
    if (serve_window && rf->observer.servetrace_n < 100000u) {
        fprintf(stderr,
                "[rf] SERVETRACE #%u block=%u fn=%u master_qs=%llu start=%llu "
                "emit=%llu->%llu seed=%u cap=%u/%u/%u/%u served=%u rx=%u "
                "fifo=%u ahead=%llu\n",
                ++rf->observer.servetrace_n, source_block, serve_fn,
                (unsigned long long)cursor_master,
                (unsigned long long)cursor_start,
                (unsigned long long)cursor_before,
                (unsigned long long)rf->bts_emit_qs,
                rf->handset.source_seeded ? 1u : 0u,
                capv_in, capa_in, capc_in, capn_in,
                served_capture, rf->handset.rx_enabled ? 1u : 0u,
                rf->handset.fifo_count,
                (unsigned long long)(rf->bts.clock.qs > rf->bts_emit_qs
                    ? rf->bts.clock.qs - rf->bts_emit_qs : 0ull));
    }
}

/* Search-dwell BTS-air service: the dwell FIFO keeps the scan-block carrier
 * tone (receiver view), but the BTS transmits on its independent air clock
 * regardless of where the handset dwells. Run the emission service for the
 * same words and discard the samples, advancing bts_emit_qs and executing
 * the per-frame downlink schedule exactly as cobba_rf_clock_block() would.
 * The FIFO, captures and tuning choreography are untouched: this changes no
 * sample the DSP reads, only keeps the air timeline running underneath. */
void cobba_rf_service_bts_air(CobbaRfOwner *o, uint16_t cell_arfcn, unsigned words)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    int *bts_locked = o->bts_locked;
    uint64_t *bts_emit_qs = o->bts_emit_qs;
    int *ctsi_sync_pending = o->ctsi_sync_pending;
    int ctsi_release_resync = *o->ctsi_release_resync;
    uint32_t bts_lock_fn = *o->bts_lock_fn;
    uint64_t bts_lock_read = *o->bts_lock_read;
    int *master_dirty = o->rf_master_service_dirty;
    uint64_t *master_qs = o->rf_master_service_qs;
    int *master_valid = o->rf_master_service_valid;
    uint32_t *transport_seq = o->transport_seq;
    uint32_t *transport_last_seq = o->transport_last_seq;
    uint32_t *lastch = o->lastch;
    unsigned *phase = o->phase;
    unsigned *parity = o->parity;
    unsigned *nlog = o->nlog;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (*bts_on) {
        /* Same emission-cursor stewardship as cobba_rf_clock_block(): each
         * armed window serves the newest `words` quarter-symbols ending at
         * the master-cycle position. Dwell windows are sparse (elapsed >>
         * 32 across boot/search gaps, reconciled by cobba_rf_skip which
         * never moves this cursor), so without the re-glue the cursor would
         * lag the independent air clock further behind on every window and
         * the served frame schedule would drift off live air. */
        uint64_t cursor_master = bts->clock.qs;
        uint64_t start = cursor_master > (uint64_t)words
                       ? cursor_master - (uint64_t)words : 0u;
        int reseeded = 0;
        if (*bts_emit_qs < start) {
            *bts_emit_qs = start;
            reseeded = 1;
        }
        if (reseeded &&
            ((*bts_emit_qs + (uint64_t)*bts_phase_qs) & 1u) &&
            *bts_emit_qs)
            --*bts_emit_qs;
        rf_refresh_air_cursor(bts, radio, *bts_on, *bts_phase_qs);
    }
    for (unsigned i = 0; i < words; i++)
        (void)rf_generate_sample(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg, bts_locked, bts_emit_qs, ctsi_sync_pending, ctsi_release_resync, bts_lock_fn, bts_lock_read, master_dirty, master_qs, master_valid, transport_seq, transport_last_seq, lastch, phase, parity, nlog, cell_arfcn, NULL, NULL);
}

/* Phase 9.8y: quiet folded from cobba.c. */

void cobba_rf_clock_quiet_block(CobbaRfOwner *o, unsigned words) {
    CobbaRfState *rf = o->state;
    uint32_t source_block;

    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    rf->handset.fifo_clocked = 1;
    source_block = ++rf->handset.fifo_block_generation;
    rf_reentrytrace(&rf->bts, &rf->radio, &rf->handset, &rf->observer, rf->bts_emit_qs, rf->ctsi_sync_pending, rf->ctsi_release_resync, "fifo-quiet-block");
    for (unsigned i = 0; i < words; ++i) {
        unsigned tail;

        if (rf->handset.fifo_count == RF_FIFO_WORDS) {
            rf->handset.fifo_head = (rf->handset.fifo_head + 1u) % RF_FIFO_WORDS;
            --rf->handset.fifo_count;
            ++rf->handset.fifo_dropped;
        }
        tail = (rf->handset.fifo_head + rf->handset.fifo_count) % RF_FIFO_WORDS;
        rf->handset.fifo[tail] = 0u;
        rf->handset.fifo_fcch_already_observed[tail] = 0u;
        rf->handset.fifo_src_arfcn[tail] = 0xFFFFu;
        rf->handset.fifo_src_qs[tail] = 0u;
        rf->handset.fifo_src_fn[tail] = 0u;
        rf->handset.fifo_src_pos[tail] = 0u;
        rf->handset.fifo_src_block[tail] = source_block;
        rf->handset.fifo_src_capture_epoch[tail] = 0u;
        rf->handset.fifo_src_capture_index[tail] = UINT32_MAX;
        rf->handset.fifo_src_from_capture[tail] = 0u;
        rf->handset.fifo_src_burst[tail] = '-';
        rf->handset.fifo_src_lane[tail] = '-';
        rf->handset.fifo_diagnostic_provider[tail] = 0u;
        rf->handset.fifo_diagnostic_window[tail] = 0u;
        rf->handset.fifo_diagnostic_offset[tail] = 0u;
        ++rf->handset.fifo_count;
    }
}

/* Phase 9B-5: vectortrace hash/arm moved from gsm/bts/gsm_bts_ua.c (which
 * cannot take the aggregate state header under gsmpurity) and narrowed to
 * CobbaRfState*. Was 9.8z/9.8y BTS-owned. */
static uint32_t rf_ua_vector_hash_capture(CobbaRfState *rf, unsigned start)
{
    uint32_t h = 2166136261u;
    for (unsigned i = 0; i < 608u; ++i) {
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
        uint16_t w = cobba_rf_capture_peek_word(&cobba_owner, start + i);
        h ^= (uint32_t)(w & 0xffu); h *= 16777619u;
        h ^= (uint32_t)(w >> 8); h *= 16777619u;
    }
    return h;
}

void cobba_rf_ua_vectortrace_arm(CobbaRfOwner *o)
{
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    if (!rf->observer.ua_vectortrace_on)
        return;
    rf->observer.ua_vector_armed = 1;
    rf->observer.ua_vector_token = rf->radio.capture_epoch;
    rf->observer.ua_vector_words = 0;
    rf->observer.ua_vector_hash = 2166136261u;
    rf->observer.ua_vector_block_count = 0;
    rf->observer.ua_vector_block_words = 0;
    rf->observer.ua_vector_block_generation = 0;
    rf->observer.ua_vector_no_data = rf->observer.ua_vector_underrun = 0;
    /* P03 activates at offset 32 and consumes the mode-10 setup block. */
    rf->observer.ua_vector_expected_hash = rf_ua_vector_hash_capture(rf, 64u);
}
