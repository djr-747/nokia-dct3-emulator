#include "mad2/cobba.h"
#include "gsm/l1/gsm_agch.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/radio/radio_ports.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static CobbaRfState g_test_rf_state;

static CobbaRfBtsConfig canonical_bts(void)
{
    CobbaRfBtsConfig cfg;

    memset(&cfg, 0, sizeof cfg);
    cfg.plmn[0] = 0x02;
    cfg.plmn[1] = 0xF8;
    cfg.plmn[2] = 0x10;
    cfg.lac = 1u;
    cfg.cid = 1u;
    cfg.arfcn = 1u;
    cfg.bsic = 5u;
    cfg.ccch_conf = 0u;
    cfg.att = 1u;
    cfg.agch_assignment_valid = 1u;
    cfg.agch_tn = 1u;
    cfg.agch_subslot = 0u;
    cfg.agch_tsc = 5u;
    cfg.agch_arfcn = 1u;
    return cfg;
}

static void install_active_assignment_for_tn(unsigned tn)
{
    uint8_t ia[GSM_AGCH_L2_BYTES];
    GsmBtsRxAssignment *pending;
    GsmBtsRxAssignment assignment;
    uint64_t transaction_seq;
    uint32_t block_fn;

    assert(tn < 8u);
    memset(ia, 0x2Bu, sizeof ia);
    ia[0] = 0x2Du;
    ia[1] = 0x06u;
    ia[2] = 0x3Fu;
    ia[4] = (uint8_t)((8u << 3) | tn);
    ia[5] = (uint8_t)(5u << 5);
    ia[6] = 1u;

    transaction_seq = (uint64_t)g_test_rf_state.bts.assignment_generation + 1u;
    if (!transaction_seq)
        transaction_seq = 1u;
    block_fn = 5000u + (uint32_t)(transaction_seq * 4u);
    memset(&g_test_rf_state.bts.agch, 0,
           sizeof g_test_rf_state.bts.agch);
    g_test_rf_state.bts.agch.seq = transaction_seq;
    g_test_rf_state.bts.agch.source_seq = transaction_seq;
    g_test_rf_state.bts.agch.cfg_epoch = g_test_rf_state.bts.epoch;
    g_test_rf_state.bts.agch.block_fn = block_fn;
    g_test_rf_state.bts.agch.bsic = 5u;
    memcpy(g_test_rf_state.bts.agch.l2, ia, sizeof ia);
    pending = &g_test_rf_state.bts.agch.staged_assignment;
    pending->valid = 1u;
    pending->locked = 1u;
    pending->config_frozen = 1u;
    pending->channel_type = 8u;
    pending->tn = (uint8_t)tn;
    pending->subslot = 0u;
    pending->tsc = 5u;
    pending->arfcn = 1u;
    pending->bsic = 5u;
    pending->config_epoch = g_test_rf_state.bts.epoch;
    pending->source_seq = transaction_seq;
    pending->transaction_seq = transaction_seq;
    pending->block_fn = block_fn;
    pending->delivery_fn = block_fn + 3u;
    g_test_rf_state.bts.agch.staged_valid = 1;
    assert(rf_agch_activate_pending_assignment(&g_test_rf_state.bts,
                                                &g_test_rf_state.radio,
                                                &g_test_rf_state.handset,
                                                &g_test_rf_state.observer) == 1);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner, &assignment) == 1);
    assert(assignment.native_config_epoch == 0u);
    assert(assignment.generation == g_test_rf_state.bts.assignment_generation);
}

static void install_direct_assignment_for_tn(unsigned tn)
{
    GsmBtsRxAssignment assignment;

    assert(tn < 8u);
    install_active_assignment_for_tn(tn);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner, &assignment) == 1);
    assert(assignment.native_config_epoch == 0u);
    g_test_rf_state.handset.synth_arfcn = assignment.arfcn;
}

/* A physically delivered target SABM may select the TCH/F capture bank while
 * the live receiver remains SDCCH.  The target cookie is the only extra
 * authority: an SDCCH phase miss and a stale cookie both fail closed. */
static void test_capture_target_bank_gate(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsRxAssignment serving;
    GsmBtsRxAssignment target;
    GsmBtsTrafficAssignmentState *ledger;
    GsmBtsTrafficAssignmentState saved_ledger;
    CobbaRfTxTargetStamp stamp;
    uint32_t target_generation, native_epoch;
    unsigned rejected_before;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    install_direct_assignment_for_tn(1u);
    serving = g_test_rf_state.radio.rx_assignment;
    native_epoch = g_test_rf_state.radio.native_channel.generation;
    assert(native_epoch != 0u);
    ledger = &g_test_rf_state.bts.traffic_assignment;
    memset(ledger, 0, sizeof *ledger);
    memset(&target, 0, sizeof target);
    target.valid = target.locked = target.config_frozen = 1u;
    target.channel_type = 1u;
    target.tn = serving.tn;
    target.subslot = 0u;
    target.tsc = serving.tsc;
    target.arfcn = serving.arfcn;
    target.bsic = serving.bsic;
    target.config_epoch = serving.config_epoch;
    target.native_config_epoch = serving.native_config_epoch;
    target.source_seq = 0x42u;
    target.transaction_seq = 0x42u;
    ledger->pub.pending = 1u;
    ledger->pub.physically_delivered = 1u;
    ledger->pub.cfg_epoch = serving.config_epoch;
    ledger->pub.serving_assignment_generation = serving.generation;
    ledger->pub.serving_native_config_epoch = serving.native_config_epoch;
    ledger->pub.source_seq = target.source_seq;
    ledger->pub.arfcn = target.arfcn;
    ledger->pub.bsic = target.bsic;
    ledger->pub.channel_type = target.channel_type;
    ledger->pub.tn = target.tn;
    ledger->pub.subslot = target.subslot;
    ledger->pub.tsc = target.tsc;
    ledger->pub.logical_channel = (uint8_t)(0xc0u | target.tn);
    ledger->target = target;
    target_generation = serving.generation + 1u;
    if (!target_generation)
        target_generation = 1u;
    ledger->target_generation = target_generation;
    ledger->last_target_generation = target_generation;

    memset(&stamp, 0, sizeof stamp);
    stamp.valid = 1u;
    stamp.channel_type = target.channel_type;
    stamp.tn = target.tn;
    stamp.subslot = target.subslot;
    stamp.tsc = target.tsc;
    stamp.bsic = target.bsic;
    stamp.logical_channel = ledger->pub.logical_channel;
    stamp.arfcn = target.arfcn;
    stamp.serving_generation = serving.generation;
    stamp.serving_config_epoch = serving.config_epoch;
    stamp.native_config_epoch = target.native_config_epoch;
    stamp.source_seq = target.source_seq;
    stamp.transaction_seq = target.transaction_seq;
    g_test_rf_state.radio.target.lanes.target = stamp;
    g_test_rf_state.radio.p1_stream.target_stamp = stamp;
    g_test_rf_state.radio.p1_stream.target_generation_announced = 3u;

    g_test_rf_state.radio.capture_valid = 1;
    g_test_rf_state.radio.capture_active = 0;
    g_test_rf_state.radio.capture_count = 672u;
    g_test_rf_state.radio.capture_epoch = 1134u;
    g_test_rf_state.radio.capture_token_valid = 1;
    g_test_rf_state.radio.capture_token_config_epoch = serving.config_epoch;
    g_test_rf_state.radio.capture_token_assignment_generation =
        serving.generation;
    g_test_rf_state.radio.capture_token_native_config_epoch =
        native_epoch;
    g_test_rf_state.radio.capture_token_arfcn = target.arfcn;
    g_test_rf_state.radio.capture_token_channel_type = serving.channel_type;
    g_test_rf_state.radio.capture_token_bsic = target.bsic;
    g_test_rf_state.radio.capture_token_tn = target.tn;
    g_test_rf_state.radio.capture_token_subslot = target.subslot;
    g_test_rf_state.radio.capture_token_tsc = target.tsc;
    g_test_rf_state.radio.capture_block_phase.current_valid = 1u;
    g_test_rf_state.radio.capture_block_phase.current_epoch = 1134u;
    g_test_rf_state.radio.capture_block_phase.current_mod51 = 50u;
    g_test_rf_state.radio.capture_block_phase.previous_valid = 1u;
    g_test_rf_state.radio.capture_block_phase.previous_epoch = 1133u;
    g_test_rf_state.radio.capture_block_phase.previous_mod51 = 49u;
    g_test_rf_state.radio.capture_previous.valid = 1;
    g_test_rf_state.radio.capture_previous.epoch = 1133u;

    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm_completed_frame(&cobba_owner4) == 1);
    assert(g_test_rf_state.radio.capture_setup_pending);
    assert(!memcmp(&g_test_rf_state.radio.rx_assignment, &serving,
                   sizeof serving));
    rejected_before = ledger->pub.rejected;

    /* The same phase-50/49 image remains invalid for the old SDCCH arm. */
    g_test_rf_state.radio.capture_setup_pending = 0;
    g_test_rf_state.radio.capture_token_valid = 1;
    /* Exercise the legacy path explicitly: with no target-link admission,
     * the live SDCCH phase-50/49 pair must still reject. */
    g_test_rf_state.radio.p1_stream.target_generation_announced = 0u;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm_completed_frame(&cobba_owner5) == 0);
    g_test_rf_state.radio.p1_stream.target_generation_announced = 3u;

    /* A stale P1 stamp cannot revive the target bank after invalidation. */
    g_test_rf_state.radio.capture_setup_pending = 0;
    g_test_rf_state.radio.capture_token_valid = 1;
    ++g_test_rf_state.radio.p1_stream.target_stamp.source_seq;
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm_completed_frame(&cobba_owner6) == 0);
    assert(ledger->pub.rejected == rejected_before);
    assert(!g_test_rf_state.radio.capture_setup_pending);
    g_test_rf_state.radio.p1_stream.target_stamp = stamp;

    /* A tuple mismatch inside the still-pending ledger is also a pure poll;
     * only the later producer admission path owns reject accounting. */
    g_test_rf_state.radio.capture_setup_pending = 1;
    g_test_rf_state.radio.capture_token_valid = 1;
    ledger->pub.tn ^= 1u;
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm_completed_frame(&cobba_owner7) == 0);
    assert(ledger->pub.rejected == rejected_before);
    assert(!g_test_rf_state.radio.capture_setup_pending);
    ledger->pub.tn = target.tn;

    /* Every duplicated public tuple field must remain paired with the
     * immutable target assignment, even though the legacy matcher only needs
     * logical-channel/TN/ARFCN to select its producer record. */
    g_test_rf_state.radio.capture_setup_pending = 1;
    g_test_rf_state.radio.capture_token_valid = 1;
    ledger->pub.bsic ^= 1u;
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm_completed_frame(&cobba_owner8) == 0);
    assert(ledger->pub.rejected == rejected_before);
    assert(!g_test_rf_state.radio.capture_setup_pending);
    ledger->pub.bsic = target.bsic;

    g_test_rf_state.radio.capture_setup_pending = 1;
    g_test_rf_state.radio.capture_token_valid = 1;
    ledger->pub.subslot ^= 1u;
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm_completed_frame(&cobba_owner9) == 0);
    assert(ledger->pub.rejected == rejected_before);
    assert(!g_test_rf_state.radio.capture_setup_pending);
    ledger->pub.subslot = target.subslot;

    g_test_rf_state.radio.capture_setup_pending = 1;
    g_test_rf_state.radio.capture_token_valid = 1;
    ledger->pub.tsc ^= 1u;
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm_completed_frame(&cobba_owner10) == 0);
    assert(ledger->pub.rejected == rejected_before);
    assert(!g_test_rf_state.radio.capture_setup_pending);
    ledger->pub.tsc = target.tsc;

    /* The image token must belong to the current native channel epoch and
     * retain the serving SDCCH channel type. */
    g_test_rf_state.radio.capture_setup_pending = 1;
    g_test_rf_state.radio.capture_token_valid = 1;
    g_test_rf_state.radio.capture_token_channel_type = stamp.channel_type;
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm_completed_frame(&cobba_owner11) == 0);
    assert(ledger->pub.rejected == rejected_before);
    assert(!g_test_rf_state.radio.capture_setup_pending);
    g_test_rf_state.radio.capture_token_channel_type = serving.channel_type;
    g_test_rf_state.radio.capture_setup_pending = 1;
    g_test_rf_state.radio.capture_token_valid = 1;
    g_test_rf_state.radio.capture_token_native_config_epoch = native_epoch + 1u;
    if (!g_test_rf_state.radio.capture_token_native_config_epoch)
        g_test_rf_state.radio.capture_token_native_config_epoch = 1u;
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm_completed_frame(&cobba_owner12) == 0);
    assert(ledger->pub.rejected == rejected_before);
    assert(!g_test_rf_state.radio.capture_setup_pending);

    /* Invalidation clears the target ledger itself; an old stamp must not
     * leave a setup pending or increment reject accounting. */
    g_test_rf_state.radio.capture_token_native_config_epoch = native_epoch;
    g_test_rf_state.radio.capture_setup_pending = 1;
    g_test_rf_state.radio.capture_token_valid = 1;
    saved_ledger = *ledger;
    rf_traffic_assignment_invalidate(ledger);
    assert(ledger->target_generation == 0u);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm_completed_frame(&cobba_owner13) == 0);
    assert(ledger->pub.rejected == rejected_before);
    assert(!g_test_rf_state.radio.capture_setup_pending);
    /* The port-derived serving assignment has no MDI/native epoch.  The
     * physically admitted TCH target must still promote after exact AC. */
    *ledger = saved_ledger;
    assert(serving.native_config_epoch == 0u && stamp.native_config_epoch == 0u);
    assert(cobba_rf_bts_rx_assignment_target_valid(
        &g_test_rf_state.bts, &g_test_rf_state.radio, &stamp, target_generation));
    stamp.transaction_seq++;
    assert(!cobba_rf_bts_rx_assignment_target_valid(
        &g_test_rf_state.bts, &g_test_rf_state.radio, &stamp, target_generation));
    stamp.transaction_seq--;
    assert(g_test_rf_state.radio.rx_assignment.generation == serving.generation);
    CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_promote_target(&cobba_owner14,
               &stamp, target_generation) == 1);
    assert(g_test_rf_state.radio.rx_assignment.channel_type == 1u &&
           g_test_rf_state.radio.rx_assignment.generation == target_generation);
    CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner15);
}

/* Stale-unread previous banks retire at publish while the receiver has no
 * assignment: the DSP slot ISR counts one new bank per completion, so a
 * retained-but-unconsumable previous bank would double-count one air frame
 * (leg-4 MO-SMS ran one FN ahead from the teardown transition on).  Valid
 * assignments, swapped delayed handoffs and in-flight drains keep history. */
static void test_stale_previous_retire_gate(void)
{
    CobbaRadio *radio = &g_test_rf_state.radio;

    memset(&radio->capture_previous, 0, sizeof radio->capture_previous);
    memset(&radio->capture_block_phase, 0, sizeof radio->capture_block_phase);
    radio->capture_active = 0;
    radio->capture_cursor = 0u;
    radio->capture_count = 0u;
    radio->capture_pipeline_swapped = 0;
    radio->rx_assignment.valid = 0u;

    /* Nothing retained: not stale. */
    assert(!cobba_rf_previous_stale_unread(radio));

    /* Idle, unassigned, previous flagged new: stale. */
    radio->capture_previous.valid = 1;
    radio->capture_previous.epoch = 41u;
    radio->capture_previous.count = 672u;
    radio->capture_block_phase.previous_valid = 1u;
    radio->capture_block_phase.previous_epoch = 41u;
    radio->capture_block_phase.previous_mod51 = 7u;
    assert(cobba_rf_previous_stale_unread(radio));

    /* A valid assignment can still consume it: keep. */
    radio->rx_assignment.valid = 1u;
    assert(!cobba_rf_previous_stale_unread(radio));
    radio->rx_assignment.valid = 0u;
    assert(cobba_rf_previous_stale_unread(radio));

    /* A swapped delayed handoff owns it: keep. */
    radio->capture_pipeline_swapped = 1;
    assert(!cobba_rf_previous_stale_unread(radio));
    radio->capture_pipeline_swapped = 0;

    /* An in-flight drain owns the images: keep. */
    radio->capture_active = 1;
    radio->capture_cursor = 0u;
    radio->capture_count = 672u;
    assert(!cobba_rf_previous_stale_unread(radio));
    radio->capture_active = 0;

    /* Retire drops the bank and its block-phase shadow only. */
    assert(cobba_rf_previous_stale_unread(radio));
    cobba_rf_retire_previous(radio);
    assert(!cobba_rf_previous_stale_unread(radio));
    assert(radio->capture_previous.valid == 0);
    assert(radio->capture_previous.epoch == 0u);
    assert(radio->capture_block_phase.previous_valid == 0u);
    assert(radio->capture_block_phase.previous_epoch == 0u);
    assert(radio->capture_block_phase.previous_mod51 == 0u);
}

int main(void)
{
    cobba_rf_state_init(&g_test_rf_state);
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_BTS_PHASE", "17", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    setenv("DSP54_RF_FIFOPROV", "1", 1);
    setenv("DSP54_RF_UA_TRACE", "1", 1);
    setenv("DSP54_RF_CAPTURE_P03_PIPELINE", "1", 1);
    test_capture_target_bank_gate();
    puts("cobba_target_arm: target TCH/F arm preserves SDCCH PASS");
    test_stale_previous_retire_gate();
    puts("cobba_target_arm: stale-unread previous retires only when unassigned and idle");
    return 0;
}
