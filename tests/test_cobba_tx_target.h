#ifndef TEST_COBBA_TX_TARGET_H
#define TEST_COBBA_TX_TARGET_H

static void install_delivered_tch_target(void)
{
    GsmBtsRxAssignment serving = g_test_rf_state.radio.rx_assignment;
    GsmBtsRxAssignment target;
    GsmBtsTrafficAssignmentState *ledger =
        &g_test_rf_state.bts.traffic_assignment;

    memset(&target, 0, sizeof target);
    target.valid = 1u;
    target.locked = 1u;
    target.config_frozen = 1u;
    target.config_epoch = serving.config_epoch;
    target.channel_type = 1u;
    target.tn = 1u;
    target.subslot = 0u;
    target.tsc = 5u;
    target.arfcn = serving.arfcn;
    target.bsic = serving.bsic;
    target.source_seq = 0x42u;
    target.transaction_seq = target.source_seq;

    memset(ledger, 0, sizeof *ledger);
    ledger->pub.pending = 1u;
    ledger->pub.physically_delivered = 1u;
    ledger->pub.source_seq = target.source_seq;
    ledger->pub.cfg_epoch = serving.config_epoch;
    ledger->pub.serving_assignment_generation = serving.generation;
    ledger->pub.serving_native_config_epoch = serving.native_config_epoch;
    ledger->pub.channel_type = target.channel_type;
    ledger->pub.tn = target.tn;
    ledger->pub.subslot = target.subslot;
    ledger->pub.tsc = target.tsc;
    ledger->pub.arfcn = target.arfcn;
    ledger->pub.bsic = target.bsic;
    ledger->pub.logical_channel = 0xC1u;
    ledger->target = target;
}

static int pop_target_p1_event(CobbaRfP1Event *event)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    return cobba_rf_p1_stream_pop(&cobba_owner, event);
}

static void submit_target_facch(const uint8_t l2[GSM_UL_L2_BYTES],
                                unsigned base_fn, uint16_t current[8])
{
    static const unsigned lane_offset[8] =
        { 0u, 1u, 3u, 4u, 6u, 7u, 9u, 10u };
    uint8_t coded[8][GSM_FACCH_BURST_BITS];
    CobbaRfTxReceiverState receiver;
    CobbaRfTxTiming timing;
    uint64_t deadline;

    gsm_facch_encode(l2, coded);
    receiver = assigned_receiver_at(0u);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    for (unsigned lane = 0u; lane < 8u; ++lane) {
        uint64_t now = (uint64_t)(base_fn + lane_offset[lane]) *
                       5000u * 12u;
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner, now, NULL);
        publish_control_bits(current, coded[lane],
                             lane < 4u ? 0x0400u : 0x0200u);
        timing = timing_at(now);
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner2, &timing);
        receiver.master_cycle = now;
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bts_receive_service(&cobba_owner3, &timing, &receiver);
    }
    deadline = g_test_rf_state.radio.target.scheduler.last_deadline;
    assert(deadline != 0u);
    timing = timing_at(deadline + 592u * 12u + 1u);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner4, &timing);
    receiver.master_cycle = timing.now_cycle;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner5, &timing, &receiver);
    assert(g_test_rf_state.radio.target.scheduler.count == 0u);
}

static void target_sabm_l2(uint8_t l2[GSM_UL_L2_BYTES])
{
    memset(l2, 0x2Bu, GSM_UL_L2_BYTES);
    l2[0] = 0x01u;
    l2[1] = 0x3Fu;
    l2[2] = 0x01u;
}

static void target_assignment_complete_l2(uint8_t l2[GSM_UL_L2_BYTES])
{
    memset(l2, 0x2Bu, GSM_UL_L2_BYTES);
    l2[0] = 0x01u;
    l2[1] = 0x00u;
    l2[2] = 0x0Du;
    l2[3] = 0x06u;
    l2[4] = 0x29u;
    l2[5] = 0x00u;
}

static void test_pending_tch_facch_preserves_sdcch_stream(void)
{
    CobbaRfTxLaneRecord target_record;
    CobbaRfTxLaneRecord first_target_record;
    CobbaRfTxLaneRecord old_record;
    CobbaRfTxTiming timing;
    uint16_t current[8] = {0};

    configure_sdcch8_receiver(0u, 5u);
    install_delivered_tch_target();
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    publish_facch_lane(current, 0u, 0x0400u);
    assert(cobba_rf_tx_target_lanes_pop(&g_test_rf_state.radio,
                                        &g_test_rf_state.observer,
                                        &target_record) == 1);
    assert(target_record.stream == 1u && target_record.lane == 0u &&
           target_record.steal_mask == 2u && target_record.target.valid &&
           target_record.target.source_seq == 0x42u);
    first_target_record = target_record;
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio,
                                 &g_test_rf_state.observer,
                                 &old_record) == 0);

    publish_lane(current, 0u);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio,
                                 &g_test_rf_state.observer,
                                 &old_record) == 1);
    assert(old_record.stream == 0u && old_record.lane == 0u &&
           old_record.steal_mask == 3u);

    for (unsigned lane = 1u; lane < 8u; ++lane) {
        uint16_t steal = lane < 4u ? 0x0400u : 0x0200u;
        publish_facch_lane(current, lane, steal);
        assert(cobba_rf_tx_target_lanes_pop(&g_test_rf_state.radio,
                                            &g_test_rf_state.observer,
                                            &target_record) == 1);
        assert(target_record.stream == 1u && target_record.lane == lane &&
               target_record.target.source_seq == 0x42u);
    }
    assert(cobba_rf_tx_target_lanes_ready(&g_test_rf_state.radio) == 0);

    timing = timing_at(0u);
    assert(rf_tx_schedule_record(&g_test_rf_state.bts,
                                 &g_test_rf_state.radio,
                                 &g_test_rf_state.observer,
                                 &first_target_record, &timing) == 1);
    assert(rf_tx_target_scheduler_pending(&g_test_rf_state.radio) == 1);

    rf_traffic_assignment_invalidate(
        &g_test_rf_state.bts.traffic_assignment);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    assert(cobba_rf_tx_target_lanes_ready(&g_test_rf_state.radio) == 0);
}

static void test_pending_tch_facch_service_drains_both_streams(void)
{
    CobbaRfTxTiming timing;
    uint16_t current[8] = {0};
    uint64_t deadline;

    configure_sdcch8_receiver(0u, 5u);
    install_delivered_tch_target();
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    publish_facch_lane(current, 0u, 0x0400u);
    publish_lane(current, 0u);
    assert(cobba_rf_tx_target_lanes_ready(&g_test_rf_state.radio) == 1);
    assert(cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL) == 1);

    timing = timing_at(0u);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner, &timing);
    assert(cobba_rf_tx_target_lanes_ready(&g_test_rf_state.radio) == 0);
    assert(cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL) == 0);
    assert(g_test_rf_state.radio.scheduler.count == 1u);
    assert(g_test_rf_state.radio.target.scheduler.count == 1u);

    deadline = g_test_rf_state.radio.scheduler.pending[0].deadline_cycle;
    if (g_test_rf_state.radio.target.scheduler.pending[0].deadline_cycle >
        deadline)
        deadline = g_test_rf_state.radio.target.scheduler.pending[0].deadline_cycle;

    rf_traffic_assignment_invalidate(
        &g_test_rf_state.bts.traffic_assignment);
    timing = timing_at(deadline + 592u * 12u + 1u);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner2, &timing);
    assert(g_test_rf_state.radio.scheduler.count == 0u);
    assert(g_test_rf_state.radio.target.scheduler.count == 0u);
    assert(g_test_rf_state.radio.air_count == 1u);
}

static void test_pending_tch_facch_rewind_clears_target(void)
{
    CobbaRfTxTiming timing;
    uint16_t current[8] = {0};

    configure_sdcch8_receiver(0u, 5u);
    install_delivered_tch_target();
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    publish_facch_lane(current, 0u, 0x0400u);
    publish_lane(current, 0u);
    timing = timing_at(1u);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner, &timing);
    assert(g_test_rf_state.radio.scheduler.count == 1u);
    assert(g_test_rf_state.radio.target.scheduler.count == 1u);

    /* A handset clock rewind drops both deadline queues and the target
     * collector before a later tick can replay the stamped candidate. */
    timing = timing_at(0u);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner2, &timing);
    assert(g_test_rf_state.radio.scheduler.count == 0u);
    assert(g_test_rf_state.radio.target.scheduler.count == 0u);
    assert(g_test_rf_state.radio.target.scheduler.have_timing == 0u);
    assert(cobba_rf_tx_target_lanes_ready(&g_test_rf_state.radio) == 0);
    assert(g_test_rf_state.radio.air_count == 0u);
}

static void test_pending_tch_target_stats_and_bridge_reset(void)
{
    CobbaRfTxTiming timing;
    CobbaRfTxBridgeStats legacy_before;
    uint16_t current[8] = {0};
    uint64_t deadline;

    configure_sdcch8_receiver(0u, 5u);
    install_delivered_tch_target();
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    publish_facch_lane(current, 0u, 0x0400u);
    publish_lane(current, 0u);
    timing = timing_at(0u);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner, &timing);
    assert(g_test_rf_state.radio.scheduler.count == 1u);
    assert(g_test_rf_state.radio.target.scheduler.count == 1u);
    legacy_before = g_test_rf_state.radio.scheduler.stats;
    deadline = g_test_rf_state.radio.scheduler.pending[0].deadline_cycle;
    if (g_test_rf_state.radio.target.scheduler.pending[0].deadline_cycle >
        deadline)
        deadline = g_test_rf_state.radio.target.scheduler.pending[0].deadline_cycle;
    timing = timing_at(deadline + 592u * 12u + 1u);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner2, &timing);
    assert(g_test_rf_state.radio.air_count == 2u);
    assert(g_test_rf_state.radio.scheduler.stats.air_enqueued ==
           legacy_before.air_enqueued + 1u);
    assert(g_test_rf_state.radio.target.scheduler.stats.air_enqueued == 1u);

    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner3);
    assert(g_test_rf_state.radio.target.scheduler.count == 0u);
    assert(g_test_rf_state.radio.target.scheduler.have_generation == 0u);
    assert(g_test_rf_state.radio.target.schedule.valid == 0u);
    assert(cobba_rf_tx_target_lanes_ready(&g_test_rf_state.radio) == 0);
    assert(g_test_rf_state.radio.air_count == 0u);
}

static void test_pending_tch_facch_real_iq_receive(void)
{
    static const unsigned lane_offset[8] = {0u, 1u, 3u, 4u,
                                             6u, 7u, 9u, 10u};
    CobbaRfTxReceiverState receiver;
    CobbaRfTxTiming timing;
    CobbaRfTxTargetStamp stamp;
    GsmUlBlock decoded;
    uint16_t current[8] = {0};
    uint64_t deadline;

    configure_sdcch8_receiver(0u, 5u);
    install_delivered_tch_target();
    receiver = assigned_receiver_at(0u);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    for (unsigned lane = 0u; lane < 8u; ++lane) {
        uint64_t now = (uint64_t)(26u + lane_offset[lane]) * 5000u * 12u;
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner, now, NULL);
        publish_facch_lane(current, lane, lane < 4u ? 0x0400u : 0x0200u);
        timing = timing_at(now);
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner2, &timing);
        receiver.master_cycle = now;
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bts_receive_service(&cobba_owner3, &timing, &receiver);
    }
    /* Every target block must enter through the physical P39 commit lane and
     * remain isolated from the legacy SDCCH collector. */
    assert(g_test_rf_state.radio.target.scheduler.stats.lane_published == 8u);
    assert(g_test_rf_state.radio.target.scheduler.stats.lane_popped == 8u);
    assert(g_test_rf_state.radio.scheduler.stats.lane_published == 0u);
    assert(g_test_rf_state.radio.scheduler.stats.lane_popped == 0u);
    assert(g_test_rf_state.radio.target.scheduler.count == 1u);
    deadline = g_test_rf_state.radio.target.scheduler.last_deadline;
    timing = timing_at(deadline + 592u * 12u + 1u);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner4, &timing);
    receiver.master_cycle = timing.now_cycle;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner5, &timing, &receiver);
    assert(cobba_rf_tx_target_take_block(&g_test_rf_state.radio, &decoded,
                                         &stamp) == 1);
    assert(decoded.decode_result == GSM_UL_DECODE_OK);
    assert(decoded.lane_mask == 0xFFu && decoded.meta.tn == 1u &&
           decoded.meta.subslot == 0u && decoded.meta.tsc == 5u &&
           decoded.meta.arfcn == 1u && decoded.lapdm.kind == GSM_UL_LAPDM_SABM);
    assert(stamp.valid && stamp.source_seq == 0x42u &&
           stamp.transaction_seq == 0x42u && stamp.tsc == 5u);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio,
                                     &g_test_rf_state.observer,
                                     &decoded) == 0);
    assert(g_test_rf_state.radio.target.scheduler.stats.bts_decoded == 1u);
}

static void test_pending_tch_p1_target_assignment_complete(void)
{
    uint8_t sabm[GSM_UL_L2_BYTES];
    uint8_t complete[GSM_UL_L2_BYTES];
    uint16_t current[8] = {0};
    CobbaRfP1Event event;
    uint32_t target_generation;
    unsigned base_fn;
    int stale_target_ul = 0;

    cobba_rf_state_init(&g_test_rf_state); configure_sdcch8_receiver(0u, 5u);
    install_delivered_tch_target();
    cobba_rf_p1_stream_reset(&g_test_rf_state.radio);
    assert(pop_target_p1_event(&event) == 1);
    assert(event.type == COBBA_RF_P1_ASSIGNMENT && event.valid &&
           event.channel_type == 8u && event.tn == 1u);
    base_fn = (unsigned)(((g_test_rf_state.bts.clock.qs +
                           g_test_rf_state.bts_phase_qs) / 5000u + 1u) %
                         GSM_UA_FN_MODULUS);

    target_sabm_l2(sabm);
    submit_target_facch(sabm, base_fn, current);
    assert(pop_target_p1_event(&event) == 1);
    assert(event.type == COBBA_RF_P1_ASSIGNMENT && event.valid &&
           event.target_generation != 0u && event.source_seq == 0x42u &&
           event.transaction_seq == 0x42u && event.channel_type == 1u);
    target_generation = event.target_generation;
    assert(pop_target_p1_event(&event) == 1);
    assert(event.type == COBBA_RF_P1_UL_BLOCK && event.valid &&
           event.decoded && event.target_generation == target_generation &&
           event.source_seq == 0x42u && event.transaction_seq == 0x42u &&
           !memcmp(event.ul.l2, sabm, sizeof sabm));

    /* The next physical target P39 carries a real SAPI-0 I-frame.  The
     * matching cookie is retained by the target collector and must cross P1
     * only after the SABM link has been established. */
    target_assignment_complete_l2(complete);
    /* Post-link target UL must bump P1 generation: the adapter polls P1 only
     * on a generation edge, and a silent FIFO leaves Assignment Complete
     * unread forever (live 6150 MT stall: 35 unacked AC retransmits). */
    {
        uint64_t gen_before =
            cobba_rf_p1_generation(&g_test_rf_state.radio);
        submit_target_facch(complete, base_fn + 13u, current);
        assert(cobba_rf_p1_generation(&g_test_rf_state.radio) != gen_before);
    }
    assert(pop_target_p1_event(&event) == 1);
    assert(event.type == COBBA_RF_P1_UL_BLOCK && event.valid &&
           event.decoded && event.target_generation == target_generation &&
           event.source_seq == 0x42u && event.transaction_seq == 0x42u &&
           event.ul.lapdm.kind == GSM_UL_LAPDM_I &&
           !memcmp(event.ul.l2, complete, sizeof complete));

    /* Capture another real I-frame, then make its producer cookie stale
     * before the consumer arm.  No target UL event may cross P1. */
    submit_target_facch(complete, base_fn + 26u, current);
    assert(g_test_rf_state.radio.target_decoded_valid == 1u);
    ++g_test_rf_state.bts.traffic_assignment.target.source_seq;
    while (pop_target_p1_event(&event) == 1) {
        if (event.type == COBBA_RF_P1_UL_BLOCK && event.target_generation)
            stale_target_ul = 1;
    }
    assert(!stale_target_ul);
}

static void test_pending_tch_aborted_assembly_restarts_without_poison(void)
{
    /* Live 6150 MT provenance (ultap3 gen=37): with a delivered TCH target
     * the handset emits TCH bursts (speech/fill without a commit OR) that
     * leave a complete assembly staged at 3/1.  The next burst's 0x028B
     * boundary must discard only that staged candidate and restart, exactly
     * like the traffic path's speech finalize, instead of poisoning the
     * generation and wiping the in-progress target diagonal. */
    CobbaRfTxLaneRecord record;
    CobbaRfTxBridgeStats stats;
    uint16_t current[8] = {0};

    configure_sdcch8_receiver(0u, 5u);
    install_delivered_tch_target();
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    publish_facch_lane(current, 0u, 0x0400u);
    assert(cobba_rf_tx_target_lanes_pop(&g_test_rf_state.radio,
                                        &g_test_rf_state.observer,
                                        &record) == 1);
    assert(record.stream == 1u && record.lane == 0u);
    /* Full assembly, no commit OR: the DSP moves on to the next burst. */
    publish_facch_lane(current, 1u, 0u);
    publish_facch_lane(current, 1u, 0x0400u);
    assert(cobba_rf_tx_target_lanes_pop(&g_test_rf_state.radio,
                                        &g_test_rf_state.observer,
                                        &record) == 1);
    assert(record.stream == 1u && record.lane == 1u &&
           record.steal_mask == 2u);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.collector_poisoned == 0u);
}

static void test_pending_tch_malformed_target_isolated(void)
{
    CobbaRfTxLaneRecord record;
    CobbaRfTxTiming timing;
    uint16_t current[8] = {0};

    configure_sdcch8_receiver(0u, 5u);
    install_delivered_tch_target();
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    publish_facch_lane(current, 0u, 0x0400u);
    assert(cobba_rf_tx_target_lanes_pop(&g_test_rf_state.radio,
                                        &g_test_rf_state.observer,
                                        &record) == 1);
    /* A stale source cookie must fail closed at the target scheduler and
     * cannot create a pending air event under the current assignment. */
    record.target.source_seq++;
    timing = timing_at(0u);
    assert(rf_tx_schedule_record(&g_test_rf_state.bts,
                                 &g_test_rf_state.radio,
                                 &g_test_rf_state.observer,
                                 &record, &timing) == 0);
    assert(g_test_rf_state.radio.target.scheduler.count == 0u);
    assert(g_test_rf_state.radio.target.scheduler.stats.schedule_rejected ==
           1u);
}

static void test_pending_tch_survives_malformed_ordinary_interleave(void)
{
    CobbaRfTxLaneRecord record;
    CobbaRfTxTargetStamp target_stamp;
    uint16_t current[8] = {0};

    configure_sdcch8_receiver(0u, 5u);
    install_delivered_tch_target();
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    publish_facch_lane(current, 0u, 0x0400u);
    assert(cobba_rf_tx_target_lanes_pop(&g_test_rf_state.radio,
                                        &g_test_rf_state.observer,
                                        &record) == 1);
    target_stamp = g_test_rf_state.radio.target.lanes.target;

    /* Temporarily expose the ordinary path and send an out-of-order P39
     * address.  Its poison must not clear the target's assignment/collector
     * state or prevent the next FACCH lane from publishing. */
    g_test_rf_state.radio.target.lanes.target.valid = 0u;
    emit_daram_write_callback(current, 0x028Au, 0x1234u);
    assert(g_test_rf_state.radio.lanes.poisoned == 1);
    g_test_rf_state.radio.target.lanes.target = target_stamp;

    publish_facch_lane(current, 1u, 0x0400u);
    assert(cobba_rf_tx_target_lanes_pop(&g_test_rf_state.radio,
                                        &g_test_rf_state.observer,
                                        &record) == 1);
    assert(record.stream == 1u && record.lane == 1u &&
           record.target.source_seq == target_stamp.source_seq);
}

static void test_pending_tch_target_stamp_lifetime_and_capacity(void)
{
    CobbaRfTxLaneRecord record;
    CobbaRfTxTiming timing;
    uint16_t current[8] = {0};
    uint64_t first_generation;
    const uint64_t local_qs = 100u * GSM_QS_PER_FRAME;

    configure_sdcch8_receiver(0u, 5u);
    install_delivered_tch_target();
    g_test_rf_state.radio.fn = 100u;
    g_test_rf_state.radio.last_sched_pos = 17u;
    g_test_rf_state.bts.clock.qs = local_qs;
    g_test_rf_state.bts.clock.cycle = local_qs * 12u;
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    publish_facch_lane(current, 0u, 0x0400u);
    assert(cobba_rf_tx_target_lanes_pop(&g_test_rf_state.radio,
                                        &g_test_rf_state.observer,
                                        &record) == 1);
    first_generation = record.generation;
    assert(record.air_origin_valid && record.air_origin_qs == 17u &&
           record.local_qs == local_qs);
    timing = timing_at(g_test_rf_state.bts.clock.cycle);
    assert(rf_tx_schedule_record(&g_test_rf_state.bts,
                                 &g_test_rf_state.radio,
                                 &g_test_rf_state.observer,
                                 &record, &timing) == 1);
    assert(g_test_rf_state.radio.target.scheduler.pending[0].deadline_cycle ==
           (local_qs + 625u - 17u) * 12u);

    /* A fresh P39 arm while lane zero is incomplete supersedes it instead
     * of relabelling the new transaction as lane one. */
    cobba_rf_tx_lanes_p39_arm(&g_test_rf_state.bts,
                              &g_test_rf_state.radio,
                              &g_test_rf_state.observer);
    g_test_rf_state.radio.fn = 104u;
    g_test_rf_state.bts.clock.qs = 104u * GSM_QS_PER_FRAME;
    g_test_rf_state.bts.clock.cycle =
        g_test_rf_state.bts.clock.qs * 12u;
    publish_facch_lane(current, 0u, 0x0400u);
    assert(cobba_rf_tx_target_lanes_pop(&g_test_rf_state.radio,
                                        &g_test_rf_state.observer,
                                        &record) == 1);
    assert(record.lane == 0u && record.generation != first_generation);

    /* Capacity failure is atomic and leaves the already published FIFO. */
    {
        CobbaRfOwner reset_owner = cobba_rf_owner_from_state(
            &g_test_rf_state);
        cobba_rf_tx_bridge_reset(&reset_owner);
    }
    configure_sdcch8_receiver(0u, 5u);
    install_delivered_tch_target();
    g_test_rf_state.radio.fn = 100u;
    g_test_rf_state.radio.last_sched_pos = 17u;
    g_test_rf_state.bts.clock.qs = local_qs;
    g_test_rf_state.bts.clock.cycle = local_qs * 12u;
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    g_test_rf_state.radio.target.lanes.published_count =
        COBBA_RF_TX_RECORDS - 1u;
    publish_facch_lane(current, 0u, 0x0400u);
    assert(g_test_rf_state.radio.target.lanes.published_count ==
               COBBA_RF_TX_RECORDS - 1u &&
           g_test_rf_state.radio.target.lanes.overflow != 0u);
}

#endif
