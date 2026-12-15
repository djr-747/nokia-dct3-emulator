/* Shared-aperture lane handling and ROM6 clear SDCCH regressions. */

static void publish_lane_using(uint16_t current[8], unsigned lane,
                               void (*emit)(uint16_t[8], uint16_t, uint16_t))
{
    for (unsigned i = 0; i < 8u; ++i)
        emit(current, first_order[i], first_pass[lane][i]);
    for (unsigned i = 0; i < 8u; ++i) {
        emit(current, second_order[i], lanes[lane][7u - i]);
    }
    for (unsigned i = 0; i < 4u; ++i) {
        unsigned index = (unsigned)(repack_order[i] - 0x0284u);
        emit(current, repack_order[i], repacked[lane][index]);
    }
    emit(current, 0x0287u, repacked[lane][3]);
    emit(current, 0x0287u, (uint16_t)(current[3] | 0x0600u));
}

static void shared_sdcch_clock(uint64_t cycle)
{
    const uint64_t qs = cycle / GSM_QS_PER_MCU_CYCLE;
    g_test_rf_state.bts.clock.cycle = cycle;
    g_test_rf_state.bts.clock.qs = qs;
    g_test_rf_state.radio.fn = (uint32_t)(qs / GSM_QS_PER_FRAME);
    g_test_rf_state.radio.last_sched_pos = (uint32_t)(qs % GSM_QS_PER_FRAME);
}

static void test_clear_shared_sdcch_cross_frame(void)
{
    /* First-write RTCs from the ROM6 release ACK. The next three writes
     * precede their nominal boundaries by 304 cycles. */
    const uint64_t first_write[] = {306900380u, 306959696u, 307019696u, 307079696u};
    uint16_t current[8] = {0};
    CobbaRfTxLaneRecord record;
    configure_sdcch8_receiver(0u, 5u);
    shared_sdcch_clock(first_write[0]);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio,
                                 &g_test_rf_state.observer);

    /* The ascending receive sweep shares the aperture but has no TX
     * ready edge and must not allocate a lane or a timing anchor. */
    for (unsigned word = 0; word < 8u; ++word)
        emit_shared_daram_write(current, (uint16_t)(0x0284u + word), (uint16_t)word);
    assert(!g_test_rf_state.radio.lanes.p39_block_start_valid);
    assert(!cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL));

    for (unsigned lane = 0; lane < COBBA_RF_TX_LANES; ++lane) {
        shared_sdcch_clock(first_write[lane]);
        publish_lane_using(current, lane, emit_shared_daram_write);
        assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer,
                                      &record) == 1);
        assert(record.lane == lane && record.steal_mask == 3u &&
               record.host_cycle == first_write[lane]);
        assert(memcmp(record.words, lanes[lane], sizeof record.words) == 0);
    }
    assert(!g_test_rf_state.radio.lanes.poisoned);

    const uint64_t next_block = first_write[0] + 4u * GSM_QS_PER_FRAME * GSM_QS_PER_MCU_CYCLE;
    shared_sdcch_clock(next_block);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio,
                                 &g_test_rf_state.observer);
    publish_lane_using(current, 0u, emit_shared_daram_write);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer,
                                 &record) == 1);
    /* A complete lane half a frame later still cannot join this block. */
    shared_sdcch_clock(next_block + 30000u);
    publish_lane_using(current, 1u, emit_shared_daram_write);
    assert(g_test_rf_state.radio.lanes.poisoned);
    assert(!cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL));
}
