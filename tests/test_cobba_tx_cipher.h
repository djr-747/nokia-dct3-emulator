/* Traffic cipher writeback tests using the COBBA receiver fixture. */
static void expect_traffic_cipher_writeback(uint16_t current[8],
                                             uint16_t steal_mask,
                                             const uint16_t wire[8])
{
    CobbaRfState *rf = &g_test_rf_state;
    CobbaRfTxLaneRecord record;
    if (steal_mask) {
        cobba_rf_tx_lanes_cipher_data_write(&rf->bts, &rf->radio, &rf->observer,
            0x0287u, current[3], current[3] | steal_mask, 1);
        current[3] |= steal_mask;
    }

    for (unsigned i = 0; i < 8u; ++i) {
        assert(!cobba_rf_tx_lanes_ready(&rf->radio, NULL));
        cobba_rf_tx_lanes_cipher_data_write(&rf->bts, &rf->radio, &rf->observer,
            (uint16_t)(0x0284u + i), current[i], wire[i], 1);
        current[i] = wire[i];
    }
    assert(cobba_rf_tx_lanes_pop(&rf->radio, &rf->observer, &record) == 1);
    assert(record.lane == 0 && record.steal_mask == steal_mask >> 9);
    for (unsigned bit = 0; bit < 114u; ++bit) {
        unsigned raw_bit = bit + (bit >= 57u ? 2u : 0u);
        assert(((record.words[bit / 16u] >> (bit % 16u)) & 1u) ==
               ((wire[raw_bit / 16u] >> (raw_bit % 16u)) & 1u));
    }
    assert(!cobba_rf_tx_lanes_ready(&rf->radio, NULL));
}

static void test_traffic_waits_for_cipher_writeback(uint16_t steal_mask,
                                                    const uint16_t wire[8])
{
    CobbaRfState *rf = &g_test_rf_state;
    uint16_t current[8] = {0};
    (void)configure_traffic_receiver();
    cobba_rf_tx_lanes_begin_block(&rf->bts, &rf->radio, &rf->observer);
    publish_facch_lane(current, 0, 0);
    expect_traffic_cipher_writeback(current, steal_mask, wire);
}

static void configure_csd_receiver(void)
{
    CobbaRfState *rf = &g_test_rf_state;
    (void)configure_traffic_receiver();
    GsmBtsTrafficAssignment *traffic = &rf->bts.traffic_assignment.pub;
    traffic->history_valid = 1u;
    traffic->bound_assignment_generation = rf->radio.rx_assignment.generation;
    traffic->l2[10] = 0x03u;
    cobba_rf_tx_lanes_begin_block(&rf->bts, &rf->radio, &rf->observer);
}

static void test_csd_control_waits_for_cipher_writeback(void)
{
    /* Stock 3330 v4.50, first short FACCH lane on the bound CSD channel. */
    const uint16_t first[8] = {0x0001, 0x0010, 0x0050, 0x0140,
                              0x0500, 0x1100, 0x5000, 0x4001};
    const uint16_t repack[5] = {0x0004, 0x0040, 0x0140, 0x0500, 0x1100};
    const uint16_t wire[8] = {0xd677, 0x97ea, 0x662a, 0xf409,
                             0x3b3e, 0x0f07, 0x7bb6, 0xfff9};
    uint16_t current[8] = {0};

    configure_csd_receiver();
    for (unsigned i = 0; i < 8u; ++i)
        emit_daram_write_callback(current, first_order[i], first[i]);
    for (unsigned i = 0; i < 5u; ++i)
        emit_daram_write_callback(current, second_order[i], repack[i]);
    expect_traffic_cipher_writeback(current, 0x0400u, wire);
}

static void test_csd_data_waits_for_cipher_writeback(void)
{
    /* Stock 3330 v4.50, unstolen CSD idle lane after the first SACCH. */
    const uint16_t wire[8] = {0x36e1, 0x4ac0, 0x4d7d, 0xd086,
                             0xf504, 0x568e, 0x0e1a, 0x0007};
    CobbaRfState *rf = &g_test_rf_state;
    uint16_t current[8] = {0};

    configure_csd_receiver();
    for (unsigned i = 0; i < 8u; ++i)
        emit_daram_write_callback(current, (uint16_t)(0x0284u + i), 0);
    for (unsigned i = 0; i < 5u; ++i)
        cobba_rf_tx_lanes_cipher_data_write(&rf->bts, &rf->radio, &rf->observer,
            first_order[i], 0, 0, 1);
    expect_traffic_cipher_writeback(current, 0, wire);
}

static void test_coded_f96_uses_csd_air_slot(void)
{
    CobbaRfState *rf = &g_test_rf_state;
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    const uint8_t bits[1][114] = {{1u}};
    CobbaRfTxCandidateStamp stamp = {
        .valid = 1u, .air_origin_valid = 1u,
        .host_cycle = 60000u, .local_qs = 5000u, .local_frame = 1u
    };

    configure_csd_receiver();
    GsmBtsRxAssignment *assignment = &rf->radio.rx_assignment;
    assignment->native_config_epoch = 1u;
    rf->bts.traffic_assignment.pub.l2[10] = 1u;
    assert(!cobba_rf_tx_publish_traffic_f96_lane(
        &owner, bits, 1u, assignment->generation, assignment->config_epoch,
        assignment->native_config_epoch, &stamp));
    rf->bts.traffic_assignment.pub.l2[10] = 3u;
    assert(cobba_rf_tx_publish_traffic_f96_lane(
        &owner, bits, 1u, assignment->generation, assignment->config_epoch,
        assignment->native_config_epoch, &stamp));

    CobbaRfTxTiming timing = timing_at(stamp.host_cycle);
    cobba_rf_tx_service(&owner, &timing);
    assert(rf->radio.scheduler.stats.scheduled == 1u);
    assert(rf->radio.scheduler.last_deadline == 90000u);

    timing.now_cycle = 100000u;
    CobbaRfTxReceiverState receiver = assigned_receiver_at(timing.now_cycle);
    cobba_rf_tx_service(&owner, &timing);
    cobba_rf_tx_bts_receive_service(&owner, &timing, &receiver);
    assert(rf->radio.tch_f96_generation == assignment->generation);
}

static void test_captured_traffic_cipher_writebacks(void)
{
    /* 3310 v5.79, ciphered FACCH lane and ciphered unstolen TCH lane. */
    const uint16_t facch[8] = {
        0xfff5, 0xa5ff, 0x2f0e, 0xcdc3, 0xa975, 0x9efe, 0x1b04, 0xfffd
    };
    const uint16_t tch[8] = {
        0xd8a5, 0x3905, 0xb5c1, 0x680f, 0xb006, 0x5e70, 0x91d4, 0x0002
    };
    test_traffic_waits_for_cipher_writeback(0x0400u, facch);
    test_traffic_waits_for_cipher_writeback(0u, tch);
}
