/* Full-rate speech decoding through the native physical bridge. */

static uint64_t next_tch_fixture_cycle(uint64_t now)
{
    const uint64_t period = 60000u;
    const uint64_t next = now + period;
    const uint32_t next_frame = (uint32_t)((next + period - 1u) / period);
    return gsm_tchf_burst_index(next_frame) < 0 ? next + period : next;
}

static void test_traffic_speech_diagonal_reaches_bts_codec_frame(void)
{
    CobbaRfTxBridgeStats stats;
    CobbaRfTxReceiverState receiver = configure_traffic_receiver();
    GsmBtsRxAssignment assignment;
    GsmBtsTchFsUlFrame frame;
    CobbaRfTxTiming timing;
    uint8_t codec[3][GSM_TCH_FS_CODEC_BYTES];
    uint8_t encoded[3][GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t physical[3][COBBA_RF_TX_LANES][GSM_TCH_FS_BURST_BITS];
    uint16_t current[8] = { 0 };
    uint64_t now = 1000000000000ull;

    configure_distinct_tch_identity(&assignment, &receiver);

    memcpy(codec[0], gsm_tch_fs_silence_frame, sizeof codec[0]);
    memcpy(codec[1], gsm_tch_fs_silence_frame, sizeof codec[1]);
    memcpy(codec[2], gsm_tch_fs_silence_frame, sizeof codec[2]);
    codec[1][1] ^= 0x5Au;
    codec[1][12] ^= 0xC3u;
    codec[1][31] ^= 0x6Du;
    codec[2][2] ^= 0xA5u;
    codec[2][17] ^= 0x3Cu;
    codec[2][29] ^= 0x96u;
    for (unsigned i = 0; i < 3u; ++i)
        assert(gsm_tch_fs_encode(codec[i], encoded[i]));

    mix_tch_fs_physical_group(encoded[0], encoded[1], physical[0]);
    mix_tch_fs_physical_group(encoded[1], encoded[2], physical[1]);
    mix_tch_fs_physical_group(encoded[2], encoded[0], physical[2]);

    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned group = 0; group < 3u; ++group) {
        for (unsigned phase = 0; phase < COBBA_RF_TX_LANES; ++phase) {
            CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
            cobba_rf_master_cycle(&cobba_owner2, now, NULL);
            publish_speech_bits(current, physical[group][phase]);
            timing = timing_at(now);
            CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
            cobba_rf_tx_service(&cobba_owner3, &timing);
            receiver.master_cycle = now;
            CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
            cobba_rf_tx_bts_receive_service(&cobba_owner4, &timing, &receiver);
            now = next_tch_fixture_cycle(now);
        }
    }
    /* A later native P39 arm is an equally exact boundary for the final
     * ordinary lane; it classifies the historical burst without retiming. */
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner5, now, NULL);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    timing = timing_at(now);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner6, &timing);
    receiver.master_cycle = now;
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner7, &timing, &receiver);

    assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &frame) == 1);
    assert(frame.seq == 1u && frame.source_generation != 0u);
    assert(frame.config_epoch == assignment.config_epoch &&
           frame.native_config_epoch == 0u &&
           frame.assignment_generation == assignment.generation);
    assert(frame.arfcn == 1u && frame.bsic == 5u && frame.tn == 1u &&
           frame.subslot == 0u && frame.tsc == 5u);
    assert(frame.decode.bit_errors == 0u &&
           frame.decode.tail_errors == 0u &&
           frame.decode.crc_errors == 0u);
    assert(!memcmp(frame.codec, codec[1], sizeof frame.codec));
    assert_tch_frame_echo_delivery(&frame, &assignment, codec[1]);
    assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &frame) == 1);
    assert(frame.seq == 2u && frame.source_generation != 0u);
    assert(frame.decode.bit_errors == 0u &&
           frame.decode.tail_errors == 0u &&
           frame.decode.crc_errors == 0u);
    assert(!memcmp(frame.codec, codec[2], sizeof frame.codec));
    assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &frame) == 0);

    /* The decoded-frame cursor is observer-only.  Leave ten subsequent
     * frames unread: the oldest two may be overwritten, but all ten must
     * remain successful BTS decodes rather than receiver rejections. */
    mix_tch_fs_physical_group(encoded[0], encoded[0], physical[0]);
    for (unsigned group = 0; group < 10u; ++group) {
        for (unsigned phase = 0; phase < COBBA_RF_TX_LANES; ++phase) {
            CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
            cobba_rf_master_cycle(&cobba_owner8, now, NULL);
            publish_speech_bits(current, physical[0][phase]);
            timing = timing_at(now);
            CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
            cobba_rf_tx_service(&cobba_owner9, &timing);
            receiver.master_cycle = now;
            CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
            cobba_rf_tx_bts_receive_service(&cobba_owner10, &timing, &receiver);
            now = next_tch_fixture_cycle(now);
        }
    }
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner11, now, NULL);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    timing = timing_at(now);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner12, &timing);
    receiver.master_cycle = now;
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner13, &timing, &receiver);
    for (unsigned i = 0; i < 8u; ++i) {
        assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &frame) == 1);
        assert(frame.seq == 5u + i);
        assert(!memcmp(frame.codec, codec[0], sizeof frame.codec));
    }
    assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &frame) == 0);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.bts_decoded == 12u && stats.bts_rejected == 0u);
}

/* A control message spans two physical speech groups, but only its
 * stolen halves belong to FACCH. An adjacent speech frame survives on
 * either side of that control message, on each native transport. */
static void test_partially_stolen_tch_burst_keeps_other_half(void)
{
    static const uint32_t group_start[] = { 208u, 212u, 216u, 221u };
    const uint8_t steal[] = { 0u, 2u, 1u, 0u };
    uint8_t codecs[5][GSM_TCH_FS_CODEC_BYTES] = {0};
    uint8_t coded[5][GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t physical[COBBA_RF_TX_LANES][GSM_TCH_FS_BURST_BITS];
    uint8_t control[GSM_FACCH_BURSTS][GSM_FACCH_BURST_BITS];
    uint8_t disconnect[GSM_UL_L2_BYTES] = {
        0x01, 0x24, 0x15, 0x03, 0x65, 0x02, 0xe0, 0x90,
    };
    for (unsigned i = 0; i < 5u; ++i) {
        memcpy(codecs[i], gsm_tch_fs_silence_frame, sizeof codecs[i]);
        codecs[i][5] ^= (uint8_t)(1u << i);
        codecs[i][18] ^= (uint8_t)(0x2du * i);
        assert(gsm_tch_fs_encode(codecs[i], coded[i]));
    }
    gsm_facch_encode(disconnect, control);

    for (unsigned source = 0; source < 2u; ++source) {
        CobbaRfTxReceiverState receiver = configure_traffic_receiver();
        GsmBtsRxAssignment assignment;
        configure_distinct_tch_identity(&assignment, &receiver);
        for (unsigned group = 0; group < 4u; ++group) {
            mix_tch_fs_physical_group(coded[group], coded[group+1u], physical);
            for (unsigned lane = 0; lane < COBBA_RF_TX_LANES; ++lane) {
                const uint32_t fn = group_start[group]+lane;
                const unsigned control_lane = lane + (group == 2u ? 4u : 0u);
                for (unsigned bit = 0; bit < GSM_TCH_FS_BURST_BITS; ++bit) {
                    const unsigned half = bit & 1u ? 1u : 2u;
                    if (steal[group] & half)
                        physical[lane][bit] = control[control_lane][bit];
                }
                const CobbaRfTxAirEvent event = {
                    .record = {
                        .lane = (uint8_t)(steal[group] ? control_lane : lane),
                        .steal_mask = steal[group],
                        .generation = steal[group] ? 17u : group + 1u,
                        .config_epoch = assignment.config_epoch,
                        .reserved = source ? COBBA_RF_TX_SOURCE_CODED_TCH : 0u,
                        .native_config_epoch = source ? assignment.config_epoch : 0u,
                    },
                    .end_cycle = ((uint64_t)fn + 1u) * 60000u,
                };
                assert(rf_tx_receive_traffic_speech(&g_test_rf_state.bts,
                    &g_test_rf_state.radio, &g_test_rf_state.observer, &event,
                    &receiver, fn, physical[lane]) >= 0);
            }
            GsmBtsTchFsUlFrame decoded;
            const bool should_decode = group == 1u || group == 3u;
            assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &decoded) == should_decode);
            if (should_decode) {
                assert(!memcmp(decoded.codec, codecs[group], sizeof decoded.codec));
                assert(decoded.burst_fn[0] == group_start[group-1u]);
                assert(decoded.burst_fn[GSM_TCH_FS_BURSTS-1u] == group_start[group]+3u);
            }
            assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &decoded) == 0);
        }
    }
}

static void test_tch_speech_never_combines_groups_across_dtx_gap(void)
{
    test_partially_stolen_tch_burst_keeps_other_half();
    /* The first gap is a 3310 A5/1 SID observation. The following cases
     * cover a SACCH hole, a hyperframe boundary and a whole-hyperframe gap. */
    static const uint32_t starts[][3] = {
        {6296u, 6500u, 6504u},
        {8u, 13u, 17u},
        {GSM_FN_MODULUS - 5u, GSM_FN_MODULUS, GSM_FN_MODULUS + 4u},
        {6296u, GSM_FN_MODULUS + 6300u, GSM_FN_MODULUS + 6305u},
    };
    uint8_t coded[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t physical[COBBA_RF_TX_LANES][GSM_TCH_FS_BURST_BITS];
    assert(gsm_tch_fs_encode(gsm_tch_fs_silence_frame, coded));
    mix_tch_fs_physical_group(coded, coded, physical);

    for (unsigned run = 0; run < sizeof starts / sizeof starts[0]; ++run) {
        CobbaRfTxReceiverState receiver = configure_traffic_receiver();
        GsmBtsRxAssignment assignment;
        configure_distinct_tch_identity(&assignment, &receiver);
        for (unsigned group = 0; group < 3u; ++group) {
            for (unsigned lane = 0; lane < COBBA_RF_TX_LANES; ++lane) {
                const uint32_t fn = starts[run][group] + lane;
                const CobbaRfTxAirEvent event = {
                    .record = {.lane = (uint8_t)lane, .generation = group + 1u,
                               .config_epoch = assignment.config_epoch},
                    .end_cycle = (uint64_t)(fn + 1u) * 60000u,
                };
                assert(rf_tx_receive_traffic_speech(&g_test_rf_state.bts,
                    &g_test_rf_state.radio, &g_test_rf_state.observer, &event,
                    &receiver, fn, physical[lane]) >= 0);
            }

            GsmBtsTchFsUlFrame decoded;
            const int should_decode = group == 2u || (group == 1u && (run == 1u || run == 2u));
            assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &decoded) == should_decode);
            if (should_decode) {
                assert(!memcmp(decoded.codec, gsm_tch_fs_silence_frame, sizeof decoded.codec));
                assert(decoded.burst_fn[0] == starts[run][group - 1u]);
                assert(decoded.burst_fn[GSM_TCH_FS_BURSTS - 1u] == starts[run][group] + 3u);
            }
            assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &decoded) == 0);
        }
    }
}
