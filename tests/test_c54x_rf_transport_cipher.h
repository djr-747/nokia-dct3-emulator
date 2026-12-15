/* Cipher response and writeback tests for the RF transport fixture. */
static void p39_arm_cb(void *opaque)
{
    unsigned *count = opaque;

    (*count)++;
    cobba_rf_tx_lanes_p39_arm(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
}

static void tx_lane_cipher_word(CobbaRfState *rf, uint16_t current[8],
                                uint16_t addr, uint16_t value, int shared)
{
    unsigned index = addr - 0x0284u;
    cobba_rf_tx_lanes_cipher_data_write(&rf->bts, &rf->radio, &rf->observer,
                                         addr, current[index], value, shared);
    current[index] = value;
}

static int tx_lane_cipher_writeback_test(int shared)
{
    CobbaRfState *rf = &g_test_rf_state;
    const uint16_t wire_words[8] = {1, 0, 0, 0x0f00, 0, 0, 0, 8};
    const uint16_t data_words[8] = {1, 0, 0, 0x0300, 0, 0, 0, 2};
    uint16_t current[8] = {0};
    CobbaRfTxLaneRecord record;

    cobba_rf_tx_lanes_reset(&rf->bts, &rf->radio, &rf->observer);
    cobba_rf_tx_lanes_begin_block(&rf->bts, &rf->radio, &rf->observer);
    for (unsigned lane = 0; lane < COBBA_RF_TX_LANES; ++lane) {
        uint32_t frame = 300 + lane;
        if (shared && lane) {
            /* ROM6 starts the interleaver before the frame boundary. */
            tx_lane_set_origin(frame - 1);
            rf->radio.last_sched_pos = GSM_QS_PER_FRAME - 10;
            rf->bts.clock.qs += rf->radio.last_sched_pos;
            rf->bts.clock.cycle = rf->bts.clock.qs * GSM_QS_PER_MCU_CYCLE;
        } else {
            tx_lane_set_origin(frame);
        }
        for (unsigned pass = 0; pass < 2; ++pass)
            for (unsigned i = 0; i < 8; ++i)
                tx_lane_cipher_word(rf, current, tx_lane_pass_order[i], 0, shared);
        for (unsigned i = 0; i < 4; ++i)
            tx_lane_cipher_word(rf, current, tx_lane_repack_order[i], 0, shared);
        tx_lane_cipher_word(rf, current, 0x0287, 0, shared);
        tx_lane_cipher_word(rf, current, 0x0287, 0x0600, shared);
        /* As on the 6250, consecutive ROM6 writebacks can finish on
         * opposite sides of their nominal boundary. */
        const bool early_writeback = shared && (lane % 2u);
        const uint32_t writeback_frame = frame - early_writeback;
        tx_lane_set_origin(writeback_frame);
        if (shared) {
            rf->radio.last_sched_pos = early_writeback ? GSM_QS_PER_FRAME - 2u : 67u;
            rf->bts.clock.qs += rf->radio.last_sched_pos;
            rf->bts.clock.cycle = rf->bts.clock.qs * GSM_QS_PER_MCU_CYCLE;
        }
        for (unsigned i = 0; i < 8; ++i) {
            if (cobba_rf_tx_lanes_ready(&rf->radio, NULL)) {
                fprintf(stderr, "cipher lane published before complete writeback\n");
                return 1;
            }
            tx_lane_cipher_word(rf, current, (uint16_t)(0x0284u + i),
                                wire_words[i], shared);
        }
        if (cobba_rf_tx_lanes_pop(&rf->radio, &rf->observer, &record) != 1 ||
            record.steal_mask != 3 || record.local_frame != writeback_frame ||
            (shared && record.local_pos != rf->radio.last_sched_pos) ||
            record.lane != lane || memcmp(record.words, data_words, sizeof data_words)) {
            fprintf(stderr, "cipher lane lost final bits, stealing flags or origin\n");
            return 1;
        }
    }
    cobba_rf_tx_lanes_reset(&rf->bts, &rf->radio, &rf->observer);
    return 0;
}

static int p39_cipher_test(void)
{
    const uint32_t fn = 123456u;
    const uint32_t count = ((fn / (26u * 51u)) << 11) |
                           ((fn % 51u) << 5) | (fn % 26u);
    const uint8_t kc[8] = {0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef};
    const uint16_t request[6] = {
        0xcdef, 0x89ab, 0x4567, 0x0123, (uint16_t)count, (uint16_t)(count >> 16)
    };
    unsigned arms = 0;
    CobbaP39State coder = {.block_commit_cb = p39_arm_cb, .block_commit_opaque = &arms};
    uint16_t words[15], excess;

    cobba_p39_control_core(&coder, 3, 0);
    cobba_p39_control_core(&coder, 5, 0);
    for (unsigned i = 0; i < 6; ++i)
        cobba_p39_write_core(&coder, request[i]);
    cobba_p39_control_core(&coder, 0xfffc, 0);
    cobba_p39_control_core(&coder, 2, 0);
    cobba_p39_control_core(&coder, 3, 0);
    cobba_p39_control_core(&coder, 7, 0);
    for (unsigned i = 0; i < 15; ++i) {
        if (!cobba_p39_read_core(&coder, &words[i])) {
            fprintf(stderr, "P39 cipher response ended at word %u\n", i);
            return 1;
        }
    }
    if (arms || cobba_p39_read_core(&coder, &excess) || (words[14] & 0xfffu)) {
        fprintf(stderr, "P39 cipher response misclassified or badly padded\n");
        return 1;
    }
    for (unsigned direction = 0; direction < 2; ++direction) {
        uint8_t burst[148] = {0};
        gsm_a5_1_normal_burst(burst, kc, fn, direction);
        for (unsigned bit = 0; bit < 114; ++bit) {
            unsigned pos = direction * 114 + bit;
            unsigned shift = pos % 16 + (pos >= 224 ? 12u : 0u);
            unsigned actual = (words[pos / 16] >> shift) & 1u;
            if (actual != burst[bit < 57 ? 3 + bit : 31 + bit]) {
                fprintf(stderr, "P39 cipher direction %u bit %u mismatch\n", direction, bit);
                return 1;
            }
        }
    }
    return 0;
}
