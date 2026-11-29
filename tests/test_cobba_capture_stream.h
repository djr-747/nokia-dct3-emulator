/* FIFO arrival test for common and assigned capture windows. */
static uint32_t capture_assigned_window(uint32_t fn,
                                        GsmRadioCaptureGeometry geometry,
                                        unsigned payload_start_pos,
                                        char expected_burst,
                                        unsigned *nonzero,
                                        unsigned *first, unsigned *last)
{
    uint64_t capture_qs = (uint64_t)fn * 5000u + 1u * 625u + 625u + 32u;
    uint32_t hash = 2166136261u;

    assert(nonzero && first && last);
    *nonzero = 0u;
    *first = 304u;
    *last = 0u;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner, capture_qs * 12u, NULL);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    CobbaRfLatchResult latch_result =
        cobba_rf_latch_frame_capture(&cobba_owner2, 1u, geometry);
    if (!g_test_rf_state.radio.capture_first_air_valid ||
        g_test_rf_state.radio.capture_first_air_qs + 64u !=
            (uint64_t)fn * 5000u + payload_start_pos) {
        fprintf(stderr,
                "capture-origin-failure fn=%u target_pos=%u geometry=%u/%u "
                "latch_result=%u first_air=%llu first_air_valid=%d "
                "first_src_fn=%u first_src_qs=%llu first_src_pos=%u "
                "nreads=%u capture_valid=%d active=%d count=%u cursor=%u\n",
                fn, payload_start_pos, geometry.ordinary_lead_qs,
                geometry.assigned_lead_qs, (unsigned)latch_result,
                (unsigned long long)g_test_rf_state.radio.capture_first_air_qs,
                g_test_rf_state.radio.capture_first_air_valid,
                g_test_rf_state.radio.capture_src_fn[0],
                (unsigned long long)g_test_rf_state.radio.capture_src_qs[0],
                g_test_rf_state.radio.capture_src_pos[0],
                g_test_rf_state.radio.nreads,
                g_test_rf_state.radio.capture_valid,
                g_test_rf_state.radio.capture_active,
                g_test_rf_state.radio.capture_count,
                g_test_rf_state.radio.capture_cursor);
    }
    /* The fixture states the expected owner: TN1 while assigned, TS0 after
     * clear. A stale assignment record alone must not choose provenance. */
    assert(g_test_rf_state.radio.capture_first_air_valid);
    assert(g_test_rf_state.radio.capture_first_air_qs + 64u ==
           (uint64_t)fn * 5000u + payload_start_pos);
    /* A payload changes individual I/Q zero crossings. Compare the support
     * of complex samples, while hashing every original component unchanged. */
    for (unsigned i = 64u; i < 64u + 608u; i += 2u) {
        uint16_t words[2];
        CobbaRfOwner owner = cobba_rf_owner_from_state(&g_test_rf_state);
        for (unsigned lane = 0u; lane < 2u; ++lane) {
            unsigned index = i + lane;
            words[lane] = cobba_rf_capture_peek_word(&owner, index);
            assert(cobba_rf_capture_peek_fn(&owner, index) == fn);
            assert(cobba_rf_capture_peek_burst(&owner, index) == expected_burst);
            assert(g_test_rf_state.radio.capture_src_pos[index] ==
                   payload_start_pos + index - 64u);
            assert(g_test_rf_state.radio.capture_src_qs[index] ==
                   (uint64_t)fn * 5000u + payload_start_pos + index - 64u);
            hash ^= words[lane];
            hash *= 16777619u;
        }
        if (words[0] || words[1]) {
            ++*nonzero;
            if (*first == 304u)
                *first = (i - 64u) / 2u;
            *last = (i - 64u) / 2u;
        }
    }
    return hash;
}

static void test_streaming_capture_waits_for_air(int assigned)
{
    const GsmRadioCaptureGeometry geometry = { 64u, 64u, 0u };
    CobbaRfOwner owner = cobba_rf_owner_from_state(&g_test_rf_state);
    CobbaRfContractState clock;
    uint64_t begin = 0u;
    uint64_t streaming_slot = 0u;

    cobba_rf_receiver_tune(&owner, 1u);
    if (assigned)
        configure_sdcch8_receiver(0u, 5u);
    else
        cobba_rf_bts_rx_assignment_clear(&owner);
    cobba_rf_contract_state(&owner, &clock);
    const uint64_t slot = ((uint64_t)clock.frame + 1u) * GSM_QS_PER_FRAME +
        (assigned ? RF_SLOT_QS : 0u);
    const uint64_t slot_cycle = (slot - clock.bts_phase_qs) * GSM_QS_PER_MCU_CYCLE;
    cobba_rf_master_cycle(&owner, slot_cycle - 96u * GSM_QS_PER_MCU_CYCLE, NULL);
    if (!assigned)
        assert(cobba_rf_latch_frame_capture(&owner, 1u, geometry) ==
               COBBA_RF_LATCH_PUBLISHED);
    if (assigned) {
        const uint64_t early_compare = slot_cycle - 8u * GSM_QS_PER_MCU_CYCLE;
        assert(cobba_rf_capture_ready_cycle(
                   &owner, geometry, early_compare, &begin, &streaming_slot) == 0u);
        assert(streaming_slot == 0u);
    }
    const uint64_t compare = slot_cycle + 400u * GSM_QS_PER_MCU_CYCLE;
    uint64_t ready = cobba_rf_capture_ready_cycle(
        &owner, geometry, compare, &begin, &streaming_slot);
    assert(begin == slot_cycle - 64u * GSM_QS_PER_MCU_CYCLE);
    assert(ready == slot_cycle && streaming_slot == slot);

    cobba_rf_master_cycle(&owner, ready, NULL);
    assert(cobba_rf_latch_streaming_capture(&owner, 1u, geometry, streaming_slot) ==
           COBBA_RF_LATCH_PUBLISHED);
    assert(cobba_rf_activate_latched_capture_offset(&owner, 64u));
    const unsigned fifo_before = g_test_rf_state.handset.fifo_count;
    cobba_rf_clock_block(&owner, 1u, 32u);
    assert(g_test_rf_state.handset.fifo_count == fifo_before);
    assert(g_test_rf_state.radio.capture_cursor == 64u);

    cobba_rf_master_cycle(&owner, ready + 32u * GSM_QS_PER_MCU_CYCLE, NULL);
    cobba_rf_clock_block(&owner, 1u, 32u);
    unsigned count = g_test_rf_state.handset.fifo_count;
    assert(count >= 32u);
    assert(g_test_rf_state.radio.capture_cursor == 96u);
    unsigned head = g_test_rf_state.handset.fifo_head + count - 32u;
    for (unsigned i = 0u; i < 32u; ++i)
        assert(g_test_rf_state.handset.fifo_src_qs[(head + i) % RF_FIFO_WORDS] ==
               slot + i);
}
