/* Included by test_cobba_tx_bridge.c for its shared fixtures. */

static void test_facch_delayed_multiframe_admission(void)
{
    GsmBtsRxAssignment assignment;
    CobbaRfContractState clock;
    GsmBtsFacchDl dl;
    CobbaRfFacchDlRequest request;
    uint32_t uplink_fn;
    uint64_t uplink_frame;
    uint64_t target_start_qs;

    (void)configure_traffic_receiver();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner, &assignment) == 1);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner2, &clock);
    uplink_fn = (uint32_t)(((clock.master_qs + clock.bts_phase_qs) / 5000u) %
                           GSM_UA_FN_MODULUS);
    memset(&request, 0, sizeof request);
    memcpy(request.l2, (const uint8_t[]){
               0x03, 0x40, 0x09, 0x03, 0x0F,
               0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
               0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
               0x2B, 0x2B, 0x2B, 0x2B,
           }, sizeof request.l2);
    request.meta.block_fn = uplink_fn;
    request.meta.cfg_epoch = assignment.config_epoch;
    request.meta.source_seq = 7001u;
    request.meta.arfcn = assignment.arfcn;
    request.meta.bsic = assignment.bsic;
    request.meta.tn = assignment.tn;
    request.meta.subslot = assignment.subslot;
    request.meta.tsc = assignment.tsc;
    request.assignment_generation = assignment.generation;
    request.native_config_epoch = assignment.native_config_epoch;
    request.source = COBBA_RF_FACCH_DL_SOURCE_CALL;
    request.provenance = 0x4Bu;
    request.externally_validated = 1u;

    /* The live decoder can publish just inside the first standards-aligned
     * bid-0 slot at or after the eleven-frame response latency.  The first
     * 56 quarter-symbols are explicit idle margin; admission at +21 retains
     * that transaction without reconstructing a burst symbol. */
    uplink_frame = (clock.master_qs + clock.bts_phase_qs) / 5000u;
    assert(cobba_rf_facch_dl_candidate(uplink_fn, 0u,
                                       &request.block_fn) == 1);
    target_start_qs =
        (uplink_frame +
         (request.block_fn + GSM_UA_FN_MODULUS - uplink_fn) %
             GSM_UA_FN_MODULUS) * 5000u +
                      (uint64_t)assignment.tn * 625u;
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner3, (target_start_qs + 21u) * 12u, NULL);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_facch_dl(&cobba_owner4, &request) == 1);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_facch_dl_ledger(&cobba_owner5, &dl);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner6, &clock);
    assert(dl.block_start_qs == target_start_qs &&
           dl.block_start_qs + 21u ==
               clock.master_qs + clock.bts_phase_qs);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner7);

    /* Rebind after the first transaction so the independent delayed-window
     * case starts from the current immutable air epoch. */
    (void)configure_traffic_receiver();
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner8, &assignment) == 1);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner9, &clock);
    uplink_fn = (uint32_t)(((clock.master_qs + clock.bts_phase_qs) / 5000u) %
                           GSM_UA_FN_MODULUS);
    request.meta.block_fn = uplink_fn;
    request.meta.cfg_epoch = assignment.config_epoch;
    request.meta.source_seq++;
    request.meta.arfcn = assignment.arfcn;
    request.meta.bsic = assignment.bsic;
    request.meta.tn = assignment.tn;
    request.meta.subslot = assignment.subslot;
    request.meta.tsc = assignment.tsc;
    request.assignment_generation = assignment.generation;
    request.native_config_epoch = assignment.native_config_epoch;

    /* Arbitrary displacement fails closed; the next coding diagonal begins
     * on burst four of the missed bid-0 block and remains anchored to the
     * same UL evidence rather than poll time. */
    assert(cobba_rf_facch_dl_candidate(uplink_fn, 0u,
                                       &request.block_fn) == 1);
    request.block_fn = (request.block_fn + 1u) % GSM_UA_FN_MODULUS;
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_facch_dl(&cobba_owner10, &request) == 0);
    assert(cobba_rf_facch_dl_candidate(uplink_fn, 1u,
                                       &request.block_fn) == 1);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_facch_dl(&cobba_owner11, &request) == 1);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_facch_dl_ledger(&cobba_owner12, &dl);
    assert(dl.uplink_block_fn == uplink_fn &&
           dl.block_fn == request.block_fn && dl.pending == 1u &&
           dl.block_start_qs > clock.master_qs + clock.bts_phase_qs);
    const uint64_t start = (dl.block_start_qs - clock.bts_phase_qs) * GSM_QS_PER_MCU_CYCLE;
    const uint64_t end = (dl.block_active_end_qs - clock.bts_phase_qs) * GSM_QS_PER_MCU_CYCLE;
    assert(cobba_rf_next_wake(&g_test_rf_state) == start);
    cobba_rf_master_cycle(&cobba_owner12, start, NULL);
    assert(cobba_rf_next_wake(&g_test_rf_state) == end);
    cobba_rf_master_cycle(&cobba_owner12, end, NULL);
    assert(cobba_rf_next_wake(&g_test_rf_state) == UINT64_MAX);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner13);
}
