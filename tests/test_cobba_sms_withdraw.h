/* Real BTS queue/service proof: withdrawal cannot change another token,
 * stop an already-airborne block, or manufacture a delivery count. */
static void test_sms_future_withdrawal(void)
{
    CobbaRfBtsConfig c=cfg();
    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner owner=cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&owner,&c);
    cobba_rf_align_sch(&owner);
    activate_test_assignment();
    GsmBtsRxAssignment a;
    assert(cobba_rf_bts_rx_assignment_state(&owner,&a));
    CobbaRfSdcchDlRequest r=request(601u,51u);
    r.meta.cfg_epoch=a.config_epoch; r.assignment_generation=a.generation;
    r.native_config_epoch=a.native_config_epoch;
    assert(cobba_rf_bts_queue_sdcch_dl(&owner,&r));
    GsmBtsSdcchDl token=g_test_rf_state.bts.sdcch_dl.pub;
    GsmBtsSdcchDl wrong=token;
    wrong.source_seq++;
    assert(!cobba_rf_bts_withdraw_sdcch_dl(&owner,&wrong));
    wrong=token; wrong.provenance++;
    assert(!cobba_rf_bts_withdraw_sdcch_dl(&owner,&wrong));
    wrong=token; wrong.assignment_generation++;
    assert(!cobba_rf_bts_withdraw_sdcch_dl(&owner,&wrong));
    wrong=token; wrong.l2[22]^=1u;
    assert(!cobba_rf_bts_withdraw_sdcch_dl(&owner,&wrong));
    assert(!memcmp(&token,&g_test_rf_state.bts.sdcch_dl.pub,sizeof token));
    assert(cobba_rf_bts_withdraw_sdcch_dl(&owner,&token));
    assert(!g_test_rf_state.bts.sdcch_dl.valid && !g_test_rf_state.bts.sdcch_dl.pub.pending);
    assert(!g_test_rf_state.bts.sdcch_dl.pub.delivered && !g_test_rf_state.bts.sdcch_dl.pub.emitted);
    assert(!cobba_rf_bts_withdraw_sdcch_dl(&owner,&token));
    r.meta.source_seq++;
    assert(cobba_rf_bts_queue_sdcch_dl(&owner,&r));
    token=g_test_rf_state.bts.sdcch_dl.pub;
    uint64_t start=g_test_rf_state.bts.sdcch_dl.start_qs;
    uint64_t end=g_test_rf_state.bts.sdcch_dl.end_qs;
    /* Even before service updates flags, actual BTS time wins. */
    g_test_rf_state.bts.clock.qs=start-g_test_rf_state.bts_phase_qs;
    assert(!cobba_rf_bts_withdraw_sdcch_dl(&owner,&token));
    rf_sdcch_dl_service(&g_test_rf_state.bts,start);
    assert(g_test_rf_state.bts.sdcch_dl.pub.air_pending);
    assert(!cobba_rf_bts_withdraw_sdcch_dl(&owner,&token));
    rf_sdcch_dl_service(&g_test_rf_state.bts,end);
    assert(g_test_rf_state.bts.sdcch_dl.pub.delivered==1u);
    assert(!cobba_rf_bts_withdraw_sdcch_dl(&owner,&token));
    assert(g_test_rf_state.bts.sdcch_dl.pub.history_valid);

    assert(cobba_rf_bts_queue_page(&g_test_rf_state.bts,&g_test_rf_state.radio,
        &g_test_rf_state.handset,g_test_rf_state.bts_on,g_test_rf_state.bts_locked,
        g_test_rf_state.bts_phase_qs,"123456789012345"));
    GsmBtsPage page=g_test_rf_state.bts.page;
    assert(!cobba_rf_bts_withdraw_page(&owner,page.seq+1u,page.cfg_epoch));
    assert(!cobba_rf_bts_withdraw_page(&owner,page.seq,page.cfg_epoch+1u));
    assert(!memcmp(&page,&g_test_rf_state.bts.page,sizeof page));
    assert(cobba_rf_bts_withdraw_page(&owner,page.seq,page.cfg_epoch));
    assert(!g_test_rf_state.bts.page.pending && !g_test_rf_state.radio.page_wave_valid);
    assert(!g_test_rf_state.bts.page.delivered && !g_test_rf_state.bts.page.emitted);
    assert(!cobba_rf_bts_withdraw_page(&owner,page.seq,page.cfg_epoch));
    assert(cobba_rf_bts_queue_page(&g_test_rf_state.bts,&g_test_rf_state.radio,
        &g_test_rf_state.handset,g_test_rf_state.bts_on,g_test_rf_state.bts_locked,
        g_test_rf_state.bts_phase_qs,"123456789012345"));
    page=g_test_rf_state.bts.page;
    g_test_rf_state.bts.clock.qs=page.block_start_qs-g_test_rf_state.bts_phase_qs;
    assert(!cobba_rf_bts_withdraw_page(&owner,page.seq,page.cfg_epoch));
    rf_page_service(&g_test_rf_state.bts,&g_test_rf_state.radio,
        g_test_rf_state.bts_on,g_test_rf_state.bts_locked,page.block_start_qs-1u,
        page.block_start_qs,1);
    assert(g_test_rf_state.bts.page.air_pending && g_test_rf_state.radio.page_history_valid);
    assert(!cobba_rf_bts_withdraw_page(&owner,page.seq,page.cfg_epoch));
    rf_page_service(&g_test_rf_state.bts,&g_test_rf_state.radio,
        g_test_rf_state.bts_on,g_test_rf_state.bts_locked,page.block_start_qs,
        page.block_slot_end_qs,1);
    assert(g_test_rf_state.bts.page.delivered==1u && g_test_rf_state.radio.page_history_valid);
    assert(!cobba_rf_bts_withdraw_page(&owner,page.seq,page.cfg_epoch));
    puts("SMS withdrawal: exact future page/SDCCH, clock crossing, on-air and delivered history protected");
}
