/* Native fast reject on the setup bearer: ciphering must not strand CC. */
static void test_sdcch_early_reject(void)
{
    GsmCallP1Adapter a;
    EvidenceQueue q;
    GsmCallP1Evidence e;
    unsigned saved_calls = queue_calls;
    uint32_t saved_epoch = g_test_rf_state.bts.epoch;
    uint32_t saved_generation = g_test_rf_state.bts.assignment_generation;
    GsmBtsRxAssignment saved_assignment = g_test_rf_state.radio.rx_assignment;
    GsmBtsFacchDl saved_facch = facch_ledger;
    GsmBtsSdcchDl saved_sdcch = sdcch_ledger;
    GsmBtsPage saved_page = page_ledger;
    GsmBtsSacchDl saved_sacch = sacch_ledger;
    /* This scenario starts with a drained physical transport, independent
     * of ledger backpressure left by the preceding fixtures. */
    memset(&facch_ledger, 0, sizeof facch_ledger);
    memset(&sdcch_ledger, 0, sizeof sdcch_ledger);
    memset(&page_ledger, 0, sizeof page_ledger);
    memset(&sacch_ledger, 0, sizeof sacch_ledger);
    memset(&q, 0, sizeof q);
    a.rf = &g_test_rf_state;
    gsm_call_p1_init(&a, next, &q);
    seed_sdcch_setup(&a);
    a.mt_call.state = GSM_MT_CALL_WAIT_CIPHER_COMPLETE;
    a.mt_call.tx_ns = a.mt_call.rx_ns = 2u;
    memset(facch_queued, 0, sizeof facch_queued);
    facch_queue_calls = 0u;
    queue_calls = 0u;
    queue_enabled = 0;
    disconnect17_frame(&e, 1u, 4410u);
    e.channel_type = 8u;
    e.ul.l2[1] = 0x44u;
    q.e[q.n++] = e;
    assert(!gsm_call_p1_service(&a, 1u) &&
           a.mt_call.state == GSM_MT_CALL_WAIT_CIPHER_COMPLETE &&
           a.call.stage == GSM_CALL_ALERTING && !a.link_clear_remote && !queue_calls);
    /* Real T200 repost after backpressure; only its admitted response commits. */
    queue_enabled = 1;
    e.sequence = 2u; e.ul.l2[1] = 0x54u;
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1u) == 1 &&
           a.mt_call.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
           a.call.stage == GSM_CALL_FAILED && a.link_clear_remote &&
           a.mt_call.tx_ns == 3u && a.mt_call.rx_ns == 3u &&
           a.mt_call.clear_cause_valid && a.mt_call.clear_cause == 17u);
    assert(queue_calls == 1u && !facch_queue_calls && !a.release.pending &&
           queued[0].l2[4] == 0x2du && queued[0].l2[1] == 0x74u);
    assignment_complete_frame(&e, 3u, 4460u); e.channel_type = 8u;
    memset(e.ul.l2, GSM_MT_CALL_FILL, sizeof e.ul.l2);
    e.ul.l2[0] = 1u; e.ul.l2[1] = 0x66u; e.ul.l2[2] = 0x09u;
    e.ul.l2[3] = 0x06u; e.ul.l2[4] = 0x32u;
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1u) == 1 &&
           a.mt_call.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
           a.call.stage == GSM_CALL_FAILED && a.mt_call.rx_ns == 4u &&
           queue_calls == 2u && queued[1].l2[0] == 1u && queued[1].l2[1] == 0x81u);
    e.sequence = 4u; e.ul.l2[1] = 0x76u;
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1u) == 1 && a.mt_call.rx_ns == 4u &&
           queue_calls == 3u && queued[2].l2[1] == 0x91u);
    release_complete_6a_frame(&e, 5u, 4510u);
    e.channel_type = 8u; e.ul.l2[1] = 0x68u;
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1u) == 1 &&
           a.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
           a.call.stage == GSM_CALL_IDLE && a.channel_release.pending &&
           queue_calls == 4u && queued[3].l2[4] == 0x0du);
    mt_test_current_assignment(&a);
    mt_test_sdcch_delivery(&queued[3]);
    (void)gsm_call_p1_service_tick(&a);
    assert(!a.channel_release.pending);
    disc_frame(&e, 6u, 4560u); e.channel_type = 8u;
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1u) == 1 &&
           a.mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY && a.release_ua.pending);
    mt_test_require_sdcch_ua(&a, &queued[4]);
    assert(a.mt_call.state == GSM_MT_CALL_RELEASED && a.call.stage == GSM_CALL_IDLE &&
           !a.release.pending && !a.channel_release.pending && !a.release_ua.pending &&
           !a.sacch_stream_on && queue_calls == 5u && queued[4].l2[1] == 0x73u);
    sdcch_ledger.pending = 1u;
    assert(!gsm_call_p1_rearm(&a));
    sdcch_ledger.pending = 0u; sdcch_ledger.air_pending = 1u;
    assert(!gsm_call_p1_rearm(&a));
    sdcch_ledger.air_pending = 0u;
    assert(gsm_call_p1_rearm(&a) && a.mt_call.state == GSM_MT_CALL_READY &&
           gsm_call_p1_provision(&a, "123456789"));
    g_test_rf_state.bts.epoch = saved_epoch;
    g_test_rf_state.bts.assignment_generation = saved_generation;
    g_test_rf_state.radio.rx_assignment = saved_assignment;
    queue_calls = saved_calls;
    facch_ledger = saved_facch;
    sdcch_ledger = saved_sdcch;
    page_ledger = saved_page;
    sacch_ledger = saved_sacch;
    puts("call: fast SDCCH reject during ciphering, queue retry, complete tail and rearm PASS");
}
