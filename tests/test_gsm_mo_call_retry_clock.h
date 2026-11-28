/* The real zero-delay answer capture retained ALERTING at FN3184 after
 * its SDCCH opportunity expired. Exercise that deferred-send contract,
 * including FN wrap, without changing the prepared message or transaction. */
static void test_stale_alerting_retry_clock(const GsmMoCallP1Adapter *seed)
{
    CobbaRfState *rf = seed->rf;
    uint64_t saved_qs = rf->bts.clock.qs;
    uint32_t saved_phase = rf->bts_phase_qs;
    int saved_rpf = rf->radio.acquisition.rpf;
    unsigned saved_count = queue_count;
    CobbaRfSdcchDlRequest saved_sdcch = last_sdcch;
    for (unsigned wrap = 0; wrap < 2u; ++wrap) {
        GsmMoCallP1Adapter a = *seed;
        GsmMoCallResult prepared;
        uint64_t initial = wrap ? GSM_UA_FN_MODULUS - 120u : 67880u;
        uint64_t later = wrap ? GSM_UA_FN_MODULUS + 25u : 70000u;
        uint32_t expected;
        rf->radio.acquisition.rpf = 5000;
        rf->bts_phase_qs = 0u;
        rf->bts.clock.qs = initial * 5000u;
        queue_ok = 0;
        assert(!gsm_mo_call_p1_emit_held_alerting(&a, (uint32_t)initial));
        assert(a.retry_valid && !a.pending.pending &&
               a.call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK);
        prepared = a.retry_result;
        rf->bts.clock.qs = later * 5000u;
        sdcch_clock_guard = 1;
        /* Still busy: the immutable response and protocol state survive. */
        (void)gsm_mo_call_p1_service_tick(&a);
        assert(a.retry_valid && !a.pending.pending &&
               a.call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
               a.next_tx_source_sequence == seed->next_tx_source_sequence &&
               !memcmp(&prepared, &a.retry_result, sizeof prepared));
        queue_ok = 1;
        (void)gsm_mo_call_p1_service_tick(&a);
        assert(!a.retry_valid && a.pending.pending &&
               a.call.state == GSM_MO_CALL_WAIT_ALERTING_DWELL);
        assert(gsm_ua_next_sdcch8_block_after(
            (uint32_t)(later % GSM_UA_FN_MODULUS), &expected));
        assert(a.pending.block_fn == expected &&
               !memcmp(a.pending.l2, prepared.outbound, sizeof a.pending.l2) &&
               a.call.source_sequence == prepared.source_sequence &&
               a.next_tx_source_sequence == seed->next_tx_source_sequence + 1u);
        sdcch_clock_guard = 0;
    }
    rf->bts.clock.qs = saved_qs;
    rf->bts_phase_qs = saved_phase;
    rf->radio.acquisition.rpf = saved_rpf;
    queue_count = saved_count;
    last_sdcch = saved_sdcch;
    queue_ok = 1;
    puts("mo-adapter: deferred ALERTING uses live BTS clock across FN wrap PASS");
}

static void test_stale_connect_retry_clock(const GsmMoCallP1Adapter *seed)
{
    CobbaRfState *rf = seed->rf;
    uint64_t saved_qs = rf->bts.clock.qs;
    uint32_t saved_phase = rf->bts_phase_qs;
    int saved_rpf = rf->radio.acquisition.rpf;
    unsigned saved_count = queue_count, saved_attempts = facch_queue_attempts;
    CobbaRfFacchDlRequest saved_facch = last_facch;
    for (unsigned wrap = 0; wrap < 2u; ++wrap) {
        GsmMoCallP1Adapter a = *seed;
        GsmMoCallResult prepared;
        uint64_t initial = wrap ? GSM_UA_FN_MODULUS - 120u : 67950u;
        uint64_t later = wrap ? GSM_UA_FN_MODULUS + 25u : 70000u;
        uint32_t expected;
        rf->radio.acquisition.rpf = 5000;
        rf->bts_phase_qs = 0u;
        rf->bts.clock.qs = initial * 5000u;
        queue_ok = 0;
        assert(!gsm_mo_call_p1_emit_held_connect(&a, (uint32_t)initial));
        assert(a.retry_valid && !a.pending.pending);
        prepared = a.retry_result;
        rf->bts.clock.qs = later * 5000u;
        sdcch_clock_guard = 1;
        (void)gsm_mo_call_p1_service_tick(&a);
        assert(a.retry_valid && !a.pending.pending &&
               a.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               !memcmp(&prepared, &a.retry_result, sizeof prepared));
        queue_ok = 1;
        (void)gsm_mo_call_p1_service_tick(&a);
        assert(!a.retry_valid && a.pending.pending &&
               a.call.state == GSM_MO_CALL_WAIT_CONNECT_ACK);
        assert(cobba_rf_facch_dl_candidate(
            (uint32_t)(later % GSM_UA_FN_MODULUS), 0u, &expected));
        assert(a.pending.block_fn == expected &&
               !memcmp(a.pending.l2, prepared.outbound, sizeof a.pending.l2) &&
               a.call.source_sequence == prepared.source_sequence &&
               a.next_tx_source_sequence == seed->next_tx_source_sequence + 1u);
        sdcch_clock_guard = 0;
    }
    rf->bts.clock.qs = saved_qs;
    rf->bts_phase_qs = saved_phase;
    rf->radio.acquisition.rpf = saved_rpf;
    queue_count = saved_count;
    facch_queue_attempts = saved_attempts;
    last_facch = saved_facch;
    queue_ok = 1;
    puts("mo-adapter: deferred CONNECT uses live BTS clock across FN wrap PASS");
}
