/* A held network CONNECT can already be in the air when the handset reposts
 * ASSIGNMENT COMPLETE. Its physical delivery must unblock the queued RR. */
static void test_mo_assignment_rr_during_connect(const GsmMoCallP1Adapter *waiting)
{
    GsmMoCallP1Adapter a = *waiting;
    const CobbaRfFacchDlRequest saved_request = last_facch;
    const GsmBtsFacchDl saved_ledger = facch_ledger;
    const unsigned saved_queued = queue_count, saved_attempts = facch_queue_attempts;
    const GsmMoPendingDl connect = a.pending;
    unsigned seq = (unsigned)a.last_sequence + 1u;
    uint8_t l2[GSM_MO_CALL_FRAME_BYTES];

    assignment_complete(l2);
    CobbaRfP1Event event = ul_event(seq++, 8, 11, 14, 1, connect.block_fn,
                                    GSM_UL_LAPDM_I, l2);
    assert(!gsm_mo_call_p1_service_event(&a, &event));
    assert(a.retry_valid && !memcmp(&a.pending, &connect, sizeof connect) &&
           queue_count == saved_queued && facch_queue_attempts == saved_attempts);

    event = facch_delivery(seq++, 8, 11, 14, connect.delivery_fn, 0);
    ++event.ul.meta.source_seq;
    assert(!gsm_mo_call_p1_service_event(&a, &event) && a.pending.pending);
    event = facch_delivery(seq++, 8, 11, 14, connect.delivery_fn, 0);
    assert(gsm_mo_call_p1_service_event(&a, &event));
    assert(a.connect_delivered && !a.pending.pending && a.retry_valid && !a.active);

    assert(gsm_mo_call_p1_service_tick(&a) > 0);
    assert(!a.retry_valid && a.pending.pending && a.rr_result_pending &&
           last_facch.l2[0] == 0x01u && last_facch.l2[1] == 0x21u);
    event = facch_delivery(seq++, 8, 11, 14, a.pending.delivery_fn, 0);
    assert(gsm_mo_call_p1_service_event(&a, &event));
    assert(a.connect_delivered && !a.pending.pending && !a.rr_result_pending &&
           a.call.state == GSM_MO_CALL_WAIT_CONNECT_ACK && !a.active);

    last_facch = saved_request;
    facch_ledger = saved_ledger;
    queue_count = saved_queued;
    facch_queue_attempts = saved_attempts;
}

/* Continue the promoted-bearer fixture after CONNECT was delivered. */
static void test_mo_connect_assignment_reposts(GsmMoCallP1Adapter *a,
                                              unsigned *sequence,
                                              CobbaRfP1Event *previous)
{
    CobbaRfP1Event e = *previous, bad;
    uint8_t l2[GSM_MO_CALL_FRAME_BYTES];
    for (unsigned repost = 0; repost < 2u; ++repost) {
        unsigned before_source = a->call.source_sequence;
        uint32_t fn = e.block_fn + 13u;
        assignment_complete(l2); l2[1] = 0x30u;
        e = ul_event((*sequence)++, 8, 11, 14, 1, fn, GSM_UL_LAPDM_I, l2);
        if (repost) {
            GsmMoCallResult prepared;
            queue_ok = 0;
            assert(!gsm_mo_call_p1_service_event(a, &e));
            assert(a->retry_valid && !a->pending.pending &&
                   a->call.source_sequence == before_source && !a->active);
            prepared = a->retry_result;
            (void)gsm_mo_call_p1_service_tick(a);
            assert(a->retry_valid && !a->pending.pending &&
                   !memcmp(&prepared, &a->retry_result, sizeof prepared));
            queue_ok = 1;
            (void)gsm_mo_call_p1_service_tick(a);
            assert(!a->retry_valid);
        } else {
            assert(gsm_mo_call_p1_service_event(a, &e));
        }
        assert(a->pending.pending && a->rr_result_pending &&
               a->call.state == GSM_MO_CALL_WAIT_CONNECT_ACK &&
               a->call.source_sequence == before_source &&
               !a->connect_ack_seen && !a->connect_rr_result_pending && !a->active);
        assert(last_facch.l2[0] == 0x01u && last_facch.l2[1] == 0x31u);
        bad = facch_delivery((*sequence)++, 8, 12, 14,
                             last_facch.block_fn + 7u, 0);
        assert(!gsm_mo_call_p1_service_event(a, &bad) && a->rr_result_pending);
        bad = facch_delivery((*sequence)++, 8, 11, 14,
                             last_facch.block_fn + 7u, 0);
        bad.ul.l2[1] ^= 0x20u;
        assert(!gsm_mo_call_p1_service_event(a, &bad) && a->rr_result_pending);
        e = facch_delivery((*sequence)++, 8, 11, 14,
                           last_facch.block_fn + 7u, 0);
        assert(gsm_mo_call_p1_service_event(a, &e));
        assert(!a->pending.pending && !a->rr_result_pending && a->connect_delivered &&
               a->call.state == GSM_MO_CALL_WAIT_CONNECT_ACK && a->call.rx_ns == 1u &&
               a->call.tx_ns == 1u && !a->connect_ack_seen && !a->active);
    }
    *previous = e;
}

/* The handset's CONNECT ACK can arrive before a retransmitted ASSIGNMENT
 * COMPLETE's already queued RR finishes on air. Preserve both replies. */
static void test_mo_connect_ack_during_assignment_rr(const GsmMoCallP1Adapter *waiting,
                                                     const CobbaRfP1Event *previous)
{
    GsmMoCallP1Adapter a = *waiting;
    CobbaRfFacchDlRequest saved_request = last_facch;
    GsmBtsFacchDl saved_ledger = facch_ledger;
    unsigned saved_queued = queue_count, saved_attempts = facch_queue_attempts;
    unsigned seq = (unsigned)a.last_sequence + 1u;
    uint8_t l2[GSM_MO_CALL_FRAME_BYTES];

    assignment_complete(l2);
    CobbaRfP1Event e = ul_event(seq++, 8, 11, 14, 1, previous->block_fn + 13u,
                                 GSM_UL_LAPDM_I, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(a.pending.pending && a.rr_result_pending && !a.active);
    const uint64_t rr_source = a.pending.source_sequence;
    const uint32_t rr_delivery = a.pending.delivery_fn;
    const unsigned rr_result = a.rr_result.source_sequence;

    connect_ack(l2);
    l2[1] = 0x22u; /* The real handset sent N(S)=1, N(R)=1, P=0. */
    e = ul_event(seq++, 8, 11, 14, 1, e.block_fn + 9u, GSM_UL_LAPDM_I, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(a.retry_valid && a.pending.source_sequence == rr_source &&
           a.rr_result_pending && !a.connect_rr_result_pending && !a.active);

    e = facch_delivery(seq++, 8, 11, 14, rr_delivery, 0);
    ++e.ul.meta.source_seq;
    assert(!gsm_mo_call_p1_service_event(&a, &e));
    assert(a.retry_valid && a.pending.source_sequence == rr_source &&
           a.rr_result_pending);
    e = facch_delivery(seq++, 8, 11, 14, rr_delivery, 0);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(!a.pending.pending && !a.rr_result_pending && a.retry_valid &&
           a.call.source_sequence == rr_result && !a.active);

    assert(gsm_mo_call_p1_service_tick(&a) > 0);
    assert(!a.retry_valid && a.pending.pending && a.connect_rr_result_pending &&
           a.connect_ack_nr == 1u && !a.active);
    assert(last_facch.l2[0] == 0x01u && last_facch.l2[1] == 0x41u);
    e = facch_delivery(seq++, 8, 11, 14, a.pending.delivery_fn, 0);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(a.active && a.connect_rr_delivered &&
           a.call.state == GSM_MO_CALL_ACTIVE && a.call.tx_ns == 1u && a.call.rx_ns == 2u);

    last_facch = saved_request; facch_ledger = saved_ledger;
    queue_count = saved_queued; facch_queue_attempts = saved_attempts;
}

/* The same admitted bearer can clear before CONNECT ACK.  Use a copy of
 * the genuine waiting fixture and restore only the fake radio backend. */
static void test_mo_connect_wait_clear_adapter(const GsmMoCallP1Adapter *waiting,
                                               unsigned *sequence,
                                               const CobbaRfP1Event *previous)
{
    CobbaRfFacchDlRequest saved_request = last_facch;
    GsmBtsFacchDl saved_ledger = facch_ledger;
    unsigned saved_queued = queue_count, saved_attempts = facch_queue_attempts;
    for (unsigned network = 0u; network < 2u; ++network) {
        GsmMoCallP1Adapter a = *waiting;
        CobbaRfP1Event e;
        uint8_t l2[GSM_MO_CALL_FRAME_BYTES];
        uint32_t fn = previous->block_fn + 13u;
        assert(!a.active && !a.connect_ack_seen && !a.pending.pending);
        if (network) {
            assert(gsm_mo_call_p1_start_network_clear(&a, fn));
            assert(last_facch.l2[4] == 0x25u);
        } else {
            memset(l2, GSM_MO_CALL_FILL, sizeof l2);
            l2[0] = 0x01u;
            l2[1] = (uint8_t)((a.call.rx_ns << 1) | (a.call.tx_ns << 5));
            l2[2] = 0x15u; l2[3] = a.call.cc_mobile_ti_pd;
            l2[4] = 0x25u; l2[5] = 2u; l2[6] = 0xe0u; l2[7] = 0x90u;
            e = ul_event((*sequence)++, 8, 11, 14, 1, fn, GSM_UL_LAPDM_I, l2);
            assert(gsm_mo_call_p1_service_event(&a, &e));
            assert(last_facch.l2[4] == 0x2du);
        }
        assert(a.pending.pending && !a.active && !a.connect_ack_seen &&
               a.call.tx_ns == 2u && a.call.rx_ns == (network ? 1u : 2u));
        e = facch_delivery((*sequence)++, 8, 11, 14,
                           last_facch.block_fn + 7u, 0);
        assert(gsm_mo_call_p1_service_event(&a, &e));
        assert(!a.pending.pending && !a.active && !a.connect_ack_seen &&
               a.call.state == (network ? GSM_MO_CALL_WAIT_NETWORK_RELEASE
                                        : GSM_MO_CALL_WAIT_RELEASE_COMPLETE));
        if (network) {
            unsigned source = a.call.source_sequence;
            assignment_complete(l2); l2[1] = 0x50u;
            e = ul_event((*sequence)++, 8, 11, 14, 1,
                         e.block_fn + 13u, GSM_UL_LAPDM_I, l2);
            assert(gsm_mo_call_p1_service_event(&a, &e));
            assert(a.pending.pending && a.rr_result_pending &&
                   a.call.source_sequence == source &&
                   last_facch.l2[0] == 0x01u && last_facch.l2[1] == 0x31u);
            e = facch_delivery((*sequence)++, 8, 11, 14,
                               last_facch.block_fn + 7u, 0);
            assert(gsm_mo_call_p1_service_event(&a, &e));
            assert(!a.pending.pending && !a.rr_result_pending &&
                   a.call.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE &&
                   a.call.rx_ns == 1u && a.call.tx_ns == 2u &&
                   !a.active && !a.connect_ack_seen);
        }
        last_facch = saved_request; facch_ledger = saved_ledger;
        queue_count = saved_queued; facch_queue_attempts = saved_attempts;
    }
}
