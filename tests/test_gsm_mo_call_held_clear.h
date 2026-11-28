/* Drive a fresh call to WAIT_PROCEEDING_ACK (SETUP consumed). */
static void drive_to_proceeding(GsmMoCall *call)
{
    GsmMoCallResult result;
    uint8_t u[GSM_MO_CALL_FRAME_BYTES];

    gsm_mo_call_init(call);
    assert(gsm_mo_call_configure_tch(call, 1u, 5u, 1u));
    service_sabm(u);
    assert(gsm_mo_call_prepare(call, u, &result));
    assert(gsm_mo_call_commit(call, &result));
    assert(gsm_mo_call_prepare_ciphering(call, &result));
    assert(gsm_mo_call_commit(call, &result));
    cm_complete(u);
    assert(gsm_mo_call_step(call, u, &result));
    setup_12345(u, 0x93u);
    assert(gsm_mo_call_step(call, u, &result));
    assert(call->state == GSM_MO_CALL_WAIT_PROCEEDING_ACK);
}

/* Real held-assignment acknowledgement must survive a remote rejection. */
static void test_held_network_clear_sequence(void)
{
    unsigned retuned;
    for (retuned = 0; retuned < 2; ++retuned) {
        GsmMoCall c, before;
        GsmMoCallResult r;
        uint8_t u[GSM_MO_CALL_FRAME_BYTES];
        unsigned seq;
        drive_to_proceeding(&c);
        rr_ack(u, 2u);
        assert(gsm_mo_call_step(&c, u, &r));
        assert(gsm_mo_call_admit_alerting_dwell(&c));
        assert(gsm_mo_call_prepare_assignment(&c, &r));
        assert(gsm_mo_call_commit(&c, &r));
        c.answer_hold = 1u;
        if (retuned) {
            traffic_sabm(u);
            assert(gsm_mo_call_step(&c, u, &r));
            assert(c.tx_ns == 0u && c.rx_ns == 0u);
        }
        assignment_complete(u);
        before = c;
        assert(gsm_mo_call_prepare(&c, u, &r));
        assert(!memcmp(&c, &before, sizeof c));
        assert(r.outbound[1] == 0x21u); /* ACK handset N(S)=0. */
        assert(gsm_mo_call_commit(&c, &r));
        assert(c.state == GSM_MO_CALL_WAIT_ASSIGNMENT && c.answer_hold);
        assert(c.tx_ns == 0u && c.rx_ns == 1u);
        /* T200 repost earns the same ACK, without consuming it twice. */
        u[1] = 0x10u;
        assert(gsm_mo_call_step(&c, u, &r));
        assert(r.outbound[1] == 0x31u && c.rx_ns == 1u);
        before = c;
        assert(gsm_mo_call_prepare_network_disconnect_early(&c, &r));
        assert(!memcmp(&c, &before, sizeof c));
        assert(r.outbound[1] == 0x20u); /* N(S)=0, N(R)=1. */
        seq = r.source_sequence;
        assert(gsm_mo_call_commit(&c, &r));
        assert(c.tx_ns == 1u && c.rx_ns == 1u);
        assert(!gsm_mo_call_admit_physical_delivery(
            &c, GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT, seq - 1u));
        assert(gsm_mo_call_admit_physical_delivery(
            &c, GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT, seq));
        release_frame(0x93u, 0x20u, u); /* Old N(S)=0 is stale. */
        assert_network_release_rejected_unchanged(
            &c, u, GSM_MO_CALL_REASON_BAD_MESSAGE);
        release_frame(0x93u, 0x22u, u); /* Real next N(S)=1, N(R)=1. */
        u[4] = 0x6du;
        assert(gsm_mo_call_prepare(&c, u, &r));
        assert(r.outbound[1] == 0x42u && r.outbound[4] == 0x2au);
        seq = r.source_sequence;
        assert(gsm_mo_call_commit(&c, &r));
        assert(c.tx_ns == 2u && c.rx_ns == 2u);
        assert(gsm_mo_call_admit_physical_delivery(
            &c, GSM_MO_CALL_DELIVERY_NETWORK_RELEASE_COMPLETE, seq));
        assert(gsm_mo_call_prepare_network_channel_release(&c, &r));
        seq = r.source_sequence;
        assert(gsm_mo_call_commit(&c, &r));
        assert(gsm_mo_call_admit_physical_delivery(
            &c, GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE, seq));
        disc_frame(u);
        assert(gsm_mo_call_prepare(&c, u, &r));
        seq = r.source_sequence;
        assert(gsm_mo_call_commit(&c, &r));
        assert(gsm_mo_call_admit_ua_delivery(&c, seq));
        assert(c.state == GSM_MO_CALL_RELEASED);
    }
}
