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

static void drive_to_assignment(GsmMoCall *call)
{
    GsmMoCallResult r;
    uint8_t u[GSM_MO_CALL_FRAME_BYTES];
    drive_to_proceeding(call);
    rr_ack(u, 2u);
    assert(gsm_mo_call_step(call, u, &r));
    assert(gsm_mo_call_admit_alerting_dwell(call));
    assert(gsm_mo_call_prepare_assignment(call, &r));
    assert(gsm_mo_call_commit(call, &r));
    assert(call->state == GSM_MO_CALL_WAIT_ASSIGNMENT);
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
        drive_to_assignment(&c);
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
        if (retuned) {
            /* NME-3 5.13 A sends the optional normal clearing cause. */
            const uint8_t cause[] = {0x08u, 0x02u, 0xe0u, 0x90u};
            memcpy(u + 5, cause, sizeof cause);
            u[2] = 0x19u;
            for (unsigned i = 2; i < 9; ++i) {
                const uint8_t mask = i == 2 ? 4u : 1u;
                u[i] ^= mask;
                assert_network_release_rejected_unchanged(
                    &c, u, GSM_MO_CALL_REASON_BAD_MESSAGE);
                u[i] ^= mask;
            }
        }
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

/* The promoted bearer also requires a matching radio transaction. Once
 * admitted, it must put exactly the same UA and RR or CONNECT on the air. */
static void test_assignment_reply_on_both_bearers(void)
{
    const GsmMoCallTarget t = {
        .valid = 1u, .channel_type = 1u, .tn = 1u, .tsc = 5u, .bsic = 3u,
        .logical_channel = 0xc1u, .arfcn = 1u, .target_generation = 8u,
        .serving_generation = 7u, .serving_config_epoch = 11u,
        .native_config_epoch = 14u, .source_seq = 2u, .transaction_seq = 6u
    };
    GsmMoCallTarget stale = t;
    ++stale.transaction_seq;
    for (unsigned flags = 0; flags < 4; ++flags) {
        unsigned held = flags & 1u, poll = (flags >> 1) << 4;
        GsmMoCall direct, changed;
        GsmMoCallResult a, b;
        uint8_t u[GSM_MO_CALL_FRAME_BYTES], expected[GSM_MO_CALL_FRAME_BYTES];
        drive_to_assignment(&direct);
        direct.answer_hold = held;
        direct.source_sequence = ~0u;
        changed = direct;
        assert(gsm_mo_call_admit_target_assignment(&changed, &t));
        assert(gsm_mo_call_admit_target_sabm(&changed, &t));
        traffic_sabm(u);
        u[sizeof u - 1u] = 0;
        assert(!gsm_mo_call_prepare(&direct, u, &a));
        assert(!gsm_mo_call_prepare_target_sabm(&changed, u, &t, &b));
        traffic_sabm(u);
        assert(gsm_mo_call_prepare(&direct, u, &a));
        assert(gsm_mo_call_prepare_target_sabm(&changed, u, &t, &b));
        assert(a.rebase_traffic && b.rebase_traffic);
        assert(a.source_sequence == 1u && b.source_sequence == 1u);
        assert(!memcmp(a.outbound, b.outbound, sizeof a.outbound));
        assert(!gsm_mo_call_commit(&changed, &b));
        assert(gsm_mo_call_admit_target_ua(&changed, &t));
        assert(gsm_mo_call_commit(&direct, &a));
        assert(gsm_mo_call_commit(&changed, &b));

        GsmMoCall before = changed;
        assignment_complete(u);
        u[1] = 2u;
        assert(!gsm_mo_call_prepare_target_assignment_complete(&changed, u, &t, &b));
        assert(b.reason == GSM_MO_CALL_REASON_BAD_SEQUENCE);
        u[1] = (uint8_t)poll;
        assert(!gsm_mo_call_prepare_target_assignment_complete(&changed, u, &stale, &b));
        assert(b.reason == GSM_MO_CALL_REASON_OUT_OF_ORDER);
        assert(gsm_mo_call_prepare(&direct, u, &a));
        assert(gsm_mo_call_prepare_target_assignment_complete(&changed, u, &t, &b));
        assert(!memcmp(&changed, &before, sizeof changed));
        assert(!a.target_promote && b.target_promote);
        assert(a.outbound_valid && b.outbound_valid && a.after == b.after);
        fill(expected);
        if (held) {
            expected[0] = 0x01u;
            expected[1] = (uint8_t)(0x21u | poll);
            expected[2] = 0x01u;
            assert(a.after == GSM_MO_CALL_WAIT_ASSIGNMENT);
        } else {
            const uint8_t connect[] = {0x03u, 0x20u, 0x09u, 0x13u, 0x07u};
            memcpy(expected, connect, sizeof connect);
            assert(a.after == GSM_MO_CALL_WAIT_CONNECT_ACK);
        }
        assert(!memcmp(a.outbound, expected, sizeof expected));
        assert(!memcmp(b.outbound, expected, sizeof expected));
        assert(!gsm_mo_call_commit(&changed, &b));
        assert(gsm_mo_call_admit_target_promotion(&changed, &b, &t));
        assert(gsm_mo_call_commit(&direct, &a));
        assert(gsm_mo_call_commit(&changed, &b));
        assert(direct.rx_ns == 1u && changed.rx_ns == 1u);
        assert(direct.tx_ns == !held && changed.tx_ns == !held);
    }
}
