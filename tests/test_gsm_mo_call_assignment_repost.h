/* Captured fourth-call uplink: 01 30 0D 06 29 00 ... .  Its N(R)=1
 * acknowledges CONNECT, but N(S)=0 still needs an RR response/F=1 before
 * the mobile can leave LAPDm timer recovery and send CONNECT ACK. */
static void test_mo_assignment_repost_waiting_connect(const GsmMoCall *waiting)
{
    uint8_t frame[GSM_MO_CALL_FRAME_BYTES];
    GsmMoCall call, before;
    GsmMoCallResult result;
    assert(waiting->state == GSM_MO_CALL_WAIT_CONNECT_ACK &&
           waiting->tx_ns == 1u && waiting->rx_ns == 1u);

    for (unsigned nr = 0u; nr <= 1u; ++nr) {
        for (unsigned pf = 0u; pf <= 1u; ++pf) {
            call = *waiting;
            memset(frame, GSM_MO_CALL_FILL, sizeof frame);
            frame[0] = 0x01u;
            frame[1] = (uint8_t)((nr << 5) | (pf << 4));
            frame[2] = 0x0du;
            frame[3] = 0x06u;
            frame[4] = 0x29u;
            frame[5] = 0x00u;
            for (unsigned repeat = 0u; repeat < 2u; ++repeat) {
                before = call;
                assert(gsm_mo_call_prepare(&call, frame, &result));
                assert(!memcmp(&call, &before, sizeof call));
                assert(result.after == GSM_MO_CALL_WAIT_CONNECT_ACK &&
                       result.delivery == GSM_MO_CALL_DELIVERY_NONE &&
                       result.outbound_valid && result.outbound[0] == 0x01u &&
                       result.outbound[1] == (uint8_t)(0x21u | (pf << 4)));
                assert(gsm_mo_call_commit(&call, &result));
                assert(call.state == GSM_MO_CALL_WAIT_CONNECT_ACK &&
                       call.tx_ns == 1u && call.rx_ns == 1u);
            }
            frame[1] = 0x50u; /* N(R)=2 is outside the one-frame send window. */
            before = call;
            assert(!gsm_mo_call_prepare(&call, frame, &result) &&
                   result.reason == GSM_MO_CALL_REASON_BAD_SEQUENCE);
            assert(!memcmp(&call, &before, sizeof call));
        }
    }

    /* A late, new RR I-frame consumes one receive slot without completing
     * CC. CONNECT ACK must then use that real receive frontier. */
    call = *waiting;
    memset(frame, GSM_MO_CALL_FILL, sizeof frame);
    frame[0] = 0x01u;
    frame[1] = 0x32u;
    frame[2] = 0x09u;
    frame[3] = 0x06u;
    frame[4] = 0x32u;
    assert(gsm_mo_call_prepare(&call, frame, &result) &&
           result.after == GSM_MO_CALL_WAIT_CONNECT_ACK &&
           result.outbound[0] == 0x01u && result.outbound[1] == 0x51u);
    assert(gsm_mo_call_commit(&call, &result) && call.rx_ns == 2u);
    frame[1] = 0x34u;
    frame[3] = call.cc_mobile_ti_pd;
    frame[4] = 0x0fu;
    assert(gsm_mo_call_prepare(&call, frame, &result) &&
           result.after == GSM_MO_CALL_ACTIVE &&
           result.outbound[0] == 0x01u && result.outbound[1] == 0x71u);

    call = *waiting;
    memset(frame, GSM_MO_CALL_FILL, sizeof frame);
    frame[0] = 0x03u;
    frame[1] = 0x31u;
    frame[2] = 0x01u;
    before = call;
    assert(gsm_mo_call_prepare(&call, frame, &result) && result.supervisory &&
           !result.outbound_valid && result.after == GSM_MO_CALL_WAIT_CONNECT_ACK);
    assert(gsm_mo_call_commit(&call, &result) &&
           !memcmp(&call, &before, sizeof call));
}

static void mo_connect_clear_i(uint8_t *frame, const GsmMoCall *call,
                                uint8_t type)
{
    unsigned length = type == 0x25u ? 5u : 2u;
    memset(frame, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
    frame[0] = 0x01u;
    frame[1] = (uint8_t)((call->rx_ns << 1) | (call->tx_ns << 5) | 0x10u);
    frame[2] = (uint8_t)((length << 2) | 1u);
    frame[3] = call->cc_mobile_ti_pd;
    frame[4] = type;
    if (length == 5u) {
        frame[5] = 0x02u; frame[6] = 0xe0u; frame[7] = 0x90u;
    }
}

/* A connecting call can fail or be cancelled before CC acknowledgement.
 * Both origins must run genuine clearing, including an in-flight RR repost. */
static void test_mo_connect_wait_clearing(const GsmMoCall *waiting)
{
    /* A release-tail timeout cannot drop an unacknowledged CONNECT. */
    GsmMoCall protected = *waiting;
    assert(!gsm_mo_call_admit_release_timeout(&protected) &&
           !memcmp(&protected, waiting, sizeof protected));
    uint8_t frame[GSM_MO_CALL_FRAME_BYTES];
    for (unsigned network = 0u; network < 2u; ++network) {
        GsmMoCall call = *waiting, before = call;
        GsmMoCallResult result;
        unsigned sequence;
        GsmMoCallDelivery delivery;
        if (network) {
            assert(gsm_mo_call_prepare_network_disconnect_early(&call, &result));
            delivery = GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT;
        } else {
            mo_connect_clear_i(frame, &call, 0x25u);
            assert(gsm_mo_call_prepare(&call, frame, &result));
            delivery = GSM_MO_CALL_DELIVERY_RELEASE;
        }
        assert(!memcmp(&call, &before, sizeof call) && result.delivery == delivery);
        sequence = result.source_sequence;
        assert(gsm_mo_call_commit(&call, &result));
        assert(call.tx_ns == 2u && call.rx_ns == (network ? 1u : 2u));
        before = call;
        assert(!gsm_mo_call_admit_physical_delivery(&call, delivery, sequence + 1u));
        assert(!memcmp(&call, &before, sizeof call));
        assert(gsm_mo_call_admit_physical_delivery(&call, delivery, sequence));
        if (network) {
            /* The RR response must still end timer recovery during clear;
             * it does not stand in for the handset's CC RELEASE. */
            memset(frame, GSM_MO_CALL_FILL, sizeof frame);
            frame[0] = 0x01u; frame[1] = 0x50u; frame[2] = 0x0du;
            frame[3] = 0x06u; frame[4] = 0x29u; frame[5] = 0x00u;
            assert(gsm_mo_call_prepare(&call, frame, &result) &&
                   result.after == GSM_MO_CALL_WAIT_NETWORK_RELEASE &&
                   result.outbound[0] == 0x01u && result.outbound[1] == 0x31u);
            assert(gsm_mo_call_commit(&call, &result) &&
                   call.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE &&
                   call.rx_ns == 1u && call.tx_ns == 2u);
        }
        mo_connect_clear_i(frame, &call, network ? 0x6du : 0x6au);
        assert(gsm_mo_call_prepare(&call, frame, &result));
        sequence = result.source_sequence; delivery = result.delivery;
        assert(gsm_mo_call_commit(&call, &result));
        assert(gsm_mo_call_admit_physical_delivery(&call, delivery, sequence));
        if (network) {
            assert(call.state == GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE);
            assert(gsm_mo_call_prepare_network_channel_release(&call, &result));
            sequence = result.source_sequence;
            assert(gsm_mo_call_commit(&call, &result));
            assert(gsm_mo_call_admit_physical_delivery(&call,
                GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE, sequence));
        }
        assert(call.state == GSM_MO_CALL_WAIT_DISC);
        memset(frame, GSM_MO_CALL_FILL, sizeof frame);
        frame[0] = 0x01u; frame[1] = 0x53u; frame[2] = 0x01u;
        assert(gsm_mo_call_prepare(&call, frame, &result));
        sequence = result.source_sequence;
        assert(gsm_mo_call_commit(&call, &result));
        assert(gsm_mo_call_admit_ua_delivery(&call, sequence));
        assert(call.state == GSM_MO_CALL_RELEASED && !call.traffic_link_admitted);
    }
}
