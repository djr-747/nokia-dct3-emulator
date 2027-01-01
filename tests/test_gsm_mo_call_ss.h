/* Use the real two-frame NME-3 REGISTER. The radio owner must keep
 * this on SDCCH all the way through release and DISC/UA. */
static void test_mo_ss(void)
{
    static const uint8_t first[] = {
        1,0x22,0x53,0x1b,0x7b,0x1c,19,0xa1,17,2,1,1,2,1,10,0x30,9,4,1,0x21,0x84,4,0x81
    };
    static const uint8_t last[] = {1,0x24,0x19,0x21,0x43,0xf5,0x7f,1,0};
    GsmMoCall call;
    GsmMoCallResult r;
    uint8_t u[GSM_MO_CALL_FRAME_BYTES];
    gsm_mo_call_init(&call);
    service_sabm(u);
    u[5] = 8;
    assert(gsm_mo_call_service_request(u) == GSM_MO_SERVICE_SS);
    assert(!gsm_mo_call_prepare(&call, u, &r));
    call.ss_enabled = 1;
    assert(gsm_mo_call_step(&call, u, &r));
    assert(gsm_mo_call_prepare_ciphering(&call, &r));
    assert(gsm_mo_call_commit(&call, &r));
    cm_complete(u);
    assert(gsm_mo_call_step(&call, u, &r));
    assert(call.state == GSM_MO_CALL_WAIT_SETUP);
    assert(gsm_mo_call_step(&call, first, &r));
    assert(gsm_mo_call_step(&call, first, &r));
    assert(call.setup_len == 20 && call.rx_ns == 2);
    fill(u);
    memcpy(u, last, sizeof last);
    assert(gsm_mo_call_prepare(&call, u, &r));
    assert(!call.ss.reply.length && r.ss.sent == 20 && r.ss.reply.operation == 10);
    assert(r.outbound[0] == 3 && r.outbound[1] == 0x62 && r.outbound[2] == 0x53);
    GsmMoCallResult bad = r;
    bad.outbound[9] ^= 1;
    assert(!gsm_mo_call_commit(&call, &bad));
    bad = r;
    ++bad.ss.sent;
    assert(!gsm_mo_call_commit(&call, &bad));
    assert(gsm_mo_call_commit(&call, &r));
    assert(!gsm_mo_call_commit(&call, &r));
    assert(!call.traffic_link_admitted && !call.called_number[0] && !call.cc_ti_pd_valid);
    assert(call.state == GSM_MO_CALL_WAIT_SS_ACK && call.tx_ns == 2 && call.rx_ns == 3);
    uint8_t sent[sizeof u];
    memcpy(sent, r.outbound, sizeof sent);
    u[1] |= 0x10;
    assert(gsm_mo_call_step(&call, u, &r));
    assert(!memcmp(sent, r.outbound, sizeof sent) && call.tx_ns == 2 && call.rx_ns == 3);
    rr_ack(u, 4);
    assert(!gsm_mo_call_prepare(&call, u, &r));
    while (call.ss.sent < call.ss.reply.length) {
        unsigned pos = call.ss.sent;
        rr_ack(u, call.tx_ns);
        assert(gsm_mo_call_step(&call, u, &r));
        assert(call.ss.sent > pos && call.rx_ns == 3);
        assert((r.outbound[2] >> 2) == call.ss.sent - pos);
        assert(!memcmp(r.outbound + 3, call.ss.reply.l3 + pos, call.ss.sent - pos));
        memcpy(sent, r.outbound, sizeof sent);
        assert(gsm_mo_call_step(&call, u, &r));
        assert(!memcmp(sent, r.outbound, sizeof sent));
    }
    assert(!(r.outbound[2] & 2));
    rr_ack(u, call.tx_ns);
    assert(gsm_mo_call_step(&call, u, &r));
    assert(r.delivery == GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE && call.rx_ns == 3);
    assert(gsm_mo_call_admit_physical_delivery(&call, r.delivery, r.source_sequence));
    assert(call.state == GSM_MO_CALL_WAIT_DISC);
    disc_frame(u);
    assert(gsm_mo_call_step(&call, u, &r) && r.delivery == GSM_MO_CALL_DELIVERY_UA);
    assert(gsm_mo_call_admit_physical_delivery(&call, r.delivery, r.source_sequence));
    assert(call.state == GSM_MO_CALL_RELEASED);
}
