static void test_mo_cc_late_reply(const GsmMoCall *seed)
{
    GsmMoCall c = *seed, before;
    GsmMoCallResult r, forged;
    uint8_t u[23];
    assert(c.state == GSM_MO_CALL_WAIT_RELEASE_COMPLETE);
    before = c;
    assert(gsm_mo_call_prepare_timeout(&c, GSM_CALL_TIMEOUT_RELEASE_RETRY, &r));
    assert(!memcmp(&c, &before, sizeof c));
    forged = r; forged.outbound[4] ^= 1u;
    assert(!gsm_mo_call_commit_timeout(&c, GSM_CALL_TIMEOUT_RELEASE_RETRY, &forged));
    assert(!memcmp(&c, &before, sizeof c));
    rr_ack(u, c.tx_ns);
    assert(gsm_mo_call_prepare(&c, u, &r) && gsm_mo_call_commit(&c, &r));
    assert(c.release_acknowledged && c.rx_ns == before.rx_ns &&
           c.source_sequence == before.source_sequence);
    assert(gsm_mo_call_prepare_timeout(&c, GSM_CALL_TIMEOUT_RELEASE_RETRY, &r));
    assert(((r.outbound[1] >> 1) & 7u) == before.tx_ns);
    assert(gsm_mo_call_commit_timeout(&c, GSM_CALL_TIMEOUT_RELEASE_RETRY, &r));
    assert(c.tx_ns == ((before.tx_ns + 1u) & 7u) && c.rx_ns == before.rx_ns);
    assert(!gsm_mo_call_commit_timeout(&c, GSM_CALL_TIMEOUT_RELEASE_RETRY, &r));
    /* A late real RELEASE crosses the release collision boundary; no
     * RELEASE COMPLETE is invented or required (GSM 04.08 5.4.5). */
    c = before;
    memset(u, GSM_MO_CALL_FILL, sizeof u);
    u[0] = 0x01u; u[1] = (uint8_t)((c.rx_ns << 1) | (c.tx_ns << 5));
    u[2] = 0x09u; u[3] = c.cc_mobile_ti_pd; u[4] = 0x6du;
    assert(gsm_mo_call_prepare(&c, u, &r));
    assert(r.after == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY && r.outbound[4] == 0x0du);
    assert(gsm_mo_call_commit(&c, &r) && c.rx_ns == ((before.rx_ns + 1u) & 7u));
    c = before;
    u[1] = (uint8_t)((c.rx_ns << 1) | (((c.tx_ns - 1u) & 7u) << 5));
    assert(gsm_mo_call_prepare(&c, u, &r) && gsm_mo_call_commit(&c, &r));
    assert(c.state == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY);

}

/* Seeds are reached through the full physical adapter journeys in main. */
static void mo_cc_delivery(GsmMoCallP1Adapter *a)
{
    if (a->traffic_assigned) {
        CobbaRfP1Event e = facch_delivery(a->last_sequence + 1u,
            a->assignment_generation, a->config_epoch, a->native_config_epoch,
            a->pending.delivery_fn, 0);
        tuple(&e, a->assignment_generation, a->config_epoch,
              a->native_config_epoch, a->channel_type);
        assert(gsm_mo_call_p1_service_event(a, &e) == 1);
    } else {
        deliver_sdcch(sdcch_ledger.delivered + 1u);
        (void)gsm_mo_call_p1_service_tick(a);
    }
}

static void test_mo_cc_silence(const GsmMoCallP1Adapter *seed)
{
    const uint64_t second = 13000000u;
    GsmMoCallP1Adapter a;
    MoReleaseTimerFixture f = mo_timer_begin(&a, seed);
    uint8_t rx = a.call.rx_ns;
    unsigned source = a.call.source_sequence;
    int connect = seed->call.state == GSM_MO_CALL_WAIT_CONNECT_ACK;
    int network = seed->call.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE;
    unsigned remote = a.link_clear_remote;
    for (unsigned frozen = 0; frozen < 5u; ++frozen)
        (void)gsm_mo_call_p1_service_tick(&a);
    assert(a.call.source_sequence == source);
    a.rf->bts.clock.cycle += 30u * second - 1u;
    (void)gsm_mo_call_p1_service_tick(&a);
    assert(a.call.source_sequence == source);
    ++a.rf->bts.clock.cycle;
    (void)gsm_mo_call_p1_service_tick(&a);
    if (connect) {
        assert(a.call.state == GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY &&
               last_facch.l2[4] == 0x25u && last_facch.l2[7] == 0xe6u);
        mo_cc_delivery(&a);
        assert(a.call.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE);
        (void)gsm_mo_call_p1_service_tick(&a);
        a.rf->bts.clock.cycle += 30u * second;
        (void)gsm_mo_call_p1_service_tick(&a);
        network = 1;
    }
    assert(a.call.state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY && a.pending.pending);
    uint8_t release[23]; memcpy(release, a.pending.l2, sizeof release);
    assert(release[4] == 0x2du && a.call.rx_ns == rx);
    if (network) assert(release[2] == 0x19u && release[8] == (connect ? 0xe6u : 0x90u));
    mo_cc_delivery(&a);
    assert(a.call.state == GSM_MO_CALL_WAIT_RELEASE_COMPLETE);
    test_mo_cc_late_reply(&a.call);
    (void)gsm_mo_call_p1_service_tick(&a);
    if (network) {
        a.rf->bts.clock.cycle += 30u * second;
        (void)gsm_mo_call_p1_service_tick(&a);
        assert(a.call.state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY && a.cc_release_retries == 1u);
        assert(!memcmp(a.pending.l2, release, sizeof release));
        mo_cc_delivery(&a);
    } else assert(a.cc_release_retries == 1u);
    a.rf->bts.clock.cycle += 30u * second;
    (void)gsm_mo_call_p1_service_tick(&a);
    assert(a.call.state == GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY &&
           a.pending.l2[3] == 0x06u && a.pending.l2[4] == 0x0du &&
           a.call.rx_ns == rx && a.link_clear_remote == remote);
    a.rf->bts.clock.cycle += 5u * second;
    (void)gsm_mo_call_p1_service_tick(&a);
    mo_timer_released(&a);
    mo_timer_restore(&a, &f);

    /* A transport that never admits the timeout cannot occupy the leg
     * forever. No transmit/source/receive evidence is invented on abort. */
    f = mo_timer_begin(&a, seed);
    queue_ok = 0;
    source = a.call.source_sequence;
    a.rf->bts.clock.cycle += 35u * second - 1u;
    (void)gsm_mo_call_p1_service_tick(&a);
    assert(a.call.state == seed->call.state);
    ++a.rf->bts.clock.cycle;
    (void)gsm_mo_call_p1_service_tick(&a);
    mo_timer_released(&a);
    assert(a.call.rx_ns == rx && a.call.source_sequence == source);
    mo_timer_restore(&a, &f);
    puts("mo-adapter: BTS T313/T305/T308 recovery and bounded transport failure PASS");
}
