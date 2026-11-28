static void test_mt_cc_late_reply(const GsmMtCall *seed)
{
    GsmMtCall c = *seed, before;
    GsmMtCallResult r, forged;
    uint8_t u[23];
    assert(c.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE);
    before = c;
    assert(gsm_mt_call_prepare_timeout(&c, GSM_CALL_TIMEOUT_RELEASE_RETRY, &r));
    assert(!memcmp(&c, &before, sizeof c));
    forged = r; forged.outbound[4] ^= 1u;
    assert(!gsm_mt_call_commit_timeout(&c, GSM_CALL_TIMEOUT_RELEASE_RETRY, &forged));
    assert(!memcmp(&c, &before, sizeof c));
    memset(u, GSM_MT_CALL_FILL, sizeof u);
    u[0] = 0x03u; u[1] = (uint8_t)(0x01u | (c.tx_ns << 5)); u[2] = 0x01u;
    assert(gsm_mt_call_prepare(&c, u, &r) && gsm_mt_call_commit(&c, &r));
    assert(c.release_acknowledged && c.rx_ns == before.rx_ns);
    assert(gsm_mt_call_prepare_timeout(&c, GSM_CALL_TIMEOUT_RELEASE_RETRY, &r));
    assert(((r.outbound[1] >> 1) & 7u) == before.tx_ns);
    assert(gsm_mt_call_commit_timeout(&c, GSM_CALL_TIMEOUT_RELEASE_RETRY, &r));
    assert(c.tx_ns == ((before.tx_ns + 1u) & 7u) && c.rx_ns == before.rx_ns);
    assert(!gsm_mt_call_commit_timeout(&c, GSM_CALL_TIMEOUT_RELEASE_RETRY, &r));
    c = before;
    memset(u, GSM_MT_CALL_FILL, sizeof u);
    u[0] = 0x01u; u[1] = (uint8_t)((c.rx_ns << 1) | (c.tx_ns << 5));
    u[2] = 0x09u; u[3] = 0x83u; u[4] = 0x6du;
    assert(gsm_mt_call_prepare(&c, u, &r));
    assert(r.after == GSM_MT_CALL_WAIT_CHANNEL_RELEASE && r.outbound[4] == 0x0du);
    assert(gsm_mt_call_commit(&c, &r) && c.rx_ns == ((before.rx_ns + 1u) & 7u));
    c = before;
    u[1] = (uint8_t)((c.rx_ns << 1) | (((c.tx_ns - 1u) & 7u) << 5));
    assert(gsm_mt_call_prepare(&c, u, &r) && gsm_mt_call_commit(&c, &r));
    assert(c.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE);

}

static void mt_cc_delivery(GsmCallP1Adapter *a, EvidenceQueue *input)
{
    if (a->channel_type == 1u) {
        GsmCallP1Evidence e;
        facch_delivery_frame(&e, a->last_sequence + 1u,
                             &facch_queued[facch_queue_calls - 1u]);
        e.assignment_generation = a->assignment_generation;
        e.config_epoch = a->config_epoch; e.native_config_epoch = a->native_config_epoch;
        e.arfcn = a->arfcn; e.bsic = a->bsic; e.channel_type = a->channel_type;
        e.tn = a->tn; e.subslot = a->subslot; e.tsc = a->tsc;
        input->e[input->n++] = e;
        assert(gsm_call_p1_service(a, 1u) == 1);
    } else {
        mt_test_sdcch_delivery(&queued[queue_calls - 1u]);
        (void)gsm_call_p1_service_tick(a);
    }
}

static void test_mt_cc_silence(const GsmCallP1Adapter *seed)
{
    const uint64_t second = 13000000u;
    GsmCallP1Adapter a;
    EvidenceQueue input;
    MtReleaseTimerFixture f = mt_timer_begin(&a, seed, &input);
    uint8_t rx = a.mt_call.rx_ns;
    unsigned source = a.mt_call.source_sequence;
    unsigned remote = a.link_clear_remote;
    int network = seed->mt_call.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE;
    a.rf->bts.clock.cycle += 30u * second - 1u;
    (void)gsm_call_p1_service_tick(&a);
    assert(a.mt_call.source_sequence == source);
    ++a.rf->bts.clock.cycle;
    (void)gsm_call_p1_service_tick(&a);
    assert(a.mt_call.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE && a.release.pending);
    uint8_t release[23]; memcpy(release, a.release.l2, sizeof release);
    assert(release[4] == 0x2du && a.mt_call.rx_ns == rx);
    if (network) assert(release[2] == 0x19u &&
                         release[8] == (uint8_t)(0x80u | seed->mt_call.clear_cause));
    mt_cc_delivery(&a, &input);
    assert(!a.release.pending);
    test_mt_cc_late_reply(&a.mt_call);
    (void)gsm_call_p1_service_tick(&a);
    if (network) {
        a.rf->bts.clock.cycle += 30u * second;
        (void)gsm_call_p1_service_tick(&a);
        assert(a.cc_release_retries == 1u && a.release.pending);
        assert(!memcmp(a.release.l2, release, sizeof release));
        mt_cc_delivery(&a, &input);
    } else assert(a.cc_release_retries == 1u);
    a.rf->bts.clock.cycle += 30u * second;
    (void)gsm_call_p1_service_tick(&a);
    assert(a.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
           a.call.stage == GSM_CALL_IDLE && a.channel_release.pending &&
           a.mt_call.rx_ns == rx && a.link_clear_remote == remote &&
           a.channel_release.l2[3] == 0x06u && a.channel_release.l2[4] == 0x0du);
    a.rf->bts.clock.cycle += 5u * second;
    (void)gsm_call_p1_service_tick(&a);
    mt_timer_released(&a);
    mt_timer_restore(&a, &f);

    f = mt_timer_begin(&a, seed, &input);
    queue_enabled = 0;
    source = a.mt_call.source_sequence;
    a.rf->bts.clock.cycle += 35u * second - 1u;
    (void)gsm_call_p1_service_tick(&a);
    assert(a.mt_call.state == seed->mt_call.state);
    ++a.rf->bts.clock.cycle;
    (void)gsm_call_p1_service_tick(&a);
    mt_timer_released(&a);
    assert(a.mt_call.source_sequence == source && a.mt_call.rx_ns == rx);
    mt_timer_restore(&a, &f);
    puts("call: BTS T305/T308 recovery and bounded transport failure PASS");
}
