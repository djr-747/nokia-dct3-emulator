/* Coordinator service-boundary fixture. The prelude uses real P1 admission;
 * later decoded payload/release facts are scripted public adapter state.
 * Physical held-result exchange has its independent real adapter suite. */
static void sms_route_start(GsmLivePeer *peer, int held)
{
    CobbaRfP1Event e=event(1u,COBBA_RF_P1_RACH,100u);
    assert(gsm_live_peer_service_p1(peer,&e)==1);
    e=event(2u,COBBA_RF_P1_AGCH,150u);
    assert(gsm_live_peer_service_p1(peer,&e)==1);
    e=event(3u,COBBA_RF_P1_ASSIGNMENT,200u);
    set_live_assignment(&e);
    assert(gsm_live_peer_service_p1(peer,&e)==1);
    e=sms_service_sabm(4u,300u);
    assert(gsm_live_peer_service_p1(peer,&e)==1);
    assert(peer->state==GSM_LIVE_PEER_MO_SMS && peer->mo_sms.sms.result_pending==held);
}

static void test_internet_mo_sms_route_kind(int memory_available)
{
    for (unsigned mode=0;mode<4u;++mode) {
        GsmLivePeer peer;
        GsmSmsSubmit submit={0};
        GsmLinkSmsRecord request={0}, result={0}, got;
        uint8_t tpdu[320]; size_t length;
        make_peer(&peer);
        if (mode) gsm_link_sms_port_bind(&peer.link_endpoint.sms,5u,(uint8_t[16]){0x53u});
        g_radio.acquisition.rpf=5000;
        g_bts.clock.qs=UINT64_C(4000)*5000u;
        sms_route_start(&peer,1); /* Hold must have been installed before arm. */
        assert(peer.sms_link.mo.routed);
        submit.first_octet=1u; submit.message_ref=7u;
        submit.da_digits=6u; submit.da_toa=0x81u; submit.da_len=3u;
        memcpy(submit.da,(uint8_t[]){0x07u,0u,0x20u},3u);
        submit.dcs=8u; submit.ud_len=2u; submit.ud[1]=0x41u;
        assert(gsm_sms_submit_encode(&submit,tpdu,sizeof tpdu,&length)==GSM_SMS_OK);
        /* Public GSM decode fixture: a complete RP-DATA is now waiting at
         * the genuine adapter's deferred RP response boundary. */
        peer.mo_sms.sms.payload_valid=1u;
        if (memory_available) {
            peer.mo_sms.sms.payload_kind=GSM_MO_SMS_MEMORY_AVAILABLE;
            peer.mo_sms.sms.rp.mti=6u; peer.mo_sms.sms.rp_mr=0xa7u;
            length=2u; tpdu[0]=6u; tpdu[1]=0xa7u;
        }
        peer.mo_sms.sms.rp.ud_len=(uint8_t)length;
        memcpy(peer.mo_sms.sms.rp.ud,tpdu,length);
        peer.mo_sms.sms.state=GSM_MO_SMS_SEND_RP_ACK;
        peer.mo_sms.state=GSM_MO_SMS_ADAPTER_TX_READY;
        peer.mo_sms.tx_ready=1u;
        assert(gsm_live_peer_poll(&peer,1u)>=0);
        if (mode) {
            assert(gsm_link_sms_take(&peer.link_endpoint.sms,&request));
            assert(request.kind==(memory_available ? GSM_LINK_SMS_MO_MEMORY_AVAILABLE : GSM_LINK_SMS_MO_SUBMIT) && request.machine_epoch==5u);
            assert(request.tpdu_len==length && !memcmp(request.tpdu,tpdu,length));
            assert(peer.mo_sms.sms.result_pending);
            assert(gsm_live_peer_poll(&peer,1u)>=0);
            assert(!gsm_link_sms_take(&peer.link_endpoint.sms,&got));
            result.kind=GSM_LINK_SMS_MO_ACCEPTED; result.machine_epoch=5u;
            memcpy(result.id,request.id,16u); result.id[0]^=1u;
            assert(gsm_link_sms_deliver(&peer.link_endpoint.sms,&result));
            assert(gsm_live_peer_poll(&peer,1u)>=0 && peer.mo_sms.sms.result_pending);
            memcpy(result.id,request.id,16u);
            result.kind=GSM_LINK_SMS_MO_UNCERTAIN;
            assert(gsm_link_sms_deliver(&peer.link_endpoint.sms,&result));
            assert(gsm_live_peer_poll(&peer,1u)>=0 && peer.mo_sms.sms.result_pending);
            result.kind=mode!=2u ? GSM_LINK_SMS_MO_ACCEPTED : GSM_LINK_SMS_MO_REJECTED;
            result.rp_cause=mode!=2u ? 0u : 21u;
            assert(gsm_link_sms_deliver(&peer.link_endpoint.sms,&result));
            assert(gsm_live_peer_poll(&peer,1u)>=0 && !peer.mo_sms.sms.result_pending);
            assert(peer.mo_sms.sms.outcome==(mode!=2u ? GSM_MO_SMS_OUTCOME_SUCCESS : GSM_MO_SMS_OUTCOME_RP_ERROR));
            assert(peer.mo_sms.sms.rp_error_cause==result.rp_cause);
            assert(peer.mo_sms.tx_anchor_fn==4000u);
        } else {
            assert(!peer.sms_link.mo.submitted && !peer.mo_sms.sms.result_pending);
            assert(peer.mo_sms.sms.outcome==GSM_MO_SMS_OUTCOME_RP_ERROR && peer.mo_sms.sms.rp_error_cause==41u);
        }
        if (mode) {
            GsmLinkSmsRecord filler={0}; filler.kind=GSM_LINK_SMS_MO_CANCELLED;
            filler.machine_epoch=5u; filler.id[0]=0xaau;
            for (unsigned i=0;i<GSM_LINK_SMS_QUEUE;++i)
                assert(gsm_link_sms_send(&peer.link_endpoint.sms,&filler));
        }
        /* Public completion fixture: actual protocol and physical completion
         * are both required before the route can close and detectors rearm. */
        peer.mo_sms.sms.state=GSM_MO_SMS_COMPLETE;
        peer.mo_sms.protocol_complete=mode!=3u; peer.mo_sms.cancelled=mode==3u; peer.mo_sms.physical_complete=1u;
        peer.mo_sms.state=GSM_MO_SMS_ADAPTER_COMPLETE;
        peer.mo_sms.last_tx_source_sequence=peer.source_floor+10u;
        assert(gsm_live_peer_poll(&peer,1u)>=0);
        assert(peer.state==GSM_LIVE_PEER_READY && !peer.sms_link.mo.routed);
        assert(peer.sms_link.terminal_count==(mode ? 1u : 0u));
        if (mode) {
            drive_mo_call_start(&peer,20u,8u,500u);
            assert(peer.sms_link.terminal_count==1u); /* Voice admission stays independent. */
            for (unsigned i=0;i<GSM_LINK_SMS_QUEUE;++i) {
                assert(gsm_link_sms_take(&peer.link_endpoint.sms,&got));
                assert(got.kind==GSM_LINK_SMS_MO_CANCELLED && got.id[0]==0xaau);
            }
            assert(gsm_live_peer_poll(&peer,1u)>=0);
            assert(gsm_link_sms_take(&peer.link_endpoint.sms,&got));
            assert(got.kind==(mode==3u ? GSM_LINK_SMS_MO_CANCELLED : GSM_LINK_SMS_MO_AIR_DONE) && got.machine_epoch==5u && !memcmp(got.id,request.id,16u));
            assert(!gsm_link_sms_take(&peer.link_endpoint.sms,&got) && !peer.sms_link.terminal_count);
        }
    }
    puts("live-peer MO SMS: held durable result, raw TPDU, correlation/uncertainty, unavailable service, terminal retention across voice rearm");
}

static void test_internet_mo_sms_route(void)
{
    test_internet_mo_sms_route_kind(0);
    test_internet_mo_sms_route_kind(1);
}

static void test_local_mo_sms_cancel(void)
{
    GsmLivePeer peer;
    make_peer(&peer);
    gsm_link_endpoint_set_enabled(&peer.link_endpoint,0);
    g_bts.link_port=NULL;
    sms_route_start(&peer,0);
    assert(!peer.sms_link.mo.routed && !peer.mo_sms.protocol_complete);
    /* Public adapter fact: decoded cancellation and actual physical clear.
     * A cancelled local transaction must rearm without producing an echo. */
    peer.mo_sms.cancelled=1u; peer.mo_sms.physical_complete=1u;
    peer.mo_sms.state=GSM_MO_SMS_ADAPTER_COMPLETE;
    peer.mo_sms.last_tx_source_sequence=peer.source_floor+10u;
    assert(gsm_live_peer_poll(&peer,1u)>=0);
    assert(peer.state==GSM_LIVE_PEER_READY && !peer.mt_sms.started);
    assert(!peer.sms_link.terminal_count);
    drive_mo_call_start(&peer,20u,8u,500u);
    assert(peer.state==GSM_LIVE_PEER_MO_CALL);
}
