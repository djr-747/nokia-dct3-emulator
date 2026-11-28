/* Coordinator service boundary: the production raw MT constructor and pure
 * RP-result getters are real. Physical P1/air exchange is independently
 * exercised by test_gsm_mt_sms_adapter; later radio facts here are scripted. */
static uint64_t mt_gateway_now=1000u;
static int mt_gateway_clock(void *ctx, uint64_t *out)
{ assert(ctx==&mt_gateway_now); *out=mt_gateway_now; return 1; }
static void mt_gateway_registered(void)
{
    g_bts_on=1; g_bts.epoch=11u;
    g_bts.lu_accept.delivered=1u; g_bts.lu_accept.history_valid=1u;
    g_bts.lu_accept.seq=7u; g_bts.lu_accept.source_seq=19u; g_bts.lu_accept.cfg_epoch=11u;
}
static void mt_gateway_peer(GsmLivePeer *peer)
{
    make_peer(peer); mt_gateway_now=1000u;
    assert(!gsm_live_peer_sms_attach(peer,mt_gateway_clock,&mt_gateway_now));
    gsm_link_sms_port_bind(&peer->link_endpoint.sms,5u,(uint8_t[16]){0x91u});
    assert(gsm_live_peer_sms_attach(peer,mt_gateway_clock,&mt_gateway_now));
    assert(!gsm_link_sms_mt_ready(&peer->link_endpoint.sms));
    mt_gateway_registered();
    assert(gsm_live_peer_poll(peer,1u)>=0 && gsm_link_sms_mt_ready(&peer->link_endpoint.sms));
}
static GsmLinkSmsRecord mt_gateway_request(void)
{
    static const uint8_t tpdu[]={
        0x44u,5u,0x81u,0x21u,0x43u,0xF5u,0u,8u,
        0x62u,0x11u,0x42u,0x31u,0x45u,0u,0u,10u,
        5u,0u,3u,0x7Au,2u,1u,0u,0x41u,0u,0x42u
    };
    GsmLinkSmsRecord r={0}; r.kind=GSM_LINK_SMS_MT_DELIVER;
    r.id[0]=0x31u; r.attempt[0]=0x72u; r.machine_epoch=5u; r.deadline_mono_ms=2000u;
    r.tpdu_len=sizeof tpdu; memcpy(r.tpdu,tpdu,sizeof tpdu);
    return r;
}
static void mt_gateway_start(GsmLivePeer *peer, const GsmLinkSmsRecord *r)
{
    assert(gsm_link_sms_deliver(&peer->link_endpoint.sms,r));
    assert(gsm_live_peer_poll(peer,1u)>=0);
    assert(peer->sms_link.mt.active && peer->state==GSM_LIVE_PEER_MT_SMS);
    assert(!gsm_link_sms_mt_ready(&peer->link_endpoint.sms));
    assert(peer->mt_sms.deadline_mono_ms==r->deadline_mono_ms && peer->mt_sms.read_monotonic==mt_gateway_clock);
    GsmSmsRpData rp; uint8_t ti,rpdu[248]; size_t length;
    assert(gsm_sms_cp_data_decode(peer->mt_sms.sms.cp,peer->mt_sms.sms.cp_len,&ti,rpdu,sizeof rpdu,&length)==GSM_SMS_OK);
    assert(gsm_sms_rp_data_decode(rpdu,length,&rp)==GSM_SMS_OK && rp.ud_len==r->tpdu_len && !memcmp(rp.ud,r->tpdu,r->tpdu_len));
}
static void mt_gateway_receipt(GsmLivePeer *peer, unsigned stage, unsigned cause)
{
    peer->mt_sms.sms.rr_stage=(uint8_t)stage; peer->mt_sms.sms.rp_error_cause=(uint8_t)cause;
    peer->mt_sms.sms.state=GSM_MT_SMS_SEND_RR;
}
static void mt_gateway_physical_end(GsmLivePeer *peer, int assigned)
{
    peer->mt_sms.transaction_complete=1u; peer->mt_sms.state=GSM_MT_SMS_ADAPTER_SMS_COMPLETE;
    peer->mt_sms.assigned=(uint8_t)assigned;
    if (assigned) {
        peer->mt_sms.assignment_generation=peer->assignment_floor+1u;
        peer->mt_sms.config_epoch=11u;
        peer->mt_sms.last_tx_source_sequence=peer->source_floor+10u;
    }
}
static void mt_gateway_pair(GsmLivePeer *peer, const GsmLinkSmsRecord *request, unsigned outcome, unsigned cause)
{
    GsmLinkSmsRecord r;
    assert(gsm_link_sms_take(&peer->link_endpoint.sms,&r));
    assert(r.kind==outcome && r.rp_cause==cause && r.machine_epoch==request->machine_epoch &&
        !memcmp(r.id,request->id,16u) && !memcmp(r.attempt,request->attempt,16u) && !r.tpdu_len);
    assert(gsm_link_sms_take(&peer->link_endpoint.sms,&r));
    assert(r.kind==GSM_LINK_SMS_MT_AIR_DONE && r.machine_epoch==request->machine_epoch &&
        !memcmp(r.id,request->id,16u) && !memcmp(r.attempt,request->attempt,16u));
    assert(!gsm_link_sms_take(&peer->link_endpoint.sms,&r));
}
static void test_private_flags_cannot_advertise_handset_response(void)
{
    const GsmLivePeerState states[]={GSM_LIVE_PEER_MT_CALL,
        GSM_LIVE_PEER_MT_SMS,GSM_LIVE_PEER_MO_SMS_LOOPBACK};
    for (unsigned i=0u;i<sizeof states/sizeof *states;++i) {
        GsmLivePeer peer; GsmLivePeerStatus status;
        make_peer(&peer); peer.state=states[i];
        peer.mt_call.provisioned=1u; peer.mt_call.call.stage=GSM_CALL_IDLE;
        peer.mt_call.mt_call.state=GSM_MT_CALL_READY;
        peer.mt_sms.started=1u;
        /* Absent, present and poisoned private telemetry must have the
         * same service progress until a real BTS RACH/SABM fact exists. */
        for (unsigned mode=0u;mode<3u;++mode) {
            peer.mt_call.native_ua_seen=mode==2u ? 255u : mode;
            peer.mt_sms.contention_native_seen=mode==2u ? 255u : mode;
            peer.native_sequence=mode ? UINT64_MAX : 0u;
            peer.active_native_config_epoch=mode ? UINT32_MAX : 0u;
            gsm_live_peer_status(&peer,&status);
            assert(status.progress==GSM_LIVE_PEER_PROGRESS_QUEUED);
            assert(!status.protocol_complete && !status.physical_complete);
        }
        peer.mt_call.native_ua_seen=0u; peer.mt_sms.contention_native_seen=0u;
        if (states[i]==GSM_LIVE_PEER_MT_CALL) peer.mt_call.sabm_seen=1u;
        else peer.mt_sms.rach_seen=1u;
        gsm_live_peer_status(&peer,&status);
        assert(status.progress==GSM_LIVE_PEER_PROGRESS_HANDSET_RESPONSE);
    }
}

static void test_mt_page_loses_access_to_mo_sms(void)
{
    for (unsigned page_seen=0u;page_seen<2u;++page_seen) {
        for (unsigned observation=0u;observation<2u;++observation) {
            GsmLivePeer peer;
            GsmLinkSmsRecord request=mt_gateway_request(), got;
            mt_gateway_peer(&peer); mt_gateway_start(&peer,&request);
            /* Physical adapter is a boundary stub here. Arm/observation are
             * its scripted public facts; real yielding has its own fixture. */
            peer.mt_sms.started=1u;
            peer.mt_sms.contention_native_seen=observation ? 255u : 0u;
            unsigned seq=1u;
            CobbaRfP1Event e;
            if (page_seen) {
                e=event(seq++,COBBA_RF_P1_PAGE,50u);
                assert(gsm_live_peer_service_p1(&peer,&e)>=0);
            }
            e=event(seq++,COBBA_RF_P1_RACH,100u);
            assert(gsm_live_peer_service_p1(&peer,&e)>=0);
            e=event(seq++,COBBA_RF_P1_AGCH,150u);
            assert(gsm_live_peer_service_p1(&peer,&e)>=0);
            e=event(seq++,COBBA_RF_P1_ASSIGNMENT,200u);
            set_live_assignment(&e);
            assert(gsm_live_peer_service_p1(&peer,&e)>=0);
            uint32_t floor=peer.assignment_floor;
            e=sms_service_sabm(seq++,300u);
            e.ul.l2[3]^=1u; /* Wrong protocol discriminator cannot win. */
            assert(gsm_live_peer_service_p1(&peer,&e)>=0);
            assert(peer.state==GSM_LIVE_PEER_MT_SMS && peer.sms_link.mt.active);
            assert(!gsm_link_sms_take(&peer.link_endpoint.sms,&got));
            if (page_seen && observation) {
                GsmLinkSmsRecord filler={0};
                filler.kind=GSM_LINK_SMS_MO_CANCELLED; filler.machine_epoch=5u; filler.id[0]=0xAAu;
                for (unsigned i=0;i<GSM_LINK_SMS_QUEUE;++i)
                    assert(gsm_link_sms_send(&peer.link_endpoint.sms,&filler));
                peer.sms_link.terminal[peer.sms_link.terminal_head]=filler;
                peer.sms_link.terminal_count=1u;
                e=sms_service_sabm(seq++,300u);
                assert(!gsm_live_peer_service_p1(&peer,&e));
                assert(peer.sms_link.mt.active && peer.state==GSM_LIVE_PEER_MT_SMS);
                for (unsigned i=0;i<GSM_LINK_SMS_QUEUE;++i)
                    assert(gsm_link_sms_take(&peer.link_endpoint.sms,&got) && got.id[0]==0xAAu);
                assert(gsm_live_peer_poll(&peer,1u)>=0);
                assert(gsm_link_sms_take(&peer.link_endpoint.sms,&got) && got.id[0]==0xAAu);
            }
            e=sms_service_sabm(seq++,300u);
            assert(gsm_live_peer_service_p1(&peer,&e)==1);
            assert(peer.state==GSM_LIVE_PEER_MO_SMS && peer.mo_owner==GSM_LIVE_PEER_MO_SMS_OWNER);
            assert(!peer.sms_link.mt.active && peer.sms_link.mo.routed);
            assert(peer.assignment_floor==floor && peer.source_floor==e.ul.meta.source_seq);
            assert(peer.p1_sequence==e.sequence && !peer.mo_prelude_count);
            assert(g_radio.rx_assignment.valid && g_radio.rx_assignment.generation==e.assignment_generation);
            assert(!gsm_mt_sms_handset_acked(&peer.mt_sms.sms));
            mt_gateway_pair(&peer,&request,GSM_LINK_SMS_MT_DEFERRED,0u);
            /* The remote delivery stays retryable while MO owns the radio. */
            request.attempt[0]^=1u;
            assert(gsm_link_sms_deliver(&peer.link_endpoint.sms,&request));
            assert(gsm_live_peer_poll(&peer,1u)>=0 && peer.state==GSM_LIVE_PEER_MO_SMS);
            mt_gateway_pair(&peer,&request,GSM_LINK_SMS_MT_DEFERRED,0u);
        }
    }
    puts("MT page versus MO SMS: genuine CM-SERVICE owns access, malformed/private observation cannot win, MT deferred without clearing the MO bearer");
}

static void test_internet_mt_sms_gateway(void)
{
    GsmLivePeer peer; GsmLinkSmsRecord request=mt_gateway_request(), r;
    test_private_flags_cannot_advertise_handset_response();
    test_mt_page_loses_access_to_mo_sms();
    mt_gateway_peer(&peer);
    /* Previous-cell LU evidence and a not-yet-drained dedicated allocation
     * cannot make the recipient ready. No private handset observation exists. */
    g_bts.lu_accept.cfg_epoch=10u;
    assert(gsm_live_peer_poll(&peer,1u)>=0 && !gsm_link_sms_mt_ready(&peer.link_endpoint.sms));
    mt_gateway_registered(); g_radio.rx_assignment.valid=1u;
    assert(gsm_live_peer_poll(&peer,1u)>=0 && !gsm_link_sms_mt_ready(&peer.link_endpoint.sms));
    g_radio.rx_assignment.valid=0u;
    assert(gsm_live_peer_poll(&peer,1u)>=0 && gsm_link_sms_mt_ready(&peer.link_endpoint.sms));
    mt_gateway_start(&peer,&request);
    peer.mt_sms.sms.rr_stage=GSM_MT_SMS_RR_STAGE_CP_ACK;
    assert(gsm_live_peer_poll(&peer,1u)>=0 && !gsm_link_sms_take(&peer.link_endpoint.sms,&r));
    uint8_t ref=peer.sms_link.mt_reference;
    assert(gsm_link_sms_deliver(&peer.link_endpoint.sms,&request));
    assert(gsm_live_peer_poll(&peer,1u)>=0 && peer.sms_link.mt_reference==ref);
    /* The true decoded RP-ACK must survive a full port queue, radio completion
     * and an unrelated voice call before the network owner can drain it. */
    GsmLinkSmsRecord filler={0}; filler.kind=GSM_LINK_SMS_MO_CANCELLED; filler.machine_epoch=5u; filler.id[0]=0xAAu;
    for (unsigned i=0u;i<GSM_LINK_SMS_QUEUE;++i) assert(gsm_link_sms_send(&peer.link_endpoint.sms,&filler));
    mt_gateway_receipt(&peer,GSM_MT_SMS_RR_STAGE_RP_ACK,0u);
    assert(gsm_live_peer_poll(&peer,1u)>=0 && peer.sms_link.mt.outcome_recorded && !peer.sms_link.mt.air_done_recorded);
    mt_gateway_physical_end(&peer,1);
    assert(gsm_live_peer_poll(&peer,1u)>=0 && peer.state==GSM_LIVE_PEER_READY && !peer.sms_link.mt.active && peer.sms_link.terminal_count==2u);
    drive_mo_call_start(&peer,20u,8u,500u);
    for (unsigned i=0u;i<GSM_LINK_SMS_QUEUE;++i) {
        assert(gsm_link_sms_take(&peer.link_endpoint.sms,&r) && r.id[0]==0xAAu);
    }
    assert(gsm_live_peer_poll(&peer,1u)>=0 && !peer.sms_link.terminal_count);
    mt_gateway_pair(&peer,&request,GSM_LINK_SMS_MT_HANDSET_ACKED,0u);
    /* Exact completed-attempt reposts re-emit facts, without a second page;
     * an altered payload cannot borrow that acknowledgement. */
    assert(gsm_link_sms_deliver(&peer.link_endpoint.sms,&request));
    assert(gsm_live_peer_poll(&peer,1u)>=0 && peer.sms_link.mt_reference==ref && peer.state==GSM_LIVE_PEER_MO_CALL);
    mt_gateway_pair(&peer,&request,GSM_LINK_SMS_MT_HANDSET_ACKED,0u);
    uint64_t invalid=peer.sms_link.invalid; request.tpdu[25]^=1u;
    assert(gsm_link_sms_deliver(&peer.link_endpoint.sms,&request));
    assert(gsm_live_peer_poll(&peer,1u)>=0 && peer.sms_link.invalid==invalid+1u && !gsm_link_sms_take(&peer.link_endpoint.sms,&r));
    request=mt_gateway_request();
    for (unsigned mode=0u;mode<4u;++mode) {
        mt_gateway_peer(&peer); mt_gateway_start(&peer,&request);
        unsigned outcome, cause=0u;
        if (mode<2u) {
            cause=mode ? 22u : 0u; outcome=GSM_LINK_SMS_MT_FAILED;
            mt_gateway_receipt(&peer,GSM_MT_SMS_RR_STAGE_RP_ERROR,cause);
        } else {
            outcome=mode==2u ? GSM_LINK_SMS_MT_UNCERTAIN : GSM_LINK_SMS_MT_DEFERRED;
            peer.mt_sms.payload_started=mode==2u; peer.mt_sms.aborting=1u;
        }
        mt_gateway_physical_end(&peer,mode!=3u);
        assert(gsm_live_peer_poll(&peer,1u)>=0 && peer.state==GSM_LIVE_PEER_READY && !peer.sms_link.mt.active);
        mt_gateway_pair(&peer,&request,outcome,cause);
    }
    /* An admission race with a voice call, expired budget or malformed TPDU
     * yields a retained failure/deferral pair, never a handset receipt. */
    for (unsigned mode=0u;mode<3u;++mode) {
        mt_gateway_peer(&peer); request=mt_gateway_request();
        if (!mode) peer.state=GSM_LIVE_PEER_MO_CALL;
        if (mode==1u) mt_gateway_now=request.deadline_mono_ms;
        if (mode==2u) request.tpdu[0]=0xFFu;
        assert(gsm_link_sms_deliver(&peer.link_endpoint.sms,&request));
        assert(gsm_live_peer_poll(&peer,1u)>=0 && !peer.sms_link.mt.active);
        mt_gateway_pair(&peer,&request,mode==2u ? GSM_LINK_SMS_MT_FAILED : GSM_LINK_SMS_MT_DEFERRED,mode==2u ? 95u : 0u);
    }
    /* Every RP reference byte, including wrap, must map to an allocatable
     * CP transaction. In particular the seventh request must not use TI7. */
    for (unsigned seed=0;seed<256u;++seed) {
        mt_gateway_peer(&peer); request=mt_gateway_request();
        peer.sms_link.mt_reference=(uint8_t)seed;
        mt_gateway_start(&peer,&request);
        assert(peer.mt_sms.sms.rp_mr==(uint8_t)(seed+1u));
        assert(peer.mt_sms.sms.cp_ti<7u);
    }
    mt_gateway_peer(&peer); request=mt_gateway_request();
    const uint8_t report[]={6,0x5a,5,0x81,0x21,0x43,0xf5,
        0x62,0x11,0x52,0x32,0x95,0x10,0,0x62,0x11,0x62,0,0,0,0,0};
    request.tpdu_len=sizeof report; memcpy(request.tpdu,report,sizeof report);
    mt_gateway_start(&peer,&request);
    assert(peer.mt_sms.sms.cp_len>sizeof report); /* No TPDU flattening/re-encoding. */
    mt_gateway_receipt(&peer,GSM_MT_SMS_RR_STAGE_CP_ACK,0u); assert(gsm_live_peer_poll(&peer,1u)>=0);
    GsmLinkSmsRecord got; assert(!gsm_link_sms_take(&peer.link_endpoint.sms,&got)); /* CP alone cannot settle it. */
    mt_gateway_receipt(&peer,GSM_MT_SMS_RR_STAGE_RP_ACK,0u); assert(gsm_live_peer_poll(&peer,1u)>=0);
    assert(gsm_link_sms_take(&peer.link_endpoint.sms,&got) && got.kind==GSM_LINK_SMS_MT_HANDSET_ACKED);
    assert(!memcmp(got.id,request.id,16u) && !memcmp(got.attempt,request.attempt,16u));
    puts("live-peer MT SMS: BTS readiness, raw TPDU/deadline, real RP receipt versus CP, attempt replay, backpressure/voice rearm and definite/uncertain/deferred outcomes; status report uses the same owner");
}
