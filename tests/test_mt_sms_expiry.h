/* Protocol-owner fault injection. The independent COBBA RF fixture proves
 * the real waveform withdrawal; this fixture supplies immutable P1/ledger
 * events and controls host monotonic time separately from BTS cycles. */
#include "gsm/radio/clocks.h"
static uint64_t expiry_now, expiry_reads, expiry_flip_read;
static int expiry_clock_ok;
static int expiry_clock(void *ctx, uint64_t *out)
{
    assert(ctx==&expiry_now);
    ++expiry_reads;
    if (expiry_flip_read && expiry_reads>=expiry_flip_read) expiry_now=2000u;
    *out=expiry_now;
    return expiry_clock_ok;
}
static void expiry_cycles(uint64_t cycles)
{
    g_test_rf_state.bts.clock.cycle=cycles;
    g_test_rf_state.bts.clock.qs=cycles/12u;
}
static void expiry_init(GsmMtSmsAdapter *a)
{
    GsmMtSmsConfig c={0};
    memset(&g_test_rf_state,0,sizeof g_test_rf_state);
    memset(a,0,sizeof *a); a->rf=&g_test_rf_state;
    expiry_fixture=1; expiry_p1_work=0; expiry_clock_ok=1;
    expiry_now=1000u; expiry_reads=expiry_flip_read=0u;
    queue_ok=page_ok=1;
    g_test_rf_state.bts_on=1; g_test_rf_state.bts.epoch=8u;
    g_test_rf_state.radio.acquisition.rpf=5000;
    c.originator.digits="700001"; c.smsc.digits="1";
    c.septets=(const uint8_t *)"A"; c.septet_count=1u;
    assert(gsm_mt_sms_adapter_init(a,&c));
    assert(!gsm_mt_sms_adapter_set_deadline(a,1000u,expiry_clock,&expiry_now));
    assert(gsm_mt_sms_adapter_set_deadline(a,2000u,expiry_clock,&expiry_now));
    assert(gsm_mt_sms_adapter_arm(a,"123456789012345"));
    assert(a->page_sequence && a->page_epoch==8u);
    assert(!gsm_mt_sms_adapter_set_deadline(a,3000u,expiry_clock,&expiry_now));
}
static void expiry_page(GsmMtSmsAdapter *a, unsigned *seq)
{
    GsmBtsPage *p=&g_test_rf_state.bts.page;
    p->pending=p->air_pending=0u; ++p->emitted; ++p->delivered;
    g_test_rf_state.radio.page_wave_valid=0u;
    CobbaRfP1Event e=base(COBBA_RF_P1_PAGE,(*seq)++);
    assert(gsm_mt_sms_adapter_service_event(a,&e));
}
static void expiry_assignment(GsmMtSmsAdapter *a, unsigned *seq)
{
    CobbaRfP1Event e=base(COBBA_RF_P1_RACH,(*seq)++); e.decoded=1u; e.block_fn=100u;
    assert(gsm_mt_sms_adapter_service_event(a,&e));
    e=base(COBBA_RF_P1_AGCH,(*seq)++);
    assert(gsm_mt_sms_adapter_service_event(a,&e));
    e=base(COBBA_RF_P1_ASSIGNMENT,(*seq)++); tuple(&e);
    g_test_rf_state.radio.rx_assignment.valid=1u;
    g_test_rf_state.radio.rx_assignment.generation=e.assignment_generation;
    assert(gsm_mt_sms_adapter_service_event(a,&e));
}
static void expiry_sapi0(GsmMtSmsAdapter *a, unsigned *seq)
{
    uint8_t f[23]; uint32_t ua_fn;
    memset(f,0x2B,sizeof f); f[0]=1u; f[1]=0x3Fu; f[2]=0x41u; f[3]=6u; f[4]=0x27u;
    for (unsigned i=5u;i<19u;++i) f[i]=(uint8_t)(i+1u);
    CobbaRfP1Event e=ul_event((*seq)++,300u,GSM_UL_LAPDM_SABM,0u,f);
    assert(gsm_mt_sms_adapter_service_event(a,&e));
    assert(gsm_ua_next_sdcch8_block(300u,&ua_fn));
    e=base(COBBA_RF_P1_UA,(*seq)++); tuple(&e);
    e.block_fn=ua_fn; e.delivery_fn=ua_fn+3u;
    assert(gsm_mt_sms_adapter_service_event(a,&e));
    assert(a->contention_ua_delivered && !a->link_established);
}
static void expiry_no_result(const GsmMtSmsAdapter *a)
{
    assert(!gsm_mt_sms_handset_acked(&a->sms) && !gsm_mt_sms_handset_error(&a->sms,NULL));
    assert(!gsm_mt_sms_done(&a->sms));
}
static void expiry_release_tail(GsmMtSmsAdapter *a, unsigned *seq, int silence)
{
    uint8_t f[23];
    assert(a->pending.kind==GSM_MT_SMS_ADAPTER_PENDING_RELEASE);
    assert(a->pending.l2[3]==6u && a->pending.l2[4]==0x0Du);
    expiry_no_result(a);
    deliver_last(); g_test_rf_state.bts.sdcch_dl.pub.source_seq++;
    assert(gsm_mt_sms_adapter_poll(a)>=0 && !a->release_deadline_cycle && !a->transaction_complete);
    g_test_rf_state.bts.sdcch_dl.pub.source_seq=queued.meta.source_seq;
    assert(gsm_mt_sms_adapter_poll(a)>0 && a->release_deadline_cycle);
    if (silence) {
        expiry_cycles(a->release_deadline_cycle-1u);
        assert(gsm_mt_sms_adapter_poll(a)>=0 && !a->transaction_complete);
        expiry_cycles(a->release_deadline_cycle);
        assert(gsm_mt_sms_adapter_poll(a)>0 && a->transaction_complete);
    } else {
        unsigned want=(((a->release_l2[1]>>1)&7u)+1u)&7u;
        memset(f,0x2B,sizeof f); f[0]=3u; f[1]=(uint8_t)(1u|(((want+1u)&7u)<<5)); f[2]=1u;
        CobbaRfP1Event e=ul_event((*seq)++,a->release_ack_ul_block_fn,GSM_UL_LAPDM_RR,0u,f);
        assert(!gsm_mt_sms_adapter_service_event(a,&e));
        e.sequence=(*seq)++; e.ul.meta.source_seq=e.sequence;
        e.ul.l2[1]=(uint8_t)(1u|(want<<5));
        assert(gsm_mt_sms_adapter_service_event(a,&e));
        memset(f,0x2B,sizeof f); f[0]=1u; f[1]=0x53u; f[2]=1u;
        e=ul_event((*seq)++,a->sms_expected_ul_fn,GSM_UL_LAPDM_DISC,0u,f);
        assert(gsm_mt_sms_adapter_service_event(a,&e));
        assert(a->pending.kind==GSM_MT_SMS_ADAPTER_PENDING_DISC_UA && !a->transaction_complete);
        deliver_last(); assert(gsm_mt_sms_adapter_poll(a)>0 && a->transaction_complete);
    }
    expiry_no_result(a);
}
static void test_mt_sms_expiry(void)
{
    GsmMtSmsAdapter a;
    unsigned seq;
    /* An unsent exact page can be withdrawn immediately, including clock
     * failure. No radio bearer or RP verdict is manufactured. */
    for (unsigned failed_clock=0u;failed_clock<2u;++failed_clock) {
        expiry_init(&a); unsigned before=queues;
        expiry_now=2000u; if (failed_clock) expiry_clock_ok=0;
        assert(gsm_mt_sms_adapter_poll(&a)>0 && a.aborting && a.transaction_complete);
        assert(!a.payload_started && !a.assigned && queues==before);
        assert(!g_test_rf_state.bts.page.pending && !g_test_rf_state.radio.page_wave_valid);
        expiry_no_result(&a);
    }
    /* A page that crossed the air, and unread access evidence, prevent early
     * retirement. A late real assignment still owns its normal release. */
    expiry_init(&a); seq=1u;
    expiry_now=2000u; expiry_p1_work=1;
    expiry_page(&a,&seq);
    assert(gsm_mt_sms_adapter_poll(&a)>=0 && !a.transaction_complete);
    expiry_cycles(a.abort_deadline_cycle);
    assert(gsm_mt_sms_adapter_poll(&a)>=0 && !a.transaction_complete);
    expiry_assignment(&a,&seq); expiry_p1_work=0;
    assert(gsm_mt_sms_adapter_poll(&a)>=0 && !a.transaction_complete);
    expiry_sapi0(&a,&seq);
    assert(gsm_mt_sms_adapter_poll(&a)>=0 && !a.payload_started);
    expiry_release_tail(&a,&seq,0);
    /* A genuinely silent, never-established signalling link is retired on
     * the BTS access guard; a later assignment cannot be cleared by it. */
    expiry_init(&a); seq=1u; expiry_page(&a,&seq); expiry_assignment(&a,&seq);
    expiry_now=2000u;
    assert(gsm_mt_sms_adapter_poll(&a)>=0 && !a.transaction_complete);
    unsigned clears=assignment_clears;
    expiry_cycles(a.access_deadline_cycle);
    assert(gsm_mt_sms_adapter_poll(&a)>0 && a.transaction_complete && assignment_clears==clears+1u);
    expiry_no_result(&a);
    /* With SAPI0 up, expiry withdraws our unsent RR and originates CHANNEL
     * RELEASE at the current BTS clock, without establishing SAPI3. */
    for (unsigned airborne=0u;airborne<2u;++airborne) {
        expiry_init(&a); seq=1u; expiry_page(&a,&seq); expiry_assignment(&a,&seq); expiry_sapi0(&a,&seq);
        assert(a.pending.kind==GSM_MT_SMS_ADAPTER_PENDING_RR);
        uint64_t retained=a.pending.source_seq;
        if (airborne) {
            g_test_rf_state.bts.sdcch_dl.pub.air_pending=1u;
            g_test_rf_state.bts.sdcch_dl.air=1u;
        }
        expiry_now=2000u;
        assert(gsm_mt_sms_adapter_poll(&a)>=0 && a.aborting && !a.payload_started);
        if (airborne) {
            assert(a.pending.source_seq==retained && a.pending.kind==GSM_MT_SMS_ADAPTER_PENDING_RR);
            deliver_last(); assert(gsm_mt_sms_adapter_poll(&a)>0);
        }
        assert(!a.link_established && a.release_l2[1]==0u); /* N(S)=0, expect N(R)=1. */
        expiry_release_tail(&a,&seq,1);
    }
    /* Expiry between owner input admission and the first payload queue
     * check must stop the payload, even after a genuine SAPI3 UA. */
    for (unsigned already_sent=0u;already_sent<2u;++already_sent) {
        expiry_init(&a); seq=1u; expiry_page(&a,&seq); expiry_assignment(&a,&seq); expiry_sapi0(&a,&seq);
        deliver_last(); assert(gsm_mt_sms_adapter_poll(&a)>0);
        assert(a.pending.kind==GSM_MT_SMS_ADAPTER_PENDING_SAPI3_SABM);
        deliver_last(); assert(gsm_mt_sms_adapter_poll(&a)>0);
        uint8_t f[23]; memset(f,0x2B,sizeof f); f[0]=0x0Fu; f[1]=0x73u; f[2]=1u;
        CobbaRfP1Event e=ul_event(seq++,(a.sapi3_sabm_block_fn+17u)%GSM_UA_FN_MODULUS,GSM_UL_LAPDM_UA,3u,f);
        if (!already_sent) { expiry_now=1999u; expiry_flip_read=expiry_reads+2u; }
        assert(gsm_mt_sms_adapter_service_event(&a,&e));
        if (!already_sent) {
            assert(a.aborting && !a.payload_started && !a.pending.pending);
            assert(gsm_mt_sms_adapter_poll(&a)>=0);
        } else {
            assert(a.payload_started && a.pending.kind==GSM_MT_SMS_ADAPTER_PENDING_SMS_I);
            expiry_now=2000u;
            assert(gsm_mt_sms_adapter_poll(&a)>=0 && !a.aborting);
            /* Explicit BTS invalidation, not a fabricated delivery, retires
             * the old token when the overall network guard later expires. */
            g_test_rf_state.bts.sdcch_dl.valid=0u;
            g_test_rf_state.bts.sdcch_dl.pub.pending=0u;
            ++g_test_rf_state.bts.sdcch_dl.pub.invalidated;
            expiry_cycles(a.transaction_deadline_cycle);
            assert(gsm_mt_sms_adapter_poll(&a)>=0 && a.aborting);
            assert(a.abort_reason==GSM_MT_SMS_ABORT_TIMEOUT);
        }
        expiry_release_tail(&a,&seq,1);
    }
    expiry_init(&a); seq=1u; expiry_page(&a,&seq); expiry_assignment(&a,&seq); expiry_sapi0(&a,&seq);
    unsigned clears_before=assignment_clears;
    ++g_test_rf_state.bts.assignment_generation;
    GsmBtsSdcchDl keep=g_test_rf_state.bts.sdcch_dl.pub;
    assert(gsm_mt_sms_adapter_poll(&a)>0 && a.transaction_complete && a.aborting);
    assert(assignment_clears==clears_before && !memcmp(&keep,&g_test_rf_state.bts.sdcch_dl.pub,sizeof keep));
    expiry_no_result(&a);
    expiry_fixture=expiry_p1_work=0;
    puts("MT expiry: exact page withdrawal, pending access race, SAPI0 release, first-payload deadline, invalidation and newer-owner fences");
}

static void test_mt_sms_yield_access(void)
{
    for (unsigned assigned=0u;assigned<2u;++assigned) {
        for (unsigned observation=0u;observation<2u;++observation) {
            GsmMtSmsAdapter a;
            unsigned seq=1u;
            expiry_init(&a);
            if (assigned) { expiry_page(&a,&seq); expiry_assignment(&a,&seq); }
            a.contention_native_seen=observation ? 255u : 0u;
            GsmMtSms protocol=a.sms;
            GsmBtsRxAssignment rx=g_test_rf_state.radio.rx_assignment;
            unsigned clears=assignment_clears, before=queues;
            assert(gsm_mt_sms_adapter_yield_unanswered(&a));
            assert(a.transaction_complete && a.aborting && !a.assigned);
            assert(a.abort_reason==GSM_MT_SMS_ABORT_MO_ACCESS);
            assert(!g_test_rf_state.bts.page.pending && !g_test_rf_state.radio.page_wave_valid);
            assert(assignment_clears==clears && queues==before);
            assert(!memcmp(&rx,&g_test_rf_state.radio.rx_assignment,sizeof rx));
            assert(!memcmp(&protocol,&a.sms,sizeof protocol)); expiry_no_result(&a);
        }
    }
    for (unsigned mode=0u;mode<3u;++mode) {
        GsmMtSmsAdapter a;
        unsigned seq=1u;
        expiry_init(&a);
        if (!mode) g_test_rf_state.bts.page.air_pending=1u;
        else {
            expiry_page(&a,&seq); expiry_assignment(&a,&seq);
            if (mode==1u) expiry_sapi0(&a,&seq);
            else ++g_test_rf_state.bts.assignment_generation;
        }
        GsmMtSmsAdapter before=a;
        assert(!gsm_mt_sms_adapter_yield_unanswered(&a));
        assert(!memcmp(&before,&a,sizeof a));
        if (!mode) {
            /* The existing air publication completes; a later CM-SERVICE
             * repost may yield without waiting for a second RACH. */
            g_test_rf_state.bts.page.pending=g_test_rf_state.bts.page.air_pending=0u;
            g_test_rf_state.radio.page_wave_valid=0u;
            ++g_test_rf_state.bts.page.delivered;
            assert(gsm_mt_sms_adapter_yield_unanswered(&a));
            expiry_no_result(&a);
        }
    }
    expiry_fixture=expiry_p1_work=0;
    puts("MT access yield: exact unsent page withdrawal, MO bearer preserved, no RP result; in-flight page, established link and newer assignment refused");
}

/* The parked input was reached by genuine CP/RP exchange in main. A real
 * RP result must not disable supervision of a still-owned SDCCH. */
static void test_mt_sms_completed_protocol_expiry(const GsmMtSmsAdapter *parked)
{
    for (unsigned refused=0u;refused<2u;++refused) {
        GsmMtSmsAdapter a=*parked;
        const GsmMtSms protocol=a.sms;
        assert(gsm_mt_sms_done(&a.sms) && gsm_mt_sms_handset_acked(&a.sms));
        memset(&g_test_rf_state,0,sizeof g_test_rf_state);
        a.rf=&g_test_rf_state;
        expiry_fixture=1; expiry_p1_work=0; expiry_clock_ok=1;
        expiry_now=1000u; expiry_reads=expiry_flip_read=0u;
        a.read_monotonic=expiry_clock; a.clock_ctx=&expiry_now;
        a.deadline_mono_ms=2000u;
        a.transaction_deadline_cycle=60u*GSM_MCU_HZ;
        g_test_rf_state.bts_on=1;
        g_test_rf_state.bts.epoch=a.config_epoch;
        g_test_rf_state.bts.assignment_generation=a.assignment_generation;
        g_test_rf_state.radio.acquisition.rpf=5000;
        g_test_rf_state.radio.rx_assignment.valid=1u;
        g_test_rf_state.radio.rx_assignment.generation=a.assignment_generation;
        queue_ok=!refused; page_ok=1;
        if (refused) {
            memset(&a.pending,0,sizeof a.pending);
            a.state=GSM_MT_SMS_ADAPTER_SMS_RELEASE_TX_READY;
        } else {
            assert(a.pending.kind==GSM_MT_SMS_ADAPTER_PENDING_RELEASE);
            /* Immutable missed-token evidence, not a fabricated delivery. */
            g_test_rf_state.bts.sdcch_dl.pub.missed=a.pending.missed_floor+1u;
        }
        expiry_cycles(a.transaction_deadline_cycle-1u);
        assert(gsm_mt_sms_adapter_poll(&a)>=0 && !a.aborting && !a.transaction_complete);
        expiry_cycles(a.transaction_deadline_cycle);
        assert(gsm_mt_sms_adapter_poll(&a)>=0 && a.aborting);
        assert(a.abort_reason==GSM_MT_SMS_ABORT_TIMEOUT && !a.transaction_complete);
        unsigned clears=assignment_clears;
        if (!refused) {
            assert(a.pending.kind==GSM_MT_SMS_ADAPTER_PENDING_RELEASE);
            assert(a.pending.source_seq!=parked->pending.source_seq);
            assert((uint64_t)a.pending.block_fn*5000u>g_test_rf_state.bts.clock.qs);
            deliver_last();
            assert(gsm_mt_sms_adapter_poll(&a)>0 && a.release_deadline_cycle);
        } else assert(!a.pending.pending && !a.release_deadline_cycle);
        uint64_t deadline=refused ? a.abort_deadline_cycle : a.release_deadline_cycle;
        expiry_cycles(deadline-1u);
        assert(gsm_mt_sms_adapter_poll(&a)>=0 && !a.transaction_complete);
        expiry_cycles(deadline);
        assert(gsm_mt_sms_adapter_poll(&a)>0 && a.transaction_complete);
        assert(assignment_clears==clears+1u);
        assert(!memcmp(&protocol,&a.sms,sizeof protocol));
        assert(gsm_mt_sms_handset_acked(&a.sms));
    }
    queue_ok=1; expiry_fixture=expiry_p1_work=0;
    puts("MT SMS completed RP keeps physical supervision: missed release retries, refused admission expires, genuine RP result retained");
}
