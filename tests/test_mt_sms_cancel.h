/* Real P1/layer-2 cancellation against the physical adapter. The existing
 * expiry fixture supplies BTS queue receipts; RF withdrawal is independently
 * covered by the real waveform suite. No private handset inputs. */
static void cancel_prelude(GsmMtSmsAdapter *a, unsigned *seq, int sapi3)
{
    expiry_init(a); *seq=1u;
    expiry_page(a,seq); expiry_assignment(a,seq); expiry_sapi0(a,seq);
    if (!sapi3) return;
    deliver_last(); assert(gsm_mt_sms_adapter_poll(a)>0);
    assert(a->pending.kind==GSM_MT_SMS_ADAPTER_PENDING_SAPI3_SABM);
    deliver_last(); assert(gsm_mt_sms_adapter_poll(a)>0);
    uint8_t f[23]; memset(f,0x2B,sizeof f); f[0]=0x0Fu; f[1]=0x73u; f[2]=1u;
    CobbaRfP1Event e=ul_event((*seq)++,a->sapi3_sabm_block_fn+17u,GSM_UL_LAPDM_UA,3u,f);
    assert(gsm_mt_sms_adapter_service_event(a,&e));
    assert(a->link_established && a->pending.kind==GSM_MT_SMS_ADAPTER_PENDING_SMS_I);
}

static uint32_t cancel_before_pending(GsmMtSmsAdapter *a)
{
    uint32_t fn=(a->pending.block_fn+GSM_UA_FN_MODULUS-6u)%GSM_UA_FN_MODULUS;
    expiry_cycles((uint64_t)(fn+4u)*5000u*12u);
    return fn;
}

static void cancel_cp_data_delivered(GsmMtSmsAdapter *a,unsigned *seq)
{
    while (a->pending.kind==GSM_MT_SMS_ADAPTER_PENDING_SMS_I) {
        deliver_last(); assert(gsm_mt_sms_adapter_poll(a)>0);
        uint8_t f[23]; memset(f,0x2B,sizeof f);
        f[0]=0x0Fu; f[1]=(uint8_t)(1u|(a->sms.tx_next<<5)); f[2]=1u;
        CobbaRfP1Event e=ul_event((*seq)++,a->sms_expected_ul_fn,GSM_UL_LAPDM_RR,3u,f);
        assert(gsm_mt_sms_adapter_service_event(a,&e));
    }
    assert(!a->pending.pending && a->sms.state==GSM_MT_SMS_WAIT_CP_ACK);
}

static void test_mt_sms_cancel(void)
{
    for (unsigned mode=0u;mode<7u;++mode) {
        GsmMtSmsAdapter a;
        unsigned seq;
        uint8_t f[23];
        cancel_prelude(&a,&seq,mode!=0u);
        uint32_t fn;
        if (mode==2u) {
            cancel_cp_data_delivered(&a,&seq);
            fn=(a.sms_last_ul_fn+51u)%GSM_UA_FN_MODULUS;
            expiry_cycles((uint64_t)(fn+4u)*5000u*12u);
        } else fn=cancel_before_pending(&a);
        /* Wire-driven abort also works for ordinary adapters without an
         * Internet clock binding. It never needs a handset observation. */
        a.read_monotonic=NULL;
        memset(f,0x2B,sizeof f); f[0]=mode==0u ? 1u : 0x0Du;
        f[1]=0x53u; f[2]=1u;
        uint8_t sapi=mode==0u ? 0u : 3u;
        enum gsm_ul_lapdm_kind kind=GSM_UL_LAPDM_DISC;
        if (mode==2u) {
            kind=GSM_UL_LAPDM_I;
            f[1]=(uint8_t)((a.sms.rx_next<<1)|(a.sms.tx_ns<<5)|0x10u);
            f[2]=0x0Du; f[3]=(uint8_t)(((a.sms.cp_ti^8u)<<4)|9u);
            f[4]=0x10u; f[5]=0x6Fu;
        }
        CobbaRfP1Event e=ul_event(seq++,fn,kind,sapi,f);
        ++e.assignment_generation;
        assert(!gsm_mt_sms_adapter_service_event(&a,&e) && !a.aborting);
        e=ul_event(seq++,fn,kind,sapi,f);
        if (mode==2u) {
            e.ul.l2[3]^=0x10u;
            assert(!gsm_mt_sms_adapter_service_event(&a,&e) && !a.aborting);
            e=ul_event(seq++,fn,kind,sapi,f); e.ul.l2[1]^=2u;
            assert(!gsm_mt_sms_adapter_service_event(&a,&e) && !a.aborting);
            e=ul_event(seq++,fn,kind,sapi,f); e.ul.l2[2]=0x11u;
            assert(!gsm_mt_sms_adapter_service_event(&a,&e) && !a.aborting);
            e=ul_event(seq++,fn,kind,sapi,f);
        }
        if (mode>=4u) queue_ok=0;
        GsmMtSms before=a.sms;
        assert(gsm_mt_sms_adapter_service_event(&a,&e) && a.aborting);
        assert(a.abort_reason==GSM_MT_SMS_ABORT_HANDSET);
        assert(!memcmp(&before,&a.sms,sizeof before) && !a.transaction_complete);
        expiry_no_result(&a);
        if (mode>=4u) {
            assert(!a.pending.pending && a.state==GSM_MT_SMS_ADAPTER_ABORT_ACK_TX_READY);
            if (mode==5u) {
                expiry_cycles(a.abort_deadline_cycle);
                assert(gsm_mt_sms_adapter_poll(&a)>0 && a.transaction_complete);
                expiry_no_result(&a); continue;
            }
            expiry_cycles(g_test_rf_state.bts.clock.cycle+500000u*12u);
            queue_ok=1;
            assert(gsm_mt_sms_adapter_poll(&a)>0 && a.pending.pending);
            assert((uint64_t)a.pending.block_fn*5000u>g_test_rf_state.bts.clock.qs);
        }
        assert(a.pending.kind==GSM_MT_SMS_ADAPTER_PENDING_ABORT_ACK);
        assert(a.pending.l2[0]==(mode==0u ? 1u : mode==2u ? 0x0Fu : 0x0Du));
        assert(a.pending.l2[1]==(mode==2u ? (uint8_t)(0x11u|(((a.sms.rx_next+1u)&7u)<<5)) : 0x73u));
        unsigned admitted=queues;
        e=ul_event(seq++,fn,kind,sapi,f);
        assert(gsm_mt_sms_adapter_service_event(&a,&e) && queues==admitted);
        if (mode==3u) {
            g_test_rf_state.bts.sdcch_dl.pub.pending=0u;
            g_test_rf_state.bts.sdcch_dl.pub.air_pending=1u;
            g_test_rf_state.bts.sdcch_dl.air=1u;
            memset(f,0x2B,sizeof f); f[0]=1u; f[1]=0x53u; f[2]=1u;
            e=ul_event(seq++,fn+51u,GSM_UL_LAPDM_DISC,0u,f);
            assert(gsm_mt_sms_adapter_service_event(&a,&e));
            assert(a.cancel_kind==GSM_MT_SMS_CANCEL_SAPI0_DISC && queues==admitted);
            deliver_last(); assert(gsm_mt_sms_adapter_poll(&a)>0 && !a.transaction_complete);
            assert(a.pending.kind==GSM_MT_SMS_ADAPTER_PENDING_ABORT_ACK && a.pending.l2[0]==1u);
        }
        if (mode==6u) {
            unsigned cleared=assignment_clears;
            ++g_test_rf_state.bts.epoch;
            deliver_last(); assert(gsm_mt_sms_adapter_poll(&a)>0 && a.transaction_complete);
            assert(assignment_clears==cleared); expiry_no_result(&a); continue;
        }
        deliver_last(); g_test_rf_state.bts.sdcch_dl.pub.provenance^=1u;
        assert(gsm_mt_sms_adapter_poll(&a)>=0 && !a.transaction_complete && a.pending.pending);
        g_test_rf_state.bts.sdcch_dl.pub.provenance=queued.provenance;
        assert(gsm_mt_sms_adapter_poll(&a)>0);
        if (mode==0u || mode==3u) assert(a.transaction_complete);
        else expiry_release_tail(&a,&seq,0);
        expiry_no_result(&a);
    }
    puts("MT early clear: SAPI0/SAPI3 DISC, correlated CP-ERROR/P-F, exact ACK, retries, preemption, queue failure and cell fencing");
}

static void test_mt_sms_clear_deadline(void)
{
    GsmMtSmsAdapter a;
    unsigned seq;
    uint8_t f[23];
    cancel_prelude(&a,&seq,1);
    uint32_t fn=cancel_before_pending(&a);
    memset(f,0x2B,sizeof f); f[0]=0x0Du; f[1]=0x53u; f[2]=1u;
    CobbaRfP1Event e=ul_event(seq++,fn,GSM_UL_LAPDM_DISC,3u,f);
    assert(gsm_mt_sms_adapter_service_event(&a,&e));
    deliver_last(); assert(gsm_mt_sms_adapter_poll(&a)>0);
    assert(a.pending.kind==GSM_MT_SMS_ADAPTER_PENDING_RELEASE);
    deliver_last(); assert(gsm_mt_sms_adapter_poll(&a)>0);
    uint64_t deadline=a.release_deadline_cycle;
    assert(deadline && !a.transaction_complete);
    GsmMtSms before=a.sms;
    for (unsigned repeat=0u;repeat<2u;++repeat) {
        expiry_cycles(deadline-(2u-repeat)*GSM_MCU_HZ);
        fn=(uint32_t)(g_test_rf_state.bts.clock.qs/5000u);
        e=ul_event(seq++,fn,GSM_UL_LAPDM_DISC,3u,f);
        assert(gsm_mt_sms_adapter_service_event(&a,&e));
        assert(a.pending.kind==GSM_MT_SMS_ADAPTER_PENDING_ABORT_ACK);
        deliver_last(); assert(gsm_mt_sms_adapter_poll(&a)>0);
        assert(a.pending.kind==GSM_MT_SMS_ADAPTER_PENDING_RELEASE);
        deliver_last(); assert(gsm_mt_sms_adapter_poll(&a)>0);
        assert(a.release_deadline_cycle==deadline && !a.transaction_complete);
    }
    expiry_cycles(deadline-1u);
    fn=(uint32_t)(g_test_rf_state.bts.clock.qs/5000u);
    e=ul_event(seq++,fn,GSM_UL_LAPDM_DISC,3u,f);
    assert(gsm_mt_sms_adapter_service_event(&a,&e) && a.pending.pending);
    expiry_cycles(deadline+1u);
    assert(gsm_mt_sms_adapter_poll(&a)>=0 && !a.transaction_complete);
    /* An issued ACK still needs its real receipt. Afterwards no duplicate
     * clear can buy another CHANNEL RELEASE or restart the first guard. */
    unsigned admitted=queues;
    deliver_last(); assert(gsm_mt_sms_adapter_poll(&a)>0 && a.transaction_complete);
    assert(queues==admitted && !a.pending.pending);
    assert(!memcmp(&before,&a.sms,sizeof before)); expiry_no_result(&a);
    puts("MT clear retries retain first transmitted release deadline and drain issued ACKs before retirement");
}
