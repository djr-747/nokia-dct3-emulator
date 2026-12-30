#include "harness/scenarios/gsm_mt_sms_adapter.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/clocks.h"
#include "test_gsm_sms_assignment.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static CobbaRfSdcchDlRequest queued;
static GsmBtsSdcchDl ledger;
static unsigned queues;
static unsigned page_queues;
static int queue_ok = 1;
static int page_ok = 1;
static unsigned baselines;
static unsigned assignment_clears;
static int expiry_fixture, expiry_p1_work;
int cobba_rf_p1_has_work(const GsmBtsState *b, const CobbaRadio *r)
{ (void)b; (void)r; return expiry_p1_work; }

int cobba_rf_bts_queue_page(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, int bts_on, int bts_locked, uint32_t bts_phase_qs, const char *imsi)
{
    (void)handset; (void)bts_on; (void)bts_locked;
    if (!imsi || !page_ok) return 0;
    ++page_queues;
    if (expiry_fixture) {
        ++bts->page.seq; bts->page.cfg_epoch=bts->epoch;
        bts->page.pending=1u; bts->page.air_pending=0u;
        bts->page.block_start_qs=bts->clock.qs+bts_phase_qs+100000u;
        bts->page.block_slot_end_qs=bts->page.block_start_qs+16000u;
        radio->page_wave_valid=1u;
    }
    return 1;
}
void cobba_rf_p1_stream_baseline(CobbaRfOwner *o) {
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    int bts_locked = *o->bts_locked; (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg; (void)bts_locked; ++baselines; }
void cobba_rf_bts_rx_assignment_clear(CobbaRfOwner *o) {
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int bts_on = *o->bts_on;
    int bts_locked = *o->bts_locked;
    uint64_t emit_qs = *o->bts_emit_qs;
    int sync_pending = *o->ctsi_sync_pending;
    int release_resync = *o->ctsi_release_resync; (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_locked; (void)emit_qs; (void)sync_pending; (void)release_resync; ++assignment_clears;
    if (expiry_fixture) { ++bts->assignment_generation; radio->rx_assignment.valid=0u;
        bts->sdcch_dl.valid=0u; bts->sdcch_dl.pub.pending=bts->sdcch_dl.pub.air_pending=0u; }
}

int cobba_rf_bts_queue_sdcch_dl(CobbaRfOwner *o, const CobbaRfSdcchDlRequest *r)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    const int *bts_locked = o->bts_locked;
    int *master_dirty = o->rf_master_service_dirty;
    (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg; (void)bts_locked; (void)master_dirty;
    assert(r);
    queued = *r;
    if (!queue_ok) return 0;
    ++queues;
    if (expiry_fixture) {
        GsmBtsSdcchDl *p=&bts->sdcch_dl.pub;
        p->pending=1u; p->air_pending=0u;
        p->source_seq=r->meta.source_seq; p->block_fn=r->block_fn;
        p->cfg_epoch=r->meta.cfg_epoch; p->assignment_generation=r->assignment_generation;
        p->native_config_epoch=r->native_config_epoch; p->source=r->source; p->provenance=r->provenance;
        p->arfcn=r->meta.arfcn; p->bsic=r->meta.bsic; p->tn=r->meta.tn; p->subslot=r->meta.subslot; p->tsc=r->meta.tsc;
        memcpy(p->l2,r->l2,sizeof p->l2);
        bts->sdcch_dl.valid=1u; bts->sdcch_dl.air=0u;
        bts->sdcch_dl.start_qs=(uint64_t)r->block_fn*5000u+(uint64_t)r->meta.tn*625u;
    }
    return 1;
}
static CobbaRfState g_test_rf_state;
void cobba_rf_sdcch_dl_ledger(CobbaRfOwner *o, GsmBtsSdcchDl *out)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg;
    if (out) *out = expiry_fixture ? bts->sdcch_dl.pub : ledger;
}

/* Fail-closed default (pending): the re-page test below drives this
 * explicitly; every older flow must observe no re-arm. */
static GsmBtsPage page_ledger;
void cobba_rf_page_ledger(CobbaRfOwner *o, GsmBtsPage *out)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg;
    if (out) *out = expiry_fixture ? bts->page : page_ledger;
}

static CobbaRfP1Event base(CobbaRfP1EventType type, uint64_t seq)
{
    CobbaRfP1Event e;
    memset(&e, 0, sizeof e);
    e.type = type; e.sequence = seq; e.valid = 1u;
    return e;
}

static void tuple(CobbaRfP1Event *e)
{
    e->assignment_generation = 7u; e->config_epoch = 8u;
    e->native_config_epoch = 9u; e->assignment_valid = 1u;
    e->config_valid = 1u; e->native_config_valid = 1u;
    e->arfcn = 1u; e->bsic = 5u; e->channel_type = 8u;
    e->tn = 1u; e->subslot = 0u; e->tsc = 5u;
    e->arfcn_valid = e->bsic_valid = e->channel_type_valid = 1u;
    e->tn_valid = e->subslot_valid = e->tsc_valid = 1u;
    if (e->type==COBBA_RF_P1_ASSIGNMENT) {
        g_test_rf_state.bts.epoch=e->config_epoch;
        g_test_rf_state.bts.assignment_generation=e->assignment_generation;
    }
}

static CobbaRfP1Event ul_event(uint64_t seq, uint32_t fn,
                               enum gsm_ul_lapdm_kind kind, uint8_t sapi,
                               const uint8_t *l2)
{
    CobbaRfP1Event e = base(COBBA_RF_P1_UL_BLOCK, seq);
    tuple(&e); e.block_fn = fn; e.ul.meta.block_fn = fn;
    e.ul.meta.cfg_epoch = 7u; e.ul.meta.source_seq = seq + 100u;
    e.ul.meta.arfcn = 1u; e.ul.meta.bsic = 5u; e.ul.meta.tn = 1u;
    e.ul.meta.subslot = 0u; e.ul.meta.tsc = 5u;
    e.ul.decode_result = GSM_UL_DECODE_OK;
    e.ul.lapdm.kind = kind; e.ul.lapdm.sapi = sapi;
    memcpy(e.ul.l2, l2, GSM_UA_L2_BYTES);
    return e;
}

static CobbaRfP1Event sacch_event(uint64_t seq, uint32_t fn)
{
    CobbaRfP1Event e = base(COBBA_RF_P1_SACCH_DL, seq);
    e.block_fn = fn;
    return e;
}

static void deliver_last(void)
{
    GsmBtsSdcchDl *out=expiry_fixture ? &g_test_rf_state.bts.sdcch_dl.pub : &ledger;
    ++out->delivered;
    out->source_seq = queued.meta.source_seq;
    out->block_fn = queued.block_fn;
    out->cfg_epoch = queued.meta.cfg_epoch;
    out->assignment_generation = queued.assignment_generation;
    out->native_config_epoch = queued.native_config_epoch;
    out->arfcn = queued.meta.arfcn; out->bsic = queued.meta.bsic;
    out->tn = queued.meta.tn; out->subslot = queued.meta.subslot;
    out->tsc = queued.meta.tsc;
    out->source = queued.source; out->provenance = queued.provenance;
    memcpy(out->l2, queued.l2, sizeof out->l2);
    if (expiry_fixture) {
        uint64_t qs=(uint64_t)(queued.block_fn+3u)*5000u+(uint64_t)queued.meta.tn*625u+672u;
        if (g_test_rf_state.bts.clock.qs<qs) {
            g_test_rf_state.bts.clock.qs=qs; g_test_rf_state.bts.clock.cycle=qs*12u;
        }
        out->pending=out->air_pending=0u; out->history_valid=1u; g_test_rf_state.bts.sdcch_dl.air=0u;
    }
}

static void handset_rr(uint8_t f[GSM_UA_L2_BYTES], uint8_t nr)
{
    memset(f, 0x2b, GSM_UA_L2_BYTES);
    f[0] = 0x0f; f[1] = (uint8_t)(0x01u | ((nr & 7u) << 5)); f[2] = 1u;
}

static void handset_rp_ack(uint8_t f[GSM_UA_L2_BYTES], uint8_t ns,
                           uint8_t nr, uint8_t ti, uint8_t mr)
{
    uint8_t rp[2], cp[8]; size_t n, cn;
    GsmSmsRpAck ack = { .mti = 0x02u, .mr = mr };
    assert(gsm_sms_rp_ack_encode(&ack, rp, sizeof rp, &n) == GSM_SMS_OK);
    assert(gsm_sms_cp_data_encode_ex(ti, rp, n, 1u, cp, sizeof cp, &cn) == GSM_SMS_OK);
    memset(f, 0x2b, GSM_UA_L2_BYTES);
    f[0] = 0x0du; f[1] = (uint8_t)(((ns & 7u) << 1) | ((nr & 7u) << 5));
    f[2] = (uint8_t)((cn << 2) | 1u);
    memcpy(f + 3u, cp, cn);
}

static NativeD2mReport native_ua(const uint8_t ua[GSM_UA_L2_BYTES],
                                 uint64_t seq, uint32_t fn)
{
    NativeD2mReport r;
    memset(&r, 0, sizeof r);
    r.sequence = seq; r.head_advanced = 1u; r.head_before = 10u;
    r.head_after = 11u; r.op = 0x80u; r.len = 33u; r.fn = fn;
    r.fn_valid = 1u; r.body[0] = 0x80u; r.body[1] = 5u;
    r.body[3] = (uint8_t)(fn >> 16); r.body[4] = (uint8_t)(fn >> 8);
    r.body[5] = (uint8_t)fn; r.body[6] = 0u; r.body[7] = 1u;
    r.assignment_generation = 7u; r.config_epoch = 8u;
    r.native_config_epoch = 9u; r.assignment_valid = 1u;
    r.config_valid = 1u; r.native_config_valid = 1u;
    r.arfcn = 1u; r.bsic = 5u; r.channel_type = 8u;
    r.tn = 1u; r.subslot = 0u; r.tsc = 5u;
    r.arfcn_valid = r.bsic_valid = r.channel_type_valid = 1u;
    r.tn_valid = r.subslot_valid = r.tsc_valid = 1u;
    memcpy(r.body + 10u, ua, GSM_UA_L2_BYTES);
    return r;
}

static void handset_segmented_result_tail(const GsmMtSmsAdapter *parked, unsigned *sequence)
{
    for (unsigned error=0u;error<2u;++error) {
        GsmMtSmsAdapter a=*parked;
        GsmSmsRpAck ack={0}; GsmSmsRpError failure={0};
        uint8_t rp[248],cp[252],f[23]; size_t n,cn;
        ack.mti=2u; ack.mr=a.sms.rp_mr; ack.user_data.present=1u;
        ack.user_data.len=GSM_SMS_RP_RESULT_UD_MAX;
        for (unsigned i=0u;i<ack.user_data.len;++i) ack.user_data.data[i]=(uint8_t)(i*37u);
        failure.mti=4u; failure.mr=a.sms.rp_mr; failure.cause=22u;
        failure.diagnostic_present=1u; failure.diagnostic=0xA5u; failure.user_data=ack.user_data;
        assert((error ? gsm_sms_rp_error_encode(&failure,rp,sizeof rp,&n) :
            gsm_sms_rp_ack_encode(&ack,rp,sizeof rp,&n))==GSM_SMS_OK);
        assert(gsm_sms_cp_data_encode_ex((uint8_t)(a.sms.cp_ti^8u),rp,n,
            a.sms.cp_data_normative_iei,cp,sizeof cp,&cn)==GSM_SMS_OK);
        for (size_t at=0u;at<cn;) {
            size_t take=cn-at; if (take>20u) take=20u;
            int more=at+take<cn;
            memset(f,0x2b,sizeof f); f[0]=0x0Du;
            f[1]=(uint8_t)((a.sms.rx_next<<1)|(a.sms.tx_next<<5));
            f[2]=(uint8_t)((take<<2)|(more ? 2u : 0u)|1u); memcpy(f+3u,cp+at,take);
            CobbaRfP1Event e=ul_event((*sequence)++,a.sms_expected_ul_fn,GSM_UL_LAPDM_I,3u,f);
            queue_ok=0;
            assert(gsm_mt_sms_adapter_service_event(&a,&e));
            assert(!a.pending.pending && !gsm_mt_sms_done(&a.sms));
            assert(gsm_mt_sms_handset_acked(&a.sms)==(!more && !error));
            assert(gsm_mt_sms_handset_error(&a.sms,NULL)==(!more && error));
            queue_ok=1; assert(gsm_mt_sms_adapter_poll(&a)>0);
            assert(a.pending.kind==GSM_MT_SMS_ADAPTER_PENDING_SMS_RR);
            deliver_last(); ledger.provenance^=1u;
            assert(gsm_mt_sms_adapter_poll(&a)>=0 && a.pending.pending);
            ledger.provenance=queued.provenance;
            assert(gsm_mt_sms_adapter_poll(&a)>0);
            if (more) {
                assert(a.state==GSM_MT_SMS_ADAPTER_SMS_WAIT_RP_ACK && !a.pending.pending);
                assert(!gsm_mt_sms_handset_acked(&a.sms) && !gsm_mt_sms_handset_error(&a.sms,NULL));
            } else assert(a.pending.kind==GSM_MT_SMS_ADAPTER_PENDING_SMS_CP_ACK);
            at+=take;
        }
        assert(!a.sms.rp_rx_len && a.sms.rp_user_data.len==ack.user_data.len &&
            !memcmp(a.sms.rp_user_data.data,ack.user_data.data,ack.user_data.len));
        assert(a.sms.rp_diagnostic_present==error && a.sms.rp_diagnostic==(error ? 0xA5u : 0u));
        deliver_last(); (void)gsm_mt_sms_adapter_poll(&a);
        assert(a.state==GSM_MT_SMS_ADAPTER_SMS_WAIT_FINAL_RR);
        handset_rr(f,a.sms.tx_next);
        CobbaRfP1Event e=ul_event((*sequence)++,a.sms_expected_ul_fn,GSM_UL_LAPDM_RR,3u,f);
        queue_ok=0;
        assert(gsm_mt_sms_adapter_service_event(&a,&e) && gsm_mt_sms_done(&a.sms));
        assert(a.state==GSM_MT_SMS_ADAPTER_SMS_RELEASE_TX_READY && !gsm_mt_sms_adapter_complete(&a));
    }
    queue_ok=1;
    puts("MT SMS adapter: full segmented RP result, no partial verdict, exact delivery of each RR and CP tail");
}

static void handset_error_tail(const GsmMtSmsAdapter *parked, unsigned *sequence)
{
    const uint8_t causes[] = {22u, 0u, 111u};
    for (unsigned i = 0; i < sizeof causes; ++i) {
        GsmMtSmsAdapter a = *parked;
        GsmSmsRpError error = {
            .mti = 0x04u, .mr = a.sms.rp_mr, .cause = causes[i]
        };
        uint8_t rp[4], cp[12], f[GSM_UA_L2_BYTES], observed = 0xffu;
        size_t n, cn;
        assert(gsm_sms_rp_error_encode(&error, rp, sizeof rp, &n) == GSM_SMS_OK);
        assert(gsm_sms_cp_data_encode_ex((uint8_t)(a.sms.cp_ti ^ 8u), rp, n,
            a.sms.cp_data_normative_iei, cp, sizeof cp, &cn) == GSM_SMS_OK);
        memset(f, 0x2b, sizeof f); f[0] = 0x0du;
        f[1] = (uint8_t)((a.sms.rx_next << 1) | (a.sms.tx_next << 5));
        f[2] = (uint8_t)((cn << 2) | 1u); memcpy(f + 3u, cp, cn);
        CobbaRfP1Event e = ul_event((*sequence)++, a.sms_expected_ul_fn,
                                     GSM_UL_LAPDM_I, 3u, f);
        queue_ok = 0;
        assert(gsm_mt_sms_adapter_service_event(&a, &e));
        assert(gsm_mt_sms_handset_error(&a.sms, &observed) && observed == causes[i]);
        assert(!gsm_mt_sms_handset_acked(&a.sms) && !a.pending.pending);
        queue_ok = 1; assert(gsm_mt_sms_adapter_poll(&a));
        assert(a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_RR_DELIVERY);
        queue_ok = 0; deliver_last(); (void)gsm_mt_sms_adapter_poll(&a);
        assert(a.state == GSM_MT_SMS_ADAPTER_SMS_TX_READY &&
               a.sms.state == GSM_MT_SMS_SEND_CP_ACK);
        queue_ok = 1; assert(gsm_mt_sms_adapter_poll(&a));
        assert(a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_CP_ACK_DELIVERY);
        deliver_last(); (void)gsm_mt_sms_adapter_poll(&a);
        assert(a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_FINAL_RR);
        handset_rr(f, a.sms.tx_next);
        e = ul_event((*sequence)++, a.sms_expected_ul_fn, GSM_UL_LAPDM_RR, 3u, f);
        queue_ok = 0;
        assert(gsm_mt_sms_adapter_service_event(&a, &e));
        assert(gsm_mt_sms_done(&a.sms) && !gsm_mt_sms_handset_acked(&a.sms));
        assert(a.state == GSM_MT_SMS_ADAPTER_SMS_RELEASE_TX_READY &&
               !gsm_mt_sms_adapter_complete(&a));
        assert(gsm_mt_sms_handset_error(&a.sms, &observed) && observed == causes[i]);
    }
    queue_ok = 1;
    puts("MT SMS adapter: genuine RP-ERROR retained through CP tail and release admission");
}

#include "test_mt_sms_expiry.h"
#include "test_mt_sms_cancel.h"

int main(int argc,char **argv)
{
    int status_report=argc==2 && !strcmp(argv[1],"status-report");
    assert(argc==1 || status_report);
    static uint8_t ud[5];
    GsmMtSmsConfig cfg;
    GsmMtSmsAdapter a;
    a.rf = &g_test_rf_state;
    CobbaRfP1Event e;
    NativeD2mReport n;
    uint8_t sabm[GSM_UA_L2_BYTES], ua[GSM_UA_L2_BYTES];
    uint8_t cmc[GSM_UA_L2_BYTES], sapi3_ua[GSM_UA_L2_BYTES];
    unsigned seq = 1u;
    int negatives_done = 0;
    unsigned pre_release_queues;
    GsmMtSmsAdapter relack_park;
    GsmMtSmsAdapter release_park;
    int relack_parked = 0;

    page_ledger.pending = 1u;

    memset(ud, 0x41, sizeof ud);
    memset(&cfg, 0, sizeof cfg);
    cfg.originator.digits = "12345"; cfg.smsc.digits = "98765";
    cfg.cp_data_normative_iei = 0u;
    cfg.septets = ud; cfg.septet_count = sizeof ud;
    /* Run the complete physical journey with raw UCS2/concat DELIVER or a
     * STATUS-REPORT. Neither may be flattened into the text API. */
    {
        static const uint8_t deliver[] = {
            0x44,0x05,0x81,0x21,0x43,0xf5,0x00,0x08,
            0x62,0x11,0x42,0x31,0x45,0x00,0x00,0x0a,
            0x05,0x00,0x03,0x7a,0x02,0x01,0x00,0x41,0x00,0x42
        };
        static const uint8_t report[]={6,0x5a,5,0x81,0x21,0x43,0xf5,
            0x62,0x11,0x52,0x32,0x95,0x10,0,0x62,0x11,0x62,0,0,0,0,0};
        const uint8_t *tpdu=status_report ? report : deliver;
        size_t tpdu_len=status_report ? sizeof report : sizeof deliver;
        uint8_t rpdu[GSM_SMS_MAX_RPDU_BYTES], ti;
        size_t rpdu_len;
        GsmSmsRpData rp;
        assert(gsm_mt_sms_adapter_init_tpdu(&a, &cfg, tpdu, tpdu_len));
        assert(a.rf == &g_test_rf_state);
        assert(gsm_sms_cp_data_decode(a.sms.cp, a.sms.cp_len, &ti,
            rpdu, sizeof rpdu, &rpdu_len) == GSM_SMS_OK);
        assert(gsm_sms_rp_data_decode(rpdu, rpdu_len, &rp) == GSM_SMS_OK);
        assert(rp.ud_len == tpdu_len && !memcmp(rp.ud, tpdu, tpdu_len));
    }
    assert(a.no_cipher);
    {
        GsmMtSmsAdapter unbound = {0};
        assert(gsm_mt_sms_adapter_init(&unbound, &cfg));
        assert(!gsm_mt_sms_adapter_arm(&unbound, "12345") && !unbound.started);
    }
    /* Exercise the explicitly configured CMC exchange as well as the
     * ordinary unciphered network policy below. */
    gsm_mt_sms_adapter_set_no_cipher(&a, 0);
    assert(!gsm_mt_sms_adapter_arm(&a, "12x45"));
    page_ok = 0; assert(!gsm_mt_sms_adapter_arm(&a, "12345"));
    assert(!a.started && baselines == 1u);
    page_ok = 1; assert(gsm_mt_sms_adapter_arm(&a, "12345"));
    assert(a.started && baselines == 2u);
    e = base(COBBA_RF_P1_PAGE, seq++); assert(gsm_mt_sms_adapter_service_event(&a, &e));
    e = base(COBBA_RF_P1_RACH, seq++); e.decoded = 1u; e.block_fn = 100u;
    assert(gsm_mt_sms_adapter_service_event(&a, &e));
    e = base(COBBA_RF_P1_AGCH, seq++); assert(gsm_mt_sms_adapter_service_event(&a, &e));
    e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e);
    assert(gsm_mt_sms_adapter_service_event(&a, &e));
    { CobbaRfP1Event bad = e; bad.sequence = seq++; bad.config_epoch++;
      assert(!gsm_mt_sms_adapter_service_event(&a, &bad)); }

    memset(sabm, 0x2Bu, sizeof sabm);
    sabm[0] = 0x01u; sabm[1] = 0x3Fu; sabm[2] = 0x41u;
    sabm[3] = 0x06u; sabm[4] = 0x27u;
    for (unsigned i = 5u; i < 19u; ++i) sabm[i] = (uint8_t)(i + 1u);
    assert(gsm_ua_build_from_sabm(sabm, ua));
    /* A structurally valid native UA may arrive before IA binds the tuple;
     * retain it and validate it when assignment is installed. */
    {
        GsmMtSmsAdapter pre;
        pre.rf = &g_test_rf_state;
        NativeD2mReport np = native_ua(ua, 1u, 207u);
        assert(gsm_mt_sms_adapter_init(&pre, &cfg));
        gsm_mt_sms_adapter_set_no_cipher(&pre, 0);
        assert(gsm_mt_sms_adapter_arm(&pre, "12345"));
        e = base(COBBA_RF_P1_PAGE, 1u); assert(gsm_mt_sms_adapter_service_event(&pre, &e));
        e = base(COBBA_RF_P1_RACH, 2u); e.decoded = 1u; e.block_fn = 100u;
        assert(gsm_mt_sms_adapter_service_event(&pre, &e));
        e = base(COBBA_RF_P1_AGCH, 3u); assert(gsm_mt_sms_adapter_service_event(&pre, &e));
        assert(gsm_mt_sms_adapter_service_native(&pre, &np));
        e = base(COBBA_RF_P1_ASSIGNMENT, 4u); tuple(&e);
        assert(gsm_mt_sms_adapter_service_event(&pre, &e));
        assert(pre.native_pending);
    }
    { uint8_t bad_sabm[GSM_UA_L2_BYTES]; memcpy(bad_sabm, sabm, sizeof bad_sabm);
      bad_sabm[19] = 0x00u;
      e = ul_event(seq++, 199u, GSM_UL_LAPDM_SABM, 0u, bad_sabm);
      assert(!gsm_mt_sms_adapter_service_event(&a, &e)); }
    e = ul_event(seq, 200u, GSM_UL_LAPDM_SABM, 0u, sabm);
    for (unsigned i = 0; ; i++) {
        CobbaRfP1Event bad = e;
        if (!vary_sms_uplink(&bad, i)) break;
        bad.sequence = seq++;
        assert(!gsm_mt_sms_adapter_service_event(&a, &bad));
        assert(a.state == GSM_MT_SMS_ADAPTER_WAIT_PAGING_RESPONSE);
    }
    e.sequence = seq++;
    assert(gsm_mt_sms_adapter_service_event(&a, &e));
    n = native_ua(ua, 1u, 207u);
    { NativeD2mReport bad = n; bad.body[5] ^= 1u;
      assert(!gsm_mt_sms_adapter_service_native(&a, &bad)); }
    n.sequence = 2u;
    /* Native evidence may precede the automatic P1 UA marker. */
    assert(gsm_mt_sms_adapter_service_native(&a, &n));
    { NativeD2mReport wrong_fn = n;
      wrong_fn.sequence = 3u; wrong_fn.fn = 206u;
      wrong_fn.body[3] = 0u; wrong_fn.body[4] = 0u; wrong_fn.body[5] = 206u;
      assert(gsm_mt_sms_adapter_service_native(&a, &wrong_fn));
      n.sequence = 4u;
      assert(gsm_mt_sms_adapter_service_native(&a, &n)); }
    { uint32_t ua_fn; assert(gsm_ua_next_sdcch8_block(200u, &ua_fn));
      e = base(COBBA_RF_P1_UA, seq++); tuple(&e); e.block_fn = ua_fn;
      e.delivery_fn = 250u; (void)gsm_mt_sms_adapter_service_event(&a, &e);
      assert(a.state == GSM_MT_SMS_ADAPTER_WAIT_UA && queues == 0u);
      e.sequence = seq++; e.delivery_fn = 207u; }
    for (unsigned i = 0; ; i++) {
        CobbaRfP1Event bad = e;
        if (!vary_sms_assignment(&bad, i)) break;
        bad.sequence = seq++;
        assert(!gsm_mt_sms_adapter_service_event(&a, &bad));
        assert(a.state == GSM_MT_SMS_ADAPTER_WAIT_UA && !a.contention_ua_delivered);
    }
    a.assigned = 0;
    e.sequence = seq++;
    assert(!gsm_mt_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MT_SMS_ADAPTER_WAIT_UA && !a.contention_ua_delivered);
    a.assigned = 1;
    e.sequence = seq++;
    queue_ok = 0;
    assert(gsm_mt_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MT_SMS_ADAPTER_WAIT_UA && queues == 0u);
    { NativeD2mReport wrong = n;
      wrong.sequence = 5u; wrong.fn = 206u;
      wrong.body[3] = 0u; wrong.body[4] = 0u; wrong.body[5] = 206u;
      assert(!gsm_mt_sms_adapter_service_native(&a, &wrong));
      assert(a.native_pending && a.native_pending_report.fn == 207u); }
    queue_ok = 1;
    n.sequence = 6u;
    assert(gsm_mt_sms_adapter_service_native(&a, &n));
    /* W1: the handset-private native epoch must not gate normal matching —
     * an otherwise-exact report with epoch 0/invalid still latches. */
    { NativeD2mReport noepoch = n;
      noepoch.sequence = 7u; noepoch.native_config_epoch = 0u;
      noepoch.native_config_valid = 0u;
      assert(gsm_mt_sms_adapter_service_native(&a, &noepoch));
      assert(a.native_pending && a.native_pending_report.fn == 207u); }
    assert(queues == 0u && a.state == GSM_MT_SMS_ADAPTER_WAIT_UA);
    (void)gsm_mt_sms_adapter_poll(&a);
    assert(a.state == GSM_MT_SMS_ADAPTER_WAIT_CIPHER_DELIVERY);
    assert(queues == 1u && queued.l2[3] == 0x06u && queued.l2[4] == 0x35u &&
           queued.l2[5] == 0x00u);
    /* Fresh SAPI-0 link at UA: our next N(S) is 0 until the cipher
     * I-frame is delivered. */
    assert(a.sapi0_tx_ns == 0u);

    memset(cmc, 0x2Bu, sizeof cmc);
    cmc[0] = 0x01u; cmc[1] = 0x30u; cmc[2] = 0x09u;
    cmc[3] = 0x06u; cmc[4] = 0x32u;
    e = ul_event(seq++, 300u, GSM_UL_LAPDM_I, 0u, cmc);
    /* A Cipher Complete before exact CMC delivery is not evidence. */
    assert(!gsm_mt_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MT_SMS_ADAPTER_WAIT_CIPHER_DELIVERY);
    deliver_last(); (void)gsm_mt_sms_adapter_poll(&a);
    assert(a.state == GSM_MT_SMS_ADAPTER_WAIT_CIPHER_COMPLETE);
    /* Cipher delivery consumed our N(S)=0. */
    assert(a.sapi0_tx_ns == 1u);
    e = ul_event(seq++, 300u, GSM_UL_LAPDM_I, 0u, cmc);
    e.block_fn = 301u;
    assert(!gsm_mt_sms_adapter_service_event(&a, &e));
    e = ul_event(seq++, 300u, GSM_UL_LAPDM_I, 0u, cmc);
    queue_ok = 0;
    assert(!gsm_mt_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MT_SMS_ADAPTER_WAIT_CIPHER_COMPLETE &&
           a.cipher_complete_pending);
    queue_ok = 1; (void)gsm_mt_sms_adapter_poll(&a);
    assert(a.state == GSM_MT_SMS_ADAPTER_WAIT_RR_DELIVERY && queues == 2u);
    /* COMPLETE polled with N(S)=0. Acknowledge with N(R)=1 and F=1. */
    assert(!memcmp(queued.l2,
                  (const uint8_t[]){ 0x01, 0x31, 0x01 }, 3u));
    queue_ok = 0;
    deliver_last(); (void)gsm_mt_sms_adapter_poll(&a);
    assert(a.state == GSM_MT_SMS_ADAPTER_WAIT_RR_DELIVERY && queues == 2u);
    queue_ok = 1;
    (void)gsm_mt_sms_adapter_poll(&a);
    assert(a.state == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_SABM_DELIVERY && queues == 3u);
    memset(sapi3_ua, 0x2Bu, sizeof sapi3_ua);
    sapi3_ua[0] = 0x0Fu; sapi3_ua[1] = 0x73u; sapi3_ua[2] = 0x01u;
    deliver_last();
    e = ul_event(seq++, 400u, GSM_UL_LAPDM_UA, 3u, sapi3_ua);
    assert(!gsm_mt_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA);
    /* T200 SABM retry (live handset never hears SABM#1): re-air the stored
     * SABM when no UA arrives within 200 frames, max 5 tries, no L3
     * re-commit. Runs on a copy so the main flow keeps its original
     * air timestamp below. */
    {
        GsmMtSmsAdapter t = a;
        uint8_t idle[GSM_UA_L2_BYTES];
        uint32_t air0 = t.sapi3_sabm_block_fn;
        uint32_t gen_before = t.sms.generation;
        unsigned q_before = queues;
        memset(idle, 0x2Bu, sizeof idle);
        idle[0] = 0x01u; idle[1] = 0x03u; idle[2] = 0x01u;
        /* 199 frames of idle UL: no retry yet. */
        e = ul_event(seq++, (air0 + 199u) % GSM_UA_FN_MODULUS,
                     GSM_UL_LAPDM_RR, 0u, idle);
        assert(!gsm_mt_sms_adapter_service_event(&t, &e));
        assert(t.sapi3_sabm_retries == 0u && queues == q_before);
        assert(t.state == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA);
        /* 200 frames: first retry re-airs the identical SABM bytes. */
        e = ul_event(seq++, (air0 + 200u) % GSM_UA_FN_MODULUS,
                     GSM_UL_LAPDM_RR, 0u, idle);
        assert(!gsm_mt_sms_adapter_service_event(&t, &e));
        assert(t.sapi3_sabm_retries == 1u && queues == q_before + 1u);
        assert(memcmp(queued.l2, t.sapi3_sabm_l2, GSM_UA_L2_BYTES) == 0);
        assert(t.sms.generation == gen_before);
        assert(t.state == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA);
        /* Delivering the retry must not re-commit the one-shot L3 SABM. */
        deliver_last(); (void)gsm_mt_sms_adapter_poll(&t);
        assert(t.state == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA);
        assert(t.sms.generation == gen_before);
        /* The UA window rebases on the latest airing. */
        assert(t.sapi3_sabm_block_fn != air0);
        /* Retries cap at 5; further silence stays parked. ULs drive the
         * first three; SACCH keeps the same clock when the uplink goes
         * quiet (the live-3310 stall shape). */
        for (unsigned i = 1u; i < 4u; ++i) {
            e = ul_event(seq++, (t.sapi3_sabm_air_fn + 200u) % GSM_UA_FN_MODULUS,
                         GSM_UL_LAPDM_RR, 0u, idle);
            assert(!gsm_mt_sms_adapter_service_event(&t, &e));
            deliver_last(); (void)gsm_mt_sms_adapter_poll(&t);
        }
        assert(t.sapi3_sabm_retries == 4u);
        assert(queues == q_before + 4u);
        e = sacch_event(seq++, (t.sapi3_sabm_air_fn + 200u) % GSM_UA_FN_MODULUS);
        assert(!gsm_mt_sms_adapter_service_event(&t, &e));
        assert(t.sapi3_sabm_retries == 5u);
        assert(queues == q_before + 5u);
        deliver_last(); (void)gsm_mt_sms_adapter_poll(&t);
        assert(t.state == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA);
        assert(t.sms.generation == gen_before);
        e = ul_event(seq++, (t.sapi3_sabm_air_fn + 200u) % GSM_UA_FN_MODULUS,
                     GSM_UL_LAPDM_RR, 0u, idle);
        assert(!gsm_mt_sms_adapter_service_event(&t, &e));
        assert(t.sapi3_sabm_retries == 5u && queues == q_before + 5u);
        /* A UA answering the latest retry still links (queue held so the
         * state parks at TX_READY like the main flow). */
        queue_ok = 0;
        e = ul_event(seq++, (t.sapi3_sabm_block_fn + 17u) % GSM_UA_FN_MODULUS,
                     GSM_UL_LAPDM_UA, 3u, sapi3_ua);
        assert(gsm_mt_sms_adapter_service_event(&t, &e));
        assert(t.state == GSM_MT_SMS_ADAPTER_SMS_TX_READY);
        queue_ok = 1;
        /* Host-stepped drive (WCRD pattern): the scheduler re-asks on
         * steps when P1 goes quiet. Anchors on first call, fires on the
         * step gap, caps, never re-commits. Runs on a fresh copy so the
         * P1-driven counts above stay intact. */
        {
            GsmMtSmsAdapter h = a;
            unsigned h_before = queues;
            uint32_t gen_h = h.sms.generation;
            assert(!gsm_mt_sms_adapter_retry_sapi3(&h, 1000000ull));
            assert(h.sapi3_sabm_retries == 0u && queues == h_before);
            assert(!gsm_mt_sms_adapter_retry_sapi3(&h, 1000000ull + 3999999ull));
            assert(h.sapi3_sabm_retries == 0u && queues == h_before);
            assert(gsm_mt_sms_adapter_retry_sapi3(&h, 1000000ull + 4000000ull));
            assert(h.sapi3_sabm_retries == 1u && queues == h_before + 1u);
            assert(memcmp(queued.l2, h.sapi3_sabm_l2, GSM_UA_L2_BYTES) == 0);
            assert(h.sms.generation == gen_h);
            deliver_last(); (void)gsm_mt_sms_adapter_poll(&h);
            assert(h.state == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA);
            assert(h.sms.generation == gen_h);
            for (unsigned i = 1u; i < 5u; ++i) {
                assert(gsm_mt_sms_adapter_retry_sapi3(
                    &h, 1000000ull + 4000000ull * (i + 1u)));
                deliver_last(); (void)gsm_mt_sms_adapter_poll(&h);
            }
            assert(h.sapi3_sabm_retries == 5u);
            /* Cap holds; a UA answering the latest retry still links. */
            assert(!gsm_mt_sms_adapter_retry_sapi3(
                &h, 1000000ull + 4000000ull * 6u));
            assert(h.sapi3_sabm_retries == 5u);
            queue_ok = 0;
            e = ul_event(seq++, (h.sapi3_sabm_block_fn + 17u) % GSM_UA_FN_MODULUS,
                         GSM_UL_LAPDM_UA, 3u, sapi3_ua);
            assert(gsm_mt_sms_adapter_service_event(&h, &e));
            assert(h.state == GSM_MT_SMS_ADAPTER_SMS_TX_READY);
            queue_ok = 1;
        }
    }
    /* Tripwire records the miss for the fail path. */
    assert(a.ul_fn_mismatch_count == 1u);
    assert(a.ul_fn_mismatch_observed == 400u);
    assert(a.ul_fn_mismatch_expected ==
           (a.sapi3_sabm_block_fn + 17u) % GSM_UA_FN_MODULUS);
    e = ul_event(seq++, (a.sapi3_sabm_block_fn + 17u) % GSM_UA_FN_MODULUS,
                 GSM_UL_LAPDM_UA, 3u, sapi3_ua);
    e.sequence = a.sapi3_sabm_delivery_sequence;
    assert(!gsm_mt_sms_adapter_service_event(&a, &e));
    /* ±5 window: near-miss on the emulator grid still links. */
    e = ul_event(seq++, (a.sapi3_sabm_block_fn + 14u) % GSM_UA_FN_MODULUS,
                 GSM_UL_LAPDM_UA, 3u, sapi3_ua);
    queue_ok = 0;
    assert(gsm_mt_sms_adapter_service_event(&a, &e));
    assert(gsm_mt_sms_adapter_established(&a));
    assert(a.state == GSM_MT_SMS_ADAPTER_SMS_TX_READY && !a.sms_tx_pending &&
           a.sms.state == GSM_MT_SMS_SEND_I);
    queue_ok = 1;
    assert(gsm_mt_sms_adapter_poll(&a) > 0);

    /* The pure CP/RP leg starts only after the physical SAPI-3 UA.  Exercise
     * queue retry, exact delivery boundaries, a segmented I/RR exchange,
     * non-piggyback RP-ACK, RR then adjacent CP-ACK, and final RR. */
    assert(a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_I_DELIVERY && a.sms_tx_pending);
    deliver_last(); (void)gsm_mt_sms_adapter_poll(&a);
    while (a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_I_ACK ||
           a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_I_DELIVERY) {
        uint8_t f[GSM_UA_L2_BYTES];
        if (a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_I_DELIVERY) {
            deliver_last(); (void)gsm_mt_sms_adapter_poll(&a);
            continue;
        }
        handset_rr(f, a.sms.tx_next);
        if (!negatives_done) {
            negatives_done = 1;
            CobbaRfP1Event bad = ul_event(seq++, a.sms_expected_ul_fn + 1u,
                                          GSM_UL_LAPDM_RR, 3u, f);
            GsmMtSms before = a.sms;
            assert(!gsm_mt_sms_adapter_service_event(&a, &bad));
            assert(memcmp(&before, &a.sms, sizeof before) == 0);
            bad = ul_event(a.sms_ul_floor_event_seq,
                           a.sms_expected_ul_fn, GSM_UL_LAPDM_RR, 3u, f);
            assert(!gsm_mt_sms_adapter_service_event(&a, &bad));
            assert(memcmp(&before, &a.sms, sizeof before) == 0);
            f[0] = 0x0eu;
            bad = ul_event(seq++, a.sms_expected_ul_fn, GSM_UL_LAPDM_RR, 3u, f);
            assert(!gsm_mt_sms_adapter_service_event(&a, &bad));
            assert(memcmp(&before, &a.sms, sizeof before) == 0);
            handset_rr(f, a.sms.tx_next);
        }
        e = ul_event(seq++, a.sms_expected_ul_fn, GSM_UL_LAPDM_RR, 3u, f);
        assert(gsm_mt_sms_adapter_service_event(&a, &e));
        if (a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_I_ACK) {
            assert(a.sms_tx_pending);
            deliver_last(); (void)gsm_mt_sms_adapter_poll(&a);
        }
    }
    assert(negatives_done);
    assert(a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_CP_ACK);
    assert(!gsm_mt_sms_handset_acked(&a.sms));
    {
        uint8_t f[GSM_UA_L2_BYTES];
        /* Exact handset CP-ACK acknowledges the final network I. */
        memset(f, 0x2b, sizeof f); f[0] = 0x0d;
        f[1] = (uint8_t)(((a.sms.rx_next & 7u) << 1) |
                          ((a.sms.tx_next & 7u) << 5));
        f[2] = 9u; f[3] = (uint8_t)(((a.sms.cp_ti ^ 8u) << 4) | 0x09u);
        f[4] = 0x04u;
        assert(!memcmp(f, (const uint8_t[]){ 0x0d, 0x40, 0x09, 0x89, 0x04 }, 5u));
        queue_ok = 0;
        e = ul_event(seq++, a.sms_expected_ul_fn, GSM_UL_LAPDM_I, 3u, f);
        assert(gsm_mt_sms_adapter_service_event(&a, &e));
        assert(a.state == GSM_MT_SMS_ADAPTER_SMS_TX_READY &&
               a.sms.state == GSM_MT_SMS_SEND_RR && !a.sms_tx_pending &&
               !a.pending.pending && a.sms.rr_stage == GSM_MT_SMS_RR_STAGE_CP_ACK);
    }
    queue_ok = 1;
    (void)gsm_mt_sms_adapter_poll(&a);
    assert(a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_RR_DELIVERY);
    assert(!gsm_mt_sms_handset_acked(&a.sms));
    uint32_t first_cp_rr_fn = queued.block_fn;
    deliver_last(); (void)gsm_mt_sms_adapter_poll(&a);
    assert(a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_RP_ACK &&
           a.sms_expected_ul_fn ==
               (first_cp_rr_fn + 17u) % GSM_UA_FN_MODULUS);
    handset_segmented_result_tail(&a, &seq);
    handset_error_tail(&a, &seq);
    {
        uint8_t f[GSM_UA_L2_BYTES];
        handset_rp_ack(f, a.sms.rx_next, a.sms.tx_next,
                       (uint8_t)(a.sms.cp_ti ^ 8u), a.sms.rp_mr);
        { GsmMtSms before = a.sms; uint8_t saved = f[3];
          f[3] ^= 0x10u;
          e = ul_event(seq++, a.sms_expected_ul_fn, GSM_UL_LAPDM_I, 3u, f);
          assert(!gsm_mt_sms_adapter_service_event(&a, &e));
          assert(memcmp(&before, &a.sms, sizeof before) == 0);
          f[3] = saved;
          saved = f[7]; f[7] ^= 1u;
          e = ul_event(seq++, a.sms_expected_ul_fn, GSM_UL_LAPDM_I, 3u, f);
          assert(!gsm_mt_sms_adapter_service_event(&a, &e));
          assert(memcmp(&before, &a.sms, sizeof before) == 0);
          f[7] = saved;
          saved = f[8]; f[8] ^= 1u;
          e = ul_event(seq++, a.sms_expected_ul_fn, GSM_UL_LAPDM_I, 3u, f);
          assert(!gsm_mt_sms_adapter_service_event(&a, &e));
          assert(memcmp(&before, &a.sms, sizeof before) == 0);
          f[8] = saved; }
        e = ul_event(seq++, a.sms_expected_ul_fn, GSM_UL_LAPDM_I, 3u, f);
        assert(gsm_mt_sms_adapter_service_event(&a, &e));
    }
    assert(a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_RR_DELIVERY);
    assert(gsm_mt_sms_handset_acked(&a.sms));
    queue_ok = 0;
    deliver_last(); (void)gsm_mt_sms_adapter_poll(&a);
    assert(a.state == GSM_MT_SMS_ADAPTER_SMS_TX_READY && !a.sms_tx_pending &&
           a.sms.state == GSM_MT_SMS_SEND_CP_ACK);
    queue_ok = 1;
    (void)gsm_mt_sms_adapter_poll(&a);
    assert(a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_CP_ACK_DELIVERY);
    assert(a.sms_tx_pending);
    deliver_last(); (void)gsm_mt_sms_adapter_poll(&a);
    assert(a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_FINAL_RR);
    {
        uint8_t f[GSM_UA_L2_BYTES];
        handset_rr(f, a.sms.tx_next);
        e = ul_event(seq++, a.sms_expected_ul_fn, GSM_UL_LAPDM_RR, 3u, f);
        assert(gsm_mt_sms_adapter_service_event(&a, &e));
        { CobbaRfP1Event dup = e; dup.sequence = seq++;
          assert(!gsm_mt_sms_adapter_service_event(&a, &dup)); }
    }
    pre_release_queues = queues;
    /* CP/RP completion is not the physical transaction boundary.  The BTS
     * must release SAPI-0, receive the exact RR ACK and DISC, then deliver
     * the empty UA before deconfiguring the frozen assignment. */
    assert(!gsm_mt_sms_adapter_complete(&a) && gsm_mt_sms_done(&a.sms));
    assert(a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_RELEASE_DELIVERY &&
           a.sms_expected_ul_valid == 0u);
    release_park=a;
    assert(!memcmp(queued.l2,
                   (const uint8_t[]){ 0x03, 0x22, 0x0d, 0x06, 0x0d, 0x00 },
                   6u));

    /* An ACK before physical release delivery is not evidence. */
    memset(ua, 0x2b, sizeof ua); ua[0] = 0x03; ua[1] = 0x41; ua[2] = 0x01;
    e = ul_event(seq++, (queued.block_fn + 17u) % GSM_UA_FN_MODULUS,
                 GSM_UL_LAPDM_RR, 0u, ua);
    assert(!gsm_mt_sms_adapter_service_event(&a, &e));
    deliver_last(); (void)gsm_mt_sms_adapter_poll(&a);
    assert(a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_RELEASE_ACK &&
           a.sms_expected_ul_valid);

    /* T3109-style release-silence completion: the live 3310 consumes
     * CHANNEL RELEASE and leaves without RR-ack or DISC. Snapshot this
     * parked state; the guard fires on it at the end of the suite so the
     * DISC path's exactly-one-teardown pin above stays undisturbed. */
    relack_park = a;
    relack_parked = 1;

    /* Wrong slot, malformed payload, and wrong SAPI all fail closed. */
    e = ul_event(seq++, (a.release_ack_ul_block_fn + 1u) % GSM_UA_FN_MODULUS,
                 GSM_UL_LAPDM_RR, 0u, ua);
    assert(!gsm_mt_sms_adapter_service_event(&a, &e));
    ua[3] = 0x00;
    e = ul_event(seq++, a.release_ack_ul_block_fn, GSM_UL_LAPDM_RR, 0u, ua);
    assert(!gsm_mt_sms_adapter_service_event(&a, &e));
    ua[3] = 0x2b;
    e = ul_event(seq++, a.release_ack_ul_block_fn, GSM_UL_LAPDM_RR, 3u, ua);
    assert(!gsm_mt_sms_adapter_service_event(&a, &e));
    e = ul_event(seq++, a.release_ack_ul_block_fn, GSM_UL_LAPDM_RR, 0u, ua);
    assert(gsm_mt_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_DISC &&
           a.sms_expected_ul_valid &&
           a.sms_expected_ul_fn ==
               (a.release_ack_ul_block_fn + GSM_UA_SDCCH8_PERIOD) %
                   GSM_UA_FN_MODULUS);
    /* Replay of the RR ACK cannot advance the DISC stage. */
    e = ul_event(seq++, a.release_ack_ul_block_fn, GSM_UL_LAPDM_RR, 0u, ua);
    assert(!gsm_mt_sms_adapter_service_event(&a, &e));

    memset(sabm, 0x2b, sizeof sabm); sabm[0] = 0x01; sabm[1] = 0x53; sabm[2] = 0x01;
    e = ul_event(seq++, (a.sms_expected_ul_fn + 1u) % GSM_UA_FN_MODULUS,
                 GSM_UL_LAPDM_DISC, 0u, sabm);
    assert(!gsm_mt_sms_adapter_service_event(&a, &e));
    sabm[3] = 0x00;
    e = ul_event(seq++, a.sms_expected_ul_fn, GSM_UL_LAPDM_DISC, 0u, sabm);
    assert(!gsm_mt_sms_adapter_service_event(&a, &e));
    sabm[3] = 0x2b;
    e = ul_event(seq++, a.sms_expected_ul_fn, GSM_UL_LAPDM_DISC, 3u, sabm);
    assert(!gsm_mt_sms_adapter_service_event(&a, &e));
    queue_ok = 0;
    e = ul_event(seq++, a.sms_expected_ul_fn, GSM_UL_LAPDM_DISC, 0u, sabm);
    assert(gsm_mt_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MT_SMS_ADAPTER_SMS_DISC_UA_TX_READY &&
           queues == pre_release_queues);
    queue_ok = 1; (void)gsm_mt_sms_adapter_poll(&a);
    assert(a.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_DISC_UA_DELIVERY &&
           queued.l2[0] == 0x01u && queued.l2[1] == 0x73u &&
           queued.l2[2] == 0x01u &&
           a.disc_ul_block_fn == a.sms_anchor_fn &&
           a.disc_ua_block_fn == queued.block_fn);
    deliver_last(); (void)gsm_mt_sms_adapter_poll(&a);
    assert(gsm_mt_sms_adapter_complete(&a) && gsm_mt_sms_done(&a.sms) &&
           a.state == GSM_MT_SMS_ADAPTER_SMS_COMPLETE &&
           !a.link_established && assignment_clears == 1u);
    {
        GsmMtSmsAdapter retry;
        GsmMtSms sms_before;
        unsigned pages_before = page_queues;
        memset(&retry, 0, sizeof retry);
        retry.rf = &g_test_rf_state;
        assert(gsm_mt_sms_adapter_init(&retry, &cfg));
        assert(gsm_mt_sms_adapter_arm(&retry, "12345"));
        retry.page_retry_armed = 1u;
        retry.page_seen = 1u;
        retry.state = GSM_MT_SMS_ADAPTER_WAIT_RACH;
        retry.last_sequence = 77u;
        retry.native_last_sequence = 19u;
        sms_before = retry.sms;
        assert(gsm_mt_sms_adapter_retry_page(&retry, "12345"));
        assert(page_queues == pages_before + 2u &&
               retry.state == GSM_MT_SMS_ADAPTER_WAIT_PAGE &&
               retry.page_retry_count == 1u &&
               !retry.page_seen && retry.last_sequence == 77u &&
               retry.native_last_sequence == 19u &&
               !memcmp(&retry.sms, &sms_before, sizeof sms_before));
        assert(!gsm_mt_sms_adapter_retry_page(&retry, "12345"));
        assert(page_queues == pages_before + 2u);
        e = base(COBBA_RF_P1_PAGE, 100u);
        assert(gsm_mt_sms_adapter_service_event(&retry, &e));
        e = base(COBBA_RF_P1_RACH, 101u);
        e.decoded = 1u; e.block_fn = 200u;
        assert(gsm_mt_sms_adapter_service_event(&retry, &e));
        assert(retry.state == GSM_MT_SMS_ADAPTER_WAIT_AGCH &&
               retry.rach_seen);
        assert(!gsm_mt_sms_adapter_retry_page(&retry, "12345"));
    }
    /* Port-derived assignment and physical UA suffice without any native
     * descriptor. A stale UL generation and a wrong delivery FN do not. */
    {
        GsmMtSmsAdapter port;
        unsigned before = queues;
        port.rf = &g_test_rf_state;
        assert(gsm_mt_sms_adapter_init(&port, &cfg));
        gsm_mt_sms_adapter_set_no_cipher(&port, 0);
        assert(gsm_mt_sms_adapter_arm(&port, "12345"));
        e = base(COBBA_RF_P1_PAGE, 1u);
        assert(gsm_mt_sms_adapter_service_event(&port, &e));
        e = base(COBBA_RF_P1_RACH, 2u); e.decoded = 1u; e.block_fn = 100u;
        assert(gsm_mt_sms_adapter_service_event(&port, &e));
        e = base(COBBA_RF_P1_AGCH, 3u);
        assert(gsm_mt_sms_adapter_service_event(&port, &e));
        e = base(COBBA_RF_P1_ASSIGNMENT, 4u); tuple(&e);
        e.native_config_epoch = 0u; e.native_config_valid = 0u;
        assert(gsm_mt_sms_adapter_service_event(&port, &e));
        memset(sabm, 0x2bu, sizeof sabm);
        sabm[0] = 0x01u; sabm[1] = 0x3fu; sabm[2] = 0x41u;
        sabm[3] = 0x06u; sabm[4] = 0x27u;
        for (unsigned i = 5u; i < 19u; ++i) sabm[i] = (uint8_t)(i + 1u);
        e = ul_event(5u, 200u, GSM_UL_LAPDM_SABM, 0u, sabm);
        e.native_config_epoch = 0u; e.native_config_valid = 0u;
        e.ul.meta.cfg_epoch = 9u;
        assert(!gsm_mt_sms_adapter_service_event(&port, &e));
        e.sequence = 6u; e.ul.meta.cfg_epoch = 7u;
        assert(gsm_mt_sms_adapter_service_event(&port, &e));
        e = base(COBBA_RF_P1_UA, 7u); tuple(&e);
        e.native_config_epoch = 0u; e.native_config_valid = 0u;
        assert(gsm_ua_next_sdcch8_block(200u, &e.block_fn));
        e.delivery_fn = 206u;
        assert(!gsm_mt_sms_adapter_service_event(&port, &e));
        assert(queues == before);
        e.sequence = 8u; e.delivery_fn = 207u;
        assert(gsm_mt_sms_adapter_service_event(&port, &e));
        assert(queues == before + 1u && !port.contention_native_seen &&
               port.state == GSM_MT_SMS_ADAPTER_WAIT_CIPHER_DELIVERY);
    }
    /* Re-page-then-answer: a page delivered while the firmware sleeps in
     * DRX is re-armed every paging cycle while unanswered; the first RACH
     * stops re-arming and the exchange advances exactly once. */
    {
        GsmMtSmsAdapter rp;
        unsigned pages_before = page_queues;
        unsigned rseq = 1000u;
        rp.rf = &g_test_rf_state;
        assert(gsm_mt_sms_adapter_init(&rp, &cfg));
        assert(gsm_mt_sms_adapter_arm(&rp, "12345"));
        assert(page_queues == pages_before + 1u);
        /* First page still in flight: poll must not double-queue. */
        page_ledger.pending = 1u; page_ledger.air_pending = 0u;
        (void)gsm_mt_sms_adapter_poll(&rp);
        assert(page_queues == pages_before + 1u);
        /* First delivery (firmware asleep): WAIT_PAGE -> WAIT_RACH plus an
         * immediate re-arm for the next paging occasion. */
        page_ledger.pending = 0u;
        e = base(COBBA_RF_P1_PAGE, rseq++);
        assert(gsm_mt_sms_adapter_service_event(&rp, &e));
        assert(rp.state == GSM_MT_SMS_ADAPTER_WAIT_RACH &&
               rp.page_seen && !rp.rach_seen);
        assert(page_queues == pages_before + 2u);
        /* Re-page in flight: poll coalesces, no second air block. */
        page_ledger.pending = 1u;
        (void)gsm_mt_sms_adapter_poll(&rp);
        assert(page_queues == pages_before + 2u);
        /* Second delivery, still unanswered: re-arm again. */
        page_ledger.pending = 0u;
        e = base(COBBA_RF_P1_PAGE, rseq++);
        assert(gsm_mt_sms_adapter_service_event(&rp, &e));
        assert(rp.state == GSM_MT_SMS_ADAPTER_WAIT_RACH);
        assert(page_queues == pages_before + 3u);
        /* Firmware wakes and answers: RACH advances exactly once ... */
        e = base(COBBA_RF_P1_RACH, rseq++);
        e.decoded = 1u; e.block_fn = 200u;
        assert(gsm_mt_sms_adapter_service_event(&rp, &e));
        assert(rp.state == GSM_MT_SMS_ADAPTER_WAIT_AGCH && rp.rach_seen);
        assert(page_queues == pages_before + 3u);
        /* ... and a late air-race page after the answer is ignored, never
         * re-armed: exactly-once delivery into the exchange. */
        e = base(COBBA_RF_P1_PAGE, rseq++);
        assert(!gsm_mt_sms_adapter_service_event(&rp, &e));
        (void)gsm_mt_sms_adapter_poll(&rp);
        assert(page_queues == pages_before + 3u);
        assert(rp.state == GSM_MT_SMS_ADAPTER_WAIT_AGCH);
        page_ledger.pending = 1u;
    }
    /* Post-voice SMS with failing-run values: assignment generation 3985,
     * config epoch 1, native epoch 0/invalid, SABM fn 9758, UA 9792/9795,
     * real 5110 Paging Response L2. The exchange must reach cipher
     * delivery; the live run stalls before any downlink is queued. */
    {
        GsmMtSmsAdapter pv;
        unsigned pvq = queues;
        unsigned pseq = 5000u;
        uint8_t psabm[GSM_UA_L2_BYTES] = {
            0x01u, 0x3Fu, 0x41u, 0x06u, 0x27u, 0x00u, 0x03u, 0x23u,
            0x18u, 0x01u, 0x08u, 0x59u, 0x50u, 0x10u, 0x00u, 0x00u,
            0x00u, 0x00u, 0x10u, 0x2Bu, 0x2Bu, 0x2Bu, 0x2Bu };
        uint8_t pua[GSM_UA_L2_BYTES];
        pv.rf = &g_test_rf_state;
        assert(gsm_mt_sms_adapter_init(&pv, &cfg));
        gsm_mt_sms_adapter_set_no_cipher(&pv, 0);
        assert(gsm_mt_sms_adapter_arm(&pv, "12345"));
        e = base(COBBA_RF_P1_PAGE, pseq++);
        assert(gsm_mt_sms_adapter_service_event(&pv, &e));
        assert(pv.state == GSM_MT_SMS_ADAPTER_WAIT_RACH);
        e = base(COBBA_RF_P1_RACH, pseq++);
        e.decoded = 1u; e.block_fn = 9708u;
        assert(gsm_mt_sms_adapter_service_event(&pv, &e));
        assert(pv.state == GSM_MT_SMS_ADAPTER_WAIT_AGCH);
        e = base(COBBA_RF_P1_AGCH, pseq++);
        assert(gsm_mt_sms_adapter_service_event(&pv, &e));
        assert(pv.state == GSM_MT_SMS_ADAPTER_WAIT_ASSIGNMENT);
        e = base(COBBA_RF_P1_ASSIGNMENT, pseq++);
        e.assignment_generation = 3985u; e.config_epoch = 1u;
        e.native_config_epoch = 0u; e.assignment_valid = 1u;
        e.config_valid = 1u; e.native_config_valid = 0u;
        e.arfcn = 1u; e.bsic = 5u; e.channel_type = 8u;
        e.tn = 1u; e.subslot = 0u; e.tsc = 5u;
        e.arfcn_valid = e.bsic_valid = e.channel_type_valid = 1u;
        e.tn_valid = e.subslot_valid = e.tsc_valid = 1u;
        assert(gsm_mt_sms_adapter_service_event(&pv, &e));
        assert(pv.assigned && pv.assignment_generation == 3985u);
        assert(pv.state == GSM_MT_SMS_ADAPTER_WAIT_PAGING_RESPONSE);
        e = ul_event(pseq++, 9758u, GSM_UL_LAPDM_SABM, 0u, psabm);
        e.assignment_generation = 3985u; e.config_epoch = 1u;
        e.native_config_epoch = 0u; e.native_config_valid = 0u;
        e.ul.meta.cfg_epoch = 3985u;
        assert(gsm_mt_sms_adapter_service_event(&pv, &e));
        assert(pv.state == GSM_MT_SMS_ADAPTER_WAIT_UA);
        assert(gsm_ua_build_from_sabm(psabm, pua));
        e = base(COBBA_RF_P1_UA, pseq++);
        e.assignment_generation = 3985u; e.config_epoch = 1u;
        e.native_config_epoch = 0u; e.assignment_valid = 1u;
        e.config_valid = 1u; e.native_config_valid = 0u;
        e.arfcn = 1u; e.bsic = 5u; e.channel_type = 8u;
        e.tn = 1u; e.subslot = 0u; e.tsc = 5u;
        e.arfcn_valid = e.bsic_valid = e.channel_type_valid = 1u;
        e.tn_valid = e.subslot_valid = e.tsc_valid = 1u;
        e.block_fn = 9792u; e.delivery_fn = 9795u;
        assert(gsm_mt_sms_adapter_service_event(&pv, &e));
        assert(pv.contention_ua_delivered);
        (void)gsm_mt_sms_adapter_poll(&pv);
        assert(pv.state == GSM_MT_SMS_ADAPTER_WAIT_CIPHER_DELIVERY);
        assert(queues == pvq + 1u);
    }
    /* Default network policy proceeds from the transmitted contention UA
     * to RR and SAPI3 without demanding an optional ciphering exchange. */
    {
        GsmMtSmsAdapter nv;
        unsigned nseq = 1u, nvq = queues;
        uint8_t nsabm[GSM_UA_L2_BYTES] = {
            0x01u, 0x3Fu, 0x41u, 0x06u, 0x27u, 0x00u, 0x03u, 0x23u,
            0x18u, 0x01u, 0x08u, 0x59u, 0x50u, 0x10u, 0x00u, 0x00u,
            0x00u, 0x00u, 0x10u, 0x2Bu, 0x2Bu, 0x2Bu, 0x2Bu };
        uint8_t nua[GSM_UA_L2_BYTES];
        nv.rf = &g_test_rf_state;
        assert(gsm_mt_sms_adapter_init(&nv, &cfg));
        assert(gsm_mt_sms_adapter_arm(&nv, "12345"));
        assert(nv.no_cipher);
        e = base(COBBA_RF_P1_PAGE, nseq++);
        assert(gsm_mt_sms_adapter_service_event(&nv, &e));
        e = base(COBBA_RF_P1_RACH, nseq++);
        e.decoded = 1u; e.block_fn = 9708u;
        assert(gsm_mt_sms_adapter_service_event(&nv, &e));
        e = base(COBBA_RF_P1_AGCH, nseq++);
        assert(gsm_mt_sms_adapter_service_event(&nv, &e));
        e = base(COBBA_RF_P1_ASSIGNMENT, nseq++);
        e.assignment_generation = 3985u; e.config_epoch = 1u;
        e.native_config_epoch = 0u; e.assignment_valid = 1u;
        e.config_valid = 1u; e.native_config_valid = 0u;
        e.arfcn = 1u; e.bsic = 5u; e.channel_type = 8u;
        e.tn = 1u; e.subslot = 0u; e.tsc = 5u;
        e.arfcn_valid = e.bsic_valid = e.channel_type_valid = 1u;
        e.tn_valid = e.subslot_valid = e.tsc_valid = 1u;
        assert(gsm_mt_sms_adapter_service_event(&nv, &e));
        e = ul_event(nseq++, 9758u, GSM_UL_LAPDM_SABM, 0u, nsabm);
        e.assignment_generation = 3985u; e.config_epoch = 1u;
        e.native_config_epoch = 0u; e.native_config_valid = 0u;
        e.ul.meta.cfg_epoch = 3985u;
        assert(gsm_mt_sms_adapter_service_event(&nv, &e));
        assert(nv.state == GSM_MT_SMS_ADAPTER_WAIT_UA);
        assert(gsm_ua_build_from_sabm(nsabm, nua));
        e = base(COBBA_RF_P1_UA, nseq++);
        e.assignment_generation = 3985u; e.config_epoch = 1u;
        e.native_config_epoch = 0u; e.assignment_valid = 1u;
        e.config_valid = 1u; e.native_config_valid = 0u;
        e.arfcn = 1u; e.bsic = 5u; e.channel_type = 8u;
        e.tn = 1u; e.subslot = 0u; e.tsc = 5u;
        e.arfcn_valid = e.bsic_valid = e.channel_type_valid = 1u;
        e.tn_valid = e.subslot_valid = e.tsc_valid = 1u;
        e.block_fn = 9792u; e.delivery_fn = 9795u;
        assert(gsm_mt_sms_adapter_service_event(&nv, &e));
        assert(nv.contention_ua_delivered);
        (void)gsm_mt_sms_adapter_poll(&nv);
        /* No CIPHER CMD: straight to RR delivery. Fresh SAPI-0 link, no
         * handset I-frame received: honest N(R)=0 (0x01), not 0x21.
         * No I-frame sent yet either: our next N(S) stays 0, so the
         * eventual release carries N(S)=0, not the cipher path's 1. */
        assert(nv.sapi0_tx_ns == 0u && nv.sapi0_rx_nr == 0u);
        assert(nv.state == GSM_MT_SMS_ADAPTER_WAIT_RR_DELIVERY);
        assert(queues == nvq + 1u);
        assert(!memcmp(queued.l2,
                      (const uint8_t[]){ 0x03, 0x01, 0x01 }, 3u));
        deliver_last(); (void)gsm_mt_sms_adapter_poll(&nv);
        assert(nv.state == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_SABM_DELIVERY);
        assert(queues == nvq + 2u);
        assert(!memcmp(queued.l2,
                      (const uint8_t[]){ 0x0f, 0x3f, 0x01 }, 3u));
    }
    /* Phone-grid UL acceptance + unacked-I T200 re-air. The live 3310
     * answers a SAPI3 I-frame on its own 51-grid turnaround (DL+15, e.g.
     * UL 3228 for DL 3213) while the adapter expects DL+17 (3230); exact
     * match silently drops a valid RR and both sides park forever. */
    {
        GsmMtSmsAdapter w;
        unsigned wseq = 1u, wq = queues;
        uint8_t wrr[GSM_UA_L2_BYTES];
        uint32_t wua_fn, last_ul, expect, grid_ul;
        w.rf = &g_test_rf_state;
        assert(gsm_mt_sms_adapter_init(&w, &cfg));
        assert(gsm_mt_sms_adapter_arm(&w, "12345"));
        gsm_mt_sms_adapter_set_no_cipher(&w, 1);
        e = base(COBBA_RF_P1_PAGE, wseq++);
        assert(gsm_mt_sms_adapter_service_event(&w, &e));
        e = base(COBBA_RF_P1_RACH, wseq++);
        e.decoded = 1u; e.block_fn = 100u;
        assert(gsm_mt_sms_adapter_service_event(&w, &e));
        e = base(COBBA_RF_P1_AGCH, wseq++);
        assert(gsm_mt_sms_adapter_service_event(&w, &e));
        e = base(COBBA_RF_P1_ASSIGNMENT, wseq++); tuple(&e);
        assert(gsm_mt_sms_adapter_service_event(&w, &e));
        e = ul_event(wseq++, 200u, GSM_UL_LAPDM_SABM, 0u, sabm);
        assert(gsm_mt_sms_adapter_service_event(&w, &e));
        assert(w.state == GSM_MT_SMS_ADAPTER_WAIT_UA);
        assert(gsm_ua_next_sdcch8_block(200u, &wua_fn));
        e = base(COBBA_RF_P1_UA, wseq++); tuple(&e);
        e.block_fn = wua_fn; e.delivery_fn = (wua_fn + 3u) % GSM_UA_FN_MODULUS;
        assert(gsm_mt_sms_adapter_service_event(&w, &e));
        (void)gsm_mt_sms_adapter_poll(&w);
        assert(w.state == GSM_MT_SMS_ADAPTER_WAIT_RR_DELIVERY);
        assert(queues == wq + 1u);
        deliver_last(); (void)gsm_mt_sms_adapter_poll(&w);
        assert(w.state == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_SABM_DELIVERY);
        deliver_last(); (void)gsm_mt_sms_adapter_poll(&w);
        assert(w.state == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA);
        memset(sapi3_ua, 0x2Bu, sizeof sapi3_ua);
        sapi3_ua[0] = 0x0Fu; sapi3_ua[1] = 0x73u; sapi3_ua[2] = 0x01u;
        /* Live-phone turnaround: answers at +15, inside the ±5 window. */
        last_ul = (w.sapi3_sabm_block_fn + 15u) % GSM_UA_FN_MODULUS;
        e = ul_event(wseq++, last_ul, GSM_UL_LAPDM_UA, 3u, sapi3_ua);
        assert(gsm_mt_sms_adapter_service_event(&w, &e));
        assert(w.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_I_DELIVERY);
        deliver_last(); (void)gsm_mt_sms_adapter_poll(&w);
        assert(w.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_I_ACK);
        expect = w.sms_expected_ul_fn;
        grid_ul = (last_ul + 51u) % GSM_UA_FN_MODULUS;
        /* The grid answer provably misses the DL+17 expectation. */
        assert(grid_ul != expect);
        /* Valid RR on the phone's own grid (last UL + 51) links even
         * though it misses the DL+17 expectation. */
        handset_rr(wrr, w.sms.tx_next);
        e = ul_event(wseq++, grid_ul, GSM_UL_LAPDM_RR, 3u, wrr);
        assert(gsm_mt_sms_adapter_service_event(&w, &e));
        assert(w.state != GSM_MT_SMS_ADAPTER_SMS_WAIT_I_ACK &&
               w.state != GSM_MT_SMS_ADAPTER_FAILED);
        /* T200 polls the handset with the original payload and sequence.
         * Exercise both the BTS timer and the host-stepped harness. */
        {
            GsmMtSmsAdapter y = { .rf = &g_test_rf_state };
            unsigned yq;
            uint32_t gen_y;
            assert(gsm_mt_sms_adapter_init(&y, &cfg));
            assert(gsm_mt_sms_adapter_arm(&y, "12345"));
            gsm_mt_sms_adapter_set_no_cipher(&y, 1);
            e = base(COBBA_RF_P1_PAGE, 1u);
            assert(gsm_mt_sms_adapter_service_event(&y, &e));
            e = base(COBBA_RF_P1_RACH, 2u);
            e.decoded = 1u; e.block_fn = 100u;
            assert(gsm_mt_sms_adapter_service_event(&y, &e));
            e = base(COBBA_RF_P1_AGCH, 3u);
            assert(gsm_mt_sms_adapter_service_event(&y, &e));
            e = base(COBBA_RF_P1_ASSIGNMENT, 4u); tuple(&e);
            assert(gsm_mt_sms_adapter_service_event(&y, &e));
            e = ul_event(5u, 200u, GSM_UL_LAPDM_SABM, 0u, sabm);
            assert(gsm_mt_sms_adapter_service_event(&y, &e));
            assert(gsm_ua_next_sdcch8_block(200u, &wua_fn));
            e = base(COBBA_RF_P1_UA, 6u); tuple(&e);
            e.block_fn = wua_fn;
            e.delivery_fn = (wua_fn + 3u) % GSM_UA_FN_MODULUS;
            assert(gsm_mt_sms_adapter_service_event(&y, &e));
            (void)gsm_mt_sms_adapter_poll(&y);
            assert(y.state == GSM_MT_SMS_ADAPTER_WAIT_RR_DELIVERY);
            yq = queues;
            deliver_last(); (void)gsm_mt_sms_adapter_poll(&y);
            deliver_last(); (void)gsm_mt_sms_adapter_poll(&y);
            assert(y.state == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA);
            e = ul_event(7u, (y.sapi3_sabm_block_fn + 15u) %
                         GSM_UA_FN_MODULUS, GSM_UL_LAPDM_UA, 3u, sapi3_ua);
            assert(gsm_mt_sms_adapter_service_event(&y, &e));
            deliver_last(); (void)gsm_mt_sms_adapter_poll(&y);
            assert(y.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_I_ACK);
            last_ul = (y.sapi3_sabm_block_fn + 15u) % GSM_UA_FN_MODULUS;
            gen_y = y.sms.generation;
            assert(y.sms_i_retry_qs == g_test_rf_state.bts.clock.qs +
                   200u * GSM_QS_PER_FRAME);
            g_test_rf_state.bts.clock.qs = y.sms_i_retry_qs - 1u;
            assert(!gsm_mt_sms_adapter_poll(&y));
            assert(y.sms_i_retries == 0u && queues == yq + 2u);
            ++g_test_rf_state.bts.clock.qs;
            assert(gsm_mt_sms_adapter_poll(&y));
            assert(y.sms_i_retries == 1u && queues == yq + 3u);
            assert(queued.l2[0] == y.sms_tx.frame[0]);
            assert(queued.l2[1] == (y.sms_tx.frame[1] | 0x10u));
            assert(!memcmp(queued.l2 + 2u, y.sms_tx.frame + 2u,
                           GSM_UA_L2_BYTES - 2u));
            assert(y.sms.generation == gen_y);
            deliver_last(); (void)gsm_mt_sms_adapter_poll(&y);
            assert(y.state == GSM_MT_SMS_ADAPTER_SMS_WAIT_I_ACK);
            assert(y.sms.generation == gen_y);
            /* Retries cap at 5; the re-air then links on a grid RR. */
            assert(!gsm_mt_sms_adapter_retry_sms_i(&y, 5000000ull));
            for (unsigned i = 1u; i < 5u; ++i) {
                assert(gsm_mt_sms_adapter_retry_sms_i(
                    &y, 5000000ull + 4000000ull * i));
                deliver_last(); (void)gsm_mt_sms_adapter_poll(&y);
            }
            assert(y.sms_i_retries == 5u);
            assert(!gsm_mt_sms_adapter_retry_sms_i(&y, 5000000ull + 24000000ull));
            assert(y.sms_i_retries == 5u);
            handset_rr(wrr, y.sms.tx_next);
            wrr[1] |= 0x10u;
            e = ul_event(8u, (last_ul + 51u) % GSM_UA_FN_MODULUS,
                         GSM_UL_LAPDM_RR, 3u, wrr);
            assert(gsm_mt_sms_adapter_service_event(&y, &e));
            assert(y.state != GSM_MT_SMS_ADAPTER_SMS_WAIT_I_ACK &&
                   y.state != GSM_MT_SMS_ADAPTER_FAILED);
        }
    }
    /* The normal poll drives release from BTS time even without another
     * handset event. It neither expires early nor clears a newer owner. */
    assert(relack_parked);
    {
        unsigned clears_before = assignment_clears;
        GsmMtSmsAdapter newer = relack_park;
        assert(relack_park.release_deadline_cycle == 65000000ull);
        g_test_rf_state.bts.assignment_generation = relack_park.assignment_generation;
        g_test_rf_state.bts.epoch = relack_park.config_epoch;
        g_test_rf_state.bts.clock.cycle = relack_park.release_deadline_cycle - 1u;
        assert(!gsm_mt_sms_adapter_poll(&relack_park));
        assert(relack_park.state ==
               GSM_MT_SMS_ADAPTER_SMS_WAIT_RELEASE_ACK);
        g_test_rf_state.bts.clock.cycle++;
        assert(gsm_mt_sms_adapter_poll(&relack_park));
        assert(relack_park.state == GSM_MT_SMS_ADAPTER_SMS_COMPLETE &&
               relack_park.transaction_complete && !relack_park.link_established);
        assert(assignment_clears == clears_before + 1u);
        assert(!gsm_mt_sms_adapter_poll(&relack_park));
        g_test_rf_state.bts.assignment_generation++;
        assert(gsm_mt_sms_adapter_poll(&newer));
        assert(newer.transaction_complete && assignment_clears == clears_before + 1u);
    }
    /* NOTE: T200/N200 SAPI3 SABM retry coverage removed. The
     * retry was reverted during bisection and never re-shipped (source has
     * no retry path; chain leg-3 passes without it). Re-queued as future
     * work; this test matches shipped behavior. */
    test_mt_sms_expiry();
    test_mt_sms_cancel();
    test_mt_sms_clear_deadline();
    test_mt_sms_yield_access();
    test_mt_sms_completed_protocol_expiry(&release_park);
    puts("gsm mt sms adapter: ok");
    return 0;
}
