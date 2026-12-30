#include "gsm/l3/gsm_mt_sms.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void handset_ua(uint8_t f[23])
{
    memset(f, 0x2b, 23); f[0] = 0x0f; f[1] = 0x73; f[2] = 1;
}

static void handset_rr(uint8_t f[23], uint8_t nr)
{
    memset(f, 0x2b, 23); f[0] = 0x0f; f[1] = (uint8_t)(1u | ((nr & 7u) << 5)); f[2] = 1;
}

static void handset_rp_ack(uint8_t f[23], uint8_t ns, uint8_t nr,
                           uint8_t ti, uint8_t mr)
{
    uint8_t rp[2], cp[8]; size_t n, cn;
    GsmSmsRpAck a = { .mti = 0x02u, .mr = mr };
    assert(gsm_sms_rp_ack_encode(&a, rp, sizeof rp, &n) == GSM_SMS_OK);
    assert(gsm_sms_cp_data_encode(ti, rp, n, cp, sizeof cp, &cn) == GSM_SMS_OK);
    memset(f, 0x2b, 23); f[0] = 0x0d;
    f[1] = (uint8_t)(((ns & 7u) << 1) | ((nr & 7u) << 5));
    f[2] = (uint8_t)(cn << 2 | 1u); memcpy(f + 3, cp, cn);
}

static void handset_rp_error(uint8_t f[23],uint8_t ns,uint8_t nr,
                              uint8_t ti,uint8_t mr,uint8_t cause)
{
    GsmSmsRpError error = { .mti = 0x04u, .mr = mr, .cause = cause };
    uint8_t rp[4], cp[10];
    size_t n, cn;
    assert(gsm_sms_rp_error_encode(&error,rp,sizeof rp,&n)==GSM_SMS_OK);
    assert(gsm_sms_cp_data_encode(ti,rp,n,cp,sizeof cp,&cn)==GSM_SMS_OK);
    memset(f,0x2b,23u); f[0]=0x0du;
    f[1]=(uint8_t)(((ns & 7u)<<1)|((nr & 7u)<<5));
    f[2]=(uint8_t)((cn<<2)|1u); memcpy(f+3u,cp,cn);
}

static void handset_cp_ack(uint8_t f[23], uint8_t ns, uint8_t nr, uint8_t ti)
{
    memset(f, 0x2b, 23); f[0] = 0x0d;
    f[1] = (uint8_t)(((ns & 7u) << 1) | ((nr & 7u) << 5)); f[2] = 9u;
    f[3] = (uint8_t)(((ti ^ 8u) << 4) | 0x09u); f[4] = 0x04u;
}

static void assert_fill(const uint8_t f[23], unsigned from)
{
    for (unsigned i = from; i < 23u; ++i)
        assert(f[i] == 0x2bu);
}

static void drive_tpdu_result(const GsmMtSmsConfig *cfg,
                        const uint8_t *tpdu, size_t tpdu_len, int cause, int early)
{
    GsmMtSms s, before; GsmMtSmsTx tx; GsmMtSmsRx rx; uint8_t f[23];
    unsigned segments = 0; int saw_wrap = 0;
    uint8_t ti, rpdu[GSM_SMS_MAX_RPDU_BYTES]; size_t rpdu_len;
    GsmSmsRpData rp; GsmSmsDeliver del;
    assert((tpdu ? gsm_mt_sms_init_tpdu(&s, cfg, tpdu, tpdu_len) :
                   gsm_mt_sms_init(&s, cfg)) == GSM_SMS_OK);
    assert(s.cp[0] == (uint8_t)((cfg->cp_ti << 4) | 0x09u) && s.cp[1] == 0x01u);
    assert(gsm_sms_cp_data_decode(s.cp, s.cp_len, &ti, rpdu, sizeof rpdu,
                                  &rpdu_len) == GSM_SMS_OK);
    assert(ti == cfg->cp_ti && gsm_sms_rp_data_decode(rpdu, rpdu_len, &rp) == GSM_SMS_OK);
    assert(rp.mti == 1 && rp.mr == cfg->rp_mr &&
           gsm_sms_mt_tpdu_validate(rp.ud, rp.ud_len) == GSM_SMS_OK);
    if (tpdu)
        assert(rp.ud_len == tpdu_len && !memcmp(rp.ud, tpdu, tpdu_len));
    else {
        assert(gsm_sms_deliver_decode(rp.ud,rp.ud_len,&del)==GSM_SMS_OK);
        assert(del.first_octet == 0x04u && del.ud_len == cfg->septet_count &&
               memcmp(del.scts, cfg->scts, 7) == 0);
    }
    assert(!gsm_mt_sms_handset_acked(&s));
    assert(gsm_mt_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(tx.kind == GSM_MT_SMS_FRAME_SABM && tx.frame[0] == 0x0f &&
           tx.frame[1] == 0x3f && tx.frame[2] == 1);
    assert_fill(tx.frame, 3u);
    {
        GsmMtSmsTx corrupt = tx;

        corrupt.frame[22] = 0u;
        before = s;
        assert(gsm_mt_sms_commit_tx(&s, &corrupt) == GSM_SMS_INVALID);
        assert(memcmp(&s, &before, sizeof s) == 0);
    }
    before = s; assert(gsm_mt_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mt_sms_commit_tx(&s, &tx) == GSM_SMS_INVALID);
    assert(s.state == GSM_MT_SMS_WAIT_UA);
    handset_ua(f); f[22] = 0;
    before = s; assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_INVALID);
    assert(memcmp(&s, &before, sizeof s) == 0);
    handset_ua(f); assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_OK);

    while (s.state == GSM_MT_SMS_SEND_I) {
        uint8_t ns;
        assert(gsm_mt_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
        assert(tx.frame[0] == 0x0f && !(tx.frame[1] & 1u));
        ns = (uint8_t)((tx.frame[1] >> 1) & 7u);
        if (segments && ns == 0u) saw_wrap = 1;
        ++segments;
        assert(gsm_mt_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
        if (early && s.tx_offset==s.cp_len) break;
        handset_rr(f, s.tx_next);
        assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_OK);
        assert(rx.nr == s.tx_next && ns <= 7u);
        assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_OK);
    }
    if (!early) {
    assert(s.state == GSM_MT_SMS_WAIT_CP_ACK);
    assert(!gsm_mt_sms_handset_acked(&s));
    handset_cp_ack(f, s.rx_next, s.tx_next, cfg->cp_ti);
    assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_OK);
    assert(s.state == GSM_MT_SMS_SEND_RR);
    assert(gsm_mt_sms_prepare_tx(&s, &tx) == GSM_SMS_OK &&
           tx.kind == GSM_MT_SMS_FRAME_RR);
    assert(gsm_mt_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    assert(s.state == GSM_MT_SMS_WAIT_RP_ACK);
    } else {
        assert(!cfg->cp_data_normative_iei && s.state==GSM_MT_SMS_WAIT_I_ACK);
    }
    assert(segments >= 1u && ((segments > 8u) == saw_wrap));
    assert(!gsm_mt_sms_handset_acked(&s));
    if (cause>=0) handset_rp_error(f,s.rx_next,s.tx_next,(uint8_t)(cfg->cp_ti ^ 8u),cfg->rp_mr,cause);
    else handset_rp_ack(f,s.rx_next,s.tx_next,(uint8_t)(cfg->cp_ti ^ 8u),cfg->rp_mr);
    assert(f[0] == 0x0du && f[3] == (uint8_t)(((cfg->cp_ti ^ 8u) << 4) | 0x09u) &&
           f[4] == 0x01u && f[5] == (cause>=0 ? 4u : 2u) &&
           f[6] == (cause>=0 ? 4u : 2u) && f[7] == cfg->rp_mr);
    before = s; f[0] = 0x0f; assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_INVALID);
    assert(memcmp(&s, &before, sizeof s) == 0);
    if (cause>=0) handset_rp_error(f,s.rx_next,s.tx_next,(uint8_t)(cfg->cp_ti ^ 8u),cfg->rp_mr,cause);
    else handset_rp_ack(f,s.rx_next,s.tx_next,(uint8_t)(cfg->cp_ti ^ 8u),cfg->rp_mr);
    before = s; f[3] ^= 0x10u; assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_INVALID);
    assert(memcmp(&s, &before, sizeof s) == 0); f[3] ^= 0x10u;
    before = s; f[7] ^= 1u; assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_INVALID);
    assert(memcmp(&s, &before, sizeof s) == 0); f[7] ^= 1u;
    before = s; f[1] ^= 2u; assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_INVALID);
    assert(memcmp(&s, &before, sizeof s) == 0); f[1] ^= 2u;
    before = s; f[1] ^= 0x20u; assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_INVALID);
    assert(memcmp(&s, &before, sizeof s) == 0); f[1] ^= 0x20u;
    assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_OK);
    before = s; rx.info[3] ^= 1u;
    assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_INVALID);
    assert(memcmp(&s, &before, sizeof s) == 0); rx.info[3] ^= 1u;
    assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_handset_acked(&s)==(cause<0));
    {
        uint8_t observed=0xffu;
        assert(gsm_mt_sms_handset_error(&s,&observed)==(cause>=0));
        assert(observed==(cause>=0 ? (uint8_t)cause : 0xffu));
    }
    before = s;
    assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_INVALID);
    assert(memcmp(&s, &before, sizeof s) == 0);
    assert(s.state == GSM_MT_SMS_SEND_RR);
    assert(gsm_mt_sms_prepare_tx(&s, &tx) == GSM_SMS_OK && tx.frame[0] == 0x0d);
    assert(gsm_mt_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mt_sms_prepare_tx(&s, &tx) == GSM_SMS_OK &&
           tx.kind == GSM_MT_SMS_FRAME_I && tx.frame[0] == 0x0f && tx.frame[2] == 9);
    assert(tx.frame[3] == ((cfg->cp_ti << 4) | 9));
    assert(tx.frame[4] == 4);
    assert(gsm_mt_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    handset_rr(f, s.tx_next);
    assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_done(&s));
    assert(gsm_mt_sms_handset_acked(&s)==(cause<0));
    {
        uint8_t observed=0xffu;
        assert(gsm_mt_sms_handset_error(&s,&observed)==(cause>=0));
        assert(observed==(cause>=0 ? (uint8_t)cause : 0xffu));
    }

    /* A prepared block is a token: stale commit and malformed input mutate nothing. */
    (void)before;
}

static void drive_tpdu(const GsmMtSmsConfig *cfg,const uint8_t *tpdu,size_t tpdu_len)
{
    drive_tpdu_result(cfg,tpdu,tpdu_len,-1,0);
}

static void test_negative_results(void)
{
    GsmMtSmsConfig cfg={0}; const uint8_t text[]={0x41u};
    const uint8_t causes[]={22u,0u,81u,95u,96u,97u,98u,99u,111u,127u};
    cfg.originator.digits="700001"; cfg.smsc.digits="12345";
    cfg.septets=text; cfg.septet_count=sizeof text; cfg.rp_mr=7u;
    for (unsigned style=0;style<2u;++style) {
        cfg.cp_data_normative_iei=(uint8_t)style;
        for (unsigned i=0;i<sizeof causes;++i) {
            drive_tpdu_result(&cfg,NULL,0u,causes[i],0);
            if (!style) drive_tpdu_result(&cfg,NULL,0u,causes[i],1);
        }
    }
    puts("MT SMS: genuine RP-ERROR cause retained, CP acknowledgement tail completes, never positive delivery");
}

static void drive(const GsmMtSmsConfig *cfg)
{
    drive_tpdu(cfg, NULL, 0u);
}

static void test_status_report_delivery(void)
{
    const uint8_t report[]={6,0x5a,5,0x81,0x21,0x43,0xf5,
        0x62,0x11,0x52,0x32,0x95,0x10,0,0x62,0x11,0x62,0,0,0,0,0};
    for (unsigned normative=0u;normative<2u;++normative) {
        GsmMtSmsConfig cfg={0}; cfg.smsc.digits="12345"; cfg.rp_mr=0x7au; cfg.cp_ti=6u;
        cfg.cp_data_normative_iei=(uint8_t)normative;
        drive_tpdu_result(&cfg,report,sizeof report,-1,0);
        drive_tpdu_result(&cfg,report,sizeof report,22,0);
        if (!normative) drive_tpdu_result(&cfg,report,sizeof report,-1,1);
    }
    puts("MT status report: original TPDU, normal CP/LAPDm exchange, RP-ACK/error correlation and complete tails");
}

static void test_raw_tpdu_delivery(void)
{
    GsmMtSmsConfig cfg;
    GsmSmsDeliver del;
    uint8_t tpdu[GSM_SMS_MAX_TPDU_BYTES];
    size_t n;
    memset(&cfg, 0, sizeof cfg);
    cfg.smsc.digits = "12345";
    cfg.cp_ti = 3u; cfg.rp_mr = 0x42u;
    memset(&del, 0, sizeof del);
    del.first_octet = 0x44u; /* UDHI + final message */
    del.oa_digits = 6u; del.oa_toa = 0x81u; del.oa_len = 3u;
    memcpy(del.oa, (const uint8_t[]){0x07,0x00,0x10}, 3u);
    del.pid = 0x00u;
    memcpy(del.scts, (const uint8_t[]){0x62,0x11,0x42,0x31,0x45,0x00,0x00}, 7u);
    del.udh_len = 6u;
    memcpy(del.udh, (const uint8_t[]){5,0,3,0x7a,2,1}, 6u);
    for (unsigned mode = 0; mode < 3u; ++mode) {
        del.dcs = (uint8_t)(mode * 4u);
        del.ud_len = 128u;
        memset(del.ud, mode ? 0x4fu : 'A', del.ud_len);
        if (!mode)
            memcpy(del.ud, (const uint8_t[]){0x1b,0x65,0x1b,0x14,0x1b,0x28}, 6u);
        assert(gsm_sms_deliver_encode(&del, tpdu, sizeof tpdu, &n) == GSM_SMS_OK);
        drive_tpdu(&cfg, tpdu, n);
    }
    {
        GsmMtSms s, before;
        memset(&s, 0xa5, sizeof s); before = s;
        assert(gsm_mt_sms_init_tpdu(&s, &cfg, tpdu, n - 1u) != GSM_SMS_OK);
        assert(!memcmp(&s, &before, sizeof s));
        tpdu[0] = 0x01u; /* SUBMIT is not an incoming DELIVER. */
        assert(gsm_mt_sms_init_tpdu(&s, &cfg, tpdu, n) != GSM_SMS_OK);
        assert(!memcmp(&s, &before, sizeof s));
    }
}

static void test_exact_piggyback_fixture(void)
{
    static const uint8_t text[] = { 'H', 'E', 'L', 'L', 'O' };
    static const uint8_t smsc[] = { 0x91, 0x21, 0x43, 0x65, 0x87, 0x09 };
    static const uint8_t cp[] = {
        0x09, 0x01, 0x20,
        0x01, 0x5a, 0x06, 0x91, 0x21, 0x43, 0x65, 0x87, 0x09,
        0x00, 0x15,
        0x04, 0x05, 0x81, 0x21, 0x43, 0xf5, 0x00, 0x00,
        0x62, 0x80, 0x92, 0x41, 0x21, 0x00, 0x00,
        0x05, 0xc8, 0x22, 0x93, 0xf9, 0x04,
    };
    GsmMtSmsConfig c;
    GsmMtSms s;
    GsmMtSmsTx tx;
    GsmMtSmsRx rx;
    uint8_t f[23];

    memset(&c, 0, sizeof c);
    c.originator.digits = "12345";
    c.smsc.raw = smsc;
    c.smsc.raw_len = sizeof smsc;
    c.rp_mr = 0x5au;
    memcpy(c.scts, (const uint8_t[]){ 0x62, 0x80, 0x92, 0x41,
                                      0x21, 0x00, 0x00 }, 7u);
    c.septets = text;
    c.septet_count = sizeof text;
    assert(gsm_mt_sms_init(&s, &c) == GSM_SMS_OK);
    assert(s.cp_len == sizeof cp && !memcmp(s.cp, cp, sizeof cp));

    assert(gsm_mt_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(tx.frame[0] == 0x0fu && tx.frame[1] == 0x3fu &&
           tx.frame[2] == 0x01u);
    assert_fill(tx.frame, 3u);
    assert(gsm_mt_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    handset_ua(f);
    assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_OK);

    assert(gsm_mt_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(tx.frame[0] == 0x0fu && tx.frame[1] == 0x00u &&
           tx.frame[2] == 0x53u && !memcmp(tx.frame + 3u, cp, 20u));
    assert(gsm_mt_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    handset_rr(f, 1u);
    assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_OK);

    assert(gsm_mt_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(tx.frame[0] == 0x0fu && tx.frame[1] == 0x02u &&
           tx.frame[2] == 0x3du && !memcmp(tx.frame + 3u, cp + 20u, 15u));
    assert_fill(tx.frame, 18u);
    assert(gsm_mt_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    handset_rr(f, s.tx_next);
    assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_OK);

    /* Strict H217: acknowledge the final network I with CP-ACK first. */
    handset_cp_ack(f, 0u, 2u, 0u);
    assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_OK);

    assert(gsm_mt_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(!memcmp(tx.frame, (const uint8_t[]){ 0x0d, 0x21, 0x01 }, 3u));
    assert_fill(tx.frame, 3u);
    assert(gsm_mt_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    assert(s.state == GSM_MT_SMS_WAIT_RP_ACK);
    handset_rp_ack(f, 1u, 2u, 8u, 0x5au);
    assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(tx.kind == GSM_MT_SMS_FRAME_RR);
    assert(gsm_mt_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    assert(s.state == GSM_MT_SMS_SEND_CP_ACK);
    assert(gsm_mt_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(!memcmp(tx.frame, (const uint8_t[]){
               0x0f, 0x44, 0x09, 0x09, 0x04,
           }, 5u));
    assert_fill(tx.frame, 5u);
    assert(gsm_mt_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    handset_rr(f, 3u);
    assert(!memcmp(f, (const uint8_t[]){ 0x0f, 0x61, 0x01 }, 3u));
    assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_done(&s));
}

static void test_normative_cp_iei_fixture(void)
{
    static const uint8_t text[] = { 'H', 'E', 'L', 'L', 'O' };
    static const uint8_t smsc[] = { 0x91, 0x21, 0x43, 0x65, 0x87, 0x09 };
    static const uint8_t cp_normative[] = {
        0x09, 0x01, 0x01, 0x20,
        0x01, 0x5a, 0x06, 0x91, 0x21, 0x43, 0x65, 0x87, 0x09,
        0x00, 0x15,
        0x04, 0x05, 0x81, 0x21, 0x43, 0xf5, 0x00, 0x00,
        0x62, 0x80, 0x92, 0x41, 0x21, 0x00, 0x00,
        0x05, 0xc8, 0x22, 0x93, 0xf9, 0x04,
    };
    GsmMtSmsConfig c;
    GsmMtSms s;
    GsmMtSmsTx tx;
    GsmMtSmsRx rx;
    uint8_t f[23];

    memset(&c, 0, sizeof c);
    c.originator.digits = "12345";
    c.smsc.raw = smsc;
    c.smsc.raw_len = sizeof smsc;
    c.rp_mr = 0x5au;
    memcpy(c.scts, (const uint8_t[]){ 0x62, 0x80, 0x92, 0x41,
                                      0x21, 0x00, 0x00 }, 7u);
    c.septets = text;
    c.septet_count = sizeof text;
    c.cp_data_normative_iei = 1u;
    assert(gsm_mt_sms_init(&s, &c) == GSM_SMS_OK);
    assert(s.cp_len == sizeof cp_normative &&
           !memcmp(s.cp, cp_normative, sizeof cp_normative));

    assert(gsm_mt_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(gsm_mt_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    handset_ua(f);
    assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(tx.frame[2] == 0x53u && !memcmp(tx.frame + 3u, cp_normative, 20u));
    assert(gsm_mt_sms_commit_tx(&s, &tx) == GSM_SMS_OK);
    handset_rr(f, 1u);
    assert(gsm_mt_sms_prepare_rx(&s, f, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_commit_rx(&s, &rx) == GSM_SMS_OK);
    assert(gsm_mt_sms_prepare_tx(&s, &tx) == GSM_SMS_OK);
    assert(tx.frame[2] == 0x41u && !memcmp(tx.frame + 3u,
                                            cp_normative + 20u, 16u));
}

static void test_empty_and_address_validation(void)
{
    static const uint8_t smsc[] = { 0x91, 0x21 };
    GsmMtSmsConfig c;
    GsmMtSms s, corrupt;
    GsmMtSmsTx tx;

    memset(&c, 0, sizeof c);
    c.originator.digits = "1";
    c.smsc.raw = smsc;
    c.smsc.raw_len = sizeof smsc;
    assert(gsm_mt_sms_init(&s, &c) == GSM_SMS_OK);
    corrupt = s;
    corrupt.tx_offset = corrupt.cp_len + 1u;
    assert(gsm_mt_sms_prepare_tx(&corrupt, &tx) == GSM_SMS_INVALID);
    corrupt = s;
    corrupt.cp_len = sizeof corrupt.cp + 1u;
    assert(gsm_mt_sms_prepare_tx(&corrupt, &tx) == GSM_SMS_INVALID);
    c.cp_ti = 8u;
    assert(gsm_mt_sms_init(&s, &c) == GSM_SMS_BAD_ARGUMENT);
    c.cp_ti = 0u;
    c.originator.digits = "++1";
    assert(gsm_mt_sms_init(&s, &c) == GSM_SMS_INVALID);
    c.originator.digits = "1";
    c.smsc.raw = (const uint8_t[]){ 0x11, 0x21 };
    assert(gsm_mt_sms_init(&s, &c) == GSM_SMS_INVALID);
    c.smsc.raw = (const uint8_t[]){ 0x91, 0xa1 };
    assert(gsm_mt_sms_init(&s, &c) == GSM_SMS_INVALID);
}

static void test_segmented_rp_results(void)
{
    for (unsigned normative=0;normative<2u;++normative)
    for (unsigned error=0;error<2u;++error) {
        GsmMtSmsConfig cfg={0}; GsmMtSms s, before;
        GsmMtSmsTx tx; GsmMtSmsRx rx; uint8_t f[23], rp[248], cp[252];
        size_t n, cn;
        GsmSmsRpAck ack={0}; GsmSmsRpError failure={0};
        cfg.originator.digits="700001"; cfg.smsc.digits="1";
        cfg.cp_ti=6u; cfg.rp_mr=0xA5u; cfg.cp_data_normative_iei=(uint8_t)normative;
        assert(gsm_mt_sms_init(&s,&cfg)==GSM_SMS_OK);
        assert(gsm_mt_sms_prepare_tx(&s,&tx)==GSM_SMS_OK && gsm_mt_sms_commit_tx(&s,&tx)==GSM_SMS_OK);
        handset_ua(f); assert(gsm_mt_sms_prepare_rx(&s,f,&rx)==GSM_SMS_OK && gsm_mt_sms_commit_rx(&s,&rx)==GSM_SMS_OK);
        while (s.state==GSM_MT_SMS_SEND_I) {
            assert(gsm_mt_sms_prepare_tx(&s,&tx)==GSM_SMS_OK && gsm_mt_sms_commit_tx(&s,&tx)==GSM_SMS_OK);
            handset_rr(f,s.tx_next);
            assert(gsm_mt_sms_prepare_rx(&s,f,&rx)==GSM_SMS_OK && gsm_mt_sms_commit_rx(&s,&rx)==GSM_SMS_OK);
        }
        handset_cp_ack(f,s.rx_next,s.tx_next,cfg.cp_ti);
        assert(gsm_mt_sms_prepare_rx(&s,f,&rx)==GSM_SMS_OK && gsm_mt_sms_commit_rx(&s,&rx)==GSM_SMS_OK);
        assert(gsm_mt_sms_prepare_tx(&s,&tx)==GSM_SMS_OK && gsm_mt_sms_commit_tx(&s,&tx)==GSM_SMS_OK);
        assert(s.state==GSM_MT_SMS_WAIT_RP_ACK);
        ack.mti=2u; ack.mr=cfg.rp_mr; ack.user_data.present=1u;
        ack.user_data.len=GSM_SMS_RP_RESULT_UD_MAX;
        for (unsigned i=0;i<ack.user_data.len;++i) ack.user_data.data[i]=(uint8_t)(i*37u);
        failure.mti=4u; failure.mr=cfg.rp_mr; failure.cause=22u;
        failure.diagnostic_present=1u; failure.diagnostic=0xA5u; failure.user_data=ack.user_data;
        assert((error ? gsm_sms_rp_error_encode(&failure,rp,sizeof rp,&n) :
            gsm_sms_rp_ack_encode(&ack,rp,sizeof rp,&n))==GSM_SMS_OK);
        assert(gsm_sms_cp_data_encode_ex((uint8_t)(cfg.cp_ti^8u),rp,n,(uint8_t)normative,cp,sizeof cp,&cn)==GSM_SMS_OK);
        unsigned segments=0u;
        for (size_t at=0u;at<cn;) {
            size_t take=cn-at; if (take>20u) take=20u;
            int more=at+take<cn;
            memset(f,0x2b,sizeof f); f[0]=0x0Du;
            f[1]=(uint8_t)((s.rx_next<<1)|(s.tx_next<<5));
            f[2]=(uint8_t)((take<<2)|(more ? 2u : 0u)|1u); memcpy(f+3u,cp+at,take);
            before=s;
            assert(gsm_mt_sms_prepare_rx(&s,f,&rx)==GSM_SMS_OK && !memcmp(&s,&before,sizeof s));
            GsmMtSmsRx corrupt=rx; corrupt.info[0]^=1u;
            assert(gsm_mt_sms_commit_rx(&s,&corrupt)==GSM_SMS_INVALID && !memcmp(&s,&before,sizeof s));
            if (!more) {
                /* A wrong final RP payload cannot discard the valid prefix. */
                uint8_t saved=f[2]; f[2]=(uint8_t)(saved-4u);
                f[2u+take]=0x2Bu;
                assert(gsm_mt_sms_prepare_rx(&s,f,&corrupt)!=GSM_SMS_OK && !memcmp(&s,&before,sizeof s));
                f[2]=saved; memcpy(f+3u,cp+at,take);
            }
            assert(gsm_mt_sms_commit_rx(&s,&rx)==GSM_SMS_OK);
            assert(!gsm_mt_sms_done(&s));
            assert(gsm_mt_sms_handset_acked(&s)==(!more && !error));
            assert(gsm_mt_sms_handset_error(&s,NULL)==(!more && error));
            assert(s.rp_rx_len==(more ? at+take : 0u));
            assert(gsm_mt_sms_prepare_tx(&s,&tx)==GSM_SMS_OK && tx.kind==GSM_MT_SMS_FRAME_RR);
            assert(gsm_mt_sms_commit_tx(&s,&tx)==GSM_SMS_OK);
            if (more) {
                assert(s.state==GSM_MT_SMS_WAIT_RP_ACK);
                before=s;
                assert(gsm_mt_sms_prepare_rx(&s,f,&rx)==GSM_SMS_INVALID && !memcmp(&s,&before,sizeof s));
            }
            at+=take; ++segments;
        }
        assert(segments>8u && !s.rp_rx_len && s.rp_user_data.present &&
            s.rp_user_data.len==ack.user_data.len && !memcmp(s.rp_user_data.data,ack.user_data.data,ack.user_data.len));
        assert(s.rp_diagnostic_present==error && s.rp_diagnostic==(error ? 0xA5u : 0u));
        assert(s.state==GSM_MT_SMS_SEND_CP_ACK);
        assert(gsm_mt_sms_prepare_tx(&s,&tx)==GSM_SMS_OK && gsm_mt_sms_commit_tx(&s,&tx)==GSM_SMS_OK);
        handset_rr(f,s.tx_next);
        assert(gsm_mt_sms_prepare_rx(&s,f,&rx)==GSM_SMS_OK && gsm_mt_sms_commit_rx(&s,&rx)==GSM_SMS_OK && gsm_mt_sms_done(&s));
    }
    puts("MT segmented RP results: compact/normative CP, positive/error, N(S) wrap, retained prefix, no partial verdict");
}

int main(void)
{
    test_negative_results();
    test_segmented_rp_results();
    static const uint8_t text[] = { 'H','E','L','L','O' };
    static uint8_t long_text[160];
    static const uint8_t smsc_raw[] = { 0x91, 0x10, 0x32, 0x54, 0x76, 0xf8 };
    GsmMtSmsConfig c;
    test_exact_piggyback_fixture();
    test_normative_cp_iei_fixture();
    test_empty_and_address_validation();
    test_raw_tpdu_delivery();
    test_status_report_delivery();
    memset(long_text, 'A', sizeof long_text);
    memset(&c, 0, sizeof c);
    c.originator.digits = "+447700900123";
    c.smsc.raw = smsc_raw; c.smsc.raw_len = sizeof smsc_raw;
    c.cp_ti = 0; c.rp_mr = 0x5a; c.scts[0] = 0x52; c.scts[1] = 0x80;
    c.scts[2] = 0x21; c.scts[3] = 0x21; c.scts[4] = 0x30; c.scts[5] = 0x00; c.scts[6] = 0x00;
    c.septets = long_text; c.septet_count = sizeof long_text;
    drive(&c);

    c.septets = text; c.septet_count = sizeof text; c.cp_ti = 7; c.rp_mr = 3;
    GsmMtSms invalid;
    assert(gsm_mt_sms_init(&invalid,&c)==GSM_SMS_BAD_ARGUMENT);
    c.cp_ti=6;
    drive(&c);
    c.cp_data_normative_iei = 1u;
    drive(&c);
    puts("gsm_mt_sms: SABM/UA, segmented CP/RP/TP, wrap and completion PASS");
    return 0;
}
