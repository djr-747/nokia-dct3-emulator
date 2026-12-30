#include "harness/scenarios/gsm_mo_sms_adapter.h"
#include "gsm/radio/clocks.h"
#include "test_gsm_sms_assignment.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static CobbaRfSdcchDlRequest queued;
static GsmBtsSdcchDl ledger;
static GsmBtsUa ua_ledger;
static int reject_once;
static int queue_blocked;
static unsigned baselines;
static CobbaRfState g_test_rf_state;

static void reset_fixture(void)
{
    memset(&queued, 0, sizeof queued);
    memset(&ledger, 0, sizeof ledger);
    memset(&ua_ledger, 0, sizeof ua_ledger);
    memset(&g_test_rf_state, 0, sizeof g_test_rf_state);
    reject_once = 0;
    queue_blocked=0;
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
    int bts_locked = *o->bts_locked; (void)bts; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg; (void)bts_locked; if (radio) radio->p1_stream.ua = ua_ledger.seq; ++baselines; }
void cobba_rf_ua_ledger(CobbaRfOwner *o, GsmBtsUa *out) {
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg; (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg; if (out) *out = ua_ledger; }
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
    /* Match the real BTS admission rule. A delayed Internet decision can
     * arrive at any FN, not just an already aligned downlink opportunity. */
    assert(r->meta.subslot==0u && r->block_fn<GSM_UA_FN_MODULUS &&
           r->block_fn%GSM_UA_SDCCH8_PERIOD==0u);
    if (queue_blocked || reject_once) { reject_once = 0; ++ledger.rejected; return 0; }
    queued = *r; ledger.pending = 1; return 1;
}
void cobba_rf_sdcch_dl_ledger(CobbaRfOwner *o, GsmBtsSdcchDl *out) {
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg; (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg; *out = ledger; }
void cobba_rf_bts_rx_assignment_clear(CobbaRfOwner *o) {
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int bts_on = *o->bts_on;
    int bts_locked = *o->bts_locked;
    uint64_t emit_qs = *o->bts_emit_qs;
    int sync_pending = *o->ctsi_sync_pending;
    int release_resync = *o->ctsi_release_resync; (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_locked; (void)emit_qs; (void)sync_pending; (void)release_resync; ledger.invalidated++; }

static void tuple(CobbaRfP1Event *e)
{
    e->assignment_generation=7; e->config_epoch=11; e->native_config_epoch=0;
    e->assignment_valid=e->config_valid=1; e->native_config_valid=0;
    e->arfcn=42; e->bsic=3; e->channel_type=8; e->tn=2; e->subslot=0; e->tsc=5;
    e->arfcn_valid=e->bsic_valid=e->channel_type_valid=1;
    e->tn_valid=e->subslot_valid=e->tsc_valid=1;
}

static CobbaRfP1Event ev(uint64_t seq, CobbaRfP1EventType type, uint32_t fn)
{
    CobbaRfP1Event e; memset(&e,0,sizeof e); e.sequence=seq; e.type=type;
    e.valid=1; e.block_fn=fn; tuple(&e);
    if (type == COBBA_RF_P1_ASSIGNMENT)
    {
        g_test_rf_state.bts.assignment_generation=e.assignment_generation;
        g_test_rf_state.bts.epoch=e.config_epoch;
    }
    return e;
}

static CobbaRfP1Event ul(uint64_t seq, uint32_t fn, uint8_t sapi,
                         enum gsm_ul_lapdm_kind kind, const uint8_t l2[23])
{
    CobbaRfP1Event e=ev(seq,COBBA_RF_P1_UL_BLOCK,fn);
    e.decoded=1; e.ul.decode_result=GSM_UL_DECODE_OK; e.ul.lapdm.sapi=sapi;
    e.ul.lapdm.kind=kind; e.ul.meta.block_fn=fn;
    e.ul.meta.cfg_epoch=e.assignment_generation;
    e.ul.meta.source_seq=seq+100; e.ul.meta.arfcn=42; e.ul.meta.bsic=3;
    e.ul.meta.tn=2; e.ul.meta.subslot=0; e.ul.meta.tsc=5; memcpy(e.ul.l2,l2,23);
    return e;
}

static void blank(uint8_t f[23]) { memset(f,0x2b,23); }
static void service_sabm(uint8_t f[23])
{
    static const uint8_t body[]={0x05,0x24,0x04,0x03,0x23,0x18,0x01,0x08,
                                 0x29,0x80,0x10,0,0,0,0,0x10};
    blank(f); f[0]=1; f[1]=0x3f; f[2]=0x41; memcpy(f+3,body,sizeof body);
}
static void service_sabm_5110(uint8_t f[23])
{
    static const uint8_t body[]={0x05,0x24,0x04,0x03,0x23,0x18,0x01,0x08,
                                 0x59,0x50,0x10,0,0,0,1,2};
    blank(f); f[0]=1; f[1]=0x3f; f[2]=0x41; memcpy(f+3,body,sizeof body);
}
static void service_sabm_6150(uint8_t f[23])
{
    /* Captured 6150 NSM-1 SABM (tmpguard 6150-mo-sms-nosabm-disc, P1 seq=7):
     * classmark2 33 18 81 carries ES IND + CM3 capability bits. */
    static const uint8_t body[]={0x05,0x24,0x04,0x03,0x33,0x18,0x81,0x08,
                                 0x59,0x50,0x10,0,0,0,0,0x10};
    blank(f); f[0]=1; f[1]=0x3f; f[2]=0x41; memcpy(f+3,body,sizeof body);
}
static void sapi3_sabm(uint8_t f[23]) { blank(f); f[0]=0x0d; f[1]=0x3f; f[2]=1; }
static void cmc(uint8_t f[23])
{ blank(f); f[0]=1; f[1]=0x20; f[2]=9; f[3]=6; f[4]=0x32; }
static void rr(uint8_t f[23], uint8_t nr)
{ blank(f); f[0]=0x0f; f[1]=(uint8_t)(1|((nr&7)<<5)); f[2]=1; }
static void rr0(uint8_t f[23])
{ blank(f); f[0]=3; f[1]=0x41; f[2]=1; }
static void disc(uint8_t f[23])
{ blank(f); f[0]=1; f[1]=0x53; f[2]=1; }
static void i_frame(uint8_t f[23], uint8_t ns, uint8_t nr,
                    const uint8_t *p, size_t n, int more)
{
    blank(f); f[0]=0x0d; f[1]=(uint8_t)((ns<<1)|(nr<<5));
    f[2]=(uint8_t)((n<<2)|(more?2:0)|1); memcpy(f+3,p,n);
}

static void publish_delivery(void)
{
    ++ledger.delivered; ledger.pending=0; ledger.source_seq=queued.meta.source_seq;
    ledger.block_fn=queued.block_fn; ledger.cfg_epoch=queued.meta.cfg_epoch;
    ledger.assignment_generation=queued.assignment_generation;
    ledger.native_config_epoch=queued.native_config_epoch; ledger.arfcn=queued.meta.arfcn;
    ledger.bsic=queued.meta.bsic; ledger.tn=queued.meta.tn; ledger.subslot=queued.meta.subslot;
    ledger.tsc=queued.meta.tsc; ledger.source=queued.source; ledger.provenance=queued.provenance;
    memcpy(ledger.l2,queued.l2,23);
}

static void deliver(GsmMoSmsAdapter *a)
{
    publish_delivery();
    assert(gsm_mo_sms_adapter_poll(a)>=0);
}

static void cursor_replay_checks(void)
{
    GsmMoSmsAdapter a;
    a.rf = &g_test_rf_state;
    CobbaRfP1Event e;
    NativeD2mReport r;

    assert(gsm_mo_sms_adapter_init(&a));
    assert(gsm_mo_sms_adapter_arm(&a));
    e = ev(9u, COBBA_RF_P1_RACH, 100u);
    e.valid = 0u;
    assert(!gsm_mo_sms_adapter_service_event(&a, &e));
    assert(a.last_sequence == 9u);
    e.valid = 1u; e.decoded = 1u;
    assert(!gsm_mo_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_RACH);

    memset(&r, 0, sizeof r);
    r.sequence = 7u;
    assert(!gsm_mo_sms_adapter_service_native(&a, &r));
    assert(a.native_last_sequence == 7u);
    assert(!gsm_mo_sms_adapter_service_native(&a, &r));
}

static void native_ua_is_observer_only(void)
{
    GsmMoSmsAdapter a;
    CobbaRfP1Event e;
    NativeD2mReport report;
    uint8_t f[23], ua[23];
    uint32_t expected;
    uint64_t seq = 1u;

    reset_fixture();
    a.rf = &g_test_rf_state;
    assert(gsm_mo_sms_adapter_init(&a));
    assert(gsm_mo_sms_adapter_arm(&a));
    e = ev(seq++, COBBA_RF_P1_RACH, 100u); e.decoded = 1u;
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_AGCH, 150u);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_ASSIGNMENT, 200u);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    service_sabm(f);
    e = ul(seq++, 300u, 0u, GSM_UL_LAPDM_SABM, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_SAPI0_UA);

    memset(&report, 0, sizeof report);
    assert(gsm_ua_build_from_sabm(f, ua));
    assert(gsm_ua_next_sdcch8_block(300u, &expected));
    report.sequence = 1u;
    report.head_advanced = 1u;
    report.head_before = 1u;
    report.head_after = 2u;
    report.op = 0x80u;
    report.len = 33u;
    report.assignment_generation = 7u;
    report.config_epoch = 11u;
    report.native_config_epoch = 13u;
    report.assignment_valid = report.config_valid =
        report.native_config_valid = 1u;
    report.arfcn = 42u; report.bsic = 3u; report.channel_type = 8u;
    report.tn = 2u; report.subslot = 0u; report.tsc = 5u;
    report.arfcn_valid = report.bsic_valid =
        report.channel_type_valid = 1u;
    report.tn_valid = report.subslot_valid = report.tsc_valid = 1u;
    report.fn_valid = 1u;
    report.fn = (expected + 3u) % GSM_UA_FN_MODULUS;
    report.body[0] = 0x80u; report.body[1] = 3u;
    report.body[6] = 0u; report.body[7] = 42u;
    report.body[3] = (uint8_t)(report.fn >> 16);
    report.body[4] = (uint8_t)(report.fn >> 8);
    report.body[5] = (uint8_t)report.fn;
    memcpy(report.body + 10u, ua, sizeof ua);
    (void)gsm_mo_sms_adapter_service_native(&a, &report);
    assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_SAPI0_UA &&
           !a.contention_ua_seen && !a.pending.pending);
    /* W1: the epoch-13 report latches against the epoch-0 adapter tuple on
     * BTS fields alone; handset-private epoch no longer gates matching.
     * Status stays clean (no contention seen, no P1 UA joined yet). */
    assert(a.native_pending == 1u && a.native_ua_seen == 0u);
}

static void queued_ua_cursor_regression(void)
{
    GsmMoSmsAdapter a;
    CobbaRfP1Event e;
    uint8_t f[23], ua[23];
    uint64_t seq;
    uint32_t expected;

    reset_fixture();
    a.rf = &g_test_rf_state;
    g_test_rf_state.radio.p1_stream.ua = 11u;
    ua_ledger.seq = 12u;
    ua_ledger.pending = 1u;
    ua_ledger.source_seq = 900u;
    ua_ledger.uplink_block_fn = 300u;
    ua_ledger.block_fn = 303u; ua_ledger.delivery_fn = 306u;
    ua_ledger.assignment_generation = 7u;
    ua_ledger.cfg_epoch = 11u;
    ua_ledger.native_config_epoch = 0u;
    ua_ledger.arfcn = 42u; ua_ledger.bsic = 3u; ua_ledger.tn = 2u;
    ua_ledger.subslot = 0u; ua_ledger.tsc = 5u;
    assert(gsm_mo_sms_adapter_init(&a));
    assert(gsm_mo_sms_adapter_arm(&a));
    /* The production baseline advances to the queued sequence.  The adapter
     * must defer any rewind until the exact SABM proves this is its response. */
    assert(g_test_rf_state.radio.p1_stream.ua == 12u);

    seq = 1u;
    e = ev(seq++, COBBA_RF_P1_RACH, 100u); e.decoded = 1u;
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_AGCH, 150u);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_ASSIGNMENT, 200u);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    service_sabm_5110(f);
    e = ul(seq++, 300u, 0u, GSM_UL_LAPDM_SABM, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(g_test_rf_state.radio.p1_stream.ua == 11u);

    /* A physically completed candidate now becomes visible exactly once. */
    ua_ledger.pending = 0u; ua_ledger.delivered = 1u;
    assert(gsm_ua_build_from_sabm(f, ua));
    assert(gsm_ua_next_sdcch8_block(300u, &expected));
    e = ev(seq++, COBBA_RF_P1_UA, expected);
    e.delivery_fn = (expected + 3u) % GSM_UA_FN_MODULUS;
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(a.contention_ua_seen);

    /* A queued UA from another uplink must not be replayed into this SABM. */
    reset_fixture();
    a.rf = &g_test_rf_state;
    g_test_rf_state.radio.p1_stream.ua = 11u;
    ua_ledger.seq = 12u; ua_ledger.pending = 1u;
    ua_ledger.source_seq = 900u;
    ua_ledger.uplink_block_fn = 301u;
    ua_ledger.block_fn = 304u; ua_ledger.delivery_fn = 307u;
    ua_ledger.assignment_generation = 7u; ua_ledger.cfg_epoch = 11u;
    ua_ledger.native_config_epoch = 0u; ua_ledger.arfcn = 42u;
    ua_ledger.bsic = 3u; ua_ledger.tn = 2u; ua_ledger.subslot = 0u;
    ua_ledger.tsc = 5u;
    assert(gsm_mo_sms_adapter_init(&a));
    assert(gsm_mo_sms_adapter_arm(&a));
    assert(g_test_rf_state.radio.p1_stream.ua == 12u);
    seq = 1u;
    e = ev(seq++, COBBA_RF_P1_RACH, 100u); e.decoded = 1u;
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_AGCH, 150u);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_ASSIGNMENT, 200u);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    service_sabm(f);
    e = ul(seq++, 300u, 0u, GSM_UL_LAPDM_SABM, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(g_test_rf_state.radio.p1_stream.ua == 12u);

    /* Invalidation keeps the monotonic seq for the next transaction but
     * clears the old identity.  That must not resurrect the old UA. */
    reset_fixture();
    a.rf = &g_test_rf_state;
    g_test_rf_state.radio.p1_stream.ua = 11u;
    ua_ledger.seq = 12u; ua_ledger.pending = 1u; ua_ledger.source_seq = 900u;
    ua_ledger.uplink_block_fn = 300u; ua_ledger.block_fn = 303u;
    ua_ledger.delivery_fn = 306u; ua_ledger.assignment_generation = 7u;
    ua_ledger.cfg_epoch = 11u; ua_ledger.native_config_epoch = 0u;
    ua_ledger.arfcn = 42u; ua_ledger.bsic = 3u; ua_ledger.tn = 2u;
    ua_ledger.subslot = 0u; ua_ledger.tsc = 5u;
    assert(gsm_mo_sms_adapter_init(&a));
    assert(gsm_mo_sms_adapter_arm(&a));
    assert(g_test_rf_state.radio.p1_stream.ua == 12u);
    ua_ledger.pending = 0u; ua_ledger.source_seq = 0u;
    ua_ledger.uplink_block_fn = 0u; ua_ledger.block_fn = 0u;
    ua_ledger.delivery_fn = 0u; ua_ledger.assignment_generation = 0u;
    ua_ledger.cfg_epoch = 0u; ua_ledger.native_config_epoch = 0u;
    ua_ledger.arfcn = 0u; ua_ledger.bsic = 0u; ua_ledger.tn = 0u;
    ua_ledger.tsc = 0u;
    seq = 1u;
    e = ev(seq++, COBBA_RF_P1_RACH, 100u); e.decoded = 1u;
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_AGCH, 150u);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_ASSIGNMENT, 200u);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    service_sabm(f);
    e = ul(seq++, 300u, 0u, GSM_UL_LAPDM_SABM, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(g_test_rf_state.radio.p1_stream.ua == 12u);

    /* Keep the structural identity gate strict: a non-BCD octet is not a
     * second accepted CM SERVICE form. */
    reset_fixture();
    a.rf = &g_test_rf_state;
    assert(gsm_mo_sms_adapter_init(&a));
    assert(gsm_mo_sms_adapter_arm(&a));
    seq = 1u;
    e = ev(seq++, COBBA_RF_P1_RACH, 100u); e.decoded = 1u;
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_AGCH, 150u);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_ASSIGNMENT, 200u);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    service_sabm_5110(f); f[18] = 0xFAu;
    e = ul(seq++, 300u, 0u, GSM_UL_LAPDM_SABM, f);
    assert(!gsm_mo_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_SAPI0_SABM);
}

static void sabm_prelude(GsmMoSmsAdapter *a, uint64_t *seq)
{
    CobbaRfP1Event e;
    reset_fixture();
    a->rf = &g_test_rf_state;
    assert(gsm_mo_sms_adapter_init(a));
    assert(gsm_mo_sms_adapter_arm(a));
    *seq = 1u;
    e = ev((*seq)++, COBBA_RF_P1_RACH, 100u); e.decoded = 1u;
    assert(gsm_mo_sms_adapter_service_event(a, &e));
    e = ev((*seq)++, COBBA_RF_P1_AGCH, 150u);
    assert(gsm_mo_sms_adapter_service_event(a, &e));
    e = ev((*seq)++, COBBA_RF_P1_ASSIGNMENT, 200u);
    assert(gsm_mo_sms_adapter_service_event(a, &e));
}

static void assignment_evidence(void)
{
    GsmMoSmsAdapter a;
    uint64_t seq;
    uint32_t fn;
    uint8_t f[23];

    sabm_prelude(&a, &seq);
    service_sabm(f);
    CobbaRfP1Event e = ul(seq, 300u, 0u, GSM_UL_LAPDM_SABM, f);
    for (unsigned i = 0; ; i++) {
        CobbaRfP1Event bad = e;
        if (!vary_sms_uplink(&bad, i)) break;
        bad.sequence = seq++;
        assert(!gsm_mo_sms_adapter_service_event(&a, &bad));
        assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_SAPI0_SABM);
    }
    e.sequence = seq++;
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(gsm_ua_next_sdcch8_block(300u, &fn));

    /* The UA has no uplink metadata to hide an assignment comparison bug.
     * Each wrong identity or missing validity flag must fail on its own. */
    CobbaRfP1Event ua = ev(seq, COBBA_RF_P1_UA, fn);
    ua.delivery_fn = (fn + 3u) % GSM_UA_FN_MODULUS;
    for (unsigned i = 0; ; i++) {
        CobbaRfP1Event bad = ua;
        if (!vary_sms_assignment(&bad, i)) break;
        bad.sequence = seq++;
        assert(!gsm_mo_sms_adapter_service_event(&a, &bad));
        assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_SAPI0_UA && !a.contention_ua_seen);
    }
    a.assigned = 0;
    ua.sequence = seq++;
    assert(!gsm_mo_sms_adapter_service_event(&a, &ua));
    assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_SAPI0_UA && !a.contention_ua_seen);
    a.assigned = 1;
    ua.sequence = seq++;
    ua.native_config_epoch = 13u;
    ua.native_config_valid = 1u;
    assert(gsm_mo_sms_adapter_service_event(&a, &ua));
    assert(a.contention_ua_seen);
}

static void classmark_negotiation(void)
{
    GsmMoSmsAdapter a;
    CobbaRfP1Event e;
    uint8_t f[23];
    uint64_t seq;

    // Phase 1 ignores the high bit of the second Classmark 2 octet.
    service_sabm_5110(f);
    f[7] = 0x03u;
    f[8] |= 0x80u;
    assert(gsm_mo_sms_adapter_service_sabm_valid(f));
    f[7] = 0x23u;
    assert(!gsm_mo_sms_adapter_service_sabm_valid(f));
    f[8] &= 0x7fu;
    assert(gsm_mo_sms_adapter_service_sabm_valid(f));
    // SMS still requires the odd-length subscriber identity.
    f[11] &= 0xf7u;
    f[18] |= 0xf0u;
    assert(!gsm_mo_sms_adapter_service_sabm_valid(f));

    /* 6150 classmark (ES IND + CM3) must negotiate, not reject. */
    sabm_prelude(&a, &seq);
    service_sabm_6150(f);
    e = ul(seq++, 300u, 0u, GSM_UL_LAPDM_SABM, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_SAPI0_UA);

    /* 5110 regression: the old classmark still accepted. */
    sabm_prelude(&a, &seq);
    service_sabm_5110(f);
    e = ul(seq++, 300u, 0u, GSM_UL_LAPDM_SABM, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_SAPI0_UA);

    /* Service-type discrimination intact: a call request (01) is not SMS. */
    sabm_prelude(&a, &seq);
    service_sabm_6150(f); f[5] = 0x01u;
    e = ul(seq++, 300u, 0u, GSM_UL_LAPDM_SABM, f);
    assert(!gsm_mo_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_SAPI0_SABM);

    /* Spare-bit gate intact: octet-3 bit 8 set is still rejected. */
    sabm_prelude(&a, &seq);
    service_sabm_6150(f); f[7] |= 0x80u;
    e = ul(seq++, 300u, 0u, GSM_UL_LAPDM_SABM, f);
    assert(!gsm_mo_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_SAPI0_SABM);
}

/* Each case reaches this seam through actual encoded P1 admission and
 * (except the pre-payload guard) a real segmented RP-DATA/CP exchange. */
static void cancelled_transaction(GsmMoSmsAdapter *a, uint64_t *seq, unsigned mode)
{
    CobbaRfP1Event e;
    uint8_t f[23];
    uint32_t fn=9001u;
    if (mode==17u) {
        uint8_t cp[]={ (uint8_t)((a->sms.cp_ti<<4)|9u),0x10u,0x6Fu };
        i_frame(f,a->sms.rx_next,a->sms.tx_ns,cp,sizeof cp,0);
        e=ul((*seq)++,fn,3u,GSM_UL_LAPDM_I,f);
        assert(gsm_mo_sms_adapter_service_event(a,&e));
        deliver(a); deliver(a);
        uint64_t deadline=a->release_deadline_cycle;
        assert(deadline && !a->pending.pending);
        GsmMoSms before=a->sms;
        g_test_rf_state.radio.acquisition.rpf=5000;
        g_test_rf_state.bts.clock.cycle=deadline-GSM_MCU_HZ;
        g_test_rf_state.bts.clock.qs=g_test_rf_state.bts.clock.cycle/12u;
        disc(f); f[0]=0x0Du;
        e=ul((*seq)++,fn+51u,3u,GSM_UL_LAPDM_DISC,f);
        assert(gsm_mo_sms_adapter_service_event(a,&e));
        deliver(a); deliver(a);
        assert(a->release_deadline_cycle==deadline && !a->physical_complete);
        g_test_rf_state.bts.clock.cycle=deadline;
        assert(gsm_mo_sms_adapter_poll(a)>=0 && a->physical_complete);
        assert(!memcmp(&before,&a->sms,sizeof before) && !a->protocol_complete);
        return;
    }
    if (mode==16u) {
        assert(gsm_mo_sms_adapter_resolve_result(a,GSM_MO_SMS_OUTCOME_SUCCESS,0,fn));
        assert(gsm_mo_sms_adapter_poll(a)>=0 && a->pending.pending);
        GsmMoSms before=a->sms;
        /* Use the real scoped-withdrawal primitive and actual owner state
         * for a future RP reply. Static fixture receipts stay separate. */
        GsmBtsSdcchDlState *s=&g_test_rf_state.bts.sdcch_dl;
        GsmBtsSdcchDl *p=&s->pub;
        p->pending=1u; p->source_seq=queued.meta.source_seq; p->block_fn=queued.block_fn;
        p->cfg_epoch=queued.meta.cfg_epoch; p->assignment_generation=queued.assignment_generation;
        p->native_config_epoch=queued.native_config_epoch; p->source=queued.source; p->provenance=queued.provenance;
        p->arfcn=queued.meta.arfcn; p->bsic=queued.meta.bsic; p->tn=queued.meta.tn;
        p->subslot=queued.meta.subslot; p->tsc=queued.meta.tsc;
        memcpy(p->l2,queued.l2,sizeof p->l2);
        s->valid=1u; s->start_qs=(uint64_t)queued.block_fn*5000u+(uint64_t)queued.meta.tn*625u;
        g_test_rf_state.radio.acquisition.rpf=5000;
        g_test_rf_state.bts.clock.qs=(uint64_t)(queued.block_fn-2u)*5000u;
        disc(f); e=ul((*seq)++,queued.block_fn-6u,0u,GSM_UL_LAPDM_DISC,f);
        assert(gsm_mo_sms_adapter_service_event(a,&e));
        assert(!s->valid && p->invalidated==1u && !p->emitted && !p->delivered);
        assert(a->cancelled && a->pending.kind==GSM_MO_SMS_ADAPTER_PENDING_ABORT_ACK);
        assert(a->pending.l2[0]==1u && !memcmp(&before,&a->sms,sizeof before));
        deliver(a);
        assert(a->physical_complete && !a->protocol_complete);
        return;
    }
    if (mode>=10u) {
        if (mode!=14u) {
            assert(gsm_mo_sms_adapter_resolve_result(a,GSM_MO_SMS_OUTCOME_SUCCESS,0,fn));
            assert(gsm_mo_sms_adapter_poll(a)>=0 && a->pending.pending);
        }
        GsmMoSms before=a->sms;
        if (mode==10u || mode>=13u) {
            /* Neither a mismatched receipt nor a changed counter while
             * airborne proves that our immutable token has disappeared. */
            ++ledger.invalidated;
            ledger.pending=0u; ledger.air_pending=1u;
            assert(gsm_mo_sms_adapter_poll(a)>=0 && a->pending.pending && !a->cancelled);
            ledger.air_pending=0u;
            if (mode==13u) { --ledger.invalidated; ++ledger.missed; }
            queue_blocked=mode==15u;
            assert(gsm_mo_sms_adapter_poll(a)>=0 && a->cancelled);
            if (mode==15u) {
                assert(!a->pending.pending && !a->release_deadline_cycle);
                g_test_rf_state.bts.clock.cycle=a->cancel_admission_deadline_cycle-1u;
                assert(gsm_mo_sms_adapter_poll(a)>=0 && !a->physical_complete);
                ++g_test_rf_state.bts.clock.cycle;
                assert(gsm_mo_sms_adapter_poll(a)>=0 && a->physical_complete);
                assert(!memcmp(&before,&a->sms,sizeof before) && !a->protocol_complete);
                queue_blocked=0;
                return;
            }
            assert(a->pending.pending);
            assert(a->pending.kind==GSM_MO_SMS_ADAPTER_PENDING_RELEASE);
            if (mode==14u) assert(a->pending.l2[1]==0u);
            assert(!memcmp(&before,&a->sms,sizeof before) && !a->protocol_complete);
            deliver(a);
            assert(a->release_deadline_cycle && !a->physical_complete);
            g_test_rf_state.bts.clock.cycle=a->release_deadline_cycle;
            assert(gsm_mo_sms_adapter_poll(a)>=0 && a->physical_complete);
            assert(!a->protocol_complete);
        } else {
            if (mode==11u) ++g_test_rf_state.bts.epoch;
            else ++g_test_rf_state.bts.assignment_generation;
            unsigned invalidated=ledger.invalidated;
            publish_delivery();
            assert(gsm_mo_sms_adapter_poll(a)>=0 && a->physical_complete && a->cancelled);
            assert(!memcmp(&before,&a->sms,sizeof before) && !a->pending.pending);
            assert(ledger.invalidated==invalidated && !a->protocol_complete);
        }
        return;
    }
    int timer=mode==4u || mode==9u;
    if (timer) {
        uint64_t end=mode==4u ? a->rp_deadline_cycle : a->transaction_deadline_cycle;
        assert(end && a->sms.result_pending && !a->protocol_complete);
        g_test_rf_state.bts.clock.cycle=end-1u;
        assert(gsm_mo_sms_adapter_poll(a)>=0 && !a->cancelled);
        g_test_rf_state.bts.clock.cycle=end;
        assert(gsm_mo_sms_adapter_poll(a)>=0 && a->cancelled);
        assert(a->cancel_kind==GSM_MO_SMS_CANCEL_TIMER && a->pending.pending);
        assert(!gsm_mo_sms_adapter_resolve_result(a,GSM_MO_SMS_OUTCOME_SUCCESS,0,fn));
        assert(a->sms.result_pending && !a->protocol_complete);
    } else {
        uint8_t kind=mode==1u || mode==8u ? GSM_MO_SMS_CANCEL_SAPI0_DISC :
            mode==3u ? GSM_MO_SMS_CANCEL_CP_ERROR : GSM_MO_SMS_CANCEL_SAPI3_DISC;
        if (mode==7u) {
            assert(gsm_mo_sms_adapter_resolve_result(a,GSM_MO_SMS_OUTCOME_SUCCESS,0,fn));
            assert(gsm_mo_sms_adapter_poll(a)>=0 && a->pending.pending);
            assert(a->pending.kind==GSM_MO_SMS_ADAPTER_PENDING_SMS);
        }
        disc(f);
        if (kind==GSM_MO_SMS_CANCEL_SAPI3_DISC) f[0]=0x0Du;
        if (kind==GSM_MO_SMS_CANCEL_CP_ERROR) {
            uint8_t cp[]={ (uint8_t)((a->sms.cp_ti<<4)|9u),0x10u,0x6Fu };
            i_frame(f,a->sms.rx_next,a->sms.tx_ns,cp,sizeof cp,0);
            f[1]|=0x10u; /* P=1 gets an RR response with F=1. */
            /* Wrong TI / N(S), malformed cause format, and replayed records
             * cannot terminate this transaction. */
            e=ul((*seq)++,fn,3,GSM_UL_LAPDM_I,f); e.ul.l2[3]^=0x10u;
            assert(!gsm_mo_sms_adapter_service_event(a,&e) && !a->cancelled);
            e.ul.l2[3]^=0x10u;
            assert(!gsm_mo_sms_adapter_service_event(a,&e));
            e.sequence=(*seq)++; e.ul.meta.source_seq=e.sequence+100u;
            e.ul.l2[1]^=2u;
            assert(!gsm_mo_sms_adapter_service_event(a,&e) && !a->cancelled);
            e=ul((*seq)++,fn,3,GSM_UL_LAPDM_I,f); e.ul.l2[2]=0x11u;
            e.ul.l2[5]=2u; e.ul.l2[6]=0x6Fu;
            assert(!gsm_mo_sms_adapter_service_event(a,&e) && !a->cancelled);
        }
        e=ul((*seq)++,fn,kind==GSM_MO_SMS_CANCEL_SAPI0_DISC ? 0u : 3u,
            kind==GSM_MO_SMS_CANCEL_CP_ERROR ? GSM_UL_LAPDM_I : GSM_UL_LAPDM_DISC,f);
        ++e.assignment_generation;
        assert(!gsm_mo_sms_adapter_service_event(a,&e) && !a->cancelled);
        e.sequence=(*seq)++; --e.assignment_generation;
        if (mode==8u) {
            reject_once=1;
            g_test_rf_state.radio.acquisition.rpf=5000;
            g_test_rf_state.bts.clock.qs=UINT64_C(20000)*5000u;
        }
        assert(gsm_mo_sms_adapter_service_event(a,&e) && a->cancelled);
        assert(!gsm_mo_sms_adapter_resolve_result(a,GSM_MO_SMS_OUTCOME_SUCCESS,0,fn));
        if (mode==8u) {
            uint32_t want;
            assert(!a->pending.pending && a->state==GSM_MO_SMS_ADAPTER_ABORT_ACK_TX_READY);
            assert(gsm_mo_sms_adapter_poll(a)>=0 && a->pending.pending);
            assert(gsm_ua_next_sdcch8_block_after(20000u,&want));
            assert(a->pending.block_fn==want);
            /* The route was replaced before the late physical receipt. */
            g_test_rf_state.bts.assignment_generation=99u;
            GsmMoSms before=a->sms;
            publish_delivery();
            assert(gsm_mo_sms_adapter_poll(a)>=0 && a->physical_complete && !a->pending.pending);
            assert(!memcmp(&before,&a->sms,sizeof before) && !ledger.invalidated);
            return;
        }
        if (mode==7u) {
            GsmMoSms before=a->sms;
            assert(a->pending.kind==GSM_MO_SMS_ADAPTER_PENDING_SMS);
            deliver(a);
            assert(!memcmp(&before,&a->sms,sizeof before));
            assert(a->pending.kind==GSM_MO_SMS_ADAPTER_PENDING_ABORT_ACK);
        }
        if (mode==5u || mode==6u) {
            if (mode==6u) {
                deliver(a); /* UA3 delivered, CHANNEL RELEASE now pending. */
                assert(a->pending.kind==GSM_MO_SMS_ADAPTER_PENDING_RELEASE);
            }
            disc(f); e=ul((*seq)++,fn+51u,0,GSM_UL_LAPDM_DISC,f);
            assert(gsm_mo_sms_adapter_service_event(a,&e));
            assert(a->cancel_kind==GSM_MO_SMS_CANCEL_SAPI0_DISC);
            deliver(a); /* Old ACK/release cannot complete the newer DISC. */
            assert(!a->physical_complete && a->pending.pending);
            assert(a->pending.kind==GSM_MO_SMS_ADAPTER_PENDING_ABORT_ACK);
        }
        assert(a->pending.kind==GSM_MO_SMS_ADAPTER_PENDING_ABORT_ACK);
        if (a->cancel_kind==GSM_MO_SMS_CANCEL_CP_ERROR) {
            assert(a->pending.l2[0]==0x0Fu && a->pending.l2[1]==
                (uint8_t)(0x11u|(((a->sms.rx_next+1u)&7u)<<5)));
        } else assert(a->pending.l2[0]==
            (a->cancel_kind==GSM_MO_SMS_CANCEL_SAPI0_DISC ? 1u : 0x0Du) &&
            a->pending.l2[1]==0x73u);
        publish_delivery(); ledger.provenance^=1u;
        assert(gsm_mo_sms_adapter_poll(a)>=0 && !a->physical_complete && a->pending.pending);
        ledger.provenance=queued.provenance;
        assert(gsm_mo_sms_adapter_poll(a)>=0);
        if (a->cancel_kind==GSM_MO_SMS_CANCEL_SAPI0_DISC) {
            assert(a->physical_complete && !a->protocol_complete);
            assert(ledger.invalidated==(mode==8u ? 0u : 1u));
            return;
        }
        assert(a->pending.kind==GSM_MO_SMS_ADAPTER_PENDING_RELEASE);
    }
    /* Queue admission and a wrong receipt do not start the release timer. */
    assert(!a->release_deadline_cycle);
    publish_delivery(); ledger.source_seq++;
    g_test_rf_state.bts.clock.cycle+=6u*GSM_MCU_HZ;
    assert(gsm_mo_sms_adapter_poll(a)>=0 && !a->release_deadline_cycle && !a->physical_complete);
    ledger.source_seq=queued.meta.source_seq;
    assert(gsm_mo_sms_adapter_poll(a)>=0 && a->release_deadline_cycle);
    assert(!a->protocol_complete && !gsm_mo_sms_done(&a->sms));
    g_test_rf_state.bts.clock.cycle=a->release_deadline_cycle-1u;
    assert(gsm_mo_sms_adapter_poll(a)>=0 && !a->physical_complete);
    ++g_test_rf_state.bts.clock.cycle;
    assert(gsm_mo_sms_adapter_poll(a)>=0 && a->physical_complete);
    assert(!a->protocol_complete && ledger.invalidated==1u);
}

static void run_transaction_kind(enum gsm_mo_sms_outcome outcome, int deferred, unsigned cancel, int memory_available)
{
    GsmMoSmsAdapter a;
    a.rf = &g_test_rf_state;
    CobbaRfP1Event e;
    uint8_t f[23];
    uint64_t seq = 1;
    uint32_t fn = 300, expected;
    static const uint8_t cp[] = {
        0x29, 0x01, 0x1b, 0x00, 0x01, 0x00,
        0x06, 0x91, 0x21, 0x43, 0x65, 0x87, 0x09, 0x10,
        0x11, 0x05, 0x05, 0x81, 0x21, 0x43, 0xf5, 0x00, 0x00, 0xa7,
        0x05, 0xc8, 0x22, 0x93, 0xf9, 0x04
    };

    reset_fixture();
    assert(gsm_mo_sms_adapter_init_config(
        &a, &(GsmMoSmsConfig){deferred ? GSM_MO_SMS_OUTCOME_SUCCESS : outcome,
            !deferred && outcome == GSM_MO_SMS_OUTCOME_RP_ERROR ? 0x15u : 0u}));
    if (deferred) assert(gsm_mo_sms_adapter_hold_result(&a));
    assert(gsm_mo_sms_adapter_arm(&a));
    assert(!gsm_mo_sms_adapter_hold_result(&a));

    /* Protocol admission is driven by the physical P1 stream only. */
    service_sabm(f);
    e = ev(seq++, COBBA_RF_P1_RACH, 100); e.decoded = 1; assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_AGCH, 150); assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_ASSIGNMENT, 200); assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ul(seq++, fn, 0, GSM_UL_LAPDM_SABM, f); assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(gsm_ua_next_sdcch8_block(fn, &expected));
    e = ev(seq++, COBBA_RF_P1_UA, expected);
    e.delivery_fn = (expected + 3u) % GSM_UA_FN_MODULUS;
    reject_once = 1;
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(a.contention_ua_seen && !a.pending.pending &&
           !a.native_pending && !a.native_ua_seen);
    assert(gsm_mo_sms_adapter_poll(&a) >= 0);
    assert(a.pending.pending && !a.native_pending && !a.native_ua_seen &&
           !memcmp(a.pending.l2, (const uint8_t[]){3, 0, 0x0d, 6, 0x35, 0}, 6));
    for (unsigned i = 6; i < 23; ++i) assert(a.pending.l2[i] == 0x2b);
    if (cancel==14u) { cancelled_transaction(&a,&seq,cancel); return; }
    /* Delivery is not a scalar: a mismatched provenance cannot commit the
     * retained token, even when every other ledger field is exact. */
    publish_delivery(); ledger.provenance ^= 1u;
    assert(gsm_mo_sms_adapter_poll(&a) >= 0 && a.pending.pending);
    ledger.provenance = queued.provenance;
    assert(gsm_mo_sms_adapter_poll(&a) >= 0 && !a.pending.pending);
    if (cancel==9u) { cancelled_transaction(&a,&seq,cancel); return; }
    /* Firmware scheduling latency is not a one-block contract. */
    cmc(f); e = ul(seq++, (a.cipher_block_fn + 67) % GSM_UA_FN_MODULUS, 0, GSM_UL_LAPDM_I, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(a.pending.pending && !memcmp(a.pending.l2, (const uint8_t[]){3, 0x21, 1}, 3)); deliver(&a);
    sapi3_sabm(f);
    /* Grid-calibrated answer: the SAPI0 SABM went out at fn 300 (phase
     * 300%51==45) and the RR is at fn 459 (phase 0), so the answer is due
     * at the first phase-45 uplink after the RR: fn 504.  A same-shape
     * SABM one frame early (phase 44) is not the answer. */
    e = ul(seq++, 503u, 3, GSM_UL_LAPDM_SABM, f);
    assert(!gsm_mo_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_SAPI3_SABM);
    /* Tripwire records the miss for the fail path. */
    assert(a.ul_fn_mismatch_count == 1u);
    assert(a.ul_fn_mismatch_expected == 504u);
    assert(a.ul_fn_mismatch_observed == 503u);
    e = ul(seq++, 504u, 3, GSM_UL_LAPDM_SABM, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(!memcmp(a.pending.l2, (const uint8_t[]){0x0d, 0x73, 1}, 3)); deliver(&a);

    unsigned parts=memory_available ? 1u : 2u;
    if (memory_available) {
        i_frame(f,0,0,(const uint8_t[]){0x29,1,2,6,1},5u,0);
        e=ul(seq++,a.expected_ul_fn,3,GSM_UL_LAPDM_I,f);
        assert(gsm_mo_sms_adapter_service_event(&a,&e)); deliver(&a); deliver(&a);
        assert(a.sms.payload_kind==GSM_MO_SMS_MEMORY_AVAILABLE && a.sms.rp.mti==6u && a.sms.rp_mr==1u);
    } else {
        i_frame(f, 0, 0, cp, 20, 1); e = ul(seq++, a.expected_ul_fn, 3, GSM_UL_LAPDM_I, f);
        assert(gsm_mo_sms_adapter_service_event(&a, &e)); deliver(&a);
        i_frame(f, 1, 0, cp + 20, sizeof cp - 20, 0); e = ul(seq++, a.expected_ul_fn, 3, GSM_UL_LAPDM_I, f);
        assert(gsm_mo_sms_adapter_service_event(&a, &e)); deliver(&a); deliver(&a);
    }
    rr(f, 1); e = ul(seq++, a.expected_ul_fn, 3, GSM_UL_LAPDM_RR, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    if (cancel) { cancelled_transaction(&a,&seq,cancel); return; }
    if (deferred) {
        GsmMoSmsAdapter before = a;
        uint32_t live_fn = GSM_UA_FN_MODULUS - 8u;
        assert(!a.pending.pending && a.tx_ready && a.sms.result_pending);
        for (unsigned k = 0; k < 100u; ++k)
            assert(gsm_mo_sms_adapter_poll(&a) >= 0);
        assert(!memcmp(&a, &before, sizeof a));
        assert(!gsm_mo_sms_adapter_resolve_result(&a, outcome,
            outcome == GSM_MO_SMS_OUTCOME_RP_ERROR ? 0x15u : 0u, GSM_UA_FN_MODULUS));
        assert(!memcmp(&a, &before, sizeof a));
        assert(gsm_mo_sms_adapter_resolve_result(&a, outcome,
            outcome == GSM_MO_SMS_OUTCOME_RP_ERROR ? 0x15u : 0u, live_fn));
        assert(a.tx_anchor_fn == live_fn && a.tx_anchor_after);
        reject_once = 1;
        assert(gsm_mo_sms_adapter_poll(&a) >= 0 && !a.pending.pending);
        assert(a.tx_ready && !a.sms.result_pending);
        /* The first chosen opportunity ages out under real queue
         * backpressure. Only the admission anchor changes on retry. */
        g_test_rf_state.radio.acquisition.rpf=5000;
        g_test_rf_state.bts.clock.qs=UINT64_C(12345)*5000u;
        uint32_t future;
        assert(gsm_ua_next_sdcch8_block_after(12345u,&future));
        assert(gsm_mo_sms_adapter_poll(&a) >= 0 && a.pending.pending);
        assert(a.pending.block_fn==future && !a.tx_live_anchor);
        before = a;
        assert(!gsm_mo_sms_adapter_resolve_result(&a, outcome,
            outcome == GSM_MO_SMS_OUTCOME_RP_ERROR ? 0x15u : 0u, live_fn));
        assert(!memcmp(&a, &before, sizeof a));
    }
    if (outcome == GSM_MO_SMS_OUTCOME_SUCCESS) {
        const uint8_t rp_ack[] = {0x0f, (uint8_t)(2u | (parts<<5)), 0x15, 0xa9, 0x01, 0x02, 0x03, 0x01};
        assert(!memcmp(a.pending.l2, rp_ack, sizeof rp_ack));
        for (size_t i = sizeof rp_ack; i < sizeof a.pending.l2; ++i)
            assert(a.pending.l2[i] == 0x2bu);
    } else {
        const uint8_t rp_error[] = {0x0f, (uint8_t)(2u | (parts<<5)), 0x1d, 0xa9, 0x01, 0x04, 0x05, 0x01, 0x01, 0x15};
        assert(!memcmp(a.pending.l2, rp_error, sizeof rp_error));
        for (size_t i = sizeof rp_error; i < sizeof a.pending.l2; ++i)
            assert(a.pending.l2[i] == 0x2bu);
    }
    deliver(&a); deliver(&a);
    rr(f, 2); e = ul(seq++, a.expected_ul_fn, 3, GSM_UL_LAPDM_RR, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e)); deliver(&a);
    i_frame(f, (uint8_t)parts, 2, (const uint8_t[]){0x29, 0x04}, 2, 0);
    if (deferred) {
        /* Captured native delayed-SMSC tail: valid CP-ACK arrives later
         * on the same UL grid with P=1. Earlier, off-grid and wrong-TI
         * events cannot claim this transaction's completion. */
        uint32_t first=a.expected_ul_fn;
        f[1]|=0x10u;
        e=ul(seq++,(first+GSM_UA_FN_MODULUS-51u)%GSM_UA_FN_MODULUS,3,GSM_UL_LAPDM_I,f);
        assert(!gsm_mo_sms_adapter_service_event(&a,&e));
        e=ul(seq++,(first+103u)%GSM_UA_FN_MODULUS,3,GSM_UL_LAPDM_I,f);
        assert(!gsm_mo_sms_adapter_service_event(&a,&e));
        e=ul(seq++,(first+102u)%GSM_UA_FN_MODULUS,3,GSM_UL_LAPDM_I,f);
        e.ul.l2[3]^=0x10u;
        assert(!gsm_mo_sms_adapter_service_event(&a,&e));
        e=ul(seq++,(first+102u)%GSM_UA_FN_MODULUS,3,GSM_UL_LAPDM_I,f);
    } else e = ul(seq++, a.expected_ul_fn, 3, GSM_UL_LAPDM_I, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    if (deferred) assert(a.pending.l2[1]==(uint8_t)(((parts+1u)<<5)|0x11u));
    deliver(&a);
    assert(a.protocol_complete &&
           !memcmp(a.pending.l2, (const uint8_t[]){3, 0x22, 0x0d, 6, 0x0d, 0}, 6));
    deliver(&a); rr0(f); e = ul(seq++, a.release_ack_block_fn, 0, GSM_UL_LAPDM_RR, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    disc(f); e = ul(seq++, (a.release_ack_block_fn + GSM_UA_SDCCH8_PERIOD) % GSM_UA_FN_MODULUS,
                    0, GSM_UL_LAPDM_DISC, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e)); deliver(&a);
    assert(gsm_mo_sms_adapter_physical_complete(&a));
    assert(ledger.invalidated == 1u);
    assert(gsm_mo_sms_success(&a.sms) == (outcome == GSM_MO_SMS_OUTCOME_SUCCESS));
}

static void run_transaction(enum gsm_mo_sms_outcome outcome, int deferred, unsigned cancel)
{
    run_transaction_kind(outcome,deferred,cancel,0);
}

/* 2026-11-03 leg-4: the handset answered UA#2 with plain SAPI0 I-frames
 * (01 03 01 2B..., first at cipher-cmd+67) instead of CIPHER COMPLETE. The
 * adapter must RR-acknowledge the LAPDm traffic so the handset's T200 does
 * not fire, while leaving the cipher bookkeeping untouched. */
static void unciphered_i_frame_gets_rr(void)
{
    GsmMoSmsAdapter a;
    a.rf = &g_test_rf_state;
    CobbaRfP1Event e;
    uint8_t f[23];
    uint64_t seq = 1;
    uint32_t fn = 300, expected;

    reset_fixture();
    assert(gsm_mo_sms_adapter_init_config(
        &a, &(GsmMoSmsConfig){GSM_MO_SMS_OUTCOME_SUCCESS, 0}));
    assert(gsm_mo_sms_adapter_arm(&a));

    service_sabm(f);
    e = ev(seq++, COBBA_RF_P1_RACH, 100); e.decoded = 1; assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_AGCH, 150); assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_ASSIGNMENT, 200); assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ul(seq++, fn, 0, GSM_UL_LAPDM_SABM, f); assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(gsm_ua_next_sdcch8_block(fn, &expected));
    e = ev(seq++, COBBA_RF_P1_UA, expected);
    e.delivery_fn = (expected + 3u) % GSM_UA_FN_MODULUS;
    reject_once = 1;
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(gsm_mo_sms_adapter_poll(&a) >= 0);
    assert(a.pending.pending);
    publish_delivery();
    assert(gsm_mo_sms_adapter_poll(&a) >= 0 && !a.pending.pending);
    assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_CIPHER_COMPLETE);

    /* Plain UI frame (the observed leg-4 air: 01 03 01 2B...), not CIPHER
     * COMPLETE: RR it, do not advance cipher. */
    blank(f); f[0] = 0x01u; f[1] = 0x03u; f[2] = 0x01u;
    e = ul(seq++, (a.cipher_block_fn + 67) % GSM_UA_FN_MODULUS, 0, GSM_UL_LAPDM_UI, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_RR_DELIVERY);
    assert(a.pending.pending && !memcmp(a.pending.l2, (const uint8_t[]){3, 0x21, 1}, 3));
    assert(!a.cipher_complete_seen && !a.cipher_rr_ready);
    deliver(&a);
    assert(a.state == GSM_MO_SMS_ADAPTER_WAIT_SAPI3_SABM);

    /* A real CIPHER COMPLETE still advances the cipher bookkeeping. */
    reset_fixture();
    assert(gsm_mo_sms_adapter_init_config(
        &a, &(GsmMoSmsConfig){GSM_MO_SMS_OUTCOME_SUCCESS, 0}));
    assert(gsm_mo_sms_adapter_arm(&a));
    service_sabm(f);
    e = ev(seq++, COBBA_RF_P1_RACH, 100); e.decoded = 1; assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_AGCH, 150); assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ev(seq++, COBBA_RF_P1_ASSIGNMENT, 200); assert(gsm_mo_sms_adapter_service_event(&a, &e));
    e = ul(seq++, fn, 0, GSM_UL_LAPDM_SABM, f); assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(gsm_ua_next_sdcch8_block(fn, &expected));
    e = ev(seq++, COBBA_RF_P1_UA, expected);
    e.delivery_fn = (expected + 3u) % GSM_UA_FN_MODULUS;
    reject_once = 1;
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(gsm_mo_sms_adapter_poll(&a) >= 0);
    publish_delivery();
    assert(gsm_mo_sms_adapter_poll(&a) >= 0 && !a.pending.pending);
    cmc(f);
    e = ul(seq++, (a.cipher_block_fn + 67) % GSM_UA_FN_MODULUS, 0, GSM_UL_LAPDM_I, f);
    assert(gsm_mo_sms_adapter_service_event(&a, &e));
    assert(a.cipher_complete_seen && a.state == GSM_MO_SMS_ADAPTER_WAIT_RR_DELIVERY);
}

int main(void)
{
    GsmMoSmsAdapter a;
    a.rf = &g_test_rf_state;

    reset_fixture();
    cursor_replay_checks();
    native_ua_is_observer_only();
    queued_ua_cursor_regression();
    assignment_evidence();
    classmark_negotiation();
    baselines = 0;
    assert(gsm_mo_sms_adapter_init_config(
        &a, &(GsmMoSmsConfig){GSM_MO_SMS_OUTCOME_RP_ERROR, 0x15u}));
    assert(a.sms.outcome == GSM_MO_SMS_OUTCOME_RP_ERROR && a.sms.rp_error_cause == 0x15u);
    assert(gsm_mo_sms_adapter_init(&a)); assert(gsm_mo_sms_adapter_arm(&a));
    assert(baselines == 1);
    assert(gsm_mo_sms_adapter_init_config(&a, &(GsmMoSmsConfig){GSM_MO_SMS_OUTCOME_SUCCESS, 0}));
    assert(!gsm_mo_sms_adapter_init_config(&a, &(GsmMoSmsConfig){(enum gsm_mo_sms_outcome)2, 0}));
    assert(gsm_mo_sms_adapter_arm(&a));

    run_transaction(GSM_MO_SMS_OUTCOME_SUCCESS, 0, 0);
    run_transaction(GSM_MO_SMS_OUTCOME_RP_ERROR, 0, 0);
    run_transaction(GSM_MO_SMS_OUTCOME_SUCCESS, 1, 0);
    run_transaction(GSM_MO_SMS_OUTCOME_RP_ERROR, 1, 0);
    run_transaction_kind(GSM_MO_SMS_OUTCOME_SUCCESS,1,0,1);
    run_transaction_kind(GSM_MO_SMS_OUTCOME_RP_ERROR,1,0,1);
    for (unsigned mode=1u;mode<=17u;++mode)
        run_transaction(GSM_MO_SMS_OUTCOME_SUCCESS,1,mode);
    unciphered_i_frame_gets_rr();
    puts("gsm mo sms adapter: ok");
    return 0;
}
