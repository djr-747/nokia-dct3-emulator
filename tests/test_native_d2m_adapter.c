#include "harness/scenarios/gsm_call_adapter.h"
#include "mad2/cobba.h"
#include "gsm/l2/gsm_ua.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static CobbaRfState g_test_rf_state;
static int queue_enabled = 1;
static unsigned queue_count;

int cobba_rf_bts_queue_page(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, int bts_on, int bts_locked, uint32_t bts_phase_qs, const char *imsi)
{
    (void)bts; (void)radio; (void)handset; (void)bts_on; (void)bts_locked; (void)bts_phase_qs; return imsi && strcmp(imsi, "123456789") == 0;
}

int cobba_rf_bts_queue_sdcch_dl(CobbaRfOwner *o, const CobbaRfSdcchDlRequest *request)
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
    if (!request || !queue_enabled)
        return 0;
    ++queue_count;
    return 1;
}

/* Chained-FACCH doubles: seam absent in this fixture (drop behavior). */
int cobba_rf_bts_queue_facch_dl_chained(CobbaRfOwner *o,
                                        const CobbaRfFacchDlRequest *request)
{
    (void)o; (void)request;
    return 0;
}

int cobba_rf_bts_facch_dl_staged_block_fn(CobbaRfOwner *o, uint32_t *block_fn)
{
    (void)o; (void)block_fn;
    return 0;
}

/* Explicit absent-RF doubles for the consolidated seams (RACH
 * ledger/schedule, P1 stream/generation). This observer fixture never
 * reaches them; each reports the old missing-seam outcome loudly instead
 * of failing silent. */
void cobba_rf_rach_ledger(CobbaRfOwner *o, GsmBtsRach *out)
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
    fprintf(stderr, "[test-double] cobba_rf_rach_ledger: absent-RF stub\n");
    if (out)
        memset(out, 0, sizeof *out);
}

uint64_t cobba_rf_rach_scheduled_qs(GsmBtsState *bts, uint32_t bts_phase_qs)
{
    (void)bts; (void)bts_phase_qs;
    fprintf(stderr, "[test-double] cobba_rf_rach_scheduled_qs: absent-RF stub\n");
    return 0u;
}

uint64_t cobba_rf_p1_generation(CobbaRadio *radio)
{
    (void)radio;
    fprintf(stderr, "[test-double] cobba_rf_p1_generation: absent-RF stub\n");
    return 0u;
}

int cobba_rf_p1_stream_pop(CobbaRfOwner *o, CobbaRfP1Event *out)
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
    int bts_locked = *o->bts_locked;
    (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg; (void)bts_locked; (void)out;
    fprintf(stderr, "[test-double] cobba_rf_p1_stream_pop: absent-RF stub\n");
    return 0;
}

typedef struct {
    GsmCallP1Evidence e[8];
    unsigned n;
    unsigned i;
} Q;

static int next(void *opaque, GsmCallP1Evidence *out)
{
    Q *q = opaque;
    if (!q || q->i == q->n)
        return 0;
    *out = q->e[q->i++];
    return 1;
}

static GsmCallP1Evidence ev(GsmCallP1EvidenceType type, uint64_t seq)
{
    GsmCallP1Evidence e;
    memset(&e, 0, sizeof e);
    e.type = type;
    e.sequence = seq;
    e.valid = 1;
    return e;
}

static void identity(GsmCallP1Evidence *e)
{
    e->assignment_valid = e->config_valid = e->native_config_valid = 1;
    e->arfcn_valid = e->bsic_valid = e->channel_type_valid = 1;
    e->tn_valid = e->subslot_valid = e->tsc_valid = 1;
    e->assignment_generation = 7;
    e->config_epoch = 11;
    e->native_config_epoch = 13;
    e->arfcn = 1;
    e->bsic = 5;
    e->channel_type = 8;
    e->tn = 1;
    e->subslot = 0;
    e->tsc = 5;
}

static void setup_chain(GsmCallP1Adapter *a, Q *q)
{
    static const uint8_t sabm_l2[GSM_MT_CALL_FRAME_BYTES] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
        0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B
    };
    GsmCallP1Evidence e;

    gsm_call_p1_init(a, next, q);
    assert(gsm_call_p1_provision(a, "123456789"));
    e = ev(GSM_CALL_P1_EVIDENCE_PAGE, 1); q->e[q->n++] = e;
    e = ev(GSM_CALL_P1_EVIDENCE_RACH, 2); q->e[q->n++] = e;
    e = ev(GSM_CALL_P1_EVIDENCE_AGCH, 3); q->e[q->n++] = e;
    e = ev(GSM_CALL_P1_EVIDENCE_ASSIGNMENT, 4);
    identity(&e); q->e[q->n++] = e;
    e = ev(GSM_CALL_P1_EVIDENCE_UL, 5);
    identity(&e); e.block_fn = 7717; e.ul.meta.block_fn = 7717;
    e.ul.meta.cfg_epoch = 7; e.ul.meta.source_seq = 100 + e.block_fn;
    e.ul.meta.arfcn = 1; e.ul.meta.bsic = 5; e.ul.meta.tn = 1;
    e.ul.meta.subslot = 0; e.ul.meta.tsc = 5;
    e.ul.decode_result = GSM_UL_DECODE_OK;
    e.ul.lapdm.kind = GSM_UL_LAPDM_SABM; e.ul.lapdm.sapi = 0;
    memcpy(e.ul.l2, sabm_l2, sizeof sabm_l2); q->e[q->n++] = e;
    e = ev(GSM_CALL_P1_EVIDENCE_UA, 6);
    identity(&e); e.block_fn = 7752; q->e[q->n++] = e;
    assert(gsm_call_p1_service(a, 5) == 4);
    assert(a->call.stage == GSM_CALL_SETUP && a->sabm_seen &&
           !a->bts_ua_seen && !a->native_ua_seen);
}

static NativeD2mReport valid_report(uint64_t sequence)
{
    static const uint8_t sabm_l2[GSM_MT_CALL_FRAME_BYTES] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
        0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B
    };
    NativeD2mReport r;
    uint8_t ua[GSM_MT_CALL_FRAME_BYTES];

    memset(&r, 0, sizeof r);
    assert(gsm_ua_build_from_sabm(sabm_l2, ua));
    r.sequence = sequence; r.head_advanced = 1; r.head_before = 20;
    r.head_after = 21; r.op = 0x80; r.len = 33;
    r.assignment_generation = 7; r.config_epoch = 11;
    r.native_config_epoch = 13;
    r.assignment_valid = r.config_valid = r.native_config_valid = 1;
    r.arfcn = 1; r.bsic = 5; r.channel_type = 8; r.tn = 1;
    r.subslot = 0; r.tsc = 5;
    r.arfcn_valid = r.bsic_valid = r.channel_type_valid = 1;
    r.tn_valid = r.subslot_valid = r.tsc_valid = 1;
    r.fn = 7755; r.fn_valid = 1;
    memset(r.body, GSM_MT_CALL_FILL, sizeof r.body);
    r.body[0] = 0x80; r.body[1] = 5;
    r.body[3] = 0; r.body[4] = 0x1E; r.body[5] = 0x4B;
    r.body[6] = 0; r.body[7] = 1;
    memcpy(r.body + 10, ua, sizeof ua);
    return r;
}

int main(void)
{
    GsmCallP1Adapter a;
    a.rf = &g_test_rf_state;
    Q q;
    NativeD2mReport r;
    unsigned source_before;

    memset(&q, 0, sizeof q); queue_count = 0; queue_enabled = 1;
    setup_chain(&a, &q);

    /* The observer marker must describe an actual MCU-head movement. */
    r = valid_report(1);
    r.head_before = r.head_after = 20;
    assert(gsm_call_p1_service_native(&a, &r) == 0);
    assert(a.native_last_sequence == 1 && !a.native_ua_seen);

    /* Canonical native body is the echoed 23-byte UA.  The historical empty
     * 01 73 01 vector must remain rejected in this paging context. */
    r = valid_report(2);
    memset(r.body + 10, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    r.body[10] = 0x01; r.body[11] = 0x73; r.body[12] = 0x01;
    assert(gsm_call_p1_service_native(&a, &r) == 0);
    assert(a.native_last_sequence == 2 && !a.native_ua_seen &&
           a.call.stage == GSM_CALL_SETUP && queue_count == 0);

    r = valid_report(3);
    assert(gsm_call_p1_service_native(&a, &r) == 1);
    assert(a.native_ua_pending && !a.native_ua_seen &&
           a.call.stage == GSM_CALL_SETUP && queue_count == 0);
    assert(gsm_call_p1_service(&a, 1) == 1);
    assert(a.bts_ua_seen && a.native_ua_seen &&
           a.call.stage == GSM_CALL_ALERTING && queue_count == 1 &&
           a.mt_call.state == GSM_MT_CALL_WAIT_CONFIRMED);
    source_before = (unsigned)a.native_last_sequence;

    /* Every later/newer observer record is consumed by the high-water cursor;
     * duplicates and older reports cannot replay the one-shot receipt. */
    r = valid_report(3); assert(gsm_call_p1_service_native(&a, &r) == 0);
    r = valid_report(2); assert(gsm_call_p1_service_native(&a, &r) == 0);
    r = valid_report(4);
    memset(r.body + 10, GSM_MT_CALL_FILL, GSM_MT_CALL_FRAME_BYTES);
    r.body[10] = 1; r.body[11] = 0x73; r.body[12] = 1;
    assert(gsm_call_p1_service_native(&a, &r) == 0);
    assert(a.native_last_sequence == 4 && a.native_ua_seen &&
           a.call.stage == GSM_CALL_ALERTING && queue_count == 1);

    r = valid_report(5); r.assignment_generation = 99;
    assert(gsm_call_p1_service_native(&a, &r) == 0);
    assert(a.native_last_sequence == 5 && source_before == 3 && queue_count == 1);

    /* A later traffic assignment is accepted only after the paging link is
     * staged.  This protocol-only adapter fixture records BTS provenance;
     * radio assignment activation belongs to the physical BTS path. */
    {
        GsmCallP1Evidence traffic = ev(GSM_CALL_P1_EVIDENCE_ASSIGNMENT, 7u);
        identity(&traffic);
        traffic.assignment_generation = 8u;
        traffic.native_config_epoch = 14u;
        traffic.channel_type = 1u;
        /* The RR1 uplink that opens the assignment window is outside this
         * native-observer fixture; represent that already-admitted state so
         * this assertion isolates assignment publication itself. */
        a.mt_call.state = GSM_MT_CALL_WAIT_ASSIGNMENT;
        q.e[q.n++] = traffic;
        assert(gsm_call_p1_service(&a, 1u) == 1);
        assert(a.assigned && a.assignment_valid && a.config_valid &&
               a.assignment_generation == 8u && a.config_epoch == 11u &&
               a.native_config_epoch == 0u && a.arfcn == 1u &&
               a.bsic == 5u && a.channel_type == 1u && a.tn == 1u &&
               a.subslot == 0u && a.tsc == 5u);
    }

    puts("native_d2m adapter: exact echoed UA + empty/stale/duplicate fail-closed PASS");
    return 0;
}
