#include "harness/scenarios/gsm_mo_call_adapter.h"
#include "gsm/l2/gsm_ua.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static int queue_ok = 1;
static int sdcch_clock_guard;
static unsigned queue_count;
static unsigned facch_queue_attempts;
static unsigned baseline_count;
static GsmBtsSdcchDl sdcch_ledger;
static GsmBtsFacchDl facch_ledger;
static GsmBtsSacchDl sacch_ledger;
static CobbaRfNativeChannelState native_state;
static GsmBtsRxAssignment assignment_state;
static CobbaRfSdcchDlRequest last_sdcch;
static CobbaRfFacchDlRequest last_facch;
static GsmBtsCodecFrame codec_ledger;
static unsigned mo_disc_gate_calls;
static GsmBtsFacchDl mo_disc_gate_observed;

static int queue_clock_allows(const CobbaRfOwner *o, uint32_t fn)
{
    uint32_t now, ahead;
    if (!sdcch_clock_guard) return 1;
    now = (uint32_t)(((o->bts->clock.qs + *o->bts_phase_qs) /
                     (unsigned)o->radio->acquisition.rpf) % GSM_UA_FN_MODULUS);
    ahead = (fn + GSM_UA_FN_MODULUS - now) % GSM_UA_FN_MODULUS;
    return ahead && ahead < GSM_UA_FN_MODULUS / 2u;
}

/* This is the cookie copied from the physically delivered P39 target stamp.
 * The adapter test replays its P1 projection; it must not invent a fresh
 * source/transaction identity at the protocol boundary. */
static const CobbaRfTxTargetStamp physical_target = {
    .valid = 1u, .channel_type = 1u, .tn = 1u, .subslot = 0u, .tsc = 5u,
    .bsic = 5u, .logical_channel = 0xc1u, .arfcn = 1u,
    .serving_generation = 7u, .serving_config_epoch = 11u,
    .native_config_epoch = 14u, .source_seq = 0x42u,
    .transaction_seq = 0x42u
};
/* Allocated by the physical P39 target seam; it must differ from the
 * serving generation carried by the assignment cookie. */
enum { PHYSICAL_TARGET_GENERATION = 8u };
static unsigned target_promote_calls;

int cobba_rf_bts_rx_assignment_promote_target(CobbaRfOwner *o, const CobbaRfTxTargetStamp *cookie, uint32_t target_generation)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    (void)bts; (void)radio; (void)handset; (void)obs;
    if (!cookie || !cookie->valid || target_generation != PHYSICAL_TARGET_GENERATION ||
        memcmp(cookie, &physical_target, sizeof *cookie))
        return 0;
    ++target_promote_calls;
    return 1;
}

/* Receiver retire at RELEASED (MT/SMS-leg parity): the BTS must stop
 * owning the dead dedicated tuple so the handset can re-camp. */
static unsigned rx_clear_calls;
void cobba_rf_bts_rx_assignment_clear(CobbaRfOwner *o)
{
    (void)o; ++rx_clear_calls;
}

int rf_mo_channel_release_admit(GsmBtsState *bts,
                                const GsmBtsFacchDl *observed)
{
    (void)bts;
    ++mo_disc_gate_calls;
    if (!observed)
        return 0;
    mo_disc_gate_observed = *observed;
    return observed->delivered && observed->history_valid &&
           observed->source == COBBA_RF_FACCH_DL_SOURCE_CALL &&
           observed->source_seq != 0u && observed->cfg_epoch == 11u &&
           observed->assignment_generation == 8u &&
           observed->native_config_epoch == 14u &&
           observed->provenance == GSM_BTS_MO_CHANNEL_RELEASE_PROVENANCE &&
           observed->block_fn == last_facch.block_fn &&
           observed->delivery_fn == last_facch.block_fn + 7u &&
           observed->l2[0] == 0x03u && observed->l2[2] == 0x0du &&
           observed->l2[3] == 0x06u && observed->l2[4] == 0x0du &&
           observed->l2[5] == 0x00u;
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
    int bts_locked = *o->bts_locked; (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg; (void)bts_locked; ++baseline_count; }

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
    if (!r || !queue_ok || !queue_clock_allows(o, r->block_fn)) return 0;
    last_sdcch = *r; ++queue_count; return 1;
}
int cobba_rf_bts_queue_facch_dl(CobbaRfOwner *o, const CobbaRfFacchDlRequest *r)
{
    ++facch_queue_attempts;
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
    if (!r || !queue_ok || facch_ledger.pending || facch_ledger.air_pending ||
        !queue_clock_allows(o, r->block_fn))
        return 0;
    last_facch = *r; ++queue_count; return 1;
}
int cobba_rf_facch_dl_candidate(uint32_t uplink_fn, unsigned ordinal,
                                uint32_t *block_fn)
{
    if (!block_fn || uplink_fn >= GSM_UA_FN_MODULUS || ordinal >= 40u) return 0;
    *block_fn = (uplink_fn + 11u + ordinal) % GSM_UA_FN_MODULUS; return 1;
}
int cobba_rf_facch_dl_delivery_fn(uint32_t block_fn, uint32_t *delivery_fn)
{
    if (!delivery_fn || block_fn >= GSM_UA_FN_MODULUS) return 0;
    *delivery_fn = (block_fn + 7u) % GSM_UA_FN_MODULUS; return 1;
}
/* Test-local clean-span predicate mirroring the BTS geometry: an 8-burst
 * span starting at block_fn is clean iff it crosses neither the SACCH
 * (FN%26==12) nor the idle (FN%26==25) frame. */
int cobba_rf_facch_dl_span_clean(uint32_t block_fn)
{
    unsigned o = 0u;
    if (block_fn >= GSM_UA_FN_MODULUS) return 0;
    for (unsigned b = 0u; b < 8u; ++b) {
        while (((block_fn + o) % 26u) == 12u ||
               ((block_fn + o) % 26u) == 25u)
            ++o;
        if (b == 7u) return o == 7u;
        ++o;
    }
    return 0;
}
/* Test-local H1-stall predicate mirroring the BTS geometry: an 8-burst
 * span is clean iff none of its burst FNs hits (sabm_fn+20)%26. */
int cobba_rf_facch_dl_rxgate_clean(uint32_t block_fn, uint32_t sabm_fn)
{
    unsigned o = 0u;
    uint32_t sph;
    if (block_fn >= GSM_UA_FN_MODULUS) return 0;
    if (!sabm_fn) return 1;
    sph = (sabm_fn + 20u) % 26u;
    for (unsigned b = 0u; b < 8u; ++b) {
        while (((block_fn + o) % 26u) == 12u ||
               ((block_fn + o) % 26u) == 25u)
            ++o;
        if ((block_fn + o) % 26u == sph) return 0;
        ++o;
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
    uint32_t *lcg = o->lcg; (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg; if (out) *out = sdcch_ledger; }
void cobba_rf_facch_dl_ledger(CobbaRfOwner *o, GsmBtsFacchDl *out)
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
    uint32_t *lcg = o->lcg; (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg; if (out) *out = facch_ledger; }
const GsmBtsSacchDl *cobba_rf_sacch_dl_ledger(CobbaRfOwner *o, GsmBtsSacchDl *out)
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
    int bts_locked = *o->bts_locked; (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg; (void)bts_locked; if (out) *out = sacch_ledger;
    return &sacch_ledger;
}
void cobba_rf_native_channel_state(CobbaRadio *radio, CobbaRfNativeChannelState *out)
{ (void)radio; if (out) *out = native_state; }
int cobba_rf_bts_rx_assignment_state(CobbaRfOwner *o, GsmBtsRxAssignment *out)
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
    uint32_t *lcg = o->lcg; (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg; if (out) *out = assignment_state; return assignment_state.valid ? 1 : 0; }
void cobba_rf_codec_frame_ledger(CobbaRfOwner *o, GsmBtsCodecFrame *out)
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
    uint32_t *lcg = o->lcg; (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg; if (out) *out = codec_ledger; }
void cobba_rf_tchfill_enable(CobbaRfOwner *o, unsigned tsc) {
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg; (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg; (void)tsc; }
void cobba_rf_tchfill_disable(CobbaRadio *radio) { (void)radio; }

static CobbaRfP1Event base(CobbaRfP1EventType type, uint64_t seq)
{
    CobbaRfP1Event e;
    memset(&e, 0, sizeof e); e.type = type; e.sequence = seq; e.valid = 1; return e;
}
static void tuple(CobbaRfP1Event *e, uint32_t gen, uint32_t epoch,
                  uint32_t native, uint8_t channel)
{
    e->assignment_generation = gen; e->config_epoch = epoch;
    e->native_config_epoch = native; e->assignment_valid = e->config_valid = 1;
    e->native_config_valid = 1; e->arfcn = 1; e->bsic = 5;
    e->channel_type = channel; e->tn = 1; e->subslot = 0; e->tsc = 5;
    e->arfcn_valid = e->bsic_valid = e->channel_type_valid = 1;
    e->tn_valid = e->subslot_valid = e->tsc_valid = 1;
    if (channel == physical_target.channel_type) {
        e->target_generation = PHYSICAL_TARGET_GENERATION;
        e->source_seq = physical_target.source_seq;
        e->transaction_seq = physical_target.transaction_seq;
    }
}
static void sabm_l2(uint8_t *l2)
{
    static const uint8_t service[] = {
        0x01,0x3f,0x41,0x05,0x24,0x01,0x03,0x23,0x18,0x01,0x08,0x29,
        0x80,0x10,0x00,0x00,0x00,0x00,0x10,0x2b,0x2b,0x2b,0x2b
    };
    memcpy(l2, service, sizeof service);
}
static void traffic_sabm_l2(uint8_t *l2)
{
    memset(l2, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
    l2[0] = 1; l2[1] = 0x3f; l2[2] = 1;
}
static void cm_complete(uint8_t *l2)
{
    memset(l2, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
    l2[0] = 1; l2[1] = 0x20; l2[2] = 9; l2[3] = 6; l2[4] = 0x32;
}
static void setup_12345(uint8_t *l2)
{
    memset(l2, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
    l2[0] = 1; l2[1] = 0x22; l2[2] = 0x21; l2[3] = 0x93;
    l2[4] = 5; l2[5] = 0x5e; l2[6] = 4; l2[7] = 0x81;
    l2[8] = 0x21; l2[9] = 0x43; l2[10] = 0xf5;
}
static void rr_ack(uint8_t *l2, unsigned nr)
{
    memset(l2, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
    l2[0] = 0x03u; /* stock mobile SAPI-0 RR address */
    l2[1] = (uint8_t)(1u | ((nr & 7u) << 5)); l2[2] = 1;
}
static void assignment_complete(uint8_t *l2)
{
    memset(l2, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
    l2[0] = 1; l2[1] = 0; l2[2] = 0x0d; l2[3] = 6; l2[4] = 0x29; l2[5] = 0;
}
static void connect_ack(uint8_t *l2)
{
    memset(l2, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
    l2[0] = 1; l2[1] = 0x22; l2[2] = 9; l2[3] = 0x93; l2[4] = 0x0f;
}
static void release_frame(uint8_t *l2, uint8_t control)
{
    memset(l2, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
    l2[0] = 1; l2[1] = control; l2[2] = 9; l2[3] = 0x93; l2[4] = 0x2d;
}
/* Handset CC DISCONNECT, cause 16 (normal): 5-octet L3 info.  The control
 * octet carries N(S)/N(R)/P for the held-link clearing checks below. */
static void disconnect_frame(uint8_t *l2, uint8_t control)
{
    memset(l2, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
    l2[0] = 1; l2[1] = control; l2[2] = 0x15; l2[3] = 0x93;
    l2[4] = 0x65; l2[5] = 0x02; l2[6] = 0xe0; l2[7] = 0x90;
}
static CobbaRfP1Event ul_event(uint64_t seq, uint32_t gen, uint32_t epoch,
                               uint32_t native, uint8_t channel, uint32_t fn,
                               enum gsm_ul_lapdm_kind kind, const uint8_t *l2)
{
    CobbaRfP1Event e = base(COBBA_RF_P1_UL_BLOCK, seq);
    tuple(&e, gen, epoch, native, channel); e.block_fn = fn;
    e.ul.meta.block_fn = fn; e.ul.meta.cfg_epoch = gen;
    e.ul.meta.source_seq = e.source_seq ? e.source_seq : seq + 100u;
    e.ul.meta.arfcn = 1; e.ul.meta.bsic = 5; e.ul.meta.tn = 1;
    e.ul.meta.subslot = 0; e.ul.meta.tsc = 5; e.ul.decode_result = GSM_UL_DECODE_OK;
    e.ul.lapdm.kind = kind; e.ul.lapdm.sapi = 0; e.ul.lapdm.info_len = GSM_MO_CALL_FRAME_BYTES;
    memcpy(e.ul.l2, l2, GSM_MO_CALL_FRAME_BYTES); return e;
}
static NativeD2mReport native_ua(uint64_t seq, uint32_t fn, uint32_t gen,
                                 uint32_t epoch, uint32_t native,
                                 uint8_t channel, int traffic)
{
    NativeD2mReport r; uint8_t sabm[GSM_MO_CALL_FRAME_BYTES], ua[GSM_MO_CALL_FRAME_BYTES];
    memset(&r, 0, sizeof r); r.sequence = seq; r.head_advanced = 1;
    r.head_before = 10; r.head_after = 11; r.op = 0x80; r.len = 33;
    r.assignment_generation = gen; r.config_epoch = epoch; r.native_config_epoch = native;
    r.assignment_valid = r.config_valid = r.native_config_valid = 1;
    r.arfcn = 1; r.bsic = 5; r.channel_type = channel; r.tn = 1;
    r.subslot = 0; r.tsc = 5; r.arfcn_valid = r.bsic_valid = r.channel_type_valid = 1;
    r.tn_valid = r.subslot_valid = r.tsc_valid = 1; r.fn = fn; r.fn_valid = 1;
    memset(r.body, GSM_MO_CALL_FILL, sizeof r.body); r.body[0] = traffic ? 0xb0 : 0x80;
    r.body[1] = 5; r.body[3] = (uint8_t)(fn >> 16); r.body[4] = (uint8_t)(fn >> 8);
    r.body[5] = (uint8_t)fn; r.body[6] = 0; r.body[7] = 1;
    if (traffic) traffic_sabm_l2(sabm); else sabm_l2(sabm);
    assert(gsm_ua_build_from_sabm(sabm, ua)); memcpy(r.body + 10, ua, sizeof ua); return r;
}
static void deliver_sdcch(unsigned delivered)
{
    memset(&sdcch_ledger, 0, sizeof sdcch_ledger); sdcch_ledger.delivered = delivered;
    sdcch_ledger.source_seq = last_sdcch.meta.source_seq; sdcch_ledger.block_fn = last_sdcch.block_fn;
    sdcch_ledger.cfg_epoch = last_sdcch.meta.cfg_epoch;
    sdcch_ledger.assignment_generation = last_sdcch.assignment_generation;
    sdcch_ledger.native_config_epoch = last_sdcch.native_config_epoch;
    sdcch_ledger.arfcn = last_sdcch.meta.arfcn; sdcch_ledger.bsic = last_sdcch.meta.bsic;
    sdcch_ledger.tn = last_sdcch.meta.tn; sdcch_ledger.subslot = last_sdcch.meta.subslot;
    sdcch_ledger.tsc = last_sdcch.meta.tsc; sdcch_ledger.provenance = last_sdcch.provenance;
    memcpy(sdcch_ledger.l2, last_sdcch.l2, sizeof sdcch_ledger.l2);
}
static CobbaRfP1Event facch_delivery(uint64_t seq, uint32_t gen, uint32_t epoch,
                                     uint32_t native, uint32_t delivery_fn,
                                     int bad_epoch)
{
    CobbaRfP1Event e = base(COBBA_RF_P1_FACCH_DL, seq);
    tuple(&e, gen, epoch, bad_epoch ? native + 1u : native, 1);
    e.block_fn = last_facch.block_fn; e.delivery_fn = delivery_fn;
    e.ul.meta.block_fn = last_facch.meta.block_fn; e.ul.meta.cfg_epoch = last_facch.meta.cfg_epoch;
    e.ul.meta.source_seq = last_facch.meta.source_seq; e.ul.meta.arfcn = 1;
    e.ul.meta.bsic = 5; e.ul.meta.tn = 1; e.ul.meta.subslot = 0; e.ul.meta.tsc = 5;
    e.ul.decode_result = GSM_UL_DECODE_OK; memcpy(e.ul.l2, last_facch.l2, sizeof e.ul.l2); return e;
}
/* Same-timeslot FACCH delivery on the SDCCH tuple (no traffic assignment):
 * facch_delivery() above hardcodes the TCH tuple for the retuned bearer. */
static CobbaRfP1Event sdcch_facch_delivery(uint64_t seq, uint32_t gen, uint32_t epoch,
                                           uint32_t native, uint32_t delivery_fn)
{
    CobbaRfP1Event e = base(COBBA_RF_P1_FACCH_DL, seq);
    tuple(&e, gen, epoch, native, 8);
    e.block_fn = last_facch.block_fn; e.delivery_fn = delivery_fn;
    e.ul.meta.block_fn = last_facch.meta.block_fn; e.ul.meta.cfg_epoch = last_facch.meta.cfg_epoch;
    e.ul.meta.source_seq = last_facch.meta.source_seq; e.ul.meta.arfcn = 1;
    e.ul.meta.bsic = 5; e.ul.meta.tn = 1; e.ul.meta.subslot = 0; e.ul.meta.tsc = 5;
    e.ul.decode_result = GSM_UL_DECODE_OK; memcpy(e.ul.l2, last_facch.l2, sizeof e.ul.l2); return e;
}

#include "test_gsm_mo_call_observer_invariance.h"

static void test_pre_answer_network_clear(void);
static void test_pre_answer_handset_clear(void);

#include "test_gsm_mo_call_retry_clock.h"
#include "test_gsm_mo_call_answer_order.h"
#include "test_gsm_mo_call_connect_repost.h"
#include "test_gsm_mo_call_release_timer.h"
#include "test_gsm_mo_call_cc_timer.h"

int main(void)
{
    GsmMoCallP1Adapter a; CobbaRfP1Event e; NativeD2mReport n;
    a.rf = &g_test_rf_state;
    uint8_t l2[GSM_MO_CALL_FRAME_BYTES]; uint32_t expected, retry_expected, retry_fn; unsigned seq = 1;
    CobbaRfSdcchDlRequest old_sdcch;
    memset(&sdcch_ledger, 0, sizeof sdcch_ledger); memset(&facch_ledger, 0, sizeof facch_ledger);
    memset(&sacch_ledger, 0, sizeof sacch_ledger); memset(&native_state, 0, sizeof native_state);
    memset(&assignment_state, 0, sizeof assignment_state); memset(&codec_ledger, 0, sizeof codec_ledger);
    queue_ok = 1; queue_count = 0; baseline_count = 0;
    target_promote_calls = 0u;
    mo_disc_gate_calls = 0u;
    gsm_mo_call_p1_init(&a, 650); assert(gsm_mo_call_p1_arm(&a) == 1 && baseline_count == 1);
    assert(gsm_mo_call_p1_arm(&a) == 0);

    /* The native observer is drained before P1.  Retain the exact UA report
     * once; its cursor must advance once and replay only after the full join. */
    n = native_ua(1, 7755, 7, 11, 13, 8, 0);
    /* A plausible tuple with an RR payload is not a native UA candidate;
     * consuming it must leave the slot free for the later true UA. */
    memset(n.body + 10u, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
    n.body[10] = 0x03u; n.body[11] = 0x03u; n.body[12] = 0x01u;
    assert(gsm_mo_call_p1_service_native(&a, &n) == 0);
    assert(a.native_last_sequence == 1 && !a.native_ua_pending);
    n = native_ua(2, 7755, 7, 11, 13, 8, 0);
    assert(gsm_mo_call_p1_service_native(&a, &n) == 1);
    assert(a.native_ua_pending && a.native_ua_pending_report.pending &&
           a.native_last_sequence == 2 && !a.native_ua_seen);
    /* Replaying the same observer record cannot advance or duplicate the
     * retained candidate. */
    assert(gsm_mo_call_p1_service_native(&a, &n) == 0 &&
           a.native_last_sequence == 2 && a.native_ua_pending);

    e = base(COBBA_RF_P1_RACH, seq++); e.decoded = 1; e.block_fn = 7000; assert(gsm_mo_call_p1_service_event(&a, &e));
    /* AGCH is a normalized physical marker: the real P1 producer leaves
     * decoded=0 (the assignment event carries the validated IA tuple). */
    e = base(COBBA_RF_P1_AGCH, seq++); e.decoded = 0; assert(gsm_mo_call_p1_service_event(&a, &e));
    e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e, 7, 11, 13, 8); assert(gsm_mo_call_p1_service_event(&a, &e));
    sabm_l2(l2); e = ul_event(seq++, 7, 11, 13, 8, 27862, GSM_UL_LAPDM_SABM, l2); assert(gsm_mo_call_p1_service_event(&a, &e));
    /* H121 real producer anchor: SABM FN 27862, BTS UA FN 27897.  P1's BTS
     * UA is the final join key.  Force queue backpressure at the
     * promotion boundary, then retry without consuming the native cursor. */
    assert(gsm_ua_next_sdcch8_block(27862, &expected) && expected == 27897);
    e = base(COBBA_RF_P1_UA, seq++); tuple(&e, 7, 11, 13, 8); e.block_fn = expected;
    queue_ok = 0;
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(a.call.state == GSM_MO_CALL_WAIT_CIPHER_COMMAND && !a.pending.pending &&
           a.native_last_sequence == 2 && !a.native_ua_pending &&
           a.sabm_block_fn == 27862 && a.bts_ua_block_fn == 27897 && a.retry_valid);
    queue_ok = 1; e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1; assert(gsm_mo_call_p1_service_event(&a, &e) == 0);
    assert(a.call.state == GSM_MO_CALL_WAIT_CIPHER_COMMAND && a.pending.pending &&
           last_sdcch.block_fn == 27948 && last_sdcch.block_fn != a.bts_ua_block_fn);
    /* The default network cipher is A5/0; the algorithm octet is zero. */
    assert(last_sdcch.l2[4] == 0x35 && last_sdcch.l2[5] == 0);

    /* The handset's early RR/F=0 contention acknowledgement is harmless and
     * cannot bypass the still-undelivered Ciphering Command. */
    rr_ack(l2, 0); l2[0] = 0x01u; l2[1] = 0x03u;
    e = ul_event(seq++, 7, 11, 13, 8, 7790, GSM_UL_LAPDM_RR, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
           a.call.state == GSM_MO_CALL_WAIT_CIPHER_COMMAND && a.pending.pending);
    deliver_sdcch(1); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_CIPHER_COMPLETE && !a.pending.pending);
    cm_complete(l2); e = ul_event(seq++, 7, 11, 13, 8, 7790, GSM_UL_LAPDM_I, l2); assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(a.call.state == GSM_MO_CALL_WAIT_CIPHER_COMPLETE && a.pending.pending && a.rr_result_pending);
    /* A repeated CM Complete while the RR acknowledgement is still on air
     * is harmless and must not enqueue a second response, including a T200
     * retry with P/F set. */
    l2[1] = 0x30u;
    e = ul_event(seq++, 7, 11, 13, 8, 7841, GSM_UL_LAPDM_I, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 1 && a.pending.pending &&
           a.call.state == GSM_MO_CALL_WAIT_CIPHER_COMPLETE);
    deliver_sdcch(2); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 && !a.pending.pending &&
           a.call.state == GSM_MO_CALL_WAIT_SETUP && !a.rr_result_pending);
    setup_12345(l2); e = ul_event(seq++, 7, 11, 13, 8, 7830, GSM_UL_LAPDM_I, l2); assert(gsm_mo_call_p1_service_event(&a, &e)); assert(a.call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK && a.pending.pending); assert(!strcmp(a.call.called_number, "12345")); assert(last_sdcch.l2[3] == 0x13 && last_sdcch.l2[4] == 2);
    deliver_sdcch(3); rr_ack(l2, 2); e = ul_event(seq++, 7, 11, 13, 8, 7870, GSM_UL_LAPDM_RR, l2); assert(gsm_mo_call_p1_service_event(&a, &e)); assert(a.call.state == GSM_MO_CALL_WAIT_ALERTING_DWELL && a.pending.pending);
    deliver_sdcch(4); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1; assert(gsm_mo_call_p1_service_event(&a, &e) == 0); assert(a.alerting_delivered && a.call.state == GSM_MO_CALL_WAIT_ALERTING_DWELL && a.assignment_result_pending && a.pending.pending);
    assert(((a.assignment_block_fn + GSM_UA_FN_MODULUS - a.alerting_delivery_fn) % GSM_UA_FN_MODULUS) >= 650u); assert(a.dwell_target_fn == (a.alerting_delivery_fn + 650u) % GSM_UA_FN_MODULUS);
    deliver_sdcch(5);
    /* The physical assignment ledger can complete between observer events.
     * The live-peer poll calls this housekeeping seam without consuming P1. */
    assert(gsm_mo_call_p1_service_tick(&a) == 1 &&
           a.assignment_delivered &&
           !a.assignment_result_pending && !a.pending.pending &&
           a.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT);
    old_sdcch = last_sdcch;

    /* A native traffic UA may also arrive before the P1 assignment.  It is
     * latched by observer sequence, then promoted only after assignment,
     * exact traffic SABM, and BTS FACCH-UA all join. */
    n = native_ua(3, 9015, 7, 11, 14, 1, 1);
    memset(n.body + 10u, GSM_MO_CALL_FILL, GSM_MO_CALL_FRAME_BYTES);
    n.body[10] = 0x03u; n.body[11] = 0x03u; n.body[12] = 0x01u;
    assert(gsm_mo_call_p1_service_native(&a, &n) == 0);
    assert(!a.traffic_native_ua_pending && a.native_last_sequence == 3);
    n = native_ua(4, 9015, 7, 11, 14, 1, 1);
    assert(gsm_mo_call_p1_service_native(&a, &n) == 1);
    assert(a.traffic_native_ua_pending && a.native_last_sequence == 4);
    e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e, 7, 11, 14, 1); assert(gsm_mo_call_p1_service_event(&a, &e)); assert(a.traffic_assigned && a.assignment_generation == 7 && a.native_config_epoch == 0 && a.tchfill_on);
    assert(a.traffic_native_ua_pending && !a.traffic_native_ua_seen);
    traffic_sabm_l2(l2); e = ul_event(seq++, 7, 11, 14, 1, 9000, GSM_UL_LAPDM_SABM, l2); assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(cobba_rf_facch_dl_candidate(9000, 0, &expected));
    /* The first UA is lost in the physical P27 capture.  A later decoded
     * SABM retransmission must pair with its own completed BTS UA; a stale
     * first-anchor UA arriving after the retry UA paired is a duplicate and
     * stays rejected.  (The reverse order — first-anchor UA still in flight
     * when the retry rebinds — is the double-SABM wedge case below.) */
    for (retry_fn = 9008; retry_fn < 9100; ++retry_fn)
        if (cobba_rf_facch_dl_candidate(retry_fn, 0, &retry_expected)) break;
    assert(retry_fn < 9100 && retry_expected != expected);
    e = ul_event(seq++, 7, 11, 14, 1, retry_fn, GSM_UL_LAPDM_SABM, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e) && a.traffic_sabm_block_fn == retry_fn);
    assert(a.traffic_sabm_retry_seen && a.traffic_sabm_first_block_fn == 9000u);
    e = base(COBBA_RF_P1_UA, seq++); tuple(&e, 7, 11, 14, 1); e.block_fn = retry_expected;
    assert(gsm_mo_call_p1_service_event(&a, &e) && a.traffic_bts_ua_seen);
    e = base(COBBA_RF_P1_UA, seq++); tuple(&e, 7, 11, 14, 1); e.block_fn = expected;
    assert(!gsm_mo_call_p1_service_event(&a, &e) && a.traffic_bts_ua_seen);
    assert(a.traffic_native_ua_seen && !a.traffic_native_ua_pending && a.call.traffic_link_admitted);
    assert(a.call.target_stage == GSM_MO_CALL_TARGET_STAGE_UA &&
           a.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
           !a.pending.pending && !memcmp(&last_sdcch, &old_sdcch,
                                         sizeof old_sdcch));

    assignment_complete(l2); e = ul_event(seq++, 7, 11, 14, 1, 9050, GSM_UL_LAPDM_I, l2);
    {
        GsmMoCallP1Adapter before = a;
        CobbaRfFacchDlRequest before_facch = last_facch;
        CobbaRfP1Event stale = e;
        unsigned before_queue = queue_count;
        stale.source_seq ^= 1u;
        stale.transaction_seq ^= 1u;
        assert(gsm_mo_call_p1_service_event(&a, &stale) == 0 &&
               a.last_sequence == stale.sequence &&
               !memcmp(&a.call, &before.call, sizeof a.call) &&
               !memcmp(&a.pending, &before.pending, sizeof a.pending) &&
               !memcmp(&last_facch, &before_facch, sizeof last_facch) &&
               queue_count == before_queue);
    }
    e = ul_event(seq++, 7, 11, 14, 1, 9050, GSM_UL_LAPDM_I, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(a.call.target_stage == GSM_MO_CALL_TARGET_STAGE_COMPLETE &&
           a.call.state == GSM_MO_CALL_WAIT_CONNECT_ACK && a.pending.pending);
    assert(target_promote_calls == 1u && a.assignment_generation ==
           PHYSICAL_TARGET_GENERATION);
    assert(last_facch.l2[3] == 0x13 && last_facch.l2[4] == 7);
    e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 99u, 1); assert(gsm_mo_call_p1_service_event(&a, &e) == 0);
    e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0); assert(gsm_mo_call_p1_service_event(&a, &e)); assert(a.connect_delivered && a.call.state == GSM_MO_CALL_WAIT_CONNECT_ACK);
    test_mo_cc_silence(&a);
    test_mo_connect_wait_clear_adapter(&a, &seq, &e);
    test_mo_connect_assignment_reposts(&a, &seq, &e);
    connect_ack(l2); e = ul_event(seq++, 8, 11, 14, 1, e.block_fn + 13u, GSM_UL_LAPDM_I, l2); assert(gsm_mo_call_p1_service_event(&a, &e)); assert(a.connect_ack_seen && !a.active && a.pending.pending && a.connect_rr_result_pending);
    assert(last_facch.l2[0] == 0x01 && last_facch.l2[1] == 0x41 && last_facch.l2[2] == 0x01);
    e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 99u, 1); assert(gsm_mo_call_p1_service_event(&a, &e) == 0 && !a.connect_rr_delivered && !a.active);
    e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
           a.connect_rr_delivered && a.active && !a.codec_valid &&
           a.call.state == GSM_MO_CALL_ACTIVE);
    /* The BTS serves the connected call without handset codec telemetry.
     * Stale voice evidence cannot satisfy the independent audio check. */
    codec_ledger.seq = 1; codec_ledger.serial_rx_enabled = 1;
    codec_ledger.assignment_generation = 7;
    e = base(COBBA_RF_P1_TRAFFIC_SVC, seq++); tuple(&e, 8, 11, 14, 1); e.valid = 0; assert(!gsm_mo_call_p1_service_event(&a, &e) && !a.traffic_svc_after_connect);
    e = base(COBBA_RF_P1_TRAFFIC_SVC, seq++); tuple(&e, 8, 11, 14, 1); assert(gsm_mo_call_p1_service_event(&a, &e)); assert(a.traffic_svc_after_connect == 1 && a.active && !a.codec_valid);
    codec_ledger.seq = 1; codec_ledger.serial_rx_enabled = 1; codec_ledger.assignment_generation = 8; codec_ledger.config_epoch = 11; codec_ledger.native_config_epoch = 14; codec_ledger.arfcn = 1; codec_ledger.bsic = 5; codec_ledger.channel_type = 1; codec_ledger.tn = 1; codec_ledger.subslot = 0; codec_ledger.tsc = 5;
    e = base(COBBA_RF_P1_TRAFFIC_SVC, seq++); tuple(&e, 8, 11, 14, 1); assert(gsm_mo_call_p1_service_event(&a, &e)); assert(a.traffic_svc_after_connect == 2 && a.active && a.codec_valid && a.call.state == GSM_MO_CALL_ACTIVE && a.codec_native_epoch == 14 && a.codec_native_epoch == a.native_config_epoch);

    /* Once promoted, stale epoch and wrong-phase reports are consumed by the
     * observer cursor but cannot cross into the live call phase. */
    n = native_ua(5, 9020, 8, 11, 99, 1, 1);
    assert(gsm_mo_call_p1_service_native(&a, &n) == 0 && a.native_last_sequence == 5 && a.active);
    n = native_ua(6, 9021, 7, 11, 13, 8, 0);
    assert(gsm_mo_call_p1_service_native(&a, &n) == 0 && a.native_last_sequence == 6 && a.active);

    /* O2 network-initiated clear.  Exercise the complete physical chain on
     * a snapshot so the handset-clear regression below retains ACTIVE. */
    {
        GsmMoCallP1Adapter active_before = a;
        GsmMoCallResult network_disconnect_retry;
        GsmMoCallResult network_release_complete_retry;
        GsmMoCallResult network_channel_release_retry;
        queue_ok = 0;
        assert(gsm_mo_call_p1_start_network_clear(&a, 9300) == 0 &&
               a.call.state == GSM_MO_CALL_ACTIVE && a.retry_valid);
        network_disconnect_retry = a.retry_result;
        /* A handset DISC racing the failed network response is consumed at
         * this observer boundary, but cannot replace the immutable retry. */
        traffic_sabm_l2(l2); l2[1] = 0x53u;
        e = ul_event(seq++, 8, 11, 14, 1, 9290, GSM_UL_LAPDM_DISC, l2);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
               a.call.state == GSM_MO_CALL_ACTIVE && !a.pending.pending &&
               a.retry_valid && a.retry_kind == 12u &&
               a.retry_provenance == 0x4Eu && a.retry_uplink_fn == 9300u &&
               !memcmp(&a.retry_result, &network_disconnect_retry,
                       sizeof network_disconnect_retry));
        queue_ok = 1;
        /* A busy BTS queue rejects every candidate frame. Polling it must
         * preserve the immutable retry and make only one admission attempt;
         * the first call still owns any due physical completion service. */
        for (unsigned busy = 1u; busy <= 3u; ++busy) {
            unsigned attempts_before = facch_queue_attempts;
            unsigned queued_before = queue_count;
            facch_ledger.pending = busy & 1u;
            facch_ledger.air_pending = (busy >> 1) & 1u;
            assert(gsm_mo_call_p1_service_tick(&a) == 0);
            assert(facch_queue_attempts == attempts_before + 1u);
            assert(queue_count == queued_before && !a.pending.pending &&
                   a.retry_valid && a.call.state == GSM_MO_CALL_ACTIVE &&
                   !memcmp(&a.retry_result, &network_disconnect_retry,
                           sizeof network_disconnect_retry));
        }
        facch_ledger.pending = facch_ledger.air_pending = 0u;
        e = base(COBBA_RF_P1_PAGE, seq++);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
               a.call.state == GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY &&
               a.pending.pending);
        assert(last_facch.l2[0] == 0x03u && last_facch.l2[1] == 0x42u &&
               last_facch.l2[2] == 0x15u && last_facch.l2[3] == 0x13u &&
               last_facch.l2[4] == 0x25u);
        assert(a.network_disconnect_result_pending);
        /* A second initiation while the exact first response is pending is
         * fail-closed and cannot allocate another physical source token. */
        assert(gsm_mo_call_p1_start_network_clear(&a, 9301) == 0);
        assert(a.call.state == GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY &&
               a.pending.pending && a.network_disconnect_result_pending);
        e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 1u, 0);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
               a.call.state == GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY);
        e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
        e.ul.meta.source_seq++;
        assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
               a.call.state == GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY);
        e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
               a.call.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE &&
               !a.pending.pending);
        /* The handset's first response is a supervisory RR/F=0 ACK of the
         * network I-frame.  It is transport evidence only: no mirrored RR is
         * queued and no CC/source sequence is consumed. */
        {
            GsmMoCall before = a.call;
            unsigned queue_before = queue_count;
            rr_ack(l2, 2u);
            e = ul_event(seq++, 8, 11, 14, 1, 9305, GSM_UL_LAPDM_RR, l2);
            assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
                   a.call.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE &&
                   !a.pending.pending && !a.retry_valid &&
                   queue_count == queue_before &&
                   !memcmp(&a.call, &before, sizeof before));
            rr_ack(l2, 3u);
            e = ul_event(seq++, 8, 11, 14, 1, 9306, GSM_UL_LAPDM_RR, l2);
            assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
                   a.call.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE &&
                   !a.pending.pending && !a.retry_valid &&
                   queue_count == queue_before);
        }
        release_frame(l2, 0x44u);
        l2[3] = 0x13u;
        e = ul_event(seq++, 8, 11, 14, 1, 9310, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
               a.call.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE);
        l2[3] = 0x93u;
        l2[4] = 0x6eu; /* Wrong CC base type remains invalid. */
        e = ul_event(seq++, 8, 11, 14, 1, 9309, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
               a.call.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE &&
               !a.pending.pending && !a.retry_valid);
        l2[4] = 0x6du; /* Stock handset RELEASE (mobile-send bit set). */
        queue_ok = 0;
        e = ul_event(seq++, 8, 11, 14, 1, 9310, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
               a.call.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE &&
               !a.pending.pending && a.retry_valid &&
               a.retry_kind == 13u &&
               a.retry_uplink_fn == 9310u &&
               a.retry_result.outbound[1] == 0x64u &&
               a.retry_result.outbound[3] == 0x13u &&
               a.retry_result.outbound[4] == 0x2au);
        network_release_complete_retry = a.retry_result;
        queue_ok = 1;
        e = base(COBBA_RF_P1_PAGE, seq++);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
               a.call.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY &&
               a.pending.pending && a.network_release_complete_result_pending &&
               a.network_channel_anchor_fn == 9310u &&
               !memcmp(&a.network_release_complete_result,
                       &network_release_complete_retry,
                       sizeof network_release_complete_retry) &&
               last_facch.l2[1] == 0x64u && last_facch.l2[3] == 0x13u &&
               last_facch.l2[4] == 0x2au);
        assert(last_facch.meta.block_fn == 9310u);
        queue_ok = 0;
        e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
               a.call.state == GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               !a.pending.pending && a.retry_valid &&
               a.retry_kind == 14u &&
               a.retry_uplink_fn == 9310u &&
               a.retry_result.outbound[1] == 0x02u &&
               a.retry_result.outbound[2] == 0x0du &&
               a.network_channel_anchor_fn == 9310u);
        network_channel_release_retry = a.retry_result;
        queue_ok = 1;
        e = base(COBBA_RF_P1_PAGE, seq++);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
               a.call.state == GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY &&
               a.pending.pending && a.network_channel_release_result_pending &&
               a.network_channel_anchor_fn == 9310u &&
               !memcmp(&a.network_channel_release_result,
                       &network_channel_release_retry,
                       sizeof network_channel_release_retry) &&
               last_facch.l2[1] == 0x02u && last_facch.l2[2] == 0x0du &&
               last_facch.meta.block_fn == 9310u);
        e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
               a.call.state == GSM_MO_CALL_WAIT_DISC && !a.tchfill_on &&
               !a.sacch_stream_on);
        /* No-DISC variant (live form): the handset deactivates on
         * Channel Release without a DISC.  The chained duplicate's
         * delivery must close the DISC wait proactively (UA), and the
         * leg must still reach RELEASED.  Restore the snapshot after. */
        {
            GsmMoCallP1Adapter wait_disc = a;
            a.proactive_dup_close = 1u; assert(a.channel_release_dup_source != 0u);
            e = facch_delivery(seq++, 8, 11, 14,
                               last_facch.block_fn + 7u, 0);
            assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
                   a.call.state == GSM_MO_CALL_WAIT_UA_DELIVERY &&
                   a.pending.pending &&
                   a.pending.kind == 10u); /* PENDING_FACCH_UA */
            e = facch_delivery(seq++, 8, 11, 14,
                               last_facch.block_fn + 7u, 0);
            assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
                   a.call.state == GSM_MO_CALL_RELEASED);
            a = wait_disc;
        }
        traffic_sabm_l2(l2); l2[1] = 0x53u;
        e = ul_event(seq++, 8, 11, 14, 1, 9320, GSM_UL_LAPDM_DISC, l2);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
               a.call.state == GSM_MO_CALL_WAIT_UA_DELIVERY &&
               last_facch.l2[1] == 0x73u);
        e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
               a.call.state == GSM_MO_CALL_RELEASED);
        a = active_before;
    }

    /* O2: handset-initiated physical teardown.  Queue rejection preserves
     * the prepared result; a later observer event retries it unchanged. */
    memset(l2, GSM_MO_CALL_FILL, sizeof l2);
    l2[0] = 0x01; l2[1] = 0x24; l2[2] = 0x15;
    l2[3] = 0x93; l2[4] = 0x65; l2[5] = 0x02; l2[6] = 0xe0; l2[7] = 0x90;
    queue_ok = 0;
    e = ul_event(seq++, 8, 11, 14, 1, 9200, GSM_UL_LAPDM_I, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_ACTIVE && a.retry_valid);
    /* H1-stall case: anchor the skip phase at (9015+20)%26==13 so the
     * span-clean k=6 diagonal (9217, burst 0 on the stall phase) is also
     * skipped; the RELEASE must land on k=7 (9218). */
    a.traffic_sabm_block_fn = 9015u;
    queue_ok = 1;
    e = base(COBBA_RF_P1_PAGE, seq++);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
           a.pending.pending && a.release_result_pending &&
           last_facch.l2[3] == 0x13 && last_facch.l2[4] == 0x2d);
    /* Teardown clean-span: k=0 (9211, span 7..14) straddles SACCH, so the
     * RELEASE skips past it; k=6 (9217, burst 0 on FN%26==13) hits the
     * DSP RX-gate skip phase and is skipped as well, landing on k=7. */
    assert(cobba_rf_facch_dl_span_clean(9211u) == 0);
    assert(cobba_rf_facch_dl_rxgate_clean(9217u, 9015u) == 0);
    assert(last_facch.block_fn == 9218u);
    assert(cobba_rf_facch_dl_span_clean(last_facch.block_fn) == 1);
    assert(cobba_rf_facch_dl_rxgate_clean(last_facch.block_fn, 9015u) == 1);
    /* Wrong physical endpoint identity cannot cross the boundary. */
    e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 1u, 0);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY);
    e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
           a.call.state == GSM_MO_CALL_WAIT_RELEASE_COMPLETE &&
           !a.pending.pending);

    test_mo_cc_silence(&a);
    /* RELEASE COMPLETE first transmission (0x46), then Channel Release. */
    memset(l2, GSM_MO_CALL_FILL, sizeof l2);
    l2[0] = 0x01; l2[1] = 0x46; l2[2] = 0x09;
    l2[3] = 0x93; l2[4] = 0x2a;
    e = ul_event(seq++, 8, 11, 14, 1, 9210, GSM_UL_LAPDM_I, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
           a.call.state == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
           a.pending.pending && a.channel_release_result_pending &&
           last_facch.l2[3] == 0x06 && last_facch.l2[4] == 0x0d);
    test_mo_release_pending_timer(&a);
    /* Wrong queued provenance is rejected before pure teardown acceptance,
     * so the RF gate is neither called nor armed. */
    a.pending.provenance = GSM_BTS_MO_CHANNEL_RELEASE_PROVENANCE ^ 1u;
    e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
           a.pending.pending && mo_disc_gate_calls == 0u);
    a.pending.provenance = GSM_BTS_MO_CHANNEL_RELEASE_PROVENANCE;
    /* If pure adapter delivery rejects, RF admission must still not run. */
    {
        uint64_t source = a.channel_release_result.source_sequence;
        a.channel_release_result.source_sequence = source + 1u;
        e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
               a.call.state == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
               a.pending.pending && mo_disc_gate_calls == 0u);
        a.channel_release_result.source_sequence = source;
    }
    CobbaRfFacchDlRequest chrel1 = last_facch;
    e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
           a.call.state == GSM_MO_CALL_WAIT_DISC && !a.tchfill_on &&
           !a.sacch_stream_on);
    assert(mo_disc_gate_calls == 1u &&
           mo_disc_gate_observed.source_seq == chrel1.meta.source_seq &&
           mo_disc_gate_observed.provenance == chrel1.provenance &&
           mo_disc_gate_observed.delivery_fn == chrel1.block_fn + 7u);

    /* Channel Release duplicate: the first delivery chains a proactive
     * retransmit (same N(S)) for a handset whose DSP missed the first
     * copy while exiting voice.  The duplicate never re-arms the
     * transport DISC gate. */
    assert(a.pending.pending &&
           a.channel_release_dup_source != 0u &&
           a.channel_release_dup_source == a.pending.source_sequence &&
           a.pending.l2[3] == 0x06 && a.pending.l2[4] == 0x0d &&
           a.pending.block_fn != chrel1.block_fn);
    assert(mo_disc_gate_calls == 1u);
    GsmMoCallP1Adapter after_chrel1 = a;
    CobbaRfFacchDlRequest after_chrel1_facch = last_facch;
    test_mo_release_silence_timer(&after_chrel1);

    /* Path A: no DISC (handset took a copy) — duplicate delivery drives
     * a proactive UA, whose delivery releases the link. */
    e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
           a.call.state == GSM_MO_CALL_WAIT_UA_DELIVERY &&
           a.pending.pending && a.ua_result_pending &&
           a.channel_release_dup_source == 0u &&
           last_facch.l2[1] == 0x73);
    assert(mo_disc_gate_calls == 1u);
    assert(rx_clear_calls == 0u);
    /* Arm the receiver with the live tuple so the shared retire port's
     * fail-closed generation match passes at RELEASED. */
    g_test_rf_state.radio.rx_assignment.valid = 1u;
    g_test_rf_state.radio.rx_assignment.generation = a.assignment_generation;
    g_test_rf_state.radio.rx_assignment.config_epoch = a.config_epoch;
    e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
           a.call.state == GSM_MO_CALL_RELEASED && !a.active &&
           !a.pending.pending);
    /* Receiver retire fires exactly once at RELEASED (MT/SMS parity). */
    assert(rx_clear_calls == 1u);

    /* Path B: DISC races the duplicate — the UA overwrites it and the
     * orphaned duplicate delivery can never match. */
    a = after_chrel1;
    /* Optional RR poll is a pure supervisory no-op. */
    rr_ack(l2, 3);
    e = ul_event(seq++, 8, 11, 14, 1, 9220, GSM_UL_LAPDM_RR, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
           a.call.state == GSM_MO_CALL_WAIT_DISC && a.pending.pending &&
           a.pending.l2[3] == 0x06 && a.pending.l2[4] == 0x0d &&
           a.channel_release_dup_source == a.pending.source_sequence);

    /* DISC/UA closes the traffic link only after exact UA delivery. */
    traffic_sabm_l2(l2);
    l2[1] = 0x53; /* DISC, not SABM; retain fixed fill/length. */
    e = ul_event(seq++, 8, 11, 14, 1, 9230, GSM_UL_LAPDM_DISC, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
           a.call.state == GSM_MO_CALL_WAIT_UA_DELIVERY &&
           a.pending.pending && a.ua_result_pending &&
           a.channel_release_dup_source == 0u &&
           last_facch.l2[1] == 0x73);
    e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 6u, 0);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_UA_DELIVERY);
    assert(rx_clear_calls == 1u);
    e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
           a.call.state == GSM_MO_CALL_RELEASED && !a.active &&
           !a.pending.pending);
    /* Receiver retire fires exactly once per released leg. */
    assert(rx_clear_calls == 2u);

    /* Path C: DISC races the duplicate while the UA queue sees backpressure
     * (duplicate still in flight, transport single-flight).  The stashed UA
     * retry must survive the duplicate's delivery: the barrier clears the
     * stale duplicate pending instead of deadlocking on it, and the next
     * boundary re-drives the UA. */
    a = after_chrel1;
    last_facch = after_chrel1_facch;
    queue_ok = 0;
    traffic_sabm_l2(l2);
    l2[1] = 0x53; /* DISC, not SABM; retain fixed fill/length. */
    e = ul_event(seq++, 8, 11, 14, 1, 9240, GSM_UL_LAPDM_DISC, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_DISC &&
           a.pending.pending && a.pending.l2[3] == 0x06 &&
           a.pending.l2[4] == 0x0d &&
           a.channel_release_dup_source == a.pending.source_sequence &&
           a.retry_valid && a.retry_kind == 10u &&
           a.retry_uplink_fn == 9240u);
    queue_ok = 1;
    e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_DISC &&
           !a.pending.pending && a.retry_valid && a.retry_kind == 10u);
    e = base(COBBA_RF_P1_PAGE, seq++);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_UA_DELIVERY &&
           a.pending.pending && !a.retry_valid &&
           last_facch.l2[1] == 0x73);
    g_test_rf_state.radio.rx_assignment.valid = 1u;
    g_test_rf_state.radio.rx_assignment.generation = a.assignment_generation;
    g_test_rf_state.radio.rx_assignment.config_epoch = a.config_epoch;
    e = facch_delivery(seq++, 8, 11, 14, last_facch.block_fn + 7u, 0);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
           a.call.state == GSM_MO_CALL_RELEASED && !a.active &&
           !a.pending.pending);
    assert(rx_clear_calls == 3u);

    /* Rearm rejects each missing external gate, then succeeds with native
     * invalidation + receiver clear + BTS-visible registration. */
    native_state.generation = 15; native_state.valid = 0;
    assignment_state.valid = 0;
    {
        GsmMoCallP1Adapter before = a;
        /* A quiescent RELEASED adapter admits re-arm, but a missing BTS
         * registration fact and either internal or external pending work
         * do not. The predicate is observer-only, so every query leaves the
         * adapter byte-identical. */
        assert(gsm_mo_call_p1_can_rearm(&a, 1) == 1);
        assert(gsm_mo_call_p1_can_rearm(&a, 0) == 0);
        /* BTS-visible registration is a single sampled fact (delivered LU
         * accept on the current cell epoch); the caller owns the sampling
         * and the MMI byte is never consulted here. */
        assert(gsm_mo_call_p1_can_rearm(&a, 1) == 1);
        assert(gsm_mo_call_p1_can_rearm(&a, 0) == 0);
        assert(!memcmp(&before, &a, sizeof a));
        a.pending.pending = 1;
        assert(gsm_mo_call_p1_can_rearm(&a, 1) == 0);
        a.pending.pending = 0;
        a.release_result_pending = 1;
        assert(gsm_mo_call_p1_can_rearm(&a, 1) == 0);
        a.release_result_pending = 0;
        a.network_disconnect_result_pending = 1;
        assert(gsm_mo_call_p1_can_rearm(&a, 1) == 0);
        a.network_disconnect_result_pending = 0;
        a.network_release_complete_result_pending = 1;
        assert(gsm_mo_call_p1_can_rearm(&a, 1) == 0);
        a.network_release_complete_result_pending = 0;
        a.network_channel_release_result_pending = 1;
        assert(gsm_mo_call_p1_can_rearm(&a, 1) == 0);
        a.network_channel_release_result_pending = 0;
        native_state.valid = 1;
        assert(gsm_mo_call_p1_can_rearm(&a, 1) == 1);
        native_state.valid = 0;
        assignment_state.valid = 1;
        assert(gsm_mo_call_p1_can_rearm(&a, 1) == 0);
        assignment_state.valid = 0;
        facch_ledger.pending = 1;
        assert(gsm_mo_call_p1_can_rearm(&a, 1) == 0);
        facch_ledger.pending = 0;
        assert(!memcmp(&before, &a, sizeof a));
    }
    assert(gsm_mo_call_p1_rearm(&a, 0) == 0);
    native_state.valid = 1;
    assert(gsm_mo_call_p1_can_rearm(&a, 1) == 1);
    native_state.valid = 0; assignment_state.valid = 1;
    assert(gsm_mo_call_p1_rearm(&a, 1) == 0);
    assignment_state.valid = 0; facch_ledger.pending = 1;
    assert(gsm_mo_call_p1_rearm(&a, 1) == 0);
    facch_ledger.pending = 0;
    {
        uint64_t source_floor = a.next_tx_source_sequence;
        assert(gsm_mo_call_p1_rearm(&a, 1) == 1 && a.armed &&
               a.call.state == GSM_MO_CALL_READY &&
               a.next_tx_source_sequence == source_floor &&
               a.retired_assignment_generation == 8 &&
               a.retired_native_config_epoch == 14);
    }
    /* Configured expected digits apply to the L3 call and survive a
     * rearm; invalid values are rejected without touching the call. */
    assert(a.call.expected_called_number[0] == '\0');
    assert(gsm_mo_call_p1_configure_called_number(&a, "0412345678") == 1);
    assert(!strcmp(a.expected_called_number, "0412345678"));
    assert(!strcmp(a.call.expected_called_number, "0412345678"));
    assert(gsm_mo_call_p1_configure_called_number(&a, "") == 0);
    assert(gsm_mo_call_p1_configure_called_number(&a, "12a45") == 0);
    assert(gsm_mo_call_p1_configure_called_number(
               &a, "123456789012345678901") == 0);
    assert(!strcmp(a.call.expected_called_number, "0412345678"));
    a.call.state = GSM_MO_CALL_RELEASED;
    assert(gsm_mo_call_p1_rearm(&a, 1) == 1 &&
           a.call.state == GSM_MO_CALL_READY);
    assert(!strcmp(a.expected_called_number, "0412345678"));
    assert(!strcmp(a.call.expected_called_number, "0412345678"));
    /* New assignment must be strictly newer than retired floors. */
    e = base(COBBA_RF_P1_RACH, seq++); e.decoded = 1; e.block_fn = 9300;
    assert(gsm_mo_call_p1_service_event(&a, &e));
    e = base(COBBA_RF_P1_AGCH, seq++); assert(gsm_mo_call_p1_service_event(&a, &e));
    e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e, 7, 11, 15, 8);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0);
    e.sequence = seq++; tuple(&e, 9, 11, 16, 8);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 1 &&
           a.assignment_generation == 9 && a.native_config_epoch == 0);

    /* Double-SABM wedge: the 6150 L2 emits a second TCH SABM (+13 FN)
     * before the first BTS UA round trip completes.  The retry rebinds the
     * live anchor, but the UA already queued against the original SABM must
     * still be accepted — otherwise the leg wedges in wait-assignment
     * despite ASSIGNMENT COMPLETE arriving.  Single-SABM flows never set
     * the retry latch, so their accept path is unchanged. */
    {
        GsmMoCallP1Adapter w;
        uint32_t first_expected;
        w.rf = &g_test_rf_state;
        memset(&sdcch_ledger, 0, sizeof sdcch_ledger);
        memset(&facch_ledger, 0, sizeof facch_ledger);
        memset(&sacch_ledger, 0, sizeof sacch_ledger);
        queue_ok = 1;
        gsm_mo_call_p1_init(&w, 650);
        assert(gsm_mo_call_p1_arm(&w) == 1);
        e = base(COBBA_RF_P1_RACH, seq++); e.decoded = 1; e.block_fn = 7000;
        assert(gsm_mo_call_p1_service_event(&w, &e));
        e = base(COBBA_RF_P1_AGCH, seq++); e.decoded = 0;
        assert(gsm_mo_call_p1_service_event(&w, &e));
        e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e, 7, 11, 13, 8);
        assert(gsm_mo_call_p1_service_event(&w, &e));
        sabm_l2(l2); e = ul_event(seq++, 7, 11, 13, 8, 27862, GSM_UL_LAPDM_SABM, l2);
        assert(gsm_mo_call_p1_service_event(&w, &e));
        assert(gsm_ua_next_sdcch8_block(27862, &expected) && expected == 27897);
        e = base(COBBA_RF_P1_UA, seq++); tuple(&e, 7, 11, 13, 8); e.block_fn = expected;
        assert(gsm_mo_call_p1_service_event(&w, &e));
        assert(w.call.state == GSM_MO_CALL_WAIT_CIPHER_COMMAND && w.pending.pending);
        deliver_sdcch(1); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&w, &e) == 0 &&
               w.call.state == GSM_MO_CALL_WAIT_CIPHER_COMPLETE && !w.pending.pending);
        cm_complete(l2); e = ul_event(seq++, 7, 11, 13, 8, 7790, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&w, &e));
        deliver_sdcch(2); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&w, &e) == 0 &&
               w.call.state == GSM_MO_CALL_WAIT_SETUP && !w.pending.pending);
        setup_12345(l2); e = ul_event(seq++, 7, 11, 13, 8, 7830, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&w, &e));
        deliver_sdcch(3); rr_ack(l2, 2);
        e = ul_event(seq++, 7, 11, 13, 8, 7870, GSM_UL_LAPDM_RR, l2);
        assert(gsm_mo_call_p1_service_event(&w, &e));
        assert(w.call.state == GSM_MO_CALL_WAIT_ALERTING_DWELL && w.pending.pending);
        deliver_sdcch(4); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&w, &e) == 0);
        assert(w.assignment_result_pending && w.pending.pending);
        deliver_sdcch(5);
        assert(gsm_mo_call_p1_service_tick(&w) == 1 &&
               w.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT);
        e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e, 7, 11, 14, 1);
        assert(gsm_mo_call_p1_service_event(&w, &e) && w.traffic_assigned);
        /* First SABM anchors at 9500; no retry latch yet. */
        traffic_sabm_l2(l2);
        e = ul_event(seq++, 7, 11, 14, 1, 9500, GSM_UL_LAPDM_SABM, l2);
        assert(gsm_mo_call_p1_service_event(&w, &e));
        assert(!w.traffic_sabm_retry_seen && w.traffic_sabm_block_fn == 9500u);
        assert(cobba_rf_facch_dl_candidate(9500, 0, &first_expected));
        /* Retry +13 FN rebinds the live anchor and latches the original. */
        e = ul_event(seq++, 7, 11, 14, 1, 9513, GSM_UL_LAPDM_SABM, l2);
        assert(gsm_mo_call_p1_service_event(&w, &e) &&
               w.traffic_sabm_block_fn == 9513u);
        assert(w.traffic_sabm_retry_seen &&
               w.traffic_sabm_first_block_fn == 9500u);
        /* The BTS UA queued against the original SABM is still accepted:
         * the leg leaves wait-assignment instead of wedging. */
        e = base(COBBA_RF_P1_UA, seq++); tuple(&e, 7, 11, 14, 1);
        e.block_fn = first_expected;
        assert(gsm_mo_call_p1_service_event(&w, &e) && w.traffic_bts_ua_seen);
        assert(w.call.target_stage == GSM_MO_CALL_TARGET_STAGE_UA &&
               w.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT);
        assignment_complete(l2);
        e = ul_event(seq++, 7, 11, 14, 1, 9550, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&w, &e));
        assert(w.call.target_stage == GSM_MO_CALL_TARGET_STAGE_COMPLETE &&
               w.call.state == GSM_MO_CALL_WAIT_CONNECT_ACK);
    }

    /* Same-timeslot rotation without a TX-target stamp (live NSE-1
     * TN1/ARFCN1 capture): the BTS rotates SDCCH gen 21 -> TCH gen 22
     * with a plain assignment event, and the handset answers ASSIGNMENT
     * COMPLETE on the SDCCH it never left — re-tagged by the P1 layer
     * with the live TCH tuple. The adapter must adopt the successor
     * tuple, admit the COMPLETE, and route CONNECT + CONNECT-RR on the
     * SDCCH the handset still listens to. */
    {
        GsmMoCallP1Adapter v;
        v.rf = &g_test_rf_state;
        gsm_mo_call_p1_init(&v, 650);
        assert(gsm_mo_call_p1_arm(&v) == 1);
        e = base(COBBA_RF_P1_RACH, seq++); e.decoded = 1; e.block_fn = 17000;
        assert(gsm_mo_call_p1_service_event(&v, &e));
        e = base(COBBA_RF_P1_AGCH, seq++); e.decoded = 0;
        assert(gsm_mo_call_p1_service_event(&v, &e));
        e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e, 21, 11, 13, 8);
        assert(gsm_mo_call_p1_service_event(&v, &e));
        sabm_l2(l2); e = ul_event(seq++, 21, 11, 13, 8, 27862, GSM_UL_LAPDM_SABM, l2);
        assert(gsm_mo_call_p1_service_event(&v, &e));
        assert(gsm_ua_next_sdcch8_block(27862, &expected) && expected == 27897);
        e = base(COBBA_RF_P1_UA, seq++); tuple(&e, 21, 11, 13, 8); e.block_fn = expected;
        assert(gsm_mo_call_p1_service_event(&v, &e));
        assert(v.call.state == GSM_MO_CALL_WAIT_CIPHER_COMMAND && v.pending.pending);
        deliver_sdcch(11); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&v, &e) == 0 &&
               v.call.state == GSM_MO_CALL_WAIT_CIPHER_COMPLETE && !v.pending.pending);
        cm_complete(l2); e = ul_event(seq++, 21, 11, 13, 8, 17790, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&v, &e));
        deliver_sdcch(12); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&v, &e) == 0 &&
               v.call.state == GSM_MO_CALL_WAIT_SETUP && !v.pending.pending);
        setup_12345(l2); e = ul_event(seq++, 21, 11, 13, 8, 17830, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&v, &e));
        deliver_sdcch(13); rr_ack(l2, 2);
        e = ul_event(seq++, 21, 11, 13, 8, 17870, GSM_UL_LAPDM_RR, l2);
        assert(gsm_mo_call_p1_service_event(&v, &e));
        assert(v.call.state == GSM_MO_CALL_WAIT_ALERTING_DWELL && v.pending.pending);
        deliver_sdcch(14); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&v, &e) == 0);
        assert(v.assignment_result_pending && v.pending.pending);
        deliver_sdcch(15);
        assert(gsm_mo_call_p1_service_tick(&v) == 1 &&
               v.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT);
        /* Plain successor: rotated generation, no target stamp. */
        e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e, 22, 11, 14, 1);
        e.target_generation = 0u;
        assert(gsm_mo_call_p1_service_event(&v, &e));
        assert(v.traffic_assigned && v.assignment_generation == 22 &&
               v.channel_type == 1 && !v.traffic_sabm_seen &&
               v.call.target_stage == GSM_MO_CALL_TARGET_STAGE_NONE);
        /* Live NSE-1 TCH SABM on the plain rotation (fn=8758 capture):
         * no TX-target stamp means no cookie to bind, but the L3 plain
         * path still answers SABM with UA + rebase — admit it here so
         * the real TCH link carries the call. */
        traffic_sabm_l2(l2);
        e = ul_event(seq++, 22, 11, 14, 1, 19500, GSM_UL_LAPDM_SABM, l2);
        assert(gsm_mo_call_p1_service_event(&v, &e) == 1);
        assert(v.traffic_sabm_seen && v.traffic_sabm_block_fn == 19500u);
        assert(v.call.traffic_link_admitted && v.call.tx_ns == 0u &&
               v.call.rx_ns == 0u);
        assert(v.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               v.call.target_stage == GSM_MO_CALL_TARGET_STAGE_NONE);
        /* Same-timeslot COMPLETE, P1-tagged with the live TCH tuple. */
        assignment_complete(l2);
        e = ul_event(seq++, 22, 11, 14, 1, 19550, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&v, &e));
        assert(v.call.state == GSM_MO_CALL_WAIT_CONNECT_ACK && v.pending.pending);
        /* CONNECT goes out on the TCH FACCH the handset moved to (its
         * COMPLETE arrived re-tagged with the live TCH tuple). */
        e = facch_delivery(seq++, 22, 11, 14, v.pending.delivery_fn, 0);
        assert(gsm_mo_call_p1_service_event(&v, &e));
        assert(v.connect_delivered && !v.pending.pending);
        /* CONNECT ACK on the TCH: RR response stays on the FACCH. */
        connect_ack(l2);
        e = ul_event(seq++, 22, 11, 14, 1, 19600, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&v, &e));
        assert(v.pending.pending);
        e = facch_delivery(seq++, 22, 11, 14, v.pending.delivery_fn, 0);
        assert(gsm_mo_call_p1_service_event(&v, &e));
        assert(v.connect_rr_delivered && !v.pending.pending);
        assert(v.active && v.call.state == GSM_MO_CALL_ACTIVE);
        /* The independent voice observation joins the live native era on
         * a same-timeslot assignment; network activation already completed. */
        memset(&assignment_state, 0, sizeof assignment_state);
        assignment_state.valid = 1; assignment_state.generation = 22;
        assignment_state.config_epoch = 11; assignment_state.native_config_epoch = 23;
        assignment_state.channel_type = 1; assignment_state.tn = 1;
        assignment_state.subslot = 0; assignment_state.tsc = 5;
        assignment_state.arfcn = 1; assignment_state.bsic = 5;
        memset(&codec_ledger, 0, sizeof codec_ledger);
        codec_ledger.seq = 2; codec_ledger.serial_rx_enabled = 1;
        codec_ledger.assignment_generation = 22; codec_ledger.config_epoch = 11;
        codec_ledger.native_config_epoch = 23; codec_ledger.arfcn = 1;
        codec_ledger.bsic = 5; codec_ledger.channel_type = 1;
        codec_ledger.tn = 1; codec_ledger.subslot = 0; codec_ledger.tsc = 5;
        assert(v.native_config_epoch == 0u);
        e = base(COBBA_RF_P1_TRAFFIC_SVC, seq++); tuple(&e, 22, 11, 23, 1);
        e.target_generation = 0u;
        assert(gsm_mo_call_p1_service_event(&v, &e));
        assert(v.traffic_svc_after_connect == 1u && v.active);
        e = base(COBBA_RF_P1_TRAFFIC_SVC, seq++); tuple(&e, 22, 11, 23, 1);
        e.target_generation = 0u;
        assert(gsm_mo_call_p1_service_event(&v, &e));
        assert(v.traffic_svc_after_connect == 2u);
        assert(v.active);
        assert(v.codec_valid);
        assert(v.call.state == GSM_MO_CALL_ACTIVE);
        assert(v.codec_native_epoch == 23u);
        assert(v.native_config_epoch == 23u);
        /* RR-only network teardown from ACTIVE (no CC involved): the
         * BTS releases the dedicated channel without a DISCONNECT, so
         * a CC-deaf MMI can never be implicated. Queues CHANNEL
         * RELEASE (RR 0x0D) on FACCH and parks in
         * WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY. */
        assert(gsm_mo_call_p1_start_network_channel_release(&v, 19650) == 1);
        assert(v.call.state == GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY &&
               v.pending.pending &&
               v.pending.kind == 14u &&
               v.pending.provenance == 0x45u);
        assert(last_facch.l2[0] == 0x03u &&
               last_facch.l2[3] == 0x06u && last_facch.l2[4] == 0x0du);
        e = facch_delivery(seq++, 22, 11, 23, v.pending.delivery_fn, 0);
        assert(gsm_mo_call_p1_service_event(&v, &e) == 1 &&
               v.call.state == GSM_MO_CALL_WAIT_DISC &&
               v.pending.pending && v.pending.kind == 14u &&
               v.channel_release_dup_source != 0u);
        /* No DISC follows an RR-only release: the chained duplicate's
         * delivery closes the DISC wait proactively (UA), and the leg
         * reaches RELEASED. */
        v.proactive_dup_close = 1u; e = facch_delivery(seq++, 22, 11, 23, v.pending.delivery_fn, 0);
        assert(gsm_mo_call_p1_service_event(&v, &e) == 1 &&
               v.call.state == GSM_MO_CALL_WAIT_UA_DELIVERY &&
               v.pending.pending && v.pending.kind == 10u);
        e = facch_delivery(seq++, 22, 11, 23, v.pending.delivery_fn, 0);
        assert(gsm_mo_call_p1_service_event(&v, &e) == 1 &&
               v.call.state == GSM_MO_CALL_RELEASED);
    }

    /* MANUAL hold on the same-timeslot bearer: assignment completes the
     * traffic link but no CONNECT airs; the held link absorbs RR and
     * retransmitted COMPLETEs, rejects an early CONNECT ACK as out of
     * order, and the service release emits the exact unheld CONNECT. */
    {
        GsmMoCallP1Adapter h;
        unsigned held_queue;
        h.rf = &g_test_rf_state;
        queue_ok = 1;
        gsm_mo_call_p1_init(&h, 650);
        assert(gsm_mo_call_p1_arm(&h) == 1);
        e = base(COBBA_RF_P1_RACH, seq++); e.decoded = 1; e.block_fn = 37000;
        assert(gsm_mo_call_p1_service_event(&h, &e));
        e = base(COBBA_RF_P1_AGCH, seq++); e.decoded = 0;
        assert(gsm_mo_call_p1_service_event(&h, &e));
        e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e, 31, 11, 13, 8);
        assert(gsm_mo_call_p1_service_event(&h, &e));
        sabm_l2(l2); e = ul_event(seq++, 31, 11, 13, 8, 57862, GSM_UL_LAPDM_SABM, l2);
        assert(gsm_mo_call_p1_service_event(&h, &e));
        assert(gsm_ua_next_sdcch8_block(57862, &expected));
        e = base(COBBA_RF_P1_UA, seq++); tuple(&e, 31, 11, 13, 8); e.block_fn = expected;
        assert(gsm_mo_call_p1_service_event(&h, &e));
        assert(h.call.state == GSM_MO_CALL_WAIT_CIPHER_COMMAND);
        deliver_sdcch(31); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&h, &e) == 0 &&
               h.call.state == GSM_MO_CALL_WAIT_CIPHER_COMPLETE);
        cm_complete(l2); e = ul_event(seq++, 31, 11, 13, 8, 37790, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h, &e));
        deliver_sdcch(32); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&h, &e) == 0 &&
               h.call.state == GSM_MO_CALL_WAIT_SETUP);
        setup_12345(l2); e = ul_event(seq++, 31, 11, 13, 8, 37830, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h, &e));
        assert(h.call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK);
        deliver_sdcch(33); rr_ack(l2, 2);
        e = ul_event(seq++, 31, 11, 13, 8, 37870, GSM_UL_LAPDM_RR, l2);
        assert(gsm_mo_call_p1_service_event(&h, &e));
        assert(h.call.state == GSM_MO_CALL_WAIT_ALERTING_DWELL);
        deliver_sdcch(34); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&h, &e) == 0);
        deliver_sdcch(35);
        assert(gsm_mo_call_p1_service_tick(&h) == 1 &&
               h.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               !h.call.traffic_link_admitted);
        assert(gsm_mo_call_p1_set_answer_hold(&h, 1));
        assert(h.call.answer_hold);
        held_queue = queue_count;
        assignment_complete(l2);
        e = ul_event(seq++, 31, 11, 13, 8, 37900, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h, &e));
        /* The COMPLETE earns an LAPDm RR acknowledgement (GSM 04.06
         * section 5.5.2), not CONNECT; the bearer admission commits on
         * the RR delivery below. */
        assert(h.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               !h.call.traffic_link_admitted && h.pending.pending &&
               queue_count == held_queue + 1u);
        assert(last_sdcch.l2[0] == 0x01u && last_sdcch.l2[1] == 0x21u &&
               last_sdcch.l2[2] == 0x01u);
        deliver_sdcch(36);
        e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&h, &e) == 0);
        assert(h.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               h.call.traffic_link_admitted && h.call.tx_ns == 0u &&
               h.call.rx_ns == 1u && !h.pending.pending);
        /* Held supervisory RR absorbs behind no queue allocation. */
        rr_ack(l2, 0);
        e = ul_event(seq++, 31, 11, 13, 8, 37910, GSM_UL_LAPDM_RR, l2);
        assert(gsm_mo_call_p1_service_event(&h, &e));
        assert(h.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               queue_count == held_queue + 1u);
        /* Each retransmitted COMPLETE earns a fresh RR acknowledgement. */
        assignment_complete(l2);
        e = ul_event(seq++, 31, 11, 13, 8, 37920, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h, &e));
        assert(h.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               h.call.traffic_link_admitted &&
               queue_count == held_queue + 2u);
        assert(last_sdcch.l2[0] == 0x01u && last_sdcch.l2[1] == 0x21u);
        deliver_sdcch(37);
        e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&h, &e) == 0);
        assert(h.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               h.call.traffic_link_admitted && !h.pending.pending);
        /* Early CONNECT ACK is rejected, not consumed as progress. */
        connect_ack(l2);
        e = ul_event(seq++, 31, 11, 13, 8, 37930, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h, &e) == 0 &&
               h.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               h.call.tx_ns == 0u && h.call.rx_ns == 1u &&
               queue_count == held_queue + 2u);
        /* Service release emits the exact unheld CONNECT. */
        assert(gsm_mo_call_p1_set_answer_hold(&h, 0));
        assert(gsm_mo_call_p1_emit_held_connect(&h, 37950));
        assert(h.call.state == GSM_MO_CALL_WAIT_CONNECT_ACK &&
               h.pending.pending);
        assert(last_facch.l2[3] == 0x13 && last_facch.l2[4] == 7);
        e = sdcch_facch_delivery(seq++, 31, 11, 13, h.pending.delivery_fn);
        assert(gsm_mo_call_p1_service_event(&h, &e));
        assert(h.connect_delivered);
        connect_ack(l2);
        e = ul_event(seq++, 31, 11, 13, 8, 37960, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h, &e));
        e = sdcch_facch_delivery(seq++, 31, 11, 13, h.pending.delivery_fn);
        assert(gsm_mo_call_p1_service_event(&h, &e));
        assert(h.active && h.call.state == GSM_MO_CALL_ACTIVE);
    }

    /* MANUAL hold on the retuned bearer: the RF target promotion still
     * commits while the network CONNECT waits; held RR and retransmitted
     * COMPLETEs absorb on the promoted bearer; pre-answer handset
     * clearing releases with remote attribution. */
    {
        GsmMoCallP1Adapter h2;
        unsigned h2_queue, h2_promote;
        h2.rf = &g_test_rf_state;
        queue_ok = 1;
        gsm_mo_call_p1_init(&h2, 650);
        assert(gsm_mo_call_p1_arm(&h2) == 1);
        e = base(COBBA_RF_P1_RACH, seq++); e.decoded = 1; e.block_fn = 47000;
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        e = base(COBBA_RF_P1_AGCH, seq++); e.decoded = 0;
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e, 7, 11, 13, 8);
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        sabm_l2(l2); e = ul_event(seq++, 7, 11, 13, 8, 27862, GSM_UL_LAPDM_SABM, l2);
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        assert(gsm_ua_next_sdcch8_block(27862, &expected) && expected == 27897);
        e = base(COBBA_RF_P1_UA, seq++); tuple(&e, 7, 11, 13, 8); e.block_fn = expected;
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        deliver_sdcch(41); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&h2, &e) == 0 &&
               h2.call.state == GSM_MO_CALL_WAIT_CIPHER_COMPLETE);
        cm_complete(l2); e = ul_event(seq++, 7, 11, 13, 8, 47790, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        deliver_sdcch(42); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&h2, &e) == 0 &&
               h2.call.state == GSM_MO_CALL_WAIT_SETUP);
        setup_12345(l2); e = ul_event(seq++, 7, 11, 13, 8, 47830, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        deliver_sdcch(43); rr_ack(l2, 2);
        e = ul_event(seq++, 7, 11, 13, 8, 47870, GSM_UL_LAPDM_RR, l2);
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        assert(h2.call.state == GSM_MO_CALL_WAIT_ALERTING_DWELL);
        deliver_sdcch(44); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&h2, &e) == 0);
        deliver_sdcch(45);
        assert(gsm_mo_call_p1_service_tick(&h2) == 1 &&
               h2.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT);
        /* Hold before the retuned bearer completes. */
        assert(gsm_mo_call_p1_set_answer_hold(&h2, 1));
        n = native_ua(8, 9015, 7, 11, 14, 1, 1);
        assert(gsm_mo_call_p1_service_native(&h2, &n) == 1);
        e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e, 7, 11, 14, 1);
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        assert(h2.traffic_assigned);
        traffic_sabm_l2(l2);
        e = ul_event(seq++, 7, 11, 14, 1, 9000, GSM_UL_LAPDM_SABM, l2);
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        assert(cobba_rf_facch_dl_candidate(9000, 0, &expected));
        for (retry_fn = 9008; retry_fn < 9100; ++retry_fn)
            if (cobba_rf_facch_dl_candidate(retry_fn, 0, &retry_expected)) break;
        assert(retry_fn < 9100 && retry_expected != expected);
        e = ul_event(seq++, 7, 11, 14, 1, retry_fn, GSM_UL_LAPDM_SABM, l2);
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        e = base(COBBA_RF_P1_UA, seq++); tuple(&e, 7, 11, 14, 1); e.block_fn = retry_expected;
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        assert(h2.call.traffic_link_admitted &&
               h2.call.target_stage == GSM_MO_CALL_TARGET_STAGE_UA);
        h2_queue = queue_count;
        h2_promote = target_promote_calls;
        assignment_complete(l2);
        e = ul_event(seq++, 7, 11, 14, 1, 9050, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        /* Promoted bearer stands, CONNECT withheld: the COMPLETE earns
         * an LAPDm RR acknowledgement on the traffic FACCH. */
        assert(h2.call.target_stage == GSM_MO_CALL_TARGET_STAGE_COMPLETE &&
               h2.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               h2.call.traffic_link_admitted && h2.pending.pending &&
               queue_count == h2_queue + 1u);
        assert(target_promote_calls == h2_promote + 1u &&
               h2.assignment_generation == PHYSICAL_TARGET_GENERATION);
        assert(last_facch.l2[0] == 0x01u && last_facch.l2[1] == 0x21u &&
               last_facch.l2[2] == 0x01u);
        test_answer_waits_for_rr_delivery(&h2, 1);
        test_answer_waits_for_rr_delivery(&h2, 0);
        e = facch_delivery(seq++, 8, 11, 14, h2.pending.delivery_fn, 0);
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        assert(h2.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               h2.call.target_stage == GSM_MO_CALL_TARGET_STAGE_COMPLETE &&
               !h2.pending.pending);
        /* Held supervisory RR absorbs behind no queue allocation. */
        rr_ack(l2, 0);
        e = ul_event(seq++, 8, 11, 14, 1, 49060, GSM_UL_LAPDM_RR, l2);
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        assert(h2.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               queue_count == h2_queue + 1u);
        /* Each retransmitted COMPLETE earns a fresh RR acknowledgement. */
        assignment_complete(l2);
        e = ul_event(seq++, 8, 11, 14, 1, 49070, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        assert(h2.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               queue_count == h2_queue + 2u);
        e = facch_delivery(seq++, 8, 11, 14, h2.pending.delivery_fn, 0);
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        assert(h2.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               !h2.pending.pending);
        /* Pre-answer handset clearing: fresh DISCONNECT (N(S)=1, N(R)=0)
         * releases with remote attribution. */
        disconnect_frame(l2, 0x02u);
        e = ul_event(seq++, 8, 11, 14, 1, 49080, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h2, &e));
        assert(h2.call.state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
               h2.call.tx_ns == 1u && h2.call.rx_ns == 2u);
        assert(h2.link_clear_remote);
        assert(last_facch.l2[3] == 0x13 && last_facch.l2[4] == 0x2d);
        assert(queue_count == h2_queue + 3u);
    }

    /* Full MANUAL journey on the same-timeslot bearer: PROCEEDING is
     * absorbed with no automatic ALERTING, the service admits ringing
     * explicitly, and the later CONNECT still waits for the remote
     * answer.  A long pre-answer wait simply repeats the RR
     * acknowledgement without state drift. */
    {
        GsmMoCallP1Adapter h3;
        unsigned h3_queue;
        h3.rf = &g_test_rf_state;
        queue_ok = 1;
        gsm_mo_call_p1_init(&h3, 650);
        assert(gsm_mo_call_p1_arm(&h3) == 1);
        assert(gsm_mo_call_p1_set_answer_hold(&h3, 1));
        e = base(COBBA_RF_P1_RACH, seq++); e.decoded = 1; e.block_fn = 67000;
        assert(gsm_mo_call_p1_service_event(&h3, &e));
        e = base(COBBA_RF_P1_AGCH, seq++); e.decoded = 0;
        assert(gsm_mo_call_p1_service_event(&h3, &e));
        e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e, 51, 11, 13, 8);
        assert(gsm_mo_call_p1_service_event(&h3, &e));
        sabm_l2(l2); e = ul_event(seq++, 51, 11, 13, 8, 67862, GSM_UL_LAPDM_SABM, l2);
        assert(gsm_mo_call_p1_service_event(&h3, &e));
        assert(gsm_ua_next_sdcch8_block(67862, &expected));
        e = base(COBBA_RF_P1_UA, seq++); tuple(&e, 51, 11, 13, 8); e.block_fn = expected;
        assert(gsm_mo_call_p1_service_event(&h3, &e));
        deliver_sdcch(51); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&h3, &e) == 0 &&
               h3.call.state == GSM_MO_CALL_WAIT_CIPHER_COMPLETE);
        cm_complete(l2); e = ul_event(seq++, 51, 11, 13, 8, 67790, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h3, &e));
        deliver_sdcch(52); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&h3, &e) == 0 &&
               h3.call.state == GSM_MO_CALL_WAIT_SETUP);
        setup_12345(l2); e = ul_event(seq++, 51, 11, 13, 8, 67830, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h3, &e));
        assert(h3.call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK);
        h3_queue = queue_count;
        deliver_sdcch(53);
        /* No automatic ringing under MANUAL: the PROCEEDING RR absorbs. */
        rr_ack(l2, 2);
        e = ul_event(seq++, 51, 11, 13, 8, 67870, GSM_UL_LAPDM_RR, l2);
        assert(gsm_mo_call_p1_service_event(&h3, &e));
        assert(h3.call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
               !h3.pending.pending && queue_count == h3_queue);
        e = ul_event(seq++, 51, 11, 13, 8, 67871, GSM_UL_LAPDM_RR, l2);
        assert(gsm_mo_call_p1_service_event(&h3, &e));
        assert(h3.call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
               queue_count == h3_queue);
        /* Remote ringing admitted: the exact automatic ALERTING airs. */
        test_stale_alerting_retry_clock(&h3);
        assert(gsm_mo_call_p1_emit_held_alerting(&h3, 67880));
        assert(h3.call.state == GSM_MO_CALL_WAIT_ALERTING_DWELL &&
               h3.call.answer_hold && h3.pending.pending);
        assert(last_sdcch.l2[3] == 0x13 && last_sdcch.l2[4] == 0x01);
        deliver_sdcch(54); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&h3, &e) == 0);
        assert(h3.alerting_delivered);
        deliver_sdcch(55);
        assert(gsm_mo_call_p1_service_tick(&h3) == 1 &&
               h3.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT);
        /* Assignment still holds CONNECT for the remote answer. */
        assignment_complete(l2);
        e = ul_event(seq++, 51, 11, 13, 8, 67900, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h3, &e));
        assert(h3.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
               !h3.call.traffic_link_admitted && h3.pending.pending);
        assert(last_sdcch.l2[0] == 0x01u && last_sdcch.l2[1] == 0x21u);
        deliver_sdcch(56); e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&h3, &e) == 0);
        assert(h3.call.traffic_link_admitted && !h3.pending.pending);
        /* A long pre-answer wait: reposts each earn their RR, no drift. */
        {
            unsigned rep;
            for (rep = 0u; rep < 3u; ++rep) {
                assignment_complete(l2);
                e = ul_event(seq++, 51, 11, 13, 8, 67910 + rep,
                             GSM_UL_LAPDM_I, l2);
                assert(gsm_mo_call_p1_service_event(&h3, &e));
                assert(h3.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
                       h3.call.traffic_link_admitted);
                deliver_sdcch(57 + rep);
                e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
                assert(gsm_mo_call_p1_service_event(&h3, &e) == 0);
                assert(h3.call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
                       !h3.pending.pending);
            }
        }
        /* Remote answer releases the exact unheld CONNECT. */
        assert(gsm_mo_call_p1_set_answer_hold(&h3, 0));
        test_stale_connect_retry_clock(&h3);
        assert(gsm_mo_call_p1_emit_held_connect(&h3, 67950));
        assert(h3.call.state == GSM_MO_CALL_WAIT_CONNECT_ACK);
        e = sdcch_facch_delivery(seq++, 51, 11, 13, h3.pending.delivery_fn);
        assert(gsm_mo_call_p1_service_event(&h3, &e));
        assert(h3.connect_delivered);
        connect_ack(l2);
        e = ul_event(seq++, 51, 11, 13, 8, 67960, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&h3, &e));
        e = sdcch_facch_delivery(seq++, 51, 11, 13, h3.pending.delivery_fn);
        assert(gsm_mo_call_p1_service_event(&h3, &e));
        assert(h3.active && h3.call.state == GSM_MO_CALL_ACTIVE);
    }

    test_native_observer_invariance();
    test_pre_answer_network_clear();
    test_pre_answer_handset_clear();
    puts("gsm_mo_call adapter: physical MO call flow, teardown, rearm, epochs, independent codec evidence PASS"); return 0;
}

/* Remote cancellation before answer: the relay hangs up while SETUP is
 * admitted but the handset has not answered.  The owner starts the
 * network clear; the adapter airs DISCONNECT-16 on the SDCCH (setup
 * still runs there), and the shared tail — RELEASE, channel release,
 * DISC/UA — closes the leg to RELEASED, radio idle, and a fresh
 * provision.  Queue failure at every teardown stage preserves the
 * prepared response for the next boundary. */
static void test_pre_answer_network_clear(void)
{
    GsmMoCallP1Adapter a;
    CobbaRfP1Event e;
    uint8_t l2[GSM_MO_CALL_FRAME_BYTES];
    uint32_t expected, anchor = 7900u, d;
    unsigned seq = 1, tx0, rx0;

    memset(&sdcch_ledger, 0, sizeof sdcch_ledger);
    memset(&facch_ledger, 0, sizeof facch_ledger);
    memset(&sacch_ledger, 0, sizeof sacch_ledger);
    memset(&native_state, 0, sizeof native_state);
    memset(&assignment_state, 0, sizeof assignment_state);
    memset(&codec_ledger, 0, sizeof codec_ledger);
    memset(&last_sdcch, 0, sizeof last_sdcch);
    memset(&last_facch, 0, sizeof last_facch);
    queue_ok = 1;
    queue_count = 0;
    a.rf = &g_test_rf_state;
    gsm_mo_call_p1_init(&a, 650);
    assert(gsm_mo_call_p1_arm(&a) == 1);
    e = base(COBBA_RF_P1_RACH, seq++); e.decoded = 1; e.block_fn = 7000;
    assert(gsm_mo_call_p1_service_event(&a, &e));
    e = base(COBBA_RF_P1_AGCH, seq++); e.decoded = 0;
    assert(gsm_mo_call_p1_service_event(&a, &e));
    e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e, 7, 11, 13, 8);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    sabm_l2(l2);
    e = ul_event(seq++, 7, 11, 13, 8, 27862, GSM_UL_LAPDM_SABM, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(gsm_ua_next_sdcch8_block(27862, &expected) && expected == 27897);
    e = base(COBBA_RF_P1_UA, seq++); tuple(&e, 7, 11, 13, 8);
    e.block_fn = expected;
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(a.call.state == GSM_MO_CALL_WAIT_CIPHER_COMMAND);
    queue_ok = 0;
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_CIPHER_COMMAND &&
           a.pending.pending);
    queue_ok = 1;
    deliver_sdcch(1);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_CIPHER_COMPLETE &&
           !a.pending.pending);
    cm_complete(l2);
    e = ul_event(seq++, 7, 11, 13, 8, 7790, GSM_UL_LAPDM_I, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    deliver_sdcch(2);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_SETUP && !a.pending.pending);
    setup_12345(l2);
    e = ul_event(seq++, 7, 11, 13, 8, 7830, GSM_UL_LAPDM_I, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(a.call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
           a.pending.pending);
    deliver_sdcch(3);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
           !a.pending.pending && !a.traffic_assigned);
    tx0 = a.call.tx_ns;
    rx0 = a.call.rx_ns;
    unsigned nq = queue_count;

    /* Backpressure at the DISCONNECT origination preserves the prepared
     * result; the next boundary retries it unchanged. */
    queue_ok = 0;
    assert(gsm_mo_call_p1_start_network_clear(&a, anchor) == 0);
    assert(a.call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
           a.retry_valid &&
           a.retry_kind == PENDING_SDCCH_NETWORK_DISCONNECT &&
           a.retry_uplink_fn == anchor);
    queue_ok = 1;
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY &&
           !a.retry_valid && a.pending.pending);
    assert(queue_count == nq + 1u);
    {
        uint8_t f1 = (uint8_t)(((tx0 & 7u) << 1) | ((rx0 & 7u) << 5));
        assert(gsm_ua_next_sdcch8_block(anchor, &d));
        assert(last_sdcch.l2[0] == 0x03u && last_sdcch.l2[1] == f1 &&
               last_sdcch.l2[2] == 0x15u && last_sdcch.l2[4] == 0x25u &&
               last_sdcch.l2[5] == 0x02u && last_sdcch.l2[6] == 0xe0u &&
               last_sdcch.l2[7] == 0x90u &&
               last_sdcch.block_fn == d);
    }
    assert(a.network_disconnect_result_pending && a.link_clear_local == 1u);

    /* Delivery steps to WAIT_NETWORK_RELEASE; the handset RELEASE
     * answers on the SDCCH. */
    deliver_sdcch(4);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE &&
           !a.pending.pending && !a.network_disconnect_result_pending);
    test_mo_cc_silence(&a);
    {
        uint8_t ctl = (uint8_t)(((a.call.rx_ns & 7u) << 1) |
                                ((a.call.tx_ns & 7u) << 5));
        release_frame(l2, ctl);
        queue_ok = 0;
        e = ul_event(seq++, 7, 11, 13, 8, 7910, GSM_UL_LAPDM_I, l2);
        assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
               a.call.state == GSM_MO_CALL_WAIT_NETWORK_RELEASE &&
               a.retry_valid &&
               a.retry_kind == PENDING_SDCCH_NETWORK_RELEASE_COMPLETE);
        queue_ok = 1;
        e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
        assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
               a.call.state ==
                   GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY &&
               !a.retry_valid && a.pending.pending);
        assert(queue_count == nq + 2u);
        assert(last_sdcch.l2[2] == 0x09u &&
               last_sdcch.l2[4] == 0x2au);
    }

    /* Delivery admits the RELEASE COMPLETE and auto-queues the RR
     * Channel Release on the SDCCH. */
    queue_ok = 0;
    deliver_sdcch(5);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
           !a.pending.pending && a.retry_valid &&
           a.retry_kind == PENDING_SDCCH_NETWORK_CHANNEL_RELEASE);
    queue_ok = 1;
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state ==
               GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY &&
           !a.retry_valid && a.pending.pending);
    assert(queue_count == nq + 3u);
    assert(last_sdcch.l2[2] == 0x0du && last_sdcch.l2[4] == 0x0du);

    /* Delivery releases the channel; the handset DISC closes the LAPDm
     * link and the UA answers on the SDCCH. */
    deliver_sdcch(6);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_DISC && !a.pending.pending);
    traffic_sabm_l2(l2);
    l2[1] = 0x53u;
    queue_ok = 0;
    e = ul_event(seq++, 7, 11, 13, 8, 7920, GSM_UL_LAPDM_DISC, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_DISC &&
           a.retry_valid &&
           a.retry_kind == PENDING_SDCCH_NETWORK_UA);
    queue_ok = 1;
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_UA_DELIVERY &&
           !a.retry_valid && a.pending.pending);
    assert(queue_count == nq + 4u);
    deliver_sdcch(7);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_RELEASED && !a.pending.pending &&
           !a.network_channel_release_result_pending &&
           !a.ua_result_pending && !a.traffic_assigned);

    /* Radio idle: the released endpoint rearms, and a subsequent
     * prelude with a strictly newer assignment is admitted as a
     * fresh call. */
    assert(gsm_mo_call_p1_rearm(&a, 1) == 1);
    assert(a.call.state == GSM_MO_CALL_READY);
    e = base(COBBA_RF_P1_RACH, seq++); e.decoded = 1; e.block_fn = 9600;
    assert(gsm_mo_call_p1_service_event(&a, &e));
    e = base(COBBA_RF_P1_AGCH, seq++); e.decoded = 0;
    assert(gsm_mo_call_p1_service_event(&a, &e));
    e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e, 9, 11, 13, 8);
    assert(gsm_mo_call_p1_service_event(&a, &e) &&
           a.assigned && a.assignment_generation == 9u);
    puts("mo-adapter: pre-answer SDCCH clear, tail, readmit PASS");
}

/* Handset cancellation before answer: the user ends the call while it
 * is ringing (alerting dwell on the SDCCH).  The handset DISCONNECT
 * must run the normal DISCONNECT/RELEASE exchange on the setup bearer
 * — RELEASE, RELEASE COMPLETE, Channel Release, DISC/UA — to
 * RELEASED.  (Before this path existed, the FSM dropped the frame as
 * out-of-order and the leg survived until the relay's offer expiry.) */
static void test_pre_answer_handset_clear(void)
{
    GsmMoCallP1Adapter a;
    CobbaRfP1Event e;
    uint8_t l2[GSM_MO_CALL_FRAME_BYTES];
    uint32_t expected;
    unsigned seq = 1;

    memset(&sdcch_ledger, 0, sizeof sdcch_ledger);
    memset(&facch_ledger, 0, sizeof facch_ledger);
    memset(&sacch_ledger, 0, sizeof sacch_ledger);
    memset(&native_state, 0, sizeof native_state);
    memset(&assignment_state, 0, sizeof assignment_state);
    memset(&codec_ledger, 0, sizeof codec_ledger);
    memset(&last_sdcch, 0, sizeof last_sdcch);
    memset(&last_facch, 0, sizeof last_facch);
    queue_ok = 1;
    queue_count = 0;
    a.rf = &g_test_rf_state;
    gsm_mo_call_p1_init(&a, 650);
    assert(gsm_mo_call_p1_arm(&a) == 1);
    e = base(COBBA_RF_P1_RACH, seq++); e.decoded = 1; e.block_fn = 7000;
    assert(gsm_mo_call_p1_service_event(&a, &e));
    e = base(COBBA_RF_P1_AGCH, seq++); e.decoded = 0;
    assert(gsm_mo_call_p1_service_event(&a, &e));
    e = base(COBBA_RF_P1_ASSIGNMENT, seq++); tuple(&e, 7, 11, 13, 8);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    sabm_l2(l2);
    e = ul_event(seq++, 7, 11, 13, 8, 27862, GSM_UL_LAPDM_SABM, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(gsm_ua_next_sdcch8_block(27862, &expected) && expected == 27897);
    e = base(COBBA_RF_P1_UA, seq++); tuple(&e, 7, 11, 13, 8);
    e.block_fn = expected;
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(a.call.state == GSM_MO_CALL_WAIT_CIPHER_COMMAND);
    deliver_sdcch(1);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_CIPHER_COMPLETE &&
           !a.pending.pending);
    cm_complete(l2);
    e = ul_event(seq++, 7, 11, 13, 8, 7790, GSM_UL_LAPDM_I, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    deliver_sdcch(2);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_SETUP && !a.pending.pending);
    setup_12345(l2);
    e = ul_event(seq++, 7, 11, 13, 8, 7830, GSM_UL_LAPDM_I, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(a.call.state == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
           a.pending.pending);
    deliver_sdcch(3);
    rr_ack(l2, 2);
    e = ul_event(seq++, 7, 11, 13, 8, 7870, GSM_UL_LAPDM_RR, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(a.call.state == GSM_MO_CALL_WAIT_ALERTING_DWELL &&
           a.pending.pending);

    /* The End key: handset DISCONNECT at the live counters.  The
     * RELEASE is prepared for the SDCCH and committed; the leg is
     * attributed to the handset. */
    {
        uint8_t ctl = (uint8_t)(((a.call.tx_ns & 7u) << 5) |
                                ((a.call.rx_ns & 7u) << 1));
        disconnect_frame(l2, ctl);
    }
    e = ul_event(seq++, 7, 11, 13, 8, 7900, GSM_UL_LAPDM_I, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(a.call.state == GSM_MO_CALL_WAIT_RELEASE_DELIVERY &&
           a.pending.pending &&
           a.pending.kind == PENDING_SDCCH_RELEASE &&
           a.release_result_pending && a.link_clear_remote == 1u);
    assert(last_sdcch.l2[4] == 0x2du);

    /* RELEASE delivery: tail steps to WAIT_RELEASE_COMPLETE. */
    deliver_sdcch(4);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_RELEASE_COMPLETE &&
           !a.pending.pending && !a.release_result_pending);

    test_mo_cc_silence(&a);
    /* Handset RELEASE COMPLETE: Channel Release queues on the SDCCH. */
    {
        uint8_t ctl = (uint8_t)(((a.call.tx_ns & 7u) << 5) |
                                ((a.call.rx_ns & 7u) << 1));
        memset(l2, GSM_MO_CALL_FILL, sizeof l2);
        l2[0] = 1; l2[1] = ctl; l2[2] = 9; l2[3] = 0x93; l2[4] = 0x2a;
    }
    e = ul_event(seq++, 7, 11, 13, 8, 7950, GSM_UL_LAPDM_I, l2);
    assert(gsm_mo_call_p1_service_event(&a, &e));
    assert(a.call.state == GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY &&
           a.pending.pending &&
           a.pending.kind == PENDING_SDCCH_CHANNEL_RELEASE &&
           a.channel_release_result_pending);

    /* Channel Release delivery: WAIT_DISC. */
    deliver_sdcch(5);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_DISC &&
           !a.pending.pending && !a.channel_release_result_pending);

    /* Handset DISC: UA on the SDCCH closes the leg. */
    test_mo_release_silence_timer(&a);
    traffic_sabm_l2(l2);
    l2[1] = 0x53u;
    e = ul_event(seq++, 7, 11, 13, 8, 8000, GSM_UL_LAPDM_DISC, l2);
    (void)gsm_mo_call_p1_service_event(&a, &e);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_WAIT_UA_DELIVERY &&
           a.pending.pending &&
           a.pending.kind == PENDING_SDCCH_NETWORK_UA &&
           a.ua_result_pending);
    deliver_sdcch(6);
    e = base(COBBA_RF_P1_PAGE, seq++); e.decoded = 1;
    assert(gsm_mo_call_p1_service_event(&a, &e) == 0 &&
           a.call.state == GSM_MO_CALL_RELEASED &&
           !a.pending.pending && !a.ua_result_pending);
    puts("mo-adapter: pre-answer handset clear (dwell DISCONNECT) PASS");
}
