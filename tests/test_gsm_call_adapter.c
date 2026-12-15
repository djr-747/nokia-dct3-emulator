#include "harness/scenarios/gsm_call_adapter.h"
#include "mad2/cobba.h"
#include "gsm/l2/gsm_ua.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int queued_page;
static unsigned queue_page_calls;
static int queue_enabled = 1;
static unsigned queue_calls;
static CobbaRfSdcchDlRequest queued[8];
static unsigned facch_queue_calls;
static CobbaRfFacchDlRequest facch_queued[8];
static unsigned facch_chain_queue_calls;
static CobbaRfFacchDlRequest facch_chain_queued[8];
/* Fixture models a live predecessor on the single DL slot: the transport
 * admits a chained successor only behind pending/airborne bursts. */
static unsigned facch_chain_busy;
static unsigned sacch_queue_calls;
static CobbaRfSacchDlRequest sacch_queued[8];
static GsmBtsSacchDl sacch_ledger;
static unsigned sacch_ledger_calls;
static unsigned sacch_expire_on_read;
static GsmBtsFacchDl facch_ledger;
static GsmBtsSdcchDl sdcch_ledger;
static GsmBtsPage page_ledger;
static unsigned baseline_calls;
static GsmBtsCodecFrame codec_frame;
static uint64_t fake_p1_generation;
static unsigned fake_p1_pop_calls;
static unsigned fake_p1_pending;
static unsigned fake_p1_bump_on_pop;
static CobbaRfP1Event fake_p1_event;
static unsigned rx_assignment_install_count; static GsmBtsRxAssignment rx_assignment_install_last;
/* Faithful FACCH air-time gate (off unless a test arms it): the real
 * transport maps every DL candidate into the immutable air epoch and
 * rejects past-FN blocks.  Existing tests leave this disarmed. */
static unsigned facch_live_fn_valid;
static uint32_t facch_live_fn;

static int test_fn_after(uint32_t newer, uint32_t older)
{
    uint32_t delta = (newer + GSM_UA_FN_MODULUS - older) % GSM_UA_FN_MODULUS;
    return delta != 0u && delta < GSM_UA_FN_MODULUS / 2u;
}

/* Controllable BTS air clock for originated-scheduling tests. */
static uint64_t fake_live_qs;

uint64_t cobba_rf_rach_scheduled_qs(GsmBtsState *bts, uint32_t bts_phase_qs)
{
    (void)bts;
    (void)bts_phase_qs;
    return fake_live_qs;
}

uint64_t cobba_rf_p1_generation(CobbaRadio *radio)
{
    (void)radio; return fake_p1_generation;
}

int cobba_rf_p1_stream_pop(CobbaRfOwner *o, CobbaRfP1Event *out)
{
    (void)o;
    ++fake_p1_pop_calls;
    if (!out || !fake_p1_pending)
        return 0;
    *out = fake_p1_event;
    --fake_p1_pending;
    if (fake_p1_bump_on_pop) {
        ++fake_p1_generation;
        --fake_p1_bump_on_pop;
    }
    return 1;
}

static CobbaRfState g_test_rf_state;

static void set_live_tch_assignment(uint32_t generation)
{
    GsmBtsRxAssignment *rx = &g_test_rf_state.radio.rx_assignment;

    memset(rx, 0, sizeof *rx);
    rx->generation = generation;
    rx->config_epoch = 11u;
    rx->valid = rx->locked = rx->config_frozen = 1u;
    rx->channel_type = 1u;
    rx->tn = 1u;
    rx->subslot = 0u;
    rx->tsc = 5u;
    rx->arfcn = 1u;
    rx->bsic = 5u;
    rx->source_seq = 400u + generation;
    rx->transaction_seq = 600u + generation;
    g_test_rf_state.bts.epoch = 11u;
    g_test_rf_state.bts.frozen = 1u;
    g_test_rf_state.bts.assignment_generation = generation;
}

void cobba_rf_bts_rx_assignment_install(CobbaRfOwner *o, const GsmBtsRxAssignment *assignment)
{
    (void)o;
    ++rx_assignment_install_count;
    if (assignment)
        rx_assignment_install_last = *assignment;
}

void cobba_rf_codec_frame_ledger(CobbaRfOwner *o, GsmBtsCodecFrame *out)
{
    (void)o;
    if (out)
        *out = codec_frame;
}

void cobba_rf_p1_stream_baseline(CobbaRfOwner *o)
{
    (void)o;
    ++baseline_calls;
}

void cobba_rf_facch_dl_ledger(CobbaRfOwner *o, GsmBtsFacchDl *out)
{
    (void)o;
    if (out)
        *out = facch_ledger;
}

void cobba_rf_sdcch_dl_ledger(CobbaRfOwner *o, GsmBtsSdcchDl *out)
{
    (void)o;
    if (out)
        *out = sdcch_ledger;
}

void cobba_rf_page_ledger(CobbaRfOwner *o, GsmBtsPage *out)
{
    (void)o;
    if (out)
        *out = page_ledger;
}

/* Explicit absent-RF double for the consolidated RACH ledger seam (only the
 * env-gated P1 stream trace reads it). Reports an empty ledger like the old
 * missing seam did, but says so loudly instead of failing silent. */
void cobba_rf_rach_ledger(CobbaRfOwner *o, GsmBtsRach *out)
{
    (void)o;
    fprintf(stderr, "[test-double] cobba_rf_rach_ledger: absent-RF stub, empty ledger\n");
    if (out)
        memset(out, 0, sizeof *out);
}

int cobba_rf_bts_queue_page(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, int bts_on, int bts_locked, uint32_t bts_phase_qs, const char *imsi)
{
    (void)bts; (void)radio; (void)handset; (void)bts_on; (void)bts_locked; (void)bts_phase_qs; queued_page = imsi && !strcmp(imsi, "123456789");
    ++queue_page_calls;
    return queued_page;
}

int cobba_rf_bts_queue_sdcch_dl(CobbaRfOwner *o, const CobbaRfSdcchDlRequest *request)
{
    (void)o;
    if (!request || !queue_enabled || queue_calls >= 8u)
        return 0;
    queued[queue_calls++] = *request;
    return 1;
}

int cobba_rf_bts_queue_facch_dl(CobbaRfOwner *o, const CobbaRfFacchDlRequest *request)
{
    (void)o;
    if (!request || !queue_enabled || facch_queue_calls >= 8u)
        return 0;
    if (facch_live_fn_valid && !test_fn_after(request->block_fn, facch_live_fn))
        return 0;
    facch_queued[facch_queue_calls++] = *request;
    return 1;
}

int cobba_rf_bts_queue_facch_dl_chained(CobbaRfOwner *o, const CobbaRfFacchDlRequest *request)
{
    (void)o;
    if (!request || !queue_enabled || !facch_chain_busy || facch_chain_queue_calls >= 8u)
        return 0;
    facch_chain_queued[facch_chain_queue_calls++] = *request;
    return 1;
}

/* Staged-block double: this fixture has no burst geometry, so it reports
 * the seam absent and the adapter retains the candidate block. */
int cobba_rf_bts_facch_dl_staged_block_fn(CobbaRfOwner *o, uint32_t *block_fn)
{
    (void)o; (void)block_fn;
    return 0;
}

int cobba_rf_facch_dl_candidate(uint32_t uplink_block_fn, unsigned ordinal,
                                uint32_t *block_fn)
{
    uint32_t candidate;

    if (!block_fn || uplink_block_fn >= GSM_UA_FN_MODULUS || ordinal >= 40u)
        return 0;
    candidate = (uplink_block_fn + 11u) % GSM_UA_FN_MODULUS;
    for (;;) {
        unsigned mod26 = candidate % 26u;
        unsigned traffic_ordinal = mod26 < 12u ? mod26 : mod26 - 1u;

        if (mod26 != 12u && mod26 != 25u &&
            (traffic_ordinal & 3u) == 0u)
            break;
        candidate = (candidate + 1u) % GSM_UA_FN_MODULUS;
    }
    while (ordinal--) {
        unsigned rows = 0u;

        while (rows < 4u) {
            candidate = (candidate + 1u) % GSM_UA_FN_MODULUS;
            if (candidate % 26u != 12u && candidate % 26u != 25u)
                ++rows;
        }
    }
    *block_fn = candidate;
    return 1;
}

int cobba_rf_facch_dl_delivery_fn(uint32_t block_fn, uint32_t *delivery_fn)
{
    uint32_t fn;
    unsigned rows = 0u;

    if (!delivery_fn || block_fn >= GSM_UA_FN_MODULUS)
        return 0;
    fn = block_fn;
    while (rows < 8u) {
        if (fn % 26u != 12u && fn % 26u != 25u) {
            if (++rows == 8u)
                break;
        }
        fn = (fn + 1u) % GSM_UA_FN_MODULUS;
    }
    *delivery_fn = fn;
    return 1;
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

const GsmBtsSacchDl *cobba_rf_sacch_dl_ledger(CobbaRfOwner *o, GsmBtsSacchDl *out)
{
    (void)o;
    ++sacch_ledger_calls;
    if (sacch_expire_on_read) {
        sacch_expire_on_read = 0u;
        sacch_ledger.pending = sacch_ledger.air_pending = 0u;
        ++sacch_ledger.delivered;
    }
    if (out)
        *out = sacch_ledger;
    return &sacch_ledger;
}

int cobba_rf_bts_build_sacch_si(CobbaRfOwner *o, unsigned si, uint8_t out[23])
{
    (void)o;
    if (!out || (si != 5u && si != 6u))
        return 0;
    memset(out, 0x2Bu, 23u);
    out[0] = 0x00u;
    out[1] = 0x00u;
    out[2] = 0x03u;
    out[3] = 0x03u;
    out[4] = 0x06u;
    out[5] = si == 5u ? 0x1Du : 0x1Eu;
    return 1;
}

int cobba_rf_bts_queue_sacch_dl(CobbaRfOwner *o, const CobbaRfSacchDlRequest *request)
{
    (void)o;
    if (!request || !queue_enabled || sacch_ledger.pending ||
        sacch_ledger.air_pending || sacch_queue_calls >= 8u)
        return 0;
    sacch_queued[sacch_queue_calls++] = *request;
    ++sacch_ledger.request_count;
    ++sacch_ledger.seq;
    sacch_ledger.pending = 1u;
    sacch_ledger.source_seq = request->source_seq;
    sacch_ledger.uplink_block_fn = request->uplink_block_fn;
    memcpy(sacch_ledger.l2, request->l2, sizeof sacch_ledger.l2);
    return 1;
}

typedef struct {
    GsmCallP1Evidence e[32];
    unsigned n;
    unsigned i;
} EvidenceQueue;

static int next(void *opaque, GsmCallP1Evidence *out)
{
    EvidenceQueue *q = opaque;
    if (!q || !out || q->i == q->n)
        return 0;
    *out = q->e[q->i++];
    return 1;
}

static GsmCallP1Evidence evidence(GsmCallP1EvidenceType type, uint64_t seq)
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

static void traffic_identity(GsmCallP1Evidence *e)
{
    identity(e);
    e->assignment_generation = 8;
    e->native_config_epoch = 14;
    e->channel_type = 1;
    e->subslot = 0;
}

static void sabm(GsmCallP1Evidence *e, uint32_t block_fn)
{
    static const uint8_t frame[GSM_MT_CALL_FRAME_BYTES] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
        0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B
    };
    e->type = GSM_CALL_P1_EVIDENCE_UL;
    e->block_fn = block_fn;
    e->ul.meta.block_fn = block_fn;
    e->ul.meta.cfg_epoch = e->assignment_generation;
    e->ul.meta.source_seq = 100 + block_fn;
    e->ul.meta.arfcn = 1;
    e->ul.meta.bsic = 5;
    e->ul.meta.tn = 1;
    e->ul.meta.subslot = 0;
    e->ul.meta.tsc = 5;
    e->ul.decode_result = GSM_UL_DECODE_OK;
    e->ul.lapdm.kind = GSM_UL_LAPDM_SABM;
    e->ul.lapdm.sapi = 0;
    memcpy(e->ul.l2, frame, sizeof frame);
}

static void i_frame(GsmCallP1Evidence *e, uint64_t seq, uint32_t block_fn,
                    uint8_t control, uint8_t message)
{
    memset(e, 0, sizeof *e);
    e->type = GSM_CALL_P1_EVIDENCE_UL;
    e->sequence = seq;
    e->valid = 1;
    identity(e);
    e->block_fn = block_fn;
    e->ul.meta.block_fn = block_fn;
    e->ul.meta.cfg_epoch = e->assignment_generation;
    e->ul.meta.source_seq = 100 + block_fn;
    e->ul.meta.arfcn = 1;
    e->ul.meta.bsic = 5;
    e->ul.meta.tn = 1;
    e->ul.meta.subslot = 0;
    e->ul.meta.tsc = 5;
    e->ul.decode_result = GSM_UL_DECODE_OK;
    e->ul.lapdm.kind = GSM_UL_LAPDM_I;
    e->ul.lapdm.sapi = 0;
    memset(e->ul.l2, GSM_MT_CALL_FILL, sizeof e->ul.l2);
    e->ul.l2[0] = 0x01;
    e->ul.l2[1] = control;
    e->ul.l2[3] = 0x83;
    e->ul.l2[4] = message;
    if (message == 0x08u) {
        e->ul.l2[2] = 0x2d;
        e->ul.l2[5] = 4; e->ul.l2[6] = 4; e->ul.l2[7] = 0x60;
        e->ul.l2[8] = 2; e->ul.l2[9] = 0; e->ul.l2[10] = 0x81;
        e->ul.l2[11] = 0x15; e->ul.l2[12] = 1; e->ul.l2[13] = 1;
    } else {
        e->ul.l2[2] = 0x09;
    }
}

static void traffic_sabm(GsmCallP1Evidence *e, uint64_t seq,
                         uint32_t block_fn)
{
    memset(e, 0, sizeof *e);
    e->type = GSM_CALL_P1_EVIDENCE_UL;
    e->sequence = seq;
    e->valid = 1;
    traffic_identity(e);
    e->block_fn = block_fn;
    e->ul.meta.block_fn = block_fn;
    e->ul.meta.cfg_epoch = e->assignment_generation;
    e->ul.meta.source_seq = 200u + block_fn;
    e->ul.meta.arfcn = 1;
    e->ul.meta.bsic = 5;
    e->ul.meta.tn = 1;
    e->ul.meta.subslot = 0;
    e->ul.meta.tsc = 5;
    e->ul.decode_result = GSM_UL_DECODE_OK;
    e->ul.lapdm.kind = GSM_UL_LAPDM_SABM;
    e->ul.lapdm.sapi = 0;
    memset(e->ul.l2, GSM_MT_CALL_FILL, sizeof e->ul.l2);
    e->ul.l2[0] = 0x01;
    e->ul.l2[1] = 0x3f;
    e->ul.l2[2] = 0x01;
}

static void assignment_complete_frame(GsmCallP1Evidence *e, uint64_t seq,
                                      uint32_t block_fn)
{
    memset(e, 0, sizeof *e);
    e->type = GSM_CALL_P1_EVIDENCE_UL;
    e->sequence = seq;
    e->valid = 1;
    traffic_identity(e);
    e->block_fn = block_fn;
    e->ul.meta.block_fn = block_fn;
    e->ul.meta.cfg_epoch = e->assignment_generation;
    e->ul.meta.source_seq = 300u + block_fn;
    e->ul.meta.arfcn = 1;
    e->ul.meta.bsic = 5;
    e->ul.meta.tn = 1;
    e->ul.meta.subslot = 0;
    e->ul.meta.tsc = 5;
    e->ul.decode_result = GSM_UL_DECODE_OK;
    e->ul.lapdm.kind = GSM_UL_LAPDM_I;
    e->ul.lapdm.sapi = 0;
    memset(e->ul.l2, GSM_MT_CALL_FILL, sizeof e->ul.l2);
    e->ul.l2[0] = 0x01;
    e->ul.l2[1] = 0x00;
    e->ul.l2[2] = 0x0d;
    e->ul.l2[3] = 0x06;
    e->ul.l2[4] = 0x29;
    e->ul.l2[5] = 0x00;
}

static void connect_frame(GsmCallP1Evidence *e, uint64_t seq,
                          uint32_t block_fn, uint8_t control)
{
    assignment_complete_frame(e, seq, block_fn);
    e->ul.meta.source_seq = 400u + block_fn;
    memset(e->ul.l2, GSM_MT_CALL_FILL, sizeof e->ul.l2);
    e->ul.l2[0] = 0x01u;
    e->ul.l2[1] = control;
    e->ul.l2[2] = 0x09u;
    e->ul.l2[3] = 0x83u;
    e->ul.l2[4] = 0x07u;
}

static void facch_delivery_frame(GsmCallP1Evidence *e, uint64_t seq,
                                 const CobbaRfFacchDlRequest *request)
{
    assert(e != NULL && request != NULL);
    memset(e, 0, sizeof *e);
    e->type = GSM_CALL_P1_EVIDENCE_FACCH_DL;
    e->sequence = seq;
    e->valid = 1u;
    traffic_identity(e);
    e->block_fn = request->block_fn;
    assert(cobba_rf_facch_dl_delivery_fn(request->block_fn,
                                         &e->delivery_fn));
    e->ul.meta = request->meta;
    memcpy(e->ul.l2, request->l2, sizeof e->ul.l2);
}

static void traffic_svc_marker(GsmCallP1Evidence *e, uint64_t seq)
{
    memset(e, 0, sizeof *e);
    e->type = GSM_CALL_P1_EVIDENCE_TRAFFIC_SVC;
    e->sequence = seq;
    e->valid = 1u;
    traffic_identity(e);
}

/* The handset's acknowledgement poll of the network's outstanding I-frame:
 * S-format RR, P=1, N(R)=1, zero-length information over fill. */
static void rr_poll_frame(GsmCallP1Evidence *e, uint64_t seq,
                          uint32_t block_fn)
{
    assignment_complete_frame(e, seq, block_fn);
    memset(e->ul.l2, GSM_MT_CALL_FILL, sizeof e->ul.l2);
    e->ul.l2[0] = 0x03u;
    e->ul.l2[1] = 0x21u;
    e->ul.l2[2] = 0x01u;
    e->ul.lapdm.kind = GSM_UL_LAPDM_RR;
}

static void disconnect_frame(GsmCallP1Evidence *e, uint64_t seq,
                             uint32_t block_fn)
{
    assignment_complete_frame(e, seq, block_fn);
    e->ul.meta.source_seq = 500u + block_fn;
    memset(e->ul.l2, GSM_MT_CALL_FILL, sizeof e->ul.l2);
    e->ul.l2[0] = 0x01u;
    e->ul.l2[1] = 0x24u;
    e->ul.l2[2] = 0x15u;
    e->ul.l2[3] = 0x83u;
    e->ul.l2[4] = 0x65u;
    e->ul.l2[5] = 0x02u;
    e->ul.l2[6] = 0xe0u;
    e->ul.l2[7] = 0x90u;
}

static void release_complete_frame(GsmCallP1Evidence *e, uint64_t seq,
                                   uint32_t block_fn)
{
    assignment_complete_frame(e, seq, block_fn);
    e->ul.meta.source_seq = 600u + block_fn;
    memset(e->ul.l2, GSM_MT_CALL_FILL, sizeof e->ul.l2);
    e->ul.l2[0] = 0x01u;
    e->ul.l2[1] = 0x46u;
    e->ul.l2[2] = 0x09u;
    e->ul.l2[3] = 0x83u;
    e->ul.l2[4] = 0x2au;
}

static void disc_frame(GsmCallP1Evidence *e, uint64_t seq,
                       uint32_t block_fn)
{
    assignment_complete_frame(e, seq, block_fn);
    e->ul.meta.source_seq = 700u + block_fn;
    e->ul.lapdm.kind = GSM_UL_LAPDM_DISC;
    memset(e->ul.l2, GSM_MT_CALL_FILL, sizeof e->ul.l2);
    e->ul.l2[0] = 0x01u;
    e->ul.l2[1] = 0x53u;
    e->ul.l2[2] = 0x01u;
}

/* Live NSE-1 pre-answer reject in WAIT_CONNECT: CC DISCONNECT, user busy
 * (cause 17), base message type 0x25. */
static void disconnect17_frame(GsmCallP1Evidence *e, uint64_t seq,
                               uint32_t block_fn)
{
    assignment_complete_frame(e, seq, block_fn);
    e->ul.meta.source_seq = 500u + block_fn;
    memset(e->ul.l2, GSM_MT_CALL_FILL, sizeof e->ul.l2);
    e->ul.l2[0] = 0x01u;
    e->ul.l2[1] = 0x02u;
    e->ul.l2[2] = 0x15u;
    e->ul.l2[3] = 0x83u;
    e->ul.l2[4] = 0x25u;
    e->ul.l2[5] = 0x02u;
    e->ul.l2[6] = 0xe0u;
    e->ul.l2[7] = 0x91u;
}

/* Pre-answer RELEASE COMPLETE answering our RELEASE: the N(SD) toggle puts
 * the fourth MS CC message at 0x6A (live: `01 24 09 83 6A`, P=0). */
static void release_complete_6a_frame(GsmCallP1Evidence *e, uint64_t seq,
                                      uint32_t block_fn)
{
    assignment_complete_frame(e, seq, block_fn);
    e->ul.meta.source_seq = 600u + block_fn;
    memset(e->ul.l2, GSM_MT_CALL_FILL, sizeof e->ul.l2);
    e->ul.l2[0] = 0x01u;
    e->ul.l2[1] = 0x24u;
    e->ul.l2[2] = 0x09u;
    e->ul.l2[3] = 0x83u;
    e->ul.l2[4] = 0x6au;
}

/* Handset RELEASE answering network clearing (T301 DISCONNECT). */
static void release_ms_frame(GsmCallP1Evidence *e, uint64_t seq,
                             uint32_t block_fn)
{
    assignment_complete_frame(e, seq, block_fn);
    e->ul.meta.source_seq = 650u + block_fn;
    memset(e->ul.l2, GSM_MT_CALL_FILL, sizeof e->ul.l2);
    e->ul.l2[0] = 0x01u;
    e->ul.l2[1] = 0x22u;
    e->ul.l2[2] = 0x09u;
    e->ul.l2[3] = 0x83u;
    e->ul.l2[4] = 0x2du;
}

static NativeD2mReport native_report(uint64_t seq)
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
    r.sequence = seq;
    r.head_advanced = 1;
    r.op = 0x80;
    r.len = 33;
    r.assignment_generation = 7;
    r.config_epoch = 11;
    r.native_config_epoch = 13;
    r.assignment_valid = r.config_valid = r.native_config_valid = 1;
    r.arfcn = 1;
    r.bsic = 5;
    r.channel_type = 8;
    r.tn = 1;
    r.subslot = 0;
    r.tsc = 5;
    r.arfcn_valid = r.bsic_valid = r.channel_type_valid = 1;
    r.tn_valid = r.subslot_valid = r.tsc_valid = 1;
    r.fn = 7755;
    r.fn_valid = 1;
    memset(r.body, GSM_MT_CALL_FILL, sizeof r.body);
    r.body[0] = 0x80;
    r.body[1] = 5;
    r.body[3] = (uint8_t)(r.fn >> 16);
    r.body[4] = (uint8_t)(r.fn >> 8);
    r.body[5] = (uint8_t)r.fn;
    r.body[6] = 0;
    r.body[7] = 1;
    memcpy(r.body + 10, ua, sizeof ua);
    return r;
}

static NativeD2mReport traffic_native_report(uint64_t seq, uint32_t fn)
{
    static const uint8_t sabm_l2[GSM_MT_CALL_FRAME_BYTES] = {
        0x01, 0x3F, 0x01,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B,
    };
    NativeD2mReport r;
    uint8_t ua[GSM_MT_CALL_FRAME_BYTES];

    memset(&r, 0, sizeof r);
    assert(gsm_ua_build_from_sabm(sabm_l2, ua));
    r.sequence = seq;
    r.head_advanced = 1;
    r.head_before = 30;
    r.head_after = 31;
    r.op = 0x80;
    r.len = 33;
    r.assignment_generation = 8;
    r.config_epoch = 11;
    r.native_config_epoch = 14;
    r.assignment_valid = r.config_valid = r.native_config_valid = 1;
    r.arfcn = 1;
    r.bsic = 5;
    r.channel_type = 1;
    r.tn = 1;
    r.subslot = 0;
    r.tsc = 5;
    r.arfcn_valid = r.bsic_valid = r.channel_type_valid = 1;
    r.tn_valid = r.subslot_valid = r.tsc_valid = 1;
    r.fn = fn;
    r.fn_valid = 1;
    memset(r.body, GSM_MT_CALL_FILL, sizeof r.body);
    r.body[0] = 0xB0;
    r.body[1] = 5;
    r.body[3] = (uint8_t)(fn >> 16);
    r.body[4] = (uint8_t)(fn >> 8);
    r.body[5] = (uint8_t)fn;
    r.body[6] = 0;
    r.body[7] = 1;
    memcpy(r.body + 10, ua, sizeof ua);
    return r;
}

static void prepare_chain(EvidenceQueue *q)
{
    GsmCallP1Evidence e;

    e = evidence(GSM_CALL_P1_EVIDENCE_PAGE, 1); q->e[q->n++] = e;
    e = evidence(GSM_CALL_P1_EVIDENCE_RACH, 2); q->e[q->n++] = e;
    e = evidence(GSM_CALL_P1_EVIDENCE_AGCH, 3); q->e[q->n++] = e;
    e = evidence(GSM_CALL_P1_EVIDENCE_ASSIGNMENT, 4);
    identity(&e); q->e[q->n++] = e;
    e = evidence(GSM_CALL_P1_EVIDENCE_UL, 5);
    identity(&e); sabm(&e, 7717); q->e[q->n++] = e;
    e = evidence(GSM_CALL_P1_EVIDENCE_UA, 6);
    identity(&e); e.block_fn = 7752; q->e[q->n++] = e;
}

static int clear_sacch_without_evidence(void *opaque, GsmCallP1Evidence *out)
{
    (void)opaque;
    (void)out;
    sacch_ledger.pending = sacch_ledger.air_pending = 0u;
    return 0;
}

static void test_call_tick_without_evidence(void)
{
    GsmCallP1Adapter seed = { .rf = &g_test_rf_state };
    unsigned mode;
    gsm_call_p1_init(&seed, NULL, NULL);
    seed.assigned = seed.sacch_stream_on = 1u;
    seed.channel_type = 1u;
    seed.sacch_anchor_source_seq = 17u;
    seed.sacch_anchor_block_fn = 104u;
    seed.config_epoch = seed.assignment_generation = 1u;
    assert(gsm_call_p1_service_tick(NULL) == -1);
    for (unsigned established = 0; established < 2u; ++established) {
        seed.call.stage = established ? GSM_CALL_AUDIO_LOOP : GSM_CALL_IDLE;
        seed.mt_call.state = established ? GSM_MT_CALL_COMPLETE : GSM_MT_CALL_READY;
        seed.t301_deadline_cycle = 31u; seed.repage_deadline_cycle = 47u;
        for (mode = 0; mode < 5u; ++mode) {
            GsmCallP1Adapter reference = seed, tick = seed;
            GsmBtsSacchDl initial = { 0 }, expected;
            CobbaRfSacchDlRequest expected_request;
            unsigned calls, queued_count;
            initial.pending = mode == 0u;
            initial.air_pending = mode == 1u || mode == 4u;
            queue_enabled = mode != 3u;
            sacch_ledger = initial;
            sacch_expire_on_read = mode == 4u;
            sacch_ledger_calls = sacch_queue_calls = 0u;
            memset(sacch_queued, 0, sizeof sacch_queued);
            assert(gsm_call_p1_service(&reference, 1u) == 0);
            expected = sacch_ledger;
            expected_request = sacch_queued[0];
            calls = sacch_ledger_calls;
            queued_count = sacch_queue_calls;
            sacch_ledger = initial;
            sacch_expire_on_read = mode == 4u;
            sacch_ledger_calls = sacch_queue_calls = 0u;
            memset(sacch_queued, 0, sizeof sacch_queued);
            assert(gsm_call_p1_service_tick(&tick) == 0);
            assert(memcmp(&reference, &tick, sizeof tick) == 0);
            assert(tick.t301_deadline_cycle == 0u && tick.repage_deadline_cycle == 0u);
            CobbaRfOwner expected_owner = cobba_rf_owner_from_state(seed.rf);
            assert(memcmp(&tick.sacch_owner, &expected_owner,
                          sizeof expected_owner) == 0);
            assert(memcmp(&expected, &sacch_ledger, sizeof expected) == 0);
            assert(sacch_queue_calls == queued_count);
            assert(memcmp(&expected_request, &sacch_queued[0],
                          sizeof expected_request) == 0);
            assert(sacch_ledger_calls == (mode < 2u ? calls - 1u : calls));
        }
    }
    /* A callback can mutate the transport while returning no evidence.
     * Generic service must retain its second scan and queue the successor. */
    seed.next = clear_sacch_without_evidence;
    memset(&sacch_ledger, 0, sizeof sacch_ledger);
    sacch_ledger.pending = 1u;
    sacch_ledger_calls = sacch_queue_calls = 0u;
    queue_enabled = 1;
    assert(gsm_call_p1_service(&seed, 1u) == 0);
    assert(sacch_ledger_calls == 2u && sacch_queue_calls == 1u);
    memset(&sacch_ledger, 0, sizeof sacch_ledger);
    sacch_queue_calls = sacch_ledger_calls = 0u;
    /* Rebind on RF identity changes; reads use live pointed-to state. */
    static CobbaRfState other_rf;
    CobbaRfState *owners[] = { &g_test_rf_state, &other_rf, &g_test_rf_state };
    seed.next = NULL;
    sacch_ledger.pending = 1u;
    for (unsigned i = 0; i < 3u; ++i) {
        seed.rf = owners[i];
        assert(gsm_call_p1_service_tick(&seed) == 0);
        CobbaRfOwner expected_owner = cobba_rf_owner_from_state(seed.rf);
        assert(memcmp(&seed.sacch_owner, &expected_owner,
                      sizeof expected_owner) == 0);
        int old_on = seed.rf->bts_on;
        seed.rf->bts_on = 73;
        assert(*seed.sacch_owner.bts_on == 73);
        seed.rf->bts_on = old_on;
    }
    gsm_call_p1_init(&seed, NULL, NULL);
    const CobbaRfOwner empty_owner = {0};
    assert(seed.rf == &g_test_rf_state &&
           memcmp(&seed.sacch_owner, &empty_owner, sizeof empty_owner) == 0);
    memset(&sacch_ledger, 0, sizeof sacch_ledger);
    puts("call tick: established voice, SACCH retry/deadline, RF rebind/reset PASS");
}

static uint64_t expected_timer_period(unsigned repage)
{
    const char *fixture = getenv("DCT3_TEST_TIMER_CONFIG");
    if (fixture && !strcmp(fixture, "ms"))
        return repage ? 39000u : 26000u;
    if (fixture && !strcmp(fixture, "legacy"))
        return repage ? 60u : 30u;
    return UINT64_C(13000) * (repage ? GSM_CALL_P1_REPAGE_MS_DEFAULT
                                    : GSM_CALL_P1_T301_MS_DEFAULT);
}

/* Pre-traffic SDCCH setup: the MT call is admitted but the traffic
 * link is not up yet, so clearing rides the SDCCH it was set up on.
 * Deliberately no FACCH anchor: the SDCCH path must not need one. */
#include "test_gsm_call_seeds.h"

#include "test_gsm_call_release_timer.h"
#include "test_gsm_call_cc_timer.h"
#include "test_gsm_call_early_reject.h"

int test_gsm_call_adapter(void)
{
    static const uint8_t setup[23] = {
        3, 0, 0x49, 3, 5, 4, 4, 0x60, 2, 0, 0x81, 0x34, 1,
        0x5c, 6, 0x81, 0x21, 0x43, 0x65, 0x87, 0x09, 0x2b, 0x2b
    };
    GsmCallP1Adapter a;
    a.rf = &g_test_rf_state;
    EvidenceQueue q;
    NativeD2mReport r;
    GsmCallP1Evidence e;
    unsigned before;
    GsmCallP1Adapter cobba_a;
    cobba_a.rf = &g_test_rf_state;

    test_call_tick_without_evidence();

    memset(&q, 0, sizeof q);
    memset(queued, 0, sizeof queued);
    memset(facch_queued, 0, sizeof facch_queued);
    memset(facch_chain_queued, 0, sizeof facch_chain_queued);
    memset(sacch_queued, 0, sizeof sacch_queued);
    memset(&sacch_ledger, 0, sizeof sacch_ledger);
    queue_calls = 0;
    facch_queue_calls = 0;
    facch_chain_queue_calls = 0;
    sacch_queue_calls = 0;
    baseline_calls = 0;
    queue_enabled = 1;
    gsm_call_p1_init(&a, next, &q);

    /* A stable producer generation must not rescan the normalized stream on
     * every host tick; a publication bump resumes the exact drain path. */
    memset(&fake_p1_event, 0, sizeof fake_p1_event);
    fake_p1_event.type = COBBA_RF_P1_PAGE;
    fake_p1_event.sequence = 1u;
    fake_p1_generation = 1u;
    fake_p1_pop_calls = 0u;
    fake_p1_pending = 0u;
    fake_p1_bump_on_pop = 0u;
    gsm_call_p1_init(&cobba_a, NULL, NULL);
    assert(gsm_call_p1_service_from_cobba(&cobba_a, 1u) == 0);
    assert(fake_p1_pop_calls == 1u);
    assert(gsm_call_p1_service_from_cobba(&cobba_a, 1u) == 0);
    assert(fake_p1_pop_calls == 1u);
    fake_p1_generation = 2u;
    fake_p1_pending = 2u;
    assert(gsm_call_p1_service_from_cobba(&cobba_a, 1u) == 0);
    assert(fake_p1_pop_calls == 2u);
    /* Budget exhaustion must not mark the generation consumed: the second
     * queued event remains drainable without another producer publication. */
    assert(gsm_call_p1_service_from_cobba(&cobba_a, 1u) == 0);
    assert(fake_p1_pop_calls == 3u);
    assert(gsm_call_p1_service_from_cobba(&cobba_a, 1u) == 0);
    assert(fake_p1_pop_calls == 4u);

    /* A producer publication can occur while a batch is being drained.  An
     * empty tail poll must acknowledge only the generation captured on entry
     * so the next host tick services that new publication; acknowledging the
     * latest generation here would incorrectly coalesce it. */
    fake_p1_generation = 10u;
    fake_p1_pop_calls = 0u;
    fake_p1_pending = 1u;
    fake_p1_bump_on_pop = 1u;
    gsm_call_p1_init(&cobba_a, NULL, NULL);
    assert(gsm_call_p1_service_from_cobba(&cobba_a, 2u) == 0);
    assert(fake_p1_pop_calls == 2u);
    assert(cobba_a.cobba_generation_valid &&
           cobba_a.cobba_generation_seen == 10u);
    assert(gsm_call_p1_service_from_cobba(&cobba_a, 1u) == 0);
    assert(fake_p1_pop_calls == 3u);
    fake_p1_bump_on_pop = 0u;

    assert(!gsm_call_p1_provision(&a, "bad"));
    assert(gsm_call_p1_provision(&a, "123456789") == 1 && queued_page);
    assert(baseline_calls == 1);
    prepare_chain(&q);
    assert(gsm_call_p1_service(&a, 5) == 4);
    assert(a.call.stage == GSM_CALL_SETUP && a.sabm_seen && !a.bts_ua_seen);
    assert(!a.native_ua_seen && !a.setup_queued && queue_calls == 0);

    /* Native D2M is drained before the COBBA stream.  A strict receipt is
     * retained immutably until the matching BTS UA marker arrives. */
    r = native_report(1);
    r.head_before = 20; r.head_after = 21;
    assert(gsm_call_p1_service_native(&a, &r) == 1);
    assert(a.native_last_sequence == 1 && !a.native_ua_seen &&
           a.native_ua_pending &&
           a.call.stage == GSM_CALL_SETUP && queue_calls == 0);

    assert(gsm_call_p1_service(&a, 1) == 1);
    assert(a.bts_ua_seen && a.native_ua_seen && !a.native_ua_pending &&
           queue_calls == 1);
    assert(a.native_ua_seen && a.setup_queued && queue_calls == 1);
    assert(a.call.stage == GSM_CALL_ALERTING);
    assert(a.mt_call.state == GSM_MT_CALL_WAIT_CONFIRMED);
    assert(!memcmp(queued[0].l2, setup, sizeof setup));
    assert(queued[0].assignment_generation == 7 &&
           queued[0].native_config_epoch == 0 &&
           queued[0].meta.cfg_epoch == 11 && queued[0].meta.arfcn == 1 &&
           queued[0].meta.bsic == 5 && queued[0].meta.tn == 1 &&
           queued[0].meta.subslot == 0 && queued[0].meta.tsc == 5 &&
           queued[0].meta.block_fn == 7717 && queued[0].block_fn == 7803 &&
           queued[0].meta.source_seq != 0 && queued[0].source != 0 &&
           queued[0].provenance != 0 && queued[0].externally_validated);

    /* Existing UL_BLOCK carries post-SABM I frames.  Only the exact Call
     * Confirmed and Alerting vectors are admitted, and each response uses the
     * next valid SDCCH/8 opportunity. */
    i_frame(&e, 7, 7804, 0x20, 0x08);
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 1);
    assert(a.mt_call.state == GSM_MT_CALL_WAIT_ALERTING && queue_calls == 2);
    /* Entering WAIT_ALERTING is not the observation: only the decoded
     * handset ALERTING below raises it. */
    assert(a.link_alerting_observed == 0u);
    assert(queued[1].l2[0] == 3 && queued[1].l2[1] == 0x21 &&
           queued[1].l2[2] == 1 && queued[1].block_fn == 7854);

    i_frame(&e, 8, 7858, 0x22, 0x41);
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 1);
    assert(a.mt_call.state == GSM_MT_CALL_WAIT_CIPHER_COMPLETE && queue_calls == 3);
    /* The decoded handset ALERTING raises the service observation. */
    assert(a.link_alerting_observed == 1u);
    assert(queued[2].l2[0] == 3 && queued[2].l2[1] == 0x42 &&
           queued[2].l2[2] == 0x0d && queued[2].l2[3] == 0x06 &&
           queued[2].l2[4] == 0x35 && queued[2].l2[5] == 0x00 &&
           queued[2].block_fn == 7905);

    /* Ciphering Mode Complete releases the Assignment Command with the
     * advanced N(S)=2/N(R)=3 control octet. */
    i_frame(&e, 9, 7912, 0x44, 0x41);
    e.ul.l2[3] = 0x06; e.ul.l2[4] = 0x32;
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 1);
    assert(a.mt_call.state == GSM_MT_CALL_WAIT_ASSIGNMENT && queue_calls == 4);
    assert(queued[3].l2[0] == 3 && queued[3].l2[1] == 0x64 &&
           queued[3].l2[2] == 0x21 && queued[3].l2[3] == 0x06 &&
           queued[3].l2[4] == 0x2e && queued[3].l2[5] == 0x09 &&
           queued[3].l2[6] == 0xa0 && queued[3].l2[7] == 0x01 &&
           queued[3].l2[8] == 0x00 && queued[3].l2[9] == 0x63 &&
           queued[3].l2[10] == 0x01 && queued[3].block_fn == 7956);

    /* Exercise the old SDCCH independently, keeping the main scenario
     * on its original standalone RR path. No CC response on this link. */
    {
        GsmCallP1Adapter crossed = a;
        EvidenceQueue last = {0};
        crossed.next_opaque = &last;
        i_frame(&last.e[last.n++], 10, 7973, 0x66, 0x07);
        last.e[0].ul.meta.cfg_epoch++;
        assert(!gsm_call_p1_service(&crossed, 1));
        assert(!crossed.mt_call.connect_before_assignment);
        i_frame(&last.e[last.n++], 11, 7973, 0x66, 0x07);
        assert(gsm_call_p1_service(&crossed, 1) == 1);
        assert(crossed.call.stage == GSM_CALL_ACCEPT_WAIT);
        assert(crossed.mt_call.state == GSM_MT_CALL_WAIT_ASSIGNMENT);
        assert(crossed.mt_call.connect_before_assignment);
        assert(!crossed.mt_call.traffic_link_admitted && !crossed.codec_voice_armed);
        assert(queue_calls == 4);
    }

    /* A wrong LAPDm kind is retained by the stream but cannot synthesize a
     * response. */
    before = queue_calls;
    i_frame(&e, 10, 7960, 0x00, 0x08);
    e.ul.lapdm.kind = GSM_UL_LAPDM_RR;
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 0 && queue_calls == before);

    /* The P1 assignment mirrors the BTS-owned tuple after the delivered
     * Assignment Command.  It is adapter-local evidence and must not
     * reinstall RF state; its empty SABM/physical FACCH UA establish a fresh
     * LAPDm link before Assignment Complete uses the FACCH downlink seam.
     * (Index 11: the A5/0 cipher evidence upstream shifts the sequence.) */
    set_live_tch_assignment(8u);
    e = evidence(GSM_CALL_P1_EVIDENCE_ASSIGNMENT, 11);
    traffic_identity(&e);
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 1);
    assert(rx_assignment_install_count == 0u);

    traffic_sabm(&e, 12, 7920);
    /* Live ROM6 empty SABM carries D2 27 in unused fill. LAPDm LI=0
     * excludes those bytes from the information field (TS44.006 5.2). */
    e.ul.l2[17] = 0xd2u;
    e.ul.l2[18] = 0x27u;
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 1 && a.sabm_seen);
    assert(sacch_queue_calls == 1u && sacch_ledger.pending == 1u);
    assert(sacch_queued[0].l2[0] == 0x00u &&
           sacch_queued[0].l2[1] == 0x00u &&
           sacch_queued[0].l2[2] == 0x03u &&
           sacch_queued[0].l2[3] == 0x03u &&
           sacch_queued[0].l2[4] == 0x06u &&
           sacch_queued[0].l2[5] == 0x1Du &&
           sacch_queued[0].source_seq == e.ul.meta.source_seq &&
           sacch_queued[0].uplink_block_fn == 7920u &&
           sacch_queued[0].assignment_generation == 8u &&
           sacch_queued[0].native_config_epoch == 0u &&
           sacch_queued[0].externally_validated);
    /* Completion, not a new signalling frame, must cause the stateful BTS
     * service to queue the next standards position with alternating SI6. */
    sacch_ledger.pending = 0u;
    sacch_ledger.delivered = 1u;
    assert(gsm_call_p1_service(&a, 1) == 0);
    assert(sacch_queue_calls == 2u && sacch_ledger.pending == 1u &&
           sacch_queued[1].l2[5] == 0x1Eu &&
           sacch_queued[1].source_seq == sacch_queued[0].source_seq &&
           sacch_queued[1].uplink_block_fn ==
               sacch_queued[0].uplink_block_fn);
    e = evidence(GSM_CALL_P1_EVIDENCE_UA, 13);
    traffic_identity(&e);
    assert(cobba_rf_facch_dl_candidate(7920u, 0u, &e.block_fn));
    e.delivery_fn = 0u;
    assert(cobba_rf_facch_dl_delivery_fn(e.block_fn, &e.delivery_fn));
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 1 && a.bts_ua_seen &&
           !a.native_ua_seen && a.mt_call.traffic_link_admitted &&
           a.mt_call.state == GSM_MT_CALL_WAIT_ASSIGNMENT);
    r = traffic_native_report(2, e.delivery_fn);
    assert(gsm_call_p1_service_native(&a, &r) == 1);
    assert(a.native_ua_seen && a.mt_call.traffic_link_admitted &&
           a.mt_call.state == GSM_MT_CALL_WAIT_ASSIGNMENT);

    assignment_complete_frame(&e, 14, 7944);
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 1);
    assert(a.mt_call.state == GSM_MT_CALL_WAIT_CONNECT);
    assert(facch_queue_calls == 1u);
    assert(facch_queued[0].l2[0] == 0x03u &&
           facch_queued[0].l2[1] == 0x21u &&
           facch_queued[0].l2[2] == 0x01u);
    assert(facch_queued[0].meta.block_fn == 7944u &&
           facch_queued[0].block_fn == 7956u &&
           facch_queued[0].assignment_generation == 8u &&
           facch_queued[0].native_config_epoch == 0u &&
           facch_queued[0].source == COBBA_RF_FACCH_DL_SOURCE_CALL &&
           facch_queued[0].externally_validated);
    assignment_complete_frame(&e, 15, 7980);
    e.ul.l2[1] = 0x10u;
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 1);
    assert(a.mt_call.state == GSM_MT_CALL_WAIT_CONNECT &&
           facch_queue_calls == 2u);
    assert(facch_queued[1].l2[0] == 0x03u &&
           facch_queued[1].l2[1] == 0x31u &&
           facch_queued[1].l2[2] == 0x01u &&
           facch_queued[1].meta.block_fn == 7980u &&
           facch_queued[1].block_fn == 7995u);

    /* The answer key itself is not a host gate.  The physical proof is the
     * genuine in-sequence handset CONNECT on FACCH; only that queues the
     * network CONNECT ACKNOWLEDGE and advances the scenario to ACK wait. */
    connect_frame(&e, 16, 8000, 0x02u);
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 1);
    assert(a.mt_call.state == GSM_MT_CALL_COMPLETE &&
           a.call.stage == GSM_CALL_ACCEPT_WAIT &&
           facch_queue_calls == 3u);
    assert(facch_queued[2].l2[0] == 0x03u &&
           facch_queued[2].l2[1] == 0x40u &&
           facch_queued[2].l2[2] == 0x09u &&
           facch_queued[2].l2[3] == 0x03u &&
           facch_queued[2].l2[4] == 0x0fu &&
           facch_queued[2].meta.block_fn == 8000u &&
           facch_queued[2].block_fn == 8012u &&
           facch_queued[2].provenance != facch_queued[1].provenance);
    assert(a.connect_ack.pending &&
           a.connect_ack.source_sequence == facch_queued[2].meta.source_seq &&
           a.connect_ack.block_fn == facch_queued[2].block_fn &&
           a.codec_voice_armed &&
           a.codec_frame_floor == codec_frame.seq);
    /* CONNECT ACKNOWLEDGE is followed by ordinary TCH/F, not unsolicited
     * RR UI frames occupying a rolling FACCH diagonal. */
    assert(facch_chain_queue_calls == 0u);

    /* A T200 CONNECT retry (live control 0x12) replaces the pending response
     * with the same CONNECT ACK/F without replaying the answer transition. */
    connect_frame(&e, 17, 8040, 0x12u);
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 1);
    assert(a.mt_call.state == GSM_MT_CALL_COMPLETE &&
           a.call.stage == GSM_CALL_ACCEPT_WAIT &&
           facch_queue_calls == 4u);
    assert(facch_queued[3].l2[0] == 0x03u &&
           facch_queued[3].l2[1] == 0x50u &&
           facch_queued[3].l2[2] == 0x09u &&
           facch_queued[3].l2[3] == 0x03u &&
           facch_queued[3].l2[4] == 0x0fu &&
           facch_queued[3].meta.block_fn == 8040u &&
           facch_queued[3].block_fn == 8051u);

    /* A real native codec frame after handset CONNECT is retained while the
     * exact CONNECT ACKNOWLEDGE remains on air. */
    codec_frame.seq = a.codec_frame_floor + 1u;
    codec_frame.deadline = 123456u;
    codec_frame.assignment_generation = a.assignment_generation;
    codec_frame.config_epoch = a.config_epoch;
    codec_frame.native_config_epoch = a.native_config_epoch;
    codec_frame.arfcn = a.arfcn;
    codec_frame.bsic = a.bsic;
    codec_frame.channel_type = a.channel_type;
    codec_frame.tn = a.tn;
    codec_frame.subslot = a.subslot;
    codec_frame.tsc = a.tsc;
    codec_frame.serial_rx_enabled = 1u;

    /* Only the exact latest physically delivered ACK request advances
     * ACCEPT_WAIT.  The superseded queued frame is insufficient. */
    facch_delivery_frame(&e, 18, &facch_queued[2]);
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 0);
    assert(a.call.stage == GSM_CALL_ACCEPT_WAIT && a.connect_ack.pending);
    /* A same-tuple service marker after handset CONNECT is retained while
     * the exact network ACK remains on air, but cannot advance call state. */
    traffic_svc_marker(&e, 19);
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 1);
    assert(a.call.stage == GSM_CALL_ACCEPT_WAIT &&
           a.tch_svc_after_connect == 1u);
    facch_delivery_frame(&e, 20, &facch_queued[3]);
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 1);
    assert(a.call.stage == GSM_CALL_CONNECT && !a.connect_ack.pending &&
           a.tch_svc_after_connect == 1u &&
           facch_chain_queue_calls == 0u);

    /* TCH readiness joins continuing physical traffic-channel service across
     * the ACK boundary.  A marker bound to another tuple fails closed; the
     * second matching marker supplies the required continuing activity. */
    traffic_svc_marker(&e, 21);
    e.tn = 2u;
    e.tn_valid = 1u;
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 0);
    assert(a.call.stage == GSM_CALL_CONNECT &&
           a.tch_svc_after_connect == 1u);
    traffic_svc_marker(&e, 22);
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 1);
    assert(a.call.stage == GSM_CALL_TCH &&
           a.tch_svc_after_connect == 2u);

    /* The post-CONNECT frame retained across ACK now joins the physical TCH
     * readiness edge.  It is not admitted early while ACCEPT_WAIT/CONNECT. */
    assert(a.codec_voice_armed &&
           a.codec_frame_floor < codec_frame.seq);
    assert(gsm_call_p1_service(&a, 1) == 0 &&
           a.call.stage == GSM_CALL_AUDIO_LOOP &&
           !a.codec_voice_armed);

    /* Further service markers cannot advance beyond TCH; only native voice
     * evidence may. */
    traffic_svc_marker(&e, 23);
    q.e[q.n++] = e;
    assert(gsm_call_p1_service(&a, 1) == 0);
    assert(a.call.stage == GSM_CALL_AUDIO_LOOP);

    /* The handset's supervisory RR poll must be answered in kind on the
     * next bid-0 diagonal: RR/F=1 with our receive state, no sequence-space
     * advance, and CONNECT ACK bookkeeping untouched. */
    rr_poll_frame(&e, 24, 8100);
    q.e[q.n++] = e;
    {
        unsigned facch_before = facch_queue_calls;

        assert(gsm_call_p1_service(&a, 1) == 1);
        assert(facch_queue_calls == facch_before + 1u);
        assert(facch_queued[facch_before].l2[0] == 0x03u &&
               facch_queued[facch_before].l2[1] == 0x41u &&
               facch_queued[facch_before].l2[2] == 0x01u &&
               facch_queued[facch_before].meta.block_fn == 8100u &&
               facch_queued[facch_before].block_fn == 8112u);
        /* The reply is RR N(R)=2 F=0 (`03 41 01`) and advances neither
         * sequence space. */
        assert(a.mt_call.tx_ns == 1u && a.mt_call.rx_ns == 2u);
        assert(!a.connect_ack.pending);
    }

    /* A long Navi hold is observed only through the exact decoded CC
     * DISCONNECT.  It queues RELEASE transactionally on FACCH and moves the
     * call FSM into clearing; the UI key itself remains outside this model. */
    {
        unsigned facch_before = facch_queue_calls;

        disconnect_frame(&e, 25, 8083u);
        q.e[q.n++] = e;
        assert(gsm_call_p1_service(&a, 1) == 1);
        assert(facch_queue_calls == facch_before + 1u);
        assert(a.call.stage == GSM_CALL_RELEASE &&
               a.mt_call.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
               a.release.pending);
        /* Teardown clean-span: k=0 (8094, span 8..15) straddles SACCH, so
         * the RELEASE skips to the first clean diagonal (8099). */
        assert(cobba_rf_facch_dl_span_clean(8094u) == 0);
        assert(facch_queued[facch_before].block_fn == 8099u);
        assert(cobba_rf_facch_dl_span_clean(
                   facch_queued[facch_before].block_fn) == 1);
        assert(facch_queued[facch_before].l2[0] == 0x03u &&
               facch_queued[facch_before].l2[1] == 0x62u &&
               facch_queued[facch_before].l2[2] == 0x09u &&
               facch_queued[facch_before].l2[3] == 0x03u &&
               facch_queued[facch_before].l2[4] == 0x2du &&
               facch_queued[facch_before].meta.block_fn == 8083u &&
               a.release.source_sequence ==
                   facch_queued[facch_before].meta.source_seq &&
               a.release.block_fn == facch_queued[facch_before].block_fn);

        /* Only delivery of that exact immutable RELEASE clears the pending
         * marker.  Call clearing remains active until the handset's next
         * physically decoded protocol response. */
        facch_delivery_frame(&e, 26, &facch_queued[facch_before]);
        q.e[q.n++] = e;
        assert(gsm_call_p1_service(&a, 1) == 1);
        assert(!a.release.pending && a.call.stage == GSM_CALL_RELEASE &&
               a.mt_call.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE);

        test_mt_cc_silence(&a);
        release_complete_frame(&e, 27, 8200u);
        /* Exact late-run recovery: the first 0x46 was erased before the BTS
         * decoder, so NSE-1's first visible response is its P=1 T200 retry. */
        e.ul.l2[1] = 0x56u;
        q.e[q.n++] = e;
        assert(gsm_call_p1_service(&a, 1) == 1);
        assert(facch_queue_calls == facch_before + 2u);
        assert(a.call.stage == GSM_CALL_IDLE &&
               a.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               a.channel_release.pending);
        assert(facch_queued[facch_before + 1u].l2[0] == 0x03u &&
               facch_queued[facch_before + 1u].l2[1] == 0x94u &&
               facch_queued[facch_before + 1u].l2[2] == 0x0du &&
               facch_queued[facch_before + 1u].l2[3] == 0x06u &&
               facch_queued[facch_before + 1u].l2[4] == 0x0du &&
               facch_queued[facch_before + 1u].l2[5] == 0x00u);
        test_mt_release_pending_timer(&a);
        facch_delivery_frame(&e, 28, &facch_queued[facch_before + 1u]);
        q.e[q.n++] = e;
        assert(gsm_call_p1_service(&a, 1) == 1);
        assert(!a.channel_release.pending && !a.sacch_stream_on &&
               a.call.stage == GSM_CALL_IDLE);

        test_mt_release_silence_timer(&a);
        test_mt_release_tail_variants(&a);

        /* The next physically decoded U-frame queues the exact empty UA on
         * the generic eight-burst FACCH endpoint.  Its queue identity alone
         * is insufficient: only the matching delivery marker closes L2. */
        disc_frame(&e, 29, 8240u);
        q.e[q.n++] = e;
        assert(gsm_call_p1_service(&a, 1) == 1);
        assert(facch_queue_calls == facch_before + 3u &&
               a.mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY &&
               a.release_ua.pending);
        assert(facch_queued[facch_before + 2u].l2[0] == 0x01u &&
               facch_queued[facch_before + 2u].l2[1] == 0x73u &&
               facch_queued[facch_before + 2u].l2[2] == 0x01u &&
               a.release_ua.source_sequence ==
                   facch_queued[facch_before + 2u].meta.source_seq &&
               a.release_ua.block_fn ==
                   facch_queued[facch_before + 2u].block_fn);
        facch_delivery_frame(&e, 30, &facch_queued[facch_before + 2u]);
        q.e[q.n++] = e;
        assert(gsm_call_p1_service(&a, 1) == 1);
        assert(!a.release_ua.pending &&
               a.mt_call.state == GSM_MT_CALL_RELEASED &&
               !a.mt_call.traffic_link_admitted &&
               a.call.stage == GSM_CALL_IDLE);

        /* Rearm is a physical-session boundary, never an in-flight reset.
         * An active adapter (and a still-pending SACCH transport ledger) must
         * be rejected; after all transport ledgers are quiescent the fresh
         * page may be provisioned while the TX provenance sequence survives. */
        {
            uint64_t tx_before = a.next_tx_source_sequence;

            assert(tx_before == a.last_tx_source_sequence &&
                   a.last_tx_provenance != 0u);

            a.call.stage = GSM_CALL_RELEASE;
            assert(!gsm_call_p1_rearm(&a));
            a.call.stage = GSM_CALL_IDLE;
            sacch_ledger.pending = 1u;
            assert(!gsm_call_p1_rearm(&a));
            sacch_ledger.pending = 0u;
            sacch_ledger.air_pending = 0u;
            facch_ledger.pending = facch_ledger.air_pending = 0u;
            sdcch_ledger.pending = sdcch_ledger.air_pending = 0u;
            page_ledger.pending = page_ledger.air_pending = 0u;
            test_mt_rearm_observation_invariance(&a);
            a.native_ua_pending = 1u;
            assert(gsm_call_p1_rearm(&a) == 1);
            assert(a.call.stage == GSM_CALL_IDLE &&
                   a.mt_call.state == GSM_MT_CALL_READY &&
                   !a.provisioned && a.next_tx_source_sequence == tx_before &&
                   a.last_tx_source_sequence == 0u &&
                   a.last_tx_provenance == 0u);
            assert(gsm_call_p1_provision(&a, "123456789") == 1);
            assert(a.provisioned && a.next_tx_source_sequence == tx_before);
        }

    }

    /* A rejected setup queue is transactional: source/protocol state remains
     * unchanged, while the validated evidence can be retried by host service
     * once transport backpressure clears. */
    {
        GsmCallP1Adapter pending;
        pending.rf = &g_test_rf_state;
        EvidenceQueue pq;
        uint32_t call_sequence;
        unsigned mt_source;
        memset(&pq, 0, sizeof pq);
        queue_enabled = 0;
        gsm_call_p1_init(&pending, next, &pq);
        assert(gsm_call_p1_provision(&pending, "123456789"));
        prepare_chain(&pq);
        assert(gsm_call_p1_service(&pending, 5) == 4);
        r = native_report(1);
        r.head_before = 20; r.head_after = 21;
        assert(gsm_call_p1_service_native(&pending, &r) == 1);
        assert(pending.native_ua_pending && !pending.native_ua_seen &&
               !pending.setup_queue_attempted && !pending.setup_queued &&
               pending.call.stage == GSM_CALL_SETUP &&
               pending.mt_call.state == GSM_MT_CALL_READY &&
               pending.next_tx_source_sequence == 0);
        call_sequence = pending.call.sequence;
        mt_source = pending.mt_call.source_sequence;
        assert(gsm_call_p1_service(&pending, 1) == 1);
        assert(pending.native_ua_seen && !pending.native_ua_pending &&
               !pending.setup_queue_attempted && !pending.setup_queued &&
               pending.call.stage == GSM_CALL_SETUP &&
               pending.mt_call.state == GSM_MT_CALL_READY &&
               pending.next_tx_source_sequence == 0 &&
               pending.call.sequence == call_sequence &&
               pending.mt_call.source_sequence == mt_source);
        queue_enabled = 1;
        assert(gsm_call_p1_service(&pending, 1) == 0);
        assert(pending.setup_queued && pending.setup_queue_attempted &&
               pending.call.stage == GSM_CALL_ALERTING &&
               pending.mt_call.state == GSM_MT_CALL_WAIT_CONFIRMED &&
               pending.next_tx_source_sequence == 1);
    }

    /* RR queue rejection leaves the pure MT sequence untouched; only a new
     * physical I block may be considered later. */
    {
        GsmCallP1Adapter retry;
        retry.rf = &g_test_rf_state;
        EvidenceQueue rq;
        unsigned mt_source;
        uint64_t tx_source;
        memset(&rq, 0, sizeof rq);
        queue_enabled = 1;
        queue_calls = 0;
        gsm_call_p1_init(&retry, next, &rq);
        assert(gsm_call_p1_provision(&retry, "123456789"));
        prepare_chain(&rq);
        assert(gsm_call_p1_service(&retry, 6) == 5);
        r = native_report(1);
        r.head_before = 20; r.head_after = 21;
        assert(gsm_call_p1_service_native(&retry, &r) == 0);
        assert(retry.mt_call.state == GSM_MT_CALL_WAIT_CONFIRMED && queue_calls == 1);
        mt_source = retry.mt_call.source_sequence;
        tx_source = retry.next_tx_source_sequence;
        queue_enabled = 0;
        i_frame(&e, 7, 7804, 0x20, 0x08);
        rq.e[rq.n++] = e;
        assert(gsm_call_p1_service(&retry, 1) == 0);
        assert(retry.mt_call.state == GSM_MT_CALL_WAIT_CONFIRMED &&
               retry.mt_call.source_sequence == mt_source &&
               retry.next_tx_source_sequence == tx_source && queue_calls == 1);
        /* Same stream sequence is consumed once; no synthetic retry occurs. */
        assert(gsm_call_p1_service(&retry, 1) == 0 &&
               retry.mt_call.state == GSM_MT_CALL_WAIT_CONFIRMED);
        queue_enabled = 1;
        i_frame(&e, 8, 7804, 0x20, 0x08);
        rq.e[rq.n++] = e;
        assert(gsm_call_p1_service(&retry, 1) == 1 &&
               retry.mt_call.state == GSM_MT_CALL_WAIT_ALERTING &&
               retry.next_tx_source_sequence == tx_source + 1u &&
               queued[1].meta.source_seq == tx_source + 1u && queue_calls == 2);
    }

    /* Physical metadata cannot be overridden by a custom P1 callback. */
    {
        GsmCallP1Adapter bad;
        bad.rf = &g_test_rf_state;
        EvidenceQueue bq;
        memset(&bq, 0, sizeof bq);
        queue_enabled = 1;
        gsm_call_p1_init(&bad, next, &bq);
        assert(gsm_call_p1_provision(&bad, "123456789"));
        prepare_chain(&bq);
        bq.e[4].ul.meta.cfg_epoch = 11;
        assert(gsm_call_p1_service(&bad, 5) == 3);
        assert(!bad.sabm_seen && bad.call.stage == GSM_CALL_SETUP);
    }

    /* Retry ordering may preserve an older UA candidate, but cached adapter
     * identity cannot authorize it after the live BTS assignment changes.
     * Native D2M remains observer-only and cannot repair that mismatch. */
    {
        GsmCallP1Adapter retry;
        retry.rf = &g_test_rf_state;
        EvidenceQueue rq;
        GsmCallP1Evidence old_ua;
        GsmCallP1Evidence new_ua;
        uint32_t old_ua_fn;
        uint32_t old_delivery_fn;
        uint32_t new_ua_fn;
        uint32_t new_delivery_fn;

        memset(&rq, 0, sizeof rq);
        queue_enabled = 1;
        sacch_ledger.pending = 0u;
        sacch_ledger.air_pending = 0u;
        gsm_call_p1_init(&retry, next, &rq);
        retry.provisioned = 1u;
        retry.assigned = 1u;
        retry.setup_queued = 1u;
        retry.call.stage = GSM_CALL_ALERTING;
        retry.mt_call.state = GSM_MT_CALL_WAIT_ASSIGNMENT;
        retry.mt_call.tch_valid = 1u;
        retry.mt_call.tch_arfcn = 1u;
        retry.mt_call.tch_tn = 1u;
        retry.mt_call.tch_tsc = 5u;
        retry.assignment_generation = 8u;
        retry.config_epoch = 11u;
        retry.native_config_epoch = 14u;
        retry.assignment_valid = retry.config_valid =
            retry.native_config_valid = 1u;
        retry.arfcn = 1u;
        retry.bsic = 5u;
        retry.channel_type = 1u;
        retry.tn = 1u;
        retry.subslot = 0u;
        retry.tsc = 5u;
        retry.arfcn_valid = retry.bsic_valid =
            retry.channel_type_valid = 1u;
        retry.tn_valid = retry.subslot_valid = retry.tsc_valid = 1u;
        set_live_tch_assignment(9u);

        traffic_sabm(&e, 1u, 7920u);
        rq.e[rq.n++] = e;
        assert(gsm_call_p1_service(&retry, 1u) == 1);
        assert(retry.sabm_seen && retry.sabm_sequence == 1u &&
               retry.sabm_block_fn == 7920u);

        /* The stream consumes stale and malformed retries, but they cannot
         * disturb the still-pending first SABM. */
        traffic_sabm(&e, 1u, 7930u);
        rq.e[rq.n++] = e;
        assert(gsm_call_p1_service(&retry, 1u) == 0 &&
               retry.sabm_sequence == 1u && retry.sabm_block_fn == 7920u);
        traffic_sabm(&e, 2u, 7940u);
        e.ul.l2[2] = 0x03u; /* segmented SABM, M=1 */
        rq.e[rq.n++] = e;
        assert(gsm_call_p1_service(&retry, 1u) == 0 &&
               retry.sabm_sequence == 1u && retry.sabm_block_fn == 7920u);

        /* A newer valid SABM replaces the old identity and drops any native
         * UA observation that was waiting for the old physical marker. */
        r = traffic_native_report(1u, 0x1234u);
        assert(gsm_call_p1_service_native(&retry, &r) == 1 &&
               retry.native_ua_pending);
        traffic_sabm(&e, 3u, 7960u);
        rq.e[rq.n++] = e;
        assert(gsm_call_p1_service(&retry, 1u) == 1 &&
               retry.sabm_seen && retry.sabm_sequence == 3u &&
               retry.sabm_block_fn == 7960u && !retry.native_ua_pending);
        assert(retry.prev_sabm_valid && retry.prev_sabm_block_fn == 7920u);
        {
            GsmCallP1Evidence first;
            traffic_sabm(&first, 1u, 7920u);
            assert(memcmp(retry.prev_sabm_l2, first.ul.l2,
                          sizeof retry.prev_sabm_l2) == 0);
        }

        /* The adapter still describes generation 8, but BTS assignment 9 is
         * active. Both the predated and retry UAs must fail closed as foreign
         * transaction evidence. */
        assert(cobba_rf_facch_dl_candidate(7920u, 0u, &old_ua_fn));
        assert(cobba_rf_facch_dl_delivery_fn(old_ua_fn, &old_delivery_fn));
        old_ua = evidence(GSM_CALL_P1_EVIDENCE_UA, 4u);
        traffic_identity(&old_ua);
        old_ua.block_fn = old_ua_fn;
        old_ua.delivery_fn = old_delivery_fn;
        rq.e[rq.n++] = old_ua;
        assert(gsm_call_p1_service(&retry, 1u) == 0 &&
               !retry.bts_ua_seen && !retry.native_ua_seen &&
               !retry.mt_call.traffic_link_admitted);

        /* The retry UA carries the same stale generation and stays rejected. */
        assert(cobba_rf_facch_dl_candidate(7960u, 0u, &new_ua_fn));
        assert(cobba_rf_facch_dl_delivery_fn(new_ua_fn, &new_delivery_fn));
        new_ua = evidence(GSM_CALL_P1_EVIDENCE_UA, 5u);
        traffic_identity(&new_ua);
        new_ua.block_fn = new_ua_fn;
        new_ua.delivery_fn = new_delivery_fn;
        rq.e[rq.n++] = new_ua;
        assert(gsm_call_p1_service(&retry, 1u) == 0 &&
               !retry.bts_ua_seen && !retry.native_ua_seen &&
               !retry.mt_call.traffic_link_admitted);
        r = traffic_native_report(2u, new_delivery_fn);
        assert(gsm_call_p1_service_native(&retry, &r) == 1 &&
               retry.native_ua_pending && !retry.bts_ua_seen &&
               !retry.mt_call.traffic_link_admitted);
    }

    /* Only one SABM generation is retained: a UA for a twice-superseded
     * SABM matches neither the current nor the retained identity and stays
     * rejected, so ancient ghosts can never close the join. */
    {
        GsmCallP1Adapter ghost;
        ghost.rf = &g_test_rf_state;
        EvidenceQueue gq;
        GsmCallP1Evidence ghost_ua;
        uint32_t ghost_ua_fn;
        uint32_t ghost_delivery_fn;

        memset(&gq, 0, sizeof gq);
        queue_enabled = 1;
        sacch_ledger.pending = 0u;
        sacch_ledger.air_pending = 0u;
        gsm_call_p1_init(&ghost, next, &gq);
        ghost.provisioned = 1u;
        ghost.assigned = 1u;
        ghost.setup_queued = 1u;
        ghost.call.stage = GSM_CALL_ALERTING;
        ghost.mt_call.state = GSM_MT_CALL_WAIT_ASSIGNMENT;
        ghost.mt_call.tch_valid = 1u;
        ghost.mt_call.tch_arfcn = 1u;
        ghost.mt_call.tch_tn = 1u;
        ghost.mt_call.tch_tsc = 5u;
        ghost.assignment_generation = 8u;
        ghost.config_epoch = 11u;
        ghost.native_config_epoch = 14u;
        ghost.assignment_valid = ghost.config_valid =
            ghost.native_config_valid = 1u;
        ghost.arfcn = 1u;
        ghost.bsic = 5u;
        ghost.channel_type = 1u;
        ghost.tn = 1u;
        ghost.subslot = 0u;
        ghost.tsc = 5u;
        ghost.arfcn_valid = ghost.bsic_valid =
            ghost.channel_type_valid = 1u;
        ghost.tn_valid = ghost.subslot_valid = ghost.tsc_valid = 1u;
        set_live_tch_assignment(8u);

        traffic_sabm(&e, 1u, 7920u);
        gq.e[gq.n++] = e;
        assert(gsm_call_p1_service(&ghost, 1u) == 1 && ghost.sabm_seen);
        traffic_sabm(&e, 2u, 7960u);
        gq.e[gq.n++] = e;
        assert(gsm_call_p1_service(&ghost, 1u) == 1 &&
               ghost.sabm_block_fn == 7960u && ghost.prev_sabm_valid &&
               ghost.prev_sabm_block_fn == 7920u);
        traffic_sabm(&e, 3u, 8000u);
        gq.e[gq.n++] = e;
        assert(gsm_call_p1_service(&ghost, 1u) == 1 &&
               ghost.sabm_block_fn == 8000u && ghost.prev_sabm_valid &&
               ghost.prev_sabm_block_fn == 7960u);

        assert(cobba_rf_facch_dl_candidate(7920u, 0u, &ghost_ua_fn));
        assert(cobba_rf_facch_dl_delivery_fn(ghost_ua_fn,
                                             &ghost_delivery_fn));
        ghost_ua = evidence(GSM_CALL_P1_EVIDENCE_UA, 4u);
        traffic_identity(&ghost_ua);
        ghost_ua.block_fn = ghost_ua_fn;
        ghost_ua.delivery_fn = ghost_delivery_fn;
        gq.e[gq.n++] = ghost_ua;
        /* The link stays admitted from the first SABM (inline SABM-accept
         * admission); only the ancient UA join is refused here. */
        assert(gsm_call_p1_service(&ghost, 1u) == 0 &&
               !ghost.bts_ua_seen && !ghost.native_ua_seen &&
               ghost.mt_call.traffic_link_admitted);
    }

    /* Live cold-boot order: the handset emits two traffic SABMs ~13 frames
     * apart and FACCH decode latency delivers the retry in-stream before
     * the BTS UA marker answering the first. A matching current BTS
     * assignment and retained SABM identity admit the link; the native report
     * is joined as telemetry. Assignment Complete then advances the MT FSM. */
    {
        GsmCallP1Adapter live;
        live.rf = &g_test_rf_state;
        EvidenceQueue lq;
        GsmCallP1Evidence live_ua;
        uint32_t live_ua_fn;
        uint32_t live_delivery_fn;

        memset(&lq, 0, sizeof lq);
        memset(facch_queued, 0, sizeof facch_queued);
        queue_enabled = 1;
        facch_queue_calls = 0;
        sacch_ledger.pending = 0u;
        sacch_ledger.air_pending = 0u;
        gsm_call_p1_init(&live, next, &lq);
        live.provisioned = 1u;
        live.assigned = 1u;
        live.setup_queued = 1u;
        live.call.stage = GSM_CALL_ALERTING;
        live.mt_call.state = GSM_MT_CALL_WAIT_ASSIGNMENT;
        live.mt_call.tch_valid = 1u;
        live.mt_call.tch_arfcn = 1u;
        live.mt_call.tch_tn = 1u;
        live.mt_call.tch_tsc = 5u;
        live.assignment_generation = 8u;
        live.config_epoch = 11u;
        live.native_config_epoch = 14u;
        live.assignment_valid = live.config_valid =
            live.native_config_valid = 1u;
        live.arfcn = 1u;
        live.bsic = 5u;
        live.channel_type = 1u;
        live.tn = 1u;
        live.subslot = 0u;
        live.tsc = 5u;
        live.arfcn_valid = live.bsic_valid =
            live.channel_type_valid = 1u;
        live.tn_valid = live.subslot_valid = live.tsc_valid = 1u;
        set_live_tch_assignment(8u);

        traffic_sabm(&e, 1u, 7920u);
        lq.e[lq.n++] = e;
        assert(gsm_call_p1_service(&live, 1u) == 1 && live.sabm_seen);
        r = traffic_native_report(1u, 7970u);
        assert(gsm_call_p1_service_native(&live, &r) == 1 &&
               live.native_ua_pending);
        traffic_sabm(&e, 2u, 7960u);
        lq.e[lq.n++] = e;
        assert(gsm_call_p1_service(&live, 1u) == 1 &&
               live.sabm_seen && live.sabm_sequence == 2u &&
               live.sabm_block_fn == 7960u && live.prev_sabm_valid &&
               live.prev_sabm_block_fn == 7920u &&
               live.native_ua_pending);

        assert(cobba_rf_facch_dl_candidate(7920u, 0u, &live_ua_fn));
        assert(cobba_rf_facch_dl_delivery_fn(live_ua_fn,
                                             &live_delivery_fn));
        live_ua = evidence(GSM_CALL_P1_EVIDENCE_UA, 3u);
        traffic_identity(&live_ua);
        live_ua.block_fn = live_ua_fn;
        live_ua.delivery_fn = live_delivery_fn;
        lq.e[lq.n++] = live_ua;
        assert(gsm_call_p1_service(&live, 1u) == 1 &&
               live.bts_ua_seen && live.native_ua_seen &&
               live.mt_call.traffic_link_admitted);

        assignment_complete_frame(&e, 4u, 7990u);
        lq.e[lq.n++] = e;
        assert(gsm_call_p1_service(&live, 1u) == 1);
        assert(live.mt_call.state == GSM_MT_CALL_WAIT_CONNECT);
        assert(facch_queue_calls == 1u);
        assert(facch_queued[0].l2[0] == 0x03u &&
               facch_queued[0].l2[1] == 0x21u &&
               facch_queued[0].l2[2] == 0x01u);
    }

    /* Single-slot busy: the RR acknowledgment stages as the chained
     * successor instead of dropping the accepted frame.  The primary slot
     * is capped while the fixture models a live predecessor, so the first
     * diagonal falls through to the chained seam; commit still advances to
     * WAIT_CONNECT and the candidate block is retained as the delivery
     * identity (the double has no burst geometry to stage). */
    {
        GsmCallP1Adapter chained_a;
        EvidenceQueue chained_q;

        chained_a.rf = &g_test_rf_state;
        memset(&chained_q, 0, sizeof chained_q);
        queue_enabled = 1;
        facch_queue_calls = 8u;
        facch_chain_queue_calls = 0u;
        facch_chain_busy = 1u;
        gsm_call_p1_init(&chained_a, next, &chained_q);
        chained_a.provisioned = 1u;
        chained_a.assigned = 1u;
        chained_a.setup_queued = 1u;
        chained_a.call.stage = GSM_CALL_ALERTING;
        chained_a.mt_call.state = GSM_MT_CALL_WAIT_ASSIGNMENT;
        chained_a.mt_call.tch_valid = 1u;
        chained_a.mt_call.tch_arfcn = 1u;
        chained_a.mt_call.tch_tn = 1u;
        chained_a.mt_call.tch_tsc = 5u;
        chained_a.assignment_generation = 8u;
        chained_a.config_epoch = 11u;
        chained_a.native_config_epoch = 14u;
        chained_a.assignment_valid = chained_a.config_valid =
            chained_a.native_config_valid = 1u;
        chained_a.arfcn = 1u;
        chained_a.bsic = 5u;
        chained_a.channel_type = 1u;
        chained_a.tn = 1u;
        chained_a.subslot = 0u;
        chained_a.tsc = 5u;
        chained_a.arfcn_valid = chained_a.bsic_valid =
            chained_a.channel_type_valid = 1u;
        chained_a.tn_valid = chained_a.subslot_valid =
            chained_a.tsc_valid = 1u;
        set_live_tch_assignment(8u);

        traffic_sabm(&e, 1u, 7920u);
        chained_q.e[chained_q.n++] = e;
        assert(gsm_call_p1_service(&chained_a, 1u) == 1 &&
               chained_a.mt_call.traffic_link_admitted);
        assignment_complete_frame(&e, 2u, 7990u);
        chained_q.e[chained_q.n++] = e;
        assert(gsm_call_p1_service(&chained_a, 1u) == 1);
        assert(chained_a.mt_call.state == GSM_MT_CALL_WAIT_CONNECT);
        assert(facch_queue_calls == 8u && facch_chain_queue_calls == 1u);
        facch_chain_busy = 0u;
    }

    /* Pre-answer user reject: DISCONNECT-17 in WAIT_CONNECT steps EV_FAIL
     * (ALERTING to FAILED, never RELEASE), records cause 17, and reuses the
     * RELEASE / RELEASE COMPLETE / Channel Release / DISC / UA tail.  The
     * pre-answer RELEASE COMPLETE carries N(SD)=1 (0x6A); FAILED closes to
     * IDLE with a clean reason so the chain gate admits the leg. */
    {
        GsmCallP1Adapter neg;
        neg.rf = &g_test_rf_state;
        EvidenceQueue nq;

        memset(&nq, 0, sizeof nq);
        memset(facch_queued, 0, sizeof facch_queued);
        queue_enabled = 1;
        facch_queue_calls = 0;
        gsm_call_p1_init(&neg, next, &nq);
        seed_unanswered_traffic(&neg, 7990u, 4990u);

        /* Wrong-cause and wrong-message lookalikes stay rejected while the
         * no-answer deadline remains armed. */
        disconnect17_frame(&e, 1u, 8300u);
        e.ul.l2[7] = 0x90u;
        nq.e[nq.n++] = e;
        assert(gsm_call_p1_service(&neg, 1u) == 0);
        release_ms_frame(&e, 2u, 8310u);
        nq.e[nq.n++] = e;
        assert(gsm_call_p1_service(&neg, 1u) == 0);
        assert(neg.call.stage == GSM_CALL_ALERTING &&
               neg.mt_call.state == GSM_MT_CALL_WAIT_CONNECT &&
               neg.t301_deadline_cycle != 0u && facch_queue_calls == 0u &&
               !neg.mt_call.clear_cause_valid);

        disconnect17_frame(&e, 3u, 8320u);
        nq.e[nq.n++] = e;
        assert(gsm_call_p1_service(&neg, 1u) == 1);
        assert(neg.call.stage == GSM_CALL_FAILED &&
               neg.call.reason == GSM_CALL_REASON_REMOTE_FAILURE &&
               neg.mt_call.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
               neg.mt_call.clear_cause_valid &&
               neg.mt_call.clear_cause == 17u && neg.release.pending);
        /* The pre-answer reject never raised the ALERTING observation,
         * but it does record the handset-driven direction. */
        assert(neg.link_alerting_observed == 0u &&
               neg.link_clear_remote == 1u);
        assert(facch_queue_calls == 1u &&
               facch_queued[0].l2[0] == 0x03u &&
               facch_queued[0].l2[1] == 0x40u &&
               facch_queued[0].l2[2] == 0x09u &&
               facch_queued[0].l2[3] == 0x03u &&
               facch_queued[0].l2[4] == 0x2du &&
               facch_queued[0].meta.block_fn == 8320u &&
               facch_queued[0].provenance == 0x4cu &&
               cobba_rf_facch_dl_span_clean(facch_queued[0].block_fn) == 1 &&
               neg.release.source_sequence ==
                   facch_queued[0].meta.source_seq &&
               neg.release.block_fn == facch_queued[0].block_fn);

        /* The RELEASE delivery marker clears while the stage stays FAILED;
         * only the handset's next protocol response advances the FSM. */
        facch_delivery_frame(&e, 4u, &facch_queued[0]);
        nq.e[nq.n++] = e;
        assert(gsm_call_p1_service(&neg, 1u) == 1);
        assert(!neg.release.pending &&
               neg.call.stage == GSM_CALL_FAILED &&
               neg.mt_call.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE);

        release_complete_6a_frame(&e, 5u, 8360u);
        nq.e[nq.n++] = e;
        assert(gsm_call_p1_service(&neg, 1u) == 1);
        assert(neg.call.stage == GSM_CALL_IDLE &&
               neg.call.reason == GSM_CALL_REASON_NONE &&
               neg.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               neg.channel_release.pending &&
               neg.mt_call.clear_cause_valid &&
               neg.mt_call.clear_cause == 17u);
        assert(facch_queue_calls == 2u &&
               facch_queued[1].l2[0] == 0x03u &&
               facch_queued[1].l2[1] == 0x62u &&
               facch_queued[1].l2[2] == 0x0du &&
               facch_queued[1].l2[3] == 0x06u &&
               facch_queued[1].l2[4] == 0x0du &&
               facch_queued[1].l2[5] == 0x00u);
        facch_delivery_frame(&e, 6u, &facch_queued[1]);
        nq.e[nq.n++] = e;
        assert(gsm_call_p1_service(&neg, 1u) == 1);
        assert(!neg.channel_release.pending && !neg.sacch_stream_on &&
               neg.call.stage == GSM_CALL_IDLE);

        disc_frame(&e, 7u, 8400u);
        nq.e[nq.n++] = e;
        assert(gsm_call_p1_service(&neg, 1u) == 1);
        assert(neg.mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY &&
               neg.release_ua.pending);
        facch_delivery_frame(&e, 8u, &facch_queued[2]);
        nq.e[nq.n++] = e;
        assert(gsm_call_p1_service(&neg, 1u) == 1);
        assert(!neg.release_ua.pending &&
               neg.mt_call.state == GSM_MT_CALL_RELEASED &&
               !neg.mt_call.traffic_link_admitted &&
               neg.call.stage == GSM_CALL_IDLE &&
               neg.call.reason == GSM_CALL_REASON_NONE &&
               neg.mt_call.clear_cause_valid &&
               neg.mt_call.clear_cause == 17u &&
               neg.t301_deadline_cycle == 0u);
    }

    /* T301 no-answer: the resting unanswered call originates network CC
     * DISCONNECT cause 19 at the dwell threshold, answers a supervisory RR
     * without advancing, consumes the handset RELEASE with RELEASE
     * COMPLETE, then originates RR Channel Release into the shared DISC/UA
     * tail.  The stage excursion is ALERTING to FAILED to IDLE with a
     * clean reason; cause 19 is recorded at origination. */
    {
        GsmCallP1Adapter t301;
        t301.rf = &g_test_rf_state;
        EvidenceQueue tq;

        memset(&tq, 0, sizeof tq);
        memset(facch_queued, 0, sizeof facch_queued);
        queue_enabled = 1;
        facch_queue_calls = 0;
        gsm_call_p1_init(&t301, next, &tq);
        seed_unanswered_traffic(&t301, 7990u, 4990u);

        /* Polling without BTS air-time progress cannot advance the timer. */
        g_test_rf_state.bts.clock.cycle = 1000000u;
        assert(gsm_call_p1_service_tick(&t301) == 0);
        assert(t301.mt_call.state == GSM_MT_CALL_WAIT_CONNECT &&
               t301.call.stage == GSM_CALL_ALERTING &&
               t301.t301_deadline_cycle == 1000000u + expected_timer_period(0u) &&
               facch_queue_calls == 0u);
        uint64_t frozen_timer = t301.t301_deadline_cycle;
        for (unsigned poll = 0; poll < 32u; ++poll)
            assert(gsm_call_p1_service_tick(&t301) == 0);
        assert(t301.t301_deadline_cycle == frozen_timer && facch_queue_calls == 0u);

        g_test_rf_state.bts.clock.cycle = frozen_timer - 1u;
        assert(gsm_call_p1_service_tick(&t301) == 0);
        assert(t301.mt_call.state == GSM_MT_CALL_WAIT_CONNECT &&
               facch_queue_calls == 0u);
        /* Expiry follows air time even with sparse service. Backpressure
         * retains the same expired deadline and protocol state. */
        g_test_rf_state.bts.clock.cycle = frozen_timer;
        queue_enabled = 0;
        assert(gsm_call_p1_service_tick(&t301) == 0);
        assert(t301.t301_deadline_cycle == frozen_timer &&
               t301.mt_call.state == GSM_MT_CALL_WAIT_CONNECT &&
               facch_queue_calls == 0u);
        queue_enabled = 1;
        assert(gsm_call_p1_service_tick(&t301) == 0);
        assert(t301.mt_call.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               t301.call.stage == GSM_CALL_FAILED &&
               t301.call.reason == GSM_CALL_REASON_REMOTE_FAILURE &&
               t301.mt_call.tx_ns == 1u && t301.mt_call.rx_ns == 1u &&
               t301.mt_call.clear_cause_valid &&
               t301.mt_call.clear_cause == 19u);
        assert(facch_queue_calls == 1u &&
               facch_queued[0].l2[0] == 0x03u &&
               facch_queued[0].l2[1] == 0x20u &&
               facch_queued[0].l2[2] == 0x15u &&
               facch_queued[0].l2[3] == 0x03u &&
               facch_queued[0].l2[4] == 0x25u &&
               facch_queued[0].l2[5] == 0x02u &&
               facch_queued[0].l2[6] == 0xe0u &&
               facch_queued[0].l2[7] == 0x93u &&
               facch_queued[0].meta.block_fn == 7990u &&
               facch_queued[0].provenance == 0x4eu &&
               cobba_rf_facch_dl_span_clean(facch_queued[0].block_fn) == 1);

        /* A late CONNECT loses the race: only the handset RELEASE (or a
         * supervisory RR ack) is consumable now. */
        connect_frame(&e, 1u, 8500u, 0x22u);
        tq.e[tq.n++] = e;
        assert(gsm_call_p1_service(&t301, 1u) == 0);
        assert(t301.mt_call.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               facch_queue_calls == 1u);
        rr_poll_frame(&e, 2u, 8510u);
        tq.e[tq.n++] = e;
        assert(gsm_call_p1_service(&t301, 1u) == 1);
        assert(t301.mt_call.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               t301.mt_call.tx_ns == 1u && t301.mt_call.rx_ns == 1u &&
               facch_queue_calls == 2u &&
               facch_queued[1].l2[0] == 0x03u &&
               facch_queued[1].l2[1] == 0x21u &&
               facch_queued[1].l2[2] == 0x01u &&
               facch_queued[1].provenance == 0x52u);

        release_ms_frame(&e, 3u, 8520u);
        tq.e[tq.n++] = e;
        assert(gsm_call_p1_service(&t301, 1u) == 1);
        assert(t301.mt_call.state ==
                   GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               t301.call.stage == GSM_CALL_IDLE &&
               t301.call.reason == GSM_CALL_REASON_NONE &&
               t301.mt_call.clear_cause_valid &&
               t301.mt_call.clear_cause == 19u);
        assert(facch_queue_calls == 3u &&
               facch_queued[2].l2[0] == 0x03u &&
               facch_queued[2].l2[1] == 0x42u &&
               facch_queued[2].l2[2] == 0x09u &&
               facch_queued[2].l2[3] == 0x03u &&
               facch_queued[2].l2[4] == 0x2au &&
               facch_queued[2].provenance == 0x45u);

        /* RR Channel Release originates on the next tick and retains its
         * delivery marker exactly like the handset-clearing tail. */
        assert(gsm_call_p1_service_tick(&t301) == 0);
        assert(t301.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               t301.channel_release.pending);
        assert(facch_queue_calls == 4u &&
               facch_queued[3].l2[0] == 0x03u &&
               facch_queued[3].l2[1] == 0x44u &&
               facch_queued[3].l2[2] == 0x0du &&
               facch_queued[3].l2[3] == 0x06u &&
               facch_queued[3].l2[4] == 0x0du &&
               facch_queued[3].l2[5] == 0x00u &&
               facch_queued[3].provenance == 0x44u &&
               t301.channel_release.source_sequence ==
                   facch_queued[3].meta.source_seq &&
               t301.channel_release.block_fn == facch_queued[3].block_fn);
        facch_delivery_frame(&e, 4u, &facch_queued[3]);
        tq.e[tq.n++] = e;
        assert(gsm_call_p1_service(&t301, 1u) == 1);
        assert(!t301.channel_release.pending && !t301.sacch_stream_on &&
               t301.call.stage == GSM_CALL_IDLE);

        disc_frame(&e, 5u, 8560u);
        tq.e[tq.n++] = e;
        assert(gsm_call_p1_service(&t301, 1u) == 1);
        assert(t301.mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY &&
               t301.release_ua.pending);
        facch_delivery_frame(&e, 6u, &facch_queued[4]);
        tq.e[tq.n++] = e;
        assert(gsm_call_p1_service(&t301, 1u) == 1);
        assert(!t301.release_ua.pending &&
               t301.mt_call.state == GSM_MT_CALL_RELEASED &&
               !t301.mt_call.traffic_link_admitted &&
               t301.call.stage == GSM_CALL_IDLE &&
               t301.call.reason == GSM_CALL_REASON_NONE &&
               t301.mt_call.clear_cause_valid &&
               t301.mt_call.clear_cause == 19u);
    }

    /* Network clearing of the answered call: the poll-boundary entry
     * originates normal CC DISCONNECT cause 16 from COMPLETE, the
     * handset RELEASE closes FAILED to IDLE with RELEASE COMPLETE,
     * and the shared DISC/UA tail releases the link with cause 16
     * sticky.  A second provision afterwards proves the radio is idle
     * and readmittable.  Pre-fix this path only echoed CLEAR toward
     * the relay, leaving the radio leg up. */
    {
        GsmCallP1Adapter nc;
        nc.rf = &g_test_rf_state;
        EvidenceQueue nq;

        memset(&nq, 0, sizeof nq);
        memset(facch_queued, 0, sizeof facch_queued);
        queue_enabled = 1;
        facch_queue_calls = 0;
        facch_live_fn_valid = 0u;
        gsm_call_p1_init(&nc, next, &nq);
        seed_active_traffic(&nc, 9000u, 6000u);

        /* A bare READY adapter has no traffic link, and a mismatched
         * stage/state pair is never clearable. */
        {
            GsmCallP1Adapter idle = nc;
            idle.call.stage = GSM_CALL_IDLE;
            idle.mt_call.state = GSM_MT_CALL_READY;
            assert(gsm_call_p1_start_network_clear(&idle) == 0);
            assert(idle.mt_call.state == GSM_MT_CALL_READY &&
                   facch_queue_calls == 0u);
            assert(gsm_call_p1_start_network_clear(NULL) == 0);
        }
        {
            GsmCallP1Adapter clearing = nc;
            clearing.call.stage = GSM_CALL_FAILED;
            clearing.mt_call.state = GSM_MT_CALL_WAIT_NETWORK_RELEASE;
            assert(gsm_call_p1_start_network_clear(&clearing) == 0);
            assert(clearing.mt_call.state ==
                       GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
                   facch_queue_calls == 0u);
        }
        /* Transport backpressure fails closed: the entry refuses with
         * protocol state untouched, and the retry succeeds once the
         * queue drains. */
        {
            GsmCallP1Adapter bp = nc;
            unsigned before_q = facch_queue_calls;
            queue_enabled = 0;
            assert(gsm_call_p1_start_network_clear(&bp) == 0);
            assert(bp.mt_call.state == GSM_MT_CALL_COMPLETE &&
                   bp.call.stage == GSM_CALL_AUDIO_LOOP &&
                   bp.mt_call.tx_ns == 0u && bp.mt_call.rx_ns == 1u &&
                   !bp.link_clear_local && !bp.mt_call.clear_cause_valid);
            assert(facch_queue_calls == before_q);
            queue_enabled = 1;
        }

        assert(gsm_call_p1_start_network_clear(&nc) == 1);
        assert(nc.mt_call.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               nc.call.stage == GSM_CALL_FAILED &&
               nc.call.reason == GSM_CALL_REASON_REMOTE_FAILURE &&
               nc.mt_call.tx_ns == 1u && nc.mt_call.rx_ns == 1u &&
               nc.mt_call.clear_cause_valid &&
               nc.mt_call.clear_cause == 16u &&
               nc.link_clear_local == 1u);
        assert(facch_queue_calls == 1u &&
               facch_queued[0].l2[0] == 0x03u &&
               facch_queued[0].l2[1] == 0x20u &&
               facch_queued[0].l2[2] == 0x15u &&
               facch_queued[0].l2[3] == 0x03u &&
               facch_queued[0].l2[4] == 0x25u &&
               facch_queued[0].l2[5] == 0x02u &&
               facch_queued[0].l2[6] == 0xe0u &&
               facch_queued[0].l2[7] == 0x90u &&
               facch_queued[0].meta.block_fn == 9000u &&
               facch_queued[0].provenance == 0x4eu);

        /* A repeat while the DISCONNECT is airborne refuses: the
         * protocol already moved, and nothing is double-queued. */
        assert(gsm_call_p1_start_network_clear(&nc) == 0);
        assert(nc.mt_call.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               facch_queue_calls == 1u);

        test_mt_cc_silence(&nc);
        /* The handset RELEASE answers our DISCONNECT with RELEASE
         * COMPLETE; FAILED closes to IDLE and cause 16 sticks. */
        release_ms_frame(&e, 7u, 9050u);
        nq.e[nq.n++] = e;
        assert(gsm_call_p1_service(&nc, 1u) == 1);
        assert(nc.mt_call.state ==
                   GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               nc.call.stage == GSM_CALL_IDLE &&
               nc.call.reason == GSM_CALL_REASON_NONE &&
               nc.mt_call.clear_cause_valid &&
               nc.mt_call.clear_cause == 16u);
        assert(facch_queue_calls == 2u &&
               facch_queued[1].l2[0] == 0x03u &&
               facch_queued[1].l2[1] == 0x42u &&
               facch_queued[1].l2[2] == 0x09u &&
               facch_queued[1].l2[3] == 0x03u &&
               facch_queued[1].l2[4] == 0x2au &&
               facch_queued[1].provenance == 0x45u);

        /* RR Channel Release originates on the next tick into the
         * shared DISC/UA tail. */
        assert(gsm_call_p1_service_tick(&nc) == 0);
        assert(nc.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               nc.channel_release.pending);
        assert(facch_queue_calls == 3u &&
               facch_queued[2].provenance == 0x44u &&
               nc.channel_release.source_sequence ==
                   facch_queued[2].meta.source_seq &&
               nc.channel_release.block_fn == facch_queued[2].block_fn);
        facch_delivery_frame(&e, 8u, &facch_queued[2]);
        nq.e[nq.n++] = e;
        assert(gsm_call_p1_service(&nc, 1u) == 1);
        assert(!nc.channel_release.pending && !nc.sacch_stream_on &&
               nc.call.stage == GSM_CALL_IDLE);

        disc_frame(&e, 9u, 9090u);
        nq.e[nq.n++] = e;
        assert(gsm_call_p1_service(&nc, 1u) == 1);
        assert(nc.mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY &&
               nc.release_ua.pending);
        facch_delivery_frame(&e, 10u, &facch_queued[3]);
        nq.e[nq.n++] = e;
        assert(gsm_call_p1_service(&nc, 1u) == 1);
        assert(!nc.release_ua.pending &&
               nc.mt_call.state == GSM_MT_CALL_RELEASED &&
               !nc.mt_call.traffic_link_admitted &&
               nc.call.stage == GSM_CALL_IDLE &&
               nc.call.reason == GSM_CALL_REASON_NONE &&
               nc.mt_call.clear_cause_valid &&
               nc.mt_call.clear_cause == 16u);

        /* Radio idle: the released endpoint rearms and provisions a
         * subsequent call. */
        assert(gsm_call_p1_rearm(&nc) == 1);
        assert(!nc.provisioned && nc.call.stage == GSM_CALL_IDLE &&
               nc.mt_call.state == GSM_MT_CALL_READY);
        assert(gsm_call_p1_provision(&nc, "123456789") == 1);
        puts("call: network clear of answered call, tail, rearm PASS");
    }

    /* Cancellation during SDCCH setup: a withdrawn internet page clears
     * the not-yet-assigned leg with DISCONNECT-16 on the SDCCH it was
     * set up on — no FACCH anchor is required — and the shared tail
     * (RELEASE COMPLETE, channel release, DISC/UA) closes the link to
     * RELEASED, radio idle, and a fresh provision. */
    {
        GsmCallP1Adapter sc;
        sc.rf = &g_test_rf_state;
        EvidenceQueue sq;
        uint32_t anchor_fn = 0u, sdcch_fn = 0u;

        memset(&sq, 0, sizeof sq);
        memset(queued, 0, sizeof queued);
        memset(&sdcch_ledger, 0, sizeof sdcch_ledger);
        queue_calls = 0u;
        facch_queue_calls = 0u;
        facch_live_fn_valid = 0u;
        gsm_call_p1_init(&sc, next, &sq);
        seed_sdcch_setup(&sc);

        /* Live air clock, not an uplink: no causal UL exists here. */
        g_test_rf_state.radio.acquisition.rpf = 5000;
        fake_live_qs = (uint64_t)5000u * 4400u;
        assert(gsm_call_p1_start_network_clear(&sc) == 1);
        assert(sc.mt_call.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               sc.call.stage == GSM_CALL_FAILED &&
               sc.mt_call.tx_ns == 1u && sc.mt_call.rx_ns == 1u &&
               sc.mt_call.clear_cause_valid &&
               sc.mt_call.clear_cause == 16u &&
               sc.link_clear_local == 1u);
        assert(gsm_ua_next_sdcch8_block(4400u, &sdcch_fn));
        anchor_fn = sdcch_fn;
        assert(queue_calls == 1u &&
               queued[0].l2[0] == 0x03u &&
               queued[0].l2[1] == 0x20u &&
               queued[0].l2[2] == 0x15u &&
               queued[0].l2[3] == 0x03u &&
               queued[0].l2[4] == 0x25u &&
               queued[0].l2[5] == 0x02u &&
               queued[0].l2[6] == 0xe0u &&
               queued[0].l2[7] == 0x90u &&
               queued[0].block_fn == anchor_fn);
        puts("call: network clear of SDCCH setup, DISCONNECT aired PASS");
        test_mt_cc_silence(&sc);

        /* The shared tail runs on the same bearer: handset RELEASE,
         * RELEASE COMPLETE, RR Channel Release, DISC/UA, all on SDCCH.
         * No FACCH diagonal marker is ever retained. */
        {
            GsmCallP1Evidence ue;
            uint8_t ul[23];
            unsigned nrel = queue_calls;

            memset(ul, GSM_MT_CALL_FILL, sizeof ul);
            ul[0] = 0x01u;
            ul[1] = 0x22u;
            ul[2] = 0x09u;
            ul[3] = 0x83u;
            ul[4] = 0x2du;
            memset(&ue, 0, sizeof ue);
            ue.type = GSM_CALL_P1_EVIDENCE_UL;
            ue.sequence = 21u;
            ue.valid = 1u;
            ue.assignment_generation = 8u;
            ue.config_epoch = 11u;
            ue.native_config_epoch = 14u;
            ue.assignment_valid = ue.config_valid = 1u;
            ue.native_config_valid = 1u;
            ue.arfcn = 1u;
            ue.bsic = 5u;
            ue.channel_type = 8u;
            ue.tn = 1u;
            ue.subslot = 0u;
            ue.tsc = 5u;
            ue.arfcn_valid = ue.bsic_valid = ue.channel_type_valid = 1u;
            ue.tn_valid = ue.subslot_valid = ue.tsc_valid = 1u;
            ue.block_fn = 4410u;
            ue.ul.meta.block_fn = 4410u;
            ue.ul.meta.cfg_epoch = 8u;
            ue.ul.meta.source_seq = 4420u;
            ue.ul.meta.arfcn = 1u;
            ue.ul.meta.bsic = 5u;
            ue.ul.meta.tn = 1u;
            ue.ul.meta.subslot = 0u;
            ue.ul.meta.tsc = 5u;
            ue.ul.decode_result = GSM_UL_DECODE_OK;
            ue.ul.lapdm.sapi = 0u;
            ue.ul.lapdm.kind = GSM_UL_LAPDM_I;
            memcpy(ue.ul.l2, ul, sizeof ul);
            sq.e[sq.n++] = ue;
            assert(gsm_call_p1_service(&sc, 1u) == 1);
            assert(sc.mt_call.state ==
                       GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
                   sc.call.stage == GSM_CALL_IDLE &&
                   sc.mt_call.clear_cause_valid &&
                   sc.mt_call.clear_cause == 16u);
            /* RELEASE COMPLETE rides the next SDCCH opportunity. */
            assert(queue_calls == nrel + 1u);
            assert(queued[nrel].l2[0] == 0x03u &&
                   queued[nrel].l2[1] == 0x42u &&
                   queued[nrel].l2[2] == 0x09u &&
                   queued[nrel].l2[4] == 0x2au);
            /* Channel release originates on the next tick, still on
             * the SDCCH. */
            assert(gsm_call_p1_service_tick(&sc) == 0);
            assert(sc.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE);
            assert(queue_calls == nrel + 2u);
            assert(queued[nrel + 1u].l2[0] == 0x03u &&
                   queued[nrel + 1u].l2[2] == 0x0du &&
                   queued[nrel + 1u].l2[4] == 0x0du);
            /* Match a real BTS SDCCH completion before awaiting DISC. */
            mt_test_current_assignment(&sc);
            assert(sc.channel_release.pending);
            test_mt_release_pending_timer(&sc);
            mt_test_sdcch_delivery(&queued[nrel + 1u]);
            (void)gsm_call_p1_service_tick(&sc);
            assert(!sc.channel_release.pending);
            test_mt_release_silence_timer(&sc);
            test_mt_release_tail_variants(&sc);
            /* Handset DISC closes the LAPDm link; the UA answers on the
             * SDCCH and retains the exact physical request. Cause16 stays
             * sticky; queue admission alone cannot release the call. */
            memset(ul, GSM_MT_CALL_FILL, sizeof ul);
            ul[0] = 0x01u;
            ul[1] = 0x53u;
            ul[2] = 0x01u;
            memcpy(ue.ul.l2, ul, sizeof ul);
            ue.sequence = 22u;
            ue.ul.meta.source_seq = 4430u;
            ue.ul.lapdm.kind = GSM_UL_LAPDM_DISC;
            sq.e[sq.n++] = ue;
            assert(gsm_call_p1_service(&sc, 1u) == 1);
            assert(sc.mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY &&
                   sc.release_ua.pending && sc.call.stage == GSM_CALL_IDLE);
            assert(queue_calls == nrel + 3u);
            mt_test_require_sdcch_ua(&sc, &queued[nrel + 2u]);
            assert(sc.mt_call.clear_cause_valid &&
                   sc.mt_call.clear_cause == 16u);
            assert(!sc.release_ua.pending);
            /* Radio idle: the released endpoint rearms and provisions
             * a subsequent call. */
            assert(gsm_call_p1_rearm(&sc) == 1);
            assert(!sc.provisioned && sc.call.stage == GSM_CALL_IDLE &&
                   sc.mt_call.state == GSM_MT_CALL_READY);
            assert(gsm_call_p1_provision(&sc, "123456789") == 1);
            puts("call: SDCCH tail RELEASED, idle, readmit PASS");
        }
    }

    /* Cancellation during ringing: a withdrawn internet page clears
     * the still-ringing call with DISCONNECT-16 (normal clearing, not
     * T301's 19), and the shared tail releases the link. */
    {
        GsmCallP1Adapter rc;
        rc.rf = &g_test_rf_state;
        EvidenceQueue rq;

        memset(&rq, 0, sizeof rq);
        memset(facch_queued, 0, sizeof facch_queued);
        queue_enabled = 1;
        facch_queue_calls = 0;
        facch_live_fn_valid = 0u;
        gsm_call_p1_init(&rc, next, &rq);
        seed_unanswered_traffic(&rc, 97600u, 76100u);

        assert(gsm_call_p1_start_network_clear(&rc) == 1);
        assert(rc.mt_call.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               rc.call.stage == GSM_CALL_FAILED &&
               rc.mt_call.tx_ns == 1u && rc.mt_call.rx_ns == 1u &&
               rc.mt_call.clear_cause_valid &&
               rc.mt_call.clear_cause == 16u &&
               rc.link_clear_local == 1u);
        assert(facch_queue_calls == 1u &&
               facch_queued[0].l2[0] == 0x03u &&
               facch_queued[0].l2[1] == 0x20u &&
               facch_queued[0].l2[2] == 0x15u &&
               facch_queued[0].l2[4] == 0x25u &&
               facch_queued[0].l2[7] == 0x90u &&
               facch_queued[0].meta.block_fn == 97600u &&
               facch_queued[0].provenance == 0x4eu);

        release_ms_frame(&e, 11u, 97650u);
        rq.e[rq.n++] = e;
        assert(gsm_call_p1_service(&rc, 1u) == 1);
        assert(rc.mt_call.state ==
                   GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               rc.call.stage == GSM_CALL_IDLE &&
               rc.mt_call.clear_cause_valid &&
               rc.mt_call.clear_cause == 16u);
        assert(gsm_call_p1_service_tick(&rc) == 0);
        assert(rc.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               rc.channel_release.pending);
        facch_delivery_frame(&e, 12u, &facch_queued[2]);
        rq.e[rq.n++] = e;
        assert(gsm_call_p1_service(&rc, 1u) == 1);
        assert(!rc.channel_release.pending && !rc.sacch_stream_on &&
               rc.call.stage == GSM_CALL_IDLE);

        disc_frame(&e, 13u, 97690u);
        rq.e[rq.n++] = e;
        assert(gsm_call_p1_service(&rc, 1u) == 1);
        assert(rc.mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY &&
               rc.release_ua.pending);
        facch_delivery_frame(&e, 14u, &facch_queued[3]);
        rq.e[rq.n++] = e;
        assert(gsm_call_p1_service(&rc, 1u) == 1);
        assert(!rc.release_ua.pending &&
               rc.mt_call.state == GSM_MT_CALL_RELEASED &&
               !rc.mt_call.traffic_link_admitted &&
               rc.call.stage == GSM_CALL_IDLE &&
               rc.mt_call.clear_cause_valid &&
               rc.mt_call.clear_cause == 16u);

        /* Radio idle: the released endpoint rearms for the next page. */
        assert(gsm_call_p1_rearm(&rc) == 1);
        assert(!rc.provisioned && rc.call.stage == GSM_CALL_IDLE &&
               rc.mt_call.state == GSM_MT_CALL_READY);
        puts("call: network clear of ringing call, tail, rearm PASS");
    }

    /* Chain-context noanswer with a UL-quiet phone (stress leg 10): after
     * a first call completes and the adapter rearms at the chain handoff,
     * the second call rests unanswered with a stale UL anchor (last UL =
     * Assignment Complete) and no further air evidence at all.  The FACCH
     * fake rejects past-FN candidates like the real air-time mapping, so
     * the stale-anchor walk fails and T301 must originate DISCONNECT-19
     * from the live BTS air clock, then clear with cause 19 through the
     * shared tail.  Pre-fix this test aborts at the firing assert
     * (nothing queued). */
    {
        GsmCallP1Adapter ch;
        ch.rf = &g_test_rf_state;
        EvidenceQueue cq;

        memset(&cq, 0, sizeof cq);
        memset(facch_queued, 0, sizeof facch_queued);
        memset(&facch_ledger, 0, sizeof facch_ledger);
        memset(&sdcch_ledger, 0, sizeof sdcch_ledger);
        memset(&page_ledger, 0, sizeof page_ledger);
        memset(&sacch_ledger, 0, sizeof sacch_ledger);
        queue_enabled = 1;
        facch_queue_calls = 0;
        facch_live_fn_valid = 0u;
        gsm_call_p1_init(&ch, next, &cq);

        /* First call as the chain observes it at handoff: fully released
         * with the exact cause recorded and nothing pending. */
        ch.provisioned = 1u;
        ch.call.stage = GSM_CALL_IDLE;
        ch.call.reason = GSM_CALL_REASON_NONE;
        ch.mt_call.state = GSM_MT_CALL_RELEASED;
        ch.mt_call.clear_cause = 17u;
        ch.mt_call.clear_cause_valid = 1u;
        ch.last_sequence = 100u;
        ch.native_last_sequence = 200u;
        ch.next_tx_source_sequence = 300u;
        assert(gsm_call_p1_rearm(&ch) == 1);
        assert(!ch.provisioned && ch.call.stage == GSM_CALL_IDLE &&
               ch.mt_call.state == GSM_MT_CALL_READY &&
               !ch.mt_call.clear_cause_valid && ch.t301_deadline_cycle == 0u &&
               ch.last_sequence == 100u &&
               ch.native_last_sequence == 200u &&
               ch.next_tx_source_sequence == 300u);

        /* Second call provisioned on a fresh tuple and driven to the
         * unanswered rest state; the UL anchor is thousands of frames
         * stale (on-air leg-10 values) while the live air clock runs on.
         * No air evidence arrives at all: the phone is UL-quiet. */
        assert(gsm_call_p1_provision(&ch, "123456789") == 1);
        ch.sacch_stream_on = 1u;
        seed_unanswered_traffic(&ch, 58908u, 519u);
        g_test_rf_state.radio.acquisition.rpf = 5000;
        g_test_rf_state.bts_phase_qs = 0u;
        fake_live_qs = (uint64_t)66637u * 5000u;
        facch_live_fn = 66637u;
        facch_live_fn_valid = 1u;

        /* The expired deadline finds the stale-anchor walk failing past-FN;
         * the live-clock fallback originates DISCONNECT-19 from current air. */
        ch.t301_deadline_cycle = 1u;
        g_test_rf_state.bts.clock.cycle = 1u;
        assert(gsm_call_p1_service(&ch, 1u) == 0);
        assert(ch.mt_call.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
               ch.call.stage == GSM_CALL_FAILED &&
               ch.call.reason == GSM_CALL_REASON_REMOTE_FAILURE &&
               ch.mt_call.clear_cause_valid &&
               ch.mt_call.clear_cause == 19u);
        assert(facch_queue_calls == 1u &&
               facch_queued[0].l2[0] == 0x03u &&
               facch_queued[0].l2[1] == 0x20u &&
               facch_queued[0].l2[2] == 0x15u &&
               facch_queued[0].l2[3] == 0x03u &&
               facch_queued[0].l2[4] == 0x25u &&
               facch_queued[0].l2[5] == 0x02u &&
               facch_queued[0].l2[6] == 0xe0u &&
               facch_queued[0].l2[7] == 0x93u &&
               facch_queued[0].meta.block_fn == 66637u &&
               facch_queued[0].provenance == 0x4eu &&
               cobba_rf_facch_dl_span_clean(facch_queued[0].block_fn) == 1 &&
               test_fn_after(facch_queued[0].block_fn, 66637u));

        /* The handset RELEASE answers from live air and closes FAILED to
         * IDLE with RELEASE COMPLETE; cause 19 sticks. */
        release_ms_frame(&e, 102u, 66650u);
        cq.e[cq.n++] = e;
        assert(gsm_call_p1_service(&ch, 1u) == 1);
        assert(ch.mt_call.state ==
                   GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
               ch.call.stage == GSM_CALL_IDLE &&
               ch.call.reason == GSM_CALL_REASON_NONE &&
               ch.mt_call.clear_cause_valid &&
               ch.mt_call.clear_cause == 19u);
        assert(facch_queue_calls == 2u &&
               facch_queued[1].l2[0] == 0x03u &&
               facch_queued[1].l2[1] == 0x42u &&
               facch_queued[1].l2[2] == 0x09u &&
               facch_queued[1].l2[3] == 0x03u &&
               facch_queued[1].l2[4] == 0x2au &&
               facch_queued[1].provenance == 0x45u);

        /* RR Channel Release originates on the next tick into the shared
         * DISC/UA tail. */
        assert(gsm_call_p1_service(&ch, 1u) == 0);
        assert(ch.mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
               ch.channel_release.pending);
        assert(facch_queue_calls == 3u &&
               facch_queued[2].l2[0] == 0x03u &&
               facch_queued[2].l2[1] == 0x44u &&
               facch_queued[2].l2[2] == 0x0du &&
               facch_queued[2].l2[3] == 0x06u &&
               facch_queued[2].l2[4] == 0x0du &&
               facch_queued[2].l2[5] == 0x00u &&
               facch_queued[2].provenance == 0x44u &&
               ch.channel_release.source_sequence ==
                   facch_queued[2].meta.source_seq &&
               ch.channel_release.block_fn == facch_queued[2].block_fn);
        facch_delivery_frame(&e, 103u, &facch_queued[2]);
        cq.e[cq.n++] = e;
        assert(gsm_call_p1_service(&ch, 1u) == 1);
        assert(!ch.channel_release.pending && !ch.sacch_stream_on &&
               ch.call.stage == GSM_CALL_IDLE);

        disc_frame(&e, 104u, 66690u);
        cq.e[cq.n++] = e;
        assert(gsm_call_p1_service(&ch, 1u) == 1);
        assert(ch.mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY &&
               ch.release_ua.pending);
        facch_delivery_frame(&e, 105u, &facch_queued[3]);
        cq.e[cq.n++] = e;
        assert(gsm_call_p1_service(&ch, 1u) == 1);
        assert(!ch.release_ua.pending &&
               ch.mt_call.state == GSM_MT_CALL_RELEASED &&
               !ch.mt_call.traffic_link_admitted &&
               ch.call.stage == GSM_CALL_IDLE &&
               ch.call.reason == GSM_CALL_REASON_NONE &&
               ch.mt_call.clear_cause_valid &&
               ch.mt_call.clear_cause == 19u);
        facch_live_fn_valid = 0u;
    }

    /* Paging repetition on RACH silence: a page aired while the handset
     * was still retiring the previous dedicated link may never be
     * answered.  After the dwell the same page is repeated in the same
     * transaction (no reset, no baseline, no cursor churn), so a RACH for
     * either page copy is consumed normally. */
    {
        GsmCallP1Adapter pg;
        pg.rf = &g_test_rf_state;
        EvidenceQueue pq;

        memset(&pq, 0, sizeof pq);
        queue_enabled = 1;
        queue_page_calls = 0;
        gsm_call_p1_init(&pg, next, &pq);
        assert(gsm_call_p1_provision(&pg, "123456789") == 1);
        assert(queue_page_calls == 1u);
        e = evidence(GSM_CALL_P1_EVIDENCE_PAGE, 1u);
        pq.e[pq.n++] = e;
        assert(gsm_call_p1_service(&pg, 1u) == 1);
        assert(pg.call.stage == GSM_CALL_RACH_IA);

        /* Short silences re-page nothing; service calls do not count time. */
        g_test_rf_state.bts.clock.cycle = 2000000u;
        assert(gsm_call_p1_service(&pg, 1u) == 0);
        assert(pg.call.stage == GSM_CALL_RACH_IA &&
               pg.repage_deadline_cycle == 2000000u + expected_timer_period(1u) &&
               queue_page_calls == 1u);
        uint64_t frozen_timer = pg.repage_deadline_cycle;
        for (unsigned poll = 0; poll < 32u; ++poll)
            assert(gsm_call_p1_service(&pg, 1u) == 0);
        assert(pg.repage_deadline_cycle == frozen_timer && queue_page_calls == 1u);

        g_test_rf_state.bts.clock.cycle = frozen_timer - 1u;
        assert(gsm_call_p1_service(&pg, 1u) == 0);
        assert(queue_page_calls == 1u);
        /* Air-time expiry repeats the page in the same transaction. */
        g_test_rf_state.bts.clock.cycle = frozen_timer;
        assert(gsm_call_p1_service(&pg, 1u) == 0);
        assert(queue_page_calls == 2u && pg.repage_deadline_cycle == 0u &&
               pg.call.stage == GSM_CALL_RACH_IA && pg.provisioned &&
               pg.last_sequence == 1u && !strcmp(pg.imsi, "123456789"));

        /* The duplicate page marker is ignored; the late RACH (for either
         * page copy) advances the same transaction and stops the timer. */
        e = evidence(GSM_CALL_P1_EVIDENCE_PAGE, 2u);
        pq.e[pq.n++] = e;
        assert(gsm_call_p1_service(&pg, 1u) == 0);
        assert(pg.call.stage == GSM_CALL_RACH_IA);
        e = evidence(GSM_CALL_P1_EVIDENCE_RACH, 3u);
        pq.e[pq.n++] = e;
        assert(gsm_call_p1_service(&pg, 1u) == 1);
        assert(pg.call.stage == GSM_CALL_PAGING_RESPONSE &&
               queue_page_calls == 2u);
        /* RACH progress stops the timer on the next tick. */
        assert(gsm_call_p1_service(&pg, 1u) == 0);
        assert(pg.repage_deadline_cycle == 0u && queue_page_calls == 2u);
    }

    test_sdcch_early_reject();
    puts("gsm_call_adapter: physical SABM/UA/native + MT queue sequencing PASS");
    return 0;
}
