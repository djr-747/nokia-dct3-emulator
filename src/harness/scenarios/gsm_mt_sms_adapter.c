#include "harness/scenarios/gsm_mt_sms_adapter.h"
#include "harness/scenarios/gsm_mt_sms_internal.h"
#include "harness/scenarios/gsm_mt_sms_link.h"
#include "harness/scenarios/gsm_mt_sms_native.h"
#include "mad2/cobba.h"

/* NOTE: the exact-fn +17 DL->UL offsets below are measured
 * live (P1-UL audit: phone answers at the labelled +17, e.g. SAPI3 SABM
 * DL 9996 answered by UA UL 10013).  Oracle's tree uses +16 and passes on
 * its undrifted grid; the uplink grid phase drifts ~1 fn/leg here.
 * Worklog:. */
#include "gsm/l1/gsm_ul.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/clocks.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <ctype.h>

/* Weak seams keep this event-fed adapter unit-testable without the complete
 * RF model.  A missing physical queue/ledger is absence of evidence. */
extern int cobba_rf_bts_queue_sdcch_dl(CobbaRfOwner *o, const CobbaRfSdcchDlRequest *)
    __attribute__((weak));
extern void cobba_rf_sdcch_dl_ledger(CobbaRfOwner *o, GsmBtsSdcchDl *) __attribute__((weak));
extern int cobba_rf_bts_queue_page(GsmBtsState *, CobbaRadio *, CobbaHandset *, int, int, uint32_t, const char *) __attribute__((weak));
extern void cobba_rf_page_ledger(CobbaRfOwner *o, GsmBtsPage *) __attribute__((weak));
extern void cobba_rf_p1_stream_baseline(CobbaRfOwner *o) __attribute__((weak));
extern void cobba_rf_bts_rx_assignment_clear(CobbaRfOwner *o) __attribute__((weak));
/* GUI composition supplies the recorder. Headless/unit builds have no
 * timeline sink; select that explicitly rather than an optional link symbol. */
#ifdef DCT3_SDL
extern void dct3_mt_timeline_note(const char *leg, const char *event);
#endif

static void tl_note(const char *event)
{
#ifdef DCT3_SDL
    dct3_mt_timeline_note("mt-sms", event);
#else
    (void)event;
#endif
}

enum {
    TX_SOURCE_SMS = 0x53u,
    TX_PROV_CIPHER = 0x35u,
    TX_PROV_RR = 0x52u,
    TX_PROV_SAPI3_SABM = 0x33u,
    TX_PROV_SMS_I = 0x49u,
    TX_PROV_SMS_RR = 0x72u,
    TX_PROV_SMS_CP_ACK = 0x41u,
    TX_PROV_SMS_RELEASE = 0x52u,
    TX_PROV_SMS_DISC_UA = 0x73u,
};

static int tuple_valid(const CobbaRfP1Event *e)
{
    return e && e->assignment_valid && e->config_valid &&
           e->assignment_generation && e->config_epoch && e->arfcn_valid &&
           e->bsic_valid && e->channel_type_valid && e->tn_valid &&
           e->subslot_valid && e->tsc_valid && e->arfcn <= 1023u &&
           e->bsic < 64u && e->channel_type == 8u && e->tn < 8u &&
           e->subslot == 0u && e->tsc < 8u && e->arfcn != 0u;
}

static int assignment_match(const GsmMtSmsAdapter *a,
                            const CobbaRfP1Event *e)
{
    return a && e && a->assigned && tuple_valid(e) &&
           e->assignment_generation == a->assignment_generation &&
           e->config_epoch == a->config_epoch &&
           e->arfcn == a->arfcn && e->bsic == a->bsic &&
           e->channel_type == a->channel_type && e->tn == a->tn &&
           e->subslot == a->subslot && e->tsc == a->tsc;
}

static int ul_valid(const GsmMtSmsAdapter *a, const CobbaRfP1Event *e)
{
    const GsmUlBlockMeta *m;
    if (!assignment_match(a, e) || e->ul.decode_result != GSM_UL_DECODE_OK ||
        !e->ul.meta.source_seq || e->ul.meta.cfg_epoch != a->assignment_generation ||
        e->ul.meta.block_fn >= GSM_UA_FN_MODULUS ||
        e->ul.meta.arfcn != a->arfcn || e->ul.meta.bsic != a->bsic ||
        e->ul.meta.tn != a->tn || e->ul.meta.subslot != a->subslot ||
        e->ul.meta.tsc != a->tsc)
        return 0;
    m = &e->ul.meta;
    return e->block_fn == m->block_fn;
}

static int pending_ledger_match(const GsmMtSmsAdapter *a)
{
    GsmBtsSdcchDl l;
    if (!a || !a->pending.pending || !cobba_rf_sdcch_dl_ledger)
        return 0;
    memset(&l, 0, sizeof l);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_sdcch_dl_ledger(&cobba_owner, &l);
    return l.delivered > a->pending.delivered_floor &&
           l.source_seq == a->pending.source_seq &&
           l.block_fn == a->pending.block_fn &&
           l.assignment_generation == a->assignment_generation &&
           l.cfg_epoch == a->config_epoch &&
           l.native_config_epoch == a->native_config_epoch &&
           l.source == TX_SOURCE_SMS && l.provenance == a->pending.provenance &&
           l.arfcn == a->arfcn && l.bsic == a->bsic &&
           l.tn == a->tn && l.subslot == a->subslot && l.tsc == a->tsc &&
           memcmp(l.l2, a->pending.l2, GSM_UA_L2_BYTES) == 0;
}

static uint64_t next_source(const GsmMtSmsAdapter *a)
{
    uint64_t n = a ? a->next_tx_source_sequence + 1u : 0u;
    return n ? n : 1u;
}

int gsm_mt_sms_i_queue_l2(GsmMtSmsAdapter *a, const uint8_t *l2,
                   uint32_t anchor_fn, int after, uint8_t kind,
                   uint8_t provenance)
{
    CobbaRfSdcchDlRequest r;
    GsmBtsSdcchDl old;
    uint32_t block_fn;
    uint64_t source;

    if (!a || !l2 || !a->assigned || !cobba_rf_bts_queue_sdcch_dl ||
        !cobba_rf_sdcch_dl_ledger ||
        anchor_fn >= GSM_UA_FN_MODULUS || !provenance)
        return 0;
    if (after) {
        if (!gsm_ua_next_sdcch8_block_after(anchor_fn, &block_fn))
            return 0;
    } else if (!gsm_ua_next_sdcch8_block(anchor_fn, &block_fn)) {
        return 0;
    }
    memset(&r, 0, sizeof r);
    source = next_source(a);
    /* The metadata block is the causal UL/previous DL anchor; the request's
     * explicit block_fn is the scheduled downlink opportunity. */
    r.meta.block_fn = anchor_fn;
    r.meta.cfg_epoch = a->config_epoch;
    r.meta.source_seq = source;
    r.meta.arfcn = a->arfcn; r.meta.bsic = a->bsic;
    r.meta.tn = a->tn; r.meta.subslot = a->subslot; r.meta.tsc = a->tsc;
    memcpy(r.l2, l2, GSM_UA_L2_BYTES);
    r.assignment_generation = a->assignment_generation;
    r.native_config_epoch = a->native_config_epoch;
    r.source = TX_SOURCE_SMS; r.provenance = provenance;
    r.externally_validated = 1u; r.block_fn = block_fn;
    memset(&old, 0, sizeof old);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    if (cobba_rf_sdcch_dl_ledger)
        cobba_rf_sdcch_dl_ledger(&cobba_owner, &old);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(a->rf);
    if (!cobba_rf_bts_queue_sdcch_dl(&cobba_owner2, &r))
        return 0;
    a->next_tx_source_sequence = source;
    a->last_tx_source_sequence = source;
    a->last_tx_provenance = provenance;
    memset(&a->pending, 0, sizeof a->pending);
    a->pending.pending = 1u; a->pending.kind = kind;
    a->pending.provenance = provenance;
    a->pending.cancel_generation=a->cancel_generation;
    a->pending.source_seq = source; a->pending.block_fn = block_fn;
    a->pending.delivered_floor = old.delivered;
    a->pending.invalidated_floor = old.invalidated;
    a->pending.missed_floor = old.missed;
    memcpy(a->pending.l2, l2, GSM_UA_L2_BYTES);
    return 1;
}

/* Select network ciphering policy before the transaction. The default
 * network serves SMS unciphered, consistently with registration. */
void gsm_mt_sms_adapter_set_no_cipher(GsmMtSmsAdapter *a, int on)
{
    if (a) a->no_cipher = on ? 1u : 0u;
}

static int queue_cipher_if_ready(GsmMtSmsAdapter *a)
{
    uint8_t l2[GSM_UA_L2_BYTES];
    if (!a || a->aborting || a->state != GSM_MT_SMS_ADAPTER_WAIT_UA ||
        a->pending.pending || !a->contention_ua_delivered ||
        !a->paging_response_seen)
        return 0;
    memset(l2, 0x2Bu, sizeof l2);
    l2[0] = 0x03u; l2[1] = 0x00u; l2[2] = 0x0Du;
    l2[3] = 0x06u; l2[4] = 0x35u;
    l2[5] = a->rf && a->rf->bts.registration_auth.enabled ? 1u : 0u;
    if (!gsm_mt_sms_i_queue_l2(a, l2, a->contention_ua_block_fn, 1,
                  GSM_MT_SMS_ADAPTER_PENDING_CIPHER, TX_PROV_CIPHER))
        return 0;
    a->contention_native_seen = (uint8_t)gsm_mt_sms_native_join_ready(a);
    a->state = GSM_MT_SMS_ADAPTER_WAIT_CIPHER_DELIVERY;
    a->native_pending = 0u;
    return 1;
}

static int queue_rr_if_ready(GsmMtSmsAdapter *a, uint32_t anchor_fn,
                             uint8_t final)
{
    uint8_t rr[GSM_UA_L2_BYTES];
    if (!a || a->aborting || a->pending.pending)
        return 0;
    memset(rr, 0x2Bu, sizeof rr);
    /* Honest N(R): the next expected handset N(S). A fresh link (no
     * I-frame received yet) reports N(R)=0; the live 3310 aborts the
     * SDCCH when RR claims N(R)=1 for a frame never sent. */
    /* A polled I command needs an RR response with F set (TS 44.006
     * 8.5.2.1). The network response uses C/R=0. */
    rr[0] = final ? 0x01u : 0x03u;
    rr[1] = (uint8_t)(0x01u | final | ((a->sapi0_rx_nr & 7u) << 5));
    rr[2] = 0x01u;
    if (!gsm_mt_sms_i_queue_l2(a, rr, anchor_fn, 0,
                  GSM_MT_SMS_ADAPTER_PENDING_RR, TX_PROV_RR))
        return 0;
    memcpy(a->rr_l2, rr, sizeof rr);
    a->state = GSM_MT_SMS_ADAPTER_WAIT_RR_DELIVERY;
    return 1;
}

/* T200-style SAPI3 SABM retransmission (GSM 04.06 section 5.4): the live
 * handset sometimes never hears SABM#1 (single-missed-DL).  Re-air the
 * stored, byte-identical SABM on the downlink grid (after=0) when no UA
 * arrives within 200 frames, max 5 tries.  BTS-side only: no L3 re-commit
 * (the one-shot handshake already committed on the first delivery). */
#define GSM_MT_SMS_SAPI3_SABM_RETRY_FRAMES 200u
#define GSM_MT_SMS_SAPI3_SABM_MAX_RETRIES 5u
static int requeue_sapi3_if_stale(GsmMtSmsAdapter *a, uint32_t fn)
{
    uint32_t block_fn;
    if (!a || a->aborting || a->state != GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA ||
        !a->sapi3_sabm_delivered || a->pending.pending ||
        a->sapi3_sabm_retries >= GSM_MT_SMS_SAPI3_SABM_MAX_RETRIES ||
        fn >= GSM_UA_FN_MODULUS ||
        ((fn + GSM_UA_FN_MODULUS - a->sapi3_sabm_air_fn) %
         GSM_UA_FN_MODULUS) < GSM_MT_SMS_SAPI3_SABM_RETRY_FRAMES)
        return 0;
    if (!gsm_mt_sms_i_queue_l2(a, a->sapi3_sabm_l2, fn, 0,
                  GSM_MT_SMS_ADAPTER_PENDING_SAPI3_SABM_RETRY,
                  TX_PROV_SAPI3_SABM))
        return 0;
    block_fn = a->pending.block_fn;
    a->sapi3_sabm_air_fn = block_fn;
    a->sapi3_sabm_block_fn = block_fn;
    ++a->sapi3_sabm_retries;
    printf("[gsm-sms] sapi3 retry #%u air blk=%u\n",
           a->sapi3_sabm_retries, block_fn);
    return 1;
}

/* Host-stepped SAPI3 SABM retry drive (WCRD pattern).  The P1 event clocks
 * (UL, SACCH) both go quiet when the handset stops the uplink, so the
 * scheduler re-asks on host steps instead: ~4M steps ≈ one T200 period.
 * Anchors the re-air 200 frames past the latest airing on the DL grid. */
#define GSM_MT_SMS_SAPI3_RETRY_STEP_GAP 4000000ull
int gsm_mt_sms_adapter_retry_sapi3(GsmMtSmsAdapter *a, uint64_t steps)
{
    uint32_t anchor;
    if (!a || a->aborting || a->state != GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA ||
        !a->sapi3_sabm_delivered || a->pending.pending ||
        a->sapi3_sabm_retries >= GSM_MT_SMS_SAPI3_SABM_MAX_RETRIES)
        return 0;
    if (!a->sapi3_retry_last_step) {
        a->sapi3_retry_last_step = steps;
        return 0;
    }
    if (steps - a->sapi3_retry_last_step < GSM_MT_SMS_SAPI3_RETRY_STEP_GAP)
        return 0;
    anchor = (a->sapi3_sabm_air_fn + GSM_MT_SMS_SAPI3_SABM_RETRY_FRAMES) %
        GSM_UA_FN_MODULUS;
    if (!gsm_mt_sms_i_queue_l2(a, a->sapi3_sabm_l2, anchor, 0,
                  GSM_MT_SMS_ADAPTER_PENDING_SAPI3_SABM_RETRY,
                  TX_PROV_SAPI3_SABM))
        return 0;
    a->sapi3_sabm_air_fn = a->pending.block_fn;
    a->sapi3_sabm_block_fn = a->pending.block_fn;
    a->sapi3_retry_last_step = steps;
    ++a->sapi3_sabm_retries;
    printf("[gsm-sms] sapi3 retry #%u air blk=%u\n",
           a->sapi3_sabm_retries, a->pending.block_fn);
    return 1;
}

/* Re-air the stored I-frame after T200 without committing its L3 bytes
 * again. The live peer drives the timeout from the BTS air clock. */
#define GSM_MT_SMS_I_RETRY_FRAMES 200u
#define GSM_MT_SMS_I_RETRY_STEP_GAP 4000000ull
#define GSM_MT_SMS_I_RETRY_MAX 5u

static int sms_i_retry_pending(const GsmMtSmsAdapter *a)
{
    return a && !a->aborting && a->state == GSM_MT_SMS_ADAPTER_SMS_WAIT_I_ACK &&
        a->sms_expected_ul_valid && !a->pending.pending &&
        a->sms_i_retries < GSM_MT_SMS_I_RETRY_MAX &&
        a->sms_i_air_fn < GSM_UA_FN_MODULUS;
}

static int requeue_sms_i(GsmMtSmsAdapter *a, uint32_t anchor_fn)
{
    uint8_t frame[GSM_UA_L2_BYTES];
    memcpy(frame, a->sms_tx.frame, sizeof frame);
    /* LAPDm T200 recovery (44.006 §8.5.7): poll for the handset's
     * current N(R), even if it already accepted and acknowledged this I-frame. */
    frame[1] |= 0x10u;
    if (!gsm_mt_sms_i_queue_l2(a, frame, anchor_fn, 1,
                  GSM_MT_SMS_ADAPTER_PENDING_SMS_I_RETRY, TX_PROV_SMS_I))
        return 0;
    ++a->sms_i_retries;
    printf("[gsm-sms] sms-i retry #%u air blk=%u\n",
           a->sms_i_retries, a->pending.block_fn);
    return 1;
}

static int requeue_sms_i_if_stale(GsmMtSmsAdapter *a)
{
    if (!sms_i_retry_pending(a) || !a->rf || !a->sms_i_retry_qs ||
        a->rf->bts.clock.qs < a->sms_i_retry_qs)
        return 0;
    return requeue_sms_i(a, gsm_mt_sms_i_live_anchor(a));
}

static void set_sms_i_retry_deadline(GsmMtSmsAdapter *a)
{
    uint64_t now = a->rf->bts.clock.qs;
    uint64_t interval = GSM_MT_SMS_I_RETRY_FRAMES * GSM_QS_PER_FRAME;
    a->sms_i_retry_qs = now > UINT64_MAX - interval ? UINT64_MAX : now + interval;
}

int gsm_mt_sms_adapter_retry_sms_i(GsmMtSmsAdapter *a, uint64_t steps)
{
    if (!sms_i_retry_pending(a))
        return 0;
    if (!a->sms_i_retry_last_step) {
        a->sms_i_retry_last_step = steps;
        return 0;
    }
    if (steps - a->sms_i_retry_last_step < GSM_MT_SMS_I_RETRY_STEP_GAP)
        return 0;
    if (!requeue_sms_i(a, a->sms_i_air_fn))
        return 0;
    a->sms_i_air_fn = a->pending.block_fn;
    a->sms_i_retry_last_step = steps;
    return 1;
}

/* Network T3109 policy: five seconds after transmitted CHANNEL RELEASE.
 * The BTS clock keeps running when the handset stops sending frames. */
#define GSM_MT_SMS_RELEASE_GUARD_CYCLES (5u * GSM_MCU_HZ)
static int service_release_timer(GsmMtSmsAdapter *a)
{
    if (!a || !a->rf ||
        (a->state != GSM_MT_SMS_ADAPTER_SMS_WAIT_RELEASE_ACK &&
         a->state != GSM_MT_SMS_ADAPTER_SMS_WAIT_DISC) ||
        !a->release_deadline_cycle || a->pending.pending ||
        a->rf->bts.clock.cycle < a->release_deadline_cycle)
        return 0;
    gsm_mt_sms_i_physical_complete(a);
    tl_note("complete-release-silence");
    return 1;
}

static int queue_sapi3_if_ready(GsmMtSmsAdapter *a)
{
    GsmMtSmsTx tx;
    if (!a || a->aborting || a->pending.pending || !a->rr_delivered ||
        a->state != GSM_MT_SMS_ADAPTER_WAIT_RR_DELIVERY ||
        gsm_mt_sms_prepare_tx(&a->sms, &tx) != GSM_SMS_OK ||
        tx.kind != GSM_MT_SMS_FRAME_SABM)
        return 0;
    if (!gsm_mt_sms_i_queue_l2(a, tx.frame, a->rr_block_fn, 1,
                  GSM_MT_SMS_ADAPTER_PENDING_SAPI3_SABM, TX_PROV_SAPI3_SABM))
        return 0;
    a->sapi3_tx = tx;
    a->sapi3_tx_pending = 1u;
    memcpy(a->sapi3_sabm_l2, tx.frame, GSM_UA_L2_BYTES);
    a->sapi3_sabm_air_fn = a->pending.block_fn;
    a->sapi3_sabm_retries = 0u;
    a->state = GSM_MT_SMS_ADAPTER_WAIT_SAPI3_SABM_DELIVERY;
    return 1;
}

/* Queue one observationally prepared CP/RP frame.  Admission owns the token;
 * pure gsm_mt_sms state advances only in service_delivery after the physical
 * downlink ledger reports the exact source/tuple/block. */
static int queue_sms_if_ready(GsmMtSmsAdapter *a)
{
    GsmMtSmsTx tx;
    uint8_t kind, prov;
    int after;

    if (!a || a->aborting || !a->link_established || a->pending.pending || a->sms_tx_pending)
        return 0;
    if (a->sms.state != GSM_MT_SMS_SEND_I &&
        a->sms.state != GSM_MT_SMS_SEND_RR &&
        a->sms.state != GSM_MT_SMS_SEND_CP_ACK)
        return 0;
    if (gsm_mt_sms_prepare_tx(&a->sms, &tx) != GSM_SMS_OK)
        return 0;
    if (a->sms.state == GSM_MT_SMS_SEND_I && !a->sms.tx_offset &&
        !gsm_mt_sms_i_payload_permitted(a)) return 0;
    if (tx.kind == GSM_MT_SMS_FRAME_I) {
        /* SEND_CP_ACK is an I frame but has a distinct provenance. */
        if (a->sms.state == GSM_MT_SMS_SEND_CP_ACK) {
            kind = GSM_MT_SMS_ADAPTER_PENDING_SMS_CP_ACK;
            prov = TX_PROV_SMS_CP_ACK;
        } else {
            kind = GSM_MT_SMS_ADAPTER_PENDING_SMS_I;
            prov = TX_PROV_SMS_I;
        }
    } else if (tx.kind == GSM_MT_SMS_FRAME_RR) {
        kind = GSM_MT_SMS_ADAPTER_PENDING_SMS_RR;
        prov = TX_PROV_SMS_RR;
    } else {
        return 0;
    }
    after = a->sms_anchor_after != 0u;
    if (!gsm_mt_sms_i_queue_l2(a, tx.frame, a->sms_anchor_fn, after, kind, prov))
        return 0;
    a->sms_tx = tx;
    a->sms_tx_pending = 1u;
    if (kind == GSM_MT_SMS_ADAPTER_PENDING_SMS_I) a->payload_started = 1u;
    if (kind == GSM_MT_SMS_ADAPTER_PENDING_SMS_I)
        a->state = GSM_MT_SMS_ADAPTER_SMS_WAIT_I_DELIVERY;
    else if (kind == GSM_MT_SMS_ADAPTER_PENDING_SMS_RR)
        a->state = GSM_MT_SMS_ADAPTER_SMS_WAIT_RR_DELIVERY;
    else
        a->state = GSM_MT_SMS_ADAPTER_SMS_WAIT_CP_ACK_DELIVERY;
    a->sms_anchor_after = 0u;
    return 1;
}

static int queue_release_if_ready(GsmMtSmsAdapter *a)
{
    uint8_t l2[GSM_UA_L2_BYTES];

    if (!a || (!a->link_established && !(a->aborting && a->contention_ua_delivered)) || a->pending.pending ||
        a->state != GSM_MT_SMS_ADAPTER_SMS_RELEASE_TX_READY)
        return 0;
    gsm_mt_sms_link_build_release(a, l2);
    if (!gsm_mt_sms_i_queue_l2(a, l2, a->aborting ? gsm_mt_sms_i_live_anchor(a) : a->sms_anchor_fn, a->aborting ? 1 : a->sms_anchor_after,
                  GSM_MT_SMS_ADAPTER_PENDING_RELEASE, TX_PROV_SMS_RELEASE))
        return 0;
    memcpy(a->release_l2, l2, sizeof l2);
    a->release_block_fn = a->pending.block_fn;
    a->state = GSM_MT_SMS_ADAPTER_SMS_WAIT_RELEASE_DELIVERY;
    a->sms_anchor_after = 0u;
    return 1;
}

static int queue_disc_ua_if_ready(GsmMtSmsAdapter *a)
{
    uint8_t l2[GSM_UA_L2_BYTES];

    if (!a || (!a->link_established && !(a->aborting && a->contention_ua_delivered)) || a->pending.pending ||
        a->state != GSM_MT_SMS_ADAPTER_SMS_DISC_UA_TX_READY ||
        !gsm_ua_build_disc_ua(l2))
        return 0;
    if (!gsm_mt_sms_i_queue_l2(a, l2, a->aborting ? gsm_mt_sms_i_live_anchor(a) : a->sms_anchor_fn, a->aborting ? 1 : 0,
                  GSM_MT_SMS_ADAPTER_PENDING_DISC_UA, TX_PROV_SMS_DISC_UA))
        return 0;
    memcpy(a->disc_ua_l2, l2, sizeof l2);
    a->disc_ua_block_fn = a->pending.block_fn;
    a->state = GSM_MT_SMS_ADAPTER_SMS_WAIT_DISC_UA_DELIVERY;
    return 1;
}

static int sms_ul_match(const GsmMtSmsAdapter *a, const CobbaRfP1Event *e,
                        uint32_t expected_fn)
{
    uint32_t dist;

    if (!a || !e || e->type != COBBA_RF_P1_UL_BLOCK || !ul_valid(a, e) ||
        e->sequence <= a->sms_ul_floor_event_seq ||
        e->ul.meta.block_fn >= GSM_UA_FN_MODULUS ||
        expected_fn >= GSM_UA_FN_MODULUS)
        return 0;
    if (e->ul.meta.block_fn == expected_fn)
        return 1;
    /* Phone-grid answer: the live 3310 acks on its own 51-subchannel phase
     * (last accepted UL + 51k, e.g. RR at 3228 for a DL+17 expectation of
     * 3230), not only on the nominal DL+17 block. */
    if (a->sms_last_ul_fn >= GSM_UA_FN_MODULUS)
        return 0;
    dist = (e->ul.meta.block_fn + GSM_UA_FN_MODULUS - a->sms_last_ul_fn) %
        GSM_UA_FN_MODULUS;
    return dist != 0u && dist % GSM_UA_SDCCH8_PERIOD == 0u;
}

static int service_sms_ul(GsmMtSmsAdapter *a, const CobbaRfP1Event *e)
{
    GsmMtSmsRx rx;
    enum gsm_mt_sms_adapter_state before;
    uint32_t expected;

    if (!a || !e || !a->link_established || !a->sms_expected_ul_valid)
        return 0;
    expected = a->sms_expected_ul_fn;
    if (!sms_ul_match(a, e, expected) || e->ul.lapdm.sapi != 3u)
        return 0;
    before = a->state;
    if (before == GSM_MT_SMS_ADAPTER_SMS_WAIT_I_ACK) {
        if (e->ul.lapdm.kind != GSM_UL_LAPDM_RR &&
            e->ul.lapdm.kind != GSM_UL_LAPDM_I)
            return 0;
    } else if (before == GSM_MT_SMS_ADAPTER_SMS_WAIT_CP_ACK) {
        if (e->ul.lapdm.kind != GSM_UL_LAPDM_I)
            return 0;
    } else if (before == GSM_MT_SMS_ADAPTER_SMS_WAIT_RP_ACK) {
        if (e->ul.lapdm.kind != GSM_UL_LAPDM_I)
            return 0;
    } else if (before == GSM_MT_SMS_ADAPTER_SMS_WAIT_FINAL_RR) {
        if (e->ul.lapdm.kind != GSM_UL_LAPDM_RR)
            return 0;
    } else {
        return 0;
    }
    if (gsm_mt_sms_prepare_rx(&a->sms, e->ul.l2, &rx) != GSM_SMS_OK ||
        gsm_mt_sms_commit_rx(&a->sms, &rx) != GSM_SMS_OK)
        return 0;
    a->sms_ul_floor_event_seq = e->sequence;
    a->sms_last_ul_fn = e->ul.meta.block_fn;
    a->sms_expected_ul_valid = 0u;
    if (before == GSM_MT_SMS_ADAPTER_SMS_WAIT_CP_ACK)
        tl_note("cp-ack-ul");
    else if (before == GSM_MT_SMS_ADAPTER_SMS_WAIT_RP_ACK)
        tl_note(gsm_mt_sms_handset_error(&a->sms, NULL) ? "rp-error-ul" : "rp-ack-ul");
    if (before == GSM_MT_SMS_ADAPTER_SMS_WAIT_FINAL_RR) {
        if (!gsm_mt_sms_done(&a->sms)) {
            a->state = GSM_MT_SMS_ADAPTER_FAILED;
            return 0;
        }
        /* CP/RP completion is only the protocol boundary.  Keep the
         * physical SDCCH assigned until the RR Channel Release, handset RR
         * ACK, DISC, and BTS UA have all crossed their exact ledgers. */
        a->sms_anchor_fn = e->ul.meta.block_fn;
        a->sms_anchor_after = 0u;
        a->state = GSM_MT_SMS_ADAPTER_SMS_RELEASE_TX_READY;
        (void)queue_release_if_ready(a);
        return 1;
    }
    if (a->sms.state == GSM_MT_SMS_SEND_I) {
        a->sms_anchor_fn = e->ul.meta.block_fn;
        a->sms_anchor_after = 0u;
        a->state = GSM_MT_SMS_ADAPTER_SMS_TX_READY;
        (void)queue_sms_if_ready(a);
    } else if (a->sms.state == GSM_MT_SMS_SEND_RR) {
        a->sms_anchor_fn = e->ul.meta.block_fn;
        a->sms_anchor_after = 0u;
        a->state = GSM_MT_SMS_ADAPTER_SMS_TX_READY;
        (void)queue_sms_if_ready(a);
    } else if (a->sms.state == GSM_MT_SMS_WAIT_CP_ACK) {
        /* CP-ACK follows the handset RR at its next same-subslot UL
         * opportunity; unlike RP-ACK this is a distinct strict stage. */
        a->sms_expected_ul_fn = (e->ul.meta.block_fn + 51u) % GSM_UA_FN_MODULUS;
        a->sms_expected_ul_valid = 1u;
        a->state = GSM_MT_SMS_ADAPTER_SMS_WAIT_CP_ACK;
    } else if (a->sms.state == GSM_MT_SMS_WAIT_RP_ACK) {
        a->sms_anchor_fn = e->ul.meta.block_fn;
        a->sms_anchor_after = 0u;
        a->state = GSM_MT_SMS_ADAPTER_SMS_TX_READY;
        (void)queue_sms_if_ready(a);
    }
    return 1;
}

static int service_delivery(GsmMtSmsAdapter *a)
{
    uint8_t kind;
    if (!a || !pending_ledger_match(a))
        return 0;
    if (gsm_mt_sms_i_abort_delivered(a)) return 1;
    kind = a->pending.kind;
    if (kind == GSM_MT_SMS_ADAPTER_PENDING_CIPHER) {
        a->cipher_block_fn = a->pending.block_fn;
        /* The cipher command went out as our N(S)=0; the release seam
         * (and any later SAPI-0 I-frame) continues at N(S)=1. */
        a->sapi0_tx_ns = 1u;
        memset(&a->pending, 0, sizeof a->pending);
        a->state = GSM_MT_SMS_ADAPTER_WAIT_CIPHER_COMPLETE;
        return 1;
    }
    if (kind == GSM_MT_SMS_ADAPTER_PENDING_RR) {
        a->rr_delivered = 1u; a->rr_block_fn = a->pending.block_fn;
        memset(&a->pending, 0, sizeof a->pending);
        (void)queue_sapi3_if_ready(a);
        return 1;
    }
    if (kind == GSM_MT_SMS_ADAPTER_PENDING_SAPI3_SABM) {
        if (!a->sapi3_tx_pending ||
            gsm_mt_sms_commit_tx(&a->sms, &a->sapi3_tx) != GSM_SMS_OK) {
            a->state = GSM_MT_SMS_ADAPTER_FAILED;
            return 0;
        }
        a->sapi3_tx_pending = 0u;
        a->sapi3_sabm_delivered = 1u;
        a->sapi3_sabm_block_fn = a->pending.block_fn;
        a->sapi3_retry_last_step = 0u;
        memset(&a->pending, 0, sizeof a->pending);
        a->state = GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA;
        return 1;
    }
    if (kind == GSM_MT_SMS_ADAPTER_PENDING_SAPI3_SABM_RETRY) {
        /* Retransmission air-timestamp refresh only: the one-shot L3 SABM
         * handshake committed on the first delivery; never re-commit. */
        a->sapi3_sabm_block_fn = a->pending.block_fn;
        a->sapi3_sabm_delivery_sequence = a->last_sequence;
        memset(&a->pending, 0, sizeof a->pending);
        a->state = GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA;
        return 1;
    }
    if (kind == GSM_MT_SMS_ADAPTER_PENDING_SMS_I) {
        if (!a->sms_tx_pending ||
            gsm_mt_sms_commit_tx(&a->sms, &a->sms_tx) != GSM_SMS_OK) {
            a->state = GSM_MT_SMS_ADAPTER_FAILED;
            return 0;
        }
        a->sms_tx_pending = 0u;
        a->sms_expected_ul_fn = (a->pending.block_fn + 17u) % GSM_UA_FN_MODULUS;
        a->sms_expected_ul_valid = 1u;
        a->sms_i_air_fn = a->pending.block_fn;
        set_sms_i_retry_deadline(a);
        a->sms_i_retries = 0u;
        a->sms_i_retry_last_step = 0u;
        memset(&a->pending, 0, sizeof a->pending);
        a->state = GSM_MT_SMS_ADAPTER_SMS_WAIT_I_ACK;
        tl_note("cp-data-dl");
        return 1;
    }
    if (kind == GSM_MT_SMS_ADAPTER_PENDING_SMS_I_RETRY) {
        /* T200 retransmission air-timestamp refresh only: the one-shot L3
         * I-frame committed on the first delivery; never re-commit. The UL
         * expectation rebases on the latest airing. */
        a->sms_i_air_fn = a->pending.block_fn;
        set_sms_i_retry_deadline(a);
        a->sms_expected_ul_fn = (a->pending.block_fn + 17u) % GSM_UA_FN_MODULUS;
        a->sms_expected_ul_valid = 1u;
        memset(&a->pending, 0, sizeof a->pending);
        a->state = GSM_MT_SMS_ADAPTER_SMS_WAIT_I_ACK;
        return 1;
    }
    if (kind == GSM_MT_SMS_ADAPTER_PENDING_SMS_RR) {
        uint32_t rr_fn = a->pending.block_fn;
        uint8_t rr_stage = a->sms.rr_stage;
        if (!a->sms_tx_pending ||
            gsm_mt_sms_commit_tx(&a->sms, &a->sms_tx) != GSM_SMS_OK) {
            a->state = GSM_MT_SMS_ADAPTER_FAILED;
            return 0;
        }
        a->sms_tx_pending = 0u;
        memset(&a->pending, 0, sizeof a->pending);
        if (rr_stage == GSM_MT_SMS_RR_STAGE_CP_ACK ||
            rr_stage == GSM_MT_SMS_RR_STAGE_RP_SEGMENT) {
            a->sms_expected_ul_fn = (rr_fn + 17u) % GSM_UA_FN_MODULUS;
            a->sms_expected_ul_valid = 1u;
            a->state = GSM_MT_SMS_ADAPTER_SMS_WAIT_RP_ACK;
        } else if (rr_stage == GSM_MT_SMS_RR_STAGE_RP_ACK || rr_stage == GSM_MT_SMS_RR_STAGE_RP_ERROR) {
            a->sms_anchor_fn = rr_fn;
            a->sms_anchor_after = 1u;
            a->state = GSM_MT_SMS_ADAPTER_SMS_TX_READY;
            /* CP-ACK follows the physically delivered RP-result response RR. */
            (void)queue_sms_if_ready(a);
        } else {
            a->state = GSM_MT_SMS_ADAPTER_FAILED;
            return 0;
        }
        return 1;
    }
    if (kind == GSM_MT_SMS_ADAPTER_PENDING_SMS_CP_ACK) {
        if (!a->sms_tx_pending ||
            gsm_mt_sms_commit_tx(&a->sms, &a->sms_tx) != GSM_SMS_OK) {
            a->state = GSM_MT_SMS_ADAPTER_FAILED;
            return 0;
        }
        a->sms_tx_pending = 0u;
        a->sms_expected_ul_fn = (a->pending.block_fn + 17u) % GSM_UA_FN_MODULUS;
        a->sms_expected_ul_valid = 1u;
        memset(&a->pending, 0, sizeof a->pending);
        a->state = GSM_MT_SMS_ADAPTER_SMS_WAIT_FINAL_RR;
        tl_note("cp-ack-dl");
        return 1;
    }
    if (kind == GSM_MT_SMS_ADAPTER_PENDING_RELEASE) {
        a->release_block_fn = a->pending.block_fn;
        a->release_ack_ul_block_fn =
            (a->pending.block_fn + 17u) % GSM_UA_FN_MODULUS;
        memset(&a->pending, 0, sizeof a->pending);
        a->sms_expected_ul_fn = a->release_ack_ul_block_fn;
        a->sms_expected_ul_valid = 1u;
        if (!a->release_deadline_cycle)
            a->release_deadline_cycle =
                a->rf->bts.clock.cycle + GSM_MT_SMS_RELEASE_GUARD_CYCLES;
        a->state = GSM_MT_SMS_ADAPTER_SMS_WAIT_RELEASE_ACK;
        tl_note("release");
        return 1;
    }
    if (kind == GSM_MT_SMS_ADAPTER_PENDING_DISC_UA) {
        uint8_t valid = a->disc_seen &&
                        memcmp(a->pending.l2, a->disc_ua_l2,
                               GSM_UA_L2_BYTES) == 0;
        if (!valid) {
            a->state = GSM_MT_SMS_ADAPTER_FAILED;
            return 0;
        }
        memset(&a->pending, 0, sizeof a->pending);
        /* Assignment teardown is a physical side effect and is deliberately
         * deferred until the immutable UA delivery ledger advances. */
        gsm_mt_sms_i_physical_complete(a);
        tl_note("complete");
        return 1;
    }
    return 0;
}

/* Faithful BTS re-paging: while a delivered page is still unanswered (no
 * RACH), keep the subscriber armed on every paging cycle. The air interface
 * sets the cadence — each queue lands on the next strictly-future paging
 * occasion — so the adapter only re-arms when no page is in flight. The
 * first RACH stops re-arming; at most one already-airborne page can still
 * deliver afterwards and the exchange ignores it (exactly-once). */

int gsm_mt_sms_adapter_poll(GsmMtSmsAdapter *a)
{
    int n = 0;
    enum gsm_mt_sms_adapter_state before;
    if (!a || !a->started)
        return -1;
    gsm_mt_sms_i_expiry_check(a);
    before = a->state;
    if (service_delivery(a)) {
        n++;
        if (a->sms_expected_ul_valid)
            a->sms_ul_floor_event_seq = a->last_sequence;
        if (before == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_SABM_DELIVERY &&
            a->state == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA)
            a->sapi3_sabm_delivery_sequence = a->last_sequence;
    }
    n += gsm_mt_sms_i_abort_poll(a);
    if (a->state == GSM_MT_SMS_ADAPTER_WAIT_CIPHER_COMPLETE &&
        a->cipher_complete_pending && !a->pending.pending &&
        queue_rr_if_ready(a, a->cipher_complete_anchor_fn,
                          a->cipher_complete_final)) {
        a->cipher_complete_pending = 0u;
        a->cipher_complete_seen = 1u;
        n++;
    }
    if (gsm_mt_sms_i_rearm_page(a)) n++;
    if (queue_cipher_if_ready(a)) n++;
    if (queue_sapi3_if_ready(a)) n++;
    if (queue_sms_if_ready(a)) n++;
    if (requeue_sms_i_if_stale(a)) n++;
    if (queue_release_if_ready(a)) n++;
    if (queue_disc_ua_if_ready(a)) n++;
    n += service_release_timer(a);
    return n;
}

const char *gsm_mt_sms_adapter_state_name(enum gsm_mt_sms_adapter_state s)
{
    static const char *const names[] = {
        "wait-page", "wait-rach", "wait-agch", "wait-assignment",
        "wait-paging-response", "wait-ua", "wait-cipher-delivery",
        "wait-cipher-complete",
        "wait-rr-delivery", "wait-sapi3-sabm-delivery", "wait-sapi3-ua",
        "established", "sms-tx-ready", "sms-wait-i-delivery",
        "sms-wait-i-ack", "sms-wait-cp-ack", "sms-wait-rp-ack",
        "sms-wait-rr-delivery", "sms-wait-cp-ack-delivery", "sms-wait-final-rr",
        "sms-release-tx-ready", "sms-wait-release-delivery",
        "sms-wait-release-ack", "sms-wait-disc", "sms-disc-ua-tx-ready",
        "sms-wait-disc-ua-delivery",
        "sms-complete", "failed", "abort-ack-tx-ready", "wait-abort-ack-delivery"
    };
    return (unsigned)s < sizeof names / sizeof names[0] ? names[s] : "invalid";
}

int gsm_mt_sms_adapter_established(const GsmMtSmsAdapter *a)
{ return a && a->link_established; }

int gsm_mt_sms_adapter_complete(const GsmMtSmsAdapter *a)
{ return a && a->transaction_complete; }

int gsm_mt_sms_adapter_service_event(GsmMtSmsAdapter *a,
                                     const CobbaRfP1Event *e)
{
    uint64_t prior_sequence;
    enum gsm_mt_sms_adapter_state before;
    if (!a || !e || !a->started || !e->sequence ||
        e->sequence <= a->last_sequence)
        return 0;
    prior_sequence = a->last_sequence;
    before = a->state;
    a->last_sequence = e->sequence;
    gsm_mt_sms_i_expiry_check(a);
    {
        int delivered = service_delivery(a);
        /* If delivery and the next UL marker are observed in one frontend
         * tick, the marker's sequence must still be newer than the prior
         * floor.  service_delivery() cannot know whether this call came from
         * poll() or service_event(), so use the pre-update sequence here. */
        if (delivered && a->sms_expected_ul_valid)
            a->sms_ul_floor_event_seq = prior_sequence;
    }
    if (before == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_SABM_DELIVERY &&
        a->state == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA)
        a->sapi3_sabm_delivery_sequence = prior_sequence;
    if (e->valid && ul_valid(a,e) && gsm_mt_sms_i_cancel_ul(a,e)) return 1;
    (void)queue_cipher_if_ready(a);
    (void)queue_sapi3_if_ready(a);
    (void)queue_sms_if_ready(a);
    (void)queue_release_if_ready(a);
    (void)queue_disc_ua_if_ready(a);
    /* A live uplink proves the handset hears this SDCCH; a SAPI3 SABM it
     * never answered is re-aired on the T200 budget, not left to park.
     * SACCH keeps the same 200-frame clock when the uplink goes quiet
     * (the live 3310 stops idle ULs ~200f after an unheard SABM). */
    if (e->type == COBBA_RF_P1_SACCH_DL && e->block_fn < GSM_UA_FN_MODULUS)
        (void)requeue_sapi3_if_stale(a, e->block_fn);
    else if (e->type == COBBA_RF_P1_UL_BLOCK && ul_valid(a, e))
        (void)requeue_sapi3_if_stale(a, e->ul.meta.block_fn);
    if (!e->valid)
        return 0;
    if (a->state == GSM_MT_SMS_ADAPTER_WAIT_PAGE &&
        e->type == COBBA_RF_P1_PAGE) {
        a->page_seen = 1u; a->state = GSM_MT_SMS_ADAPTER_WAIT_RACH;
        tl_note("page");
        (void)gsm_mt_sms_i_rearm_page(a);
        return 1;
    }
    /* Repeat delivery while still unanswered: one re-arm per paging cycle.
     * The exchange itself advances exactly once (on the first page above);
     * these ticks only keep the subscriber armed until RACH. */
    if (a->state == GSM_MT_SMS_ADAPTER_WAIT_RACH &&
        e->type == COBBA_RF_P1_PAGE && a->page_seen && !a->rach_seen) {
        (void)gsm_mt_sms_i_rearm_page(a);
        return 1;
    }
    if (a->state == GSM_MT_SMS_ADAPTER_WAIT_RACH &&
        e->type == COBBA_RF_P1_RACH && e->decoded && e->block_fn < GSM_UA_FN_MODULUS) {
        a->rach_seen = 1u; a->state = GSM_MT_SMS_ADAPTER_WAIT_AGCH; return 1;
    }
    if (a->state == GSM_MT_SMS_ADAPTER_WAIT_AGCH &&
        e->type == COBBA_RF_P1_AGCH) {
        a->agch_seen = 1u; a->state = GSM_MT_SMS_ADAPTER_WAIT_ASSIGNMENT; return 1;
    }
    if (a->state == GSM_MT_SMS_ADAPTER_WAIT_ASSIGNMENT &&
        e->type == COBBA_RF_P1_ASSIGNMENT && tuple_valid(e)) {
        a->assigned = 1u;
        a->assignment_generation = e->assignment_generation;
        a->config_epoch = e->config_epoch;
        a->native_config_epoch = e->native_config_epoch;
        a->arfcn = e->arfcn; a->bsic = e->bsic;
        a->channel_type = e->channel_type; a->tn = e->tn;
        a->subslot = e->subslot; a->tsc = e->tsc;
        a->assignment_valid = e->assignment_valid;
        a->config_valid = e->config_valid;
        a->native_config_valid = e->native_config_valid;
        a->arfcn_valid = e->arfcn_valid; a->bsic_valid = e->bsic_valid;
        a->channel_type_valid = e->channel_type_valid;
        a->tn_valid = e->tn_valid; a->subslot_valid = e->subslot_valid;
        a->tsc_valid = e->tsc_valid;
        a->access_deadline_cycle = a->rf->bts.clock.cycle > UINT64_MAX-5u*GSM_MCU_HZ ?
            UINT64_MAX : a->rf->bts.clock.cycle+5u*GSM_MCU_HZ;
        a->state = GSM_MT_SMS_ADAPTER_WAIT_PAGING_RESPONSE;
        return 1;
    }
    if (a->state == GSM_MT_SMS_ADAPTER_WAIT_PAGING_RESPONSE &&
        e->type == COBBA_RF_P1_UL_BLOCK && ul_valid(a, e) &&
        e->ul.lapdm.kind == GSM_UL_LAPDM_SABM && e->ul.lapdm.sapi == 0u &&
        gsm_mt_sms_link_paging_response_valid(e->ul.l2) && !a->pending.pending) {
        uint8_t ua[GSM_UA_L2_BYTES];
        /* cobba.c owns the automatic contention-UA queue for every decoded
         * SAPI-0 SABM.  Re-queueing it here would duplicate the air block;
         * retain the immutable echo and wait for the P1 UA ledger marker. */
        if (!gsm_ua_build_from_sabm(e->ul.l2, ua))
            return 0;
        memcpy(a->paging_response_l2, e->ul.l2, GSM_UA_L2_BYTES);
        memcpy(a->contention_ua_l2, ua, GSM_UA_L2_BYTES);
        a->paging_response_seen = 1u;
        a->paging_response_source_seq = e->ul.meta.source_seq;
        a->paging_response_block_fn = e->ul.meta.block_fn;
        a->sms_last_ul_fn = e->ul.meta.block_fn;
        /* The received SABM stops access supervision. Allow the real
         * contention UA its own bounded lower-link completion interval. */
        a->access_deadline_cycle = a->rf->bts.clock.cycle > UINT64_MAX-5u*GSM_MCU_HZ ?
            UINT64_MAX : a->rf->bts.clock.cycle+5u*GSM_MCU_HZ;
        a->state = GSM_MT_SMS_ADAPTER_WAIT_UA;
        if (a->native_pending)
            (void)queue_cipher_if_ready(a);
        return 1;
    }
    if (a->state == GSM_MT_SMS_ADAPTER_WAIT_UA &&
        e->type == COBBA_RF_P1_UA && assignment_match(a, e) &&
        e->block_fn < GSM_UA_FN_MODULUS && a->paging_response_seen &&
        !a->contention_ua_delivered) {
        uint32_t expected;
        if (!gsm_ua_next_sdcch8_block(a->paging_response_block_fn,
                                      &expected) || e->block_fn != expected ||
            e->delivery_fn != (expected + 3u) % GSM_UA_FN_MODULUS)
            return 0;
        if (a->native_pending &&
            (e->delivery_fn != a->native_pending_report.fn ||
             memcmp(a->native_pending_report.body + 10u,
                    a->contention_ua_l2, GSM_UA_L2_BYTES) != 0))
            a->native_pending = 0u;
        a->contention_ua_delivered = 1u;
        a->contention_ua_block_fn = e->block_fn;
        a->contention_ua_delivery_fn = e->delivery_fn;
        /* Fresh SAPI-0 link: V(S)=V(R)=0 until the first I-frame each
         * way. The cipher command (when sent) consumes our N(S)=0 at
         * delivery; the release seam reads the live tuple. */
        a->sapi0_tx_ns = 0u;
        a->sapi0_rx_nr = 0u;
        /* The no-command option applies to clear operation only. */
        if (a->no_cipher && !(a->rf && a->rf->bts.registration_auth.enabled))
            (void)queue_rr_if_ready(a, a->contention_ua_block_fn, 0u);
        else
            (void)queue_cipher_if_ready(a);
        return 1;
    }
    if (a->state == GSM_MT_SMS_ADAPTER_WAIT_CIPHER_COMPLETE &&
        e->type == COBBA_RF_P1_UL_BLOCK && ul_valid(a, e) &&
        e->ul.lapdm.kind == GSM_UL_LAPDM_I && e->ul.lapdm.sapi == 0u &&
        gsm_mt_sms_link_cipher_complete_valid(e->ul.l2) && !a->cipher_complete_seen &&
        !a->cipher_complete_pending) {
        a->cipher_complete_pending = 1u;
        a->cipher_complete_final = e->ul.l2[1] & 0x10u;
        a->cipher_complete_anchor_fn = e->ul.meta.block_fn;
        a->cipher_complete_source_seq = e->ul.meta.source_seq;
        gsm_mt_sms_link_note_sapi0_uplink(a, e);
        if (gsm_mt_sms_adapter_poll(a) > 0)
            return 1;
        return 0;
    }
    if (a->state == GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA &&
        e->type == COBBA_RF_P1_UL_BLOCK && ul_valid(a, e) &&
        e->ul.lapdm.kind == GSM_UL_LAPDM_UA && e->ul.lapdm.sapi == 3u &&
        gsm_mt_sms_link_sapi3_ua_valid(e->ul.l2) &&
        e->sequence > a->sapi3_sabm_delivery_sequence) {
        uint32_t exp =
            (a->sapi3_sabm_block_fn + 17u) % GSM_UA_FN_MODULUS;
        uint32_t fwd = (e->ul.meta.block_fn + GSM_UA_FN_MODULUS - exp) %
            GSM_UA_FN_MODULUS;
        /* ±5 frame window: the emulator TX grid drifts while the phone
         * answers on its own valid grid. Anything wider still trips the
         * wire with the exact offset. */
        if (fwd > 5u && fwd < GSM_UA_FN_MODULUS - 5u) {
            if (!a->ul_fn_mismatch_count) {
                a->ul_fn_mismatch_expected = exp;
                a->ul_fn_mismatch_observed = e->ul.meta.block_fn;
                a->ul_fn_mismatch_seq = e->sequence;
            }
            a->ul_fn_mismatch_count++;
        } else {
            GsmMtSmsRx rx;
            if (gsm_mt_sms_prepare_rx(&a->sms, e->ul.l2, &rx) != GSM_SMS_OK ||
                gsm_mt_sms_commit_rx(&a->sms, &rx) != GSM_SMS_OK)
                return 0;
            a->link_established = 1u;
            a->sapi3_ua_ul_block_fn = e->ul.meta.block_fn;
            a->sms_last_ul_fn = e->ul.meta.block_fn;
            a->sms_anchor_fn = e->ul.meta.block_fn;
            a->sms_anchor_after = 0u;
            a->sms_ul_floor_event_seq = e->sequence;
            a->state = GSM_MT_SMS_ADAPTER_SMS_TX_READY;
            (void)queue_sms_if_ready(a);
            return 1;
        }
    }
    if (a->state == GSM_MT_SMS_ADAPTER_SMS_WAIT_RELEASE_ACK &&
        e->ul.lapdm.kind == GSM_UL_LAPDM_RR && e->ul.lapdm.sapi == 0u &&
        gsm_mt_sms_link_release_ack_valid(a,e->ul.l2) && a->sms_expected_ul_valid &&
        sms_ul_match(a, e, a->release_ack_ul_block_fn)) {
        a->release_ack_seen = 1u;
        gsm_mt_sms_link_note_sapi0_uplink(a, e);
        a->sms_expected_ul_valid = 0u;
        a->release_ack_ul_block_fn = e->ul.meta.block_fn;
        a->sms_last_ul_fn = e->ul.meta.block_fn;
        /* The native ROM emits DISC on its following uplink SDCCH
         * opportunity.  Uplink-to-uplink cadence is one 51-frame SDCCH/8
         * multiframe; +16 is only the paired downlink-to-uplink offset. */
        a->sms_expected_ul_fn =
            (e->ul.meta.block_fn + GSM_UA_SDCCH8_PERIOD) %
            GSM_UA_FN_MODULUS;
        a->sms_expected_ul_valid = 1u;
        a->sms_ul_floor_event_seq = e->sequence;
        a->state = GSM_MT_SMS_ADAPTER_SMS_WAIT_DISC;
        return 1;
    }
    if (a->state == GSM_MT_SMS_ADAPTER_SMS_WAIT_DISC &&
        e->ul.lapdm.kind == GSM_UL_LAPDM_DISC && e->ul.lapdm.sapi == 0u &&
        gsm_ua_disc_valid(e->ul.l2) && a->sms_expected_ul_valid &&
        sms_ul_match(a, e, a->sms_expected_ul_fn)) {
        a->disc_seen = 1u;
        a->disc_ul_block_fn = e->ul.meta.block_fn;
        a->sms_expected_ul_valid = 0u;
        a->sms_last_ul_fn = e->ul.meta.block_fn;
        a->sms_anchor_fn = e->ul.meta.block_fn;
        a->sms_anchor_after = 0u;
        a->state = GSM_MT_SMS_ADAPTER_SMS_DISC_UA_TX_READY;
        (void)queue_disc_ua_if_ready(a);
        return 1;
    }
    if (a->link_established && service_sms_ul(a, e))
        return 1;
    return 0;
}
