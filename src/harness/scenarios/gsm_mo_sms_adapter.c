#include "harness/scenarios/gsm_mo_sms_adapter.h"
#include "harness/scenarios/gsm_mo_sms_native.h"
#include "mad2/cobba.h"

/* NOTE: the exact-fn +17 DL->UL offsets below are measured
 * live (P1-UL audit: phone answers at the labelled +17 on this grid),
 * not derived.  Oracle's tree uses +16 and passes on its undrifted grid;
 * the uplink grid phase drifts ~1 fn/leg here, so the SAPI3 SABM wait is
 * grid-calibrated per leg instead (mo_sms_expected_ul_after).  Worklog:
 *. */
#include "gsm/l1/gsm_ul.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/clocks.h"

#include <string.h>
#include <stddef.h>

extern int cobba_rf_p1_stream_pop(CobbaRfOwner *o, CobbaRfP1Event *) __attribute__((weak));
extern void cobba_rf_p1_stream_baseline(CobbaRfOwner *o) __attribute__((weak));
extern int cobba_rf_bts_queue_sdcch_dl(CobbaRfOwner *o, const CobbaRfSdcchDlRequest *)
    __attribute__((weak));
extern void cobba_rf_sdcch_dl_ledger(CobbaRfOwner *o, GsmBtsSdcchDl *) __attribute__((weak));
extern void cobba_rf_bts_rx_assignment_clear(CobbaRfOwner *o) __attribute__((weak));

enum {
    TX_SOURCE_MO_SMS = 0x4Fu,
    PROV_CIPHER = 0x35u,
    PROV_RR = 0x52u,
    PROV_SAPI3_UA = 0x33u,
    PROV_SMS = 0x49u,
    PROV_RELEASE = 0x44u,
    PROV_DISC_UA = 0x73u
};

static int tuple_valid(const CobbaRfP1Event *e)
{
    return e && e->assignment_valid && e->config_valid &&
           e->assignment_generation && e->config_epoch && e->arfcn_valid &&
           e->bsic_valid && e->channel_type_valid && e->tn_valid &&
           e->subslot_valid && e->tsc_valid && e->arfcn && e->arfcn <= 1023u &&
           e->bsic < 64u && e->channel_type == 8u && e->tn < 8u &&
           e->subslot == 0u && e->tsc < 8u;
}

static int assignment_match(const GsmMoSmsAdapter *a,
                            const CobbaRfP1Event *e)
{
    return a && e && a->assigned && tuple_valid(e) &&
           e->assignment_generation == a->assignment_generation &&
           e->config_epoch == a->config_epoch &&
           e->arfcn == a->arfcn && e->bsic == a->bsic &&
           e->channel_type == a->channel_type && e->tn == a->tn &&
           e->subslot == a->subslot && e->tsc == a->tsc;
}

static int ul_valid(const GsmMoSmsAdapter *a, const CobbaRfP1Event *e)
{
    const GsmUlBlockMeta *m;
    if (!assignment_match(a, e) || e->type != COBBA_RF_P1_UL_BLOCK ||
        e->ul.decode_result != GSM_UL_DECODE_OK || !e->ul.meta.source_seq ||
        e->ul.meta.cfg_epoch != a->assignment_generation ||
        e->ul.meta.block_fn >= GSM_UA_FN_MODULUS ||
        e->ul.meta.arfcn != a->arfcn || e->ul.meta.bsic != a->bsic ||
        e->ul.meta.tn != a->tn || e->ul.meta.subslot != a->subslot ||
        e->ul.meta.tsc != a->tsc)
        return 0;
    m = &e->ul.meta;
    return e->block_fn == m->block_fn;
}

static int fill_tail(const uint8_t *p, unsigned at)
{
    if (!p || at > GSM_UA_L2_BYTES) return 0;
    for (unsigned i = at; i < GSM_UA_L2_BYTES; ++i)
        if (p[i] != 0x2Bu) return 0;
    return 1;
}

static uint64_t deadline_after(const GsmMoSmsAdapter *a, uint64_t cycles)
{
    uint64_t now = a->rf ? a->rf->bts.clock.cycle : 0u;
    return now > UINT64_MAX-cycles ? UINT64_MAX : now+cycles;
}

static uint32_t live_anchor(const GsmMoSmsAdapter *a)
{
    /* BTS time and the configured RF grid, never handset receipt state. */
    if (a->rf && a->rf->radio.acquisition.rpf > 0) {
        uint64_t qs = a->rf->bts.clock.qs + a->rf->bts_phase_qs;
        return (uint32_t)((qs/(unsigned)a->rf->radio.acquisition.rpf) %
                          GSM_UA_FN_MODULUS);
    }
    return a->tx_anchor_fn;
}

static void physical_complete(GsmMoSmsAdapter *a)
{
    CobbaRfOwner owner = cobba_rf_owner_from_state(a->rf);
    /* A retired procedure must not clear a newer assignment. */
    if (a->rf && a->rf->bts.assignment_generation == a->assignment_generation &&
        a->rf->bts.epoch == a->config_epoch &&
        cobba_rf_bts_rx_assignment_clear)
        cobba_rf_bts_rx_assignment_clear(&owner);
    memset(&a->pending,0,sizeof a->pending);
    a->link_established = 0u; a->physical_complete = 1u;
    a->expected_ul_valid = 0u; a->tx_ready = 0u;
    a->state = GSM_MO_SMS_ADAPTER_COMPLETE;
}

static void begin_cancel(GsmMoSmsAdapter *a, uint8_t kind, uint32_t anchor)
{
    if (a->cancel_kind && kind >= a->cancel_kind) return;
    a->cancel_kind = kind; ++a->cancel_generation;
    if (!a->cancel_admission_deadline_cycle)
        a->cancel_admission_deadline_cycle=deadline_after(a,5u*GSM_MCU_HZ);
    if (!a->protocol_complete) a->cancelled = 1u;
    a->tx_ready = 0u; a->expected_ul_valid = 0u;
    a->tx_anchor_fn = anchor;
    /* Retain an already-admitted DL token until its exact delivery. */
    if (!a->pending.pending)
        a->state = kind == GSM_MO_SMS_CANCEL_TIMER ?
            GSM_MO_SMS_ADAPTER_RELEASE_TX_READY :
            GSM_MO_SMS_ADAPTER_ABORT_ACK_TX_READY;
}

static int service_route_fence(GsmMoSmsAdapter *a)
{
    if (!a->rf || !a->assigned || a->physical_complete) return a->physical_complete;
    if (a->rf->bts.epoch==a->config_epoch &&
        a->rf->bts.assignment_generation==a->assignment_generation) return 0;
    if (!a->protocol_complete) a->cancelled=1u;
    physical_complete(a);
    return 1;
}

static void service_timers(GsmMoSmsAdapter *a)
{
    uint64_t now;
    if (!a->rf || service_route_fence(a)) return;
    now = a->rf->bts.clock.cycle;
    /* Network policy: TR2N=30s waiting for the service; overall signalling
     * guard=60s from contention UA. TS 24.011 section 10 does not prescribe
     * these network values. Expiry aborts CM, never invents an RP result. */
    if (!a->cancel_kind && !a->protocol_complete &&
        ((a->transaction_deadline_cycle && now >= a->transaction_deadline_cycle) ||
         (a->sms.result_pending && a->rp_deadline_cycle && now >= a->rp_deadline_cycle)))
        begin_cancel(a, GSM_MO_SMS_CANCEL_TIMER, live_anchor(a));
    /* A radio/control admission failure is not T3109 and is not an RP
     * outcome. Give teardown five seconds to reach the physical queue. */
    if (a->cancel_admission_deadline_cycle && now>=a->cancel_admission_deadline_cycle &&
        !a->pending.pending && !a->release_deadline_cycle)
        physical_complete(a);
    /* T3109 policy, matching MT: five seconds after actual CHANNEL RELEASE
     * transmission, including the case where the handset goes silent. */
    if (a->release_deadline_cycle && now >= a->release_deadline_cycle &&
        !a->pending.pending &&
        (a->cancel_kind || a->state == GSM_MO_SMS_ADAPTER_WAIT_RELEASE_ACK ||
         a->state == GSM_MO_SMS_ADAPTER_WAIT_DISC))
        physical_complete(a);
}

static int classmark2_valid(const uint8_t *cm)
{
    /* Mirror of the MO-call negotiator (gsm_mo_call.c): classmark 2
     * advertises per-phone capabilities (GSM 04.08 10.5.1.6), so ES IND /
     * CM3 bits negotiate; only the spare-0 gates reject. */
    if (!cm || (cm[0] & 0x80u))
        return 0;
    if ((cm[0] & 0xe0u) && (cm[1] & 0x80u))
        return 0;
    return 1;
}

int gsm_mo_sms_adapter_service_sabm_valid(const uint8_t *l2)
{
    /* Parse, don't allowlist: framing + CM service type 04 (SMS) match
     * exactly; the classmark negotiates per-phone capabilities. */
    static const uint8_t prefix[] = {
        0x05u, 0x24u, 0x04u, 0x03u
    };
    if (!l2 || l2[0] != 0x01u || l2[1] != 0x3Fu || l2[2] != 0x41u ||
        memcmp(l2 + 3u, prefix, sizeof prefix) ||
        !classmark2_valid(l2 + 7u) || l2[10] != 0x08u)
        return 0;
    /* The CM SERVICE REQUEST carries an eight-octet Mobile Identity LV.
     * The identity is runtime data (the 5110 capture is 59 50 10 00 00 00
     * 01 02, while the fixture uses 29 80 10 00 00 00 00 10), so retain the
     * IMSI type/odd parity and BCD digit checks instead of one hard-coded ID. */
    if ((l2[11] & 0x07u) != 1u)
        return 0;
    if (!(l2[11] & 0x08u)) return 0;
    for (unsigned i = 11u; i < 19u; ++i) {
        if ((l2[i] >> 4) > 9u || (i > 11u && (l2[i] & 0x0Fu) > 9u))
            return 0;
    }
    return fill_tail(l2, 19u);
}

static int cipher_complete_valid(const uint8_t *l2)
{
    return l2 && l2[0] == 0x01u && (l2[1] & 0xEFu) == 0x20u &&
           l2[2] == 0x09u && l2[3] == 0x06u && l2[4] == 0x32u &&
           fill_tail(l2, 5u);
}

static int sapi3_sabm_valid(const uint8_t *l2)
{
    return l2 && l2[0] == 0x0Du && l2[1] == 0x3Fu && l2[2] == 0x01u &&
           fill_tail(l2, 3u);
}

/* First uplink opportunity at this leg's grid phase after a downlink fn.
 * The uplink subchannel phase drifts between legs (measured fn%51==17 on
 * the MT leg, ==16 on the MO leg): the SAPI0 SABM this same SDCCH already
 * carried pins the leg's phase, so the SAPI3 answer is expected at the
 * first opportunity with that phase after the RR instead of at a fixed
 * DL-relative offset. */
static uint32_t mo_sms_expected_ul_after(const GsmMoSmsAdapter *a,
                                         uint32_t dl_fn)
{
    uint32_t grid = a->sabm_block_fn % GSM_UA_SDCCH8_PERIOD;
    uint32_t want = (grid + GSM_UA_SDCCH8_PERIOD -
                     (dl_fn % GSM_UA_SDCCH8_PERIOD)) % GSM_UA_SDCCH8_PERIOD;
    if (want == 0u)
        want = GSM_UA_SDCCH8_PERIOD;
    return (dl_fn + want) % GSM_UA_FN_MODULUS;
}

static uint64_t next_source(const GsmMoSmsAdapter *a)
{
    uint64_t n = a ? a->next_tx_source_sequence + 1u : 0u;
    return n ? n : 1u;
}

static int queue_l2(GsmMoSmsAdapter *a, const uint8_t *l2,
                    uint32_t anchor_fn, uint8_t after, uint8_t kind,
                    uint8_t provenance, const GsmMoSmsTx *pure)
{
    CobbaRfSdcchDlRequest req;
    GsmBtsSdcchDl old;
    uint32_t block_fn;
    uint64_t source;
    if (!a || !l2 || !a->assigned || !cobba_rf_bts_queue_sdcch_dl ||
        !cobba_rf_sdcch_dl_ledger || anchor_fn >= GSM_UA_FN_MODULUS ||
        !provenance)
        return 0;
    if (after ? !gsm_ua_next_sdcch8_block_after(anchor_fn, &block_fn) :
                !gsm_ua_next_sdcch8_block(anchor_fn, &block_fn)) return 0;
    memset(&req, 0, sizeof req);
    source = next_source(a);
    req.meta.block_fn = anchor_fn;
    req.meta.cfg_epoch = a->config_epoch;
    req.meta.source_seq = source;
    req.meta.arfcn = a->arfcn; req.meta.bsic = a->bsic;
    req.meta.tn = a->tn; req.meta.subslot = a->subslot; req.meta.tsc = a->tsc;
    memcpy(req.l2, l2, GSM_UA_L2_BYTES);
    req.assignment_generation = a->assignment_generation;
    req.native_config_epoch = a->native_config_epoch;
    req.source = TX_SOURCE_MO_SMS; req.provenance = provenance;
    req.externally_validated = 1u; req.block_fn = block_fn;
    memset(&old, 0, sizeof old);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(a->rf);
    cobba_rf_sdcch_dl_ledger(&cobba_owner2, &old);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    if (!cobba_rf_bts_queue_sdcch_dl(&cobba_owner, &req)) return 0;
    a->next_tx_source_sequence = source;
    a->last_tx_source_sequence = source;
    a->last_tx_provenance = provenance;
    memset(&a->pending, 0, sizeof a->pending);
    a->pending.pending = 1u; a->pending.kind = kind;
    a->pending.reserved = a->cancel_generation;
    a->pending.provenance = provenance; a->pending.source_seq = source;
    a->pending.block_fn = block_fn; a->pending.delivered_floor = old.delivered;
    a->pending.missed_floor=old.missed;
    a->pending.invalidated_floor=old.invalidated;
    memcpy(a->pending.l2, l2, GSM_UA_L2_BYTES);
    if (pure) { a->pending.pure_tx = *pure; a->pending.pure_tx_valid = 1u; }
    return 1;
}

static int ledger_match(const GsmMoSmsAdapter *a)
{
    GsmBtsSdcchDl l;
    if (!a || !a->pending.pending || !cobba_rf_sdcch_dl_ledger) return 0;
    memset(&l, 0, sizeof l);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_sdcch_dl_ledger(&cobba_owner, &l);
    return l.delivered > a->pending.delivered_floor &&
           l.source_seq == a->pending.source_seq &&
           l.block_fn == a->pending.block_fn &&
           l.assignment_generation == a->assignment_generation &&
           l.cfg_epoch == a->config_epoch &&
           l.source == TX_SOURCE_MO_SMS &&
           l.provenance == a->pending.provenance && l.arfcn == a->arfcn &&
           l.bsic == a->bsic && l.tn == a->tn && l.subslot == a->subslot &&
           l.tsc == a->tsc && !memcmp(l.l2, a->pending.l2, GSM_UA_L2_BYTES);
}

static void pending_lost(GsmMoSmsAdapter *a)
{
    memset(&a->pending,0,sizeof a->pending);
    begin_cancel(a,GSM_MO_SMS_CANCEL_TIMER,live_anchor(a));
    a->state=a->cancel_kind==GSM_MO_SMS_CANCEL_TIMER ?
        GSM_MO_SMS_ADAPTER_RELEASE_TX_READY : GSM_MO_SMS_ADAPTER_ABORT_ACK_TX_READY;
}

static void withdraw_cancelled_tx(GsmMoSmsAdapter *a)
{
    if (!a->cancel_kind || !a->pending.pending) return;
    uint8_t kind=a->pending.kind;
    if ((kind==GSM_MO_SMS_ADAPTER_PENDING_ABORT_ACK ||
         kind==GSM_MO_SMS_ADAPTER_PENDING_RELEASE ||
         kind==GSM_MO_SMS_ADAPTER_PENDING_DISC_UA) &&
        a->pending.reserved==a->cancel_generation) return;
    GsmBtsSdcchDl expected={0};
    expected.source_seq=a->pending.source_seq; expected.block_fn=a->pending.block_fn;
    expected.cfg_epoch=a->config_epoch; expected.assignment_generation=a->assignment_generation;
    expected.native_config_epoch=a->native_config_epoch;
    expected.source=TX_SOURCE_MO_SMS; expected.provenance=a->pending.provenance;
    expected.arfcn=a->arfcn; expected.bsic=a->bsic; expected.tn=a->tn;
    expected.subslot=a->subslot; expected.tsc=a->tsc;
    memcpy(expected.l2,a->pending.l2,sizeof expected.l2);
    CobbaRfOwner owner=cobba_rf_owner_from_state(a->rf);
    if (cobba_rf_bts_withdraw_sdcch_dl(&owner,&expected)) pending_lost(a);
}

static int queue_ready_tx(GsmMoSmsAdapter *a)
{
    GsmMoSmsTx tx;
    uint8_t kind, prov, after;
    if (!a || a->cancel_kind || !a->tx_ready || a->pending.pending || !a->assigned) return 0;
    if (gsm_mo_sms_prepare_tx(&a->sms, &tx) != GSM_SMS_OK) return 0;
    kind = GSM_MO_SMS_ADAPTER_PENDING_SMS; prov = PROV_SMS;
    after = a->tx_anchor_after;
    if (a->sms.state == GSM_MO_SMS_SEND_UA) {
        kind = GSM_MO_SMS_ADAPTER_PENDING_SAPI3_UA; prov = PROV_SAPI3_UA;
        after = 0u;
    }
    if (a->tx_live_anchor) { a->tx_anchor_fn=live_anchor(a); after=1u; }
    if (!queue_l2(a, tx.frame, a->tx_anchor_fn, after, kind, prov, &tx))
        return 0;
    a->tx_ready = 0u;
    a->tx_live_anchor=0u;
    a->state = GSM_MO_SMS_ADAPTER_WAIT_TX_DELIVERY;
    return 1;
}

static int queue_cipher(GsmMoSmsAdapter *a)
{
    uint8_t c[GSM_UA_L2_BYTES];
    if (!a || a->cancel_kind || a->state != GSM_MO_SMS_ADAPTER_WAIT_SAPI0_UA ||
        !a->contention_ua_seen || a->pending.pending)
        return 0;
    memset(c, 0x2Bu, sizeof c);
    c[0] = 0x03u; c[1] = 0x00u; c[2] = 0x0Du;
    c[3] = 0x06u; c[4] = 0x35u;
    c[5] = a->rf && a->rf->bts.registration_auth.enabled ? 1u : 0u;
    if (!queue_l2(a, c, a->contention_ua_block_fn, 0u,
                  GSM_MO_SMS_ADAPTER_PENDING_CIPHER, PROV_CIPHER, NULL)) return 0;
    /* Consume the admission token now that the exact cipher command has
     * actually been admitted to the physical queue. The retained native
     * report stays available as re-verifiable join evidence. */
    a->cipher_token = 0u;
    a->cipher_block_fn = a->pending.block_fn;
    a->state = GSM_MO_SMS_ADAPTER_WAIT_CIPHER_DELIVERY;
    return 1;
}

static int queue_rr(GsmMoSmsAdapter *a, uint32_t anchor)
{
    uint8_t rr[GSM_UA_L2_BYTES];
    if (a->cancel_kind || a->pending.pending) return 0;
    memset(rr, 0x2Bu, sizeof rr); rr[0]=0x03u; rr[1]=0x21u; rr[2]=0x01u;
    if (!queue_l2(a, rr, anchor, 0u, GSM_MO_SMS_ADAPTER_PENDING_RR,
                  PROV_RR, NULL)) return 0;
    a->rr_block_fn = a->pending.block_fn;
    a->cipher_rr_ready = 0u;
    a->state = GSM_MO_SMS_ADAPTER_WAIT_RR_DELIVERY;
    return 1;
}

static int queue_release(GsmMoSmsAdapter *a)
{
    uint8_t l2[GSM_UA_L2_BYTES];
    memset(l2, 0x2Bu, sizeof l2); l2[0]=0x03u;
    l2[1]=(uint8_t)(((a->sapi0_tx_ns & 7u)<<1)|((a->sapi0_rx_nr & 7u)<<5));
    l2[2]=0x0Du; l2[3]=0x06u; l2[4]=0x0Du; l2[5]=0x00u;
    if (!queue_l2(a, l2, a->cancel_kind ? live_anchor(a) : a->tx_anchor_fn, 1u,
                  GSM_MO_SMS_ADAPTER_PENDING_RELEASE, PROV_RELEASE, NULL)) return 0;
    memcpy(a->release_l2, l2, sizeof l2);
    a->release_block_fn = a->pending.block_fn;
    a->state = GSM_MO_SMS_ADAPTER_WAIT_RELEASE_DELIVERY;
    return 1;
}

static int queue_disc_ua(GsmMoSmsAdapter *a)
{
    uint8_t l2[GSM_UA_L2_BYTES];
    if (!gsm_ua_build_disc_ua(l2) || !queue_l2(a, l2, a->tx_anchor_fn, 0u,
                                                GSM_MO_SMS_ADAPTER_PENDING_DISC_UA,
                                                PROV_DISC_UA, NULL)) return 0;
    memcpy(a->disc_ua_l2, l2, sizeof l2);
    a->state = GSM_MO_SMS_ADAPTER_WAIT_DISC_UA_DELIVERY;
    return 1;
}

static int queue_abort_ack(GsmMoSmsAdapter *a)
{
    uint8_t l2[GSM_UA_L2_BYTES];
    if (a->state != GSM_MO_SMS_ADAPTER_ABORT_ACK_TX_READY || a->pending.pending)
        return 0;
    memset(l2, 0x2B, sizeof l2);
    l2[0] = a->cancel_kind == GSM_MO_SMS_CANCEL_SAPI0_DISC ? 1u : 0x0Du;
    l2[1] = 0x73u; l2[2] = 1u;
    if (a->cancel_kind == GSM_MO_SMS_CANCEL_CP_ERROR) {
        l2[0] = 0x0Fu; l2[1] = a->cancel_rr_control;
    }
    if (!queue_l2(a, l2, live_anchor(a), 1u,
                  GSM_MO_SMS_ADAPTER_PENDING_ABORT_ACK, PROV_DISC_UA, NULL)) return 0;
    a->pending.reserved = a->cancel_generation;
    a->state = GSM_MO_SMS_ADAPTER_WAIT_ABORT_ACK_DELIVERY;
    return 1;
}

static int service_cancel_ul(GsmMoSmsAdapter *a, const CobbaRfP1Event *e)
{
    const uint8_t *l2 = e->ul.l2;
    uint8_t kind = 0u;
    if (!a->contention_ua_seen || a->physical_complete) return 0;
    if (e->ul.lapdm.kind == GSM_UL_LAPDM_DISC && l2[1] == 0x53u &&
        l2[2] == 1u && fill_tail(l2, 3u)) {
        if (e->ul.lapdm.sapi == 0u && l2[0] == 1u)
            kind = GSM_MO_SMS_CANCEL_SAPI0_DISC;
        if (e->ul.lapdm.sapi == 3u && l2[0] == 0x0Du && a->link_established)
            kind = GSM_MO_SMS_CANCEL_SAPI3_DISC;
    }
    /* TS 24.011 table 7.3: header + message type + one V-format cause.
     * Correlate TI and LAPDm sequence numbers before ending the procedure. */
    if (!a->protocol_complete && a->sms.payload_valid &&
        e->ul.lapdm.kind == GSM_UL_LAPDM_I && e->ul.lapdm.sapi == 3u &&
        l2[0] == 0x0Du && (l2[1] & 1u) == 0u &&
        ((l2[1] >> 1) & 7u) == a->sms.rx_next &&
        (l2[1] >> 5) == a->sms.tx_ns && l2[2] == 0x0Du &&
        l2[3] == (uint8_t)((a->sms.cp_ti << 4) | 9u) &&
        l2[4] == 0x10u && l2[5] < 128u && fill_tail(l2, 6u)) {
        kind = GSM_MO_SMS_CANCEL_CP_ERROR;
        a->cancel_rr_control = (uint8_t)(1u |
            (((a->sms.rx_next+1u) & 7u) << 5) | (l2[1] & 0x10u));
    }
    if (!kind) return 0;
    if (kind == GSM_MO_SMS_CANCEL_SAPI0_DISC) a->disc_seen = 1u;
    begin_cancel(a, kind, e->ul.meta.block_fn);
    withdraw_cancelled_tx(a);
    (void)queue_abort_ack(a);
    return 1;
}

static int service_delivery(GsmMoSmsAdapter *a)
{
    uint8_t kind;
    if (service_route_fence(a)) return 0;
    if (!ledger_match(a)) {
        GsmBtsSdcchDl live={0};
        if (!a->pending.pending || !cobba_rf_sdcch_dl_ledger) return 0;
        CobbaRfOwner owner=cobba_rf_owner_from_state(a->rf);
        cobba_rf_sdcch_dl_ledger(&owner,&live);
        if (live.pending || live.air_pending ||
            (live.missed<=a->pending.missed_floor &&
             live.invalidated<=a->pending.invalidated_floor)) return 0;
        /* Explicit queue loss cannot commit the prepared pure TX. End CM
         * through real teardown, preserving any already genuine RP facts. */
        pending_lost(a);
        return 1;
    }
    kind = a->pending.kind;
    if (a->cancel_kind && kind != GSM_MO_SMS_ADAPTER_PENDING_RELEASE &&
        kind != GSM_MO_SMS_ADAPTER_PENDING_DISC_UA) {
        int acked = kind == GSM_MO_SMS_ADAPTER_PENDING_ABORT_ACK &&
            a->pending.reserved == a->cancel_generation;
        memset(&a->pending, 0, sizeof a->pending);
        if (acked && a->cancel_kind == GSM_MO_SMS_CANCEL_SAPI0_DISC)
            physical_complete(a);
        else a->state = acked || a->cancel_kind == GSM_MO_SMS_CANCEL_TIMER ?
            GSM_MO_SMS_ADAPTER_RELEASE_TX_READY : GSM_MO_SMS_ADAPTER_ABORT_ACK_TX_READY;
        return 1;
    }
    if (kind == GSM_MO_SMS_ADAPTER_PENDING_CIPHER) {
        a->sapi0_tx_ns=1u;
        a->cipher_block_fn = a->pending.block_fn;
        memset(&a->pending,0,sizeof a->pending);
        a->state = GSM_MO_SMS_ADAPTER_WAIT_CIPHER_COMPLETE;
        return 1;
    }
    if (kind == GSM_MO_SMS_ADAPTER_PENDING_RR) {
        a->sapi0_rr_delivered = 1u; a->rr_block_fn = a->pending.block_fn;
        memset(&a->pending,0,sizeof a->pending);
        a->state = GSM_MO_SMS_ADAPTER_WAIT_SAPI3_SABM;
        return 1;
    }
    if (kind == GSM_MO_SMS_ADAPTER_PENDING_SAPI3_UA) {
        if (!a->pending.pure_tx_valid ||
            gsm_mo_sms_commit_tx(&a->sms, &a->pending.pure_tx) != GSM_SMS_OK) {
            a->state = GSM_MO_SMS_ADAPTER_FAILED; return 0;
        }
        a->sapi3_ua_block_fn = a->pending.block_fn;
        a->link_established = 1u;
        memset(&a->pending,0,sizeof a->pending);
        a->state = GSM_MO_SMS_ADAPTER_ESTABLISHED;
        a->expected_ul_fn = mo_sms_expected_ul_after(a, a->sapi3_ua_block_fn);
        a->expected_ul_valid = 1u; a->ul_floor_sequence = a->last_sequence;
        return 1;
    }
    if (kind == GSM_MO_SMS_ADAPTER_PENDING_SMS) {
        GsmMoSmsTx tx = a->pending.pure_tx;
        uint32_t anchor = a->pending.block_fn;
        if (!a->pending.pure_tx_valid ||
            gsm_mo_sms_commit_tx(&a->sms, &tx) != GSM_SMS_OK) {
            a->state = GSM_MO_SMS_ADAPTER_FAILED; return 0;
        }
        memset(&a->pending,0,sizeof a->pending);
        if (a->sms.state == GSM_MO_SMS_WAIT_I ||
            a->sms.state == GSM_MO_SMS_WAIT_CP_ACK_RR ||
            a->sms.state == GSM_MO_SMS_WAIT_RP_ACK_RR ||
            a->sms.state == GSM_MO_SMS_WAIT_FINAL_CP_ACK) {
            a->state = GSM_MO_SMS_ADAPTER_WAIT_UL;
            a->expected_ul_fn = mo_sms_expected_ul_after(a, anchor);
            a->expected_ul_valid = 1u; a->ul_floor_sequence = a->last_sequence;
        } else if (a->sms.state == GSM_MO_SMS_SEND_CP_ACK) {
            a->tx_ready = 1u; a->tx_anchor_fn = anchor; a->tx_anchor_after = 1u;
            a->state = GSM_MO_SMS_ADAPTER_TX_READY;
        } else if (a->sms.state == GSM_MO_SMS_SEND_RP_ACK) {
            a->tx_ready = 1u; a->tx_anchor_fn = anchor; a->tx_anchor_after = 0u;
            a->state = GSM_MO_SMS_ADAPTER_TX_READY;
        } else if (a->sms.state == GSM_MO_SMS_SEND_FINAL_RR) {
            a->tx_ready = 1u; a->tx_anchor_fn = anchor; a->tx_anchor_after = 0u;
            a->state = GSM_MO_SMS_ADAPTER_TX_READY;
        } else if (gsm_mo_sms_done(&a->sms)) {
            a->protocol_complete = 1u; a->tx_ready = 0u;
            a->tx_anchor_fn = anchor; a->state = GSM_MO_SMS_ADAPTER_RELEASE_TX_READY;
            (void)queue_release(a);
        } else { a->state = GSM_MO_SMS_ADAPTER_FAILED; return 0; }
        return 1;
    }
    if (kind == GSM_MO_SMS_ADAPTER_PENDING_RELEASE) {
        int superseded = a->pending.reserved != a->cancel_generation;
        a->release_block_fn = a->pending.block_fn;
        memset(&a->pending,0,sizeof a->pending);
        if (!a->release_deadline_cycle)
            a->release_deadline_cycle = deadline_after(a, 5u * GSM_MCU_HZ);
        if (a->cancel_kind && a->cancel_kind != GSM_MO_SMS_CANCEL_TIMER) {
            /* An earlier release can be superseded by a narrower link clear
             * while it is in flight. Deliver the new acknowledgement first. */
            if (superseded) {
                a->state = GSM_MO_SMS_ADAPTER_ABORT_ACK_TX_READY;
                return 1;
            }
        }
        a->release_ack_block_fn =
            mo_sms_expected_ul_after(a, a->release_block_fn);
        a->expected_ul_fn = a->release_ack_block_fn; a->expected_ul_valid = 1u;
        a->state = GSM_MO_SMS_ADAPTER_WAIT_RELEASE_ACK;
        return 1;
    }
    if (kind == GSM_MO_SMS_ADAPTER_PENDING_DISC_UA) {
        memset(&a->pending,0,sizeof a->pending);
        physical_complete(a);
        return 1;
    }
    return 0;
}

static int process_sms_ul(GsmMoSmsAdapter *a, const CobbaRfP1Event *e)
{
    GsmMoSmsRx rx;
    if (!a || !e || !a->expected_ul_valid || !ul_valid(a,e) ||
        e->sequence <= a->ul_floor_sequence || e->ul.lapdm.sapi != 3u)
        return 0;
    /* This is the first available opportunity, not a firmware response
     * deadline. Admit later blocks on that same UL grid; the pure protocol
     * still checks N(S), N(R), TI and message shape. Timers bound silence. */
    uint32_t late=(e->ul.meta.block_fn+GSM_UA_FN_MODULUS-a->expected_ul_fn)%GSM_UA_FN_MODULUS;
    if (late>=GSM_UA_FN_MODULUS/2u || late%GSM_UA_SDCCH8_PERIOD)
        return 0;
    if (gsm_mo_sms_prepare_rx(&a->sms, e->ul.l2, &rx) != GSM_SMS_OK ||
        gsm_mo_sms_commit_rx(&a->sms, &rx) != GSM_SMS_OK) return 0;
    if (a->sms.payload_valid && a->sms.result_pending && !a->rp_deadline_cycle)
        a->rp_deadline_cycle = deadline_after(a, 30u * GSM_MCU_HZ);
    a->expected_ul_valid = 0u; a->ul_floor_sequence = e->sequence;
    if (a->sms.state == GSM_MO_SMS_SEND_RR ||
        a->sms.state == GSM_MO_SMS_SEND_CP_ACK ||
        a->sms.state == GSM_MO_SMS_SEND_RP_ACK ||
        a->sms.state == GSM_MO_SMS_SEND_FINAL_RR) {
        a->tx_ready = 1u; a->tx_anchor_fn = e->ul.meta.block_fn;
        a->tx_anchor_after = 0u; a->state = GSM_MO_SMS_ADAPTER_TX_READY;
    } else if (a->sms.state == GSM_MO_SMS_WAIT_FINAL_CP_ACK) {
        /* The second RR acknowledges RP-ACK. Final CP-ACK can use this
         * next opportunity or a later one while the signalling guard runs. */
        a->state = GSM_MO_SMS_ADAPTER_WAIT_UL;
        a->expected_ul_fn = (e->ul.meta.block_fn + GSM_UA_SDCCH8_PERIOD) % GSM_UA_FN_MODULUS;
        a->expected_ul_valid = 1u;
    } else {
        return 0;
    }
    return 1;
}

int gsm_mo_sms_adapter_init_config(GsmMoSmsAdapter *a,
                                   const GsmMoSmsConfig *config)
{
    GsmMoSms sms;
    if (!a || !config || gsm_mo_sms_init_config(&sms, config) != GSM_SMS_OK)
        return 0;
    { CobbaRfState *keep_rf = a->rf; memset(a, 0, sizeof *a); a->rf = keep_rf; } a->sms = sms;
    a->state = GSM_MO_SMS_ADAPTER_WAIT_RACH;
    a->sapi0_tx_ns = 1u; a->sapi0_rx_nr = 1u;
    return 1;
}

int gsm_mo_sms_adapter_init(GsmMoSmsAdapter *a)
{
    GsmMoSmsConfig c = { GSM_MO_SMS_OUTCOME_SUCCESS, 0u };
    return gsm_mo_sms_adapter_init_config(a, &c);
}

int gsm_mo_sms_adapter_hold_result(GsmMoSmsAdapter *a)
{
    return a && !a->armed &&
        gsm_mo_sms_hold_result(&a->sms) == GSM_SMS_OK;
}

int gsm_mo_sms_adapter_resolve_result(GsmMoSmsAdapter *a,
    enum gsm_mo_sms_outcome outcome, uint8_t cause, uint32_t air_fn)
{
    if (!a) return 0;
    service_timers(a);
    if (a->cancel_kind || a->state != GSM_MO_SMS_ADAPTER_TX_READY ||
        a->pending.pending || !a->tx_ready || air_fn >= GSM_UA_FN_MODULUS ||
        gsm_mo_sms_resolve_result(&a->sms, outcome, cause) != GSM_SMS_OK)
        return 0;
    a->tx_anchor_fn = air_fn;
    a->tx_anchor_after = 1u;
    a->tx_live_anchor=1u;
    return 1;
}

static void clear_arm_ua_candidate(GsmMoSmsAdapter *a)
{
    if (!a) return;
    a->arm_ua_restore_valid = 0u;
    a->arm_ua_restore_cursor = 0u;
    a->arm_ua_restore_sequence = 0u;
    a->arm_ua_restore_source_seq = 0u;
    a->arm_ua_restore_uplink_block_fn = 0u;
    a->arm_ua_restore_block_fn = 0u;
    a->arm_ua_restore_delivery_fn = 0u;
    a->arm_ua_restore_assignment_generation = 0u;
    a->arm_ua_restore_config_epoch = 0u;
    a->arm_ua_restore_native_config_epoch = 0u;
    a->arm_ua_restore_arfcn = 0u;
    a->arm_ua_restore_bsic = 0u;
    a->arm_ua_restore_tn = 0u;
    a->arm_ua_restore_subslot = 0u;
    a->arm_ua_restore_tsc = 0u;
}

static void capture_arm_ua_candidate(GsmMoSmsAdapter *a)
{
    GsmBtsUa ua;
    uint64_t cursor;

    clear_arm_ua_candidate(a);
    if (!a || !a->rf) return;
    cursor = a->rf->radio.p1_stream.ua;
    memset(&ua, 0, sizeof ua);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_ua_ledger(&cobba_owner,
                       &ua);
    /* A completed old UA is part of the baseline.  Only a newer transaction
     * which is still pending in the air scheduler may be the SABM response
     * admitted immediately before this consumer was armed. */
    if (ua.seq <= cursor || ua.delivered || (!ua.pending && !ua.air_pending))
        return;
    a->arm_ua_restore_valid = 1u;
    a->arm_ua_restore_cursor = cursor;
    a->arm_ua_restore_sequence = ua.seq;
    a->arm_ua_restore_source_seq = ua.source_seq;
    a->arm_ua_restore_uplink_block_fn = ua.uplink_block_fn;
    a->arm_ua_restore_block_fn = ua.block_fn;
    a->arm_ua_restore_delivery_fn = ua.delivery_fn;
    a->arm_ua_restore_assignment_generation = ua.assignment_generation;
    a->arm_ua_restore_config_epoch = ua.cfg_epoch;
    a->arm_ua_restore_native_config_epoch = ua.native_config_epoch;
    a->arm_ua_restore_arfcn = ua.arfcn;
    a->arm_ua_restore_bsic = ua.bsic;
    a->arm_ua_restore_tn = ua.tn;
    a->arm_ua_restore_subslot = ua.subslot;
    a->arm_ua_restore_tsc = ua.tsc;
}

static void consume_arm_ua_candidate(GsmMoSmsAdapter *a,
                                     const CobbaRfP1Event *e,
                                     int valid_sabm)
{
    GsmBtsUa ua;
    int live_identity = 0;
    int match;
    if (!a || !e || !a->arm_ua_restore_valid) return;
    if (a->rf) {
        memset(&ua, 0, sizeof ua);
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
        cobba_rf_ua_ledger(&cobba_owner,
                           &ua);
        /* rf_ua_invalidate() deliberately preserves seq but clears this
         * identity.  Requiring the live transaction fields prevents a stale
         * candidate from rewinding the exactly-once cursor after invalidation;
         * delivered is allowed because the P1 event can still be unread. */
        live_identity = ua.seq == a->arm_ua_restore_sequence &&
                        ua.source_seq == a->arm_ua_restore_source_seq &&
                        ua.uplink_block_fn == a->arm_ua_restore_uplink_block_fn &&
                        ua.block_fn == a->arm_ua_restore_block_fn &&
                        ua.delivery_fn == a->arm_ua_restore_delivery_fn &&
                        ua.assignment_generation == a->arm_ua_restore_assignment_generation &&
                        ua.cfg_epoch == a->arm_ua_restore_config_epoch &&
                        ua.arfcn == a->arm_ua_restore_arfcn &&
                        ua.bsic == a->arm_ua_restore_bsic && ua.tn == a->arm_ua_restore_tn &&
                        ua.subslot == a->arm_ua_restore_subslot &&
                        ua.tsc == a->arm_ua_restore_tsc &&
                        (ua.pending || ua.air_pending || ua.delivered);
    }
    match = valid_sabm &&
            live_identity &&
            e->ul.meta.block_fn == a->arm_ua_restore_uplink_block_fn &&
            e->assignment_generation == a->arm_ua_restore_assignment_generation &&
            e->config_epoch == a->arm_ua_restore_config_epoch &&
            e->arfcn == a->arm_ua_restore_arfcn &&
            e->bsic == a->arm_ua_restore_bsic && e->tn == a->arm_ua_restore_tn &&
            e->subslot == a->arm_ua_restore_subslot && e->tsc == a->arm_ua_restore_tsc;
    /* Do not move an already-advanced cursor backwards.  The equality guard
     * keeps this repair exactly-once if another owner has consumed the
     * candidate before this semantic consumer sees the SABM. */
    if (match && a->rf &&
        a->rf->radio.p1_stream.ua == a->arm_ua_restore_sequence)
        a->rf->radio.p1_stream.ua = a->arm_ua_restore_cursor;
    clear_arm_ua_candidate(a);
}

int gsm_mo_sms_adapter_arm(GsmMoSmsAdapter *a)
{
    if (!a || a->armed || !a->rf || !cobba_rf_p1_stream_baseline) return 0;
    capture_arm_ua_candidate(a);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_p1_stream_baseline(&cobba_owner); a->armed = 1u; return 1;
}

int gsm_mo_sms_adapter_poll(GsmMoSmsAdapter *a)
{
    int n = 0;
    if (!a || !a->armed) return -1;
    (void)service_delivery(a);
    service_timers(a);
    withdraw_cancelled_tx(a);
    (void)queue_abort_ack(a);
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_SAPI0_UA)
        (void)queue_cipher(a);
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_CIPHER_COMPLETE &&
        a->cipher_rr_ready && !a->pending.pending)
        (void)queue_rr(a, a->cipher_complete_anchor_fn);
    (void)queue_ready_tx(a);
    if (a->state == GSM_MO_SMS_ADAPTER_RELEASE_TX_READY && !a->pending.pending)
        (void)queue_release(a);
    if (a->state == GSM_MO_SMS_ADAPTER_DISC_UA_TX_READY && !a->pending.pending)
        (void)queue_disc_ua(a);
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_DISC_UA_DELIVERY && a->pending.pending)
        (void)service_delivery(a);
    /* P1 is a single-consumer stream.  The caller drains it and supplies
     * immutable events through service_event(); polling only retries physical
     * queue admissions and observes the downlink ledger. */
    return n;
}

const char *gsm_mo_sms_adapter_state_name(enum gsm_mo_sms_adapter_state s)
{
    static const char *const names[] = {
        "wait-rach","wait-agch","wait-assignment","wait-sapi0-sabm",
        "wait-sapi0-ua","wait-cipher-delivery","wait-cipher-complete",
        "wait-rr-delivery","wait-sapi3-sabm","established",
        "tx-ready","wait-tx-delivery","wait-ul","release-tx-ready","wait-release-delivery",
        "wait-release-ack","wait-disc","disc-ua-tx-ready",
        "wait-disc-ua-delivery","complete","failed",
        "abort-ack-tx-ready","wait-abort-ack-delivery"
    };
    return (unsigned)s < sizeof names / sizeof names[0] ? names[s] : "invalid";
}

int gsm_mo_sms_adapter_established(const GsmMoSmsAdapter *a)
{ return a && a->link_established; }
int gsm_mo_sms_adapter_protocol_complete(const GsmMoSmsAdapter *a)
{ return a && a->protocol_complete; }
int gsm_mo_sms_adapter_physical_complete(const GsmMoSmsAdapter *a)
{ return a && a->physical_complete; }

int gsm_mo_sms_adapter_service_event(GsmMoSmsAdapter *a,
                                     const CobbaRfP1Event *e)
{
    uint64_t prior_sequence;
    int delivered;
    if (!a || !e || !a->armed || !e->sequence ||
        e->sequence <= a->last_sequence) return 0;
    prior_sequence = a->last_sequence;
    /* The frontend is the sole P1 consumer.  Consume every newer stream
     * record before semantic validation so malformed/irrelevant evidence can
     * never be replayed into a later state. */
    a->last_sequence = e->sequence;
    delivered = service_delivery(a);
    if (delivered && a->expected_ul_valid)
        a->ul_floor_sequence = prior_sequence;
    /* Process an unsolicited release before admitting another protocol TX. */
    if (e->valid && ul_valid(a,e) && service_cancel_ul(a,e)) return 1;
    (void)queue_abort_ack(a);
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_SAPI0_UA)
        (void)queue_cipher(a);
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_CIPHER_COMPLETE &&
        a->cipher_rr_ready && !a->pending.pending)
        (void)queue_rr(a, a->cipher_complete_anchor_fn);
    (void)queue_ready_tx(a);
    if (a->state == GSM_MO_SMS_ADAPTER_RELEASE_TX_READY && !a->pending.pending)
        (void)queue_release(a);
    if (a->state == GSM_MO_SMS_ADAPTER_DISC_UA_TX_READY && !a->pending.pending)
        (void)queue_disc_ua(a);
    if (!e->valid) return 0;
    if (e->type != COBBA_RF_P1_RACH && e->type != COBBA_RF_P1_AGCH &&
        e->type != COBBA_RF_P1_ASSIGNMENT && e->type != COBBA_RF_P1_UL_BLOCK &&
        e->type != COBBA_RF_P1_UA) return 0;
    if (a->pending.pending && a->state != GSM_MO_SMS_ADAPTER_WAIT_TX_DELIVERY &&
        a->state != GSM_MO_SMS_ADAPTER_WAIT_CIPHER_DELIVERY &&
        a->state != GSM_MO_SMS_ADAPTER_WAIT_RR_DELIVERY &&
        a->state != GSM_MO_SMS_ADAPTER_WAIT_RELEASE_DELIVERY &&
        a->state != GSM_MO_SMS_ADAPTER_WAIT_DISC_UA_DELIVERY &&
        a->state != GSM_MO_SMS_ADAPTER_WAIT_ABORT_ACK_DELIVERY) return 0;
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_RACH && e->type == COBBA_RF_P1_RACH &&
        e->decoded && e->block_fn < GSM_UA_FN_MODULUS) {
        a->rach_seen=1u; a->last_sequence=e->sequence; a->state=GSM_MO_SMS_ADAPTER_WAIT_AGCH; return 1;
    }
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_AGCH && e->type == COBBA_RF_P1_AGCH &&
        a->rach_seen) {
        a->agch_seen=1u; a->last_sequence=e->sequence; a->state=GSM_MO_SMS_ADAPTER_WAIT_ASSIGNMENT; return 1;
    }
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_ASSIGNMENT && e->type == COBBA_RF_P1_ASSIGNMENT &&
        a->agch_seen && tuple_valid(e)) {
        a->assigned=1u; a->assignment_generation=e->assignment_generation;
        a->config_epoch=e->config_epoch; a->native_config_epoch=e->native_config_epoch;
        a->arfcn=e->arfcn; a->bsic=e->bsic; a->channel_type=e->channel_type;
        a->tn=e->tn; a->subslot=e->subslot; a->tsc=e->tsc;
        a->assignment_valid=e->assignment_valid; a->config_valid=e->config_valid;
        a->native_config_valid=e->native_config_valid; a->arfcn_valid=e->arfcn_valid;
        a->bsic_valid=e->bsic_valid; a->channel_type_valid=e->channel_type_valid;
        a->tn_valid=e->tn_valid; a->subslot_valid=e->subslot_valid; a->tsc_valid=e->tsc_valid;
        a->last_sequence=e->sequence; a->state=GSM_MO_SMS_ADAPTER_WAIT_SAPI0_SABM; return 1;
    }
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_SAPI0_UA && e->type == COBBA_RF_P1_UA &&
        assignment_match(a,e) && a->sapi0_sabm_seen) {
        uint32_t expected;
        if (!gsm_ua_next_sdcch8_block(a->sabm_block_fn,&expected) ||
            e->block_fn != expected || e->delivery_fn != (expected+3u)%GSM_UA_FN_MODULUS)
            return 0;
        a->contention_ua_seen=1u; a->contention_ua_block_fn=e->block_fn;
        a->contention_ua_delivery_fn=e->delivery_fn;
        a->sapi0_tx_ns=a->sapi0_rx_nr=0u;
        a->transaction_deadline_cycle = deadline_after(a, 60u * GSM_MCU_HZ);
        (void)gsm_mo_sms_native_ua_join(a); /* Optional NativeD2m receipt telemetry. */
        (void)queue_cipher(a);   /* P1 UA alone owns protocol/RF progress. */
        return 1;
    }
    if (!ul_valid(a,e)) return 0;
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_SAPI0_SABM &&
        e->type == COBBA_RF_P1_UL_BLOCK) {
        const int valid_sabm =
            e->ul.lapdm.sapi == 0u && e->ul.lapdm.kind == GSM_UL_LAPDM_SABM &&
            gsm_mo_sms_adapter_service_sabm_valid(e->ul.l2);
        consume_arm_ua_candidate(a, e, valid_sabm);
        if (!valid_sabm) return 0;
        uint8_t ua[GSM_UA_L2_BYTES];
        if (!gsm_ua_build_from_sabm(e->ul.l2, ua)) return 0;
        memcpy(a->sapi0_sabm_l2,e->ul.l2,sizeof a->sapi0_sabm_l2);
        memcpy(a->contention_ua_l2,ua,sizeof ua);
        a->sapi0_sabm_seen=1u; a->sabm_block_fn=e->ul.meta.block_fn;
        a->last_sequence=e->sequence; a->state=GSM_MO_SMS_ADAPTER_WAIT_SAPI0_UA;
        return 1;
    }
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_CIPHER_COMPLETE &&
        e->ul.lapdm.sapi == 0u &&
        (e->ul.lapdm.kind == GSM_UL_LAPDM_I ||
         e->ul.lapdm.kind == GSM_UL_LAPDM_UI)) {
        /* LAPDm supervision is independent of the RR cipher procedure: any
         * valid SAPI0 I/UI frame gets an RR acknowledgement so the handset's
         * T200 does not fire while it waits for us. Only a real CIPHER
         * COMPLETE advances the cipher bookkeeping. (2026-11-03 leg-4: the
         * phone signalled on SAPI0 with plain UI frames at 17611=17595+16
         * and the old CC-only gate starved it of RR until it went silent.) */
        a->last_sequence=e->sequence;
        if (cipher_complete_valid(e->ul.l2)) {
            a->sapi0_tx_ns=1u; a->sapi0_rx_nr=1u; a->cipher_complete_seen=1u;
            a->cipher_complete_anchor_fn=e->ul.meta.block_fn;
            a->cipher_rr_ready=1u;
        }
        (void)queue_rr(a,e->ul.meta.block_fn); return 1;
    }
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_SAPI3_SABM &&
        e->ul.lapdm.sapi == 3u && e->ul.lapdm.kind == GSM_UL_LAPDM_SABM &&
        sapi3_sabm_valid(e->ul.l2) && e->ul.meta.block_fn !=
            mo_sms_expected_ul_after(a, a->rr_block_fn)) {
        if (!a->ul_fn_mismatch_count) {
            a->ul_fn_mismatch_expected =
                mo_sms_expected_ul_after(a, a->rr_block_fn);
            a->ul_fn_mismatch_observed = e->ul.meta.block_fn;
            a->ul_fn_mismatch_seq = e->sequence;
        }
        a->ul_fn_mismatch_count++;
    }
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_SAPI3_SABM &&
        e->ul.lapdm.sapi == 3u && e->ul.lapdm.kind == GSM_UL_LAPDM_SABM &&
        sapi3_sabm_valid(e->ul.l2) && e->ul.meta.block_fn ==
            mo_sms_expected_ul_after(a, a->rr_block_fn)) {
        GsmMoSmsRx rx;
        if (gsm_mo_sms_prepare_rx(&a->sms,e->ul.l2,&rx)!=GSM_SMS_OK ||
            gsm_mo_sms_commit_rx(&a->sms,&rx)!=GSM_SMS_OK) return 0;
        a->sapi3_sabm_seen=1u; a->sapi3_sabm_block_fn=e->ul.meta.block_fn;
        a->tx_ready=1u; a->tx_anchor_fn=e->ul.meta.block_fn; a->tx_anchor_after=0u;
        a->last_sequence=e->sequence; a->state=GSM_MO_SMS_ADAPTER_TX_READY;
        (void)queue_ready_tx(a); return 1;
    }
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_RELEASE_ACK &&
        e->ul.lapdm.sapi == 0u && e->ul.lapdm.kind == GSM_UL_LAPDM_RR &&
        e->ul.meta.block_fn == a->release_ack_block_fn &&
        gsm_ua_rr_release_ack_valid(e->ul.l2)) {
        a->release_ack_seen=1u; a->expected_ul_fn=(e->ul.meta.block_fn+GSM_UA_SDCCH8_PERIOD)%GSM_UA_FN_MODULUS;
        a->expected_ul_valid=1u; a->ul_floor_sequence=e->sequence; a->last_sequence=e->sequence;
        a->state=GSM_MO_SMS_ADAPTER_WAIT_DISC; return 1;
    }
    if (a->state == GSM_MO_SMS_ADAPTER_WAIT_DISC && e->ul.lapdm.sapi == 0u &&
        e->ul.lapdm.kind == GSM_UL_LAPDM_DISC && e->ul.meta.block_fn == a->expected_ul_fn &&
        gsm_ua_disc_valid(e->ul.l2)) {
        a->disc_seen=1u; a->expected_ul_valid=0u; a->tx_anchor_fn=e->ul.meta.block_fn;
        a->last_sequence=e->sequence; a->state=GSM_MO_SMS_ADAPTER_DISC_UA_TX_READY;
        (void)queue_disc_ua(a); return 1;
    }
    if ((a->state == GSM_MO_SMS_ADAPTER_WAIT_UL ||
         a->state == GSM_MO_SMS_ADAPTER_ESTABLISHED) && process_sms_ul(a,e)) {
        a->last_sequence=e->sequence; (void)queue_ready_tx(a); return 1;
    }
    return 0;
}
