#include "harness/scenarios/gsm_mo_call_adapter.h"
#include "harness/scenarios/gsm_mo_call_lifecycle.h"
#include "mad2/cobba.h"

#include "gsm/l2/gsm_ua.h"
#include "gsm/l1/gsm_ul.h"

#include <stddef.h>
#include <string.h>

/* These weak seams keep the protocol adapter unit-testable without linking
 * the complete RF model.  A missing physical ledger is deliberately treated
 * as absence of evidence, never as successful delivery. */
extern int cobba_rf_p1_stream_pop(CobbaRfOwner *o, CobbaRfP1Event *) __attribute__((weak));
extern void cobba_rf_p1_stream_baseline(CobbaRfOwner *o) __attribute__((weak));
extern int cobba_rf_bts_queue_sdcch_dl(CobbaRfOwner *o, const CobbaRfSdcchDlRequest *)
    __attribute__((weak));
extern int cobba_rf_bts_queue_facch_dl(CobbaRfOwner *o, const CobbaRfFacchDlRequest *)
    __attribute__((weak));
extern void cobba_rf_facch_dl_ledger(CobbaRfOwner *o, GsmBtsFacchDl *) __attribute__((weak));
extern int cobba_rf_facch_dl_candidate(uint32_t, unsigned, uint32_t *)
    __attribute__((weak));
extern int cobba_rf_facch_dl_delivery_fn(uint32_t, uint32_t *)
    __attribute__((weak));
extern int cobba_rf_facch_dl_span_clean(uint32_t)
    __attribute__((weak));
extern int cobba_rf_facch_dl_rxgate_clean(uint32_t, uint32_t)
    __attribute__((weak));
extern void cobba_rf_tchfill_enable(CobbaRfOwner *o, unsigned tsc) __attribute__((weak));
extern void cobba_rf_tchfill_disable(CobbaRadio *) __attribute__((weak));
extern int cobba_rf_bts_queue_sacch_dl(CobbaRfOwner *o, const CobbaRfSacchDlRequest *)
    __attribute__((weak));
extern int cobba_rf_bts_build_sacch_si(CobbaRfOwner *o, unsigned, uint8_t [COBBA_RF_SACCH_DL_L2_BYTES])
    __attribute__((weak));
extern void cobba_rf_sdcch_dl_ledger(CobbaRfOwner *o, GsmBtsSdcchDl *) __attribute__((weak));
extern const GsmBtsSacchDl *cobba_rf_sacch_dl_ledger(CobbaRfOwner *o, GsmBtsSacchDl *)
    __attribute__((weak));
extern void cobba_rf_codec_frame_ledger(CobbaRfOwner *o, GsmBtsCodecFrame *) __attribute__((weak));
extern int cobba_rf_bts_rx_assignment_state(CobbaRfOwner *o, GsmBtsRxAssignment *)
    __attribute__((weak));
/* Timeline tap: GUI builds supply the strong def (tools/gui_key_record.c);
 * headless/unit builds leave it NULL and the taps below are no-ops. */
extern void dct3_mt_timeline_note(const char *leg, const char *event)
    __attribute__((weak));

static void tl_note(const char *event)
{
    if (dct3_mt_timeline_note)
        dct3_mt_timeline_note("mo-call", event);
}

/* Destination-state milestones for UL commits and delivery admits.  Each
 * milestone state is entered once per leg, so level mapping cannot double
 * note; non-milestone states map to NULL. */
static void tl_after(GsmMoCallState after)
{
    const char *event = NULL;
    switch (after) {
    case GSM_MO_CALL_WAIT_PROCEEDING_ACK: event = "setup"; break;
    case GSM_MO_CALL_ACTIVE: event = "connect"; break;
    case GSM_MO_CALL_WAIT_RELEASE_DELIVERY: event = "disconnect"; break;
    case GSM_MO_CALL_WAIT_RELEASE_COMPLETE: event = "release"; break;
    case GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY:
        event = "release-complete";
        break;
    case GSM_MO_CALL_WAIT_DISC: event = "channel-release"; break;
    case GSM_MO_CALL_WAIT_UA_DELIVERY: event = "disc"; break;
    case GSM_MO_CALL_RELEASED: event = "released"; break;
    case GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY:
        event = "net-disconnect";
        break;
    case GSM_MO_CALL_WAIT_NETWORK_RELEASE:
        event = "net-disconnect-dl";
        break;
    case GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY:
        event = "net-release";
        break;
    case GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE:
        event = "net-release-complete";
        break;
    default: break;
    }
    if (event)
        tl_note(event);
}

/* Bearer kinds 1..7 and 16..19 live in the header (shared with tests);
 * the FACCH teardown and TX provenance values stay TU-local. */
enum {
    PENDING_FACCH_RELEASE = 8,
    PENDING_FACCH_CHANNEL_RELEASE = 9,
    PENDING_FACCH_UA = 10,
    PENDING_FACCH_CONNECT_RR = 11,
    PENDING_FACCH_NETWORK_DISCONNECT = 12,
    PENDING_FACCH_NETWORK_RELEASE_COMPLETE = 13,
    PENDING_FACCH_NETWORK_CHANNEL_RELEASE = 14,
    /* Held ASSIGNMENT-COMPLETE acknowledgement on the traffic FACCH:
     * the LAPDm RR that acks the assignment while CONNECT waits. */
    PENDING_FACCH_RR_ACK = 15,
    TX_SOURCE_CALL = 0x4Du,
    TX_PROV_CIPHER = 0x35u,
    TX_PROV_RR_ACK = 0x52u,
    TX_PROV_PROCEEDING = 0x50u,
    TX_PROV_ALERTING = 0x41u,
    TX_PROV_ASSIGNMENT = 0x54u,
    TX_PROV_CONNECT = 0x4Bu,
    TX_PROV_RELEASE = 0x4Cu,
    TX_PROV_CHANNEL_RELEASE = GSM_MO_CALL_CHANNEL_RELEASE_PROVENANCE,
    TX_PROV_UA = 0x55u,
    TX_PROV_CONNECT_RR = 0x43u,
    TX_PROV_NETWORK_DISCONNECT = 0x4Eu,
    TX_PROV_NETWORK_RELEASE_COMPLETE = 0x4Fu,
    TX_PROV_NETWORK_CHANNEL_RELEASE = 0x45u,
    TX_PROV_SACCH = 0x46u,
};

static int tuple_valid(const CobbaRfP1Event *e)
{
    return e && e->assignment_valid && e->config_valid &&
           e->assignment_generation && e->config_epoch && e->arfcn_valid &&
           e->bsic_valid && e->channel_type_valid && e->tn_valid &&
           e->subslot_valid && e->tsc_valid && e->arfcn && e->arfcn <= 1023u &&
           e->bsic < 64u && e->channel_type < 16u && e->tn < 8u &&
           e->subslot < 8u && e->tsc < 8u;
}

static int assignment_match(const GsmMoCallP1Adapter *a,
                            const CobbaRfP1Event *e)
{
    return a && e && a->assigned && tuple_valid(e) &&
           e->assignment_generation == a->assignment_generation &&
           e->config_epoch == a->config_epoch &&
           e->arfcn == a->arfcn && e->bsic == a->bsic &&
           e->channel_type == a->channel_type && e->tn == a->tn &&
           e->subslot == a->subslot && e->tsc == a->tsc;
}

static int ul_valid(const GsmMoCallP1Adapter *a, const CobbaRfP1Event *e)
{
    const GsmUlBlockMeta *m;
    if (!assignment_match(a, e))
        return 0;
    m = &e->ul.meta;
    return e->ul.decode_result == GSM_UL_DECODE_OK && e->ul.lapdm.sapi == 0u &&
           m->source_seq && m->cfg_epoch == a->assignment_generation &&
           m->block_fn < GSM_UA_FN_MODULUS && m->arfcn == a->arfcn &&
           m->bsic == a->bsic && m->tn == a->tn && m->subslot == a->subslot &&
           m->tsc == a->tsc &&
           (e->block_fn == 0u || e->block_fn == m->block_fn);
}

static int strict_sabm(const uint8_t *l2, int traffic)
{
    if (!l2 || l2[0] != 0x01u || l2[1] != 0x3Fu)
        return 0;
    if (traffic) {
        if (l2[2] != 0x01u)
            return 0;
        for (unsigned i = 3u; i < GSM_MO_CALL_FRAME_BYTES; ++i)
            if (l2[i] != GSM_MO_CALL_FILL) return 0;
        return 1;
    }
    if (l2[2] != 0x41u)
        return 0;
    /* The pure FSM performs the exact CM SERVICE REQUEST check. */
    for (unsigned i = 19u; i < GSM_MO_CALL_FRAME_BYTES; ++i)
        if (l2[i] != GSM_MO_CALL_FILL) return 0;
    return 1;
}

static int rr_ack_to_contention_ua(const uint8_t *l2)
{
    if (!l2 || l2[0] != 0x01u || l2[1] != 0x03u || l2[2] != 0x01u)
        return 0;
    for (unsigned i = 3u; i < GSM_MO_CALL_FRAME_BYTES; ++i)
        if (l2[i] != GSM_MO_CALL_FILL) return 0;
    return 1;
}

static int cm_complete_frame(const uint8_t *l2)
{
    /* P/F is transport state, not part of the I-frame sequence identity. */
    if (!l2 || l2[0] != 0x01u || (l2[1] & 0xefu) != 0x20u ||
        l2[2] != 0x09u ||
        l2[3] != 0x06u || l2[4] != 0x32u)
        return 0;
    for (unsigned i = 5u; i < GSM_MO_CALL_FRAME_BYTES; ++i)
        if (l2[i] != GSM_MO_CALL_FILL) return 0;
    return 1;
}

static uint64_t next_source(const GsmMoCallP1Adapter *a)
{
    uint64_t n = a ? a->next_tx_source_sequence + 1u : 0u;
    return n ? n : 1u;
}

static int queue_sdcch(GsmMoCallP1Adapter *a, const uint8_t *l2,
                       uint32_t block_fn, uint8_t kind, uint8_t provenance)
{
    CobbaRfSdcchDlRequest r;
    GsmBtsSdcchDl ledger;
    uint64_t source;
    if (!a || !l2 || !cobba_rf_bts_queue_sdcch_dl ||
        !a->assigned || !a->assignment_generation || !a->config_epoch ||
        !a->assignment_valid || !a->config_valid || !a->arfcn_valid ||
        !a->bsic_valid || !a->channel_type_valid || !a->tn_valid ||
        !a->subslot_valid || !a->tsc_valid || block_fn >= GSM_UA_FN_MODULUS ||
        !provenance)
        return 0;
    memset(&r, 0, sizeof r);
    source = next_source(a);
    r.meta.block_fn = block_fn;
    r.meta.cfg_epoch = a->config_epoch;
    r.meta.source_seq = source;
    r.meta.arfcn = a->arfcn; r.meta.bsic = a->bsic;
    r.meta.tn = a->tn; r.meta.subslot = a->subslot; r.meta.tsc = a->tsc;
    memcpy(r.l2, l2, sizeof r.l2);
    r.assignment_generation = a->assignment_generation;
    /* The traffic ledger binds this DL against the live serving era;
     * the adapter's own D2M latch is still empty this early.  (MT
     * stamps the same; a hardcoded 0 rejects the ASSIGNMENT COMMAND
     * in rf_traffic_assignment_queue, leaving the TCH target unbound
     * so the handset's FACCH SABM goes unanswered and RR fails back
     * with ASSIGNMENT FAILURE.) */
    r.native_config_epoch =
        a->rf->radio.rx_assignment.native_config_epoch;
    r.source = TX_SOURCE_CALL; r.provenance = provenance;
    r.externally_validated = 1u; r.block_fn = block_fn;
    memset(&ledger, 0, sizeof ledger);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    if (cobba_rf_sdcch_dl_ledger) cobba_rf_sdcch_dl_ledger(&cobba_owner,
                                                           &ledger);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(a->rf);
    if (!cobba_rf_bts_queue_sdcch_dl(&cobba_owner2, &r)) return 0;
    a->next_tx_source_sequence = source;
    a->last_tx_source_sequence = source;
    a->last_tx_provenance = provenance;
    memset(&a->pending, 0, sizeof a->pending);
    a->pending.pending = 1u; a->pending.kind = kind; a->pending.provenance = provenance;
    a->pending.source_sequence = source; a->pending.block_fn = block_fn;
    a->pending.delivered_floor = ledger.delivered;
    memcpy(a->pending.l2, l2, sizeof a->pending.l2);
    return 1;
}

static int queue_facch(GsmMoCallP1Adapter *a, const uint8_t *l2,
                       uint32_t uplink_fn, uint8_t kind, uint8_t provenance)
{
    CobbaRfFacchDlRequest r;
    uint32_t block_fn, delivery_fn;
    uint64_t source;
    if (!a || !l2 || !cobba_rf_bts_queue_facch_dl ||
        !a->assigned || !a->assignment_generation || !a->config_epoch ||
        !a->assignment_valid || !a->config_valid || !a->arfcn_valid ||
        !a->bsic_valid || !a->channel_type_valid || !a->tn_valid ||
        !a->subslot_valid || !a->tsc_valid ||
        !cobba_rf_facch_dl_candidate || uplink_fn >= GSM_UA_FN_MODULUS)
        return 0;
    source = next_source(a);
    for (unsigned k = 0; k < 40u; ++k) {
        if (!cobba_rf_facch_dl_candidate(uplink_fn, k, &block_fn) ||
            block_fn >= GSM_UA_FN_MODULUS)
            return 0;
        /* Teardown clean-span policy: RELEASE / CHANNEL RELEASE / UA take
         * the next diagonal whose 8-burst span straddles neither SACCH nor
         * idle (delivery == block+7).  A straddled teardown DL (+8) wedges
         * the NSE-1 DSP voice-task exit; ~14M steps later the DSP purge HINT
         * escalates through the watchdog to RR->MM->CC and serving drops
         * with no re-camp.  In-spec BTS scheduler choice; the next diagonal
         * always lands clean (8->13, 21->0). */
        if ((kind == PENDING_FACCH_RELEASE ||
             kind == PENDING_FACCH_CHANNEL_RELEASE ||
             kind == PENDING_FACCH_UA ||
             kind == PENDING_FACCH_NETWORK_DISCONNECT ||
             kind == PENDING_FACCH_NETWORK_RELEASE_COMPLETE ||
             kind == PENDING_FACCH_NETWORK_CHANNEL_RELEASE) &&
            cobba_rf_facch_dl_span_clean &&
            !cobba_rf_facch_dl_span_clean(block_fn))
            continue;
        /* H1-stall avoidance (mirrors the span_clean policy above): teardown
         * DLs take a diagonal whose span avoids the DSP's per-multiframe
         * RX-gate skip phase.  In-spec BTS scheduler choice; fail-open
         * when the SABM anchor is unset (setup paths, unit tests). */
        if ((kind == PENDING_FACCH_RELEASE ||
             kind == PENDING_FACCH_CHANNEL_RELEASE ||
             kind == PENDING_FACCH_UA ||
             kind == PENDING_FACCH_NETWORK_DISCONNECT ||
             kind == PENDING_FACCH_NETWORK_RELEASE_COMPLETE ||
             kind == PENDING_FACCH_NETWORK_CHANNEL_RELEASE) &&
            cobba_rf_facch_dl_rxgate_clean &&
            !cobba_rf_facch_dl_rxgate_clean(block_fn,
                                            a->traffic_sabm_block_fn))
            continue;
        memset(&r, 0, sizeof r);
        memcpy(r.l2, l2, sizeof r.l2);
        r.meta.block_fn = uplink_fn; r.meta.cfg_epoch = a->config_epoch;
        r.meta.source_seq = source; r.meta.arfcn = a->arfcn;
        r.meta.bsic = a->bsic; r.meta.tn = a->tn;
        r.meta.subslot = a->subslot; r.meta.tsc = a->tsc;
        r.assignment_generation = a->assignment_generation;
        r.native_config_epoch = 0u;
        r.block_fn = block_fn; r.source = COBBA_RF_FACCH_DL_SOURCE_CALL;
        r.provenance = provenance; r.externally_validated = 1u;
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
        if (!cobba_rf_bts_queue_facch_dl(&cobba_owner, &r)) {
            /* The first attempt services the physical queue at this clock.
             * An occupied queue rejects every candidate frame; retain the
             * response for the next poll instead of scanning the rest. */
            if (cobba_rf_facch_dl_ledger) {
                GsmBtsFacchDl ledger = { 0 };
                cobba_rf_facch_dl_ledger(&cobba_owner, &ledger);
                if (ledger.pending || ledger.air_pending)
                    return 0;
            }
            continue;
        }
        delivery_fn = 0u;
        if (cobba_rf_facch_dl_delivery_fn &&
            !cobba_rf_facch_dl_delivery_fn(block_fn, &delivery_fn))
            return 0;
        a->next_tx_source_sequence = source;
        a->last_tx_source_sequence = source;
        a->last_tx_provenance = provenance;
        memset(&a->pending, 0, sizeof a->pending);
        a->pending.pending = 1u; a->pending.kind = kind; a->pending.provenance = provenance;
        a->pending.source_sequence = source; a->pending.block_fn = block_fn;
        a->pending.delivery_fn = delivery_fn;
        memcpy(a->pending.l2, l2, sizeof a->pending.l2);
        return 1;
    }
    return 0;
}

static void teardown_result_store(GsmMoCallP1Adapter *a, uint8_t kind,
                                  const GsmMoCallResult *r);
static int teardown_delivery(GsmMoCallP1Adapter *a, uint8_t kind,
                             uint64_t source_sequence);

/* Validate the parts of a native UA report which are self-contained.  This
 * deliberately does not require a P1 assignment/SABM yet: boot_trace drains
 * native D2M before the P1 stream and the report must be retainable across
 * that ordering. */
static int native_report_plausible(const NativeD2mReport *r, int traffic)
{
    uint32_t body_fn, body_arfcn;
    const uint8_t *ua;

    /* A retained report must carry a complete UA-shaped LAPDm block.  The
     * P1 SABM is not necessarily visible yet, so validate the immutable
     * transport shape here and defer exact payload comparison to replay. */
    ua = r ? r->body + 10u : NULL;
    if (!ua || ua[0] != 0x01u || ua[1] != 0x73u ||
        ua[2] != (traffic ? 0x01u : 0x41u))
        return 0;
    for (unsigned i = 3u + (traffic ? 0u : 16u);
         i < GSM_MO_CALL_FRAME_BYTES; ++i) {
        if (ua[i] != GSM_MO_CALL_FILL)
            return 0;
    }

    if (!r || !r->head_advanced || r->head_before == r->head_after ||
        r->op != 0x80u || r->len != 33u || !r->fn_valid ||
        r->fn >= GSM_UA_FN_MODULUS || !r->assignment_valid ||
        !r->config_valid ||
        !r->assignment_generation || !r->config_epoch ||
        !r->arfcn_valid || !r->bsic_valid ||
        !r->channel_type_valid || !r->tn_valid || !r->subslot_valid ||
        !r->tsc_valid || r->arfcn == 0u || r->arfcn > 1023u ||
        r->bsic >= 64u || r->channel_type >= 16u || r->tn >= 8u ||
        r->subslot >= 8u || r->tsc >= 8u ||
        r->body[0] != (traffic ? 0xB0u : 0x80u))
        return 0;
    body_fn = ((uint32_t)r->body[3] << 16) |
              ((uint32_t)r->body[4] << 8) | r->body[5];
    body_arfcn = ((uint32_t)r->body[6] << 8) | r->body[7];
    return body_fn == r->fn && body_arfcn == r->arfcn &&
           r->body[1] == r->bsic;
}

static int native_body_valid(const GsmMoCallP1Adapter *a,
                             const NativeD2mReport *r, int traffic)
{
    uint8_t ua[GSM_MO_CALL_FRAME_BYTES];
    const uint8_t *sabm = traffic ? a->traffic_sabm_l2 : a->sabm_l2;
    if (!a || !native_report_plausible(r, traffic) ||
        !a->assigned ||
        r->assignment_generation != a->assignment_generation ||
        r->config_epoch != a->config_epoch ||
        r->arfcn != a->arfcn || r->bsic != a->bsic ||
        r->channel_type != a->channel_type || r->tn != a->tn ||
        r->subslot != a->subslot || r->tsc != a->tsc ||
        !gsm_ua_build_from_sabm(sabm, ua) || !strict_sabm(sabm, traffic))
        return 0;
    return !memcmp(r->body + 10u, ua, sizeof ua);
}

static int native_report_tuple_matches(const GsmMoCallP1Adapter *a,
                                       const NativeD2mReport *r)
{
    return a && r && a->assigned && r->assignment_valid &&
           r->config_valid && r->arfcn_valid &&
           r->bsic_valid && r->channel_type_valid && r->tn_valid &&
           r->subslot_valid && r->tsc_valid &&
           r->assignment_generation == a->assignment_generation &&
           r->config_epoch == a->config_epoch &&
           r->arfcn == a->arfcn && r->bsic == a->bsic &&
           r->channel_type == a->channel_type && r->tn == a->tn &&
           r->subslot == a->subslot && r->tsc == a->tsc;
}

static void maybe_active(GsmMoCallP1Adapter *a)
{
    if (!a || !a->connect_ack_result_pending || !a->connect_delivered ||
        !a->connect_rr_delivered || !a->connect_ack_seen ||
        a->call.state != GSM_MO_CALL_WAIT_CONNECT_ACK)
        return;
    if (gsm_mo_call_commit(&a->call, &a->connect_ack_result)) {
        /* CONNECT ACK and its transmitted LAPDm RR complete the network
         * exchange. Handset codec telemetry must not hold up call service. */
        a->call.rx_ns =
            (uint8_t)((a->connect_ack_result.outbound[1] >> 5) & 7u);
        a->call.tx_ns = (uint8_t)(a->connect_ack_nr & 7u);
        tl_after(a->connect_ack_result.after);
        a->active = 1u;
        a->connect_ack_result_pending = 0u;
    }
}

/* Independent voice evidence for capture verdicts. This never advances or
 * delays the call protocol or the BTS audio source. */
static void observe_codec(GsmMoCallP1Adapter *a)
{
    GsmBtsCodecFrame c;
    if (!a || !a->active || a->codec_valid ||
        !cobba_rf_codec_frame_ledger)
        return;
    memset(&c, 0, sizeof c);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_codec_frame_ledger(&cobba_owner, &c);
    if (!c.seq || c.seq <= a->codec_frame_floor || !c.serial_rx_enabled ||
        c.assignment_generation != a->assignment_generation ||
        c.config_epoch != a->config_epoch ||
        c.arfcn != a->arfcn || c.bsic != a->bsic || c.channel_type != 1u ||
        c.tn != a->tn || c.subslot != a->subslot || c.tsc != a->tsc)
        return;
    /* The P1 assignment events carry no TX-target stamp on the
     * plain-successor (same-timeslot) rotation, so the adapter latch still
     * holds the pre-bind 0 while the live rx assignment has bound the
     * native op02 era the codec ledger voices. Refresh the anchor from
     * the live assignment — same-transaction match only, fail closed —
     * mirroring the SDCCH-DL queue path's live-era read. */
    {
        GsmBtsRxAssignment live;
        CobbaRfOwner live_owner = cobba_rf_owner_from_state(a->rf);
        memset(&live, 0, sizeof live);
        if (cobba_rf_bts_rx_assignment_state &&
            cobba_rf_bts_rx_assignment_state(&live_owner, &live) > 0 &&
            live.valid && live.generation == a->assignment_generation &&
            live.config_epoch == a->config_epoch &&
            live.arfcn == a->arfcn && live.bsic == a->bsic &&
            live.channel_type == a->channel_type && live.tn == a->tn &&
            live.subslot == a->subslot && live.tsc == a->tsc &&
            live.native_config_epoch != 0u) {
            a->native_config_epoch = live.native_config_epoch;
            a->native_config_valid = 1u;
        }
    }
    a->codec_valid = 1u;
    a->codec_native_epoch = c.native_config_epoch;
}

static void maybe_sacch(GsmMoCallP1Adapter *a)
{
    CobbaRfSacchDlRequest r;
    if (!a || !a->rf || !a->sacch_stream_on || !a->sacch_anchor_source_seq ||
        !cobba_rf_sacch_dl_ledger || !cobba_rf_bts_queue_sacch_dl ||
        !cobba_rf_bts_build_sacch_si)
        return;
    if (a->sacch_owner.state != a->rf)
        a->sacch_owner = cobba_rf_owner_from_state(a->rf);
    CobbaRfOwner *owner = &a->sacch_owner;
    const GsmBtsSacchDl *ledger = cobba_rf_sacch_dl_ledger(owner, NULL);
    if (ledger->pending || ledger->air_pending) return;
    memset(&r, 0, sizeof r);
    if (!cobba_rf_bts_build_sacch_si(owner, (ledger->request_count & 1u) ? 6u : 5u,
                                     r.l2)) return;
    r.source_seq = a->sacch_anchor_source_seq;
    r.uplink_block_fn = a->sacch_anchor_block_fn;
    r.cfg_epoch = a->config_epoch;
    r.assignment_generation = a->assignment_generation;
    r.native_config_epoch = 0u;
    r.arfcn = a->arfcn; r.bsic = a->bsic; r.tn = a->tn;
    r.subslot = a->subslot; r.tsc = a->tsc;
    r.source = TX_SOURCE_CALL; r.provenance = TX_PROV_SACCH;
    r.externally_validated = 1u;
    (void)cobba_rf_bts_queue_sacch_dl(owner, &r);
}

static int admit_dwell_and_assignment(GsmMoCallP1Adapter *a)
{
    GsmMoCallResult r;
    uint32_t cand;
    if (!a || a->call.state != GSM_MO_CALL_WAIT_ALERTING_DWELL ||
        a->pending.pending || a->assignment_result_pending)
        return 0;
    cand = a->alerting_block_fn;
    do {
        if (!gsm_ua_next_sdcch8_block_after(cand, &cand)) return 0;
    } while (((cand + GSM_UA_FN_MODULUS - a->alerting_delivery_fn) %
              GSM_UA_FN_MODULUS) < a->alert_dwell_frames);
    /* Keep the requested dwell endpoint visible; `pending.block_fn` is the
     * first valid SDCCH opportunity at or after that physical boundary. */
    a->dwell_target_fn = (uint32_t)(((uint64_t)a->alerting_delivery_fn +
                                     a->alert_dwell_frames) %
                                    GSM_UA_FN_MODULUS);
    if (!gsm_mo_call_prepare_assignment(&a->call, &r)) return 0;
    if (!queue_sdcch(a, r.outbound, cand, PENDING_SDCCH_ASSIGNMENT,
                     TX_PROV_ASSIGNMENT))
        return 0;
    a->assignment_block_fn = cand;
    a->assignment_delivery_fn = (cand + 3u) % GSM_UA_FN_MODULUS;
    a->assignment_result = r;
    a->assignment_result_pending = 1u;
    return 1;
}

static int initial_link_progress(GsmMoCallP1Adapter *a)
{
    GsmMoCallResult r;
    uint32_t fn;
    if (!a || !a->sabm_result_pending || !a->bts_ua_seen ||
        a->call.state != GSM_MO_CALL_READY)
        return 0;
    if (a->rf && a->rf->bts.registration_auth.enabled &&
        !gsm_mo_call_configure_ciphering(&a->call, GSM_MO_CALL_CIPHER_A5_1))
        return 0;
    if (!gsm_mo_call_commit(&a->call, &a->sabm_result))
        return 0;
    a->sabm_result_pending = 0u;
    /* The UA is the physical reply to the SABM.  Ciphering must occupy the
     * next valid SDCCH opportunity after that delivered block, not the
     * opportunity which carried the handset's SABM itself. */
    if (!gsm_mo_call_prepare_ciphering(&a->call, &r) ||
        !gsm_ua_next_sdcch8_block(a->bts_ua_block_fn, &fn))
        return 0;
    if (!queue_sdcch(a, r.outbound, fn, PENDING_SDCCH_CIPHER,
                     TX_PROV_CIPHER)) {
        a->retry_result = r; a->retry_kind = PENDING_SDCCH_CIPHER;
        a->retry_provenance = TX_PROV_CIPHER;
        a->retry_uplink_fn = a->bts_ua_block_fn;
        a->retry_valid = 1u;
        return 0;
    }
    /* Queue admission publishes an immutable request, but the handset must
     * not advance its protocol state until the SDCCH ledger reports this
     * exact block delivered. */
    a->cipher_result = r;
    a->cipher_result_pending = 1u;
    return 1;
}

static int retry_ciphering(GsmMoCallP1Adapter *a)
{
    GsmMoCallResult r;
    uint32_t fn;
    if (!a || a->pending.pending || a->call.state != GSM_MO_CALL_WAIT_CIPHER_COMMAND ||
        !gsm_mo_call_prepare_ciphering(&a->call, &r) ||
        !gsm_ua_next_sdcch8_block(a->bts_ua_block_fn, &fn) ||
        !queue_sdcch(a, r.outbound, fn, PENDING_SDCCH_CIPHER, TX_PROV_CIPHER))
        return 0;
    return gsm_mo_call_commit(&a->call, &r);
}

/* A refused response keeps its bytes and transaction, but its original
 * air opportunity can expire under backpressure. Use only a forward live
 * BTS clock for a new opportunity; unknown or backward clocks fail closed. */
static int live_retry_fn(const GsmMoCallP1Adapter *a, uint32_t *fn)
{
    uint64_t qs;
    uint32_t ahead;
    if (!a->rf || a->retry_uplink_fn >= GSM_UA_FN_MODULUS ||
        a->rf->radio.acquisition.rpf <= 0)
        return 0;
    qs = a->rf->bts.clock.qs + a->rf->bts_phase_qs;
    *fn = (uint32_t)((qs / (unsigned)a->rf->radio.acquisition.rpf) %
                     GSM_UA_FN_MODULUS);
    ahead = (*fn + GSM_UA_FN_MODULUS - a->retry_uplink_fn) % GSM_UA_FN_MODULUS;
    return ahead && ahead < GSM_UA_FN_MODULUS / 2u;
}

static int retry_response(GsmMoCallP1Adapter *a)
{
    int queued = 0;
    uint32_t d = 0u;
    if (!a || !a->retry_valid || a->pending.pending)
        return 0;
    if (a->retry_result.target_action == GSM_MO_CALL_TARGET_ACTION_ASSIGNMENT_COMPLETE && !gsm_mo_call_p1_target_promote_physical(a, &a->retry_result.target)) return 0;
    /* FACCH kinds occupy 6..15; the SDCCH setup (1..5) and teardown
     * (16..19) kinds remap through the next SDCCH opportunity. */
    if (a->retry_kind >= PENDING_FACCH_CONNECT &&
        a->retry_kind <= PENDING_FACCH_RR_ACK)
        queued = queue_facch(a, a->retry_result.outbound,
                             a->retry_uplink_fn, a->retry_kind,
                             a->retry_provenance);
    else if (gsm_ua_next_sdcch8_block(a->retry_uplink_fn, &d))
        queued = queue_sdcch(a, a->retry_result.outbound, d,
                             a->retry_kind, a->retry_provenance);
    /* Try the original opportunity first to retain passing transcripts. */
    if (!queued && live_retry_fn(a, &d)) {
        if (a->retry_kind >= PENDING_FACCH_CONNECT &&
            a->retry_kind <= PENDING_FACCH_RR_ACK)
            queued = queue_facch(a, a->retry_result.outbound, d,
                                  a->retry_kind, a->retry_provenance);
        else if (gsm_ua_next_sdcch8_block_after(d, &d))
            queued = queue_sdcch(a, a->retry_result.outbound, d,
                                  a->retry_kind, a->retry_provenance);
    }
    if (!queued)
        return 0;
    if (a->retry_kind == PENDING_SDCCH_NETWORK_DISCONNECT ||
        a->retry_kind == PENDING_SDCCH_NETWORK_RELEASE_COMPLETE ||
        a->retry_kind == PENDING_SDCCH_NETWORK_CHANNEL_RELEASE ||
        a->retry_kind == PENDING_SDCCH_NETWORK_UA) {
        teardown_result_store(a, a->retry_kind, &a->retry_result);
        if (!gsm_mo_call_commit(&a->call, &a->retry_result))
            return 0;
        if (a->retry_kind == PENDING_SDCCH_NETWORK_DISCONNECT)
            a->link_clear_local = 1u;
        tl_after(a->retry_result.after);
    } else if (a->retry_kind == PENDING_SDCCH_CIPHER) {
        a->cipher_result = a->retry_result;
        a->cipher_result_pending = 1u;
    } else if (a->retry_kind == PENDING_SDCCH_RR_ACK ||
               a->retry_kind == PENDING_FACCH_RR_ACK) {
        a->rr_result = a->retry_result;
        a->rr_result_pending = 1u;
    } else if (a->retry_kind == PENDING_FACCH_RELEASE ||
               a->retry_kind == PENDING_SDCCH_RELEASE ||
               a->retry_kind == PENDING_FACCH_CHANNEL_RELEASE ||
               a->retry_kind == PENDING_SDCCH_CHANNEL_RELEASE ||
               a->retry_kind == PENDING_FACCH_UA ||
               a->retry_kind == PENDING_FACCH_NETWORK_DISCONNECT ||
               a->retry_kind == PENDING_FACCH_NETWORK_RELEASE_COMPLETE ||
               a->retry_kind == PENDING_FACCH_NETWORK_CHANNEL_RELEASE) {
        teardown_result_store(a, a->retry_kind, &a->retry_result);
        if (a->retry_kind == PENDING_FACCH_NETWORK_RELEASE_COMPLETE)
            a->network_channel_anchor_fn = a->retry_uplink_fn;
        if (a->retry_kind == PENDING_FACCH_NETWORK_DISCONNECT)
            a->link_clear_local = 1u;
        if ((a->retry_kind == PENDING_FACCH_RELEASE ||
             a->retry_kind == PENDING_SDCCH_RELEASE) &&
            a->retry_result.delivery == GSM_MO_CALL_DELIVERY_RELEASE)
            a->link_clear_remote = 1u;
        if (!gsm_mo_call_commit(&a->call, &a->retry_result))
            return 0;
        tl_after(a->retry_result.after);
    } else if (a->retry_kind == PENDING_FACCH_CONNECT_RR) {
        a->connect_ack_result = a->retry_result;
        a->connect_ack_result_pending = 1u;
        a->connect_rr_result_pending = 1u;
        a->connect_ack_seen = 1u;
    } else {
        if (a->retry_result.target_action == GSM_MO_CALL_TARGET_ACTION_ASSIGNMENT_COMPLETE && !gsm_mo_call_p1_target_promote(a, &a->retry_result, &a->retry_result.target)) return 0;
        if (!gsm_mo_call_commit(&a->call, &a->retry_result)) return 0;
        tl_after(a->retry_result.after);
    }
    if (a->retry_kind == PENDING_FACCH_CONNECT) {
        a->connect_ack_result_pending = 0u;
        a->connect_delivered = 0u;
    }
    a->retry_valid = 0u;
    return 1;
}

static int traffic_link_progress(GsmMoCallP1Adapter *a)
{
    if (!a || !a->traffic_sabm_result_pending || !a->traffic_bts_ua_seen ||
        a->call.state != GSM_MO_CALL_WAIT_ASSIGNMENT)
        return 0;
    if (a->call.target_stage == GSM_MO_CALL_TARGET_STAGE_SABM && (a->traffic_sabm_result.target_action != GSM_MO_CALL_TARGET_ACTION_SABM || !gsm_mo_call_admit_target_ua(&a->call, &a->call.target))) return 0;
    if (!gsm_mo_call_commit(&a->call, &a->traffic_sabm_result)) return 0;
    a->traffic_sabm_result_pending = 0u;
    return 1;
}

static void teardown_result_store(GsmMoCallP1Adapter *a, uint8_t kind,
                                  const GsmMoCallResult *r)
{
    if (!a || !r)
        return;
    if (kind == PENDING_FACCH_RELEASE ||
        kind == PENDING_SDCCH_RELEASE) {
        /* One bearer is ever pending: both twins share the slot. */
        a->release_result = *r;
        a->release_result_pending = 1u;
    } else if (kind == PENDING_FACCH_CHANNEL_RELEASE ||
               kind == PENDING_SDCCH_CHANNEL_RELEASE) {
        a->channel_release_result = *r;
        a->channel_release_result_pending = 1u;
    } else if (kind == PENDING_FACCH_UA) {
        a->ua_result = *r;
        a->ua_result_pending = 1u;
        /* A queued UA supersedes any Channel Release duplicate still in
         * flight (DISC-raced or proactive): its late delivery can never
         * match the UA-occupied pending slot. */
        a->channel_release_dup_source = 0u;
    } else if (kind == PENDING_FACCH_NETWORK_DISCONNECT ||
               kind == PENDING_SDCCH_NETWORK_DISCONNECT) {
        /* One bearer is ever pending: both twins share the slot. */
        a->network_disconnect_result = *r;
        a->network_disconnect_result_pending = 1u;
    } else if (kind == PENDING_FACCH_NETWORK_RELEASE_COMPLETE ||
               kind == PENDING_SDCCH_NETWORK_RELEASE_COMPLETE) {
        a->network_release_complete_result = *r;
        a->network_release_complete_result_pending = 1u;
    } else if (kind == PENDING_FACCH_NETWORK_CHANNEL_RELEASE ||
               kind == PENDING_SDCCH_NETWORK_CHANNEL_RELEASE) {
        a->network_channel_release_result = *r;
        a->network_channel_release_result_pending = 1u;
    } else if (kind == PENDING_FACCH_UA ||
               kind == PENDING_SDCCH_NETWORK_UA) {
        a->ua_result = *r;
        a->ua_result_pending = 1u;
        a->channel_release_dup_source = 0u;
    }
}

static int teardown_delivery(GsmMoCallP1Adapter *a, uint8_t kind,
                              uint64_t source_sequence)
{
    int ok = 0;
    unsigned token;
    if (!a || source_sequence == 0u)
        return 0;
    /* The pure FSM token is its own sequence space; the physical source
     * sequence is validated by the pending ledger before this helper runs. */
    token = (unsigned)source_sequence;
    if (kind == PENDING_FACCH_RELEASE && a->release_result_pending)
        token = a->release_result.source_sequence;
    else if (kind == PENDING_FACCH_CHANNEL_RELEASE &&
             a->channel_release_result_pending)
        token = a->channel_release_result.source_sequence;
    else if (kind == PENDING_FACCH_UA && a->ua_result_pending)
        token = a->ua_result.source_sequence;
    else if ((kind == PENDING_FACCH_NETWORK_DISCONNECT ||
              kind == PENDING_SDCCH_NETWORK_DISCONNECT) &&
             a->network_disconnect_result_pending)
        token = a->network_disconnect_result.source_sequence;
    else if ((kind == PENDING_FACCH_NETWORK_RELEASE_COMPLETE ||
              kind == PENDING_SDCCH_NETWORK_RELEASE_COMPLETE) &&
             a->network_release_complete_result_pending)
        token = a->network_release_complete_result.source_sequence;
    else if ((kind == PENDING_FACCH_NETWORK_CHANNEL_RELEASE ||
              kind == PENDING_SDCCH_NETWORK_CHANNEL_RELEASE) &&
             a->network_channel_release_result_pending)
        token = a->network_channel_release_result.source_sequence;
    else if (kind == PENDING_SDCCH_NETWORK_UA && a->ua_result_pending)
        token = a->ua_result.source_sequence;
    if (kind == PENDING_FACCH_RELEASE && a->release_result_pending)
        ok = gsm_mo_call_admit_release_delivery(
            &a->call, token);
    else if (kind == PENDING_FACCH_CHANNEL_RELEASE &&
             a->channel_release_result_pending)
        ok = gsm_mo_call_admit_channel_release_delivery(
            &a->call, token);
    else if (kind == PENDING_FACCH_UA && a->ua_result_pending)
        ok = gsm_mo_call_admit_ua_delivery(
            &a->call, token);
    else if ((kind == PENDING_FACCH_NETWORK_DISCONNECT ||
              kind == PENDING_SDCCH_NETWORK_DISCONNECT) &&
             a->network_disconnect_result_pending)
        ok = gsm_mo_call_admit_physical_delivery(
            &a->call, GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT, token);
    else if ((kind == PENDING_FACCH_NETWORK_RELEASE_COMPLETE ||
              kind == PENDING_SDCCH_NETWORK_RELEASE_COMPLETE) &&
             a->network_release_complete_result_pending)
        ok = gsm_mo_call_admit_physical_delivery(
            &a->call, GSM_MO_CALL_DELIVERY_NETWORK_RELEASE_COMPLETE, token);
    else if ((kind == PENDING_FACCH_NETWORK_CHANNEL_RELEASE ||
              kind == PENDING_SDCCH_NETWORK_CHANNEL_RELEASE) &&
             a->network_channel_release_result_pending)
        ok = gsm_mo_call_admit_physical_delivery(
            &a->call, GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE, token);
    else if (kind == PENDING_SDCCH_NETWORK_UA && a->ua_result_pending)
        ok = gsm_mo_call_admit_ua_delivery(
            &a->call, token);
    if (!ok)
        return 0;
    tl_after(a->call.state);
    if (kind == PENDING_FACCH_RELEASE)
        a->release_result_pending = 0u;
    else if (kind == PENDING_FACCH_CHANNEL_RELEASE) {
        a->channel_release_result_pending = 0u;
        a->sacch_stream_on = 0u;
        a->tchfill_on = 0u;
        if (cobba_rf_tchfill_disable)
            cobba_rf_tchfill_disable(&a->rf->radio);
    } else if (kind == PENDING_FACCH_UA ||
               kind == PENDING_SDCCH_NETWORK_UA) {
        a->ua_result_pending = 0u;
        a->traffic_assigned = 0u;
        a->active = 0u;
        a->codec_valid = 0u;
        /* Receiver retire at RELEASED (MT/SMS-leg parity): the dedicated
         * tuple is dead — stop owning it so the BTS capture/scheduler
         * return to idle and the handset can re-camp for the following
         * page.  Synchronous with the RELEASED admission above, so no
         * newer transaction can interleave.  Routed through the shared
         * retire port (no new weak seam per DEBT-COMPAT-003). */
        if (a->rf) {
            CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
            gsm_call_p1_receiver_retire(&cobba_owner,
                                        a->assignment_generation,
                                        a->config_epoch);
        }
    } else if (kind == PENDING_FACCH_NETWORK_DISCONNECT ||
               kind == PENDING_SDCCH_NETWORK_DISCONNECT) {
        a->network_disconnect_result_pending = 0u;
    } else if (kind == PENDING_FACCH_NETWORK_RELEASE_COMPLETE ||
               kind == PENDING_SDCCH_NETWORK_RELEASE_COMPLETE) {
        a->network_release_complete_result_pending = 0u;
        /* The next network block is prepared/queued by the caller after this
         * exact delivery boundary. */
    } else if (kind == PENDING_FACCH_NETWORK_CHANNEL_RELEASE ||
               kind == PENDING_SDCCH_NETWORK_CHANNEL_RELEASE) {
        a->network_channel_release_result_pending = 0u;
        a->sacch_stream_on = 0u;
        a->tchfill_on = 0u;
        if (cobba_rf_tchfill_disable)
            cobba_rf_tchfill_disable(&a->rf->radio);
    }
    return 1;
}

static GsmMoPendingNativeUa *native_pending_slot(GsmMoCallP1Adapter *a,
                                                 int traffic)
{
    if (!a)
        return NULL;
    return traffic ? &a->traffic_native_ua_pending_report
                   : &a->native_ua_pending_report;
}

static void native_pending_sync_flag(GsmMoCallP1Adapter *a, int traffic)
{
    GsmMoPendingNativeUa *slot = native_pending_slot(a, traffic);
    if (!a || !slot)
        return;
    if (traffic)
        a->traffic_native_ua_pending = slot->pending;
    else
        a->native_ua_pending = slot->pending;
}

/* Promote one latched report only after the matching assignment, exact SABM,
 * and BTS UA marker have all arrived.  The report's observer sequence was
 * consumed when it was latched; this replay therefore must not touch
 * native_last_sequence. */
static int native_replay_pending(GsmMoCallP1Adapter *a, int traffic)
{
    GsmMoPendingNativeUa *slot;
    NativeD2mReport *r;

    if (!a)
        return 0;
    slot = native_pending_slot(a, traffic);
    if (!slot || !slot->pending)
        return 0;
    if (traffic) {
        if (!a->traffic_assigned || !a->traffic_sabm_seen ||
            !a->traffic_bts_ua_seen)
            return 0;
    } else {
        if (a->traffic_assigned || !a->assigned || !a->sabm_seen ||
            !a->bts_ua_seen)
            return 0;
    }
    r = &slot->report;
    /* Once all join keys exist, a mismatch is stale evidence rather than a
     * retryable condition.  Drop it, never pair it with another phase. */
    if (!native_body_valid(a, r, traffic)) {
        memset(slot, 0, sizeof *slot);
        native_pending_sync_flag(a, traffic);
        return 0;
    }
    if (traffic) {
        if (a->traffic_native_ua_seen)
            return 0;
        a->traffic_native_ua_seen = 1u;
        a->traffic_native_ua_fn = r->fn;
        memcpy(a->traffic_native_ua_l2, r->body + 10u,
               GSM_MO_CALL_FRAME_BYTES);
    } else {
        if (a->native_ua_seen)
            return 0;
        a->native_ua_seen = 1u;
        a->native_ua_fn = r->fn;
        memcpy(a->native_ua_l2, r->body + 10u,
               GSM_MO_CALL_FRAME_BYTES);
    }
    memset(slot, 0, sizeof *slot);
    native_pending_sync_flag(a, traffic);
    /* D2M receipt remains observer telemetry. P1/BTS evidence owns protocol
     * progression and any resulting RF request. */
    return 1;
}

static int sdcch_delivery(GsmMoCallP1Adapter *a)
{
    GsmBtsSdcchDl l;
    unsigned kind;
    if (!a || !a->pending.pending ||
        (a->pending.kind > PENDING_SDCCH_ASSIGNMENT &&
         a->pending.kind != PENDING_SDCCH_RELEASE &&
         a->pending.kind != PENDING_SDCCH_CHANNEL_RELEASE &&
         (a->pending.kind < PENDING_SDCCH_NETWORK_DISCONNECT ||
          a->pending.kind > PENDING_SDCCH_NETWORK_UA)) ||
        !cobba_rf_sdcch_dl_ledger)
        return 0;
    memset(&l, 0, sizeof l);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_sdcch_dl_ledger(&cobba_owner, &l);
    if (l.delivered <= a->pending.delivered_floor ||
        l.source_seq != a->pending.source_sequence ||
        l.block_fn != a->pending.block_fn || l.assignment_generation != a->assignment_generation ||
        l.cfg_epoch != a->config_epoch ||
        memcmp(l.l2, a->pending.l2, sizeof l.l2)) return 0;
    kind = a->pending.kind; memset(&a->pending, 0, sizeof a->pending);
    if (kind == PENDING_SDCCH_RELEASE) {
        /* Pre-answer handset RELEASE on the setup bearer closes like
         * its FACCH twin: admit the physical delivery. */
        if (!a->release_result_pending ||
            !gsm_mo_call_admit_physical_delivery(
                &a->call, GSM_MO_CALL_DELIVERY_RELEASE,
                a->release_result.source_sequence))
            return 0;
        a->release_result_pending = 0u;
        tl_note("release-sdcch");
    } else if (kind == PENDING_SDCCH_CHANNEL_RELEASE) {
        /* Handset-leg Channel Release on the setup bearer: admit the
         * delivery; the DISC/UA exchange below closes the leg. */
        if (!a->channel_release_result_pending ||
            !gsm_mo_call_admit_physical_delivery(
                &a->call, GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE,
                a->channel_release_result.source_sequence))
            return 0;
        a->channel_release_result_pending = 0u;
        a->sacch_stream_on = 0u;
        tl_note("channel-release-sdcch");
    } else if (kind == PENDING_SDCCH_CIPHER) {
        if (!a->cipher_result_pending ||
            !gsm_mo_call_commit(&a->call, &a->cipher_result))
            return 0;
        a->cipher_result_pending = 0u;
    } else if (kind == PENDING_SDCCH_RR_ACK) {
        if (!a->rr_result_pending ||
            !gsm_mo_call_commit(&a->call, &a->rr_result))
            return 0;
        a->rr_result_pending = 0u;
    } else if (kind == PENDING_SDCCH_ALERTING) {
        a->alerting_block_fn = l.block_fn;
        a->alerting_delivery_fn =
            (l.block_fn + 3u) % GSM_UA_FN_MODULUS;
        a->alerting_delivered = 1u;
        tl_note("alerting");
        if (!admit_dwell_and_assignment(a)) return 0;
    } else if (kind == PENDING_SDCCH_ASSIGNMENT) {
        if (!a->assignment_result_pending ||
            !gsm_mo_call_admit_alerting_dwell(&a->call) ||
            !gsm_mo_call_commit(&a->call, &a->assignment_result))
            return 0;
        a->assignment_result_pending = 0u;
        a->assignment_delivered = 1u;
    } else if (kind == PENDING_SDCCH_NETWORK_DISCONNECT) {
        /* Pre-answer DISCONNECT delivery closes like its FACCH twin:
         * admit the physical delivery and step to WAIT_NETWORK_RELEASE. */
        if (!a->network_disconnect_result_pending ||
            !gsm_mo_call_admit_physical_delivery(
                &a->call, GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT,
                a->network_disconnect_result.source_sequence))
            return 0;
        a->network_disconnect_result_pending = 0u;
        tl_note("net-disconnect-sdcch");
    } else if (kind == PENDING_SDCCH_NETWORK_RELEASE_COMPLETE) {
        /* Like the FACCH twin: admit the delivery, then queue the RR
         * Channel Release behind a fresh SDCCH opportunity. */
        if (!a->network_release_complete_result_pending ||
            !gsm_mo_call_admit_physical_delivery(
                &a->call, GSM_MO_CALL_DELIVERY_NETWORK_RELEASE_COMPLETE,
                a->network_release_complete_result.source_sequence))
            return 0;
        a->network_release_complete_result_pending = 0u;
        {
            GsmMoCallResult nr;
            uint32_t d;
            if (!gsm_mo_call_prepare_network_channel_release(&a->call,
                                                             &nr))
                return 0;
            if (!gsm_ua_next_sdcch8_block(a->network_channel_anchor_fn,
                                          &d) ||
                !queue_sdcch(a, nr.outbound, d,
                             PENDING_SDCCH_NETWORK_CHANNEL_RELEASE,
                             TX_PROV_NETWORK_DISCONNECT)) {
                a->retry_result = nr;
                a->retry_kind = PENDING_SDCCH_NETWORK_CHANNEL_RELEASE;
                a->retry_provenance = TX_PROV_NETWORK_DISCONNECT;
                a->retry_uplink_fn = a->network_channel_anchor_fn;
                a->retry_valid = 1u;
                return 0;
            }
            teardown_result_store(a,
                                  PENDING_SDCCH_NETWORK_CHANNEL_RELEASE,
                                  &nr);
            if (!gsm_mo_call_commit(&a->call, &nr))
                return 0;
            tl_after(nr.after);
        }
        tl_note("net-release-complete-sdcch");
    } else if (kind == PENDING_SDCCH_NETWORK_CHANNEL_RELEASE) {
        if (!a->network_channel_release_result_pending ||
            !gsm_mo_call_admit_physical_delivery(
                &a->call, GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE,
                a->network_channel_release_result.source_sequence))
            return 0;
        a->network_channel_release_result_pending = 0u;
        a->sacch_stream_on = 0u;
        tl_note("net-channel-release-sdcch");
    } else if (kind == PENDING_SDCCH_NETWORK_UA) {
        if (!a->ua_result_pending ||
            !gsm_mo_call_admit_ua_delivery(
                &a->call, a->ua_result.source_sequence))
            return 0;
        a->ua_result_pending = 0u;
        a->traffic_assigned = 0u;
        a->active = 0u;
        a->codec_valid = 0u;
        tl_note("net-ua-sdcch");
    }
    return 1;
}

int gsm_mo_call_p1_service_event(GsmMoCallP1Adapter *a,
                                 const CobbaRfP1Event *e)
{
    GsmMoCallResult r;
    GsmMoCallTarget target;
    uint32_t fn, expected;
    int traffic;
    if (!a || !e || !a->armed || !e->valid || !e->sequence ||
        e->sequence <= a->last_sequence) return 0;
    a->last_sequence = e->sequence;
    if (a->release_guard_phase && e->type == COBBA_RF_P1_UL_BLOCK &&
        ul_valid(a, e) && gsm_mo_call_prepare(&a->call, e->ul.l2, &r))
        gsm_mo_call_lifecycle_uplink(a);
    (void)sdcch_delivery(a);
    (void)retry_response(a);
    /* A failed queue admission owns this observer boundary until the exact
     * immutable response is admitted.  Consume, but do not interpret, the
     * current event: otherwise a concurrent handset action could prepare a
     * second teardown and overwrite retry_result/kind/provenance/uplink_fn.
     * One exception: an exact delivery confirmation for the duplicate
     * Channel Release already in flight.  The first copy committed the
     * teardown and armed the DISC gate, so swallowing this notification
     * would pin pending forever and deadlock the stashed response behind
     * the re-drive gate.  Clear the stale pending; the stashed response
     * (same UA bytes the proactive path would have queued) still re-drives
     * on the next boundary. */
    if (a->retry_valid) {
        if (e->type == COBBA_RF_P1_FACCH_DL && a->pending.pending &&
            a->pending.kind == PENDING_FACCH_CHANNEL_RELEASE &&
            a->pending.source_sequence == a->channel_release_dup_source &&
            a->channel_release_dup_source != 0u &&
            assignment_match(a, e) &&
            e->delivery_fn == a->pending.delivery_fn &&
            e->block_fn == a->pending.block_fn &&
            e->ul.meta.source_seq == a->pending.source_sequence &&
            !memcmp(e->ul.l2, a->pending.l2, sizeof a->pending.l2))
            memset(&a->pending, 0, sizeof a->pending);
        return 0;
    }
    if (a->call.state == GSM_MO_CALL_WAIT_ALERTING_DWELL &&
        a->alerting_delivered && !a->pending.pending &&
        !a->assignment_result_pending)
        (void)admit_dwell_and_assignment(a);
    if (a->call.state == GSM_MO_CALL_WAIT_CIPHER_COMMAND &&
        !a->pending.pending && a->sabm_result_pending == 0u)
        (void)retry_ciphering(a);
    switch (e->type) {
    case COBBA_RF_P1_RACH:
        if (a->rach_seen || a->call.state != GSM_MO_CALL_READY || !e->decoded ||
            e->block_fn >= GSM_UA_FN_MODULUS) return 0;
        a->rach_seen = 1u; tl_note("rach"); return 1;
    case COBBA_RF_P1_AGCH:
        /* AGCH is a delivered BTS ledger marker, not a decoded handset
         * block.  The native producer intentionally leaves `decoded` clear
         * for this event; causal validity is the P1 `valid`/sequence barrier
         * and the preceding physical RACH. */
        if (!a->rach_seen || a->agch_seen) return 0;
        a->agch_seen = 1u; return 1;
    case COBBA_RF_P1_ASSIGNMENT:
        if (!tuple_valid(e)) return 0;
        if (!a->assigned && a->agch_seen && a->call.state == GSM_MO_CALL_READY &&
            e->assignment_generation > a->retired_assignment_generation) {
            a->assignment_generation=e->assignment_generation; a->config_epoch=e->config_epoch;
            a->native_config_epoch=0u; a->arfcn=e->arfcn;
            a->bsic=e->bsic; a->channel_type=e->channel_type; a->tn=e->tn;
            a->subslot=e->subslot; a->tsc=e->tsc;
            a->assignment_valid=e->assignment_valid; a->config_valid=e->config_valid;
            a->native_config_valid=0u; a->arfcn_valid=e->arfcn_valid;
            a->bsic_valid=e->bsic_valid; a->channel_type_valid=e->channel_type_valid;
            a->tn_valid=e->tn_valid; a->subslot_valid=e->subslot_valid; a->tsc_valid=e->tsc_valid;
            if (!gsm_mo_call_configure_tch(&a->call, e->arfcn, e->tsc, e->tn)) return 0;
            a->assigned=1u;
            if (a->native_ua_pending &&
                !native_report_tuple_matches(a,
                                             &a->native_ua_pending_report.report)) {
                memset(&a->native_ua_pending_report, 0,
                       sizeof a->native_ua_pending_report);
                a->native_ua_pending = 0u;
            }
            return 1;
        }
        if (!a->assigned || !a->assignment_delivered || a->traffic_assigned ||
            a->call.state != GSM_MO_CALL_WAIT_ASSIGNMENT) return 0;
        if (gsm_mo_call_p1_target_from_event(e, &target)) {
            if (e->assignment_generation != a->assignment_generation ||
                e->config_epoch != a->config_epoch || e->arfcn != a->arfcn ||
                e->tn != a->tn || e->tsc != a->tsc ||
                !gsm_mo_call_admit_target_assignment(&a->call, &target)) return 0;
        } else {
            /* Plain successor without a TX-target stamp: the BTS rotated
             * rx_assignment (SDCCH gen N -> TCH gen N+1 on the same
             * TN/ARFCN) without arming the target seam — the same-timeslot
             * move the NSE-1 answers on its SDCCH. Adopt the live tuple so
             * the re-tagged UL still matches; the L3 target stage stays
             * NONE (no SABM/UA link was ever admitted). Scoped to this
             * transaction: same epoch/cell/TN/TSC, TCH channel, L3 TCH
             * configured and matching, still waiting for the assignment. */
            if (e->channel_type != 1u ||
                e->assignment_generation == a->assignment_generation ||
                e->config_epoch != a->config_epoch ||
                e->arfcn != a->arfcn || e->bsic != a->bsic ||
                e->tn != a->tn || e->tsc != a->tsc ||
                a->call.target_stage != GSM_MO_CALL_TARGET_STAGE_NONE ||
                !a->call.tch_valid || e->arfcn != a->call.tch_arfcn ||
                e->tn != a->call.tch_tn || e->tsc != a->call.tch_tsc) return 0;
        }
        a->assignment_generation=e->assignment_generation;
        a->native_config_epoch=0u; a->channel_type=e->channel_type;
        a->subslot=e->subslot; a->traffic_assigned=1u; a->tchfill_on=1u; a->sacch_stream_on=1u;
        /* A 0x80 report which survived this long is stale initial-link
         * evidence; never let it cross into the traffic phase. */
        if (a->native_ua_pending) {
            memset(&a->native_ua_pending_report, 0,
                   sizeof a->native_ua_pending_report);
            a->native_ua_pending = 0u;
        }
        if (a->traffic_native_ua_pending &&
            !native_report_tuple_matches(
                a, &a->traffic_native_ua_pending_report.report)) {
            memset(&a->traffic_native_ua_pending_report, 0,
                   sizeof a->traffic_native_ua_pending_report);
            a->traffic_native_ua_pending = 0u;
        }
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
        if (cobba_rf_tchfill_enable) cobba_rf_tchfill_enable(&cobba_owner, a->tsc);
        return 1;
    case COBBA_RF_P1_UL_BLOCK:
        if (!ul_valid(a, e)) {
            return 0;
        }
        traffic = a->traffic_assigned;
        /* No admitted target (plain same-timeslot rotation): there is no
         * cookie to bind the UL against, so the check below — which also
         * loads the target for the SABM path — cannot succeed. Fall
         * through to plain LAPDm dispatch; the SABM admit still fails
         * closed on stage, and assignment_match + ul_valid still scope
         * the event to this transaction. */
        if (traffic && a->call.target_stage != GSM_MO_CALL_TARGET_STAGE_NONE &&
            a->call.target_stage != GSM_MO_CALL_TARGET_STAGE_COMPLETE &&
            !gsm_mo_call_p1_target_event_valid(a, e, &target)) {
            return 0;
        }
        /* The native handset emits an RR/F=0 contention acknowledgement for
         * the automatically delivered SABM UA before Ciphering Command has
         * reached the air.  It is evidence of the completed UA exchange, not
         * a Ciphering Complete message; consume it without poisoning the
         * pending cipher transaction. */
        if (!traffic && a->call.state == GSM_MO_CALL_WAIT_CIPHER_COMMAND &&
            a->pending.pending && a->pending.kind == PENDING_SDCCH_CIPHER &&
            rr_ack_to_contention_ua(e->ul.l2))
            return 1;
        /* CM Service Complete may be retransmitted while its RR/F response
         * is still in the air.  Treat the duplicate as harmless; the pure
         * FSM remains WAIT_CIPHER_COMPLETE until the exact RR delivery. */
        if (!traffic && a->call.state == GSM_MO_CALL_WAIT_CIPHER_COMPLETE &&
            ((a->pending.pending && a->pending.kind == PENDING_SDCCH_RR_ACK) ||
             a->rr_result_pending) && cm_complete_frame(e->ul.l2))
            return 1;
        if (e->ul.lapdm.kind == GSM_UL_LAPDM_SABM) {
            if (!strict_sabm(e->ul.l2, traffic) || (!traffic && a->sabm_seen)) {
                return 0;
            }
            if (traffic) {
                if (a->traffic_sabm_seen) {
                    if (a->call.target_stage == GSM_MO_CALL_TARGET_STAGE_NONE) {
                        /* Plain re-anchor: same SABM retried on a new FN
                         * rebinds the UA join below.  Anything else is a
                         * new transaction and stays rejected. */
                        if (memcmp(a->traffic_sabm_l2, e->ul.l2,
                                   sizeof a->traffic_sabm_l2) != 0)
                            return 0;
                        a->traffic_sabm_block_fn = e->ul.meta.block_fn;
                        return 1;
                    }
                    int rc = gsm_mo_call_p1_target_sabm_retry(a, e);
                    return rc;
                }
                if (a->call.target_stage == GSM_MO_CALL_TARGET_STAGE_NONE) {
                    /* Plain rotation (live NSE-1, no TX-target stamp): no
                     * cookie to bind, but the L3 plain path still answers
                     * the SABM with UA + rebase.  Commit it at once — the
                     * transport owns the air reply exactly as on the
                     * target path — so the real TCH link carries the
                     * call instead of the same-timeslot fallback. */
                    if (!gsm_mo_call_prepare(&a->call, e->ul.l2, &r) ||
                        !r.outbound_valid || !r.rebase_traffic ||
                        r.after != GSM_MO_CALL_WAIT_ASSIGNMENT) {
                        return 0;
                    }
                    if (!gsm_mo_call_commit(&a->call, &r)) {
                        return 0;
                    }
                    a->traffic_sabm_seen=1u; a->traffic_sabm_block_fn=e->ul.meta.block_fn;
                    memcpy(a->traffic_sabm_l2,e->ul.l2,sizeof a->traffic_sabm_l2);
                    return 1;
                }
                if (!gsm_mo_call_admit_target_sabm(&a->call, &target) || !gsm_mo_call_prepare_target_sabm(&a->call, e->ul.l2, &target, &r)) {
                    return 0;
                }
                a->traffic_sabm_seen=1u; a->traffic_sabm_block_fn=e->ul.meta.block_fn;
                memcpy(a->traffic_sabm_l2,e->ul.l2,sizeof a->traffic_sabm_l2);
                a->traffic_sabm_result=r; a->traffic_sabm_result_pending=1u;
            } else {
                if (!gsm_mo_call_prepare(&a->call, e->ul.l2, &r)) {
                    return 0;
                }
                a->sabm_seen=1u; a->sabm_block_fn=e->ul.meta.block_fn;
                memcpy(a->sabm_l2,e->ul.l2,sizeof a->sabm_l2);
                a->sabm_result=r; a->sabm_result_pending=1u;
            }
            return 1;
        }
        if (traffic && a->call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
            a->call.target_stage == GSM_MO_CALL_TARGET_STAGE_UA) {
            if (!gsm_mo_call_prepare_target_assignment_complete(
                    &a->call, e->ul.l2, &target, &r)) return 0;
        } else if (traffic &&
                   a->call.state == GSM_MO_CALL_WAIT_ASSIGNMENT &&
                   a->call.target_stage ==
                       GSM_MO_CALL_TARGET_STAGE_COMPLETE &&
                   a->call.answer_hold) {
            /* Held uplink on the promoted bearer: the stored cookie binds
             * the event exactly like the completing path (post-promotion
             * events carry the promoted generation, so the pre-promotion
             * event check above no longer applies). */
            if (!gsm_mo_call_prepare_target_held_uplink(
                    &a->call, e->ul.l2, &a->call.target, &r)) {
                return 0;
            }
        } else if (!gsm_mo_call_prepare(&a->call, e->ul.l2, &r)) {
            return 0;
        }
        fn = e->ul.meta.block_fn;
        if (r.supervisory) {
            /* RR poll during the post-Channel-Release DISC window is a pure
             * supervisory acknowledgement: no queue/source allocation. */
            return gsm_mo_call_commit(&a->call, &r);
        }
        if (r.outbound_valid) {
            /* RR responses keep their received bearer and commit only on
             * delivery, both while answer is held and while CC waits for
             * CONNECT ACK. A late RR must never become a CONNECT marker. */
            uint8_t kind = gsm_mo_call_result_is_link_ack(&a->call, &r) ?
                               (traffic ? PENDING_FACCH_RR_ACK :
                                          PENDING_SDCCH_RR_ACK) :
                           (r.delivery == GSM_MO_CALL_DELIVERY_RELEASE) ? (traffic ? PENDING_FACCH_RELEASE : PENDING_SDCCH_RELEASE) :
                           (r.delivery == GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE) ? (traffic ? PENDING_FACCH_CHANNEL_RELEASE : PENDING_SDCCH_CHANNEL_RELEASE) :
                           (r.delivery == GSM_MO_CALL_DELIVERY_UA) ? (traffic ? PENDING_FACCH_UA : PENDING_SDCCH_NETWORK_UA) :
                           (r.delivery == GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT) ? (traffic ? PENDING_FACCH_NETWORK_DISCONNECT : PENDING_SDCCH_NETWORK_DISCONNECT) :
                           (r.delivery == GSM_MO_CALL_DELIVERY_NETWORK_RELEASE_COMPLETE) ? (traffic ? PENDING_FACCH_NETWORK_RELEASE_COMPLETE : PENDING_SDCCH_NETWORK_RELEASE_COMPLETE) :
                           (r.delivery == GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE) ? (traffic ? PENDING_FACCH_NETWORK_CHANNEL_RELEASE : PENDING_SDCCH_NETWORK_CHANNEL_RELEASE) :
                           (r.delivery == GSM_MO_CALL_DELIVERY_RR_ACK) ? PENDING_FACCH_OTHER :
                           (r.after == GSM_MO_CALL_ACTIVE) ? PENDING_FACCH_CONNECT_RR :
                           (r.after == GSM_MO_CALL_WAIT_SETUP) ? PENDING_SDCCH_RR_ACK :
                           (r.after == GSM_MO_CALL_WAIT_PROCEEDING_ACK) ? PENDING_SDCCH_PROCEEDING :
                           (r.after == GSM_MO_CALL_WAIT_ALERTING_DWELL) ? PENDING_SDCCH_ALERTING :
                           (r.after == GSM_MO_CALL_WAIT_CONNECT_ACK) ? PENDING_FACCH_CONNECT : PENDING_FACCH_OTHER;
            uint8_t prov = (kind == PENDING_FACCH_RELEASE ||
                            kind == PENDING_SDCCH_RELEASE) ? TX_PROV_RELEASE :
                           (kind == PENDING_FACCH_CHANNEL_RELEASE ||
                            kind == PENDING_SDCCH_CHANNEL_RELEASE) ? TX_PROV_CHANNEL_RELEASE :
                           (kind == PENDING_FACCH_UA) ? TX_PROV_UA :
                           (kind == PENDING_FACCH_NETWORK_DISCONNECT || kind == PENDING_SDCCH_NETWORK_DISCONNECT) ? TX_PROV_NETWORK_DISCONNECT :
                           (kind == PENDING_FACCH_NETWORK_RELEASE_COMPLETE || kind == PENDING_SDCCH_NETWORK_RELEASE_COMPLETE) ? TX_PROV_NETWORK_RELEASE_COMPLETE :
                           (kind == PENDING_FACCH_NETWORK_CHANNEL_RELEASE || kind == PENDING_SDCCH_NETWORK_CHANNEL_RELEASE) ? TX_PROV_NETWORK_CHANNEL_RELEASE :
                           (kind == PENDING_SDCCH_NETWORK_UA) ? TX_PROV_UA :
                           (kind == PENDING_FACCH_CONNECT_RR) ? TX_PROV_CONNECT_RR :
                           (kind == PENDING_SDCCH_RR_ACK ||
                            kind == PENDING_FACCH_RR_ACK) ? TX_PROV_RR_ACK :
                           (kind == PENDING_SDCCH_PROCEEDING) ? TX_PROV_PROCEEDING :
                           (kind == PENDING_SDCCH_ALERTING) ? TX_PROV_ALERTING : TX_PROV_CONNECT;
            int queued;
            if (r.target_action == GSM_MO_CALL_TARGET_ACTION_ASSIGNMENT_COMPLETE && !gsm_mo_call_p1_target_promote_physical(a, &target)) return 0;
            if (traffic || kind == PENDING_FACCH_CONNECT ||
                kind == PENDING_FACCH_RELEASE ||
                kind == PENDING_FACCH_CHANNEL_RELEASE ||
                kind == PENDING_FACCH_UA ||
                kind == PENDING_FACCH_NETWORK_DISCONNECT ||
                kind == PENDING_FACCH_NETWORK_RELEASE_COMPLETE ||
                kind == PENDING_FACCH_NETWORK_CHANNEL_RELEASE ||
                kind == PENDING_FACCH_CONNECT_RR) {
                queued = queue_facch(a, r.outbound, fn, kind, prov);
            } else {
                uint32_t d = 0u;
                queued = gsm_ua_next_sdcch8_block(fn, &d) &&
                         queue_sdcch(a, r.outbound, d, kind, prov);
            }
            if (!queued) {
                /* Preserve the prepared response and its physical anchor;
                 * queue backpressure is retryable and must not consume the
                 * pure FSM sequence number. */
                a->retry_result = r;
                a->retry_kind = kind;
                a->retry_provenance = prov;
                a->retry_uplink_fn = fn;
                a->retry_valid = 1u;
                return 0;
            }
            if (r.target_action == GSM_MO_CALL_TARGET_ACTION_ASSIGNMENT_COMPLETE && !gsm_mo_call_p1_target_promote(a, &r, &target)) return 0;
            /* The RR acknowledgement commits only on its physical
             * delivery (stored result, like the cipher RR): the bearer
             * admission it may carry must not land twice, and a repost
             * meanwhile simply prepares a fresh acknowledgement. */
            if (kind == PENDING_SDCCH_RR_ACK ||
                kind == PENDING_FACCH_RR_ACK) {
                a->rr_result = r;
                a->rr_result_pending = 1u;
            } else if (kind == PENDING_FACCH_RELEASE ||
                       kind == PENDING_SDCCH_RELEASE ||
                       kind == PENDING_FACCH_CHANNEL_RELEASE ||
                       kind == PENDING_SDCCH_CHANNEL_RELEASE ||
                       kind == PENDING_FACCH_UA ||
                       kind == PENDING_SDCCH_NETWORK_UA ||
                       kind == PENDING_FACCH_NETWORK_DISCONNECT ||
                       kind == PENDING_SDCCH_NETWORK_DISCONNECT ||
                       kind == PENDING_FACCH_NETWORK_RELEASE_COMPLETE ||
                       kind == PENDING_SDCCH_NETWORK_RELEASE_COMPLETE ||
                       kind == PENDING_FACCH_NETWORK_CHANNEL_RELEASE ||
                       kind == PENDING_SDCCH_NETWORK_CHANNEL_RELEASE) {
                /* A RELEASE delivery is the handset-driven leg
                 * (network-initiated teardown uses the NETWORK_*
                 * deliveries below), on either bearer twin. */
                if ((kind == PENDING_FACCH_RELEASE ||
                     kind == PENDING_SDCCH_RELEASE) &&
                    r.delivery == GSM_MO_CALL_DELIVERY_RELEASE)
                    a->link_clear_remote = 1u;
                teardown_result_store(a, kind, &r);
                if (kind == PENDING_FACCH_NETWORK_RELEASE_COMPLETE ||
                    kind == PENDING_SDCCH_NETWORK_RELEASE_COMPLETE)
                    a->network_channel_anchor_fn = fn;
                if (!gsm_mo_call_commit(&a->call, &r))
                    return 0;
                tl_after(r.after);
            } else if (kind == PENDING_FACCH_CONNECT_RR) {
                a->connect_ack_result = r;
                a->connect_ack_result_pending = 1u;
                a->connect_rr_result_pending = 1u;
                a->connect_ack_seen = 1u;
                /* The CONNECT ACK uplink is a validated LAPDm I-frame here
                 * (prepare admitted it); its N(R) is the phone's receive
                 * frontier. */
                a->connect_ack_nr = (uint8_t)((e->ul.l2[1] >> 5) & 7u);
            } else if (!gsm_mo_call_commit(&a->call, &r)) {
                return 0;
            } else if (r.delivery != GSM_MO_CALL_DELIVERY_RR_ACK) {
                /* Steady-state RR acks are not state transitions: keep the
                 * timeline free of repeat "connect" notes. */
                tl_after(r.after);
            }
            if (kind == PENDING_FACCH_CONNECT) {
                a->connect_ack_result_pending=0u;
                a->connect_delivered=0u;
            }
        } else if (r.after == GSM_MO_CALL_ACTIVE) {
            a->connect_ack_result = r; a->connect_ack_result_pending=1u;
            a->connect_ack_seen=1u; maybe_active(a);
        } else if (!r.outbound_valid &&
                   r.after == GSM_MO_CALL_WAIT_PROCEEDING_ACK &&
                   r.after == r.before &&
                   a->call.answer_hold) {
            /* Held PROCEEDING absorb (MANUAL policy): the RR acknowledgement
             * is consumed with no ALERTING queued; ALERTING waits for
             * explicit remote-progress admission. */
            if (!gsm_mo_call_commit(&a->call, &r))
                return 0;
        }
        a->sacch_anchor_block_fn=fn; a->sacch_anchor_source_seq=e->ul.meta.source_seq;
        maybe_sacch(a); return 1;
    case COBBA_RF_P1_UA:
        if (!assignment_match(a,e) || !a->sabm_seen || e->block_fn >= GSM_UA_FN_MODULUS) return 0;
        if (a->traffic_assigned) {
            uint32_t first_expected;
            int first_anchor_ok;
            if (a->call.target_stage == GSM_MO_CALL_TARGET_STAGE_NONE) {
                /* Plain rotation: no cookie, so join the BTS UA marker
                 * against the latched SABM anchor only.  The link was
                 * already admitted at SABM; this only records the
                 * completed UA exchange for the native replay below. */
                if (!a->traffic_sabm_seen || a->traffic_bts_ua_seen ||
                    !cobba_rf_facch_dl_candidate ||
                    !cobba_rf_facch_dl_candidate(a->traffic_sabm_block_fn, 0, &expected) ||
                    e->block_fn != expected)
                    return 0;
                a->traffic_bts_ua_seen=1u; a->traffic_bts_ua_block_fn=e->block_fn;
                (void)native_replay_pending(a, 1);
                return 1;
            }
            if (!a->traffic_sabm_seen || a->traffic_bts_ua_seen ||
                !gsm_mo_call_p1_target_from_event(e, &target) || !gsm_mo_call_target_matches(&a->call, &target) ||
                !cobba_rf_facch_dl_candidate || !cobba_rf_facch_dl_candidate(a->traffic_sabm_block_fn,0,&expected))
                return 0;
            /* Double-SABM wedge: a retry rebinds the live anchor past a BTS
             * UA already queued against the original SABM.  Accept the UA
             * for either anchor; single-SABM flows never set the retry
             * latch, so their check is unchanged. */
            first_anchor_ok = a->traffic_sabm_retry_seen &&
                cobba_rf_facch_dl_candidate(a->traffic_sabm_first_block_fn, 0, &first_expected) &&
                e->block_fn == first_expected;
            if (e->block_fn != expected && !first_anchor_ok) return 0;
            a->traffic_bts_ua_seen=1u; a->traffic_bts_ua_block_fn=e->block_fn;
            (void)native_replay_pending(a, 1);
            traffic_link_progress(a); return 1;
        }
        if (a->bts_ua_seen || !gsm_ua_next_sdcch8_block(a->sabm_block_fn,&expected) || e->block_fn != expected) return 0;
        a->bts_ua_seen=1u; a->bts_ua_block_fn=e->block_fn;
        (void)native_replay_pending(a, 0);
        initial_link_progress(a); return 1;
    case COBBA_RF_P1_FACCH_DL:
        if (!assignment_match(a,e) || !a->pending.pending || a->pending.kind < PENDING_FACCH_CONNECT ||
            e->delivery_fn != a->pending.delivery_fn || e->block_fn != a->pending.block_fn ||
            e->ul.meta.source_seq != a->pending.source_sequence || memcmp(e->ul.l2,a->pending.l2,sizeof a->pending.l2)) return 0;
        if (a->pending.kind == PENDING_FACCH_CONNECT) {
            a->connect_delivered=1u; a->traffic_svc_after_connect=0u;
            memset(&a->pending,0,sizeof a->pending);
            if (cobba_rf_codec_frame_ledger) { GsmBtsCodecFrame c; memset(&c,0,sizeof c);
                CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(a->rf);
                cobba_rf_codec_frame_ledger(&cobba_owner2, &c); a->codec_frame_floor=c.seq; }
            maybe_active(a);
        } else if (a->pending.kind == PENDING_FACCH_CONNECT_RR) {
            /* This is the transmitted RR/F response to handset CONNECT ACK. */
            a->connect_rr_delivered = 1u;
            a->connect_rr_result_pending = 0u;
            memset(&a->pending, 0, sizeof a->pending);
            maybe_active(a);
        } else if (a->pending.kind == PENDING_FACCH_RR_ACK) {
            /* Held ASSIGNMENT-COMPLETE acknowledgement: the stored RR
             * commits the bearer admission (same-timeslot rebase) exactly
             * like the SDCCH RR path.  A superseded acknowledgement (a
             * newer result has since committed) fails closed here and
             * leaves the newer state untouched. */
            memset(&a->pending, 0, sizeof a->pending);
            if (!a->rr_result_pending ||
                !gsm_mo_call_commit(&a->call, &a->rr_result))
                return 0;
            a->rr_result_pending = 0u;
            tl_after(a->call.state);
        } else {
            const uint8_t kind = a->pending.kind;
            const uint64_t source = a->pending.source_sequence;
            const uint32_t anchor =
                (kind == PENDING_FACCH_NETWORK_RELEASE_COMPLETE &&
                 a->network_channel_anchor_fn < GSM_UA_FN_MODULUS) ?
                    a->network_channel_anchor_fn : a->pending.block_fn;
            if ((kind == PENDING_FACCH_CHANNEL_RELEASE ||
                 (a->proactive_dup_close &&
                  kind == PENDING_FACCH_NETWORK_CHANNEL_RELEASE)) &&
                source == a->channel_release_dup_source &&
                a->channel_release_dup_source != 0u) {
                /* Duplicate delivery: FMM already advanced on the first
                 * copy.  Proactively close with a UA (handset left
                 * without a DISC).  Network-leg form is internet-owned
                 * only (proactive_dup_close; 5110 four-leg gate). */
                GsmMoCallResult uar;
                uint32_t dup_anchor = a->pending.block_fn;
                memset(&a->pending, 0, sizeof a->pending);
                if (!gsm_mo_call_prepare_proactive_ua(&a->call, &uar))
                    return 0;
                if (!queue_facch(a, uar.outbound, dup_anchor,
                                 PENDING_FACCH_UA, TX_PROV_UA)) {
                    a->retry_result = uar;
                    a->retry_kind = PENDING_FACCH_UA;
                    a->retry_provenance = TX_PROV_UA;
                    a->retry_uplink_fn = dup_anchor;
                    a->retry_valid = 1u;
                    return 0;
                }
                teardown_result_store(a, PENDING_FACCH_UA, &uar);
                if (!gsm_mo_call_commit(&a->call, &uar))
                    return 0;
                tl_after(uar.after);
                return 1;
            }
            if (kind == PENDING_FACCH_CHANNEL_RELEASE && !gsm_mo_call_rf_can_admit_channel_release(a, e, source)) return 0;
            if (kind != PENDING_FACCH_OTHER && !teardown_delivery(a, kind, source)) return 0;
            if (kind == PENDING_FACCH_CHANNEL_RELEASE && !gsm_mo_call_rf_admit_channel_release(a, e, source)) return 0;
            uint8_t dup_l2[GSM_MO_CALL_FRAME_BYTES];
            uint32_t dup_block = a->pending.block_fn;
            memcpy(dup_l2, a->pending.l2, sizeof dup_l2);
            memset(&a->pending, 0, sizeof a->pending);
            if (kind == PENDING_FACCH_CHANNEL_RELEASE ||
                kind == PENDING_FACCH_NETWORK_CHANNEL_RELEASE) {
                /* Chain the proactive duplicate (same N(S)) for a handset
                 * whose DSP missed the first copy while exiting voice —
                 * or which deactivated on the first copy without a DISC
                 * (the network-leg form: after Channel Release the MS
                 * simply leaves the channel, and only the duplicate's
                 * delivery can close the DISC wait).  Best effort: on
                 * queue backpressure the exchange falls back to today's
                 * single copy. */
                if (queue_facch(a, dup_l2, dup_block,
                                kind, kind == PENDING_FACCH_CHANNEL_RELEASE
                                    ? TX_PROV_CHANNEL_RELEASE
                                    : TX_PROV_NETWORK_CHANNEL_RELEASE))
                    a->channel_release_dup_source = a->pending.source_sequence;
                else
                    a->channel_release_dup_source = 0u;
            }
            if (kind == PENDING_FACCH_NETWORK_RELEASE_COMPLETE) {
                GsmMoCallResult nr;
                if (!gsm_mo_call_prepare_network_channel_release(&a->call, &nr))
                    return 0;
                if (!queue_facch(a, nr.outbound, anchor,
                                 PENDING_FACCH_NETWORK_CHANNEL_RELEASE,
                                 TX_PROV_NETWORK_CHANNEL_RELEASE)) {
                    a->retry_result = nr;
                    a->retry_kind = PENDING_FACCH_NETWORK_CHANNEL_RELEASE;
                    a->retry_provenance = TX_PROV_NETWORK_CHANNEL_RELEASE;
                    a->retry_uplink_fn = anchor;
                    a->retry_valid = 1u;
                    return 0;
                }
                teardown_result_store(a, PENDING_FACCH_NETWORK_CHANNEL_RELEASE,
                                      &nr);
                if (!gsm_mo_call_commit(&a->call, &nr))
                    return 0;
            }
        }
        return 1;
    case COBBA_RF_P1_TRAFFIC_SVC:
        if (!e->valid || !a->traffic_assigned || !a->connect_delivered ||
            !assignment_match(a,e)) return 0;
        ++a->traffic_svc_after_connect; observe_codec(a); return 1;
    case COBBA_RF_P1_SACCH_DL:
        return a->traffic_assigned && assignment_match(a,e) && e->ul.l2[0] == 0 &&
               e->ul.l2[1] == 0 && e->ul.l2[2] == 3;
    default: return 0;
    }
}

void gsm_mo_call_p1_init(GsmMoCallP1Adapter *a, unsigned dwell)
{
    if (!a) return;
    { CobbaRfState *keep_rf = a->rf; memset(a,0,sizeof *a); a->rf = keep_rf; }
    gsm_mo_call_init(&a->call);
    a->alert_dwell_frames = (uint16_t)(dwell > 65535u ? 65535u : dwell);
}

int gsm_mo_call_p1_configure_called_number(GsmMoCallP1Adapter *a,
                                           const char *digits)
{
    size_t n, i;
    if (!a || !digits)
        return 0;
    n = strlen(digits);
    if (!n || n > 20u)
        return 0;
    for (i = 0u; i < n; ++i)
        if (digits[i] < '0' || digits[i] > '9')
            return 0;
    if (!gsm_mo_call_configure_called_number(&a->call, digits))
        return 0;
    memcpy(a->expected_called_number, digits, n + 1u);
    return 1;
}

int gsm_mo_call_p1_arm(GsmMoCallP1Adapter *a)
{
    if (!a || a->armed || !cobba_rf_p1_stream_baseline) return 0;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_p1_stream_baseline(&cobba_owner); a->armed=1u; return 1;
}

int gsm_mo_call_p1_service_native(GsmMoCallP1Adapter *a,
                                  const NativeD2mReport *r)
{
    GsmMoPendingNativeUa *slot;
    int traffic;
    if (!a || !r || !a->armed || !r->sequence || r->sequence <= a->native_last_sequence)
        return 0;
    /* Consume the external observer cursor exactly once, even for malformed
     * or stale reports.  A later internal replay never revisits this cursor. */
    a->native_last_sequence=r->sequence;
    if (r->body[0] == 0x80u)
        traffic = 0;
    else if (r->body[0] == 0xB0u)
        traffic = 1;
    else
        return 0;
    /* A report with a complete self-description is the only kind eligible
     * for retention.  Tuple equality against the frozen assignment is
     * deferred until that assignment is actually present. */
    if (!native_report_plausible(r, traffic) || (!traffic && a->traffic_assigned))
        return 0;
    slot = native_pending_slot(a, traffic);
    if (!slot)
        return 0;
    if (traffic ? a->traffic_native_ua_seen : a->native_ua_seen)
        return 0;
    if (slot->pending)
        return 0; /* one immutable candidate per phase */

    if ((traffic && a->traffic_assigned && a->traffic_sabm_seen &&
         a->traffic_bts_ua_seen) ||
        (!traffic && a->assigned && !a->traffic_assigned && a->sabm_seen &&
         a->bts_ua_seen)) {
        if (!native_body_valid(a, r, traffic))
            return 0;
        if (traffic) {
            a->traffic_native_ua_seen=1u; a->traffic_native_ua_fn=r->fn;
            memcpy(a->traffic_native_ua_l2,r->body+10u,GSM_MO_CALL_FRAME_BYTES);
        } else {
            a->native_ua_seen=1u; a->native_ua_fn=r->fn;
            memcpy(a->native_ua_l2,r->body+10u,GSM_MO_CALL_FRAME_BYTES);
        }
        return 1;
    }

    /* Native D2M is drained before P1 in the production harness.  Retain the
     * whole report, not a reconstructed subset, so replay can revalidate the
     * exact tuple, frame number, body and UA bytes after P1 catches up. */
    slot->report = *r;
    slot->pending = 1u;
    native_pending_sync_flag(a, traffic);
    return 1;
}

int gsm_mo_call_p1_service_from_native(GsmMoCallP1Adapter *a,
                                       const NativeD2mReport *r)
{ return gsm_mo_call_p1_service_native(a,r); }

int gsm_mo_call_p1_start_network_clear(GsmMoCallP1Adapter *a,
                                       uint32_t uplink_fn)
{
    GsmMoCallResult r;
    if (!a || !a->armed || a->pending.pending || a->retry_valid ||
        uplink_fn >= GSM_UA_FN_MODULUS)
        return 0;
    if (a->call.state == GSM_MO_CALL_ACTIVE && a->active) {
        if (!gsm_mo_call_prepare_network_disconnect(&a->call, &r))
            return 0;
        if (!queue_facch(a, r.outbound, uplink_fn,
                         PENDING_FACCH_NETWORK_DISCONNECT,
                         TX_PROV_NETWORK_DISCONNECT)) {
            a->retry_result = r;
            a->retry_kind = PENDING_FACCH_NETWORK_DISCONNECT;
            a->retry_provenance = TX_PROV_NETWORK_DISCONNECT;
            a->retry_uplink_fn = uplink_fn;
            a->retry_valid = 1u;
            return 0;
        }
        teardown_result_store(a, PENDING_FACCH_NETWORK_DISCONNECT, &r);
        if (!gsm_mo_call_commit(&a->call, &r))
            return 0;
        tl_after(r.after);
        a->link_clear_local = 1u;
        return 1;
    }
    /* Pre-answer clearing: the same DISCONNECT, queued on whichever
     * bearer is up — FACCH once the traffic link exists, SDCCH while
     * setup still runs there.  A queue rejection preserves everything
     * for the next boundary, exactly like the ACTIVE path. */
    if (!gsm_mo_call_prepare_network_disconnect_early(&a->call, &r))
        return 0;
    if (a->traffic_assigned) {
        if (!queue_facch(a, r.outbound, uplink_fn,
                         PENDING_FACCH_NETWORK_DISCONNECT,
                         TX_PROV_NETWORK_DISCONNECT)) {
            a->retry_result = r;
            a->retry_kind = PENDING_FACCH_NETWORK_DISCONNECT;
            a->retry_provenance = TX_PROV_NETWORK_DISCONNECT;
            a->retry_uplink_fn = uplink_fn;
            a->retry_valid = 1u;
            return 0;
        }
        teardown_result_store(a, PENDING_FACCH_NETWORK_DISCONNECT, &r);
    } else {
        uint32_t d;
        if (!gsm_ua_next_sdcch8_block(uplink_fn, &d) ||
            !queue_sdcch(a, r.outbound, d,
                         PENDING_SDCCH_NETWORK_DISCONNECT,
                         TX_PROV_NETWORK_DISCONNECT)) {
            a->retry_result = r;
            a->retry_kind = PENDING_SDCCH_NETWORK_DISCONNECT;
            a->retry_provenance = TX_PROV_NETWORK_DISCONNECT;
            a->retry_uplink_fn = uplink_fn;
            a->retry_valid = 1u;
            return 0;
        }
        a->network_channel_anchor_fn = uplink_fn;
        teardown_result_store(a, PENDING_SDCCH_NETWORK_DISCONNECT, &r);
    }
    if (!gsm_mo_call_commit(&a->call, &r))
        return 0;
    tl_after(r.after);
    a->link_clear_local = 1u;
    return 1;
}

int gsm_mo_call_p1_start_network_channel_release(GsmMoCallP1Adapter *a,
                                                 uint32_t uplink_fn)
{
    GsmMoCallResult r;
    if (!a || !a->armed || !a->active || a->call.state != GSM_MO_CALL_ACTIVE ||
        a->pending.pending || a->retry_valid ||
        uplink_fn >= GSM_UA_FN_MODULUS ||
        !gsm_mo_call_prepare_network_channel_release_from_active(&a->call,
                                                                 &r))
        return 0;
    if (!queue_facch(a, r.outbound, uplink_fn,
                     PENDING_FACCH_NETWORK_CHANNEL_RELEASE,
                     TX_PROV_NETWORK_CHANNEL_RELEASE)) {
        a->retry_result = r;
        a->retry_kind = PENDING_FACCH_NETWORK_CHANNEL_RELEASE;
        a->retry_provenance = TX_PROV_NETWORK_CHANNEL_RELEASE;
        a->retry_uplink_fn = uplink_fn;
        a->retry_valid = 1u;
        return 0;
    }
    teardown_result_store(a, PENDING_FACCH_NETWORK_CHANNEL_RELEASE, &r);
    if (!gsm_mo_call_commit(&a->call, &r))
        return 0;
    tl_after(r.after);
    a->link_clear_local = 1u;
    return 1;
}

/* Timeout actions use the normal transport and exact delivery tokens. A
 * refused queue leaves the pure call untouched; lifecycle retries at the
 * next owner boundary and bounds persistent admission failure separately. */
int gsm_mo_call_p1_queue_timeout(GsmMoCallP1Adapter *a, GsmCallTimeout t)
{
    GsmMoCallResult r;
    uint32_t fn, down;
    uint8_t kind, provenance;
    int traffic;
    if (!a || !a->rf || a->retry_valid ||
        a->rf->radio.acquisition.rpf <= 0 ||
        !gsm_mo_call_prepare_timeout(&a->call, t, &r)) return 0;
    fn = (uint32_t)(((a->rf->bts.clock.qs + a->rf->bts_phase_qs) /
          (unsigned)a->rf->radio.acquisition.rpf) % GSM_UA_FN_MODULUS);
    traffic = a->traffic_assigned;
    kind = r.delivery == GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT
        ? (traffic ? PENDING_FACCH_NETWORK_DISCONNECT : PENDING_SDCCH_NETWORK_DISCONNECT)
        : r.delivery == GSM_MO_CALL_DELIVERY_RELEASE
        ? (traffic ? PENDING_FACCH_RELEASE : PENDING_SDCCH_RELEASE)
        : (traffic ? PENDING_FACCH_NETWORK_CHANNEL_RELEASE : PENDING_SDCCH_NETWORK_CHANNEL_RELEASE);
    provenance = r.delivery == GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT
        ? TX_PROV_NETWORK_DISCONNECT : r.delivery == GSM_MO_CALL_DELIVERY_RELEASE
        ? TX_PROV_RELEASE : TX_PROV_NETWORK_CHANNEL_RELEASE;
    if (traffic) {
        if (!queue_facch(a, r.outbound, fn, kind, provenance)) return 0;
    } else if (!gsm_ua_next_sdcch8_block_after(fn, &down) ||
               !queue_sdcch(a, r.outbound, down, kind, provenance)) return 0;
    a->connect_ack_result_pending = a->connect_rr_result_pending = 0u;
    a->release_result_pending = a->network_disconnect_result_pending = 0u;
    a->network_release_complete_result_pending = 0u;
    teardown_result_store(a, kind, &r);
    if (!gsm_mo_call_commit_timeout(&a->call, t, &r)) return 0;
    if (t == GSM_CALL_TIMEOUT_CONNECT) a->link_clear_local = 1u;
    a->network_channel_anchor_fn = fn;
    tl_after(r.after);
    return 1;
}

/* Backend answer policy: hold or release the automatic network CONNECT.
 * The hold is set before assignment completes (typically at call start
 * under a MANUAL policy) and released when the service answers with the
 * remote endpoint's real progress.  Emitting the held CONNECT takes an
 * explicit FACCH anchor like the other network-originated frames. */
int gsm_mo_call_p1_set_answer_hold(GsmMoCallP1Adapter *a, int on)
{
    if (!a)
        return 0;
    a->call.answer_hold = on ? 1u : 0u;
    return 1;
}

/* Emit the withheld network ALERTING after remote-progress admission
 * (MANUAL backend policy).  The service, not the local timer, decides
 * when the remote endpoint rings.  The hold stays set: it still guards
 * the later CONNECT, so a failed queue is simply retried. */
int gsm_mo_call_p1_emit_held_alerting(GsmMoCallP1Adapter *a,
                                      uint32_t uplink_fn)
{
    GsmMoCallResult r;
    uint32_t d = 0u;

    if (!a || !a->armed ||
        uplink_fn >= GSM_UA_FN_MODULUS ||
        !gsm_mo_call_prepare_held_alerting(&a->call, &r))
        return 0;
    if (!gsm_ua_next_sdcch8_block(uplink_fn, &d) ||
        !queue_sdcch(a, r.outbound, d, PENDING_SDCCH_ALERTING,
                     TX_PROV_ALERTING)) {
        a->retry_result = r;
        a->retry_kind = PENDING_SDCCH_ALERTING;
        a->retry_provenance = TX_PROV_ALERTING;
        a->retry_uplink_fn = uplink_fn;
        a->retry_valid = 1u;
        return 0;
    }
    if (!gsm_mo_call_commit(&a->call, &r))
        return 0;
    return 1;
}

/* True once the admitted remote ringing has left the adapter: the held
 * ALERTING is queued, delivered, or armed for transport retry. */
int gsm_mo_call_p1_alerting_release_in_flight(const GsmMoCallP1Adapter *a)
{
    if (!a)
        return 0;
    if (a->alerting_delivered)
        return 1;
    if (a->pending.pending && a->pending.kind == PENDING_SDCCH_ALERTING)
        return 1;
    if (a->retry_valid && a->retry_kind == PENDING_SDCCH_ALERTING)
        return 1;
    return 0;
}

/* True once the service's remote answer has left the adapter: the held
 * CONNECT is queued, delivered, or armed for transport retry.  Lets the
 * service treat a repeated answer as released instead of queueing a
 * second CONNECT. */
int gsm_mo_call_p1_connect_release_in_flight(const GsmMoCallP1Adapter *a)
{
    if (!a)
        return 0;
    if (a->connect_delivered)
        return 1;
    if (a->pending.pending && a->pending.kind == PENDING_FACCH_CONNECT)
        return 1;
    if (a->retry_valid && a->retry_kind == PENDING_FACCH_CONNECT)
        return 1;
    return 0;
}

int gsm_mo_call_p1_emit_held_connect(GsmMoCallP1Adapter *a,
                                     uint32_t uplink_fn)
{
    GsmMoCallResult r;

    /* Complete an earlier LAPDm reply before preparing CONNECT. Arming a
     * retry behind its pending RR would block that RR's delivery intake
     * and preserve a result prepared before its bearer admission commits. */
    if (!a || !a->armed || a->pending.pending || a->retry_valid ||
        a->rr_result_pending ||
        uplink_fn >= GSM_UA_FN_MODULUS ||
        !gsm_mo_call_prepare_held_connect(&a->call, &r))
        return 0;
    if (!queue_facch(a, r.outbound, uplink_fn, PENDING_FACCH_CONNECT,
                     TX_PROV_CONNECT)) {
        a->retry_result = r;
        a->retry_kind = PENDING_FACCH_CONNECT;
        a->retry_provenance = TX_PROV_CONNECT;
        a->retry_uplink_fn = uplink_fn;
        a->retry_valid = 1u;
        return 0;
    }
    if (!gsm_mo_call_commit(&a->call, &r))
        return 0;
    tl_after(r.after);
    a->connect_ack_result_pending = 0u;
    a->connect_delivered = 0u;
    return 1;
}

static int service_housekeeping(GsmMoCallP1Adapter *a, unsigned flags) { int work = (flags & 1u) ? sdcch_delivery(a) : 0;
    if (flags & 2u) work += retry_response(a);
    if (flags & 4u) { work += gsm_mo_call_lifecycle_tick(a); maybe_active(a); observe_codec(a); maybe_sacch(a); }
    return work; }

int gsm_mo_call_p1_service_from_cobba(GsmMoCallP1Adapter *a, unsigned budget) {
    unsigned n, accepted=0u; CobbaRfP1Event e;
    if (!a || !a->armed || !cobba_rf_p1_stream_pop) return -1;
    (void)service_housekeeping(a, 1u); if (!budget) budget=1u;
    for (n=0; n<budget; ++n) { CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf); int rc=cobba_rf_p1_stream_pop(&cobba_owner, &e); if (rc<=0) break; accepted += (unsigned)(gsm_mo_call_p1_service_event(a,&e) != 0); (void)service_housekeeping(a, 1u); }
    (void)service_housekeeping(a, 4u); return (int)accepted; }

int gsm_mo_call_p1_service_tick(GsmMoCallP1Adapter *a) {
    if (!a || !a->armed) return 0;
    return service_housekeeping(a, 7u); }

const char *gsm_mo_call_p1_state_name(const GsmMoCallP1Adapter *a)
{ return a ? gsm_mo_call_state_name(a->call.state) : "invalid"; }
