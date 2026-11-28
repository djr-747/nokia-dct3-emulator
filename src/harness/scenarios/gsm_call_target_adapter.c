#include "harness/scenarios/gsm_call_adapter.h"
#include <string.h>

extern int cobba_rf_bts_rx_assignment_target_valid(
    const GsmBtsState *, const CobbaRadio *, const CobbaRfTxTargetStamp *,
    uint32_t) __attribute__((weak));
extern int cobba_rf_bts_rx_assignment_promote_target(CobbaRfOwner *o, const CobbaRfTxTargetStamp *, uint32_t) __attribute__((weak));
extern void cobba_rf_bts_rx_assignment_clear(CobbaRfOwner *o) __attribute__((weak));

int gsm_call_p1_assignment_evidence_valid(const GsmCallP1Evidence *e)
{
    return e && e->assignment_valid && e->assignment_generation &&
           e->config_valid && e->config_epoch &&
           e->arfcn_valid && e->bsic_valid && e->channel_type_valid &&
           e->tn_valid && e->subslot_valid && e->tsc_valid &&
           e->arfcn != 0u && e->arfcn <= 1023u && e->bsic < 64u &&
           e->tn < 8u && e->subslot < 8u && e->tsc < 8u;
}

void gsm_call_p1_assignment_store(GsmCallP1Adapter *a,
                                  const GsmCallP1Evidence *e)
{
    if (!a || !e)
        return;
    a->assignment_generation = e->assignment_generation;
    a->config_epoch = e->config_epoch;
    a->native_config_epoch = 0u;
    a->arfcn = e->arfcn;
    a->bsic = e->bsic;
    a->channel_type = e->channel_type;
    a->tn = e->tn;
    a->subslot = e->subslot;
    a->tsc = e->tsc;
    a->assigned = 1u;
    if (a->channel_type == 1u && a->subslot == 0u) {
        /* Start the dedicated-mode serving stream at assignment bind,
         * not just at connect: on a live network DL SACCH flows
         * immediately after channel assignment. */
        a->sacch_stream_on = 1u;
        a->sacch_anchor_block_fn = 0u;
        a->sacch_anchor_source_seq = 0u;
        a->sacch_last_filled_anchor = 0u;
    }
    a->assignment_valid = e->assignment_valid;
    a->config_valid = e->config_valid;
    a->native_config_valid = 0u;
    a->arfcn_valid = e->arfcn_valid;
    a->bsic_valid = e->bsic_valid;
    a->channel_type_valid = e->channel_type_valid;
    a->tn_valid = e->tn_valid;
    a->subslot_valid = e->subslot_valid;
    a->tsc_valid = e->tsc_valid;
}

void gsm_call_p1_assignment_retire(GsmCallP1Adapter *a)
{
    if (!a || !a->rf || a->mt_call.state != GSM_MT_CALL_RELEASED ||
        a->release_ua.pending || !a->rf->radio.rx_assignment.valid ||
        a->rf->radio.rx_assignment.generation != a->assignment_generation ||
        a->rf->radio.rx_assignment.config_epoch != a->config_epoch ||
        !cobba_rf_bts_rx_assignment_clear)
        return;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    /* Receiver retire only: the dedicated tune's lifecycle is BTS-owned
     * (retired at channel-release UA delivery in rf_facch_dl_publish_
     * complete), not the adapter's. */
    cobba_rf_bts_rx_assignment_clear(&cobba_owner);
}

/* Shared receiver-retire port for non-MT legs (MO call, SMS): same
 * fail-closed tuple match as the MT retire.  The caller guarantees the
 * call is RELEASED and no newer transaction can interleave (the retire
 * runs synchronously inside the release-UA delivery).  Takes the owning
 * port, not raw radio state (DEBT-COMPAT-003). */
void gsm_call_p1_receiver_retire(CobbaRfOwner *o,
                                 uint32_t assignment_generation,
                                 uint32_t config_epoch)
{
    if (!o || !o->radio || !o->radio->rx_assignment.valid ||
        o->radio->rx_assignment.generation != assignment_generation ||
        o->radio->rx_assignment.config_epoch != config_epoch ||
        !cobba_rf_bts_rx_assignment_clear)
        return;
    cobba_rf_bts_rx_assignment_clear(o);
}

int gsm_call_p1_target_matches(const GsmCallP1Adapter *a,
                                const GsmCallP1Evidence *e)
{
    const CobbaRfTxTargetStamp *c;
    if (!a || !e || !e->valid || !a->target_cookie.valid ||
        !e->assignment_valid || !e->config_valid || !e->arfcn_valid ||
        !e->bsic_valid || !e->channel_type_valid || !e->tn_valid ||
        !e->subslot_valid || !e->tsc_valid)
        return 0;
    c = &a->target_cookie;
    return e->target_generation == a->target_generation &&
           e->assignment_generation == c->serving_generation &&
           e->config_epoch == c->serving_config_epoch &&
           e->source_seq == c->source_seq &&
           e->transaction_seq == c->transaction_seq &&
           e->channel_type == c->channel_type && e->tn == c->tn &&
           e->subslot == c->subslot && e->tsc == c->tsc &&
           e->arfcn == c->arfcn && e->bsic == c->bsic;
}

int gsm_call_p1_target_pending(const GsmCallP1Adapter *a)
{
    return a && a->rf && a->target_cookie.valid &&
           a->mt_call.state == GSM_MT_CALL_WAIT_ASSIGNMENT &&
           cobba_rf_bts_rx_assignment_target_valid &&
           cobba_rf_bts_rx_assignment_target_valid(
               &a->rf->bts, &a->rf->radio, &a->target_cookie,
               a->target_generation);
}

int gsm_call_p1_target_admit(GsmCallP1Adapter *a,
                             const GsmCallP1Evidence *e)
{
    CobbaRfTxTargetStamp c;
    if (!a || !a->rf || !e || !e->valid || !e->target_generation ||
        !e->assignment_valid || !e->config_valid || !e->arfcn_valid ||
        !e->bsic_valid || !e->channel_type_valid || !e->tn_valid ||
        !e->subslot_valid || !e->tsc_valid ||
        !e->source_seq || !e->transaction_seq || !a->assigned ||
        !a->setup_queued ||
        (a->call.stage != GSM_CALL_ALERTING &&
         !(a->call.stage == GSM_CALL_ACCEPT_WAIT &&
           a->mt_call.connect_before_assignment)) ||
        a->mt_call.state != GSM_MT_CALL_WAIT_ASSIGNMENT ||
        !a->mt_call.tch_valid || e->channel_type != 1u || e->subslot ||
        e->arfcn != a->mt_call.tch_arfcn || e->tn != a->mt_call.tch_tn ||
        e->tsc != a->mt_call.tch_tsc || e->bsic != a->bsic ||
        e->config_epoch != a->config_epoch ||
        e->assignment_generation != a->assignment_generation ||
        !cobba_rf_bts_rx_assignment_target_valid)
        return 0;
    memset(&c, 0, sizeof c);
    c.valid = 1u; c.channel_type = e->channel_type;
    c.tn = e->tn; c.subslot = e->subslot; c.tsc = e->tsc;
    c.bsic = e->bsic; c.arfcn = e->arfcn;
    c.logical_channel = (uint8_t)(0xc0u | e->tn);
    c.serving_generation = e->assignment_generation;
    c.serving_config_epoch = e->config_epoch;
    c.native_config_epoch = e->native_config_epoch;
    c.source_seq = e->source_seq; c.transaction_seq = e->transaction_seq;
    if (!cobba_rf_bts_rx_assignment_target_valid(
            &a->rf->bts, &a->rf->radio, &c, e->target_generation))
        return 0;
    a->target_cookie = c;
    a->target_generation = e->target_generation;
    return 1;
}

int gsm_call_p1_target_promote(GsmCallP1Adapter *a)
{
    if (!a) return 0;
    if (!a->target_cookie.valid)
        return 1; /* Existing already-promoted physical assignment path. */
    if (a->assignment_generation == a->target_generation)
        return 1;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    if (!a->rf || !a->bts_ua_seen || !a->mt_call.traffic_link_admitted ||
        !cobba_rf_bts_rx_assignment_promote_target ||
        !cobba_rf_bts_rx_assignment_promote_target(
            &cobba_owner,
            &a->target_cookie, a->target_generation))
        return 0;
    a->assignment_generation = a->target_generation;
    return 1;
}

int gsm_call_p1_from_event(const CobbaRfP1Event *event,
                               GsmCallP1Evidence *out)
{
    GsmCallP1EvidenceType type;

    if (!event || !out)
        return 0;
    switch (event->type) {
    case COBBA_RF_P1_PAGE: type = GSM_CALL_P1_EVIDENCE_PAGE; break;
    case COBBA_RF_P1_RACH: type = GSM_CALL_P1_EVIDENCE_RACH; break;
    case COBBA_RF_P1_AGCH: type = GSM_CALL_P1_EVIDENCE_AGCH; break;
    case COBBA_RF_P1_ASSIGNMENT:
        type = GSM_CALL_P1_EVIDENCE_ASSIGNMENT; break;
    case COBBA_RF_P1_UL_BLOCK: type = GSM_CALL_P1_EVIDENCE_UL; break;
    case COBBA_RF_P1_UA: type = GSM_CALL_P1_EVIDENCE_UA; break;
    case COBBA_RF_P1_FACCH_DL: type = GSM_CALL_P1_EVIDENCE_FACCH_DL; break;
    case COBBA_RF_P1_TRAFFIC_SVC:
        type = GSM_CALL_P1_EVIDENCE_TRAFFIC_SVC; break;
    case COBBA_RF_P1_SACCH_DL:
        type = GSM_CALL_P1_EVIDENCE_SACCH_DL; break;
    default: return 0;
    }
    memset(out, 0, sizeof *out);
    out->type = type;
    out->sequence = event->sequence;
    out->valid = event->valid;
    out->assignment_generation = event->assignment_generation;
    out->target_generation = event->target_generation;
    out->source_seq = event->source_seq;
    out->transaction_seq = event->transaction_seq;
    out->config_epoch = event->config_epoch;
    out->native_config_epoch = event->native_config_epoch;
    out->assignment_valid = event->assignment_valid;
    out->config_valid = event->config_valid;
    out->native_config_valid = event->native_config_valid;
    out->arfcn = event->arfcn;
    out->bsic = event->bsic;
    out->channel_type = event->channel_type;
    out->tn = event->tn;
    out->subslot = event->subslot;
    out->tsc = event->tsc;
    out->arfcn_valid = event->arfcn_valid;
    out->bsic_valid = event->bsic_valid;
    out->channel_type_valid = event->channel_type_valid;
    out->tn_valid = event->tn_valid;
    out->subslot_valid = event->subslot_valid;
    out->tsc_valid = event->tsc_valid;
    out->block_fn = event->block_fn;
    out->delivery_fn = event->delivery_fn;
    out->timing_qs = event->timing_qs;
    out->ul = event->ul;
    return 1;
}
