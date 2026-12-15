/* MT SMS owner: BTS-visible admission and genuine decoded RP outcomes. */
#include "harness/scenarios/gsm_live_peer_internal.h"
#include "harness/scenarios/gsm_live_peer_sms.h"
#include <string.h>

static int configured(const GsmLivePeer *peer)
{
    const GsmLivePeerSmsState *s=&peer->sms_link;
    const GsmLinkSmsPort *p=&peer->link_endpoint.sms;
    return peer->initialized && peer->ports.bts &&
        peer->ports.bts->link_port==&peer->link_endpoint &&
        gsm_link_endpoint_enabled(&peer->link_endpoint) && gsm_link_sms_port_enabled(p) &&
        s->read_monotonic && s->clock_epoch==p->machine_epoch;
}

static int sms_radio_idle(const GsmLivePeer *peer)
{
    if (!peer || !peer->initialized || !peer->ports.bts || !peer->ports.radio ||
        !peer->ports.bts_on || !*peer->ports.bts_on)
        return 0;

    const GsmBtsState *bts = peer->ports.bts;
    const GsmBtsLuAccept *lu = &bts->lu_accept;
    /* Both receivers use the BTS location-update proof and channel
     * ownership. Native registration can complete without the RF lock bit. */
    if (!bts->epoch || !lu->delivered || !lu->history_valid || !lu->seq ||
        !lu->source_seq || lu->cfg_epoch != bts->epoch ||
        (peer->config_epoch_floor && peer->config_epoch_floor != bts->epoch))
        return 0;

    return !peer->ports.radio->rx_assignment.valid && !bts->page.pending &&
        !bts->page.air_pending && !bts->agch.pending && !bts->agch.air_pending &&
        !bts->agch.assignment_pending && !bts->agch.staged_valid &&
        !bts->sdcch_dl.pub.pending && !bts->sdcch_dl.pub.air_pending &&
        !lu->pending && !lu->air_pending;
}

int gsm_live_peer_mt_sms_radio_ready(const GsmLivePeer *peer)
{
    return peer && peer->state == GSM_LIVE_PEER_READY &&
        peer->mo_owner == GSM_LIVE_PEER_MO_NONE &&
        !peer->link_mt_offer_pending && !peer->link_mt_adapter_wanted &&
        !peer->link_mt_release_wanted && !peer->link_mt_busy_out_wanted &&
        sms_radio_idle(peer);
}

int gsm_live_peer_i_loopback_safe_idle(const GsmLivePeer *peer)
{
    return peer && peer->ports.opaque_owner && sms_radio_idle(peer) &&
        peer->ports.bts->assignment_generation > peer->mo_sms.assignment_generation;
}

static int eligible(const GsmLivePeer *peer)
{
    return configured(peer) && !peer->sms_link.mt.active &&
        !peer->sms_link.terminal_count && gsm_live_peer_mt_sms_radio_ready(peer);
}

int gsm_live_peer_sms_attach(GsmLivePeer *peer, GsmLivePeerSmsReadMonotonic clock,
    void *ctx)
{
    uint64_t now;
    if (!peer || !peer->initialized || !clock || !clock(ctx,&now) ||
        peer->state!=GSM_LIVE_PEER_READY || peer->mo_owner!=GSM_LIVE_PEER_MO_NONE ||
        peer->sms_link.mo.routed || peer->sms_link.mt.active ||
        peer->sms_link.terminal_count || peer->sms_link.have_incoming ||
        !peer->ports.bts || peer->ports.bts->link_port!=&peer->link_endpoint ||
        !gsm_link_endpoint_enabled(&peer->link_endpoint) ||
        !gsm_link_sms_port_enabled(&peer->link_endpoint.sms)) return 0;
    peer->sms_link.read_monotonic=clock; peer->sms_link.clock_ctx=ctx;
    peer->sms_link.clock_epoch=peer->link_endpoint.sms.machine_epoch;
    gsm_live_peer_i_sms_mt_ready(peer);
    return 1;
}

void gsm_live_peer_i_sms_mt_ready(GsmLivePeer *peer)
{
    gsm_link_sms_set_mt_ready(&peer->link_endpoint.sms,eligible(peer));
}

static void record(GsmLinkSmsRecord *out, const GsmLinkSmsRecord *request,
    uint8_t kind, uint8_t cause)
{
    memset(out,0,sizeof *out); out->kind=kind; out->rp_cause=cause;
    out->machine_epoch=request->machine_epoch;
    memcpy(out->id,request->id,sizeof out->id);
    memcpy(out->attempt,request->attempt,sizeof out->attempt);
}

static int same_attempt(const GsmLinkSmsRecord *a, const GsmLinkSmsRecord *b)
{
    return a->machine_epoch==b->machine_epoch && !memcmp(a->id,b->id,sizeof a->id) &&
        !memcmp(a->attempt,b->attempt,sizeof a->attempt);
}

static int same_content(const GsmLinkSmsRecord *a, const GsmLinkSmsRecord *b)
{
    return a->tpdu_len==b->tpdu_len && a->tpdu_len<=sizeof a->tpdu &&
        !memcmp(a->tpdu,b->tpdu,a->tpdu_len);
}

static int terminal_pair(GsmLivePeer *peer, const GsmLinkSmsRecord *request,
    uint8_t outcome, uint8_t cause)
{
    GsmLivePeerSmsState *s=&peer->sms_link;
    if (s->terminal_count) return 0;
    record(&s->terminal[s->terminal_head],request,outcome,cause);
    record(&s->terminal[(s->terminal_head+1u)%2u],request,GSM_LINK_SMS_MT_AIR_DONE,0u);
    s->terminal_count=2u;
    gsm_live_peer_i_sms_flush(peer);
    return 1;
}

static int refuse(GsmLivePeer *peer, const GsmLinkSmsRecord *request,
    uint8_t outcome, uint8_t cause)
{
    if (!terminal_pair(peer,request,outcome,cause)) return 0;
    memset(&peer->sms_link.last_mt,0,sizeof peer->sms_link.last_mt);
    peer->sms_link.last_mt.request=*request;
    peer->sms_link.last_mt.active=1u;
    peer->sms_link.last_mt.outcome=outcome; peer->sms_link.last_mt.cause=cause;
    return 1;
}

int gsm_live_peer_i_sms_mt_incoming(GsmLivePeer *peer, const GsmLinkSmsRecord *r)
{
    GsmLivePeerSmsState *s=&peer->sms_link;
    GsmLinkSmsPort *p=&peer->link_endpoint.sms;
    uint64_t now;
    if (r->machine_epoch!=p->machine_epoch) { ++s->stale; return 1; }
    if (s->mt.active) {
        if (!same_attempt(r,&s->mt.request)) return 0; /* Single radio slot. */
        if (!same_content(r,&s->mt.request)) ++s->invalid;
        return 1; /* Duplicate never re-pages or refreshes the deadline. */
    }
    if (s->last_mt.active && same_attempt(r,&s->last_mt.request)) {
        if (!same_content(r,&s->last_mt.request)) { ++s->invalid; return 1; }
        return terminal_pair(peer,r,s->last_mt.outcome,s->last_mt.cause);
    }
    if (!eligible(peer) || !s->read_monotonic(s->clock_ctx,&now) || now>=r->deadline_mono_ms)
        return refuse(peer,r,GSM_LINK_SMS_MT_DEFERRED,0u);
    int rc=gsm_sms_mt_tpdu_validate(r->tpdu,r->tpdu_len);
    if (rc!=GSM_SMS_OK)
        return refuse(peer,r,GSM_LINK_SMS_MT_FAILED,rc==GSM_SMS_UNSUPPORTED ? 69u : 95u);
    GsmMtSmsConfig cfg={0}; cfg.smsc.digits=peer->smsc;
    cfg.rp_mr=++s->mt_reference;
    /* TI value 7 is reserved. Keep CP transaction allocation independent
     * of the full eight-bit RP reference, including its wrap to zero. */
    cfg.cp_ti=(uint8_t)(s->mt_reference%7u);
    memset(&s->mt,0,sizeof s->mt); s->mt.active=1u; s->mt.request=*r;
    if (!gsm_live_peer_request_mt_sms_tpdu(peer,&cfg,r->tpdu,r->tpdu_len)) {
        /* Construction, expiry or page admission failed. No new bearer was
         * admitted; restore the resting coordinator and report deferral. */
        memset(&s->mt,0,sizeof s->mt);
        if (peer->state==GSM_LIVE_PEER_FAILED) {
            peer->state=GSM_LIVE_PEER_READY;
            (void)gsm_live_peer_i_reset_mo_detectors(peer);
        }
        return refuse(peer,r,GSM_LINK_SMS_MT_DEFERRED,0u);
    }
    gsm_link_sms_set_mt_ready(p,0);
    return 1;
}

void gsm_live_peer_i_sms_mt_poll(GsmLivePeer *peer)
{
    GsmLivePeerSmsMt *m=&peer->sms_link.mt;
    GsmLinkSmsRecord r;
    uint8_t cause=0u, kind=0u;
    if (!m->active) return;
    if (!m->outcome_recorded) {
        if (gsm_mt_sms_handset_acked(&peer->mt_sms.sms)) kind=GSM_LINK_SMS_MT_HANDSET_ACKED;
        else if (gsm_mt_sms_handset_error(&peer->mt_sms.sms,&cause)) kind=GSM_LINK_SMS_MT_FAILED;
        else if (gsm_mt_sms_adapter_complete(&peer->mt_sms))
            kind=peer->mt_sms.payload_started ? GSM_LINK_SMS_MT_UNCERTAIN : GSM_LINK_SMS_MT_DEFERRED;
        if (!kind) return;
        record(&r,&m->request,kind,cause);
        if (!gsm_live_peer_i_sms_terminal(peer,&r)) return;
        m->outcome_recorded=1u; m->outcome=kind; m->cause=cause;
    }
    if (gsm_mt_sms_adapter_complete(&peer->mt_sms) && !m->air_done_recorded) {
        record(&r,&m->request,GSM_LINK_SMS_MT_AIR_DONE,0u);
        if (gsm_live_peer_i_sms_terminal(peer,&r)) m->air_done_recorded=1u;
    }
}

static int finish(GsmLivePeer *peer, int keep_access)
{
    GsmLivePeerSmsState *s=&peer->sms_link;
    GsmMtSmsAdapter *a=&peer->mt_sms;
    gsm_live_peer_i_sms_mt_poll(peer);
    if (!s->mt.active || !gsm_mt_sms_adapter_complete(a) ||
        !s->mt.outcome_recorded || !s->mt.air_done_recorded) return 0;
    /* Resource retirement before any own DL has no TX source to commit.
     * Floors are producer cursors, not success verdicts. Never roll them back
     * or manufacture a source token just to finish a cancelled route. */
    if (a->assigned && a->assignment_generation>peer->assignment_floor)
        peer->assignment_floor=a->assignment_generation;
    if (!peer->config_epoch_floor && a->assigned) peer->config_epoch_floor=a->config_epoch;
    if (a->native_config_epoch>peer->native_config_epoch_floor)
        peer->native_config_epoch_floor=a->native_config_epoch;
    if (a->last_tx_source_sequence>peer->source_floor) peer->source_floor=a->last_tx_source_sequence;
    if (!keep_access) gsm_live_peer_i_clear_active_tuple(peer);
    s->last_mt=s->mt; memset(&s->mt,0,sizeof s->mt);
    peer->progress=GSM_LIVE_PEER_PROGRESS_COMPLETE; peer->state=GSM_LIVE_PEER_READY;
    return keep_access ? 1 : gsm_live_peer_i_reset_mo_detectors(peer);
}

int gsm_live_peer_i_sms_mt_finish(GsmLivePeer *peer)
{ return finish(peer,0); }

int gsm_live_peer_i_sms_mt_yield_access(GsmLivePeer *peer)
{
    if (!peer || !peer->sms_link.mt.active || peer->sms_link.mt.outcome_recorded)
        return 0;
    /* Reserve both terminal facts before relinquishing the page, including
     * when the network worker's queue is full. SABM reposts can retry later. */
    gsm_live_peer_i_sms_flush(peer);
    if (peer->sms_link.terminal_count ||
        !gsm_mt_sms_adapter_yield_unanswered(&peer->mt_sms)) return 0;
    return finish(peer,1); /* Retain the MO prelude, active tuple and floors. */
}
