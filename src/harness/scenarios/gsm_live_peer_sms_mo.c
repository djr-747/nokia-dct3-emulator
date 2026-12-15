/* Internet MO SMS: only a durable service result releases the RP reply.
 * No private handset observations or disk I/O drive the MO decision. */
#include "harness/scenarios/gsm_live_peer_internal.h"
#include <string.h>

static int internet(const GsmLivePeer *peer)
{
    return peer && peer->ports.bts &&
        peer->ports.bts->link_port==&peer->link_endpoint &&
        gsm_link_endpoint_enabled(&peer->link_endpoint);
}

void gsm_live_peer_i_sms_flush(GsmLivePeer *peer)
{
    GsmLivePeerSmsState *s=&peer->sms_link;
    GsmLinkSmsPort *p=&peer->link_endpoint.sms;
    for (unsigned i=0;i<2u && s->terminal_count;++i) {
        GsmLinkSmsRecord *r=&s->terminal[s->terminal_head];
        if (gsm_link_sms_port_enabled(p) && r->machine_epoch!=p->machine_epoch)
            ++s->stale; /* A retired machine route cannot complete a new one. */
        else if (!gsm_link_sms_send(p,r)) return;
        s->terminal_head=(s->terminal_head+1u)%2u; --s->terminal_count;
    }
}

int gsm_live_peer_i_sms_terminal(GsmLivePeer *peer, const GsmLinkSmsRecord *r)
{
    GsmLivePeerSmsState *s=&peer->sms_link;
    if (s->terminal_count==2u) return 0;
    s->terminal[(s->terminal_head+s->terminal_count)%2u]=*r;
    ++s->terminal_count;
    gsm_live_peer_i_sms_flush(peer);
    return 1;
}

int gsm_live_peer_i_sms_mo_begin(GsmLivePeer *peer)
{
    GsmLivePeerSmsMo *m=&peer->sms_link.mo;
    GsmLinkSmsPort *p=&peer->link_endpoint.sms;
    if (m->submitted) return 0;
    memset(m,0,sizeof *m);
    if (!internet(peer)) return 1; /* Ordinary local-only mode. */
    if (!gsm_mo_sms_adapter_hold_result(&peer->mo_sms)) return 0;
    m->routed=1u;
    gsm_live_peer_i_sms_flush(peer);
    if (peer->sms_link.terminal_count==2u || !gsm_link_sms_port_enabled(p) ||
        !gsm_link_sms_ticket(p,m->ticket)) {
        /* No service admission took place, so a real RP-ERROR is definite.
         * Never turn an unavailable Internet SMS into successful local echo. */
        m->decision=GSM_LINK_SMS_MO_REJECTED;
        m->cause=peer->sms_link.terminal_count==2u ? 42u : 41u;
    } else {
        m->epoch=p->machine_epoch; m->have_ticket=1u;
    }
    return 1;
}

static void incoming(GsmLivePeer *peer)
{
    GsmLivePeerSmsState *s=&peer->sms_link;
    GsmLivePeerSmsMo *m=&s->mo;
    GsmLinkSmsPort *p=&peer->link_endpoint.sms;
    for (unsigned i=0;i<4u;++i) {
        GsmLinkSmsRecord *r=&s->incoming;
        if (!s->have_incoming) {
            if (!gsm_link_sms_recv(p,r)) return;
            s->have_incoming=1u;
        }
        if (r->kind==GSM_LINK_SMS_MT_DELIVER) {
            if (!gsm_live_peer_i_sms_mt_incoming(peer,r)) return;
            s->have_incoming=0u;
            continue;
        }
        if (!m->routed || !m->submitted || r->machine_epoch!=m->epoch ||
            memcmp(r->id,m->ticket,sizeof m->ticket)) ++s->stale;
        else if (r->kind==GSM_LINK_SMS_MO_ACCEPTED || r->kind==GSM_LINK_SMS_MO_REJECTED) {
            if (m->decision && (m->decision!=r->kind || m->cause!=r->rp_cause)) ++s->invalid;
            else { m->decision=r->kind; m->cause=r->rp_cause; }
        } else if (r->kind!=GSM_LINK_SMS_MO_UNCERTAIN) ++s->invalid;
        /* Uncertainty is not a definite SMSC failure or a positive RP reply. */
        s->have_incoming=0u;
    }
}

void gsm_live_peer_i_sms_poll(GsmLivePeer *peer)
{
    GsmLivePeerSmsState *s=&peer->sms_link;
    GsmLivePeerSmsMo *m=&s->mo;
    GsmLinkSmsPort *p=&peer->link_endpoint.sms;
    if (!m->routed && !s->mt.active && !s->terminal_count && !gsm_link_sms_port_enabled(p)) return;
    gsm_live_peer_i_sms_flush(peer);
    gsm_live_peer_i_sms_mt_poll(peer);
    incoming(peer);
    gsm_live_peer_i_sms_mt_ready(peer);
    if (!m->routed || peer->state!=GSM_LIVE_PEER_MO_SMS) return;
    if (peer->mo_sms.cancelled) return;
    if (m->have_ticket && !m->submitted && peer->mo_sms.sms.payload_valid) {
        GsmLinkSmsRecord r={0};
        r.kind=GSM_LINK_SMS_MO_SUBMIT; r.machine_epoch=m->epoch;
        memcpy(r.id,m->ticket,sizeof r.id);
        if (peer->mo_sms.sms.payload_kind==GSM_MO_SMS_MEMORY_AVAILABLE) {
            r.kind=GSM_LINK_SMS_MO_MEMORY_AVAILABLE;
            r.tpdu_len=2u; r.tpdu[0]=peer->mo_sms.sms.rp.mti; r.tpdu[1]=peer->mo_sms.sms.rp_mr;
        } else {
            r.tpdu_len=peer->mo_sms.sms.rp.ud_len;
            if (r.tpdu_len && r.tpdu_len<=sizeof r.tpdu)
                memcpy(r.tpdu,peer->mo_sms.sms.rp.ud,r.tpdu_len);
        }
        if (!r.tpdu_len || r.tpdu_len>sizeof r.tpdu) {
            m->decision=GSM_LINK_SMS_MO_REJECTED; m->cause=95u;
        } else {
            if (!s->terminal_count && gsm_link_sms_send(p,&r)) m->submitted=1u;
        }
    }
    if (m->decision && !m->replied) {
        uint32_t anchor;
        if (gsm_live_peer_i_live_air_fn(peer,&anchor) &&
            gsm_mo_sms_adapter_resolve_result(&peer->mo_sms,
                m->decision==GSM_LINK_SMS_MO_ACCEPTED ? GSM_MO_SMS_OUTCOME_SUCCESS :
                GSM_MO_SMS_OUTCOME_RP_ERROR,m->cause,anchor)) m->replied=1u;
    }
}

static int finish_mo_sms(GsmLivePeer *peer)
{
    GsmLivePeerSmsState *s=&peer->sms_link;
    GsmLivePeerSmsMo *m=&s->mo;
    if ((!peer->mo_sms.cancelled && !gsm_mo_sms_adapter_protocol_complete(&peer->mo_sms)) ||
        !gsm_mo_sms_adapter_physical_complete(&peer->mo_sms)) return 0;
    if (m->submitted && s->terminal_count==2u) return 0;
    if (!gsm_live_peer_i_commit_adapter_tuple(peer,peer->mo_sms.assignment_generation,
        peer->mo_sms.config_epoch,peer->mo_sms.native_config_epoch,
        peer->mo_sms.last_tx_source_sequence)) return 0;
    if (m->submitted) {
        GsmLinkSmsRecord r={0};
        r.kind=m->replied && !peer->mo_sms.cancelled ?
            GSM_LINK_SMS_MO_AIR_DONE : GSM_LINK_SMS_MO_CANCELLED;
        r.machine_epoch=m->epoch; memcpy(r.id,m->ticket,sizeof r.id);
        if (!gsm_live_peer_i_sms_terminal(peer,&r)) return 0;
    }
    memset(m,0,sizeof *m);
    gsm_live_peer_i_sms_flush(peer);
    peer->progress=GSM_LIVE_PEER_PROGRESS_COMPLETE; peer->state=GSM_LIVE_PEER_READY;
    return gsm_live_peer_i_reset_mo_detectors(peer);
}


int gsm_live_peer_i_sms_mo_service(GsmLivePeer *peer)
{
    GsmMoSmsAdapter *adapter = &peer->mo_sms;
    int work = gsm_mo_sms_adapter_poll(adapter);
    const GsmMoSms *sms = &adapter->sms;
    const int local_text_echo = sms->payload_kind == GSM_MO_SMS_SUBMIT &&
        sms->submit.dcs == 0u && !sms->submit.udh_len;

    /* The local echo constructor builds a GSM-7 DELIVER without a UDH.
     * Complete other submissions at the physical SMSC release boundary
     * so another segment can request its own connection. */
    if (peer->sms_link.mo.routed || adapter->cancelled ||
        (sms->payload_valid && !local_text_echo))
        return work + finish_mo_sms(peer);

    if (gsm_mo_sms_adapter_protocol_complete(adapter) &&
        gsm_mo_sms_adapter_physical_complete(adapter) &&
        gsm_live_peer_i_loopback_safe_idle(peer)) {
        if (!gsm_live_peer_i_snapshot_mo_sms_loopback(peer) ||
            !gsm_live_peer_i_start_mt_sms(peer, 1)) {
            peer->state = GSM_LIVE_PEER_FAILED;
            gsm_live_peer_i_peer_reason(peer, GSM_LIVE_PEER_REASON_PROTOCOL_FAILED);
        } else {
            ++work;
        }
    }
    return work;
}
