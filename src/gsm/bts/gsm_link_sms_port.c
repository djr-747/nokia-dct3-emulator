#include "gsm/bts/gsm_link_sms_port.h"
#include <string.h>

int gsm_link_sms_port_enabled(const GsmLinkSmsPort *p)
{
    return p && __atomic_load_n(&p->enabled,__ATOMIC_ACQUIRE);
}

void gsm_link_sms_set_mt_ready(GsmLinkSmsPort *p,int ready)
{
    if (gsm_link_sms_port_enabled(p) && __atomic_load_n(&p->mt_ready,__ATOMIC_RELAXED)!=!!ready)
        __atomic_store_n(&p->mt_ready,!!ready,__ATOMIC_RELEASE);
}

int gsm_link_sms_mt_ready(const GsmLinkSmsPort *p)
{
    return gsm_link_sms_port_enabled(p) && __atomic_load_n(&p->mt_ready,__ATOMIC_ACQUIRE);
}

void gsm_link_sms_port_bind(GsmLinkSmsPort *p,uint64_t epoch,const uint8_t nonce[16])
{
    static const uint8_t zero[16]={0};
    if (!p) return;
    memset(p,0,sizeof *p);
    if (!epoch || !nonce || !memcmp(nonce,zero,sizeof zero)) return;
    memcpy(p->binding_nonce,nonce,16u); p->machine_epoch=epoch;
    __atomic_store_n(&p->enabled,1u,__ATOMIC_RELEASE);
}

int gsm_link_sms_ticket(GsmLinkSmsPort *p,uint8_t out[16])
{
    static const uint8_t zero[16]={0};
    if (!out || !gsm_link_sms_port_enabled(p)) return 0;
    while (p->ticket_sequence<UINT64_MAX) {
        uint64_t sequence=++p->ticket_sequence; memcpy(out,p->binding_nonce,16u);
        for (unsigned i=0;i<8u;++i) out[15u-i]^=(uint8_t)(sequence>>(8u*i));
        if (memcmp(out,zero,sizeof zero)) return 1;
    }
    return 0;
}

static int valid(const GsmLinkSmsRecord *r,int network)
{
    static const uint8_t zero[16]={0};
    if (!r || !r->machine_epoch || r->tpdu_len>GSM_LINK_SMS_TPDU_MAX ||
        r->rp_cause>127u) return 0;
    if (((r->kind>=GSM_LINK_SMS_MO_SUBMIT && r->kind<=GSM_LINK_SMS_MO_CANCELLED) ||
         r->kind==GSM_LINK_SMS_MO_MEMORY_AVAILABLE) &&
        memcmp(r->attempt,zero,sizeof zero)) return 0;
    if ((r->kind==GSM_LINK_SMS_MO_ACCEPTED || r->kind==GSM_LINK_SMS_MT_HANDSET_ACKED) && r->rp_cause) return 0;
    if (network) {
        if (r->kind==GSM_LINK_SMS_MT_DELIVER) return r->tpdu_len>0u && r->deadline_mono_ms>0u;
        return !r->tpdu_len && (r->kind==GSM_LINK_SMS_MO_ACCEPTED ||
            r->kind==GSM_LINK_SMS_MO_REJECTED || r->kind==GSM_LINK_SMS_MO_UNCERTAIN);
    }
    if (r->kind==GSM_LINK_SMS_MO_SUBMIT) return r->tpdu_len>0u;
    if (r->kind==GSM_LINK_SMS_MO_MEMORY_AVAILABLE)
        return r->tpdu_len==2u && r->tpdu[0]==6u && !r->rp_cause;
    return !r->tpdu_len && (r->kind==GSM_LINK_SMS_MO_AIR_DONE ||
        r->kind==GSM_LINK_SMS_MO_CANCELLED || r->kind==GSM_LINK_SMS_MT_HANDSET_ACKED ||
        r->kind==GSM_LINK_SMS_MT_FAILED || r->kind==GSM_LINK_SMS_MT_DEFERRED ||
        r->kind==GSM_LINK_SMS_MT_UNCERTAIN || r->kind==GSM_LINK_SMS_MT_AIR_DONE);
}

static int push(GsmLinkSmsQueue *q,const GsmLinkSmsRecord *r)
{
    uint64_t write=__atomic_load_n(&q->write,__ATOMIC_RELAXED);
    uint64_t read=__atomic_load_n(&q->read,__ATOMIC_ACQUIRE);
    if (write-read>=GSM_LINK_SMS_QUEUE) return 0;
    q->records[write & (GSM_LINK_SMS_QUEUE-1u)]=*r;
    __atomic_store_n(&q->write,write+1u,__ATOMIC_RELEASE); return 1;
}

static int peek(const GsmLinkSmsQueue *q,GsmLinkSmsRecord *out)
{
    uint64_t read=__atomic_load_n(&q->read,__ATOMIC_RELAXED);
    uint64_t write=__atomic_load_n(&q->write,__ATOMIC_ACQUIRE);
    if (!out || write==read) return 0;
    *out=q->records[read & (GSM_LINK_SMS_QUEUE-1u)]; return 1;
}

static int consume(GsmLinkSmsQueue *q)
{
    uint64_t read=__atomic_load_n(&q->read,__ATOMIC_RELAXED);
    if (read==__atomic_load_n(&q->write,__ATOMIC_ACQUIRE)) return 0;
    __atomic_store_n(&q->read,read+1u,__ATOMIC_RELEASE); return 1;
}

int gsm_link_sms_send(GsmLinkSmsPort *p,const GsmLinkSmsRecord *r)
{
    return gsm_link_sms_port_enabled(p) && valid(r,0) && r->machine_epoch==p->machine_epoch && push(&p->to_net,r);
}

int gsm_link_sms_deliver(GsmLinkSmsPort *p,const GsmLinkSmsRecord *r)
{
    return gsm_link_sms_port_enabled(p) && valid(r,1) && r->machine_epoch==p->machine_epoch && push(&p->from_net,r);
}

int gsm_link_sms_recv(GsmLinkSmsPort *p,GsmLinkSmsRecord *out)
{
    return gsm_link_sms_port_enabled(p) && peek(&p->from_net,out) && consume(&p->from_net);
}

int gsm_link_sms_peek(const GsmLinkSmsPort *p,GsmLinkSmsRecord *out)
{
    return gsm_link_sms_port_enabled(p) && peek(&p->to_net,out);
}

int gsm_link_sms_consume(GsmLinkSmsPort *p)
{
    return gsm_link_sms_port_enabled(p) && consume(&p->to_net);
}

int gsm_link_sms_take(GsmLinkSmsPort *p,GsmLinkSmsRecord *out)
{
    return gsm_link_sms_peek(p,out) && gsm_link_sms_consume(p);
}

static unsigned depth(const GsmLinkSmsQueue *q)
{
    uint64_t write=__atomic_load_n(&q->write,__ATOMIC_ACQUIRE);
    uint64_t read=__atomic_load_n(&q->read,__ATOMIC_ACQUIRE);
    /* Advisory readers may straddle producer/consumer advances. */
    return write-read>GSM_LINK_SMS_QUEUE ? GSM_LINK_SMS_QUEUE : (unsigned)(write-read);
}
unsigned gsm_link_sms_to_net_depth(const GsmLinkSmsPort *p) { return p ? depth(&p->to_net) : 0u; }
unsigned gsm_link_sms_from_net_depth(const GsmLinkSmsPort *p) { return p ? depth(&p->from_net) : 0u; }
