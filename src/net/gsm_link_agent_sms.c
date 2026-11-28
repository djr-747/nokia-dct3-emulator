#include "net/gsm_link_agent.h"
#include "net/gsm_link_agent_sms.h"
#include <string.h>

unsigned gsm_link_agent_offered_capabilities(const GsmLinkAgent *a)
{
    unsigned caps=GSM_LINK_WIRE_CLIENT_CAPABILITIES;
    if (a && (a->config.volatile_sms_fixture ||
        (a->config.sms.receive && a->config.sms.ready && a->config.sms.ready(a->config.sms.ctx))))
        caps|=GSM_LINK_WIRE_CAP_SMS;
    return caps;
}

unsigned gsm_link_agent_sms_capacity(const GsmLinkAgent *a)
{
    return a ? sizeof a->sms_stream.in-a->sms_stream.in_len : 0u;
}

int gsm_link_agent_sms_inject(GsmLinkAgent *a,const uint8_t *bytes,unsigned len)
{
    if (!a || !bytes || !len || len>gsm_link_agent_sms_capacity(a)) return 0;
    memcpy(a->sms_stream.in+a->sms_stream.in_len,bytes,len);
    a->sms_stream.in_len+=len; return 1;
}

static int stage(GsmLinkAgent *a,const GsmLinkWireMsg *m)
{
    uint8_t bytes[GSM_LINK_WIRE_MAX_RECORD+4u];
    unsigned n=gsm_link_wire_build(m,bytes,sizeof bytes);
    if (!n || n>sizeof a->sms_stream.out-a->sms_stream.out_len) return 0;
    memcpy(a->sms_stream.out+a->sms_stream.out_len,bytes,n); a->sms_stream.out_len+=n;
    a->counters.tx_records++; return 1;
}

int gsm_link_agent_sms_send(GsmLinkAgent *a,const GsmLinkWireMsg *m)
{
    if (!a || !m || a->phase!=GSM_LINK_AGENT_READY || !a->config.sms.receive ||
        !(a->granted_caps & a->offered_caps & GSM_LINK_WIRE_CAP_SMS) ||
        m->session_generation!=a->session_generation || m->machine_epoch!=a->config.machine_epoch ||
        (m->type!=GSM_LINK_WIRE_SMS_SUBMIT && m->type!=GSM_LINK_WIRE_SMS_FETCH &&
         m->type!=GSM_LINK_WIRE_SMS_RESULT && m->type!=GSM_LINK_WIRE_SMS_QUERY &&
         m->type!=GSM_LINK_WIRE_SMS_MEMORY_AVAILABLE)) return 0;
    return stage(a,m);
}

static int error(GsmLinkAgent *a,const GsmLinkWireMsg *request,GsmLinkWireCode code)
{
    GsmLinkWireMsg m={0}; m.type=GSM_LINK_WIRE_ERROR;
    m.has_op_id=request->has_op_id; memcpy(m.op_id,request->op_id,sizeof m.op_id);
    m.session_generation=a->session_generation; m.machine_epoch=a->config.machine_epoch;
    m.body.error.has_op_id=m.has_op_id; m.body.error.code=code;
    return stage(a,&m);
}

static int receive(GsmLinkAgent *a,const GsmLinkWireMsg *m)
{
    int rc;
    if (m->session_generation!=a->session_generation || m->machine_epoch!=a->config.machine_epoch) {
        a->counters.rx_stale_dropped++; return 1;
    }
    if (a->phase!=GSM_LINK_AGENT_READY || !a->config.sms.receive ||
        !(a->granted_caps & a->offered_caps & GSM_LINK_WIRE_CAP_SMS))
        return error(a,m,GSM_LINK_WIRE_UNSUPPORTED);
    if (m->type!=GSM_LINK_WIRE_SMS_ACCEPTED && m->type!=GSM_LINK_WIRE_SMS_RESULT &&
        m->type!=GSM_LINK_WIRE_ERROR) return error(a,m,GSM_LINK_WIRE_PROTOCOL_ERROR);
    rc=a->config.sms.receive(a->config.sms.ctx,m);
    return rc<0 ? error(a,m,GSM_LINK_WIRE_PROTOCOL_ERROR) : rc;
}

void gsm_link_agent_sms_dispatch(GsmLinkAgent *a)
{
    GsmLinkAgentSmsStream *s;
    if (!a) return;
    s=&a->sms_stream;
    for (unsigned i=0;i<4u && s->in_len>=4u;++i) {
        GsmLinkWireMsg m; uint32_t n=((uint32_t)s->in[0]<<24)|((uint32_t)s->in[1]<<16)|
            ((uint32_t)s->in[2]<<8)|s->in[3];
        if (!n || n>GSM_LINK_WIRE_MAX_RECORD) {
            s->in_len=0u; a->counters.rx_malformed_dropped++; return;
        }
        if (s->in_len<n+4u) return;
        if (gsm_link_wire_parse(s->in,n+4u,&m)) {
            if (!receive(a,&m)) return;
            a->counters.rx_records++;
        } else a->counters.rx_malformed_dropped++;
        memmove(s->in,s->in+n+4u,s->in_len-n-4u); s->in_len-=n+4u;
    }
}

void gsm_link_agent_sms_flush(GsmLinkAgent *a)
{
    GsmLinkAgentSmsStream *s;
    if (!a || !a->config.transport.send) return;
    s=&a->sms_stream;
    for (unsigned i=0;i<8u && s->out_len;++i) {
        unsigned n=a->config.transport.send(a->config.transport.ctx,4u,s->out,s->out_len);
        if (!n) return;
        if (n>s->out_len) n=s->out_len;
        memmove(s->out,s->out+n,s->out_len-n); s->out_len-=n;
    }
}
