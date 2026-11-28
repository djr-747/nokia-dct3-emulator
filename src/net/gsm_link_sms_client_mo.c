/* Sender acceptance belongs to the durable server; only committed journal
 * results are published to the BTS. Radio cancellation is a separate fact. */
#include "net/gsm_link_sms_client_internal.h"
#include "net/gsm_link_crypto.h"
#include <stdio.h>
#include <string.h>

static unsigned result_value(const char *state)
{
    if (!strcmp(state,"accepted")) return 1u;
    if (!strcmp(state,"rejected")) return 2u;
    if (!strcmp(state,"uncertain")) return 3u;
    return 0u;
}

int gsm_link_sms_client_mo_reply(GsmLinkSmsClient *c, unsigned kind, const char *json)
{
    GsmLinkSmsClientMo *m=&c->mo; unsigned previous_result=m->result;
    char local[33], op[33], operation[24], state[24], reason[32]; uint64_t closed, completed;
    if (!gsm_link_sms_client_id(json,"local_id",local) || !gsm_link_sms_client_id(json,"op_id",op) ||
        !gsm_link_sms_client_field(json,"operation_kind",operation,sizeof operation,GSM_LINK_STORAGE_STRING) ||
        (strcmp(operation,"submit") && strcmp(operation,"memory-available")) ||
        !gsm_link_sms_client_field(json,"state",state,sizeof state,GSM_LINK_STORAGE_STRING) ||
        !gsm_link_sms_client_field(json,"reason",reason,sizeof reason,GSM_LINK_STORAGE_STRING) ||
        !gsm_link_sms_client_number(json,"route_closed",&closed) || closed>1u ||
        !gsm_link_sms_client_number(json,"air_complete",&completed) || completed>1u) return 0;
    if (kind==SMS_JOB_MO_SCAN) {
        if (m->used || completed) return 0;
        memset(m,0,sizeof *m); m->used=m->prepared=1u;
        memcpy(m->local_id,local,sizeof local); memcpy(m->op_id,op,sizeof op);
        memcpy(c->mo_cursor,local,sizeof local);
        m->want_close=1u; m->wire_started=1u; /* Prior process may have submitted it. */
        m->epoch=c->epoch;
        m->memory_available=!strcmp(operation,"memory-available");
    } else if (!m->used || strcmp(local,m->local_id) ||
        (m->prepared && strcmp(op,m->op_id))) return 0;
    if (m->memory_available!=(unsigned)!strcmp(operation,"memory-available")) return 0;
    if (strcmp(state,"prepared") && !result_value(state)) return 0;
    if ((kind==SMS_JOB_MO_COMPLETE && !completed) ||
        (kind==SMS_JOB_MO_CLOSE && !closed)) return 0;
    m->prepared=1u; memcpy(m->op_id,op,sizeof op);
    m->result=result_value(state); m->route_closed=(unsigned)closed;
    memcpy(m->reason,reason,sizeof reason);
    if (m->result==3u && strcmp(reason,"expired")) m->result=0u;
    if (kind==SMS_JOB_MO_SCAN || kind==SMS_JOB_MO_PREPARE) {
        uint64_t budget, deadline;
        if (!gsm_link_sms_client_number(json,"replay_remaining_ms",&budget) || budget>604800000u ||
            c->job_sent_ms>UINT64_MAX-budget) return 0;
        /* Cover the journal's tolerated 5 s UTC rollback conservatively. A
         * retry can shorten its original horizon but cannot refresh it. */
        deadline=c->job_sent_ms+(budget>5000u ? budget-5000u : 0u);
        if (!m->replay_deadline_ms || deadline<m->replay_deadline_ms) m->replay_deadline_ms=deadline;
    }
    if (kind==SMS_JOB_MO_SCAN && !m->result) {
        uint8_t bytes[320];
        if (!gsm_link_sms_client_field(json,"tpdu_base64",m->tpdu_b64,sizeof m->tpdu_b64,GSM_LINK_STORAGE_STRING) ||
            gsm_link_wire_base64_decode(m->tpdu_b64,bytes,sizeof bytes)<1) return 0;
        if (m->memory_available && (gsm_link_wire_base64_decode(m->tpdu_b64,bytes,sizeof bytes)!=2 || bytes[0]!=6u)) return 0;
    }
    if (kind==SMS_JOB_MO_RESULT) {
        if (m->result!=previous_result) m->published=0u;
        m->wanted_result=0u;
    }
    if (kind==SMS_JOB_MO_COMPLETE) memset(m,0,sizeof *m);
    return 1;
}

int gsm_link_sms_client_mo_event(GsmLinkSmsClient *c, const GsmLinkSmsRecord *r)
{
    GsmLinkSmsClientMo *m=&c->mo; char local[33];
    gsm_link_wire_op_id(r->id,local);
    if (r->kind==GSM_LINK_SMS_MO_SUBMIT || r->kind==GSM_LINK_SMS_MO_MEMORY_AVAILABLE) {
        if (!c->mo_scan_done) return 0;
        if (m->used) {
            if (strcmp(m->local_id,local)) return 0;
            char payload[432];
            if (gsm_link_wire_base64_encode(r->tpdu,r->tpdu_len,payload,sizeof payload)<=0 ||
                strcmp(payload,m->tpdu_b64) ||
                m->memory_available!=(unsigned)(r->kind==GSM_LINK_SMS_MO_MEMORY_AVAILABLE)) ++c->counters.invalid;
            return 1; /* Identical repost keeps its original durable operation. */
        }
        memset(m,0,sizeof *m); m->used=m->local_open=1u; m->epoch=r->machine_epoch;
        m->memory_available=r->kind==GSM_LINK_SMS_MO_MEMORY_AVAILABLE;
        memcpy(m->local_id,local,sizeof local);
        if (gsm_link_wire_base64_encode(r->tpdu,r->tpdu_len,m->tpdu_b64,sizeof m->tpdu_b64)<=0) {
            memset(m,0,sizeof *m); ++c->counters.invalid;
        }
        return 1;
    }
    if (!m->used || strcmp(local,m->local_id) || r->machine_epoch!=m->epoch) {
        ++c->counters.stale; return 1;
    }
    if (r->kind==GSM_LINK_SMS_MO_CANCELLED) {
        m->local_open=0u; m->want_close=1u;
    } else if (r->kind==GSM_LINK_SMS_MO_AIR_DONE && m->published && (m->result==1u || m->result==2u)) {
        m->air_done=1u; m->local_open=0u;
    } else ++c->counters.invalid;
    return 1;
}

int gsm_link_sms_client_mo_wire(GsmLinkSmsClient *c, const GsmLinkWireMsg *wire)
{
    GsmLinkSmsClientMo *m=&c->mo;
    if (!m->used || !m->prepared || !m->wire_started || !wire->has_op_id || strcmp(wire->op_id,m->op_id)) return 0;
    if (wire->type==GSM_LINK_WIRE_SMS_ACCEPTED) {
        if (m->result==2u || m->wanted_result==2u) { c->failed=1u; return 1; }
        if (m->result!=1u) { m->wanted_result=1u; m->reason[0]=0; }
    } else if (wire->type==GSM_LINK_WIRE_ERROR) {
        if (m->result || m->wanted_result) return 1;
        if (wire->body.error.retry) { m->retry_ms=c->now_ms+1000u; return 1; }
        const char *reason=gsm_link_wire_code_name(wire->body.error.code);
        if (strcmp(reason,"unavailable") && strcmp(reason,"unsupported") &&
            strcmp(reason,"rate-limited") && strcmp(reason,"temporary-failure") &&
            strcmp(reason,"protocol-error")) { m->retry_ms=c->now_ms+1000u; return 1; }
        m->wanted_result=2u; snprintf(m->reason,sizeof m->reason,"%s",reason);
    } else return 0;
    return 1;
}

static uint8_t rejection_cause(const char *reason)
{
    if (!strcmp(reason,"unavailable")) return 1u;
    if (!strcmp(reason,"unsupported")) return 69u;
    if (!strcmp(reason,"rate-limited")) return 42u;
    if (!strcmp(reason,"protocol-error")) return 95u;
    return 41u;
}

void gsm_link_sms_client_mo_pump(GsmLinkSmsClient *c, GsmLinkAgent *agent, GsmLinkSmsPort *port)
{
    GsmLinkSmsClientMo *m=&c->mo; char args[1024];
    if (!m->used) return;
    if (!m->prepared) {
        if (m->want_close && c->job_kind!=SMS_JOB_MO_PREPARE) { memset(m,0,sizeof *m); return; }
        snprintf(args,sizeof args,"{\"local_id\":\"%s\",\"tpdu_base64\":\"%s\",\"operation_kind\":\"%s\"}",
            m->local_id,m->tpdu_b64,m->memory_available ? "memory-available" : "submit");
        (void)gsm_link_sms_client_job(c,SMS_JOB_MO_PREPARE,"mo_prepare",args); return;
    }
    if (m->want_close && !m->result && !m->wanted_result && !m->wire_started) {
        m->wanted_result=2u; strcpy(m->reason,"unavailable");
    }
    if (m->wanted_result) {
        snprintf(args,sizeof args,"{\"op_id\":\"%s\",\"outcome\":\"%s\",\"reason\":\"%s\"}",
            m->op_id,m->wanted_result==1u ? "accepted" : m->wanted_result==2u ? "rejected" : "uncertain",m->reason);
        (void)gsm_link_sms_client_job(c,SMS_JOB_MO_RESULT,"mo_result",args); return;
    }
    if (m->want_close && !m->route_closed) {
        snprintf(args,sizeof args,"{\"local_id\":\"%s\"}",m->local_id);
        (void)gsm_link_sms_client_job(c,SMS_JOB_MO_CLOSE,"mo_close",args); return;
    }
    if (m->air_done) {
        snprintf(args,sizeof args,"{\"op_id\":\"%s\"}",m->op_id);
        (void)gsm_link_sms_client_job(c,SMS_JOB_MO_COMPLETE,"mo_complete",args); return;
    }
    if (m->route_closed && m->result) { memset(m,0,sizeof *m); return; }
    if (m->result && !m->published && m->local_open && m->epoch==c->epoch) {
        GsmLinkSmsRecord r={0}; r.machine_epoch=m->epoch;
        if (!gsm_link_crypto_unhex32(m->local_id,r.id)) { c->failed=1u; return; }
        r.kind=m->result==1u ? GSM_LINK_SMS_MO_ACCEPTED :
            m->result==2u ? GSM_LINK_SMS_MO_REJECTED : GSM_LINK_SMS_MO_UNCERTAIN;
        r.rp_cause=m->result==2u ? rejection_cause(m->reason) : 0u;
        if (gsm_link_sms_deliver(port,&r)) { m->published=1u; if (m->result==1u) ++c->counters.mo_accepted; }
        return;
    }
    if (!m->result && c->now_ms>=m->retry_ms) {
        GsmLinkWireMsg wire;
        if (c->now_ms>=m->replay_deadline_ms) {
            m->wanted_result=3u; strcpy(m->reason,"expired"); return;
        }
        gsm_link_sms_client_base(c,agent,&wire,m->memory_available ?
            GSM_LINK_WIRE_SMS_MEMORY_AVAILABLE : GSM_LINK_WIRE_SMS_SUBMIT,m->op_id);
        if (!m->memory_available) memcpy(wire.body.sms_submit.tpdu_b64,m->tpdu_b64,sizeof m->tpdu_b64);
        if (gsm_link_agent_sms_send(agent,&wire)) {
            m->wire_started=1u; m->retry_ms=c->now_ms+5000u; ++c->counters.mo_submitted;
        }
    }
}
