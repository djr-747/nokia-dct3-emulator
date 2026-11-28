/* Recipient facts are authorized/journaled before crossing either boundary.
 * A queued payload, CP-ACK or a server confirmation is never a radio RP-ACK. */
#include "net/gsm_link_sms_client_internal.h"
#include "net/gsm_link_sms_budget.h"
#include "net/gsm_link_crypto.h"
#include <stdio.h>
#include <string.h>

int gsm_link_sms_client_mt_reply(GsmLinkSmsClient *c, unsigned kind, const char *json)
{
    GsmLinkSmsClientMt *m=&c->mt;
    char id[33], attempt[33], phase[32], result[32], state[32]; uint64_t cause;
    if (!gsm_link_sms_client_id(json,"message_id",id) || !gsm_link_sms_client_id(json,"attempt_id",attempt) ||
        !gsm_link_sms_client_field(json,"phase",phase,sizeof phase,GSM_LINK_STORAGE_STRING) ||
        !gsm_link_sms_client_field(json,"radio_outcome",result,sizeof result,GSM_LINK_STORAGE_STRING) ||
        !gsm_link_sms_client_field(json,"server_state",state,sizeof state,GSM_LINK_STORAGE_STRING) ||
        !gsm_link_sms_client_number(json,"rp_cause",&cause) || cause>127u) return 0;
    if (kind==SMS_JOB_MT_SCAN) {
        if (m->used || strcmp(phase,"outcome-pending")) return 0;
        memset(m,0,sizeof *m); m->used=1u; m->epoch=c->epoch;
        memcpy(m->message_id,id,sizeof id); memcpy(m->attempt_id,attempt,sizeof attempt);
        memcpy(c->mt_cursor,id,sizeof id);
    } else if (!m->used || strcmp(id,m->message_id) || strcmp(attempt,m->attempt_id)) return 0;
    m->prepared=1u; m->rp_cause=(unsigned)cause;
    if (result[0]) {
        m->outcome=gsm_link_sms_client_outcome(result);
        if (m->outcome!=GSM_LINK_WIRE_SMS_HANDSET_ACKED && m->outcome!=GSM_LINK_WIRE_SMS_FAILED &&
            m->outcome!=GSM_LINK_WIRE_SMS_DEFERRED && m->outcome!=GSM_LINK_WIRE_SMS_UNCERTAIN) return 0;
        if (m->outcome==GSM_LINK_WIRE_SMS_HANDSET_ACKED && cause) return 0;
        m->result_stored=1u;
    } else if (kind==SMS_JOB_MT_RESULT || kind==SMS_JOB_MT_SCAN || kind==SMS_JOB_MT_CONFIRM) return 0;
    if (!strcmp(phase,"air-started")) m->authorized=1u;
    else if (strcmp(phase,"received") && strcmp(phase,"outcome-pending") &&
             strcmp(phase,"retry-permitted") && strcmp(phase,"server-confirmed")) return 0;
    if (kind==SMS_JOB_MT_AIR && !m->authorized) return 0;
    if (kind==SMS_JOB_MT_CONFIRM || !strcmp(phase,"retry-permitted")) {
        m->server_state=gsm_link_sms_client_outcome(state);
        if (!m->server_state) return 0;
        m->confirmed=1u;
    }
    if (kind==SMS_JOB_MT_RESULT && m->outcome==GSM_LINK_WIRE_SMS_HANDSET_ACKED) ++c->counters.mt_acked;
    return 1;
}

int gsm_link_sms_client_mt_event(GsmLinkSmsClient *c, const GsmLinkSmsRecord *r)
{
    GsmLinkSmsClientMt *m=&c->mt; char id[33], attempt[33];
    gsm_link_wire_op_id(r->id,id); gsm_link_wire_op_id(r->attempt,attempt);
    if (!m->used || !m->published || !m->local_open || strcmp(id,m->message_id) ||
        strcmp(attempt,m->attempt_id) || r->machine_epoch!=m->epoch) {
        ++c->counters.stale; return 1;
    }
    if (r->kind==GSM_LINK_SMS_MT_AIR_DONE) {
        m->air_done=1u; m->local_open=0u;
        if (!m->outcome) m->outcome=GSM_LINK_WIRE_SMS_UNCERTAIN;
        return 1;
    }
    GsmLinkWireSmsOutcome outcome=GSM_LINK_WIRE_SMS_UNKNOWN;
    if (r->kind==GSM_LINK_SMS_MT_HANDSET_ACKED) outcome=GSM_LINK_WIRE_SMS_HANDSET_ACKED;
    else if (r->kind==GSM_LINK_SMS_MT_FAILED) outcome=GSM_LINK_WIRE_SMS_FAILED;
    else if (r->kind==GSM_LINK_SMS_MT_DEFERRED) outcome=GSM_LINK_WIRE_SMS_DEFERRED;
    else if (r->kind==GSM_LINK_SMS_MT_UNCERTAIN) outcome=GSM_LINK_WIRE_SMS_UNCERTAIN;
    if (!outcome || (outcome==GSM_LINK_WIRE_SMS_HANDSET_ACKED && r->rp_cause)) {
        ++c->counters.invalid; return 1;
    }
    if (m->outcome) {
        if (m->outcome==outcome && m->rp_cause==r->rp_cause) return 1;
        if (m->outcome!=GSM_LINK_WIRE_SMS_UNCERTAIN || outcome!=GSM_LINK_WIRE_SMS_HANDSET_ACKED) {
            ++c->counters.invalid; return 1;
        }
    }
    m->outcome=outcome; m->rp_cause=r->rp_cause;
    m->result_stored=m->confirmed=0u; m->retry_ms=0u;
    return 1;
}

static int delivery(GsmLinkSmsClient *c, const GsmLinkWireMsg *wire)
{
    GsmLinkSmsClientMt *m=&c->mt;
    if (!c->fetch_pending || m->used || !wire->body.sms_result.has_fetch ||
        strcmp(wire->body.sms_result.fetch_id,c->fetch_id)) return 0;
    if (!wire->has_op_id || wire->body.sms_result.outcome!=GSM_LINK_WIRE_SMS_DELIVERING ||
        !wire->body.sms_result.has_attempt || !wire->body.sms_result.has_expires ||
        !wire->body.sms_result.has_remaining) { c->failed=1u; return 1; }
    memset(m,0,sizeof *m); m->used=1u; m->epoch=c->epoch;
    memcpy(m->message_id,wire->op_id,sizeof m->message_id);
    memcpy(m->attempt_id,wire->body.sms_result.attempt_id,sizeof m->attempt_id);
    memcpy(m->tpdu_b64,wire->body.sms_result.tpdu_b64,sizeof m->tpdu_b64);
    if (!gsm_link_sms_budget_deadline(c->fetch_sent_ms,wire->body.sms_result.remaining_ms,
            c->now_ms,&m->deadline_ms)) m->outcome=GSM_LINK_WIRE_SMS_DEFERRED;
    c->fetch_pending=0u; return 1;
}

int gsm_link_sms_client_mt_wire(GsmLinkSmsClient *c, const GsmLinkWireMsg *wire)
{
    GsmLinkSmsClientMt *m=&c->mt;
    if (wire->type==GSM_LINK_WIRE_SMS_RESULT && wire->body.sms_result.has_tpdu) return delivery(c,wire);
    if (c->fetch_pending && wire->has_op_id && !strcmp(wire->op_id,c->fetch_id)) {
        if ((wire->type==GSM_LINK_WIRE_SMS_RESULT && wire->body.sms_result.outcome==GSM_LINK_WIRE_SMS_WAITING) ||
            wire->type==GSM_LINK_WIRE_ERROR) {
            c->fetch_pending=0u; c->fetch_retry_ms=c->now_ms+1000u; return 1;
        }
        return 0;
    }
    if (!m->used || !m->result_stored || !wire->has_op_id || strcmp(wire->op_id,m->message_id)) return 0;
    if (wire->type==GSM_LINK_WIRE_ERROR) {
        if (wire->body.error.code==GSM_LINK_WIRE_STALE_GENERATION ||
            (wire->body.error.code==GSM_LINK_WIRE_UNAVAILABLE && !wire->body.error.retry)) {
            /* Keep the durable fact. A fresh FETCH can rebind its precise new
             * attempt without a second radio delivery; unrelated messages can
             * progress even if this server record has already been retired. */
            m->parked=1u; ++c->counters.parked_outcome;
        } else m->retry_ms=c->now_ms+1000u;
        return 1;
    }
    if (wire->type!=GSM_LINK_WIRE_SMS_RESULT || !wire->body.sms_result.confirmed ||
        !wire->body.sms_result.has_attempt || strcmp(wire->body.sms_result.attempt_id,m->attempt_id)) return 0;
    GsmLinkWireSmsOutcome state=wire->body.sms_result.outcome;
    if (state==GSM_LINK_WIRE_SMS_WAITING && m->outcome==GSM_LINK_WIRE_SMS_HANDSET_ACKED) return 1;
    if (state!=GSM_LINK_WIRE_SMS_WAITING && state!=GSM_LINK_WIRE_SMS_HANDSET_ACKED &&
        state!=GSM_LINK_WIRE_SMS_FAILED && state!=GSM_LINK_WIRE_SMS_EXPIRED && state!=GSM_LINK_WIRE_SMS_UNCERTAIN) return 0;
    if (state==GSM_LINK_WIRE_SMS_HANDSET_ACKED && m->outcome!=GSM_LINK_WIRE_SMS_HANDSET_ACKED) {
        c->failed=1u; return 1;
    }
    m->server_state=state; return 1;
}

static int mt_job(GsmLinkSmsClient *c, unsigned kind, const char *method, const char *extra)
{
    char args[1024]; GsmLinkSmsClientMt *m=&c->mt;
    snprintf(args,sizeof args,"{\"message_id\":\"%s\",\"attempt_id\":\"%s\"%s}",m->message_id,m->attempt_id,extra);
    return gsm_link_sms_client_job(c,kind,method,args);
}

void gsm_link_sms_client_mt_pump(GsmLinkSmsClient *c, GsmLinkAgent *agent, GsmLinkSmsPort *port)
{
    GsmLinkSmsClientMt *m=&c->mt; char extra[512];
    if (m->used) {
        if (!m->prepared) {
            snprintf(extra,sizeof extra,",\"tpdu_base64\":\"%s\"",m->tpdu_b64);
            (void)mt_job(c,SMS_JOB_MT_PREPARE,"mt_prepare",extra); return;
        }
        if (!m->outcome && !m->published && (m->epoch!=c->epoch || c->now_ms>=m->deadline_ms ||
                !gsm_link_sms_mt_ready(port))) m->outcome=GSM_LINK_WIRE_SMS_DEFERRED;
        if (m->outcome && !m->result_stored) {
            const char *name=gsm_link_sms_client_outcome_name(m->outcome);
            if (!name) { c->failed=1u; return; }
            snprintf(extra,sizeof extra,",\"outcome\":\"%s\",\"rp_cause\":%u",name,m->rp_cause);
            (void)mt_job(c,SMS_JOB_MT_RESULT,"mt_result",extra); return;
        }
        if (m->server_state && !m->confirmed) {
            const char *name=gsm_link_sms_client_outcome_name(m->server_state);
            if (!name) { c->failed=1u; return; }
            snprintf(extra,sizeof extra,",\"server_state\":\"%s\"",name);
            (void)mt_job(c,SMS_JOB_MT_CONFIRM,"mt_confirm",extra); return;
        }
        if ((m->confirmed || m->parked) && (!m->local_open || m->air_done)) {
            memset(m,0,sizeof *m); c->fetch_retry_ms=c->now_ms+1000u; return;
        }
        if (m->outcome) {
            if (!m->confirmed && !m->parked && c->now_ms>=m->retry_ms) {
                GsmLinkWireMsg wire;
                gsm_link_sms_client_base(c,agent,&wire,GSM_LINK_WIRE_SMS_RESULT,m->message_id);
                wire.body.sms_result.outcome=m->outcome; wire.body.sms_result.has_attempt=1;
                memcpy(wire.body.sms_result.attempt_id,m->attempt_id,sizeof m->attempt_id);
                wire.body.sms_result.has_rp_cause=1; wire.body.sms_result.rp_cause=m->rp_cause;
                if (gsm_link_agent_sms_send(agent,&wire)) m->retry_ms=c->now_ms+5000u;
            }
            return;
        }
        if (!m->authorized) { (void)mt_job(c,SMS_JOB_MT_AIR,"mt_air_start",""); return; }
        if (!m->published && !c->storage.failed && m->epoch==c->epoch) {
            GsmLinkSmsRecord r={0}; int length;
            r.kind=GSM_LINK_SMS_MT_DELIVER; r.machine_epoch=m->epoch; r.deadline_mono_ms=m->deadline_ms;
            if (!gsm_link_crypto_unhex32(m->message_id,r.id) || !gsm_link_crypto_unhex32(m->attempt_id,r.attempt) ||
                (length=gsm_link_wire_base64_decode(m->tpdu_b64,r.tpdu,sizeof r.tpdu))<1) { c->failed=1u; return; }
            r.tpdu_len=(uint16_t)length;
            if (gsm_link_sms_deliver(port,&r)) {
                m->published=m->local_open=1u; ++c->counters.mt_published;
            }
        }
        return;
    }
    if (!c->mt_scan_done || c->fetch_pending || !gsm_link_sms_mt_ready(port) ||
        port->machine_epoch!=c->epoch || c->now_ms<c->fetch_retry_ms ||
        agent->phase!=GSM_LINK_AGENT_READY || !(agent->granted_caps & GSM_LINK_WIRE_CAP_SMS)) return;
    GsmLinkWireMsg wire; uint8_t random[16]; char op[33];
    if (!agent->config.transport.random_bytes) return;
    agent->config.transport.random_bytes(agent->config.transport.ctx,random,sizeof random);
    gsm_link_wire_op_id(random,op);
    gsm_link_sms_client_base(c,agent,&wire,GSM_LINK_WIRE_SMS_FETCH,op);
    if (gsm_link_agent_sms_send(agent,&wire)) {
        memcpy(c->fetch_id,op,sizeof op); c->fetch_sent_ms=c->now_ms; c->fetch_pending=1u;
    }
}
