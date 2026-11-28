#include "net/gsm_link_sms_client_internal.h"
#include "net/gsm_link_crypto.h"
#include <string.h>

int gsm_link_sms_client_field(const char *json, const char *key, char *out, unsigned cap, unsigned want)
{
    unsigned type;
    return gsm_link_storage_json_get(json,(unsigned)strlen(json),key,out,cap,&type)==1 && type==want;
}

int gsm_link_sms_client_number(const char *json, const char *key, uint64_t *out)
{
    char text[24]; uint64_t value=0u;
    if (!gsm_link_sms_client_field(json,key,text,sizeof text,GSM_LINK_STORAGE_PRIMITIVE) || !text[0]) return 0;
    for (unsigned i=0;text[i];++i) {
        unsigned digit=(unsigned)(text[i]-'0');
        if (digit>9u || value>(UINT64_MAX-digit)/10u) return 0;
        value=value*10u+digit;
    }
    *out=value; return 1;
}

int gsm_link_sms_client_id(const char *json, const char *key, char out[33])
{
    uint8_t bytes[16];
    return gsm_link_sms_client_field(json,key,out,33u,GSM_LINK_STORAGE_STRING) &&
        strlen(out)==32u && gsm_link_crypto_unhex32(out,bytes);
}

GsmLinkWireSmsOutcome gsm_link_sms_client_outcome(const char *name)
{
    if (!strcmp(name,"handset-acked")) return GSM_LINK_WIRE_SMS_HANDSET_ACKED;
    if (!strcmp(name,"failed")) return GSM_LINK_WIRE_SMS_FAILED;
    if (!strcmp(name,"expired")) return GSM_LINK_WIRE_SMS_EXPIRED;
    if (!strcmp(name,"deferred")) return GSM_LINK_WIRE_SMS_DEFERRED;
    if (!strcmp(name,"uncertain")) return GSM_LINK_WIRE_SMS_UNCERTAIN;
    if (!strcmp(name,"waiting")) return GSM_LINK_WIRE_SMS_WAITING;
    return GSM_LINK_WIRE_SMS_UNKNOWN;
}

const char *gsm_link_sms_client_outcome_name(GsmLinkWireSmsOutcome value)
{
    switch (value) {
    case GSM_LINK_WIRE_SMS_HANDSET_ACKED: return "handset-acked";
    case GSM_LINK_WIRE_SMS_FAILED: return "failed";
    case GSM_LINK_WIRE_SMS_EXPIRED: return "expired";
    case GSM_LINK_WIRE_SMS_DEFERRED: return "deferred";
    case GSM_LINK_WIRE_SMS_UNCERTAIN: return "uncertain";
    case GSM_LINK_WIRE_SMS_WAITING: return "waiting";
    default: return NULL;
    }
}

void gsm_link_sms_client_base(GsmLinkSmsClient *c, const GsmLinkAgent *agent,
                              GsmLinkWireMsg *m, GsmLinkWireType type, const char *op)
{
    memset(m,0,sizeof *m); m->type=type; m->has_op_id=1;
    memcpy(m->op_id,op,sizeof m->op_id);
    m->session_generation=agent->session_generation; m->machine_epoch=c->epoch;
}

int gsm_link_sms_client_job(GsmLinkSmsClient *c, unsigned kind, const char *method, const char *args)
{
    int rc;
    if (c->job_kind || c->now_ms<c->job_retry_ms || c->failed) return 0;
    rc=gsm_link_storage_request(&c->storage,method,args,(unsigned)strlen(args),&c->job_id);
    if (rc>0) { c->job_kind=kind; c->job_sent_ms=c->now_ms; }
    else if (rc<0) c->failed=1u;
    return rc>0;
}
