#include "net/gsm_link_sms_client_internal.h"
#include "net/gsm_link_crypto.h"
#include <stdio.h>
#include <string.h>

static int ready(void *ctx)
{
    GsmLinkSmsClient *c=ctx;
    return c && !c->failed && c->storage.ready && !c->storage.failed;
}

static int receive(void *ctx, const GsmLinkWireMsg *message)
{
    GsmLinkSmsClient *c=ctx;
    if (!c || c->failed || c->incoming_count==4u) return 0;
    c->incoming[(c->incoming_head+c->incoming_count)%4u]=*message;
    ++c->incoming_count;
    return 1;
}

int gsm_link_sms_client_start(GsmLinkSmsClient *c, const GsmLinkStorageConfig *cfg, uint64_t epoch)
{
    if (!c || !cfg || !cfg->client || !epoch || c->storage.started) return -1;
    memset(c,0,sizeof *c); c->epoch=epoch;
    return gsm_link_storage_start(&c->storage,cfg);
}

void gsm_link_sms_client_stop(GsmLinkSmsClient *c)
{
    if (!c) return;
    gsm_link_storage_stop(&c->storage); memset(c,0,sizeof *c);
}

GsmLinkAgentSmsSink gsm_link_sms_client_sink(GsmLinkSmsClient *c)
{
    GsmLinkAgentSmsSink sink={c,ready,receive}; return sink;
}

static int storage_error(GsmLinkSmsClient *c, const char *json)
{
    char retry[8];
    if (!gsm_link_sms_client_field(json,"retryable",retry,sizeof retry,GSM_LINK_STORAGE_PRIMITIVE) ||
        strcmp(retry,"true") || c->storage.failed) return 0;
    c->job_retry_ms=c->now_ms+1000u; ++c->counters.storage_retry;
    return 1;
}

static void storage_replies(GsmLinkSmsClient *c)
{
    GsmLinkStorageReply reply;
    for (unsigned i=0;i<2u && gsm_link_storage_take(&c->storage,&reply);++i) {
        char ok[8], result[4097]; unsigned type, kind=c->job_kind; int valid=0;
        if (!kind || reply.id!=c->job_id) { c->failed=1u; return; }
        c->job_kind=SMS_JOB_NONE; c->job_id=0u;
        if (!gsm_link_sms_client_field(reply.json,"ok",ok,sizeof ok,GSM_LINK_STORAGE_PRIMITIVE)) {
            c->failed=1u; return;
        }
        if (!strcmp(ok,"false")) {
            if (!storage_error(c,reply.json)) c->failed=1u;
            continue;
        }
        if (!strcmp(ok,"true") && gsm_link_storage_json_get(reply.json,reply.len,"result",
                result,sizeof result,&type)==1) {
            if (kind==SMS_JOB_MO_SCAN || kind==SMS_JOB_MT_SCAN) {
                if (type==GSM_LINK_STORAGE_ARRAY) {
                    char item[1200]; unsigned item_type;
                    int found=gsm_link_storage_json_item(result,(unsigned)strlen(result),0u,item,sizeof item,&item_type);
                    if (found==0) {
                        if (kind==SMS_JOB_MO_SCAN) c->mo_scan_done=1u;
                        else c->mt_scan_done=1u;
                        valid=1;
                    } else if (found==1 && item_type==GSM_LINK_STORAGE_OBJECT) {
                        valid=kind==SMS_JOB_MO_SCAN ? gsm_link_sms_client_mo_reply(c,kind,item) :
                            gsm_link_sms_client_mt_reply(c,kind,item);
                    }
                }
            } else if (type==GSM_LINK_STORAGE_OBJECT) {
                valid=kind<SMS_JOB_MT_PREPARE ? gsm_link_sms_client_mo_reply(c,kind,result) :
                    gsm_link_sms_client_mt_reply(c,kind,result);
            }
        }
        if (!valid) { ++c->counters.invalid; c->failed=1u; return; }
    }
}

static void wire_replies(GsmLinkSmsClient *c, const GsmLinkAgent *agent)
{
    for (unsigned i=0;i<4u && c->incoming_count;++i) {
        const GsmLinkWireMsg *m=&c->incoming[c->incoming_head];
        if (m->session_generation!=agent->session_generation || m->machine_epoch!=c->epoch) ++c->counters.stale;
        else if (!gsm_link_sms_client_mo_wire(c,m) && !gsm_link_sms_client_mt_wire(c,m)) ++c->counters.stale;
        c->incoming_head=(c->incoming_head+1u)%4u; --c->incoming_count;
    }
}

static void events(GsmLinkSmsClient *c, GsmLinkSmsPort *port)
{
    GsmLinkSmsRecord r;
    if (!gsm_link_sms_port_enabled(port) || port->machine_epoch!=c->epoch) return;
    for (unsigned i=0;i<4u && gsm_link_sms_peek(port,&r);++i) {
        int taken;
        if (r.machine_epoch!=c->epoch) { ++c->counters.stale; (void)gsm_link_sms_consume(port); continue; }
        taken=(r.kind<=GSM_LINK_SMS_MO_CANCELLED || r.kind==GSM_LINK_SMS_MO_MEMORY_AVAILABLE) ? gsm_link_sms_client_mo_event(c,&r) :
            gsm_link_sms_client_mt_event(c,&r);
        if (!taken) break;
        (void)gsm_link_sms_consume(port);
    }
}

static void generations(GsmLinkSmsClient *c, const GsmLinkAgent *agent)
{
    if (c->epoch!=agent->config.machine_epoch) {
        c->mo.local_open=0u; c->mo.want_close=c->mo.used;
        if (c->mt.used) {
            c->mt.local_open=0u;
            if (!c->mt.outcome) c->mt.outcome=c->mt.published ?
                GSM_LINK_WIRE_SMS_UNCERTAIN : GSM_LINK_WIRE_SMS_DEFERRED;
        }
        c->epoch=agent->config.machine_epoch;
        c->fetch_pending=0u;
    }
    if (c->session!=agent->session_generation) {
        c->session=agent->session_generation;
        c->fetch_pending=0u; c->fetch_retry_ms=0u;
        c->mo.retry_ms=c->mt.retry_ms=0u;
    }
}

static void scans(GsmLinkSmsClient *c)
{
    char args[128];
    if (!c->mo_scan_done && !c->mo.used) {
        snprintf(args,sizeof args,"{\"after_local_id\":\"%s\",\"limit\":1}",c->mo_cursor);
        if (gsm_link_sms_client_job(c,SMS_JOB_MO_SCAN,"mo_pending",args)) return;
    }
    if (!c->mt_scan_done && !c->mt.used && !c->fetch_pending) {
        snprintf(args,sizeof args,"{\"after_message_id\":\"%s\",\"limit\":1}",c->mt_cursor);
        (void)gsm_link_sms_client_job(c,SMS_JOB_MT_SCAN,"mt_pending",args);
    }
}

void gsm_link_sms_client_poll(GsmLinkSmsClient *c, GsmLinkAgent *agent,
                               GsmLinkSmsPort *port, uint64_t now_ms)
{
    if (!c || !agent || !port || !c->storage.started) return;
    if (now_ms<c->now_ms || now_ms>UINT64_MAX-60000u) { c->failed=1u; return; }
    c->now_ms=now_ms;
    if (!c->rescan_ms) c->rescan_ms=now_ms+60000u;
    gsm_link_storage_poll(&c->storage);
    storage_replies(c);
    /* A single outstanding commit freezes only SMS semantic mutations. Inputs
     * remain in their bounded reliable queues until the reply is correlated.
     * This also keeps late radio/network facts from being overwritten by an
     * older storage reply. The surrounding owner still pumps voice/control. */
    if (c->failed || c->job_kind) return;
    generations(c,agent);
    wire_replies(c,agent);
    if (c->failed) return;
    events(c,port);
    gsm_link_sms_client_mt_pump(c,agent,port);
    if (c->job_kind || c->failed) return;
    gsm_link_sms_client_mo_pump(c,agent,port);
    if (c->job_kind || c->failed) return;
    scans(c);
    if (c->mo_scan_done && c->mt_scan_done && !c->mo.used && !c->mt.used &&
        !c->job_kind && !c->fetch_pending && c->now_ms>=c->rescan_ms) {
        c->mo_scan_done=c->mt_scan_done=0u;
        c->mo_cursor[0]=c->mt_cursor[0]=0;
        c->rescan_ms=c->now_ms+60000u;
    }
}
