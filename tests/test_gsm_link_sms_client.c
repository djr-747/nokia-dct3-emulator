/* Durable native client + scripted network/BTS ports. These tests do not
 * substitute scripted acknowledgements for final handset qualification. */
#include <assert.h>
#include <dirent.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "net/gsm_link_sms_client.h"
#include "net/gsm_link_agent.h"
#include "gsm/bts/gsm_link_endpoint.h"
#include "link_test_tmpdir.h"

typedef struct Fixture {
    GsmLinkSmsClient client;
    GsmLinkAgent agent;
    GsmLinkEndpoint endpoint;
    GsmLinkWireMsg sent[32]; unsigned sent_count, control_count, random;
    char directory[LINK_TEST_DIR_SIZE], database[256];
    uint64_t now, epoch, session;
} Fixture;

static const uint8_t submit[]={1,0x5a,6,0x81,7,0,0x20,0,0,1,0x41};
static const uint8_t deliver[]={4,6,0x81,7,0,0x10,0,0,0x62,0x11,0x52,0x71,0,0,0,1,0x41};

static unsigned send_bytes(void *ctx,unsigned stream,const uint8_t *bytes,unsigned len)
{
    Fixture *f=ctx; unsigned at=0;
    while (at<len) {
        GsmLinkWireMsg m; assert(len-at>=4u);
        unsigned n=((unsigned)bytes[at]<<24)|((unsigned)bytes[at+1u]<<16)|
            ((unsigned)bytes[at+2u]<<8)|bytes[at+3u];
        assert(n+4u<=len-at && gsm_link_wire_parse(bytes+at,n+4u,&m));
        if (stream==4u) { assert(f->sent_count<32u); f->sent[f->sent_count++]=m; }
        else { assert(stream==0u); ++f->control_count; }
        at+=n+4u;
    }
    return len;
}
static int up(void *ctx) { (void)ctx; return 1; }
static void close_transport(void *ctx) { (void)ctx; }
static void random_bytes(void *ctx,uint8_t *out,unsigned len)
{
    Fixture *f=ctx;
    for (unsigned i=0;i<len;++i) out[i]=(uint8_t)++f->random;
}
static void tick(Fixture *f)
{
    ++f->now;
    gsm_link_sms_client_poll(&f->client,&f->agent,&f->endpoint.sms,f->now);
    gsm_link_agent_step(&f->agent,&f->endpoint,f->now);
    assert(!f->client.failed); usleep(1000u);
}
static void start(Fixture *f)
{
    GsmLinkStorageConfig cfg={0}; GsmLinkAgentConfig agent={0}; uint8_t nonce[16]={0x41};
    cfg.client=1; cfg.device_id="device-a"; cfg.worker_path="tools/gsm_link_storage_worker.py";
    cfg.database_path=f->database;
    assert(!gsm_link_sms_client_start(&f->client,&cfg,f->epoch));
    agent.machine_epoch=f->epoch; agent.transport.ctx=f; agent.transport.send=send_bytes;
    agent.transport.is_up=up; agent.transport.close=close_transport; agent.transport.random_bytes=random_bytes;
    agent.sms=gsm_link_sms_client_sink(&f->client);
    gsm_link_endpoint_init(&f->endpoint); gsm_link_endpoint_set_enabled(&f->endpoint,1);
    gsm_link_sms_port_bind(&f->endpoint.sms,f->epoch,nonce);
    gsm_link_agent_init(&f->agent,&agent);
    f->agent.phase=GSM_LINK_AGENT_READY; f->agent.have_session=f->agent.local_ready=1;
    f->agent.session_generation=f->session;
    f->agent.offered_caps=f->agent.granted_caps=GSM_LINK_WIRE_CLIENT_CAPABILITIES|GSM_LINK_WIRE_CAP_SMS;
    for (unsigned i=0;i<5000u && (!f->client.mo_scan_done || !f->client.mt_scan_done);++i) {
        tick(f);
        /* Recovery may have a real pending outcome that must be reconciled. */
        if (f->sent_count) break;
    }
    assert(f->client.storage.ready);
}
static void fresh(Fixture *f)
{
    memset(f,0,sizeof *f); f->epoch=7u; f->session=9u; f->now=1000u;
    assert(link_test_tmpdir(f->directory,"sms-client"));
    snprintf(f->database,sizeof f->database,"%s/client.sqlite",f->directory); start(f);
}
static void finish(Fixture *f)
{
    gsm_link_sms_client_stop(&f->client);
    DIR *dir=opendir(f->directory); struct dirent *entry; char path[512]; assert(dir);
    while ((entry=readdir(dir))) {
        if (!strcmp(entry->d_name,".") || !strcmp(entry->d_name,"..")) continue;
        snprintf(path,sizeof path,"%s/%s",f->directory,entry->d_name); assert(!unlink(path));
    }
    assert(!closedir(dir) && !rmdir(f->directory));
}
static GsmLinkWireMsg take(Fixture *f,GsmLinkWireType type)
{
    for (unsigned i=0;i<5000u && !f->sent_count;++i) tick(f);
    assert(f->sent_count && f->sent[0].type==type);
    GsmLinkWireMsg m=f->sent[0];
    memmove(f->sent,f->sent+1u,(--f->sent_count)*sizeof f->sent[0]); return m;
}
static GsmLinkWireMsg message(Fixture *f,GsmLinkWireType type,const char *op)
{
    GsmLinkWireMsg m={0}; m.type=type; m.has_op_id=1;
    snprintf(m.op_id,sizeof m.op_id,"%s",op); m.machine_epoch=f->epoch; m.session_generation=f->session;
    return m;
}
static void inject(Fixture *f,const GsmLinkWireMsg *m)
{
    uint8_t bytes[4100]; unsigned n=gsm_link_wire_build(m,bytes,sizeof bytes); assert(n);
    assert(gsm_link_agent_sms_inject(&f->agent,bytes,n));
}
static GsmLinkSmsRecord mo_kind(Fixture *f,int memory_available)
{
    GsmLinkSmsRecord r={0}; r.kind=GSM_LINK_SMS_MO_SUBMIT; r.machine_epoch=f->epoch;
    assert(gsm_link_sms_ticket(&f->endpoint.sms,r.id));
    memcpy(r.tpdu,submit,sizeof submit); r.tpdu_len=sizeof submit;
    if (memory_available) {
        r.kind=GSM_LINK_SMS_MO_MEMORY_AVAILABLE; r.tpdu_len=2u;
        r.tpdu[0]=6u; r.tpdu[1]=0xa7u;
    }
    assert(gsm_link_sms_send(&f->endpoint.sms,&r)); return r;
}
static GsmLinkSmsRecord mo(Fixture *f) { return mo_kind(f,0); }
static void sender_commits_and_retries(int memory_available)
{
    Fixture f; fresh(&f); GsmLinkSmsRecord source=mo_kind(&f,memory_available), received;
    GsmLinkWireType type=memory_available ? GSM_LINK_WIRE_SMS_MEMORY_AVAILABLE : GSM_LINK_WIRE_SMS_SUBMIT;
    GsmLinkWireMsg first=take(&f,type);
    f.now+=5000u;
    GsmLinkWireMsg retry=take(&f,type);
    assert(!strcmp(first.op_id,retry.op_id) &&
           !strcmp(first.body.sms_submit.tpdu_b64,retry.body.sms_submit.tpdu_b64));
    assert(!kill(f.client.storage.child,SIGSTOP));
    GsmLinkWireMsg accepted=message(&f,GSM_LINK_WIRE_SMS_ACCEPTED,first.op_id); inject(&f,&accepted);
    for (unsigned i=0;i<20u;++i) tick(&f);
    assert(!gsm_link_sms_recv(&f.endpoint.sms,&received));
    GsmLinkCtrlRecord call={0}; call.kind=GSM_LINK_CTRL_CALL_ORIGINATE;
    memcpy(call.payload,"700002",7u); call.payload_len=7u;
    assert(gsm_link_ctrl_send(&f.endpoint,&call)); unsigned before=f.control_count;
    tick(&f); assert(f.control_count>before); /* Client disk cannot hold call control. */
    assert(!kill(f.client.storage.child,SIGCONT));
    for (unsigned i=0;i<5000u && !gsm_link_sms_from_net_depth(&f.endpoint.sms);++i) tick(&f);
    assert(gsm_link_sms_recv(&f.endpoint.sms,&received) && received.kind==GSM_LINK_SMS_MO_ACCEPTED);
    assert(!memcmp(received.id,source.id,16u));
    source.kind=GSM_LINK_SMS_MO_AIR_DONE; source.tpdu_len=0u;
    assert(gsm_link_sms_send(&f.endpoint.sms,&source));
    for (unsigned i=0;i<5000u && f.client.mo.used;++i) tick(&f);
    assert(!f.client.mo.used && f.client.counters.mo_accepted==1u);
    finish(&f);
    puts("SMS client: durable sender result precedes BTS acceptance, stable retry, voice under client disk stall");
}
static void memory_notice_recovery(void)
{
    Fixture f; fresh(&f); GsmLinkSmsRecord source=mo_kind(&f,1), received;
    GsmLinkWireMsg first=take(&f,GSM_LINK_WIRE_SMS_MEMORY_AVAILABLE);
    unsigned before=f.client.counters.invalid;
    source.tpdu[1]^=1u; assert(gsm_link_sms_send(&f.endpoint.sms,&source)); tick(&f);
    assert(f.client.counters.invalid==before+1u && !f.sent_count);
    gsm_link_sms_client_stop(&f.client); ++f.epoch; ++f.session; start(&f);
    GsmLinkWireMsg replay=take(&f,GSM_LINK_WIRE_SMS_MEMORY_AVAILABLE);
    assert(!strcmp(replay.op_id,first.op_id) && f.client.mo.memory_available);
    GsmLinkWireMsg accepted=message(&f,GSM_LINK_WIRE_SMS_ACCEPTED,replay.op_id); inject(&f,&accepted);
    for (unsigned i=0;i<5000u && f.client.mo.used;++i) tick(&f);
    assert(!f.client.mo.used && !gsm_link_sms_recv(&f.endpoint.sms,&received));
    assert(!f.sent_count && !f.client.counters.mo_accepted);
    finish(&f);
    puts("SMS client: recovered RP-SMMA keeps its durable operation kind/ID and cannot complete a new air route");
}
static void cancelled_before_wire(void)
{
    Fixture f; fresh(&f); assert(!kill(f.client.storage.child,SIGSTOP));
    GsmLinkSmsRecord r=mo(&f);
    for (unsigned i=0;i<10u;++i) tick(&f);
    assert(f.client.job_kind && !f.sent_count);
    r.kind=GSM_LINK_SMS_MO_CANCELLED; r.tpdu_len=0u; assert(gsm_link_sms_send(&f.endpoint.sms,&r));
    assert(!kill(f.client.storage.child,SIGCONT));
    for (unsigned i=0;i<5000u && (f.client.mo.used || gsm_link_sms_to_net_depth(&f.endpoint.sms));++i) tick(&f);
    assert(!f.sent_count && !f.client.mo.used && !f.client.counters.mo_submitted);
    finish(&f);
    puts("SMS client: radio route cancellation during preparation cannot originate a new server submission");
}
static GsmLinkSmsRecord offer(Fixture *f,uint64_t remaining,int ready_at_reply)
{
    gsm_link_sms_set_mt_ready(&f->endpoint.sms,1);
    GsmLinkWireMsg fetch=take(f,GSM_LINK_WIRE_SMS_FETCH);
    gsm_link_sms_set_mt_ready(&f->endpoint.sms,ready_at_reply);
    GsmLinkWireMsg delivery=message(f,GSM_LINK_WIRE_SMS_RESULT,"11111111111111111111111111111111");
    delivery.body.sms_result.outcome=GSM_LINK_WIRE_SMS_DELIVERING;
    delivery.body.sms_result.has_tpdu=delivery.body.sms_result.has_cursor=1;
    delivery.body.sms_result.cursor=1u;
    assert(gsm_link_wire_base64_encode(deliver,sizeof deliver,delivery.body.sms_result.tpdu_b64,
        sizeof delivery.body.sms_result.tpdu_b64)>0);
    delivery.body.sms_result.has_attempt=delivery.body.sms_result.has_expires=1;
    strcpy(delivery.body.sms_result.attempt_id,"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa");
    delivery.body.sms_result.expires_utc_ms=UINT64_C(1795600000000);
    delivery.body.sms_result.has_remaining=delivery.body.sms_result.has_fetch=1;
    delivery.body.sms_result.remaining_ms=remaining;
    strcpy(delivery.body.sms_result.fetch_id,fetch.op_id);
    delivery.body.sms_result.fetch_id[0]=fetch.op_id[0]=='0' ? '1' : '0';
    inject(f,&delivery); tick(f); tick(f);
    assert(f->client.fetch_pending && !f->client.mt.used); /* A stale request cannot borrow this budget. */
    strcpy(delivery.body.sms_result.fetch_id,fetch.op_id); inject(f,&delivery);
    GsmLinkSmsRecord r={0};
    for (unsigned i=0;i<5000u && !gsm_link_sms_from_net_depth(&f->endpoint.sms) &&
            !(f->sent_count && f->sent[0].type==GSM_LINK_WIRE_SMS_RESULT);++i) tick(f);
    if (gsm_link_sms_from_net_depth(&f->endpoint.sms)) assert(gsm_link_sms_recv(&f->endpoint.sms,&r));
    return r;
}
static void recipient_journal_and_recovery(void)
{
    Fixture f; fresh(&f);
    for (unsigned i=0;i<10u;++i) tick(&f);
    assert(!f.sent_count); /* Public BTS readiness gates retrieval. */
    GsmLinkSmsRecord r=offer(&f,60000u,1);
    assert(r.kind==GSM_LINK_SMS_MT_DELIVER && r.tpdu_len==sizeof deliver && !memcmp(r.tpdu,deliver,sizeof deliver));
    assert(!f.sent_count && f.client.mt.authorized);
    GsmLinkSmsRecord ack=r; ack.kind=GSM_LINK_SMS_MT_HANDSET_ACKED; ack.tpdu_len=0u;
    ack.attempt[0]^=1u; assert(gsm_link_sms_send(&f.endpoint.sms,&ack));
    tick(&f); assert(!f.sent_count && !f.client.mt.outcome);
    ack.attempt[0]^=1u;
    assert(!kill(f.client.storage.child,SIGSTOP));
    assert(gsm_link_sms_send(&f.endpoint.sms,&ack));
    for (unsigned i=0;i<20u;++i) tick(&f);
    assert(!f.sent_count); /* No wire ACK before local journal commit. */
    assert(!kill(f.client.storage.child,SIGCONT));
    GsmLinkWireMsg result=take(&f,GSM_LINK_WIRE_SMS_RESULT);
    assert(result.body.sms_result.outcome==GSM_LINK_WIRE_SMS_HANDSET_ACKED);
    ack.kind=GSM_LINK_SMS_MT_AIR_DONE; assert(gsm_link_sms_send(&f.endpoint.sms,&ack)); tick(&f);
    /* Lose the server confirmation and restart the native owner. The real
     * receipt is recovered without publishing another payload to the BTS. */
    gsm_link_sms_client_stop(&f.client); f.sent_count=0u; ++f.session; ++f.epoch; start(&f);
    GsmLinkWireMsg recovered=take(&f,GSM_LINK_WIRE_SMS_RESULT);
    assert(!strcmp(result.op_id,recovered.op_id) && recovered.body.sms_result.outcome==GSM_LINK_WIRE_SMS_HANDSET_ACKED);
    assert(!gsm_link_sms_from_net_depth(&f.endpoint.sms));
    GsmLinkWireMsg confirm=message(&f,GSM_LINK_WIRE_SMS_RESULT,recovered.op_id);
    confirm.body.sms_result.outcome=GSM_LINK_WIRE_SMS_HANDSET_ACKED;
    confirm.body.sms_result.has_attempt=confirm.body.sms_result.confirmed=1;
    strcpy(confirm.body.sms_result.attempt_id,recovered.body.sms_result.attempt_id); inject(&f,&confirm);
    for (unsigned i=0;i<5000u && f.client.mt.used;++i) tick(&f);
    assert(!f.client.mt.used && !gsm_link_sms_from_net_depth(&f.endpoint.sms));
    finish(&f);
    puts("SMS client: exact attempt fencing, receipt commit before report, crash recovery without second radio delivery");
}
static void expired_during_storage(void)
{
    Fixture f; fresh(&f);
    GsmLinkSmsRecord r=offer(&f,1u,1);
    assert(!r.kind && !gsm_link_sms_from_net_depth(&f.endpoint.sms));
    GsmLinkWireMsg result=take(&f,GSM_LINK_WIRE_SMS_RESULT);
    assert(result.body.sms_result.outcome==GSM_LINK_WIRE_SMS_DEFERRED);
    assert(!f.client.counters.mt_published);
    finish(&f);
    puts("SMS client: expired request budget never publishes a BTS payload");
}
static void busy_after_retrieval(void)
{
    Fixture f; fresh(&f);
    GsmLinkSmsRecord r=offer(&f,60000u,0);
    assert(!r.kind && !f.client.mt.authorized && !gsm_link_sms_from_net_depth(&f.endpoint.sms));
    GsmLinkWireMsg result=take(&f,GSM_LINK_WIRE_SMS_RESULT);
    assert(result.body.sms_result.outcome==GSM_LINK_WIRE_SMS_DEFERRED);
    finish(&f);
    puts("SMS client: changed public BTS eligibility defers retrieval without radio authorization");
}
static void sender_horizon_and_late_acceptance(void)
{
    Fixture f; fresh(&f); GsmLinkSmsRecord source=mo(&f),received;
    GsmLinkWireMsg submitted=take(&f,GSM_LINK_WIRE_SMS_SUBMIT);
    f.now=f.client.mo.replay_deadline_ms+1u;
    for (unsigned i=0;i<5000u && !gsm_link_sms_from_net_depth(&f.endpoint.sms);++i) tick(&f);
    assert(!f.sent_count && gsm_link_sms_recv(&f.endpoint.sms,&received));
    assert(received.kind==GSM_LINK_SMS_MO_UNCERTAIN);
    /* A committed acceptance can still resolve uncertainty while the original
     * radio route remains live. It cannot be replaced with another SUBMIT. */
    GsmLinkWireMsg accepted=message(&f,GSM_LINK_WIRE_SMS_ACCEPTED,submitted.op_id); inject(&f,&accepted);
    for (unsigned i=0;i<5000u && !gsm_link_sms_from_net_depth(&f.endpoint.sms);++i) tick(&f);
    assert(gsm_link_sms_recv(&f.endpoint.sms,&received) && received.kind==GSM_LINK_SMS_MO_ACCEPTED);
    assert(!f.sent_count && !memcmp(source.id,received.id,16u));
    source.kind=GSM_LINK_SMS_MO_AIR_DONE; source.tpdu_len=0u;
    assert(gsm_link_sms_send(&f.endpoint.sms,&source));
    for (unsigned i=0;i<5000u && f.client.mo.used;++i) tick(&f);
    assert(!f.client.mo.used); finish(&f);
    puts("SMS client: replay horizon stops automatic submission; later genuine server acceptance remains reportable");
}
static void cancelled_after_submission(void)
{
    Fixture f; fresh(&f); GsmLinkSmsRecord source=mo(&f);
    GsmLinkWireMsg submitted=take(&f,GSM_LINK_WIRE_SMS_SUBMIT);
    source.kind=GSM_LINK_SMS_MO_CANCELLED; source.tpdu_len=0u;
    assert(gsm_link_sms_send(&f.endpoint.sms,&source));
    GsmLinkWireMsg accepted=message(&f,GSM_LINK_WIRE_SMS_ACCEPTED,submitted.op_id); inject(&f,&accepted);
    for (unsigned i=0;i<5000u && (f.client.mo.used || gsm_link_sms_to_net_depth(&f.endpoint.sms));++i) tick(&f);
    assert(!f.client.mo.used && !gsm_link_sms_from_net_depth(&f.endpoint.sms));
    assert(!f.client.counters.mo_accepted); finish(&f);
    puts("SMS client: late acceptance reconciles after route cancellation without inventing a radio completion");
}
int main(void)
{
    sender_commits_and_retries(0); sender_commits_and_retries(1); memory_notice_recovery(); cancelled_before_wire();
    recipient_journal_and_recovery(); expired_during_storage(); busy_after_retrieval();
    sender_horizon_and_late_acceptance(); cancelled_after_submission(); return 0;
}
