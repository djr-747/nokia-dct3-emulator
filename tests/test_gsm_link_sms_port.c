#include <assert.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "gsm/bts/gsm_link_endpoint.h"
#include "gsm/bts/gsm_link_sms_port.h"

static void queue_and_control(void)
{
    GsmLinkEndpoint endpoint; GsmLinkSmsRecord in={0},out;
    GsmLinkCtrlRecord control={0},received;
    uint8_t nonce[16]={1}, first[16];
    gsm_link_endpoint_init(&endpoint); gsm_link_endpoint_set_enabled(&endpoint,1);
    assert(!gsm_link_sms_send(&endpoint.sms,&in));
    gsm_link_sms_port_bind(&endpoint.sms,5u,nonce);
    assert(!gsm_link_sms_mt_ready(&endpoint.sms));
    gsm_link_sms_set_mt_ready(&endpoint.sms,1);
    assert(gsm_link_sms_mt_ready(&endpoint.sms));
    gsm_link_sms_set_mt_ready(&endpoint.sms,0);
    assert(!gsm_link_sms_mt_ready(&endpoint.sms));
    in.kind=GSM_LINK_SMS_MO_SUBMIT; in.machine_epoch=5u; in.tpdu_len=320u;
    memset(in.tpdu,0x42,sizeof in.tpdu);
    for (unsigned i=0;i<GSM_LINK_SMS_QUEUE;++i) {
        assert(gsm_link_sms_ticket(&endpoint.sms,in.id));
        if (!i) memcpy(first,in.id,sizeof first);
        in.tpdu[0]=(uint8_t)i; assert(gsm_link_sms_send(&endpoint.sms,&in));
    }
    assert(!gsm_link_sms_send(&endpoint.sms,&in));
    assert(gsm_link_sms_to_net_depth(&endpoint.sms)==GSM_LINK_SMS_QUEUE);
    control.kind=GSM_LINK_CTRL_CALL_CLEAR; control.payload_len=2u;
    control.payload[0]=1u; control.payload[1]=16u;
    assert(gsm_link_ctrl_send(&endpoint,&control));
    assert(gsm_link_ctrl_take(&endpoint,&received));
    assert(received.kind==GSM_LINK_CTRL_CALL_CLEAR && received.payload[1]==16u);
    assert(gsm_link_sms_peek(&endpoint.sms,&out) && !memcmp(out.id,first,sizeof first));
    assert(gsm_link_sms_to_net_depth(&endpoint.sms)==GSM_LINK_SMS_QUEUE);
    for (unsigned i=0;i<GSM_LINK_SMS_QUEUE;++i) {
        assert(gsm_link_sms_take(&endpoint.sms,&out));
        assert(out.tpdu_len==320u && out.tpdu[0]==i && out.tpdu[319]==0x42u);
    }
    assert(!gsm_link_sms_take(&endpoint.sms,&out));
    in.machine_epoch=4u; assert(!gsm_link_sms_send(&endpoint.sms,&in));
    in.machine_epoch=5u; in.kind=GSM_LINK_SMS_MT_DELIVER;
    assert(!gsm_link_sms_send(&endpoint.sms,&in)); /* Wrong direction. */
    assert(!gsm_link_sms_deliver(&endpoint.sms,&in)); /* No deadline. */
    memset(in.attempt,0xa7u,sizeof in.attempt);
    in.deadline_mono_ms=99u; assert(gsm_link_sms_deliver(&endpoint.sms,&in));
    assert(gsm_link_sms_recv(&endpoint.sms,&out));
    assert(out.deadline_mono_ms==99u && out.tpdu_len==320u &&
           !memcmp(out.attempt,in.attempt,sizeof in.attempt));
    in.kind=GSM_LINK_SMS_MO_SUBMIT;
    assert(!gsm_link_sms_send(&endpoint.sms,&in)); /* MO cannot borrow an MT attempt. */
    puts("SMS port: bounded FIFO, retained peek, direction/epoch/deadline checks, independent call control");
}

static void rollover_and_tickets(void)
{
    GsmLinkSmsPort port; GsmLinkSmsRecord record={0},out;
    uint8_t nonce[16]={0},id[16],other[16],zero[16]={0}; nonce[15]=1;
    gsm_link_sms_port_bind(&port,3u,nonce);
    assert(gsm_link_sms_ticket(&port,id) && memcmp(id,zero,16u));
    assert(gsm_link_sms_ticket(&port,other) && memcmp(id,other,16u));
    record.kind=GSM_LINK_SMS_MO_CANCELLED; record.machine_epoch=3u;
    memcpy(record.id,id,16u);
    port.to_net.read=port.to_net.write=UINT64_MAX-3u;
    for (unsigned i=0;i<32u;++i) {
        record.rp_cause=(uint8_t)i;
        assert(gsm_link_sms_send(&port,&record));
        assert(gsm_link_sms_take(&port,&out) && out.rp_cause==i);
        assert(!gsm_link_sms_to_net_depth(&port));
    }
    port.ticket_sequence=UINT64_MAX;
    assert(!gsm_link_sms_ticket(&port,id)); /* Never recycle a source ticket. */
    puts("SMS port: cursor rollover and nonrepeating source tickets");
}

static void memory_available_shape(void)
{
    GsmLinkSmsPort port; GsmLinkSmsRecord in={0},out;
    gsm_link_sms_port_bind(&port,3u,(uint8_t[]){1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0});
    in.kind=GSM_LINK_SMS_MO_MEMORY_AVAILABLE; in.machine_epoch=3u;
    in.tpdu_len=2u; in.tpdu[0]=6u; in.tpdu[1]=0xa7u;
    assert(gsm_link_sms_send(&port,&in) && gsm_link_sms_take(&port,&out));
    assert(out.kind==in.kind && out.tpdu_len==2u && !memcmp(out.tpdu,in.tpdu,2u));
    assert(!gsm_link_sms_deliver(&port,&in));
    in.tpdu_len=3u; assert(!gsm_link_sms_send(&port,&in));
    in.tpdu_len=1u; assert(!gsm_link_sms_send(&port,&in));
    in.tpdu_len=2u; in.tpdu[0]=0x86u; assert(!gsm_link_sms_send(&port,&in));
    in.tpdu[0]=6u; in.rp_cause=22u; assert(!gsm_link_sms_send(&port,&in));
    in.rp_cause=0u; in.attempt[0]=1u; assert(!gsm_link_sms_send(&port,&in));
    puts("SMS port: RP-SMMA is a strict MO-only operation with no MT attempt or private verdict");
}

typedef struct Race { GsmLinkSmsPort port; } Race;
static void *produce(void *ctx)
{
    Race *r=ctx; GsmLinkSmsRecord record={0};
    record.kind=GSM_LINK_SMS_MO_SUBMIT; record.machine_epoch=7u; record.tpdu_len=320u;
    for (uint32_t i=0;i<20000u;++i) {
        memcpy(record.tpdu,&i,sizeof i); memset(record.tpdu+4u,(uint8_t)i,316u);
        assert(gsm_link_sms_ticket(&r->port,record.id));
        while (!gsm_link_sms_send(&r->port,&record)) sched_yield();
    }
    return NULL;
}

static void concurrent_payloads(void)
{
    Race race; uint8_t nonce[16]={0x77}; pthread_t thread; GsmLinkSmsRecord record;
    gsm_link_sms_port_bind(&race.port,7u,nonce);
    assert(!pthread_create(&thread,NULL,produce,&race));
    for (uint32_t i=0;i<20000u;++i) {
        uint32_t serial;
        while (!gsm_link_sms_take(&race.port,&record)) sched_yield();
        memcpy(&serial,record.tpdu,sizeof serial); assert(serial==i);
        for (unsigned j=4u;j<320u;++j) assert(record.tpdu[j]==(uint8_t)i);
    }
    assert(!pthread_join(thread,NULL));
    puts("SMS port: release/acquire publication retains complete ordered TPDUs");
}

int main(void)
{
    queue_and_control(); rollover_and_tickets(); memory_available_shape(); concurrent_payloads(); return 0;
}
