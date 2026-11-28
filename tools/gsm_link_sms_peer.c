/* Scripted SMS counterpart: production QUIC worker and durable journal, no
 * emulator or private handset observations. Any generated recipient outcome
 * is explicitly a fixture action, not a handset RP acknowledgement proof.
 *
 * Usage: dct3_link_sms_peer [SMS-SUBMIT.tpdu ...] (max 16).
 * LINK_PEER_HOST/PORT/SNI/CA/DEVICE_ID/CRED_ID/SECRET_FILE match the voice peer.
 * LINK_PEER_SMS_DB is required; LINK_PEER_REPORT writes a content-free report.
 * LINK_PEER_WAIT_SECS defaults to 120 (1..600).
 * LINK_PEER_SMS_RECEIVE_COUNT defaults to 1 without submissions, otherwise 0.
 * LINK_PEER_SMS_OUTCOME is ack/defer/fail/uncertain (default ack).
 * LINK_PEER_SMS_DELAY_MS delays the scripted result (0..60000).
 * LINK_PEER_SMS_CAPTURE_DIR explicitly captures raw received fixture TPDUs.
 */
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef __APPLE__
#include <sys/random.h>
#endif
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "gsm/bts/gsm_link_endpoint.h"
#include "gsm/l3/gsm_sms.h"
#include "net/gsm_link_worker.h"

#define SUBMITS 16u
static volatile sig_atomic_t stopped;
static void stop_signal(int sig) { (void)sig; stopped=1; }

static const char *setting(const char *name,const char *fallback)
{
    const char *value=getenv(name);
    return value && *value ? value : fallback;
}

static int number(const char *name,unsigned fallback,unsigned maximum,unsigned *out)
{
    const char *s=getenv(name); uint64_t n=0;
    if (!s) { *out=fallback; return 1; }
    if (!*s) return 0;
    for (;*s;++s) {
        if (*s<'0' || *s>'9') return 0;
        n=n*10u+(unsigned)(*s-'0');
        if (n>maximum) return 0;
    }
    *out=(unsigned)n; return 1;
}

static int text(char *out,size_t capacity,const char *name,const char *fallback)
{
    const char *s=setting(name,fallback); size_t n=strlen(s);
    if (n>=capacity) return 0;
    memcpy(out,s,n+1u); return 1;
}

static int nibble(int c)
{
    if (c>='0' && c<='9') return c-'0';
    if (c>='a' && c<='f') return c-'a'+10;
    if (c>='A' && c<='F') return c-'A'+10;
    return -1;
}

static int secret(uint8_t out[32])
{
    FILE *f=fopen(setting("LINK_PEER_SECRET_FILE",""),"rb"); int ok=1,c;
    if (!f) return 0;
    for (unsigned i=0;i<32u;++i) {
        int hi=nibble(fgetc(f)),lo=nibble(fgetc(f));
        if (hi<0 || lo<0) { ok=0; break; }
        out[i]=(uint8_t)((hi<<4)|lo);
    }
    unsigned trailing=0;
    while ((c=fgetc(f))!=EOF) {
        if (++trailing>4u || (c!='\n' && c!='\r' && c!=' ' && c!='\t')) { ok=0; break; }
    }
    if (ferror(f)) ok=0;
    fclose(f); return ok;
}

static uint64_t milliseconds(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC,&t)) return 0;
    return (uint64_t)t.tv_sec*1000u+(uint64_t)t.tv_nsec/1000000u;
}

static int nonce(uint8_t out[16])
{
#ifdef __APPLE__
    arc4random_buf(out,16u);
    return 1;
#else
    unsigned at=0;
    while (at<16u) {
        ssize_t n=getrandom(out+at,16u-at,0);
        if (n<0 && errno==EINTR) continue;
        if (n<=0) return 0;
        at+=(unsigned)n;
    }
    return 1;
#endif
}

static int load_submit(const char *path,GsmLinkSmsRecord *record,uint64_t epoch)
{
    FILE *f=fopen(path,"rb"); GsmSmsSubmit decoded; size_t n; int extra,ok;
    if (!f) return 0;
    memset(record,0,sizeof *record);
    n=fread(record->tpdu,1,sizeof record->tpdu,f); extra=fgetc(f);
    ok=n && extra==EOF && !ferror(f) &&
        gsm_sms_submit_decode(record->tpdu,n,&decoded)==GSM_SMS_OK;
    fclose(f);
    record->tpdu_len=(uint16_t)n; record->machine_epoch=epoch;
    record->kind=GSM_LINK_SMS_MO_SUBMIT;
    return ok;
}

static int capture(unsigned index,const GsmLinkSmsRecord *record)
{
    const char *dir=getenv("LINK_PEER_SMS_CAPTURE_DIR"); char path[1024]; FILE *f;
    if (!dir || !*dir) return 1;
    int n=snprintf(path,sizeof path,"%s/received-%u.tpdu",dir,index);
    if (n<0 || (unsigned)n>=sizeof path) return 0;
    int fd=open(path,O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC,0600);
    if (fd<0) return 0;
    f=fdopen(fd,"wb");
    if (!f) { close(fd); return 0; }
    int ok=fwrite(record->tpdu,1,record->tpdu_len,f)==record->tpdu_len;
    if (fclose(f)) ok=0;
    return ok;
}

typedef struct Fixture {
    GsmLinkSmsRecord submitted[SUBMITS],incoming;
    unsigned submit_count,index,mo_state,accepted,received,mt_state;
    unsigned receive_count,outcome,delay_ms,failed;
    uint64_t incoming_at;
} Fixture;

static void ingress(Fixture *f,const GsmLinkSmsRecord *r,uint64_t now)
{
    if (r->kind==GSM_LINK_SMS_MT_DELIVER) {
        GsmSmsDeliver decoded;
        if (f->mt_state) {
            if (memcmp(r->id,f->incoming.id,16u) || memcmp(r->attempt,f->incoming.attempt,16u))
                f->failed=1;
            return;
        }
        if (f->received>=f->receive_count ||
            gsm_sms_deliver_decode(r->tpdu,r->tpdu_len,&decoded)!=GSM_SMS_OK ||
            !capture(f->received,r)) { f->failed=1; return; }
        f->incoming=*r; f->incoming.tpdu_len=0; f->mt_state=1; f->incoming_at=now;
        return;
    }
    if (f->index>=f->submit_count || !f->mo_state ||
        memcmp(r->id,f->submitted[f->index].id,16u)) { f->failed=1; return; }
    if (r->kind==GSM_LINK_SMS_MO_ACCEPTED) {
        if (f->mo_state==1u) { ++f->accepted; f->mo_state=2u; }
    } else f->failed=1;
}

static void progress(Fixture *f,GsmLinkSmsPort *port,uint64_t now)
{
    if (f->index<f->submit_count) {
        GsmLinkSmsRecord *r=&f->submitted[f->index];
        if (!f->mo_state) {
            if (gsm_link_sms_send(port,r)) f->mo_state=1u;
        } else if (f->mo_state==2u) {
            GsmLinkSmsRecord done=*r; done.kind=GSM_LINK_SMS_MO_AIR_DONE; done.tpdu_len=0;
            if (gsm_link_sms_send(port,&done)) { ++f->index; f->mo_state=0; }
        }
    }
    if (f->mt_state==1u && now-f->incoming_at>=f->delay_ms) {
        f->incoming.kind=(uint8_t)f->outcome;
        f->incoming.rp_cause=f->outcome==GSM_LINK_SMS_MT_FAILED ? 22u : 0u;
        if (gsm_link_sms_send(port,&f->incoming)) f->mt_state=2u;
    }
    if (f->mt_state==2u) {
        f->incoming.kind=GSM_LINK_SMS_MT_AIR_DONE; f->incoming.rp_cause=0;
        if (gsm_link_sms_send(port,&f->incoming)) { f->mt_state=0; ++f->received; }
    }
}

static int config(GsmLinkWorkerConfig *cfg,unsigned *seconds,unsigned *epoch)
{
    GsmLinkOwnerConfig *c=&cfg->owner; unsigned port;
    memset(cfg,0,sizeof *cfg);
    if (!number("LINK_PEER_PORT",4433u,65535u,&port) || !port ||
        !number("LINK_PEER_EPOCH",5u,UINT32_MAX,epoch) || !*epoch ||
        !number("LINK_PEER_WAIT_SECS",120u,600u,seconds) || !*seconds ||
        !text(c->quic.host,sizeof c->quic.host,"LINK_PEER_HOST","127.0.0.1") ||
        !text(c->quic.sni,sizeof c->quic.sni,"LINK_PEER_SNI",c->quic.host) ||
        !text(c->quic.ca_bundle_path,sizeof c->quic.ca_bundle_path,"LINK_PEER_CA","") ||
        !text(c->device_id,sizeof c->device_id,"LINK_PEER_DEVICE_ID","") || !c->device_id[0] ||
        !text(c->credential_id,sizeof c->credential_id,"LINK_PEER_CRED_ID","") || !c->credential_id[0] ||
        !secret(c->device_secret)) return 0;
    c->sms_storage.database_path=setting("LINK_PEER_SMS_DB","");
    if (!*c->sms_storage.database_path) return 0;
    c->sms_storage.worker_path="tools/gsm_link_storage_worker.py";
    c->sms_storage.client=1; c->quic.port=(uint16_t)port;
    c->machine_epoch=*epoch; c->enabled=1; return 1;
}

int main(int argc,char **argv)
{
    static GsmLinkWorker worker; static GsmLinkEndpoint endpoint; Fixture fixture={0};
    GsmLinkWorkerConfig cfg; uint8_t binding[16]; unsigned seconds,epoch; uint64_t complete_at=0;
    if (argc<1 || (unsigned)(argc-1)>SUBMITS || !config(&cfg,&seconds,&epoch) ||
        !number("LINK_PEER_SMS_RECEIVE_COUNT",argc==1 ? 1u : 0u,32u,&fixture.receive_count) ||
        !number("LINK_PEER_SMS_DELAY_MS",0,60000u,&fixture.delay_ms) || !nonce(binding)) {
        fprintf(stderr,"sms-peer: invalid configuration or credentials\n"); return 2;
    }
    const char *outcome=setting("LINK_PEER_SMS_OUTCOME","ack");
    if (!strcmp(outcome,"ack")) fixture.outcome=GSM_LINK_SMS_MT_HANDSET_ACKED;
    else if (!strcmp(outcome,"defer")) fixture.outcome=GSM_LINK_SMS_MT_DEFERRED;
    else if (!strcmp(outcome,"fail")) fixture.outcome=GSM_LINK_SMS_MT_FAILED;
    else if (!strcmp(outcome,"uncertain")) fixture.outcome=GSM_LINK_SMS_MT_UNCERTAIN;
    else { fprintf(stderr,"sms-peer: invalid scripted outcome\n"); return 2; }
    fixture.submit_count=(unsigned)(argc-1);
    if (!fixture.submit_count && !fixture.receive_count) {
        fprintf(stderr,"sms-peer: no fixture actions requested\n"); return 2;
    }
    for (unsigned i=0;i<fixture.submit_count;++i)
        if (!load_submit(argv[i+1u],&fixture.submitted[i],epoch)) {
            fprintf(stderr,"sms-peer: invalid submit fixture\n"); return 2;
        }
    umask(077);
    gsm_link_endpoint_init(&endpoint); gsm_link_endpoint_set_enabled(&endpoint,1);
    gsm_link_sms_port_bind(&endpoint.sms,epoch,binding);
    for (unsigned i=0;i<fixture.submit_count;++i)
        if (!gsm_link_sms_ticket(&endpoint.sms,fixture.submitted[i].id)) return 2;
    if (gsm_link_worker_start(&worker,&cfg,&endpoint)) {
        fprintf(stderr,"sms-peer: production worker startup failed\n"); return 2;
    }
    gsm_link_worker_set_registration(&worker,1,epoch); /* Scripted BTS fixture only. */
    gsm_link_sms_set_mt_ready(&endpoint.sms,fixture.receive_count!=0u);
    signal(SIGTERM,stop_signal); signal(SIGINT,stop_signal);
    uint64_t start=milliseconds();
    if (!start) fixture.failed=1;
    while (!stopped && !fixture.failed) {
        uint64_t now=milliseconds(); GsmLinkSmsRecord record; GsmLinkCtrlRecord control;
        if (!now || now-start>=(uint64_t)seconds*1000u) break;
        while (gsm_link_ctrl_recv(&endpoint,&control)) {
            /* This SMS-only counterpart cannot silently accept a voice leg. */
            if (control.kind==GSM_LINK_CTRL_PAGE) fixture.failed=1;
        }
        for (unsigned i=0;i<GSM_LINK_SMS_QUEUE && gsm_link_sms_recv(&endpoint.sms,&record);++i) {
            if (record.machine_epoch!=epoch) fixture.failed=1;
            else ingress(&fixture,&record,now);
        }
        if (fixture.failed) break;
        if (gsm_link_worker_live(&worker)) progress(&fixture,&endpoint.sms,now);
        if (fixture.index==fixture.submit_count && fixture.received==fixture.receive_count &&
            !fixture.mt_state) {
            if (!complete_at) complete_at=now;
            if (now-complete_at>=2000u) break;
        } else complete_at=0;
        struct timespec nap={0,5000000L}; nanosleep(&nap,NULL);
    }
    gsm_link_worker_stop(&worker); /* Post-join census only. */
    int passed=!stopped && !fixture.failed && complete_at &&
        fixture.index==fixture.submit_count && fixture.received==fixture.receive_count &&
        !worker.owner.sms.failed && !worker.owner.sms.mo.used && !worker.owner.sms.mt.used;
    const char *path=getenv("LINK_PEER_REPORT"); FILE *report=stdout;
    if (path && *path) report=fopen(path,"wx");
    if (!report) passed=0;
    else {
        int n=fprintf(report,"{\"passed\":%s,\"counterpart\":\"scripted-test-fixture\","
            "\"real_handset_receipt_proof\":false,\"submissions\":%u,\"accepted\":%u,"
            "\"received\":%u,\"scripted_outcome\":\"%s\",\"elapsed_ms\":%" PRIu64 "}\n",
            passed ? "true" : "false",fixture.submit_count,fixture.accepted,fixture.received,
            outcome,milliseconds()-start);
        int closed=report!=stdout ? fclose(report) : fflush(report);
        if (n<0 || closed) passed=0;
    }
    gsm_link_worker_shutdown(&worker);
    return passed ? 0 : 1;
}
