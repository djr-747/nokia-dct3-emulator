/* Native Internet link composition. Configuration runs before worker startup;
 * the opt-in protocol census runs after DSP join. No emulator tick reads
 * environment, credentials or storage here. */
#include "gsm_link_bootstrap.h"
#include "harness/scenarios/gsm_live_peer.h"
#include "harness/scenarios/gsm_live_peer_sms.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef __APPLE__
#include <sys/random.h>
#endif
#include <time.h>

void boot_link_sms_report(const struct GsmLivePeer *peer)
{
    const char *trace=getenv("DSP54_P1_STREAM_TRACE");
    if (!peer || !peer->initialized || !trace || !*trace || !strcmp(trace,"0")) return;
    const GsmMtSmsAdapter *a=&peer->mt_sms;
    fprintf(stderr,"[gsm-link-sms] BTS census peer=%u active=%u adapter=%u pure=%u "
        "abort=%u/%u payload=%u protocol=%u physical=%u pending=%u/%u "
        "ti=%u mr=%u tx=%u/%u rx=%u rr_stage=%u cp_offset=%zu/%zu "
        "last_ul=%u expected_ul=%u/%u seq=%llu floor=%llu\n",
        peer->state,peer->sms_link.mt.active,a->state,a->sms.state,
        a->aborting,a->abort_reason,a->payload_started,a->sms.state==GSM_MT_SMS_COMPLETE,a->transaction_complete,
        a->pending.pending,a->pending.kind,a->sms.cp_ti,a->sms.rp_mr,
        a->sms.tx_ns,a->sms.tx_next,a->sms.rx_next,a->sms.rr_stage,a->sms.tx_offset,a->sms.cp_len,
        a->sms_last_ul_fn,a->sms_expected_ul_valid,a->sms_expected_ul_fn,
        (unsigned long long)a->last_sequence,(unsigned long long)a->sms_ul_floor_event_seq);
}

static int read_secret(const char *path, uint8_t out[32])
{
    FILE *f;
    int c;
    unsigned n = 0u, hi = 1u, acc = 0u;

    if (!path || !path[0] || !out)
        return 0;
    f = fopen(path, "r");
    if (!f)
        return 0;
    while ((c = fgetc(f)) != EOF) {
        unsigned v;
        if (c == ' ' || c == '\t' || c == '\n' || c == '\r')
            continue;
        if (c >= '0' && c <= '9')
            v = (unsigned)(c - '0');
        else if (c >= 'a' && c <= 'f')
            v = (unsigned)(c - 'a') + 10u;
        else if (c >= 'A' && c <= 'F')
            v = (unsigned)(c - 'A') + 10u;
        else {
            fclose(f);
            return 0;
        }
        if (hi) {
            acc = v << 4;
            hi = 0u;
        } else {
            if (n >= 32u) {
                fclose(f);
                return 0;
            }
            out[n++] = (uint8_t)(acc | v);
            hi = 1u;
        }
    }
    fclose(f);
    return n == 32u && hi;
}

static int numeric(const char *text, uint64_t fallback, uint64_t limit, uint64_t *out)
{
    if (!text || !*text) { *out=fallback; return 1; }
    if (*text<'0' || *text>'9') return 0;
    char *end; errno=0;
    unsigned long long value=strtoull(text,&end,0);
    if (errno || *end || !value || value>limit) return 0;
    *out=(uint64_t)value; return 1;
}

static int fail(const char **error, const char *message)
{ if (error) *error=message; return -1; }

int boot_link_configure(const BootTraceConfig *in, GsmLinkOwnerConfig *cfg, const char **error)
{
    const char *host,*sni,*dev,*cred;
    uint64_t port,epoch;
    if (error) *error=NULL;
    if (!in || !cfg) return fail(error,"missing link composition configuration");
    memset(cfg,0,sizeof *cfg);
    if (!in->gsm_link || !in->gsm_link[0] || !strcmp(in->gsm_link,"0")) return 0;
    host=in->gsm_link_host && *in->gsm_link_host ? in->gsm_link_host : "127.0.0.1";
    sni=in->gsm_link_sni && *in->gsm_link_sni ? in->gsm_link_sni : host;
    dev=in->gsm_link_device_id; cred=in->gsm_link_cred_id;
    if (!dev || !*dev || !cred || !*cred)
        return fail(error,"need GSM_LINK_DEVICE_ID + GSM_LINK_CRED_ID");
    if (strlen(host)>=sizeof cfg->quic.host || strlen(sni)>=sizeof cfg->quic.sni ||
        strlen(dev)>=sizeof cfg->device_id || strlen(cred)>=sizeof cfg->credential_id)
        return fail(error,"link identity too long");
    if (!numeric(in->gsm_link_port,4433u,65535u,&port)) return fail(error,"bad GSM_LINK_PORT");
    if (!numeric(in->gsm_link_epoch,1u,UINT64_MAX,&epoch)) return fail(error,"bad GSM_LINK_EPOCH");
    if (in->gsm_link_ca && strlen(in->gsm_link_ca)>=sizeof cfg->quic.ca_bundle_path)
        return fail(error,"link CA path too long");
    if (!read_secret(in->gsm_link_secret_file,cfg->device_secret))
        return fail(error,"need GSM_LINK_SECRET_FILE with 64 hex digits");
    memcpy(cfg->quic.host,host,strlen(host)+1u); memcpy(cfg->quic.sni,sni,strlen(sni)+1u);
    memcpy(cfg->device_id,dev,strlen(dev)+1u); memcpy(cfg->credential_id,cred,strlen(cred)+1u);
    if (in->gsm_link_ca) memcpy(cfg->quic.ca_bundle_path,in->gsm_link_ca,strlen(in->gsm_link_ca)+1u);
    cfg->quic.port=(uint16_t)port; cfg->machine_epoch=epoch;
    if (in->gsm_link_sms_db && *in->gsm_link_sms_db && strcmp(in->gsm_link_sms_db,"0")) {
        cfg->sms_storage.database_path=in->gsm_link_sms_db;
        cfg->sms_storage.worker_path="tools/gsm_link_storage_worker.py";
        cfg->sms_storage.client=1;
    }
    cfg->enabled=1;
    return 1;
}

static int monotonic_ms(void *ctx, uint64_t *out)
{
    struct timespec time;
    (void)ctx;
    if (!out || clock_gettime(CLOCK_MONOTONIC,&time) || time.tv_sec<0 ||
        (uint64_t)time.tv_sec>(UINT64_MAX-999u)/1000u) return 0;
    *out=(uint64_t)time.tv_sec*1000u+(uint64_t)time.tv_nsec/1000000u;
    return 1;
}

int boot_link_bind_sms(GsmLivePeer *peer, const GsmLinkOwnerConfig *cfg, const char **error)
{
    uint8_t nonce[16];
    if (error) *error=NULL;
    if (!cfg || !peer) { fail(error,"missing SMS composition inputs"); return 0; }
    if (!cfg->sms_storage.database_path) return 1;
#ifdef __APPLE__
    arc4random_buf(nonce, sizeof nonce);
#else
    unsigned at=0u;
    while (at<sizeof nonce) {
        ssize_t got=getrandom(nonce+at,sizeof nonce-at,0);
        if (got<0 && errno==EINTR) continue;
        if (got<=0) { fail(error,"SMS nonce entropy unavailable"); return 0; }
        at+=(unsigned)got;
    }
#endif
    gsm_link_sms_port_bind(&peer->link_endpoint.sms,cfg->machine_epoch,nonce);
    if (!gsm_link_sms_port_enabled(&peer->link_endpoint.sms) ||
        !gsm_live_peer_sms_attach(peer,monotonic_ms,NULL)) {
        gsm_link_sms_port_bind(&peer->link_endpoint.sms,0u,NULL);
        fail(error,"SMS clock/port binding failed"); return 0;
    }
    return 1;
}
