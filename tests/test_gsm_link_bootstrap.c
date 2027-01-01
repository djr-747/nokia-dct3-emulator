/* Composition/credential parser fixture. No socket or worker starts here.
 * Real coordinator clock binding is covered by the MT gateway fixture. */
#include "gsm_link_bootstrap.h"
#include "harness/scenarios/gsm_live_peer.h"
#include "harness/scenarios/gsm_live_peer_sms.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "link_test_tmpdir.h"
static unsigned attach_calls;
static int attach_ok=1;
int gsm_live_peer_sms_attach(GsmLivePeer *peer, GsmLivePeerSmsReadMonotonic clock, void *ctx)
{
    uint64_t now;
    ++attach_calls;
    assert(gsm_link_sms_port_enabled(&peer->link_endpoint.sms));
    assert(clock && clock(ctx,&now) && now>0u);
    return attach_ok && gsm_link_endpoint_enabled(&peer->link_endpoint);
}
static void secret_file(const char *path, int invalid)
{
    FILE *out=fopen(path,"w"); assert(out);
    for (unsigned i=0u;i<32u;++i) fprintf(out,"%02x%s",i,i%8u==7u ? "\n" : " ");
    if (invalid) fputs("bad",out);
    assert(!fclose(out)); assert(!chmod(path,0600));
}
int main(void)
{
    BootTraceConfig in={0}; GsmLinkOwnerConfig cfg;
    const char *error=NULL;
    assert(!boot_link_configure(&in,&cfg,&error) && !cfg.enabled && !error);
    in.gsm_link="1";
    assert(boot_link_configure(&in,&cfg,&error)<0 && error && !cfg.enabled);
    char dir[LINK_TEST_DIR_SIZE]; assert(link_test_tmpdir(dir,"link-bootstrap"));
    char key[256],db[256]; snprintf(key,sizeof key,"%s/key.hex",dir);
    snprintf(db,sizeof db,"%s/sms.sqlite3",dir); secret_file(key,0);
    in.gsm_link_device_id="test-device"; in.gsm_link_cred_id="test-credential";
    in.gsm_link_secret_file=key;
    assert(boot_link_configure(&in,&cfg,&error)==1 && cfg.enabled && !error);
    assert(!strcmp(cfg.quic.host,"127.0.0.1") && !strcmp(cfg.quic.sni,cfg.quic.host));
    assert(cfg.quic.port==4433u && cfg.machine_epoch==1u && !cfg.sms_storage.database_path);
    for (unsigned i=0u;i<32u;++i) assert(cfg.device_secret[i]==i);
    in.gsm_link_host="relay.example.invalid"; in.gsm_link_sni="tls.example.invalid";
    in.gsm_link_port="44399"; in.gsm_link_epoch="17"; in.gsm_link_sms_db=db;
    assert(boot_link_configure(&in,&cfg,&error)==1 && cfg.quic.port==44399u && cfg.machine_epoch==17u);
    assert(!strcmp(cfg.quic.host,in.gsm_link_host) && !strcmp(cfg.quic.sni,in.gsm_link_sni));
    assert(cfg.sms_storage.database_path==db && cfg.sms_storage.client);
    assert(cfg.sms_storage.worker_path &&
        !strcmp(cfg.sms_storage.worker_path,"tools/gsm_link_storage_worker.py"));
    GsmLivePeer peer={0};
    gsm_link_endpoint_init(&peer.link_endpoint);
    assert(!boot_link_bind_sms(&peer,&cfg,&error) && error && !gsm_link_sms_port_enabled(&peer.link_endpoint.sms));
    gsm_link_endpoint_set_enabled(&peer.link_endpoint,1);
    assert(boot_link_bind_sms(&peer,&cfg,&error) && !error);
    assert(gsm_link_sms_port_enabled(&peer.link_endpoint.sms) && peer.link_endpoint.sms.machine_epoch==17u);
    uint8_t first[16],second[16];
    assert(gsm_link_sms_ticket(&peer.link_endpoint.sms,first) && gsm_link_sms_ticket(&peer.link_endpoint.sms,second) && memcmp(first,second,sizeof first));
    attach_ok=0;
    assert(!boot_link_bind_sms(&peer,&cfg,&error) && error && !gsm_link_sms_port_enabled(&peer.link_endpoint.sms));
    attach_ok=1;
    const char *bad_ports[]={"0","-1","+3","65536","12junk","184467440737095516160"};
    for (unsigned i=0u;i<sizeof bad_ports/sizeof bad_ports[0];++i) {
        in.gsm_link_port=bad_ports[i];
        assert(boot_link_configure(&in,&cfg,&error)<0 && error && !cfg.enabled);
    }
    in.gsm_link_port="44399"; in.gsm_link_epoch="0";
    assert(boot_link_configure(&in,&cfg,&error)<0 && error && !cfg.enabled);
    in.gsm_link_epoch="1tail";
    assert(boot_link_configure(&in,&cfg,&error)<0 && error && !cfg.enabled);
    in.gsm_link_epoch="17"; secret_file(key,1);
    assert(boot_link_configure(&in,&cfg,&error)<0 && error && !cfg.enabled);
    secret_file(key,0); in.gsm_link_sms_db="0";
    assert(boot_link_configure(&in,&cfg,&error)==1 && !cfg.sms_storage.database_path);
    unsigned before=attach_calls;
    assert(boot_link_bind_sms(&peer,&cfg,&error) && attach_calls==before);
    assert(!unlink(key) && !rmdir(dir));
    puts("native link bootstrap: config/secret validation, explicit journal, pre-worker nonce/clock binding and failure cleanup PASS");
    return 0;
}
