/* Internet handset-link worker owner.  See gsm_link_owner.h. */
#include "net/gsm_link_owner.h"

#include <string.h>
#include <time.h>

#include "gsm/bts/gsm_link_endpoint.h"

/* Lifecycle only, before the network/emulator owners run. During operation
 * the client pump never waits for disk, readiness or process teardown. */
static int sms_start(GsmLinkOwner *owner, const GsmLinkOwnerConfig *config)
{
    GsmLinkStorageConfig cfg=config->sms_storage;
    struct timespec start, now, nap={0,1000000L};
    if (!cfg.database_path) return 1;
    if (cfg.device_id && strcmp(cfg.device_id,config->device_id)) return 0;
    cfg.client=1; cfg.device_id=config->device_id;
    if (clock_gettime(CLOCK_MONOTONIC,&start) ||
        gsm_link_sms_client_start(&owner->sms,&cfg,config->machine_epoch)) return 0;
    while (!owner->sms.storage.ready && !owner->sms.storage.failed) {
        gsm_link_storage_poll(&owner->sms.storage);
        if (clock_gettime(CLOCK_MONOTONIC,&now) ||
            (now.tv_sec-start.tv_sec)*1000+(now.tv_nsec-start.tv_nsec)/1000000>=5000) break;
        if (!owner->sms.storage.ready) nanosleep(&nap,NULL);
    }
    owner->sms_enabled=owner->sms.storage.ready && !owner->sms.storage.failed;
    return owner->sms_enabled;
}

int gsm_link_owner_init(GsmLinkOwner *owner,
                        const GsmLinkOwnerConfig *config)
{
    GsmLinkAgentConfig acfg;

    if (!owner || !config)
        return -1;
    memset(owner, 0, sizeof *owner);
    owner->enabled = config->enabled ? 1 : 0;
    if (!owner->enabled)
        return 0;
    memset(&acfg, 0, sizeof acfg);
    if (config->test_transport.send) {
        /* Fixture mode: no sockets, synchronous agent pump. */
        if (!config->test_transport.is_up ||
            !config->test_transport.close ||
            !config->test_transport.random_bytes) {
            memset(owner, 0, sizeof *owner);
            return -1;
        }
        owner->external_transport = 1;
        acfg.transport = config->test_transport;
    } else {
        if (gsm_link_quic_open(&owner->quic, &config->quic) != 0) {
            /* Failed open leaves the owner inert and safe to shut down. */
            memset(owner, 0, sizeof *owner);
            return -1;
        }
        acfg.transport = gsm_link_quic_ops(&owner->quic);
    }
    memcpy(acfg.device_id, config->device_id, sizeof acfg.device_id - 1u);
    acfg.device_id[sizeof acfg.device_id - 1u] = 0;
    memcpy(acfg.credential_id, config->credential_id,
           sizeof acfg.credential_id - 1u);
    acfg.credential_id[sizeof acfg.credential_id - 1u] = 0;
    memcpy(acfg.device_secret, config->device_secret,
           sizeof acfg.device_secret);
    acfg.machine_epoch = config->machine_epoch;
    if (!sms_start(owner,config)) {
        gsm_link_sms_client_stop(&owner->sms);
        gsm_link_quic_close(&owner->quic);
        memset(owner,0,sizeof *owner); return -1;
    }
    if (owner->sms_enabled) acfg.sms=gsm_link_sms_client_sink(&owner->sms);
    gsm_link_agent_init(&owner->agent, &acfg);
    gsm_link_agent_set_registration(&owner->agent, 0,
                                    config->machine_epoch);
    return 0;
}

void gsm_link_owner_shutdown(GsmLinkOwner *owner)
{
    if (!owner)
        return;
    if (!owner->enabled) {
        memset(owner, 0, sizeof *owner);
        return;
    }
    gsm_link_agent_shutdown(&owner->agent);
    gsm_link_quic_close(&owner->quic);
    gsm_link_sms_client_stop(&owner->sms);
    memset(owner, 0, sizeof *owner);
}

void gsm_link_owner_set_registration(GsmLinkOwner *owner, int ready,
                                     uint64_t machine_epoch)
{
    if (!owner || !owner->enabled)
        return;
    gsm_link_agent_set_registration(&owner->agent, ready, machine_epoch);
}

int gsm_link_owner_poll(GsmLinkOwner *owner, struct GsmLinkEndpoint *ep,
                        uint64_t now_ms)
{
    if (!owner || !owner->enabled || !ep)
        return 0;
    if (owner->external_transport) {
        /* Fixture mode: no socket work exists; step the agent only. */
        gsm_link_agent_step(&owner->agent, ep, now_ms);
    } else gsm_link_quic_poll(&owner->quic, &owner->agent, ep, now_ms);
    /* Control and media are serviced first; storage backpressure affects only
     * the separately owned SMS queues. No MCU/DSP scheduling changes. */
    if (owner->sms_enabled) gsm_link_sms_client_poll(&owner->sms,&owner->agent,&ep->sms,now_ms);
    return gsm_link_owner_live(owner);
}

int gsm_link_owner_live(const GsmLinkOwner *owner)
{
    if (!owner || !owner->enabled)
        return 0;
    if (owner->external_transport)
        return owner->agent.config.transport.is_up ?
                   owner->agent.config.transport.is_up(
                       owner->agent.config.transport.ctx) :
                   0;
    return gsm_link_quic_is_live((GsmLinkQuic *)&owner->quic);
}
