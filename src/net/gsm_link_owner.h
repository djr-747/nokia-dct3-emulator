/* Internet handset-link worker owner (composition side).
 *
 * The composition owner — not the emulator threads — owns worker
 * lifecycle: it constructs this bundle once, polls it at control
 * boundaries, and tears it down.  The bundle holds the network agent
 * and its QUIC driver; the endpoint stays with the harness live peer
 * and is only passed in per poll.  No machine, DSP or firmware pointer
 * is stored or touched here.
 *
 * Opt-in: enabled == 0 leaves the bundle inert.  No socket is opened,
 * no handshake is attempted, the agent never leaves DOWN, and every
 * poll is a no-op returning 0.  Disabled networking therefore opens no
 * sockets and starts no worker, by construction.
 *
 * from_net consumption is the harness's job: it drains the endpoint
 * queue directly with gsm_link_ctrl_recv() and routes records through
 * the service ops.  The owner never intercepts emulator-bound traffic.
 */
#ifndef GSM_LINK_OWNER_H
#define GSM_LINK_OWNER_H

#include <stddef.h>
#include <stdint.h>

#include "net/gsm_link_agent.h"
#include "net/gsm_link_quic.h"
#include "net/gsm_link_sms_client.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct GsmLinkOwnerConfig {
    int enabled;
    GsmLinkQuicConfig quic;
    char device_id[129];
    char credential_id[129];
    uint8_t device_secret[32];
    uint64_t machine_epoch;
    /* Optional private per-profile journal. NULL database_path leaves SMS
     * unattached. The identity is pinned to device_id, never a slot/number.
     * Bind the endpoint SMS port before starting its worker. */
    GsmLinkStorageConfig sms_storage;
    /* Fixture-only transport override: when send != NULL the owner
     * skips quic_open (no sockets) and pumps the agent synchronously
     * through these ops instead of the QUIC driver.  All hooks but
     * send_datagram are required in that mode.  Never set in
     * production; the worker test uses it for socket-free threaded
     * fixtures. */
    GsmLinkTransportOps test_transport;
} GsmLinkOwnerConfig;

typedef struct GsmLinkOwner {
    int enabled;
    int external_transport;
    GsmLinkAgent agent;
    GsmLinkQuic quic;
    GsmLinkSmsClient sms;
    int sms_enabled;
} GsmLinkOwner;

/* Returns 0 on success (including disabled, which is valid and inert).
 * A bad hostname, unresolvable server or failed socket keeps the
 * bundle down without aborting: every later poll simply reports 0. */
int gsm_link_owner_init(GsmLinkOwner *owner,
                        const GsmLinkOwnerConfig *config);
void gsm_link_owner_shutdown(GsmLinkOwner *owner);
/* Owner-observed registration state at a control boundary. */
void gsm_link_owner_set_registration(GsmLinkOwner *owner, int ready,
                                     uint64_t machine_epoch);
/* One bounded pump.  Returns nonzero while the link is live. */
int gsm_link_owner_poll(GsmLinkOwner *owner, struct GsmLinkEndpoint *ep,
                        uint64_t now_ms);
int gsm_link_owner_live(const GsmLinkOwner *owner);

#ifdef __cplusplus
}
#endif

#endif /* GSM_LINK_OWNER_H */
