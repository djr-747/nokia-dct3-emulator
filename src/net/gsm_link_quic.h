/* Internet handset-link QUIC transport driver (client side).
 *
 * Implements GsmLinkTransportOps over the vendored quicly + picotls
 * (OpenSSL backend) stack.  The driver owns the UDP socket, the QUIC
 * connection, TLS state, separate control/SMS buffering and packet pacing. The
 * agent keeps owning protocol parsing and queues; the driver never
 * touches the endpoint except through the pointers each poll call
 * passes in, and it holds no machine, DSP or firmware pointer at all.
 *
 * Opt-in: no driver instance means no socket and no worker.  Creating
 * the driver opens nothing; the socket is created by open() and torn
 * down by close().  A failed or refused connection simply reads as
 * down; reconnects are the agent's handshake loop running again.
 *
 * Wire mapping: stream 0 carries authentication, registration and call control.
 * Stream 4 opens lazily when an attached SMS owner admits its first record;
 * its ingress and egress cannot consume control-stream capacity. The agent
 * enforces capability negotiation. QUIC DATAGRAM frames carry speech. ALPN is
 * exactly "dct3-link/1"; 0-RTT is never offered (no resumption token
 * is ever stored).  ECN feedback from quicly is currently not applied
 * to outgoing IP TOS (documented gap, harmless on loopback/LAN).
 *
 * Threading: single-threaded use only.  The owner polls at control
 * boundaries and on socket readability; next_wake_ms() tells the owner
 * the earliest QUIC timer so nothing polls per MCU instruction.
 * Application staging is bounded; QUIC stream buffers are created at connection
 * setup or the first SMS admission. TLS/QUIC internals manage their own storage.
 */
#ifndef GSM_LINK_QUIC_H
#define GSM_LINK_QUIC_H

#include <stddef.h>
#include <stdint.h>
#include <sys/socket.h>

#include "net/gsm_link_agent.h"
#include "picotls/openssl.h"
#include "quicly.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ALPN negotiated with the relay. */
#define GSM_LINK_QUIC_ALPN "dct3-link/1"
/* Egress stream backpressure cap (4 max-size records). */
#define GSM_LINK_QUIC_EGRESS_MAX (4u * (GSM_LINK_WIRE_MAX_RECORD + 4u))
/* Inbound stream drain cap per poll (one max-size record). */
#define GSM_LINK_QUIC_INGRESS_MAX (GSM_LINK_WIRE_MAX_RECORD + 4u)
/* Datagram staging ring. */
#define GSM_LINK_QUIC_DG_RING 8u
/* UDP scratch. */
#define GSM_LINK_QUIC_UDP_MAX 1280u
#define GSM_LINK_QUIC_UDP_BATCH 32u

typedef struct GsmLinkQuicConfig {
    char host[256];
    uint16_t port;
    char sni[256];
    /* Empty ca_bundle_path uses the host default CA paths. */
    char ca_bundle_path[512];
} GsmLinkQuicConfig;

/* Driver-owned clock for quicly (layout-compatible prefix of
 * quicly_now_t, plus a back-pointer). */
typedef struct GsmLinkQuicNow {
    void (*cb)(quicly_now_t *self, double *now);
    void *q;
} GsmLinkQuicNow;

/* Fixed-size driver state; the owner allocates it (static or
 * composition storage).  Pointers inside (OpenSSL store, quicly
 * connection) are worker-owned and torn down by close(). */
typedef struct GsmLinkQuic {
    GsmLinkQuicConfig config;
    int sock;
    int alpn_checked;
    struct sockaddr_storage server_addr;
    uint32_t server_addrlen;
    struct sockaddr_storage local_addr;
    uint32_t local_addrlen;
    quicly_context_t quic_ctx;
    ptls_context_t tls_ctx;
    ptls_openssl_verify_certificate_t verifier;
    void *cert_store;
    quicly_conn_t *conn;
    quicly_stream_t *ctl_stream;
    size_t stream_pending;
    quicly_stream_t *sms_stream;
    size_t sms_pending;
    uint64_t now_ms;
    uint64_t next_attempt_ms;
    int ever_attempted;
    int conn_dead;
    /* Staged inbound datagrams (callbacks have no agent pointer). */
    uint8_t dg_buf[GSM_LINK_QUIC_DG_RING][GSM_LINK_WIRE_DATAGRAM_MAX];
    unsigned dg_len[GSM_LINK_QUIC_DG_RING];
    unsigned dg_head;
    unsigned dg_tail;
    GsmLinkQuicNow now_cb;
    /* Observability (no payloads, no secrets). */
    uint64_t udp_rx;
    uint64_t udp_tx;
    uint64_t dg_rx_dropped;
    uint64_t conn_attempts;
    uint64_t conn_failures;
} GsmLinkQuic;

int gsm_link_quic_open(GsmLinkQuic *q, const GsmLinkQuicConfig *config);
void gsm_link_quic_close(GsmLinkQuic *q);
/* Transport ops bound to this driver (ctx = q). */
GsmLinkTransportOps gsm_link_quic_ops(GsmLinkQuic *q);
/* One bounded pump: UDP in, stream/datagram dispatch, agent step,
 * QUIC flush.  Requires non-NULL agent/ep; now_ms must be nonzero
 * (quicly asserts on a zero clock). */
void gsm_link_quic_poll(GsmLinkQuic *q, GsmLinkAgent *agent,
                        struct GsmLinkEndpoint *ep, uint64_t now_ms);
/* Earliest QUIC timer (for owner wake scheduling). */
uint64_t gsm_link_quic_next_wake_ms(GsmLinkQuic *q, uint64_t now_ms);
int gsm_link_quic_is_live(GsmLinkQuic *q);
/* Worker/transport owner only. Measured smoothed relay RTT in milliseconds,
 * rounded upward; zero until the first real sample or while disconnected. */
uint32_t gsm_link_quic_rtt_ms(GsmLinkQuic *q);

#ifdef __cplusplus
}
#endif

#endif /* GSM_LINK_QUIC_H */
