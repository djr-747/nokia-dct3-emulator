/* Internet handset-link QUIC transport driver.  See gsm_link_quic.h. */
#include "net/gsm_link_quic.h"

#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <stdio.h>
#include <string.h>
#include <sys/uio.h>
#ifdef __APPLE__
#include <stdlib.h>
#else
#include <sys/random.h>
#endif
#include <unistd.h>

#include "gsm/bts/gsm_link_endpoint.h"
#include "quicly/defaults.h"
#include "quicly/sendstate.h"
#include "quicly/streambuf.h"
#include "picotls/openssl.h"
#include <openssl/x509_vfy.h>

static const char quic_alpn[] = GSM_LINK_QUIC_ALPN;
static ptls_iovec_t quic_alpn_list[1];
static const size_t quic_alpn_count = 1;

static void quic_now_cb(quicly_now_t *self, double *now)
{
    GsmLinkQuicNow *qn = (GsmLinkQuicNow *)self;
    GsmLinkQuic *q = (GsmLinkQuic *)qn->q;

    *now = (double)q->now_ms;
}

static void quic_on_destroy(quicly_stream_t *stream, quicly_error_t err)
{
    GsmLinkQuic *q = *(GsmLinkQuic **)quicly_get_data(stream->conn);

    /* Closing can destroy application streams before the connection itself is
     * released. The next poll must not retain the freed streambuf pointer. */
    if (q && q->ctl_stream == stream) {
        q->ctl_stream = NULL;
        q->stream_pending = 0u;
    }
    if (q && q->sms_stream == stream) {
        q->sms_stream = NULL;
        q->sms_pending = 0u;
    }
    quicly_streambuf_destroy(stream, err);
}

static void quic_on_send_shift(quicly_stream_t *stream, size_t delta)
{
    GsmLinkQuic *q = *(GsmLinkQuic **)quicly_get_data(stream->conn);

    if (q) {
        size_t *pending=stream->stream_id==4 ? &q->sms_pending : &q->stream_pending;
        if (delta>*pending) *pending=0u;
        else *pending-=delta;
    }
    quicly_streambuf_egress_shift(stream, delta);
}

static void quic_on_receive(quicly_stream_t *stream, size_t off,
                            const void *src, size_t len)
{
    /* ingress_receive closes the connection itself on failure. */
    (void)quicly_streambuf_ingress_receive(stream, off, src, len);
}

static const quicly_stream_callbacks_t quic_stream_cbs = {
    quic_on_destroy,
    quic_on_send_shift,
    quicly_streambuf_egress_emit,
    NULL,
    quic_on_receive,
    NULL,
};

static quicly_error_t quic_on_stream_open(quicly_stream_open_t *self,
                                            quicly_stream_t *stream)
{
    /* Fires for locally opened streams too: only peer-initiated
     * streams are reset (the relay has no reason to open any). */
    (void)self;
    if (quicly_stream_is_client_initiated(stream->stream_id))
        return 0;
    quicly_reset_stream(stream,
                        QUICLY_ERROR_FROM_APPLICATION_ERROR_CODE(0x100u));
    return 0;
}

static void quic_on_datagram(quicly_receive_datagram_frame_t *self,
                             quicly_conn_t *conn, ptls_iovec_t payload)
{
    GsmLinkQuic *q = *(GsmLinkQuic **)quicly_get_data(conn);
    (void)self;
    unsigned tail;

    if (!q || payload.len == 0u ||
        payload.len > GSM_LINK_WIRE_DATAGRAM_MAX)
        return;
    tail = (q->dg_tail + 1u) % GSM_LINK_QUIC_DG_RING;
    if (tail == q->dg_head) {
        q->dg_head = (q->dg_head + 1u) % GSM_LINK_QUIC_DG_RING;
        q->dg_rx_dropped++;
    }
    memcpy(q->dg_buf[q->dg_tail], payload.base, payload.len);
    q->dg_len[q->dg_tail] = (unsigned)payload.len;
    q->dg_tail = tail;
}

static quicly_stream_open_t quic_stream_open_cb = { quic_on_stream_open };
static quicly_receive_datagram_frame_t quic_dg_cb = { quic_on_datagram };

static unsigned quic_send_op(void *ctx, unsigned id,
                             const uint8_t *bytes, unsigned len)
{
    GsmLinkQuic *q=ctx; quicly_stream_t *stream; size_t *pending;
    if (!q || (id!=0u && id!=4u) || !bytes || !len || !q->conn || q->conn_dead) return 0;
    if (id==4u && !q->sms_stream) {
        if (!quicly_connection_is_ready(q->conn)) return 0;
        if (quicly_open_stream(q->conn,&q->sms_stream,0)!=0 || !q->sms_stream ||
            q->sms_stream->stream_id!=4 ||
            quicly_streambuf_create(q->sms_stream,sizeof(quicly_streambuf_t))!=0) {
            /* A partially created application stream cannot be silently reused.
             * Ordinary transport loss/reconnect reconciles the journaled op. */
            quicly_close(q->conn,0,""); q->conn_dead=1; return 0;
        }
        q->sms_stream->callbacks=&quic_stream_cbs;
    }
    stream=id ? q->sms_stream : q->ctl_stream;
    pending=id ? &q->sms_pending : &q->stream_pending;
    if (!stream || !quicly_sendstate_is_open(&stream->sendstate) ||
        len>GSM_LINK_QUIC_EGRESS_MAX-*pending) return 0;
    if (quicly_streambuf_egress_write(stream,bytes,len)!=0) return 0;
    quicly_stream_sync_sendbuf(stream,1); *pending+=len; return len;
}

static int quic_send_dg_op(void *ctx, const uint8_t *bytes, unsigned len)
{
    GsmLinkQuic *q = (GsmLinkQuic *)ctx;
    ptls_iovec_t vec;

    if (!q || !bytes || !len || len > GSM_LINK_WIRE_DATAGRAM_MAX)
        return 0;
    if (!q->conn || !quicly_connection_is_ready(q->conn))
        return 0;
    vec.base = (uint8_t *)bytes;
    vec.len = len;
    quicly_send_datagram_frames(q->conn, &vec, 1u);
    return 1;
}

static int quic_is_up_op(void *ctx)
{
    GsmLinkQuic *q = (GsmLinkQuic *)ctx;

    return q && q->conn && !q->conn_dead &&
               quicly_connection_is_ready(q->conn)
               ? 1
               : 0;
}

static void quic_close_op(void *ctx)
{
    GsmLinkQuic *q = (GsmLinkQuic *)ctx;

    if (!q || !q->conn || q->conn_dead)
        return;
    quicly_close(q->conn, 0, "");
    q->conn_dead = 1;
}

static void quic_random_op(void *ctx, uint8_t *out, unsigned len)
{
    (void)ctx;

    if (!out)
        return;
#ifdef __APPLE__
    arc4random_buf(out, len);
#else
    unsigned at = 0u;
    while (at < len) {
        ssize_t n = getrandom(out + at, len - at, 0);
        if (n <= 0)
            break;
        at += (unsigned)n;
    }
#endif
}

GsmLinkTransportOps gsm_link_quic_ops(GsmLinkQuic *q)
{
    GsmLinkTransportOps ops;

    memset(&ops, 0, sizeof ops);
    ops.ctx = q;
    ops.send = quic_send_op;
    ops.send_datagram = quic_send_dg_op;
    ops.is_up = quic_is_up_op;
    ops.close = quic_close_op;
    ops.random_bytes = quic_random_op;
    return ops;
}

static void quic_teardown_conn(GsmLinkQuic *q)
{
    if (q->conn) {
        quicly_free(q->conn);
        q->conn = NULL;
    }
    q->ctl_stream=q->sms_stream=NULL;
    q->stream_pending=q->sms_pending=0u;
    q->dg_head = q->dg_tail = 0u;
}

int gsm_link_quic_open(GsmLinkQuic *q, const GsmLinkQuicConfig *config)
{
    struct addrinfo hints;
    struct addrinfo *res = NULL;
    int sock = -1;
    int flags;
    socklen_t addrlen;

    if (!q || !config || !config->host[0])
        return -1;
    memset(q, 0, sizeof *q);
    q->sock = -1;
    memcpy(&q->config, config, sizeof q->config);
    if (!q->config.sni[0]) {
        size_t n = strlen(q->config.host);
        if (n >= sizeof q->config.sni)
            return -1;
        memcpy(q->config.sni, q->config.host, n + 1u);
    }

    memset(&hints, 0, sizeof hints);
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_DGRAM;
    {
        char port[8];
        snprintf(port, sizeof port, "%u", config->port);
        if (getaddrinfo(config->host, port, &hints, &res) != 0 ||
            !res)
            return -1;
    }
#ifdef __APPLE__
    sock = socket(res->ai_family, SOCK_DGRAM, 0);
#else
    sock = socket(res->ai_family, SOCK_DGRAM | SOCK_NONBLOCK, 0);
#endif
    if (sock < 0) {
        freeaddrinfo(res);
        return -1;
    }
    if (connect(sock, res->ai_addr, res->ai_addrlen) != 0) {
        close(sock);
        freeaddrinfo(res);
        return -1;
    }
    memcpy(&q->server_addr, res->ai_addr, res->ai_addrlen);
    q->server_addrlen = (uint32_t)res->ai_addrlen;
    freeaddrinfo(res);
    addrlen = sizeof q->local_addr;
    if (getsockname(sock, (struct sockaddr *)&q->local_addr, &addrlen) !=
        0) {
        close(sock);
        return -1;
    }
    q->local_addrlen = (uint32_t)addrlen;
    flags = fcntl(sock, F_GETFL, 0);
    if (flags < 0 || fcntl(sock, F_SETFL, flags | O_NONBLOCK) < 0) {
        close(sock);
        return -1;
    }
    q->sock = sock;

    /* TLS: OpenSSL backend, X.509 verification, ALPN dct3-link/1.
     * 0-RTT is never offered: resumption is neither stored nor asked
     * for (max_early_data_size stays 0). */
    memset(&q->tls_ctx, 0, sizeof q->tls_ctx);
    q->tls_ctx.random_bytes = ptls_openssl_random_bytes;
    q->tls_ctx.get_time = &ptls_get_time;
    q->tls_ctx.key_exchanges = ptls_openssl_key_exchanges;
    q->tls_ctx.cipher_suites = ptls_openssl_cipher_suites;
    quic_alpn_list[0].base = (uint8_t *)quic_alpn;
    quic_alpn_list[0].len = sizeof quic_alpn - 1u;
    q->tls_ctx.max_early_data_size = 0u;
    /* Installs the key-schedule hook that creates handshake packet
     * number spaces and crypto streams as keys are derived.  Without
     * this, the handshake produces bytes for epochs that have no
     * stream to carry them. */
    quicly_amend_ptls_context(&q->tls_ctx);
    q->cert_store = X509_STORE_new();
    if (!q->cert_store) {
        close(sock);
        q->sock = -1;
        return -1;
    }
    if (q->config.ca_bundle_path[0]) {
        if (X509_STORE_load_locations((X509_STORE *)q->cert_store,
                                      q->config.ca_bundle_path,
                                      NULL) != 1) {
            X509_STORE_free((X509_STORE *)q->cert_store);
            q->cert_store = NULL;
            close(sock);
            q->sock = -1;
            return -1;
        }
    } else if (X509_STORE_set_default_paths(
                   (X509_STORE *)q->cert_store) != 1) {
        X509_STORE_free((X509_STORE *)q->cert_store);
        q->cert_store = NULL;
        close(sock);
        q->sock = -1;
        return -1;
    }
    if (ptls_openssl_init_verify_certificate(
            &q->verifier, (X509_STORE *)q->cert_store) != 0) {
        X509_STORE_free((X509_STORE *)q->cert_store);
        q->cert_store = NULL;
        close(sock);
        q->sock = -1;
        return -1;
    }
    q->tls_ctx.verify_certificate = &q->verifier.super;

    /* QUIC context: spec defaults, plus our stream/datagram/TLS hooks
     * and driver-owned clock.  Congestion control, loss detection and
     * pacing stay at quicly defaults. */
    q->quic_ctx = quicly_spec_context;
    q->quic_ctx.tls = &q->tls_ctx;
    q->quic_ctx.transport_params.max_datagram_frame_size = 256u;
    q->quic_ctx.stream_open = &quic_stream_open_cb;
    q->quic_ctx.receive_datagram_frame = &quic_dg_cb;
    q->now_cb.cb = quic_now_cb;
    q->now_cb.q = q;
    q->quic_ctx.now = (quicly_now_t *)&q->now_cb;
    q->next_attempt_ms = 0u;
    return 0;
}

void gsm_link_quic_close(GsmLinkQuic *q)
{
    if (!q)
        return;
    if (q->conn) {
        if (!q->conn_dead)
            quicly_close(q->conn, 0, "");
        quic_teardown_conn(q);
    }
    if (q->sock > 0) {
        close(q->sock);
        q->sock = -1;
    }
    if (q->cert_store) {
        X509_STORE_free((X509_STORE *)q->cert_store);
        q->cert_store = NULL;
    }
    memset(&q->tls_ctx, 0, sizeof q->tls_ctx);
}

/* Attempt (or retry, at most every 5 s) the QUIC handshake. */
static void quic_maybe_connect(GsmLinkQuic *q)
{
    quicly_cid_plaintext_t cid;
    ptls_iovec_t token = {NULL, 0};
    ptls_handshake_properties_t hsprops;
    uint8_t rnd[8];
    quicly_error_t err;

    if (q->conn || q->sock <= 0)
        return;
    if (q->ever_attempted && q->now_ms < q->next_attempt_ms)
        return;
    q->ever_attempted = 1;
    q->next_attempt_ms = q->now_ms + 5000u;
    q->conn_attempts++;
    quic_random_op(q, rnd, sizeof rnd);
    memset(&cid, 0, sizeof cid);
    memcpy(&cid.master_id, rnd, sizeof cid.master_id);
    memset(&hsprops, 0, sizeof hsprops);
    hsprops.client.negotiated_protocols.list = quic_alpn_list;
    hsprops.client.negotiated_protocols.count = quic_alpn_count;
    err = quicly_connect(&q->conn, &q->quic_ctx, q->config.sni,
                         (struct sockaddr *)&q->server_addr,
                         (struct sockaddr *)&q->local_addr, &cid, token,
                         &hsprops, NULL, q);
    if (err != 0 || !q->conn) {
        q->conn = NULL;
        q->conn_failures++;
        return;
    }
    /* A fresh connection must not inherit the retired one's liveness fence. */
    q->conn_dead = 0;
    if (quicly_open_stream(q->conn, &q->ctl_stream, 0) != 0 ||
        !q->ctl_stream) {
        quic_teardown_conn(q);
        q->conn_failures++;
        return;
    }
    if (quicly_streambuf_create(q->ctl_stream,
                                sizeof(quicly_streambuf_t)) != 0) {
        quic_teardown_conn(q);
        q->conn_failures++;
        return;
    }
    q->alpn_checked = 0;
    q->ctl_stream->callbacks = &quic_stream_cbs;
}

static void quic_drop_conn(GsmLinkQuic *q)
{
    quic_teardown_conn(q);
}

/* Receive pending UDP and feed quicly (bounded per poll). */
static void quic_recv_udp(GsmLinkQuic *q)
{
    unsigned n;

    if (!q->conn)
        return;
    for (n = 0u; n < GSM_LINK_QUIC_UDP_BATCH; n++) {
        uint8_t buf[GSM_LINK_QUIC_UDP_MAX];
        struct sockaddr_storage src;
        socklen_t srclen = sizeof src;
        ssize_t got;
        quicly_decoded_packet_t decoded;
        size_t off = 0u;
        quicly_error_t err;

        got = recvfrom(q->sock, buf, sizeof buf, 0,
                       (struct sockaddr *)&src, &srclen);
        if (got <= 0)
            break;
        q->udp_rx++;
        if (quicly_decode_packet(&q->quic_ctx, &decoded, buf,
                                (size_t)got, &off) == SIZE_MAX)
            continue;
        err = quicly_receive(q->conn,
                             (struct sockaddr *)&q->local_addr,
                             (struct sockaddr *)&q->server_addr,
                             &decoded);
        if (err == QUICLY_ERROR_FREE_CONNECTION) {
            quic_drop_conn(q);
            break;
        }
    }
}

/* Flush pending QUIC bytes to UDP (bounded batches). */
static void quic_flush_udp(GsmLinkQuic *q)
{
    unsigned rounds;

    if (!q->conn)
        return;
    for (rounds = 0u; rounds < 4u; rounds++) {
        struct iovec datagrams[GSM_LINK_QUIC_UDP_BATCH];
        uint8_t buf[GSM_LINK_QUIC_UDP_BATCH * GSM_LINK_QUIC_UDP_MAX];
        size_t num = GSM_LINK_QUIC_UDP_BATCH;
        quicly_address_t dest;
        quicly_address_t src;
        quicly_error_t err;
        size_t i;

        memcpy(&dest, &q->server_addr, sizeof dest);
        memcpy(&src, &q->local_addr, sizeof src);
        err = quicly_send(q->conn, &dest, &src, datagrams, &num, buf,
                          sizeof buf);
        if (err == QUICLY_ERROR_FREE_CONNECTION) {
            quic_drop_conn(q);
            return;
        }
        if (err != 0)
            return;
        for (i = 0u; i < num; i++) {
            /* The socket already has a peer. Darwin rejects an explicit
             * destination on a connected UDP socket with EISCONN. */
            ssize_t sent = send(q->sock, datagrams[i].iov_base,
                                datagrams[i].iov_len, 0);
            if (sent > 0)
                q->udp_tx++;
            else if (sent < 0 &&
                     (errno == EAGAIN || errno == EWOULDBLOCK))
                return;
        }
        if (num < GSM_LINK_QUIC_UDP_BATCH)
            return;
    }
}

void gsm_link_quic_poll(GsmLinkQuic *q, GsmLinkAgent *agent,
                        struct GsmLinkEndpoint *ep, uint64_t now_ms)
{
    unsigned drained = 0u;

    if (!q || !agent || !ep)
        return;
    q->now_ms = now_ms;
    if (q->sock <= 0)
        return;
    quic_maybe_connect(q);
    quic_recv_udp(q);
    /* Enforce the spec ALPN once the handshake completes: a server
     * that did not negotiate dct3-link/1 is not our relay. */
    if (q->conn && !q->conn_dead &&
        quicly_connection_is_ready(q->conn) && !q->alpn_checked) {
        const char *alpn =
            ptls_get_negotiated_protocol(quicly_get_tls(q->conn));
        q->alpn_checked = 1;
        if (!alpn || strcmp(alpn, GSM_LINK_QUIC_ALPN) != 0) {
            quicly_close(q->conn, 0, "");
            quic_teardown_conn(q);
        }
    }
    /* Drain stream-0 ingress into the agent (bounded per poll). */
    if (q->conn && q->ctl_stream) {
        while (drained < GSM_LINK_QUIC_INGRESS_MAX) {
            ptls_iovec_t got =
                quicly_streambuf_ingress_get(q->ctl_stream);
            unsigned n;
            if (got.len == 0u)
                break;
            n = got.len > GSM_LINK_QUIC_INGRESS_MAX - drained
                    ? GSM_LINK_QUIC_INGRESS_MAX - drained
                    : (unsigned)got.len;
            gsm_link_agent_inject(agent, 0u, got.base, n);
            /* ingress_shift also releases flow-control credit. */
            quicly_streambuf_ingress_shift(q->ctl_stream, n);
            drained += n;
            if (n < got.len)
                break;
        }
    }
    /* SMS has its own bounded admission and never consumes control capacity. */
    if (q->conn && q->sms_stream) {
        unsigned budget=GSM_LINK_QUIC_INGRESS_MAX;
        while (budget) {
            ptls_iovec_t got=quicly_streambuf_ingress_get(q->sms_stream);
            unsigned n=gsm_link_agent_sms_capacity(agent);
            if (!got.len || !n) break;
            if (n>budget) n=budget;
            if (n>got.len) n=(unsigned)got.len;
            if (!gsm_link_agent_sms_inject(agent,got.base,n)) break;
            quicly_streambuf_ingress_shift(q->sms_stream,n); budget-=n;
        }
    }
    /* Drain staged datagrams into the agent. */
    while (q->dg_head != q->dg_tail) {
        unsigned idx = q->dg_head;
        gsm_link_agent_inject_datagram(agent, q->dg_buf[idx],
                                       q->dg_len[idx]);
        q->dg_head = (q->dg_head + 1u) % GSM_LINK_QUIC_DG_RING;
    }
    gsm_link_agent_step(agent, ep, now_ms);
    quic_flush_udp(q);
}

uint64_t gsm_link_quic_next_wake_ms(GsmLinkQuic *q, uint64_t now_ms)
{
    int64_t t;

    if (!q || q->sock <= 0)
        return now_ms;
    if (!q->conn)
        return q->ever_attempted ? q->next_attempt_ms : now_ms;
    t = quicly_get_first_timeout(q->conn);
    if (t < 0)
        return now_ms;
    return (uint64_t)t;
}

int gsm_link_quic_is_live(GsmLinkQuic *q)
{
    return quic_is_up_op(q);
}

uint32_t gsm_link_quic_rtt_ms(GsmLinkQuic *q)
{
    quicly_stats_t stats;
    if (!quic_is_up_op(q) || quicly_get_stats(q->conn, &stats) != 0 ||
        !(stats.rtt.latest > 0.0f) || !(stats.rtt.smoothed > 0.0f))
        return 0u;
    /* Keep the millisecond conversion bounded; the endpoint applies its
     * separate, smaller playout-delay limit. */
    if (stats.rtt.smoothed >= 60000.0f) return 60000u;
    uint32_t ms = (uint32_t)stats.rtt.smoothed;
    return ms + ((float)ms < stats.rtt.smoothed);
}
