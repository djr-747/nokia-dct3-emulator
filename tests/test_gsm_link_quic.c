/* QUIC lifecycle, opt-in, hostname validation and real TLS/relay fixtures.
 * Measured RTT is unavailable until a live connection has a real sample. */
#include <assert.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <unistd.h>

#include <openssl/bio.h>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/x509.h>

#include "gsm/bts/gsm_link_endpoint.h"
#include "net/gsm_link_agent.h"
#include "net/gsm_link_crypto.h"
#include "net/gsm_link_owner.h"
#include "net/gsm_link_quic.h"
#include "quicly/defaults.h"
#include "quicly/streambuf.h"
#include "test_localhost_pem.h"

static void test_disabled(void)
{
    GsmLinkQuic q;
    GsmLinkTransportOps ops;
    uint8_t byte = 0xAAu;

    memset(&q, 0, sizeof q);
    q.sock = -1;
    ops = gsm_link_quic_ops(&q);
    assert(ops.ctx == &q);
    assert(ops.send && ops.send_datagram && ops.is_up && ops.close &&
           ops.random_bytes);
    assert(!ops.is_up(ops.ctx));
    assert(ops.send(ops.ctx, 0u, &byte, 1u) == 0u);
    assert(!ops.send_datagram(ops.ctx, &byte, 1u));
    assert(!gsm_link_quic_is_live(&q));
    assert(!gsm_link_quic_rtt_ms(&q));
    assert(gsm_link_quic_next_wake_ms(&q, 1000u) == 1000u);
    ops.close(ops.ctx);
    gsm_link_quic_close(&q);
    gsm_link_quic_close(NULL);
    gsm_link_quic_poll(NULL, NULL, NULL, 0u);
    printf("link_quic: disabled ok\n");
}

static void test_bad_host(void)
{
    GsmLinkQuic q;
    GsmLinkQuicConfig cfg;

    memset(&q, 0, sizeof q);
    memset(&cfg, 0, sizeof cfg);
    memcpy(cfg.host, "nonexistent.invalid", 20u);
    cfg.port = 443u;
    assert(gsm_link_quic_open(&q, &cfg) != 0);
    assert(q.sock < 0);
    assert(gsm_link_quic_open(NULL, &cfg) != 0);
    assert(gsm_link_quic_open(&q, NULL) != 0);
    printf("link_quic: bad host ok\n");
}

/* Unroutable documentation address: handshake never completes, the
 * stack keeps reporting down, and teardown is clean. */
static void test_unreachable(void)
{
    GsmLinkQuic q;
    GsmLinkEndpoint ep;
    GsmLinkAgent agent;
    GsmLinkAgentConfig acfg;
    GsmLinkQuicConfig cfg;
    GsmLinkTransportOps ops;
    unsigned i;

    memset(&q, 0, sizeof q);
    memset(&cfg, 0, sizeof cfg);
    memcpy(cfg.host, "192.0.2.1", 10u);
    cfg.port = 443u;
    assert(gsm_link_quic_open(&q, &cfg) == 0);
    assert(q.sock >= 0);
    /* Second open on the same state is a fresh start, not a leak. */
    assert(gsm_link_quic_open(&q, &cfg) == 0);

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    memset(&acfg, 0, sizeof acfg);
    memcpy(acfg.credential_id, "cred-1", 7u);
    acfg.machine_epoch = 5u;
    ops = gsm_link_quic_ops(&q);
    acfg.transport = ops;
    gsm_link_agent_init(&agent, &acfg);
    gsm_link_agent_set_registration(&agent, 1, 5u);
    for (i = 0u; i < 30u; i++)
        gsm_link_quic_poll(&q, &agent, &ep, 1000u + i * 1000u);
    assert(!gsm_link_quic_is_live(&q));
    assert(!ops.is_up(ops.ctx));
    assert(gsm_link_agent_phase(&agent) == GSM_LINK_AGENT_DOWN);
    assert(q.conn_attempts >= 1u);
    {
        /* Handshake loss timers fire immediately: the owner must
         * poll again right away, not sleep past them. */
        uint64_t wake = gsm_link_quic_next_wake_ms(&q, 31000u);
        assert(wake <= 31000u);
    }
    gsm_link_quic_close(&q);
    assert(q.sock < 0);
    assert(q.conn == NULL);
    gsm_link_quic_close(&q);
    printf("link_quic: unreachable ok\n");
}

/* Embedded localhost test credentials (test-only, committed).
 * Generated once with: openssl req -x509 -newkey rsa:2048 -days 3650
 * -subj "/CN=localhost" -addext "subjectAltName=DNS:localhost,IP:127.0.0.1"
 */
/* Minimal in-process relay: terminates QUIC+TLS with the test cert,
 * speaks just enough wire (WELCOME / REGISTERED / STATUS ringing /
 * ERROR unsupported) to drive one MO leg, and echoes validated speech
 * datagrams with the direction flipped. */
typedef struct QeSrv {
    int sock;
    struct sockaddr_storage addr;
    socklen_t addrlen;
    struct sockaddr_storage cli;
    socklen_t clilen;
    int cli_known;
    quicly_context_t ctx;
    ptls_context_t tls;
    ptls_openssl_sign_certificate_t signer;
    X509 *cert;
    EVP_PKEY *pkey;
    unsigned char *der;
    int derlen;
    ptls_iovec_t der_vec;
    quicly_conn_t *conn;
    quicly_stream_t *stream0;
    GsmLinkQuicNow now_cb;
    uint64_t now_ms;
    uint64_t rng;
    uint64_t udp_rx;
    uint64_t udp_rx_err;
    int64_t last_err;
    uint64_t session;
    char call_id[33];
    int have_call;
    int saw_originate;
    int saw_connected;
    int saw_clear;
    int saw_ul;
    uint8_t inbuf[65536];
    unsigned in_len;
    uint8_t dg_ring[8][GSM_LINK_WIRE_DATAGRAM_MAX];
    unsigned dg_len[8];
    unsigned dg_head;
    unsigned dg_tail;
} QeSrv;

static void qe_now_cb(quicly_now_t *self, double *now)
{
    GsmLinkQuicNow *qn = (GsmLinkQuicNow *)self;
    QeSrv *srv = (QeSrv *)qn->q;

    *now = (double)srv->now_ms;
}

static uint64_t qe_rand(QeSrv *srv)
{
    uint64_t x = srv->rng ? srv->rng : 0x9E3779B97F4A7C15ull;

    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    srv->rng = x;
    return x * 0x2545F4914F6CD1Dull;
}

static void qe_srv_on_destroy(quicly_stream_t *stream, quicly_error_t err)
{
    quicly_streambuf_destroy(stream, err);
}

static void qe_srv_on_shift(quicly_stream_t *stream, size_t delta)
{
    quicly_streambuf_egress_shift(stream, delta);
}

static void qe_srv_on_receive(quicly_stream_t *stream, size_t off,
                              const void *src, size_t len)
{
    (void)quicly_streambuf_ingress_receive(stream, off, src, len);
}

static const quicly_stream_callbacks_t qe_srv_stream_cbs = {
    qe_srv_on_destroy,
    qe_srv_on_shift,
    quicly_streambuf_egress_emit,
    NULL,
    qe_srv_on_receive,
    NULL,
};

static quicly_error_t qe_srv_on_stream_open(quicly_stream_open_t *self,
                                            quicly_stream_t *stream)
{
    QeSrv *srv = *(QeSrv **)quicly_get_data(stream->conn);
    (void)self;
    if (!srv || !quicly_stream_is_client_initiated(stream->stream_id))
        return 0;
    if (stream->stream_id == 0)
        srv->stream0 = stream;
    if (quicly_streambuf_create(stream, sizeof(quicly_streambuf_t)) != 0)
        return PTLS_ERROR_NO_MEMORY;
    stream->callbacks = &qe_srv_stream_cbs;
    return 0;
}

static void qe_srv_on_datagram(quicly_receive_datagram_frame_t *self,
                               quicly_conn_t *conn, ptls_iovec_t payload)
{
    GsmLinkWireDatagram dg;
    QeSrv *srv;
    ptls_iovec_t echo;

    (void)self;
    srv = *(QeSrv **)quicly_get_data(conn);
    if (!srv || !srv->conn)
        return;
    if (!gsm_link_wire_unpack_datagram(payload.base,
                                       (unsigned)payload.len, &dg))
        return;
    if (dg.direction != GSM_LINK_WIRE_DIR_UPLINK)
        return;
    /* Echo with the direction flipped; the agent validates membership,
     * epoch, generation, window and timestamp on receipt. */
    if (payload.len > GSM_LINK_WIRE_DATAGRAM_MAX)
        return;
    memcpy(srv->dg_ring[srv->dg_tail], payload.base, payload.len);
    srv->dg_ring[srv->dg_tail][2] = (uint8_t)GSM_LINK_WIRE_DIR_DOWNLINK;
    srv->dg_len[srv->dg_tail] = (unsigned)payload.len;
    srv->dg_tail = (srv->dg_tail + 1u) % 8u;
    if (dg.kind == GSM_LINK_WIRE_FRAME_SPEECH)
        srv->saw_ul = 1;
    echo.base = srv->dg_ring[(srv->dg_tail + 7u) % 8u];
    echo.len = payload.len;
    quicly_send_datagram_frames(srv->conn, &echo, 1u);
}

static quicly_receive_datagram_frame_t qe_srv_dg_cb = { qe_srv_on_datagram };
static quicly_stream_open_t qe_srv_stream_open_cb = { qe_srv_on_stream_open };

static int qe_srv_on_hello(ptls_on_client_hello_t *self, ptls_t *tls,
                           ptls_on_client_hello_parameters_t *params)
{
    size_t i;
    static const char want[] = GSM_LINK_QUIC_ALPN;

    (void)self;
    for (i = 0u; i < params->negotiated_protocols.count; i++) {
        ptls_iovec_t p = params->negotiated_protocols.list[i];
        if (p.len == sizeof want - 1u &&
            memcmp(p.base, want, sizeof want - 1u) == 0)
            return ptls_set_negotiated_protocol(tls, want,
                                                sizeof want - 1u);
    }
    return 0;
}

static ptls_on_client_hello_t qe_srv_hello_cb = { qe_srv_on_hello };

static void qe_msg_base(QeSrv *srv, GsmLinkWireMsg *m,
                        GsmLinkWireType type, uint64_t session)
{
    uint8_t bin[16];
    uint64_t r0 = qe_rand(srv);
    uint64_t r1 = qe_rand(srv);

    memcpy(bin, &r0, 8u);
    memcpy(bin + 8u, &r1, 8u);
    memset(m, 0, sizeof *m);
    m->type = type;
    gsm_link_crypto_hex32(bin, m->op_id);
    m->has_op_id = 1;
    m->session_generation = session;
    m->machine_epoch = 1u;
}

static void qe_respond(QeSrv *srv, const GsmLinkWireMsg *m)
{
    uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 4u];
    unsigned n;

    if (!srv->stream0)
        return;
    n = gsm_link_wire_build(m, frame, sizeof frame);
    assert(n > 0u);
    assert(quicly_streambuf_egress_write(srv->stream0, frame, n) == 0);
    quicly_stream_sync_sendbuf(srv->stream0, 1);
}

/* Minimal relay logic: handshake, one MO leg, SMS refusal. */
static void qe_dispatch(QeSrv *srv, const GsmLinkWireMsg *m)
{
    GsmLinkWireMsg r;

    switch (m->type) {
    case GSM_LINK_WIRE_AUTH:
        qe_msg_base(srv, &r, GSM_LINK_WIRE_WELCOME, 0u);
        memcpy(r.body.welcome.device_id, "dev-1", 6u);
        memcpy(r.body.welcome.extension, "700001", 7u);
        r.body.welcome.session_generation = srv->session;
        r.body.welcome.lease_seconds = 90u;
        r.body.welcome.capabilities_granted =
            GSM_LINK_WIRE_CAP_VOICE | GSM_LINK_WIRE_CAP_MEDIA_FR;
        qe_respond(srv, &r);
        break;
    case GSM_LINK_WIRE_REGISTER:
        qe_msg_base(srv, &r, GSM_LINK_WIRE_REGISTERED, srv->session);
        r.body.registered.session_generation = srv->session;
        r.body.registered.lease_seconds = 90u;
        r.body.registered.services_granted = GSM_LINK_WIRE_CAP_VOICE;
        qe_respond(srv, &r);
        break;
    case GSM_LINK_WIRE_CALL_ORIGINATE:
        memcpy(srv->call_id,
               "cccccccccccccccccccccccccccccccc", 32u);
        srv->call_id[32] = 0;
        srv->have_call = 1;
        qe_msg_base(srv, &r, GSM_LINK_WIRE_CALL_STATUS, srv->session);
        memcpy(r.body.status.call_id, srv->call_id, 32u);
        r.body.status.progress = GSM_LINK_WIRE_PROGRESS_RINGING;
        qe_respond(srv, &r);
        break;
    case GSM_LINK_WIRE_CALL_STATUS:
        if (m->body.status.progress == GSM_LINK_WIRE_PROGRESS_CONNECTED)
            srv->saw_connected = 1;
        break;
    case GSM_LINK_WIRE_CALL_CLEAR:
        srv->saw_clear = 1;
        srv->have_call = 0;
        break;
    case GSM_LINK_WIRE_SMS_SUBMIT:
    case GSM_LINK_WIRE_SMS_ACCEPTED:
    case GSM_LINK_WIRE_SMS_FETCH:
    case GSM_LINK_WIRE_SMS_RESULT:
        qe_msg_base(srv, &r, GSM_LINK_WIRE_ERROR, srv->session);
        if (m->has_op_id) {
            memcpy(r.op_id, m->op_id, 32u);
            r.has_op_id = 1;
        } else {
            r.has_op_id = 0;
        }
        r.body.error.has_op_id = r.has_op_id;
        r.body.error.code = GSM_LINK_WIRE_UNSUPPORTED;
        qe_respond(srv, &r);
        break;
    default:
        break;
    }
}

static void qe_srv_poll(QeSrv *srv)
{
    unsigned n;

    for (n = 0u; n < 32u; n++) {
        uint8_t buf[GSM_LINK_QUIC_UDP_MAX];
        struct sockaddr_storage src;
        socklen_t srclen = sizeof src;
        ssize_t got = recvfrom(srv->sock, buf, sizeof buf, 0,
                               (struct sockaddr *)&src, &srclen);
        if (got > 0)
            srv->udp_rx++;
        quicly_decoded_packet_t decoded;
        size_t off = 0u;

        if (got <= 0)
            break;
        if (quicly_decode_packet(&srv->ctx, &decoded, buf, (size_t)got,
                                 &off) == SIZE_MAX)
            continue;
        if (!srv->conn) {
            quicly_cid_plaintext_t cid;
            uint64_t r0 = qe_rand(srv);
            quicly_error_t err;

            if ((decoded.octets.base[0] & QUICLY_PACKET_TYPE_BITMASK) !=
                QUICLY_PACKET_TYPE_INITIAL)
                continue;
            memset(&cid, 0, sizeof cid);
            memcpy(&cid.master_id, &r0, sizeof cid.master_id);
            memcpy(&srv->cli, &src, srclen);
            srv->clilen = srclen;
            srv->cli_known = 1;
            err = quicly_accept(&srv->conn, &srv->ctx,
                                (struct sockaddr *)&srv->addr,
                                (struct sockaddr *)&src, &decoded, NULL,
                                &cid, NULL, srv);
            if (err != 0 || !srv->conn) {
                srv->conn = NULL;
                continue;
            }
        } else {
            quicly_error_t err = quicly_receive(
                srv->conn, (struct sockaddr *)&srv->addr,
                (struct sockaddr *)&src, &decoded);
            if (err == QUICLY_ERROR_FREE_CONNECTION) {
                quicly_free(srv->conn);
                srv->conn = NULL;
                srv->stream0 = NULL;
                break;
            }
            if (err != 0) {
                srv->udp_rx_err++;
                srv->last_err = (int64_t)err;
            }
        }
    }
    /* Drain stream 0 into the reassembly buffer and dispatch. */
    if (srv->conn && srv->stream0) {
        for (;;) {
            ptls_iovec_t got =
                quicly_streambuf_ingress_get(srv->stream0);
            if (got.len == 0u)
                break;
            assert(srv->in_len + got.len <= sizeof srv->inbuf);
            memcpy(srv->inbuf + srv->in_len, got.base, got.len);
            srv->in_len += (unsigned)got.len;
            quicly_streambuf_ingress_shift(srv->stream0, got.len);
        }
        while (srv->in_len >= 4u) {
            uint32_t reclen = ((uint32_t)srv->inbuf[0] << 24) |
                              ((uint32_t)srv->inbuf[1] << 16) |
                              ((uint32_t)srv->inbuf[2] << 8) |
                              srv->inbuf[3];
            GsmLinkWireMsg m;
            if (!reclen || reclen > GSM_LINK_WIRE_MAX_RECORD)
                break;
            if (srv->in_len < 4u + reclen)
                break;
            if (gsm_link_wire_parse(srv->inbuf, 4u + reclen, &m))
                qe_dispatch(srv, &m);
            memmove(srv->inbuf, srv->inbuf + 4u + reclen,
                    srv->in_len - 4u - reclen);
            srv->in_len -= 4u + reclen;
        }
    }
    /* Flush. */
    if (srv->conn) {
        unsigned rounds;
        for (rounds = 0u; rounds < 4u; rounds++) {
            struct iovec datagrams[GSM_LINK_QUIC_UDP_BATCH];
            uint8_t buf[GSM_LINK_QUIC_UDP_BATCH *
                         GSM_LINK_QUIC_UDP_MAX];
            size_t num = GSM_LINK_QUIC_UDP_BATCH;
            quicly_address_t dest, src;
            size_t i;
            quicly_error_t err;
            if (!srv->cli_known)
                break;
            memcpy(&dest, &srv->cli, sizeof dest);
            memcpy(&src, &srv->addr, sizeof src);
            err = quicly_send(srv->conn, &dest, &src, datagrams, &num,
                              buf, sizeof buf);
            if (err == QUICLY_ERROR_FREE_CONNECTION) {
                quicly_free(srv->conn);
                srv->conn = NULL;
                srv->stream0 = NULL;
                break;
            }
            if (err != 0)
                break;
            for (i = 0u; i < num; i++) {
                if (sendto(srv->sock, datagrams[i].iov_base,
                           datagrams[i].iov_len, 0,
                           (struct sockaddr *)&srv->cli,
                           srv->clilen) < 0)
                    break;
            }
            if (num < GSM_LINK_QUIC_UDP_BATCH)
                break;
        }
    }
}

static int qe_srv_init(QeSrv *srv)
{
    struct sockaddr_in bind4;
    socklen_t addrlen;
    BIO *bio;
    int fdflags;

    memset(srv, 0, sizeof *srv);
    srv->rng = 0xabcdefu;
    srv->session = 77u;
    /* Both hosts set O_NONBLOCK below; Darwin has no SOCK_NONBLOCK flag. */
    srv->sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (srv->sock < 0)
        return -1;
    memset(&bind4, 0, sizeof bind4);
    bind4.sin_family = AF_INET;
    bind4.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(srv->sock, (struct sockaddr *)&bind4, sizeof bind4) != 0)
        return -1;
    addrlen = sizeof srv->addr;
    if (getsockname(srv->sock, (struct sockaddr *)&srv->addr, &addrlen) !=
        0)
        return -1;
    srv->addrlen = addrlen;
    fdflags = fcntl(srv->sock, F_GETFL, 0);
    if (fdflags >= 0)
        (void)fcntl(srv->sock, F_SETFL, fdflags | O_NONBLOCK);

    bio = BIO_new_mem_buf(tq_cert_pem, -1);
    if (!bio)
        return -1;
    srv->cert = PEM_read_bio_X509(bio, NULL, NULL, NULL);
    BIO_free(bio);
    bio = BIO_new_mem_buf(tq_key_pem, -1);
    if (!bio)
        return -1;
    srv->pkey = PEM_read_bio_PrivateKey(bio, NULL, NULL, NULL);
    BIO_free(bio);
    if (!srv->cert || !srv->pkey)
        return -1;
    srv->derlen = i2d_X509(srv->cert, NULL);
    if (srv->derlen <= 0)
        return -1;
    srv->der = malloc((unsigned)srv->derlen);
    if (!srv->der)
        return -1;
    {
        unsigned char *p = srv->der;
        if (i2d_X509(srv->cert, &p) != srv->derlen)
            return -1;
    }
    srv->der_vec.base = srv->der;
    srv->der_vec.len = (unsigned)srv->derlen;

    memset(&srv->tls, 0, sizeof srv->tls);
    quicly_amend_ptls_context(&srv->tls);
    srv->tls.random_bytes = ptls_openssl_random_bytes;
    srv->tls.get_time = &ptls_get_time;
    srv->tls.key_exchanges = ptls_openssl_key_exchanges_all;
    srv->tls.cipher_suites = ptls_openssl_cipher_suites;
    if (ptls_openssl_init_sign_certificate(&srv->signer, srv->pkey) != 0)
        return -1;
    srv->tls.sign_certificate = &srv->signer.super;
    srv->tls.on_client_hello = &qe_srv_hello_cb;
    srv->tls.certificates.list = &srv->der_vec;
    srv->tls.certificates.count = 1;
    srv->ctx = quicly_spec_context;
    srv->ctx.tls = &srv->tls;
    srv->ctx.transport_params.max_datagram_frame_size = 256u;
    srv->ctx.stream_open = &qe_srv_stream_open_cb;
    srv->ctx.receive_datagram_frame = &qe_srv_dg_cb;
    srv->now_cb.cb = qe_now_cb;
    srv->now_cb.q = srv;
    srv->ctx.now = (quicly_now_t *)&srv->now_cb;
    return 0;
}

static void qe_srv_close(QeSrv *srv)
{
    if (srv->conn) {
        quicly_close(srv->conn, 0, "");
        quicly_free(srv->conn);
        srv->conn = NULL;
    }
    if (srv->sock >= 0) {
        close(srv->sock);
        srv->sock = -1;
    }
    X509_free(srv->cert);
    EVP_PKEY_free(srv->pkey);
    free(srv->der);
    memset(srv, 0, sizeof *srv);
    srv->sock = -1;
}

/* Full stack over real QUIC+TLS: handshake with cert verification,
 * agent READY, one MO leg with media both ways. */
static void test_e2e_handshake(void)
{
    QeSrv srv;
    GsmLinkQuic q;
    GsmLinkEndpoint ep;
    GsmLinkAgent agent;
    GsmLinkAgentConfig acfg;
    GsmLinkQuicConfig qcfg;
    GsmLinkTransportOps ops;
    GsmLinkCtrlRecord rec;
    FILE *caf;
    uint64_t now = 100000u;
    unsigned i;

    assert(qe_srv_init(&srv) == 0);
    srv.now_ms = now;
    caf = fopen("build/qe2e-ca.pem", "w");
    assert(caf);
    assert(fwrite(tq_cert_pem, 1, sizeof tq_cert_pem - 1u, caf) ==
           sizeof tq_cert_pem - 1u);
    fclose(caf);

    memset(&qcfg, 0, sizeof qcfg);
    memcpy(qcfg.host, "127.0.0.1", 10u);
    qcfg.port = ntohs(
        ((struct sockaddr_in *)&srv.addr)->sin_port);
    memcpy(qcfg.sni, "localhost", 10u);
    memcpy(qcfg.ca_bundle_path, "build/qe2e-ca.pem",
           sizeof "build/qe2e-ca.pem");
    assert(gsm_link_quic_open(&q, &qcfg) == 0);

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    memset(&acfg, 0, sizeof acfg);
    memcpy(acfg.device_id, "dev-1", 6u);
    memcpy(acfg.credential_id, "cred-1", 7u);
    memset(acfg.device_secret, 0x5Au, sizeof acfg.device_secret);
    acfg.machine_epoch = 5u;
    ops = gsm_link_quic_ops(&q);
    acfg.transport = ops;
    gsm_link_agent_init(&agent, &acfg);
    gsm_link_agent_set_registration(&agent, 1, 5u);

    for (i = 0u; i < 600u; i++) {
        srv.now_ms = now;
        qe_srv_poll(&srv);
        gsm_link_quic_poll(&q, &agent, &ep, now);
        now += 5u;
        if (gsm_link_agent_phase(&agent) == GSM_LINK_AGENT_READY)
            break;
    }
    assert(gsm_link_quic_is_live(&q));
    assert(gsm_link_agent_phase(&agent) == GSM_LINK_AGENT_READY);
    assert(gsm_link_quic_rtt_ms(&q) > 0u && gsm_link_quic_rtt_ms(&q) < 1000u);
    assert(agent.session_generation == 77u);

    /* One MO leg with media both ways. */
    {
        GsmBtsTchFsUlFrame ul;
        unsigned j;
        memset(&rec, 0, sizeof rec);
        rec.kind = GSM_LINK_CTRL_CALL_ORIGINATE;
        memcpy(rec.payload, "700002", 7u);
        rec.payload_len = 7u;
        assert(gsm_link_ctrl_send(&ep, &rec));
        for (j = 0u; j < 400u; j++) {
            srv.now_ms = now;
            qe_srv_poll(&srv);
            gsm_link_quic_poll(&q, &agent, &ep, now);
            now += 5u;
            if (agent.call_active)
                break;
        }
        assert(agent.call_active);
        assert(gsm_link_ctrl_recv(&ep, &rec));
        assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS);
        assert(rec.payload[0] == 2u && rec.payload[1] == 0u);
        /* Media uplink reaches the relay; the echo comes back down. */
        memset(&ul, 0, sizeof ul);
        ul.seq = 1u;
        for (j = 0u; j < GSM_TCH_FS_BURSTS; j++)
            ul.burst_fn[j] = 13u;
        ul.config_epoch = 11u;
        ul.assignment_generation = 7u;
        memset(ul.codec, 0x21, sizeof ul.codec);
        gsm_link_ul_publish(&ep, &ul);
        for (j = 0u; j < 400u; j++) {
            srv.now_ms = now;
            qe_srv_poll(&srv);
            gsm_link_quic_poll(&q, &agent, &ep, now);
            now += 5u;
            if (gsm_link_dl_depth(&ep) > 0u)
                break;
        }
        assert(srv.saw_ul);
        assert(gsm_link_dl_depth(&ep) == 1u);
    }
    gsm_link_quic_close(&q);
    /* Wrong SNI against the same CA must never complete: hostname
     * verification rejects it and the agent stays down. */
    qe_srv_close(&srv);
    /* A fresh server must accept the negative handshake's Initial rather than
     * discard it as a packet for the preceding connection. */
    assert(qe_srv_init(&srv) == 0);
    {
        GsmLinkQuic qb;
        GsmLinkQuicConfig qcfg2;
        GsmLinkAgent agent2;
        GsmLinkAgentConfig acfg2;
        GsmLinkEndpoint ep2;
        GsmLinkTransportOps ops2;
        unsigned j;
        memset(&qb, 0, sizeof qb);
        memset(&qcfg2, 0, sizeof qcfg2);
        memcpy(qcfg2.host, "127.0.0.1", 10u);
        qcfg2.port = ntohs(
            ((struct sockaddr_in *)&srv.addr)->sin_port);
        memcpy(qcfg2.sni, "wrong.invalid", 14u);
        memcpy(qcfg2.ca_bundle_path, "build/qe2e-ca.pem",
               sizeof "build/qe2e-ca.pem");
        assert(gsm_link_quic_open(&qb, &qcfg2) == 0);
        gsm_link_endpoint_init(&ep2);
        gsm_link_endpoint_set_enabled(&ep2, 1);
        memset(&acfg2, 0, sizeof acfg2);
        memcpy(acfg2.device_id, "dev-1", 6u);
        memcpy(acfg2.credential_id, "cred-1", 7u);
        memset(acfg2.device_secret, 0x5Au, sizeof acfg2.device_secret);
        acfg2.machine_epoch = 5u;
        ops2 = gsm_link_quic_ops(&qb);
        acfg2.transport = ops2;
        gsm_link_agent_init(&agent2, &acfg2);
        gsm_link_agent_set_registration(&agent2, 1, 5u);
        for (j = 0u; j < 200u; j++) {
            srv.now_ms = now;
            qe_srv_poll(&srv);
            gsm_link_quic_poll(&qb, &agent2, &ep2, now);
            now += 5u;
        }
        assert(qb.udp_rx > 0u);
        assert(!gsm_link_quic_is_live(&qb));
        assert(gsm_link_agent_phase(&agent2) != GSM_LINK_AGENT_READY);
        assert(qb.ctl_stream == NULL);
        gsm_link_quic_close(&qb);
        printf("link_quic: wrong-sni rejected ok\n");
    }
    qe_srv_close(&srv);
    printf("link_quic: e2e handshake ok\n");
}

static void test_owner_disabled(void)
{
    GsmLinkOwner ow;
    GsmLinkOwnerConfig cfg;
    GsmLinkEndpoint ep;
    unsigned i;

    memset(&ow, 0, sizeof ow);
    memset(&cfg, 0, sizeof cfg);
    cfg.enabled = 0;
    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    assert(gsm_link_owner_init(&ow, &cfg) == 0);
    assert(gsm_link_owner_init(NULL, &cfg) != 0);
    assert(gsm_link_owner_init(&ow, NULL) != 0);
    for (i = 0u; i < 10u; i++)
        assert(gsm_link_owner_poll(&ow, &ep, 1000u + i * 1000u) == 0);
    assert(!gsm_link_owner_live(&ow));
    assert(!gsm_link_owner_live(NULL));
    assert(gsm_link_owner_poll(NULL, &ep, 0u) == 0);
    assert(gsm_link_owner_poll(&ow, NULL, 0u) == 0);
    gsm_link_owner_set_registration(&ow, 1, 5u);
    assert(gsm_link_owner_poll(&ow, &ep, 99999u) == 0);
    gsm_link_owner_shutdown(&ow);
    gsm_link_owner_shutdown(&ow);
    gsm_link_owner_shutdown(NULL);
    printf("link_quic: owner disabled ok\n");
}

static void test_owner_unreachable(void)
{
    GsmLinkOwner ow;
    GsmLinkOwnerConfig cfg;
    GsmLinkEndpoint ep;
    unsigned i;

    memset(&ow, 0, sizeof ow);
    memset(&cfg, 0, sizeof cfg);
    cfg.enabled = 1;
    memcpy(cfg.quic.host, "192.0.2.1", 10u);
    cfg.quic.port = 443u;
    memcpy(cfg.device_id, "dev-1", 6u);
    memcpy(cfg.credential_id, "cred-1", 7u);
    memset(cfg.device_secret, 0x5Au, sizeof cfg.device_secret);
    cfg.machine_epoch = 5u;
    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    assert(gsm_link_owner_init(&ow, &cfg) == 0);
    for (i = 0u; i < 30u; i++)
        assert(gsm_link_owner_poll(&ow, &ep, 1000u + i * 1000u) == 0);
    assert(!gsm_link_owner_live(&ow));
    gsm_link_owner_set_registration(&ow, 1, 6u);
    assert(gsm_link_owner_poll(&ow, &ep, 31000u) == 0);
    gsm_link_owner_shutdown(&ow);
    assert(!gsm_link_owner_live(&ow));
    printf("link_quic: owner unreachable ok\n");
}

static void test_owner_bad_host(void)
{
    GsmLinkOwner ow;
    GsmLinkOwnerConfig cfg;

    memset(&ow, 0, sizeof ow);
    memset(&cfg, 0, sizeof cfg);
    cfg.enabled = 1;
    memcpy(cfg.quic.host, "nonexistent.invalid", 20u);
    cfg.quic.port = 443u;
    assert(gsm_link_owner_init(&ow, &cfg) != 0);
    gsm_link_owner_shutdown(&ow);
    assert(gsm_link_owner_poll(&ow, NULL, 0u) == 0);
    printf("link_quic: owner bad host ok\n");
}

int main(void)
{
    test_disabled();
    test_bad_host();
    test_unreachable();
    test_e2e_handshake();
    test_owner_disabled();
    test_owner_unreachable();
    test_owner_bad_host();
    printf("gsm_link_quic: ALL QUIC DRIVER CHECKS PASSED\n");
    return 0;
}
