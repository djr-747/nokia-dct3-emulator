/* Internet handset-link agent + loopback fixture scenarios (client side).
 *
 * No sockets, no relay, no emulator: a scripted in-memory transport
 * drives the agent through the 9 deterministic fixture scenarios from
 * the work log (auth failure, delayed progress, cancellation,
 * disconnect, reconnect, stale generations, backpressure, malformed,
 * clean shutdown), plus MT page offer/answer and SMS refusal.  The
 * scripted server speaks the same wire contract (docs schema §4) the
 * agent implements; virtual time keeps every run byte-identical.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "gsm/bts/gsm_link_endpoint.h"
#include "net/gsm_link_agent.h"
#include "net/gsm_link_crypto.h"
#include "net/gsm_link_wire.h"

/* Deterministic PRNG (xorshift64star) for fixture entropy. */
static uint64_t fx_rand(uint64_t *s)
{
    uint64_t x = *s ? *s : 0x9E3779B97F4A7C15ull;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    *s = x;
    return x * 0x2545F4914F6CDD1Dull;
}

typedef struct FxServerSeen {
    unsigned hello;
    unsigned auth;
    unsigned enroll;
    unsigned register_msg;
    unsigned presence;
    unsigned originate;
    unsigned status_ringing;
    unsigned status_connected;
    unsigned clear;
    unsigned page_cancel;
    unsigned error;
    char last_dest[32];
    char last_progress_call[33];
    char last_clear_call[33];
    int last_clear_origin;
    unsigned last_clear_cause;
    char last_cancel_req[33];
    int last_cancel_reason;
    char last_error_op[33];
    int last_error_code;
    unsigned sms_submit;
    char last_submit_op[33];
    char last_submit_tpdu[432];
    unsigned sms_fetch;
    uint64_t last_fetch_cursor;
    char last_fetch_op[33];
    unsigned sms_result;
    char last_result_op[33];
    unsigned last_result_outcome;
    int last_result_hastpdu;
} FxServerSeen;

typedef struct FxPending {
    uint64_t due_ms;
    GsmLinkWireMsg msg;
} FxPending;

typedef struct Fx {
    GsmLinkEndpoint ep;
    GsmLinkAgent agent;
    GsmLinkAgentConfig cfg;
    uint64_t now_ms;
    /* Transport state. */
    int up;
    int closed;
    uint64_t rng;
    uint8_t c2s[65536];
    unsigned c2s_len;
    int block_send;
    uint8_t dg_cap[256][GSM_LINK_WIRE_DATAGRAM_MAX];
    unsigned dg_cap_len[256];
    unsigned dg_cap_n;
    int block_dg;
    /* Scripted server. */
    int auth_fail;
    int no_registered;
    int reject_orig;
    int sms_grant;
    uint64_t session;
    uint64_t ring_due_ms;
    uint64_t conn_due_ms;
    int page_due;
    char page_call[33];
    char page_req[33];
    FxServerSeen seen;
    FxPending pend[8];
    unsigned pend_n;
} Fx;

static unsigned fx_send(void *ctx, unsigned stream, const uint8_t *bytes,
                         unsigned len)
{
    Fx *fx = (Fx *)ctx;
    (void)stream;
    if (!fx->up || fx->block_send)
        return 0;
    if (fx->c2s_len + len > sizeof fx->c2s)
        return 0;
    memcpy(fx->c2s + fx->c2s_len, bytes, len);
    fx->c2s_len += len;
    return len;
}

static int fx_send_dg(void *ctx, const uint8_t *bytes, unsigned len)
{
    Fx *fx = (Fx *)ctx;
    if (!fx->up || fx->block_dg)
        return 0;
    if (fx->dg_cap_n >= 256u || len > GSM_LINK_WIRE_DATAGRAM_MAX)
        return 0;
    memcpy(fx->dg_cap[fx->dg_cap_n], bytes, len);
    fx->dg_cap_len[fx->dg_cap_n] = len;
    fx->dg_cap_n++;
    return 1;
}

static int fx_is_up(void *ctx)
{
    return ((Fx *)ctx)->up ? 1 : 0;
}

static void fx_close(void *ctx)
{
    ((Fx *)ctx)->closed = 1;
}

static void fx_random(void *ctx, uint8_t *out, unsigned len)
{
    Fx *fx = (Fx *)ctx;
    unsigned i;

    for (i = 0u; i < len; i++) {
        if ((i % 8u) == 0u)
            fx->rng = fx_rand(&fx->rng);
        out[i] = (uint8_t)(fx->rng >> ((i % 8u) * 8u));
    }
}

static void fx_fresh_op(Fx *fx, char op_hex[33])
{
    uint8_t bin[16];

    fx_random(fx, bin, sizeof bin);
    gsm_link_crypto_hex32(bin, op_hex);
}

static void fx_msg_base(Fx *fx, GsmLinkWireMsg *m, GsmLinkWireType type,
                        const char *op_hex, uint64_t session)
{
    char fresh[33];

    memset(m, 0, sizeof *m);
    m->type = type;
    if (!op_hex) {
        fx_fresh_op(fx, fresh);
        op_hex = fresh;
    }
    memcpy(m->op_id, op_hex, 32u);
    m->op_id[32] = 0;
    m->has_op_id = 1;
    m->session_generation = session;
    m->machine_epoch = 1u;
}

/* Queue a server response for a due time (or deliver at next pump). */
static void fx_respond(Fx *fx, uint64_t due_ms, const GsmLinkWireMsg *m)
{
    assert(fx->pend_n < 8u);
    fx->pend[fx->pend_n].due_ms = due_ms;
    fx->pend[fx->pend_n].msg = *m;
    fx->pend_n++;
}

/* Emit all due server responses into the agent. */
static void fx_emit_due(Fx *fx)
{
    unsigned i = 0u;

    while (i < fx->pend_n) {
        if (fx->pend[i].due_ms <= fx->now_ms) {
            uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 4u];
            unsigned n = gsm_link_wire_build(&fx->pend[i].msg, frame,
                                            sizeof frame);
            assert(n > 0u);
            gsm_link_agent_inject(&fx->agent, 0u, frame, n);
            fx->pend[i] = fx->pend[fx->pend_n - 1u];
            fx->pend_n--;
        } else {
            i++;
        }
    }
}

/* Scripted server: consume the client outbox, answer per scenario. */
static void fx_pump(Fx *fx)
{
    while (fx->c2s_len >= 4u) {
        uint32_t n = ((uint32_t)fx->c2s[0] << 24) |
                     ((uint32_t)fx->c2s[1] << 16) |
                     ((uint32_t)fx->c2s[2] << 8) | fx->c2s[3];
        GsmLinkWireMsg m;
        GsmLinkWireMsg r;

        assert(n > 0u && n <= GSM_LINK_WIRE_MAX_RECORD);
        assert(fx->c2s_len >= 4u + n);
        assert(gsm_link_wire_parse(fx->c2s, 4u + n, &m));
        memmove(fx->c2s, fx->c2s + 4u + n, fx->c2s_len - 4u - n);
        fx->c2s_len -= 4u + n;
        switch (m.type) {
        case GSM_LINK_WIRE_HELLO:
            fx->seen.hello++;
            break;
        case GSM_LINK_WIRE_AUTH:
            fx->seen.auth++;
            if (fx->auth_fail) {
                fx_msg_base(fx, &r, GSM_LINK_WIRE_ERROR,
                            m.has_op_id ? m.op_id : NULL, 0u);
                r.body.error.has_op_id = m.has_op_id;
                r.body.error.code = GSM_LINK_WIRE_UNAUTHORIZED;
                fx_respond(fx, fx->now_ms, &r);
            } else {
                fx_msg_base(fx, &r, GSM_LINK_WIRE_WELCOME, NULL,
                            fx->session);
                memcpy(r.body.welcome.device_id, "dev-1", 6u);
                memcpy(r.body.welcome.extension, "700001", 7u);
                r.body.welcome.session_generation = fx->session;
                r.body.welcome.lease_seconds = 90u;
                r.body.welcome.capabilities_granted =
                    GSM_LINK_WIRE_CAP_VOICE | GSM_LINK_WIRE_CAP_MEDIA_FR |
                    (fx->sms_grant ? GSM_LINK_WIRE_CAP_SMS : 0u);
                fx_respond(fx, fx->now_ms, &r);
            }
            break;
        case GSM_LINK_WIRE_REGISTER:
            fx->seen.register_msg++;
            if (!fx->no_registered) {
                fx_msg_base(fx, &r, GSM_LINK_WIRE_REGISTERED, NULL,
                            fx->session);
                r.body.registered.session_generation = fx->session;
                r.body.registered.lease_seconds = 90u;
                r.body.registered.services_granted =
                    GSM_LINK_WIRE_CAP_VOICE | (fx->sms_grant ? GSM_LINK_WIRE_CAP_SMS : 0u);
                fx_respond(fx, fx->now_ms, &r);
            }
            break;
        case GSM_LINK_WIRE_PRESENCE:
            fx->seen.presence++;
            break;
        case GSM_LINK_WIRE_CALL_ORIGINATE:
            fx->seen.originate++;
            memcpy(fx->seen.last_dest, m.body.originate.destination,
                   sizeof fx->seen.last_dest - 1u);
            if (fx->reject_orig) {
                fx_msg_base(fx, &r, GSM_LINK_WIRE_ERROR,
                            m.has_op_id ? m.op_id : NULL, fx->session);
                r.body.error.has_op_id = m.has_op_id;
                r.body.error.code = GSM_LINK_WIRE_BUSY;
                fx_respond(fx, fx->now_ms, &r);
            } else {
                fx->ring_due_ms = fx->now_ms + 500u;
                fx->conn_due_ms = fx->now_ms + 1000u;
            }
            break;
        case GSM_LINK_WIRE_CALL_STATUS:
            memcpy(fx->seen.last_progress_call, m.body.status.call_id,
                   32u);
            if (m.body.status.progress ==
                GSM_LINK_WIRE_PROGRESS_RINGING)
                fx->seen.status_ringing++;
            else if (m.body.status.progress ==
                     GSM_LINK_WIRE_PROGRESS_CONNECTED)
                fx->seen.status_connected++;
            break;
        case GSM_LINK_WIRE_CALL_CLEAR:
            fx->seen.clear++;
            memcpy(fx->seen.last_clear_call, m.body.clear.call_id, 32u);
            fx->seen.last_clear_origin = (int)m.body.clear.origin;
            fx->seen.last_clear_cause = m.body.clear.gsm_cause;
            break;
        case GSM_LINK_WIRE_PAGE_CANCEL:
            fx->seen.page_cancel++;
            memcpy(fx->seen.last_cancel_req,
                   m.body.page_cancel.request_id, 32u);
            fx->seen.last_cancel_reason =
                (int)m.body.page_cancel.reason;
            break;
        case GSM_LINK_WIRE_ERROR:
            fx->seen.error++;
            if (m.has_op_id)
                memcpy(fx->seen.last_error_op, m.op_id, 32u);
            fx->seen.last_error_code = (int)m.body.error.code;
            break;
        case GSM_LINK_WIRE_SMS_SUBMIT:
            fx->seen.sms_submit++;
            if (m.has_op_id)
                memcpy(fx->seen.last_submit_op, m.op_id, 32u);
            memcpy(fx->seen.last_submit_tpdu,
                   m.body.sms_submit.tpdu_b64,
                   sizeof fx->seen.last_submit_tpdu - 1u);
            fx->seen.last_submit_tpdu[sizeof fx->seen.last_submit_tpdu - 1u] = 0;
            break;
        case GSM_LINK_WIRE_SMS_FETCH:
            fx->seen.sms_fetch++;
            fx->seen.last_fetch_cursor = m.body.sms_fetch.cursor;
            if (m.has_op_id)
                memcpy(fx->seen.last_fetch_op, m.op_id, 32u);
            break;
        case GSM_LINK_WIRE_SMS_RESULT:
            fx->seen.sms_result++;
            if (m.has_op_id)
                memcpy(fx->seen.last_result_op, m.op_id, 32u);
            fx->seen.last_result_outcome =
                (unsigned)m.body.sms_result.outcome;
            fx->seen.last_result_hastpdu = m.body.sms_result.has_tpdu;
            break;
        default:
            break;
        }
    }
    /* Delayed progress timers. */
    if (fx->ring_due_ms && fx->now_ms >= fx->ring_due_ms) {
        GsmLinkWireMsg r;
        fx_msg_base(fx, &r, GSM_LINK_WIRE_CALL_STATUS, NULL, fx->session);
        memcpy(r.body.status.call_id, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", 32u);
        r.body.status.progress = GSM_LINK_WIRE_PROGRESS_RINGING;
        fx_respond(fx, fx->now_ms, &r);
        fx->ring_due_ms = 0u;
    }
    if (fx->conn_due_ms && fx->now_ms >= fx->conn_due_ms) {
        GsmLinkWireMsg r;
        fx_msg_base(fx, &r, GSM_LINK_WIRE_CALL_STATUS, NULL, fx->session);
        memcpy(r.body.status.call_id, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", 32u);
        r.body.status.progress = GSM_LINK_WIRE_PROGRESS_CONNECTED;
        fx_respond(fx, fx->now_ms, &r);
        fx->conn_due_ms = 0u;
    }
    if (fx->page_due) {
        GsmLinkWireMsg r;
        fx_msg_base(fx, &r, GSM_LINK_WIRE_PAGE, NULL, fx->session);
        memcpy(r.body.page.call_id, fx->page_call, 32u);
        memcpy(r.body.page.request_id, fx->page_req, 32u);
        r.body.page.for_session = fx->session;
        r.body.page.expiry = fx->now_ms + 5000u;
        r.body.page.min_machine_generation = 0u;
        fx_respond(fx, fx->now_ms, &r);
        fx->page_due = 0;
    }
    fx_emit_due(fx);
}

static void fx_init(Fx *fx)
{
    memset(fx, 0, sizeof *fx);
    fx->now_ms = 1000u;
    fx->up = 1;
    fx->rng = 0x12345678u;
    fx->session = 7u;
    gsm_link_endpoint_init(&fx->ep);
    gsm_link_endpoint_set_enabled(&fx->ep, 1);
    memset(&fx->cfg, 0, sizeof fx->cfg);
    memcpy(fx->cfg.device_id, "dev-1", 6u);
    memcpy(fx->cfg.credential_id, "cred-1", 7u);
    memset(fx->cfg.device_secret, 0x5Au, sizeof fx->cfg.device_secret);
    fx->cfg.machine_epoch = 5u;
    fx->cfg.transport.ctx = fx;
    fx->cfg.transport.send = fx_send;
    fx->cfg.transport.send_datagram = fx_send_dg;
    fx->cfg.transport.is_up = fx_is_up;
    fx->cfg.transport.close = fx_close;
    fx->cfg.transport.random_bytes = fx_random;
    gsm_link_agent_init(&fx->agent, &fx->cfg);
    gsm_link_agent_set_registration(&fx->agent, 1, 5u);
}

static void fx_step(Fx *fx, uint64_t ms)
{
    fx->now_ms += ms;
    gsm_link_agent_step(&fx->agent, &fx->ep, fx->now_ms);
    fx_pump(fx);
}

/* Run until READY or timeout (steps of 10 ms). */
static void fx_ready(Fx *fx)
{
    unsigned i;

    for (i = 0u; i < 40u; i++) {
        if (gsm_link_agent_phase(&fx->agent) == GSM_LINK_AGENT_READY)
            return;
        fx_step(fx, 10u);
    }
    assert(gsm_link_agent_phase(&fx->agent) == GSM_LINK_AGENT_READY);
}

static void fx_tonet_originate(Fx *fx, const char *digits)
{
    GsmLinkCtrlRecord rec;
    size_t n = strlen(digits);

    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_ORIGINATE;
    assert(n + 1u <= sizeof rec.payload);
    memcpy(rec.payload, digits, n + 1u);
    rec.payload_len = (uint8_t)(n + 1u);
    assert(gsm_link_ctrl_send(&fx->ep, &rec));
}

static void fx_tonet_status(Fx *fx, uint8_t milestone)
{
    GsmLinkCtrlRecord rec;

    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_STATUS;
    rec.payload[0] = milestone;
    rec.payload_len = 1u;
    assert(gsm_link_ctrl_send(&fx->ep, &rec));
}

static void fx_tonet_clear(Fx *fx, uint8_t origin, uint8_t cause)
{
    GsmLinkCtrlRecord rec;

    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_CLEAR;
    rec.payload[0] = origin;
    rec.payload[1] = cause;
    rec.payload_len = 2u;
    assert(gsm_link_ctrl_send(&fx->ep, &rec));
}

static int fx_recv_net(Fx *fx, GsmLinkCtrlRecord *rec)
{
    return gsm_link_ctrl_recv(&fx->ep, rec);
}

/* to_net SMS submit/ack.  op_hex names the harness op (16 raw bytes
 * on the endpoint, 32 hex chars on the wire). */
static void fx_tonet_sms_submit(Fx *fx, const char *op_hex,
                                const uint8_t *tpdu, unsigned tpdu_len)
{
    GsmLinkCtrlRecord rec;
    uint8_t op_bin[16];

    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_SMS_SUBMIT;
    assert(op_hex != NULL);
    assert(gsm_link_crypto_unhex32(op_hex, op_bin) != 0);
    memcpy(rec.op_id, op_bin, sizeof rec.op_id);
    assert(tpdu_len <= sizeof rec.payload);
    memcpy(rec.payload, tpdu, tpdu_len);
    rec.payload_len = (uint16_t)tpdu_len;
    assert(gsm_link_ctrl_send(&fx->ep, &rec));
}

static void fx_tonet_sms_ack(Fx *fx, const char *op_hex, uint8_t outcome)
{
    GsmLinkCtrlRecord rec;
    uint8_t op_bin[16];

    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_SMS_RESULT;
    assert(op_hex != NULL);
    assert(gsm_link_crypto_unhex32(op_hex, op_bin) != 0);
    memcpy(rec.op_id, op_bin, sizeof rec.op_id);
    rec.payload[0] = outcome;
    rec.payload_len = 1u;
    assert(gsm_link_ctrl_send(&fx->ep, &rec));
}

/* Inject a server-side message immediately (same transport entry
 * point the QUIC driver uses).  Unlike fx_respond this needs no extra
 * step before dispatch, which keeps FETCH-cadence assertions exact.
 * (Build output is already length-prefixed.) */
static void fx_inject_msg(Fx *fx, const GsmLinkWireMsg *m)
{
    uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 4u];
    unsigned n = gsm_link_wire_build(m, frame, sizeof frame);

    assert(n > 0u && n <= sizeof frame);
    gsm_link_agent_inject(&fx->agent, 0u, frame, n);
}

/* Server-side SMS_RESULT (content or outcome-only).  has_tpdu requires
 * has_cursor, mirroring the wire contract. */
static void fx_server_sms_result(Fx *fx, const char *op_hex,
                                 unsigned outcome, const char *tpdu_b64,
                                 int has_cursor, uint64_t cursor)
{
    GsmLinkWireMsg r;

    fx_msg_base(fx, &r, GSM_LINK_WIRE_SMS_RESULT, op_hex, fx->session);
    r.body.sms_result.outcome = (GsmLinkWireSmsOutcome)outcome;
    if (tpdu_b64 != NULL) {
        assert(has_cursor);
        r.body.sms_result.has_tpdu = 1;
        assert(strlen(tpdu_b64) + 1u <=
               sizeof r.body.sms_result.tpdu_b64);
        memcpy(r.body.sms_result.tpdu_b64, tpdu_b64, strlen(tpdu_b64) + 1u);
        r.body.sms_result.has_cursor = 1;
        r.body.sms_result.cursor = cursor;
    }
    fx_inject_msg(fx, &r);
}

/* 1. Auth failure: the server rejects AUTH; the agent never reaches
 * READY and never adopts a session. */
static void test_auth_failure(void)
{
    Fx fx;
    unsigned i;

    fx_init(&fx);
    fx.auth_fail = 1;
    for (i = 0u; i < 12u; i++)
        fx_step(&fx, 10u);
    assert(gsm_link_agent_phase(&fx.agent) == GSM_LINK_AGENT_DOWN);
    assert(!fx.agent.have_session);
    assert(fx.agent.counters.reconnects == 0u);
    assert(fx.seen.auth >= 1u);
    assert(fx.seen.hello >= 1u);
    printf("link_agent: auth failure ok\n");
}

/* 2. MO call with delayed progress, media both ways, heartbeat. */
static void test_mo_call_delayed(void)
{
    Fx fx;
    GsmLinkCtrlRecord rec;
    GsmBtsTchFsUlFrame ul;
    GsmLinkWireDatagram dg;
    unsigned i;
    uint64_t tx_before;

    fx_init(&fx);
    fx_ready(&fx);
    assert(fx.agent.have_session && fx.agent.session_generation == 7u);
    fx_tonet_originate(&fx, "700002");
    fx_step(&fx, 10u);
    assert(fx.seen.originate == 1u);
    assert(!strcmp(fx.seen.last_dest, "700002"));
    /* Ringing is delayed 500 ms: nothing arrives early. */
    for (i = 0u; i < 10u; i++)
        fx_step(&fx, 10u);
    assert(!fx_recv_net(&fx, &rec));
    for (i = 0u; i < 50u; i++)
        fx_step(&fx, 10u);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS);
    assert(rec.payload[0] == 2u && rec.payload[1] == 0u);
    assert(!fx_recv_net(&fx, &rec));
    /* Connected follows; answer it locally. */
    for (i = 0u; i < 60u; i++)
        fx_step(&fx, 10u);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS);
    assert(rec.payload[0] == 4u && rec.payload[1] == 0u);
    fx_tonet_status(&fx, 4u);
    fx_step(&fx, 10u);
    assert(fx.seen.status_connected == 1u);
    assert(!strcmp(fx.seen.last_progress_call,
                   "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"));
    /* Uplink media reaches the server with our session + call. */
    memset(&ul, 0, sizeof ul);
    ul.seq = 1u;
    for (i = 0u; i < GSM_TCH_FS_BURSTS; i++)
        ul.burst_fn[i] = 13u;
    ul.config_epoch = 11u;
    ul.assignment_generation = 7u;
    memset(ul.codec, 0x21, sizeof ul.codec);
    gsm_link_ul_publish(&fx.ep, &ul);
    tx_before = fx.agent.counters.tx_datagrams;
    fx_step(&fx, 10u);
    assert(fx.agent.counters.tx_datagrams == tx_before + 1u);
    assert(fx.dg_cap_n == 1u);
    assert(gsm_link_wire_unpack_datagram(fx.dg_cap[0], fx.dg_cap_len[0],
                                         &dg));
    assert(dg.kind == GSM_LINK_WIRE_FRAME_SPEECH);
    assert(dg.direction == GSM_LINK_WIRE_DIR_UPLINK);
    assert(dg.sender_session == 7u);
    assert(dg.payload_len == 33u);
    /* Downlink media from the peer is delivered to the endpoint. */
    {
        GsmLinkWireDatagram dl;
        uint8_t packed[GSM_LINK_WIRE_DATAGRAM_MAX];
        unsigned n;
        memset(&dl, 0, sizeof dl);
        dl.kind = GSM_LINK_WIRE_FRAME_SPEECH;
        dl.direction = GSM_LINK_WIRE_DIR_DOWNLINK;
        dl.media_epoch = dg.media_epoch;
        memcpy(dl.call_id, dg.call_id, sizeof dl.call_id);
        dl.sender_session = 99u;
        dl.sequence = 500u;
        dl.timestamp = 1600u;
        dl.payload = ul.codec;
        dl.payload_len = 33u;
        n = gsm_link_wire_pack_datagram(&dl, packed, sizeof packed);
        assert(n == 73u);
        gsm_link_agent_inject_datagram(&fx.agent, packed, n);
        fx_step(&fx, 10u);
        assert(gsm_link_dl_depth(&fx.ep) == 1u);
    }
    /* Heartbeat after 30 s of virtual time. */
    {
        unsigned before = fx.seen.presence;
        for (i = 0u; i < 300u; i++)
            fx_step(&fx, 100u);
        assert(fx.seen.presence > before);
    }
    printf("link_agent: mo delayed progress + media + heartbeat ok\n");
}

/* 2b. Advancing media timestamps always transmit; only frames strictly
 * behind the newest take by more than the stale window drop.  Guards
 * the unsigned-wraparound regression where every live (advancing)
 * frame was dropped as "stale". */
static void test_mo_media_timestamps(void)
{
    Fx fx;
    GsmBtsTchFsUlFrame ul;
    unsigned i;
    uint64_t tx0;

    fx_init(&fx);
    fx_ready(&fx);
    fx_tonet_originate(&fx, "700002");
    for (i = 0u; i < 70u; i++) {
        fx_step(&fx, 10u);
        if (fx.agent.call_active)
            break;
    }
    assert(fx.agent.call_active);
    memset(&ul, 0, sizeof ul);
    ul.config_epoch = 11u;
    ul.assignment_generation = 7u;
    memset(ul.codec, 0x21, sizeof ul.codec);
    tx0 = fx.agent.counters.tx_datagrams;
    for (i = 0u; i < 3u; i++) {
        unsigned j;
        ul.seq = (uint64_t)i + 1u;
        for (j = 0u; j < GSM_TCH_FS_BURSTS; j++)
            ul.burst_fn[j] = 13u + 4u * i;
        gsm_link_ul_publish(&fx.ep, &ul);
        fx_step(&fx, 10u);
    }
    assert(fx.agent.counters.tx_datagrams == tx0 + 3u);
    /* A frame three groups behind the newest take is 480 ticks behind
     * it, past the 320-tick window, and drops as genuinely stale. */
    ul.seq = 99u;
    for (i = 0u; i < GSM_TCH_FS_BURSTS; i++)
        ul.burst_fn[i] = 9u;
    gsm_link_ul_publish(&fx.ep, &ul);
    fx_step(&fx, 10u);
    assert(fx.agent.counters.tx_datagrams == tx0 + 3u);
    assert(fx.agent.counters.tx_datagram_dropped_stale == 1u);
    printf("link_agent: advancing media timestamps ok\n");
}

/* 2c. Callee rejection after adoption: RINGING adopts the MO leg and
 * consumes the originate op; a later relay ERROR still naming that op
 * (the callee rejected while offered) must clear the adopted leg with
 * the mapped GSM cause. */
static void test_mo_reject_after_adoption(void)
{
    Fx fx;
    GsmLinkWireMsg e;
    GsmLinkCtrlRecord rec;
    unsigned i;

    fx_init(&fx);
    fx_ready(&fx);
    fx_tonet_originate(&fx, "700002");
    fx_step(&fx, 10u);
    assert(fx.seen.originate == 1u);
    for (i = 0u; i < 60u; i++)
        fx_step(&fx, 10u);
    assert(fx.agent.call_active && !fx.agent.have_orig_op);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS);
    fx_msg_base(&fx, &e, GSM_LINK_WIRE_ERROR,
                fx.agent.pending_orig_op, fx.session);
    e.body.error.has_op_id = 1;
    e.body.error.code = GSM_LINK_WIRE_BUSY;
    fx_inject_msg(&fx, &e);
    fx_step(&fx, 10u);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    assert(rec.payload_len == 3u);
    assert(rec.payload[0] == (uint8_t)GSM_LINK_CLEAR_ORIGIN_NETWORK);
    assert(rec.payload[1] == 17u);
    assert(rec.payload[2] == 1u);
    assert(!fx.agent.call_active);
    printf("link_agent: mo reject after adoption ok\n");
}

/* 3. MO cancellation before answer: emulator CLEAR maps to wire
 * CALL_CLEAR; the quiescence echo comes back. */
static void test_mo_cancel(void)
{
    Fx fx;
    unsigned i;
    GsmLinkCtrlRecord rec;

    fx_init(&fx);
    fx_ready(&fx);
    fx_tonet_originate(&fx, "700002");
    fx_step(&fx, 10u);
    assert(fx.seen.originate == 1u);
    /* Let ringing arrive so the MO leg binds a call id first. */
    for (i = 0u; i < 60u; i++)
        fx_step(&fx, 10u);
    assert(fx.agent.call_active);
    assert(fx_recv_net(&fx, &rec));
    fx_tonet_clear(&fx, 1u, 16u);
    fx_step(&fx, 10u);
    assert(fx.seen.clear == 1u);
    assert(!strcmp(fx.seen.last_clear_call,
                   "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"));
    assert(fx.seen.last_clear_origin == 1);
    assert(fx.seen.last_clear_cause == 16u);
    assert(!fx.agent.call_active);
    /* The END_ACK echo quiesces the consumer side; then silence. */
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_END_ACK);
    assert(rec.payload_len == 0u);
    assert(!fx_recv_net(&fx, &rec));
    printf("link_agent: mo cancel ok\n");
}

/* 4. Disconnect mid-call: exactly one local clear, then re-handshake
 * on reconnect with a new session; the old call stays dead. */
static void test_disconnect(void)
{
    Fx fx;
    GsmLinkCtrlRecord rec;
    unsigned i;

    fx_init(&fx);
    fx_ready(&fx);
    fx_tonet_originate(&fx, "700002");
    for (i = 0u; i < 70u; i++)
        fx_step(&fx, 10u);
    assert(fx.agent.call_active);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS);
    fx.up = 0;
    fx_step(&fx, 10u);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    assert(rec.payload[0] == 2u && rec.payload[1] == 16u &&
           rec.payload[2] == 1u);
    fx_step(&fx, 10u);
    assert(!fx_recv_net(&fx, &rec));
    assert(fx.agent.counters.reconnects == 1u);
    assert(gsm_link_agent_phase(&fx.agent) == GSM_LINK_AGENT_DOWN);
    /* Reconnect under a new server session. */
    fx.session = 8u;
    fx.up = 1;
    fx_ready(&fx);
    assert(fx.agent.session_generation == 8u);
    assert(!fx.agent.call_active);
    /* The old call id is dead: server progress for it drops silently. */
    {
        GsmLinkWireMsg m;
        uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 4u];
        unsigned n;
        unsigned before = (unsigned)fx.agent.counters.
            rx_unknown_call_dropped;
        fx_msg_base(&fx, &m, GSM_LINK_WIRE_CALL_STATUS, NULL, 8u);
        memcpy(m.body.status.call_id, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", 32u);
        m.body.status.progress = GSM_LINK_WIRE_PROGRESS_CONNECTED;
        n = gsm_link_wire_build(&m, frame, sizeof frame);
        assert(n > 0u);
        gsm_link_agent_inject(&fx.agent, 0u, frame, n);
        fx_step(&fx, 10u);
        assert(fx.agent.counters.rx_unknown_call_dropped ==
               before + 1u);
        assert(!fx_recv_net(&fx, &rec));
    }
    printf("link_agent: disconnect ok\n");
}

/* 5. Full call after reconnect proves the new session works. */
/* Reboot may publish a new ready epoch without an intervening not-ready
 * value. The old call/page teardown must retain its own epoch, including
 * when both the endpoint and the agent's retained record are occupied. */
static void test_machine_epoch_retirement(void)
{
    for (unsigned mode = 0u; mode < 3u; ++mode) {
        Fx fx;
        GsmLinkCtrlRecord rec;
        unsigned terminal = 0u, held_status = 0u;
        fx_init(&fx);
        fx_ready(&fx);
        if (mode == 1u) {
            memset(fx.page_call, 'c', 32u);
            memset(fx.page_req, 'd', 32u);
            fx.page_due = 1;
            fx_step(&fx, 10u);
            fx_step(&fx, 10u);
            assert(fx.agent.have_page);
        } else {
            fx_tonet_originate(&fx, "700002");
            for (unsigned i = 0u; i < 70u; ++i) fx_step(&fx, 10u);
            assert(fx.agent.call_active);
        }
        while (fx_recv_net(&fx, &rec)) {}
        memset(&rec, 0, sizeof rec);
        rec.kind = GSM_LINK_CTRL_CALL_STATUS;
        rec.payload[0] = 99u; /* Fillers distinguishable from real progress. */
        rec.payload_len = 2u;
        for (unsigned i = 0u; i < 32u; ++i)
            assert(gsm_link_ctrl_deliver(&fx.ep, &rec));
        if (mode == 2u) {
            GsmLinkWireMsg m;
            fx_msg_base(&fx, &m, GSM_LINK_WIRE_CALL_STATUS, NULL, 7u);
            memset(m.body.status.call_id, 'a', 32u);
            m.body.status.progress = GSM_LINK_WIRE_PROGRESS_CONNECTED;
            fx_inject_msg(&fx, &m);
            fx_step(&fx, 10u);
            assert(fx.agent.have_pending_net);
        }
        gsm_link_agent_set_registration(&fx.agent, 1, 6u);
        gsm_link_agent_set_registration(&fx.agent, 1, 9u);
        assert(fx.closed && fx.agent.retiring_epoch == 5u);
        fx.session = 8u;
        fx_step(&fx, 10u);
        assert(fx.agent.have_pending_net);
        for (unsigned i = 0u; i < 32u; ++i) {
            assert(fx_recv_net(&fx, &rec));
            assert(rec.payload[0] == 99u);
        }
        fx_step(&fx, 10u);
        fx_ready(&fx);
        while (fx_recv_net(&fx, &rec)) {
            assert(rec.session_generation == 7u && rec.machine_epoch == 5u);
            if (rec.kind == GSM_LINK_CTRL_CALL_STATUS) {
                assert(mode == 2u && rec.payload[0] == 4u && !terminal);
                ++held_status;
            } else {
                assert(rec.kind == (mode == 1u ? GSM_LINK_CTRL_PAGE :
                                    GSM_LINK_CTRL_CALL_CLEAR));
                assert(rec.payload[0] == (mode == 1u ? 0u : 2u));
                ++terminal;
            }
        }
        assert(terminal == 1u && held_status == (mode == 2u ? 1u : 0u));
        assert(fx.agent.session_generation == 8u);
        assert(fx.agent.config.machine_epoch == 9u);
        assert(!fx.agent.call_active && !fx.agent.have_page);
        assert(fx.seen.register_msg == 2u && fx.agent.counters.reconnects == 1u);
        fx_step(&fx, 10u);
        assert(!fx_recv_net(&fx, &rec));
    }
    puts("link_agent: epoch retirement preserves call/page teardown under backpressure");
}

static void test_reconnect_call(void)
{
    Fx fx;
    GsmLinkCtrlRecord rec;
    unsigned i;

    fx_init(&fx);
    fx_ready(&fx);
    fx.up = 0;
    fx_step(&fx, 10u);
    fx.session = 8u;
    fx.up = 1;
    fx_ready(&fx);
    fx_tonet_originate(&fx, "700003");
    for (i = 0u; i < 70u; i++)
        fx_step(&fx, 10u);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS);
    assert(rec.payload[0] == 2u && rec.payload[1] == 0u);
    fx_tonet_status(&fx, 4u);
    fx_step(&fx, 10u);
    for (i = 0u; i < 60u; i++)
        fx_step(&fx, 10u);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.payload[0] == 4u);
    printf("link_agent: reconnect call ok\n");
}

/* 6. Stale generations drop; a newer session re-fences (calls end,
 * the agent re-registers under the new session). */
static void test_stale_generations(void)
{
    Fx fx;
    GsmLinkCtrlRecord rec;
    GsmLinkWireMsg m;
    uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 4u];
    unsigned n;
    unsigned before;
    unsigned i;

    fx_init(&fx);
    fx_ready(&fx);
    fx_tonet_originate(&fx, "700002");
    for (i = 0u; i < 70u; i++)
        fx_step(&fx, 10u);
    assert(fx.agent.call_active);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS);
    /* Older session: stale, dropped, call untouched. */
    before = (unsigned)fx.agent.counters.rx_stale_dropped;
    fx_msg_base(&fx, &m, GSM_LINK_WIRE_CALL_STATUS, NULL, 6u);
    memcpy(m.body.status.call_id, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", 32u);
    m.body.status.progress = GSM_LINK_WIRE_PROGRESS_CONNECTED;
    n = gsm_link_wire_build(&m, frame, sizeof frame);
    assert(n > 0u);
    gsm_link_agent_inject(&fx.agent, 0u, frame, n);
    fx_step(&fx, 10u);
    assert(fx.agent.counters.rx_stale_dropped == before + 1u);
    assert(fx.agent.call_active);
    assert(!fx_recv_net(&fx, &rec));
    /* Newer session: re-fence, local clear, back to REGISTER. */
    fx_msg_base(&fx, &m, GSM_LINK_WIRE_CALL_STATUS, NULL, 9u);
    memcpy(m.body.status.call_id, "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb", 32u);
    m.body.status.progress = GSM_LINK_WIRE_PROGRESS_RINGING;
    n = gsm_link_wire_build(&m, frame, sizeof frame);
    assert(n > 0u);
    gsm_link_agent_inject(&fx.agent, 0u, frame, n);
    fx_step(&fx, 10u);
    assert(fx.agent.session_generation == 9u);
    assert(!fx.agent.call_active);
    assert(gsm_link_agent_phase(&fx.agent) == GSM_LINK_AGENT_REGISTER);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    assert(rec.payload[0] == 2u && rec.payload[1] == 16u);
    assert(!fx_recv_net(&fx, &rec));
    printf("link_agent: stale generations ok\n");
}

/* 7. Backpressure: full from_net holds head-of-line with a counter;
 * blocked transport keeps staged bytes without losing takes. */
static void test_backpressure(void)
{
    Fx fx;
    GsmLinkCtrlRecord rec, out;
    unsigned i;

    fx_init(&fx);
    fx_ready(&fx);
    /* Fill from_net without receiving: the next network record holds. */
    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_STATUS;
    rec.payload[0] = 4u;
    rec.payload[1] = 1u;
    rec.payload_len = 2u;
    for (i = 0u; i < 32u; i++)
        assert(gsm_link_ctrl_deliver(&fx.ep, &rec));
    {
        GsmLinkWireMsg m;
        uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 4u];
        unsigned n;
        unsigned before = (unsigned)fx.agent.counters.ctrl_backpressure;
        fx_msg_base(&fx, &m, GSM_LINK_WIRE_CALL_STATUS, NULL, 7u);
        memcpy(m.body.status.call_id, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", 32u);
        m.body.status.progress = GSM_LINK_WIRE_PROGRESS_CONNECTED;
        n = gsm_link_wire_build(&m, frame, sizeof frame);
        assert(n > 0u);
        /* Adopt the MO leg first: the STATUS then needs a from_net
         * slot that is not there, so it holds head-of-line. */
        fx_tonet_originate(&fx, "700002");
        fx_step(&fx, 10u);
        gsm_link_agent_inject(&fx.agent, 0u, frame, n);
        fx_step(&fx, 10u);
        assert(fx.agent.call_active);
        assert(fx.agent.have_pending_net);
        assert(fx.agent.counters.ctrl_backpressure == before + 1u);
    }
    /* Free one slot so the retry can land, then drain everything:
     * 30 more fillers, then the held STATUS flows last. */
    {
        int saw_held = 0;
        unsigned drained = 0u;
        assert(fx_recv_net(&fx, &out));
        assert(out.payload[0] == 4u && out.payload[1] == 1u);
        fx_step(&fx, 10u);
        assert(!fx.agent.have_pending_net);
        while (fx_recv_net(&fx, &out)) {
            assert(out.kind == GSM_LINK_CTRL_CALL_STATUS);
            assert(out.payload[0] == 4u);
            if (out.payload[1] == 0u)
                saw_held = 1;
            drained++;
            assert(drained <= 32u);
        }
        assert(saw_held);
        assert(drained == 32u);
    }
    printf("link_agent: backpressure ok\n");
}

/* 8. Malformed inbound records die in the parser; the session and the
 * call survive them. */
static void test_malformed(void)
{
    Fx fx;
    GsmLinkCtrlRecord rec;
    unsigned i;
    unsigned before;

    fx_init(&fx);
    fx_ready(&fx);
    fx_tonet_originate(&fx, "700002");
    for (i = 0u; i < 70u; i++)
        fx_step(&fx, 10u);
    assert(fx.agent.call_active);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS);
    assert(rec.payload[0] == 2u);
    before = (unsigned)fx.agent.counters.rx_malformed_dropped;
    /* Bad length prefix. */
    {
        uint8_t bad[4] = {0xFFu, 0xFFu, 0xFFu, 0xFFu};
        gsm_link_agent_inject(&fx.agent, 0u, bad, sizeof bad);
        fx_step(&fx, 10u);
    }
    /* Well-formed envelope, wrong body shape (CALL_CLEAR needs fields). */
    {
        static const char badbody[] =
            "{\"v\": 1, \"type\": \"CALL_CLEAR\", \"op_id\": "
            "\"0123456789abcdef0123456789abcdef\", "
            "\"session_generation\": \"7\", \"machine_epoch\": \"1\", "
            "\"body\": {}}";
        uint8_t frame[4u + sizeof badbody];
        frame[0] = 0u;
        frame[1] = 0u;
        frame[2] = (uint8_t)((sizeof badbody - 1u) >> 8);
        frame[3] = (uint8_t)((sizeof badbody - 1u) & 0xFFu);
        memcpy(frame + 4u, badbody, sizeof badbody - 1u);
        gsm_link_agent_inject(&fx.agent, 0u, frame,
                              4u + sizeof badbody - 1u);
        fx_step(&fx, 10u);
    }
    /* Unknown message type. */
    {
        static const char unk[] =
            "{\"v\": 1, \"type\": \"NOPE\", \"op_id\": "
            "\"0123456789abcdef0123456789abcdef\", "
            "\"session_generation\": \"7\", \"machine_epoch\": \"1\", "
            "\"body\": {}}";
        uint8_t frame[4u + sizeof unk];
        frame[0] = 0u;
        frame[1] = 0u;
        frame[2] = (uint8_t)((sizeof unk - 1u) >> 8);
        frame[3] = (uint8_t)((sizeof unk - 1u) & 0xFFu);
        memcpy(frame + 4u, unk, sizeof unk - 1u);
        gsm_link_agent_inject(&fx.agent, 0u, frame, 4u + sizeof unk - 1u);
        fx_step(&fx, 10u);
    }
    assert(fx.agent.counters.rx_malformed_dropped >= before + 2u);
    assert(gsm_link_agent_phase(&fx.agent) == GSM_LINK_AGENT_READY);
    assert(fx.agent.call_active);
    /* A good record still flows afterwards. */
    {
        GsmLinkWireMsg m;
        uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 4u];
        unsigned n;
        fx_msg_base(&fx, &m, GSM_LINK_WIRE_CALL_STATUS, NULL, 7u);
        memcpy(m.body.status.call_id, "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", 32u);
        m.body.status.progress = GSM_LINK_WIRE_PROGRESS_CONNECTED;
        n = gsm_link_wire_build(&m, frame, sizeof frame);
        assert(n > 0u);
        gsm_link_agent_inject(&fx.agent, 0u, frame, n);
        fx_step(&fx, 10u);
        assert(fx_recv_net(&fx, &rec));
        assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS);
        assert(rec.payload[0] == 4u);
    }
    printf("link_agent: malformed ok\n");
}

/* 9. Clean shutdown zeroes credentials and parks DOWN; a credentialed
 * agent with no transport bytes configured sends nothing. */
static void test_shutdown(void)
{
    Fx fx;

    fx_init(&fx);
    fx_ready(&fx);
    assert(gsm_link_agent_phase(&fx.agent) == GSM_LINK_AGENT_READY);
    gsm_link_agent_shutdown(&fx.agent);
    assert(gsm_link_agent_phase(&fx.agent) == GSM_LINK_AGENT_DOWN);
    assert(fx.agent.config.credential_id[0] == 0);
    assert(fx.closed);
    /* Disabled: no credential and no invitation means no bytes. */
    {
        Fx bare;
        unsigned i;
        fx_init(&bare);
        memset(bare.cfg.credential_id, 0,
               sizeof bare.cfg.credential_id);
        gsm_link_agent_init(&bare.agent, &bare.cfg);
        gsm_link_agent_set_registration(&bare.agent, 1, 5u);
        for (i = 0u; i < 6u; i++)
            fx_step(&bare, 10u);
        assert(bare.c2s_len == 0u);
        assert(bare.dg_cap_n == 0u);
        assert(gsm_link_agent_phase(&bare.agent) ==
               GSM_LINK_AGENT_DOWN);
    }
    printf("link_agent: shutdown ok\n");
}

/* MT page: offer → answer → connected → second offer declined busy →
 * emulator hangup. */
static void test_mt_page(void)
{
    Fx fx;
    GsmLinkCtrlRecord rec;
    unsigned i;
    uint8_t req_bin[16];

    fx_init(&fx);
    fx_ready(&fx);
    memset(fx.page_call, 'c', 32u);
    memset(fx.page_req, 'd', 32u);
    fx.page_due = 1;
    fx_step(&fx, 10u);
    fx_step(&fx, 10u);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_PAGE);
    assert(rec.payload[0] == 1u);
    assert(gsm_link_crypto_unhex32("dddddddddddddddddddddddddddddddd",
                                  req_bin));
    assert(!memcmp(rec.payload + 1u, req_bin, 16u));
    assert(fx.agent.have_page);
    /* Answer with alerting: the pending offer adopts the call. */
    fx_tonet_status(&fx, 2u);
    fx_step(&fx, 10u);
    assert(!fx.agent.have_page);
    assert(fx.agent.call_active && !fx.agent.call_is_mo);
    assert(fx.seen.status_ringing == 1u);
    assert(!strcmp(fx.seen.last_progress_call,
                   "cccccccccccccccccccccccccccccccc"));
    /* A second offer while busy is declined without touching the call. */
    memset(fx.page_call, 'e', 32u);
    memset(fx.page_req, 'f', 32u);
    fx.page_due = 1;
    fx_step(&fx, 10u);
    fx_step(&fx, 10u);
    assert(fx.seen.page_cancel == 1u);
    assert(!strcmp(fx.seen.last_cancel_req,
                   "ffffffffffffffffffffffffffffffff"));
    assert(fx.seen.last_cancel_reason == (int)GSM_LINK_WIRE_BUSY);
    assert(fx.agent.call_active);
    assert(!fx_recv_net(&fx, &rec));
    /* Caller answers: server progress reaches the emulator as MT. */
    {
        GsmLinkWireMsg m;
        uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 4u];
        unsigned n;
        fx_msg_base(&fx, &m, GSM_LINK_WIRE_CALL_STATUS, NULL, 7u);
        memcpy(m.body.status.call_id, "cccccccccccccccccccccccccccccccc",
               32u);
        m.body.status.progress = GSM_LINK_WIRE_PROGRESS_CONNECTED;
        n = gsm_link_wire_build(&m, frame, sizeof frame);
        assert(n > 0u);
        gsm_link_agent_inject(&fx.agent, 0u, frame, n);
        fx_step(&fx, 10u);
        assert(fx_recv_net(&fx, &rec));
        assert(rec.kind == GSM_LINK_CTRL_CALL_STATUS);
        assert(rec.payload[0] == 4u && rec.payload[1] == 1u);
    }
    /* Emulator hangup closes with the offered call id, then the
     * quiescence echo comes back before silence. */
    fx_tonet_clear(&fx, 1u, 16u);
    fx_step(&fx, 10u);
    assert(fx.seen.clear == 1u);
    assert(!strcmp(fx.seen.last_clear_call,
                   "cccccccccccccccccccccccccccccccc"));
    assert(!fx.agent.call_active);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_END_ACK);
    assert(rec.payload_len == 0u);
    for (i = 0u; i < 4u; i++)
        fx_step(&fx, 10u);
    assert(!fx_recv_net(&fx, &rec));
    printf("link_agent: mt page ok\n");
}

/* Inbound SUBMIT/FETCH shapes stay refused: the relay must never
 * send client-to-server messages at us. */
static void test_sms_inbound_refused(void)
{
    Fx fx;
    GsmLinkWireMsg r;
    GsmLinkCtrlRecord rec;

    fx_init(&fx);
    fx.sms_grant = 1;
    fx_ready(&fx);
    fx_msg_base(&fx, &r, GSM_LINK_WIRE_SMS_SUBMIT, NULL, fx.session);
    strcpy(r.body.sms_submit.tpdu_b64, "QUI=");
    fx_inject_msg(&fx, &r);
    fx_msg_base(&fx, &r, GSM_LINK_WIRE_SMS_FETCH, NULL, fx.session);
    r.body.sms_fetch.cursor = 0u;
    fx_inject_msg(&fx, &r);
    fx_step(&fx, 10u);
    assert(fx.seen.error == 2u);
    assert(fx.seen.last_error_code == (int)GSM_LINK_WIRE_UNSUPPORTED);
    assert(fx.agent.counters.sms_refused == 2u);
    assert(gsm_link_agent_phase(&fx.agent) == GSM_LINK_AGENT_READY);
    assert(!(fx.agent.granted_caps & GSM_LINK_WIRE_CAP_SMS));
    fx_msg_base(&fx,&r,GSM_LINK_WIRE_SMS_ACCEPTED,NULL,fx.session);
    fx_inject_msg(&fx,&r); fx_step(&fx,10u);
    assert(!fx_recv_net(&fx,&rec)); /* Unoffered grants cannot drive the BTS. */
    printf("link_agent: sms inbound refused ok\n");
}

/* Routed SMS end to end at the agent boundary: SUBMIT staging,
 * ACCEPTED forwarding, FETCH cadence, content DELIVER with cursor
 * adoption and unacked gating, empty-poll drops, poison forwarding,
 * ERROR correlation both ways, and malformed-input accounting. */
static void test_sms_routed(void)
{
    static const char opA[33] = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
    static const char opB[33] = "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb";
    static const uint8_t hello_tpdu[2] = { 0x41u, 0x42u };
    Fx fx;
    GsmLinkCtrlRecord rec;
    GsmLinkWireMsg r;
    uint8_t op_bin[16];
    unsigned i;

    fx_init(&fx);
    fx.sms_grant = 1;
    fx.cfg.volatile_sms_fixture = 1;
    gsm_link_agent_init(&fx.agent,&fx.cfg);
    gsm_link_agent_set_registration(&fx.agent,1,5u);
    fx_ready(&fx);
    assert(fx.agent.counters.sms_fetch_polls == 0u);

    /* SUBMIT stages a wire record with base64 TPDU + harness op. */
    fx_tonet_sms_submit(&fx, opA, hello_tpdu, sizeof hello_tpdu);
    fx_step(&fx, 10u);
    assert(fx.seen.sms_submit == 1u);
    assert(!strcmp(fx.seen.last_submit_op, opA));
    assert(!strcmp(fx.seen.last_submit_tpdu, "QUI="));

    /* Malformed to_net SMS is refused without wire traffic. */
    {
        unsigned before = fx.agent.counters.ctrl_unsupported;
        unsigned nsub = fx.seen.sms_submit;
        GsmLinkCtrlRecord bad;

        memset(&bad, 0, sizeof bad);
        bad.kind = GSM_LINK_CTRL_SMS_SUBMIT;
        assert(gsm_link_ctrl_send(&fx.ep, &bad));
        fx_step(&fx, 10u);
        assert(fx.seen.sms_submit == nsub);
        memset(&bad, 0, sizeof bad);
        bad.kind = GSM_LINK_CTRL_SMS_SUBMIT;
        memset(bad.op_id, 0, sizeof bad.op_id);
        bad.payload[0] = 0x41u;
        bad.payload_len = 1u;
        assert(gsm_link_ctrl_send(&fx.ep, &bad));
        fx_step(&fx, 10u);
        assert(fx.seen.sms_submit == nsub);
        assert(fx.agent.counters.ctrl_unsupported == before + 2u);
    }

    /* ACCEPTED forwards to the harness with the submit op. */
    fx_msg_base(&fx, &r, GSM_LINK_WIRE_SMS_ACCEPTED, opA, fx.session);
    fx_inject_msg(&fx, &r);
    fx_step(&fx, 10u);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_SMS_RESULT);
    assert(rec.payload_len == 1u);
    assert(rec.payload[0] == (uint8_t)GSM_LINK_WIRE_SMS_OUTCOME_ACCEPTED);
    assert(gsm_link_crypto_unhex32(opA, op_bin) != 0);
    assert(!memcmp(rec.op_id, op_bin, sizeof op_bin));
    assert(!fx_recv_net(&fx, &rec));

    /* FETCH fires on cadence with cursor 0, then waits out the interval. */
    for (i = 0u; i < 400u && fx.seen.sms_fetch == 0u; i++)
        fx_step(&fx, 10u);
    assert(fx.seen.sms_fetch == 1u);
    assert(fx.seen.last_fetch_cursor == 0u);
    assert(fx.agent.counters.sms_fetch_polls == 1u);
    for (i = 0u; i < 100u; i++)
        fx_step(&fx, 10u);
    assert(fx.seen.sms_fetch == 1u);

    /* Content RESULT delivers raw TPDU + record op, adopts the cursor,
     * and arms the unacked gate. */
    {
        static const char opR[33] = "cccccccccccccccccccccccccccccccc";
        char fetch_op[33];

        memcpy(fetch_op, fx.seen.last_fetch_op, sizeof fetch_op);
        fx_msg_base(&fx, &r, GSM_LINK_WIRE_SMS_RESULT, opR, fx.session);
        r.body.sms_result.outcome = GSM_LINK_WIRE_SMS_WAITING;
        r.body.sms_result.has_tpdu = 1;
        strcpy(r.body.sms_result.tpdu_b64, "QUI=");
        r.body.sms_result.has_cursor = 1;
        r.body.sms_result.cursor = 5u;
        fx_inject_msg(&fx, &r);
        fx_step(&fx, 10u);
        assert(fx_recv_net(&fx, &rec));
        assert(rec.kind == GSM_LINK_CTRL_SMS_DELIVER);
        assert(rec.payload_len == 2u);
        assert(rec.payload[0] == 0x41u && rec.payload[1] == 0x42u);
        assert(gsm_link_crypto_unhex32(opR, op_bin) != 0);
        assert(!memcmp(rec.op_id, op_bin, sizeof op_bin));
        assert(!fx_recv_net(&fx, &rec));

        /* While unacked, FETCH stays suppressed. */
        for (i = 0u; i < 300u; i++)
            fx_step(&fx, 10u);
        assert(fx.seen.sms_fetch == 1u);

        /* An ack for another op does not clear the gate. */
        fx_tonet_sms_ack(&fx, opB, (uint8_t)GSM_LINK_WIRE_SMS_HANDSET_ACKED);
        fx_step(&fx, 10u);
        assert(fx.seen.sms_result == 1u);
        assert(!strcmp(fx.seen.last_result_op, opB));
        for (i = 0u; i < 250u; i++)
            fx_step(&fx, 10u);
        assert(fx.seen.sms_fetch == 1u);

        /* The matching ack clears the gate; the next FETCH carries
         * the adopted cursor. */
        fx_tonet_sms_ack(&fx, opR, (uint8_t)GSM_LINK_WIRE_SMS_HANDSET_ACKED);
        fx_step(&fx, 10u);
        assert(fx.seen.sms_result == 2u);
        assert(!strcmp(fx.seen.last_result_op, opR));
        assert(!fx.seen.last_result_hastpdu);
        for (i = 0u; i < 300u && fx.seen.sms_fetch == 1u; i++)
            fx_step(&fx, 10u);
        assert(fx.seen.sms_fetch == 2u);
        assert(fx.seen.last_fetch_cursor == 5u);
        memcpy(fetch_op, fx.seen.last_fetch_op, sizeof fetch_op);

        /* Empty poll echoing our FETCH op drops silently. */
        fx_server_sms_result(&fx, fetch_op,
                             (unsigned)GSM_LINK_WIRE_SMS_WAITING,
                             NULL, 0, 0u);
        fx_step(&fx, 10u);
        assert(!fx_recv_net(&fx, &rec));

        /* Poison (unknown op, failed, no content) forwards for harness
         * correlation. */
        {
            char poison[33];
            uint8_t poison_bin[16];

            fx_fresh_op(&fx, poison);
            fx_server_sms_result(&fx, poison,
                                 (unsigned)GSM_LINK_WIRE_SMS_FAILED,
                                 NULL, 0, 0u);
            fx_step(&fx, 10u);
            assert(fx_recv_net(&fx, &rec));
            assert(rec.kind == GSM_LINK_CTRL_SMS_RESULT);
            assert(rec.payload_len == 1u);
            assert(rec.payload[0] == (uint8_t)GSM_LINK_WIRE_SMS_FAILED);
            assert(gsm_link_crypto_unhex32(poison, poison_bin) != 0);
            assert(!memcmp(rec.op_id, poison_bin, sizeof poison_bin));
            assert(!fx_recv_net(&fx, &rec));
        }
    }

    /* Server ERROR naming a harness SUBMIT forwards failed. */
    {
        GsmLinkWireMsg e;

        fx_tonet_sms_submit(&fx, opB, hello_tpdu, sizeof hello_tpdu);
        fx_step(&fx, 10u);
        assert(fx.seen.sms_submit == 2u);
        fx_msg_base(&fx, &e, GSM_LINK_WIRE_ERROR, opB, fx.session);
        e.body.error.has_op_id = 1;
        e.body.error.code = GSM_LINK_WIRE_RATE_LIMITED;
        e.body.error.retry = 1;
        fx_inject_msg(&fx, &e);
        fx_step(&fx, 10u);
        assert(fx_recv_net(&fx, &rec));
        assert(rec.kind == GSM_LINK_CTRL_SMS_RESULT);
        assert(rec.payload_len == 1u);
        assert(rec.payload[0] == (uint8_t)GSM_LINK_WIRE_SMS_FAILED);
        assert(gsm_link_crypto_unhex32(opB, op_bin) != 0);
        assert(!memcmp(rec.op_id, op_bin, sizeof op_bin));
    }

    /* Server ERROR naming our FETCH op drops and counts. */
    {
        GsmLinkWireMsg e;
        char fetch_op[33];
        unsigned long dropped_before = fx.agent.counters.sms_dropped;

        memcpy(fetch_op, fx.seen.last_fetch_op, sizeof fetch_op);
        fx_msg_base(&fx, &e, GSM_LINK_WIRE_ERROR, fetch_op, fx.session);
        e.body.error.has_op_id = 1;
        e.body.error.code = GSM_LINK_WIRE_TEMPORARY_FAILURE;
        e.body.error.retry = 0;
        fx_inject_msg(&fx, &e);
        fx_step(&fx, 10u);
        assert(!fx_recv_net(&fx, &rec));
        assert(fx.agent.counters.sms_dropped == dropped_before + 1u);
    }

    /* Malformed to_net ack shapes are refused without wire traffic. */
    {
        unsigned before = fx.agent.counters.ctrl_unsupported;
        unsigned nres = fx.seen.sms_result;
        GsmLinkCtrlRecord bad;

        memset(&bad, 0, sizeof bad);
        bad.kind = GSM_LINK_CTRL_SMS_RESULT;
        assert(gsm_link_crypto_unhex32(opB, bad.op_id) != 0);
        bad.payload_len = 0u;
        assert(gsm_link_ctrl_send(&fx.ep, &bad));
        fx_step(&fx, 10u);
        bad.payload[0] = (uint8_t)GSM_LINK_WIRE_SMS_WAITING;
        bad.payload_len = 1u;
        assert(gsm_link_ctrl_send(&fx.ep, &bad));
        fx_step(&fx, 10u);
        memset(&bad, 0, sizeof bad);
        bad.kind = GSM_LINK_CTRL_SMS_RESULT;
        bad.payload[0] = (uint8_t)GSM_LINK_WIRE_SMS_HANDSET_ACKED;
        bad.payload_len = 1u;
        assert(gsm_link_ctrl_send(&fx.ep, &bad));
        fx_step(&fx, 10u);
        assert(fx.seen.sms_result == nres);
        assert(fx.agent.counters.ctrl_unsupported == before + 3u);
    }
    printf("link_agent: sms routed ok\n");
}

/* Busy destination: server ERROR maps to a local clear with cause 17. */
static void test_reject_originate(void)
{
    Fx fx;
    GsmLinkCtrlRecord rec;
    unsigned i;

    fx_init(&fx);
    fx.reject_orig = 1;
    fx_ready(&fx);
    fx_tonet_originate(&fx, "700009");
    for (i = 0u; i < 6u; i++)
        fx_step(&fx, 10u);
    assert(fx_recv_net(&fx, &rec));
    assert(rec.kind == GSM_LINK_CTRL_CALL_CLEAR);
    assert(rec.payload[0] == 2u && rec.payload[1] == 17u &&
           rec.payload[2] == 1u);
    assert(!fx.agent.call_active && !fx.agent.have_orig_op);
    assert(gsm_link_agent_phase(&fx.agent) == GSM_LINK_AGENT_READY);
    printf("link_agent: reject originate ok\n");
}

int main(void)
{
    test_auth_failure();
    test_mo_call_delayed();
    test_mo_media_timestamps();
    test_mo_reject_after_adoption();
    test_mo_cancel();
    test_disconnect();
    test_machine_epoch_retirement();
    test_reconnect_call();
    test_stale_generations();
    test_backpressure();
    test_malformed();
    test_shutdown();
    test_mt_page();
    test_sms_inbound_refused();
    test_sms_routed();
    test_reject_originate();
    printf("gsm_link_agent: ALL LINK AGENT CHECKS PASSED\n");
    return 0;
}
