/* Pure network owner: reliable SMS backpressure cannot hold call control. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "net/gsm_link_agent.h"
#include "net/gsm_link_agent_sms.h"
#include "gsm/bts/gsm_link_endpoint.h"

typedef struct Fixture {
    GsmLinkAgent agent;
    GsmLinkEndpoint endpoint;
    unsigned up, ready, block_receive, block_sms, fragment, random, received;
    uint8_t control[16384], sms[16384];
    unsigned control_len, sms_len;
    GsmLinkWireMsg last_received;
} Fixture;

static unsigned send_bytes(void *ctx, unsigned stream, const uint8_t *bytes, unsigned len)
{
    Fixture *f = ctx;
    uint8_t *out = stream == 0u ? f->control : f->sms;
    unsigned *used = stream == 0u ? &f->control_len : &f->sms_len;
    assert(stream == 0u || stream == 4u);
    if (stream == 4u && f->block_sms) return 0;
    if (stream == 4u && f->fragment && len > f->fragment) len = f->fragment;
    assert(*used + len <= sizeof f->control);
    memcpy(out + *used, bytes, len); *used += len;
    return len;
}
static int up(void *ctx) { return ((Fixture *)ctx)->up; }
static int ready(void *ctx) { return ((Fixture *)ctx)->ready; }
static void close_transport(void *ctx) { ((Fixture *)ctx)->up = 0u; }
static void random_bytes(void *ctx, uint8_t *out, unsigned len)
{
    Fixture *f = ctx;
    for (unsigned i = 0; i < len; ++i) out[i] = (uint8_t)++f->random;
}
static int receive(void *ctx, const GsmLinkWireMsg *m)
{
    Fixture *f = ctx;
    if (f->block_receive) return 0;
    f->last_received = *m; ++f->received; return 1;
}
static void init(Fixture *f, int durable_ready)
{
    GsmLinkAgentConfig cfg = {0};
    memset(f, 0, sizeof *f); f->up = 1u; f->ready = (unsigned)durable_ready;
    cfg.transport.ctx = f; cfg.transport.send = send_bytes;
    cfg.transport.is_up = up; cfg.transport.close = close_transport;
    cfg.transport.random_bytes = random_bytes;
    cfg.sms = (GsmLinkAgentSmsSink){f, ready, receive};
    strcpy(cfg.device_id, "device-a"); strcpy(cfg.credential_id, "credential-a");
    memset(cfg.device_secret, 0x51, sizeof cfg.device_secret); cfg.machine_epoch = 7u;
    gsm_link_endpoint_init(&f->endpoint); gsm_link_endpoint_set_enabled(&f->endpoint, 1);
    gsm_link_agent_init(&f->agent, &cfg);
    gsm_link_agent_set_registration(&f->agent, 1, 7u);
}
static GsmLinkWireMsg message(GsmLinkWireType type, uint64_t session)
{
    GsmLinkWireMsg m = {0};
    m.type = type; m.has_op_id = 1;
    strcpy(m.op_id, "0123456789abcdef0123456789abcdef");
    m.machine_epoch = 7u; m.session_generation = session;
    return m;
}
static void inject(Fixture *f, unsigned stream, const GsmLinkWireMsg *m)
{
    uint8_t bytes[4100]; unsigned n = gsm_link_wire_build(m, bytes, sizeof bytes);
    assert(n);
    if (stream == 4u) assert(gsm_link_agent_sms_inject(&f->agent, bytes, n));
    else gsm_link_agent_inject(&f->agent, stream, bytes, n);
}
static unsigned record(const uint8_t *bytes, unsigned len, GsmLinkWireMsg *m)
{
    assert(len >= 4u);
    unsigned n = ((unsigned)bytes[0] << 24) | ((unsigned)bytes[1] << 16) |
                 ((unsigned)bytes[2] << 8) | bytes[3];
    assert(n + 4u <= len && gsm_link_wire_parse(bytes, n + 4u, m));
    return n + 4u;
}
static void handshake(Fixture *f, unsigned caps)
{
    GsmLinkWireMsg m;
    gsm_link_agent_step(&f->agent, &f->endpoint, 100u);
    record(f->control, f->control_len, &m);
    assert(m.type == GSM_LINK_WIRE_HELLO &&
           !!(m.body.hello.capabilities & GSM_LINK_WIRE_CAP_SMS) == !!f->ready);
    f->control_len = 0u;
    m = message(GSM_LINK_WIRE_WELCOME, 9u);
    strcpy(m.body.welcome.device_id, "device-a"); strcpy(m.body.welcome.extension, "700001");
    m.body.welcome.session_generation = 9u; m.body.welcome.lease_seconds = 60u;
    m.body.welcome.capabilities_granted = caps;
    inject(f, 0u, &m); gsm_link_agent_step(&f->agent, &f->endpoint, 101u);
    record(f->control, f->control_len, &m);
    assert(m.type == GSM_LINK_WIRE_REGISTER &&
           !!(m.body.reg.services & GSM_LINK_WIRE_CAP_SMS) ==
           !!(f->ready && (caps & GSM_LINK_WIRE_CAP_SMS)));
    f->control_len = 0u;
    m = message(GSM_LINK_WIRE_REGISTERED, 9u);
    m.body.registered.session_generation = 9u; m.body.registered.lease_seconds = 60u;
    m.body.registered.services_granted = caps & ~GSM_LINK_WIRE_CAP_MEDIA_FR;
    inject(f, 0u, &m); gsm_link_agent_step(&f->agent, &f->endpoint, 102u);
    assert(f->agent.phase == GSM_LINK_AGENT_READY);
}
static void retained_sms_and_call_page(void)
{
    Fixture f; GsmLinkWireMsg m; GsmLinkCtrlRecord ctrl;
    init(&f, 1); handshake(&f, GSM_LINK_WIRE_CLIENT_CAPABILITIES | GSM_LINK_WIRE_CAP_SMS);
    f.block_receive = 1u;
    m = message(GSM_LINK_WIRE_SMS_ACCEPTED, 9u); inject(&f, 4u, &m);
    unsigned held = f.agent.sms_stream.in_len;
    gsm_link_agent_step(&f.agent, &f.endpoint, 103u);
    assert(held && f.agent.sms_stream.in_len == held && !f.received);
    m = message(GSM_LINK_WIRE_PAGE, 9u);
    strcpy(m.body.page.call_id, "11111111111111111111111111111111");
    strcpy(m.body.page.request_id, "22222222222222222222222222222222");
    m.body.page.for_session = 9u; m.body.page.expiry = 5000u;
    m.body.page.min_machine_generation = 7u;
    inject(&f, 0u, &m); gsm_link_agent_step(&f.agent, &f.endpoint, 104u);
    assert(gsm_link_ctrl_recv(&f.endpoint, &ctrl) && ctrl.kind == GSM_LINK_CTRL_PAGE);
    assert(f.agent.sms_stream.in_len == held && !f.received);
    f.block_receive = 0u; gsm_link_agent_step(&f.agent, &f.endpoint, 105u);
    assert(f.received == 1u && !f.agent.sms_stream.in_len &&
           f.last_received.type == GSM_LINK_WIRE_SMS_ACCEPTED);
    m = message(GSM_LINK_WIRE_SMS_ACCEPTED, 8u); inject(&f, 4u, &m);
    gsm_link_agent_step(&f.agent, &f.endpoint, 106u);
    assert(f.received == 1u && !f.agent.sms_stream.in_len);
    puts("SMS stream: semantic retention, stale-generation fencing, independent call PAGE");
}
static void partial_output_and_reset(void)
{
    Fixture f; GsmLinkWireMsg m; unsigned admitted = 0u, parsed = 0u, at = 0u;
    init(&f, 1); handshake(&f, GSM_LINK_WIRE_CLIENT_CAPABILITIES | GSM_LINK_WIRE_CAP_SMS);
    m = message(GSM_LINK_WIRE_SMS_SUBMIT, 9u); strcpy(m.body.sms_submit.tpdu_b64, "AQI=");
    f.block_sms = 1u;
    while (gsm_link_agent_sms_send(&f.agent, &m)) ++admitted;
    assert(admitted && f.agent.sms_stream.out_len);
    GsmLinkCtrlRecord ctrl = {0}; ctrl.kind = GSM_LINK_CTRL_CALL_ORIGINATE;
    ctrl.payload_len = 7u; memcpy(ctrl.payload, "700002", 7u);
    assert(gsm_link_ctrl_send(&f.endpoint, &ctrl));
    gsm_link_agent_step(&f.agent, &f.endpoint, 103u);
    record(f.control, f.control_len, &m); assert(m.type == GSM_LINK_WIRE_CALL_ORIGINATE);
    assert(!f.sms_len && f.agent.sms_stream.out_len);
    f.block_sms = 0u; f.fragment = 17u;
    for (unsigned i = 0; i < 100u && f.agent.sms_stream.out_len; ++i)
        gsm_link_agent_step(&f.agent, &f.endpoint, 104u + i);
    assert(!f.agent.sms_stream.out_len);
    while (at < f.sms_len) {
        at += record(f.sms + at, f.sms_len - at, &m);
        assert(m.type == GSM_LINK_WIRE_SMS_SUBMIT && !strcmp(m.body.sms_submit.tpdu_b64, "AQI="));
        ++parsed;
    }
    assert(parsed == admitted);
    m = message(GSM_LINK_WIRE_SMS_QUERY, 9u); assert(gsm_link_agent_sms_send(&f.agent, &m));
    f.up = 0u; gsm_link_agent_step(&f.agent, &f.endpoint, 300u);
    assert(f.agent.phase == GSM_LINK_AGENT_DOWN && !f.agent.sms_stream.out_len &&
           !f.agent.sms_stream.in_len && f.agent.config.sms.ctx == &f);
    puts("SMS stream: bounded partial reliable output and connection reset preserve controller ownership");
}
static void unoffered_and_ungranted(void)
{
    Fixture f; GsmLinkWireMsg m = message(GSM_LINK_WIRE_SMS_QUERY, 9u);
    init(&f, 0); handshake(&f, GSM_LINK_WIRE_CLIENT_CAPABILITIES | GSM_LINK_WIRE_CAP_SMS);
    assert(!(f.agent.granted_caps & GSM_LINK_WIRE_CAP_SMS));
    f.ready = 1u; assert(!gsm_link_agent_sms_send(&f.agent, &m));
    init(&f, 1); handshake(&f, GSM_LINK_WIRE_CLIENT_CAPABILITIES);
    assert(!gsm_link_agent_sms_send(&f.agent, &m));
    puts("SMS stream: durable readiness and negotiated capability are both required");
}
int main(void)
{
    retained_sms_and_call_page(); partial_output_and_reset(); unoffered_and_ungranted();
    return 0;
}
