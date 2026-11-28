/* Internet handset-link network agent (client side).  See
 * gsm_link_agent.h for the contract. */
#include "net/gsm_link_agent.h"
#include "net/gsm_link_agent_internal.h"

#include <string.h>

#include "gsm/bts/gsm_link_endpoint.h"
#include "net/gsm_link_crypto.h"

/* Milestone bits from gsm_live_peer.h (kept numeric here so the worker
 * does not include harness headers). */
enum {
    AGENT_MS_ORIGINATE = 1u,
    AGENT_MS_ALERTING = 2u,
    AGENT_MS_CONNECTED = 4u
};

/* from_net leg byte: 0 = MO echo, 1 = MT offer/update. */
enum {
    AGENT_LEG_MO = 0u,
    AGENT_LEG_MT = 1u
};

static int op_random(GsmLinkAgent *agent, char out_hex[33],
                     uint8_t out_bin[16])
{
    if (!agent->config.transport.random_bytes)
        return 0;
    agent->config.transport.random_bytes(agent->config.transport.ctx,
                                         out_bin, 16u);
    gsm_link_crypto_hex32(out_bin, out_hex);
    return 1;
}

/* Recent-op ring helpers for SMS correlation.  The agent mints FETCH
 * ops (empty-poll echoes name one) and records harness SUBMIT ops
 * (server ERRORs name one); both rings just need membership tests. */
static int sms_op_known(const char ring[][33], unsigned n,
                        const char *op_hex)
{
    unsigned i;

    if (!op_hex)
        return 0;
    for (i = 0u; i < n; i++) {
        if (!memcmp(ring[i], op_hex, 32u))
            return 1;
    }
    return 0;
}

static void sms_op_note(char ring[][33], unsigned n, unsigned *head,
                        const char *op_hex)
{
    memcpy(ring[*head % n], op_hex, 32u);
    ring[*head % n][32] = 0;
    *head = (*head + 1u) % n;
}



static void base_msg(GsmLinkAgent *agent, GsmLinkWireMsg *msg,
                     GsmLinkWireType type, const char op_hex[33],
                     uint64_t session)
{
    memset(msg, 0, sizeof *msg);
    msg->type = type;
    if (op_hex) {
        memcpy(msg->op_id, op_hex, 32u);
        msg->op_id[32] = 0;
        msg->has_op_id = 1;
    }
    msg->session_generation = session;
    msg->machine_epoch = agent->config.machine_epoch;
}

/* Deliver a from_net record; on a full queue hold it head-of-line and
 * report backpressure.  Returns 1 if the queue accepted (or held). */
static int deliver_net(GsmLinkAgent *agent, struct GsmLinkEndpoint *ep,
                       uint8_t kind, const uint8_t op_bin[16],
                       uint64_t session, uint64_t epoch,
                       const uint8_t *payload, unsigned payload_len)
{
    GsmLinkCtrlRecord rec;

    if (agent->have_pending_net)
        return 0;
    memset(&rec, 0, sizeof rec);
    rec.kind = kind;
    if (op_bin)
        memcpy(rec.op_id, op_bin, sizeof rec.op_id);
    rec.session_generation = session;
    rec.machine_epoch = epoch;
    if (payload_len > sizeof rec.payload)
        return 0;
    if (payload_len && payload)
        memcpy(rec.payload, payload, payload_len);
    rec.payload_len = (uint16_t)payload_len;
    if (!gsm_link_ctrl_deliver(ep, &rec)) {
        agent->have_pending_net = 1;
        agent->pending_net_kind = kind;
        if (op_bin)
            memcpy(agent->pending_net_op, op_bin,
                   sizeof agent->pending_net_op);
        else
            memset(agent->pending_net_op, 0,
                   sizeof agent->pending_net_op);
        agent->pending_net_session = session;
        agent->pending_net_epoch = epoch;
        if (payload_len && payload)
            memcpy(agent->pending_net_payload, payload, payload_len);
        agent->pending_net_len = payload_len;
        agent->counters.ctrl_backpressure++;
        return 1;
    }
    return 1;
}

static int retry_pending_net(GsmLinkAgent *agent,
                             struct GsmLinkEndpoint *ep)
{
    GsmLinkCtrlRecord rec;

    if (!agent->have_pending_net)
        return 1;
    memset(&rec, 0, sizeof rec);
    rec.kind = agent->pending_net_kind;
    memcpy(rec.op_id, agent->pending_net_op, sizeof rec.op_id);
    rec.session_generation = agent->pending_net_session;
    rec.machine_epoch = agent->pending_net_epoch;
    memcpy(rec.payload, agent->pending_net_payload,
           agent->pending_net_len);
    rec.payload_len = (uint8_t)agent->pending_net_len;
    if (!gsm_link_ctrl_deliver(ep, &rec)) {
        agent->counters.ctrl_backpressure++;
        return 0;
    }
    agent->have_pending_net = 0;
    return 1;
}

/* Drop call and page context without notifying (transport loss calls
 * this before emitting its own single clear). */
static void drop_call_ctx(GsmLinkAgent *agent)
{
    agent->call_active = 0;
    agent->call_is_mo = 0;
    agent->have_orig_op = 0;
    agent->have_page = 0;
    /* Staged datagrams die with the context: deliver_datagrams does
     * not re-gate, so anything left staged would otherwise leak into
     * the endpoint after the drop (and defeat the CALL_END_ACK
     * ordering). */
    agent->dg_head = 0u;
    agent->dg_tail = 0u;
}

void gsm_link_agent_init(GsmLinkAgent *agent,
                         const GsmLinkAgentConfig *config)
{
    if (!agent)
        return;
    memset(agent, 0, sizeof *agent);
    if (config)
        agent->config = *config;
    agent->phase = GSM_LINK_AGENT_DOWN;
}

void gsm_link_agent_shutdown(GsmLinkAgent *agent)
{
    if (!agent)
        return;
    if (agent->config.transport.close)
        agent->config.transport.close(agent->config.transport.ctx);
    memset(agent, 0, sizeof *agent);
    agent->phase = GSM_LINK_AGENT_DOWN;
}

void gsm_link_agent_transport_changed(GsmLinkAgent *agent, int up)
{
    if (!agent)
        return;
    agent->sig_have = 1;
    agent->sig_up = up ? 1 : 0;
}

GsmLinkAgentPhase gsm_link_agent_phase(const GsmLinkAgent *agent)
{
    return agent ? agent->phase : GSM_LINK_AGENT_DOWN;
}

const GsmLinkAgentCounters *gsm_link_agent_counters(
    const GsmLinkAgent *agent)
{
    return agent ? &agent->counters : NULL;
}

static int send_hello(GsmLinkAgent *agent)
{
    GsmLinkWireMsg msg;
    char op_hex[33];
    uint8_t op_bin[16];

    if (!op_random(agent, op_hex, op_bin))
        return 0;
    base_msg(agent, &msg, GSM_LINK_WIRE_HELLO, op_hex, 0u);
    msg.body.hello.versions[0] = 1u;
    msg.body.hello.version_count = 1u;
    agent->offered_caps=gsm_link_agent_offered_capabilities(agent);
    msg.body.hello.capabilities=agent->offered_caps;
    return gsm_link_agent_i_stage_record(agent, &msg);
}

/* AUTH proof = base64(HMAC-SHA256(secret, "dct3-auth-v1" || 0x00 ||
 * op_id_bytes || device_id_utf8)).  The op_id is fresh per connection,
 * so the proof never replays. */
static int send_auth(GsmLinkAgent *agent)
{
    GsmLinkWireMsg msg;
    char op_hex[33];
    uint8_t op_bin[16];
    uint8_t proof[32];
    uint8_t transcript[13u + 1u + 16u + 128u];
    unsigned tlen;
    unsigned id_len;

    if (!agent->config.credential_id[0] || !op_random(agent, op_hex, op_bin))
        return 0;
    id_len = 0u;
    while (id_len < sizeof agent->config.device_id - 1u &&
           agent->config.device_id[id_len])
        id_len++;
    if (13u + 1u + 16u + id_len > sizeof transcript)
        return 0;
    memcpy(transcript, GSM_LINK_CRYPTO_AUTH_DOMAIN, 12u);
    transcript[12] = 0u;
    memcpy(transcript + 13u, op_bin, 16u);
    memcpy(transcript + 29u, agent->config.device_id, id_len);
    tlen = 29u + id_len;
    if (!gsm_link_crypto_hmac_sha256(agent->config.device_secret,
                                    sizeof agent->config.device_secret,
                                    transcript, tlen, proof))
        return 0;
    base_msg(agent, &msg, GSM_LINK_WIRE_AUTH, op_hex, 0u);
    memcpy(msg.body.auth.credential_id, agent->config.credential_id,
           sizeof msg.body.auth.credential_id - 1u);
    msg.body.auth.credential_id[sizeof msg.body.auth.credential_id - 1u] = 0;
    gsm_link_crypto_b64_44(proof, msg.body.auth.proof_b64);
    memcpy(agent->pending_auth_op, op_hex, sizeof agent->pending_auth_op);
    return gsm_link_agent_i_stage_record(agent, &msg);
}

static int send_enroll(GsmLinkAgent *agent)
{
    GsmLinkWireMsg msg;
    char op_hex[33];
    uint8_t op_bin[16];

    if (!agent->config.invitation[0] || !op_random(agent, op_hex, op_bin))
        return 0;
    base_msg(agent, &msg, GSM_LINK_WIRE_ENROLL, op_hex, 0u);
    memcpy(msg.body.enroll.invitation, agent->config.invitation,
           sizeof msg.body.enroll.invitation - 1u);
    msg.body.enroll.invitation[sizeof msg.body.enroll.invitation - 1u] = 0;
    return gsm_link_agent_i_stage_record(agent, &msg);
}

static int send_register(GsmLinkAgent *agent)
{
    GsmLinkWireMsg msg;
    char op_hex[33];
    uint8_t op_bin[16];

    if (!op_random(agent, op_hex, op_bin))
        return 0;
    base_msg(agent, &msg, GSM_LINK_WIRE_REGISTER,
             op_hex, agent->session_generation);
    msg.body.reg.machine_epoch = agent->config.machine_epoch;
    msg.body.reg.services=GSM_LINK_WIRE_CAP_VOICE |
        (agent->offered_caps & agent->granted_caps & GSM_LINK_WIRE_CAP_SMS);
    return gsm_link_agent_i_stage_record(agent, &msg);
}

static int send_presence(GsmLinkAgent *agent)
{
    GsmLinkWireMsg msg;
    char op_hex[33];
    uint8_t op_bin[16];

    if (!op_random(agent, op_hex, op_bin))
        return 0;
    base_msg(agent, &msg, GSM_LINK_WIRE_PRESENCE,
             op_hex, agent->session_generation);
    msg.body.presence.status = agent->call_active ?
        GSM_LINK_WIRE_PRESENCE_CONNECTED : GSM_LINK_WIRE_PRESENCE_REGISTERED;
    msg.body.presence.machine_epoch = agent->config.machine_epoch;
    if (!gsm_link_agent_i_stage_record(agent, &msg))
        return 0;
    agent->counters.heartbeat_sent++;
    return 1;
}

/* Adopt a call context (fresh media epoch + sequence on every new call;
 * calls never resume across transport loss or re-fence). */
static int adopt_call(GsmLinkAgent *agent, const char call_hex[33],
                      int is_mo)
{
    uint8_t rnd[4];

    if (!agent->config.transport.random_bytes)
        return 0;
    if (!gsm_link_crypto_unhex32(call_hex, agent->call_id_bin))
        return 0;
    memcpy(agent->call_id_hex, call_hex, 32u);
    agent->call_id_hex[32] = 0;
    agent->config.transport.random_bytes(agent->config.transport.ctx,
                                         rnd, sizeof rnd);
    agent->media_epoch = (uint32_t)rnd[0] | ((uint32_t)rnd[1] << 8) |
                         ((uint32_t)rnd[2] << 16) |
                         ((uint32_t)rnd[3] << 24);
    if (!agent->media_epoch)
        agent->media_epoch = 1u;
    agent->config.transport.random_bytes(agent->config.transport.ctx,
                                         rnd, sizeof rnd);
    agent->seq_next = (uint32_t)rnd[0] | ((uint32_t)rnd[1] << 8) |
                      ((uint32_t)rnd[2] << 16) |
                      ((uint32_t)rnd[3] << 24);
    agent->call_active = 1;
    agent->call_is_mo = is_mo ? 1 : 0;
    agent->ul_have_ts = 0;
    agent->dl_have_seq = 0;
    agent->dl_have_peer = 0;
    agent->dl_have_peer_epoch = 0;
    agent->datagram_window_count = 0;
    return 1;
}

static int from_net_status(GsmLinkAgent *agent,
                           struct GsmLinkEndpoint *ep,
                           const uint8_t op_bin[16], unsigned milestone,
                           unsigned leg)
{
    uint8_t payload[2];

    payload[0] = (uint8_t)milestone;
    payload[1] = (uint8_t)leg;
    if (!deliver_net(agent, ep, GSM_LINK_CTRL_CALL_STATUS, op_bin,
                     agent->session_generation,
                     agent->config.machine_epoch, payload, sizeof payload))
        return 0;
    return !agent->have_pending_net;
}

static int from_net_clear(GsmLinkAgent *agent,
                          struct GsmLinkEndpoint *ep,
                          const uint8_t op_bin[16], unsigned origin,
                          unsigned cause, int leg_is_mo)
{
    uint8_t payload[3];

    payload[0] = (uint8_t)origin;
    payload[1] = (uint8_t)cause;
    payload[2] = (uint8_t)(leg_is_mo ? 1 : 0);
    if (!deliver_net(agent, ep, GSM_LINK_CTRL_CALL_CLEAR, op_bin,
                     agent->session_generation,
                     agent->retiring_epoch ? agent->retiring_epoch :
                     agent->config.machine_epoch, payload, sizeof payload))
        return 0;
    return !agent->have_pending_net;
}

/* ERROR code to local GSM cause for originated-call failures. */
static unsigned error_code_cause(GsmLinkWireCode code)
{
    if (code == GSM_LINK_WIRE_BUSY)
        return 17u;
    if (code == GSM_LINK_WIRE_NO_ANSWER)
        return 19u;
    return 16u;
}

static int send_page_cancel(GsmLinkAgent *agent, const char request_hex[33],
                            GsmLinkWireCode reason)
{
    GsmLinkWireMsg msg;
    char op_hex[33];
    uint8_t op_bin[16];

    if (!op_random(agent, op_hex, op_bin))
        return 0;
    base_msg(agent, &msg, GSM_LINK_WIRE_PAGE_CANCEL, op_hex,
             agent->session_generation);
    memcpy(msg.body.page_cancel.request_id, request_hex, 32u);
    msg.body.page_cancel.request_id[32] = 0;
    msg.body.page_cancel.reason = reason;
    return gsm_link_agent_i_stage_record(agent, &msg);
}

static int send_server_error(GsmLinkAgent *agent, const char *op_hex,
                             int has_op, GsmLinkWireCode code)
{
    GsmLinkWireMsg msg;

    base_msg(agent, &msg, GSM_LINK_WIRE_ERROR, has_op ? op_hex : NULL,
             agent->session_generation);
    msg.body.error.has_op_id = has_op ? 1 : 0;
    msg.body.error.code = code;
    msg.body.error.retry = 0;
    return gsm_link_agent_i_stage_record(agent, &msg);
}

/* Session fencing (§6).  Returns 1 if the envelope may be dispatched:
 * older sessions drop stale, newer sessions re-fence (calls end, the
 * new session is adopted, and dispatch continues under it). */
static int fence_check(GsmLinkAgent *agent, struct GsmLinkEndpoint *ep,
                       uint64_t envelope_session)
{
    if (!agent->have_session)
        return 1;
    if (envelope_session == agent->session_generation)
        return 1;
    if (envelope_session < agent->session_generation) {
        agent->counters.rx_stale_dropped++;
        return 0;
    }
    if (agent->call_active) {
        uint8_t zero[16];
        memset(zero, 0, sizeof zero);
        from_net_clear(agent, ep, zero, GSM_LINK_CLEAR_ORIGIN_NETWORK,
                       16u, agent->call_is_mo);
    }
    agent->session_generation = envelope_session;
    agent->phase = GSM_LINK_AGENT_REGISTER;
    agent->register_sent = 0;
    drop_call_ctx(agent);
    agent->dl_have_peer = 0;
    agent->dl_have_peer_epoch = 0;
    agent->dg_head = agent->dg_tail = 0;
    return 1;
}

/* Returns 1 to continue dispatching, 0 to stop this step (a from_net
 * record is held head-of-line on a full queue). */
static int dispatch_record(GsmLinkAgent *agent,
                           struct GsmLinkEndpoint *ep,
                           const GsmLinkWireMsg *m, uint64_t now_ms)
{
    (void)now_ms;
    if (!fence_check(agent, ep, m->session_generation))
        return 1;
    if ((m->type==GSM_LINK_WIRE_SMS_SUBMIT || m->type==GSM_LINK_WIRE_SMS_FETCH ||
         m->type==GSM_LINK_WIRE_SMS_QUERY || m->type==GSM_LINK_WIRE_SMS_ACCEPTED ||
         m->type==GSM_LINK_WIRE_SMS_RESULT) &&
        (!agent->config.volatile_sms_fixture || !(agent->granted_caps & GSM_LINK_WIRE_CAP_SMS))) {
        agent->counters.sms_refused++;
        send_server_error(agent,m->has_op_id ? m->op_id : NULL,m->has_op_id,GSM_LINK_WIRE_UNSUPPORTED);
        return 1;
    }
    switch (m->type) {
    case GSM_LINK_WIRE_WELCOME: {
        if (agent->phase != GSM_LINK_AGENT_HANDSHAKE &&
            agent->phase != GSM_LINK_AGENT_AUTH)
            return 1;
        if (!m->body.welcome.device_id[0] ||
            !m->body.welcome.extension[0] ||
            !m->body.welcome.session_generation ||
            !(m->body.welcome.capabilities_granted &
              GSM_LINK_WIRE_CAP_VOICE) ||
            !m->body.welcome.lease_seconds) {
            agent->counters.rx_malformed_dropped++;
            agent->phase = GSM_LINK_AGENT_DOWN;
            return 1;
        }
        agent->have_session = 1;
        memcpy(agent->assigned_extension, m->body.welcome.extension,
               sizeof agent->assigned_extension);
        agent->session_generation = m->body.welcome.session_generation;
        agent->granted_caps=m->body.welcome.capabilities_granted & agent->offered_caps;
        agent->phase = GSM_LINK_AGENT_REGISTER;
        agent->register_sent = 0;
        return 1;
    }
    case GSM_LINK_WIRE_REGISTERED: {
        if (agent->phase != GSM_LINK_AGENT_REGISTER)
            return 1;
        if (m->body.registered.session_generation !=
                agent->session_generation ||
            !(m->body.registered.services_granted &
              GSM_LINK_WIRE_CAP_VOICE)) {
            agent->counters.rx_malformed_dropped++;
            agent->phase = GSM_LINK_AGENT_DOWN;
            return 1;
        }
        agent->phase = GSM_LINK_AGENT_READY;
        agent->granted_caps &= (m->body.registered.services_granted | GSM_LINK_WIRE_CAP_MEDIA_FR);
        agent->last_heartbeat_ms = agent->now_ms;
        return 1;
    }
    case GSM_LINK_WIRE_ERROR: {
        uint8_t op_bin[16];
        int match_auth = m->has_op_id && agent->phase ==
            GSM_LINK_AGENT_AUTH &&
            !memcmp(m->op_id, agent->pending_auth_op, 32u);
        int match_orig = m->has_op_id && agent->have_orig_op &&
            !memcmp(m->op_id, agent->pending_orig_op, 32u);
        /* The callee can also reject after RINGING already adopted
         * the call (the originate op is consumed by adoption, but the
         * relay still correlates the rejection with it): the ERROR is
         * the terminal outcome for the adopted MO leg. */
        int match_adopted = m->has_op_id && agent->call_active &&
            agent->call_is_mo &&
            !memcmp(m->op_id, agent->pending_orig_op, 32u);
        if (match_auth) {
            agent->phase = GSM_LINK_AGENT_DOWN;
            return 1;
        }
        if (match_orig || match_adopted) {
            memset(op_bin, 0, sizeof op_bin);
            gsm_link_crypto_unhex32(m->op_id, op_bin);
            from_net_clear(agent, ep, op_bin,
                           GSM_LINK_CLEAR_ORIGIN_NETWORK,
                           error_code_cause(m->body.error.code), 1);
            drop_call_ctx(agent);
            return !agent->have_pending_net;
        }
        /* A server ERROR naming a harness SUBMIT op fails that SMS
         * back to the harness; one naming our own FETCH op is a
         * rejected poll and just drops. */
        if (m->has_op_id && agent->phase == GSM_LINK_AGENT_READY &&
            sms_op_known(agent->sms_submit_op,
                         GSM_LINK_AGENT_SMS_SUBMIT_OPS, m->op_id)) {
            uint8_t payload[1];

            memset(op_bin, 0, sizeof op_bin);
            gsm_link_crypto_unhex32(m->op_id, op_bin);
            payload[0] = (uint8_t)GSM_LINK_WIRE_SMS_FAILED;
            if (!deliver_net(agent, ep, GSM_LINK_CTRL_SMS_RESULT, op_bin,
                             agent->session_generation,
                             agent->config.machine_epoch, payload,
                             sizeof payload))
                return 0;
            return !agent->have_pending_net;
        }
        if (m->has_op_id &&
            sms_op_known(agent->sms_fetch_op,
                         GSM_LINK_AGENT_SMS_FETCH_OPS, m->op_id)) {
            agent->counters.sms_dropped++;
            return 1;
        }
        if (agent->phase != GSM_LINK_AGENT_READY) {
            agent->phase = GSM_LINK_AGENT_DOWN;
            return 1;
        }
        agent->counters.rx_malformed_dropped++;
        return 1;
    }
    case GSM_LINK_WIRE_CALL_STATUS: {
        unsigned milestone;
        uint8_t op_bin[16];

        if (agent->phase != GSM_LINK_AGENT_READY)
            return 1;
        if (m->body.status.progress == GSM_LINK_WIRE_PROGRESS_RINGING)
            milestone = AGENT_MS_ALERTING;
        else if (m->body.status.progress ==
                 GSM_LINK_WIRE_PROGRESS_CONNECTED)
            milestone = AGENT_MS_CONNECTED;
        else {
            agent->counters.rx_malformed_dropped++;
            return 1;
        }
        if (!gsm_link_crypto_unhex32(m->body.status.call_id, op_bin)) {
            agent->counters.rx_malformed_dropped++;
            return 1;
        }
        if (agent->call_active &&
            !memcmp(op_bin, agent->call_id_bin, sizeof op_bin)) {
            memset(op_bin, 0, sizeof op_bin);
            if (m->has_op_id)
                gsm_link_crypto_unhex32(m->op_id, op_bin);
            return from_net_status(agent, ep, op_bin, milestone,
                                   agent->call_is_mo ? AGENT_LEG_MO :
                                                       AGENT_LEG_MT);
        }
        if (!agent->call_active && agent->have_orig_op) {
            /* Single active call per extension: the first STATUS for
             * an unknown call while an originate is pending binds to
             * our MO leg (op correlation is impossible here — the
             * server answers with its own call_id, not our op). */
            if (!adopt_call(agent, m->body.status.call_id, 1)) {
                agent->counters.rx_malformed_dropped++;
                return 1;
            }
            agent->have_orig_op = 0;
            memset(op_bin, 0, sizeof op_bin);
            if (m->has_op_id)
                gsm_link_crypto_unhex32(m->op_id, op_bin);
            return from_net_status(agent, ep, op_bin, milestone,
                                   AGENT_LEG_MO);
        }
        agent->counters.rx_unknown_call_dropped++;
        return 1;
    }
    case GSM_LINK_WIRE_CALL_CLEAR: {
        uint8_t call_bin[16];
        uint8_t op_bin[16];
        unsigned cause;

        if (agent->phase != GSM_LINK_AGENT_READY)
            return 1;
        if (!gsm_link_crypto_unhex32(m->body.clear.call_id, call_bin)) {
            agent->counters.rx_malformed_dropped++;
            return 1;
        }
        cause = gsm_link_wire_cause_to_local(
            (int)m->body.clear.origin, m->body.clear.gsm_cause);
        memset(op_bin, 0, sizeof op_bin);
        if (m->has_op_id)
            gsm_link_crypto_unhex32(m->op_id, op_bin);
        if (agent->call_active &&
            !memcmp(call_bin, agent->call_id_bin, sizeof call_bin)) {
            int was_mo = agent->call_is_mo;
            drop_call_ctx(agent);
            gsm_link_voice_reset_ul(ep);
            return from_net_clear(agent, ep, op_bin,
                                  (unsigned)m->body.clear.origin, cause,
                                  was_mo);
        }
        if (agent->have_page &&
            !memcmp(call_bin, agent->call_id_bin, sizeof call_bin)) {
            /* Server cleared the offered call instead of PAGE_CANCEL:
             * report the offer withdrawn (terminal either way). */
            uint8_t payload[17];
            payload[0] = 0u;
            memcpy(payload + 1u, agent->page_request_bin,
                   sizeof agent->page_request_bin);
            drop_call_ctx(agent);
            gsm_link_voice_reset_ul(ep);
            if (!deliver_net(agent, ep, GSM_LINK_CTRL_PAGE, NULL,
                             agent->session_generation,
                             agent->config.machine_epoch, payload,
                             sizeof payload))
                return 0;
            return !agent->have_pending_net;
        }
        agent->counters.rx_unknown_call_dropped++;
        return 1;
    }
    case GSM_LINK_WIRE_PAGE: {
        uint8_t req_bin[16];
        uint8_t call_bin[16];
        char req_hex[33];
        uint8_t payload[17];

        if (agent->phase != GSM_LINK_AGENT_READY)
            return 1;
        if (!gsm_link_crypto_unhex32(m->body.page.request_id, req_bin) ||
            !gsm_link_crypto_unhex32(m->body.page.call_id, call_bin)) {
            agent->counters.rx_malformed_dropped++;
            return 1;
        }
        if (m->body.page.for_session != agent->session_generation) {
            agent->counters.rx_stale_dropped++;
            return 1;
        }
        gsm_link_crypto_hex32(req_bin, req_hex);
        /* Our checkpoint predates what the page requires: decline as
         * stale rather than answering for a generation we cannot
         * validly restore. */
        if (agent->config.machine_epoch <
            m->body.page.min_machine_generation) {
            send_page_cancel(agent, req_hex,
                             GSM_LINK_WIRE_STALE_GENERATION);
            return 1;
        }
        /* One active call per extension: a second offer while busy or
         * while an offer is already pending is declined with busy. */
        if (agent->call_active || agent->have_page) {
            send_page_cancel(agent, req_hex, GSM_LINK_WIRE_BUSY);
            return 1;
        }
        memcpy(agent->call_id_bin, call_bin, sizeof agent->call_id_bin);
        memcpy(agent->call_id_hex, m->body.page.call_id, 32u);
        agent->call_id_hex[32] = 0;
        memcpy(agent->page_request_bin, req_bin,
               sizeof agent->page_request_bin);
        agent->have_page = 1;
        agent->page_expiry_ms = m->body.page.expiry;
        payload[0] = 1u;
        memcpy(payload + 1u, req_bin, sizeof req_bin);
        if (!deliver_net(agent, ep, GSM_LINK_CTRL_PAGE, NULL,
                         agent->session_generation,
                         agent->config.machine_epoch, payload,
                         sizeof payload))
            return 0;
        return !agent->have_pending_net;
    }
    case GSM_LINK_WIRE_PAGE_CANCEL: {
        uint8_t req_bin[16];
        uint8_t payload[17];

        if (agent->phase != GSM_LINK_AGENT_READY)
            return 1;
        if (!gsm_link_crypto_unhex32(m->body.page_cancel.request_id,
                                    req_bin)) {
            agent->counters.rx_malformed_dropped++;
            return 1;
        }
        if (agent->have_page &&
            !memcmp(req_bin, agent->page_request_bin, sizeof req_bin)) {
            payload[0] = 0u;
            memcpy(payload + 1u, req_bin, sizeof req_bin);
            drop_call_ctx(agent);
            if (!deliver_net(agent, ep, GSM_LINK_CTRL_PAGE, NULL,
                             agent->session_generation,
                             agent->config.machine_epoch, payload,
                             sizeof payload))
                return 0;
            return !agent->have_pending_net;
        }
        agent->counters.rx_unknown_call_dropped++;
        return 1;
    }
    case GSM_LINK_WIRE_SMS_SUBMIT:
    case GSM_LINK_WIRE_SMS_FETCH: {
        /* The relay never sends these to a client. */
        agent->counters.sms_refused++;
        send_server_error(agent, m->has_op_id ? m->op_id : NULL,
                          m->has_op_id, GSM_LINK_WIRE_UNSUPPORTED);
        return 1;
    }
    case GSM_LINK_WIRE_SMS_ACCEPTED: {
        /* Submit acceptance names the harness op: forward it. */
        uint8_t op_bin[16];
        uint8_t payload[1];

        if (agent->phase != GSM_LINK_AGENT_READY)
            return 1;
        if (!m->has_op_id ||
            !gsm_link_crypto_unhex32(m->op_id, op_bin)) {
            agent->counters.rx_malformed_dropped++;
            return 1;
        }
        payload[0] = (uint8_t)GSM_LINK_WIRE_SMS_OUTCOME_ACCEPTED;
        if (!deliver_net(agent, ep, GSM_LINK_CTRL_SMS_RESULT, op_bin,
                         agent->session_generation,
                         agent->config.machine_epoch, payload,
                         sizeof payload))
            return 0;
        return !agent->have_pending_net;
    }
    case GSM_LINK_WIRE_SMS_RESULT: {
        /* Content delivery advances the FETCH cursor and arms the
         * ack wait.  Outcome-only records either echo our FETCH
         * (empty poll: drop) or name a harness op (forward the
         * verdict for correlation). */
        uint8_t op_bin[16];

        if (agent->phase != GSM_LINK_AGENT_READY)
            return 1;
        if (!m->has_op_id ||
            !gsm_link_crypto_unhex32(m->op_id, op_bin)) {
            agent->counters.rx_malformed_dropped++;
            return 1;
        }
        if (m->body.sms_result.has_tpdu) {
            uint8_t raw[GSM_LINK_WIRE_SMS_TPDU_MAX];
            int raw_len;

            if (!m->body.sms_result.has_cursor) {
                agent->counters.rx_malformed_dropped++;
                return 1;
            }
            raw_len = gsm_link_wire_base64_decode(
                m->body.sms_result.tpdu_b64, raw, sizeof raw);
            if (raw_len < 1 || raw_len > (int)sizeof raw) {
                agent->counters.rx_malformed_dropped++;
                return 1;
            }
            if (!deliver_net(agent, ep, GSM_LINK_CTRL_SMS_DELIVER,
                             op_bin, agent->session_generation,
                             agent->config.machine_epoch, raw,
                             (unsigned)raw_len))
                return 0;
            agent->sms_fetch_cursor = m->body.sms_result.cursor;
            agent->sms_have_unacked = 1;
            memcpy(agent->sms_unacked_op, op_bin,
                   sizeof agent->sms_unacked_op);
            return !agent->have_pending_net;
        }
        if (sms_op_known(agent->sms_fetch_op,
                         GSM_LINK_AGENT_SMS_FETCH_OPS, m->op_id))
            return 1;
        {
            uint8_t payload[1];

            payload[0] = (uint8_t)m->body.sms_result.outcome;
            if (!deliver_net(agent, ep, GSM_LINK_CTRL_SMS_RESULT, op_bin,
                             agent->session_generation,
                             agent->config.machine_epoch, payload,
                             sizeof payload))
                return 0;
            return !agent->have_pending_net;
        }
    }
    default:
        agent->counters.rx_malformed_dropped++;
        return 1;
    }
    return 1;
}

/* Drain emulator control records (READY only).  Staging room for one
 * max-size record is reserved before every take so a take is never
 * lost to a full stage; the remainder waits for the next step and
 * counts backpressure. */
static int drain_tonet(GsmLinkAgent *agent, struct GsmLinkEndpoint *ep,
                       uint64_t now_ms)
{
    unsigned n;
    (void)now_ms;

    for (n = 0u; n < GSM_LINK_AGENT_STEP_CTRL; n++) {
        GsmLinkCtrlRecord rec;
        if (agent->out_len + GSM_LINK_WIRE_MAX_RECORD + 4u >
            sizeof agent->out_buf) {
            agent->counters.ctrl_backpressure++;
            break;
        }
        if (!gsm_link_ctrl_take(ep, &rec))
            break;
        if ((rec.kind==GSM_LINK_CTRL_SMS_SUBMIT || rec.kind==GSM_LINK_CTRL_SMS_RESULT) &&
            (!agent->config.volatile_sms_fixture || !(agent->granted_caps & GSM_LINK_WIRE_CAP_SMS))) {
            uint8_t failed=(uint8_t)GSM_LINK_WIRE_SMS_FAILED;
            agent->counters.sms_refused++;
            if (!deliver_net(agent,ep,GSM_LINK_CTRL_SMS_RESULT,rec.op_id,
                    agent->session_generation,agent->config.machine_epoch,&failed,1u)) return 0;
            continue;
        }
        switch (rec.kind) {
        case GSM_LINK_CTRL_CALL_ORIGINATE: {
            GsmLinkWireMsg msg;
            char op_hex[33];
            uint8_t op_bin[16];
            unsigned dlen = 0u;
            int digits_ok = rec.payload_len >= 2u &&
                rec.payload_len <= GSM_LINK_WIRE_MAX_DESTINATION + 1u &&
                rec.payload[rec.payload_len - 1u] == 0u;
            while (digits_ok && dlen + 1u < rec.payload_len) {
                char c = (char)rec.payload[dlen];
                if (c < '0' || c > '9')
                    digits_ok = 0;
                dlen++;
            }
            if (!digits_ok) {
                agent->counters.ctrl_unsupported++;
                break;
            }
            if (agent->call_active || agent->have_page) {
                /* Second call while one is live: fail it back with
                 * the originator's op_id for correlation. */
                uint8_t opb[16];
                int leg = agent->call_active ? agent->call_is_mo : 0;
                memset(opb, 0, sizeof opb);
                memcpy(opb, rec.op_id, sizeof opb);
                from_net_clear(agent, ep, opb,
                               GSM_LINK_CLEAR_ORIGIN_NETWORK, 17u, leg);
                break;
            }
            if (!op_random(agent, op_hex, op_bin))
                break;
            base_msg(agent, &msg, GSM_LINK_WIRE_CALL_ORIGINATE,
                     op_hex, agent->session_generation);
            memcpy(msg.body.originate.destination, rec.payload, dlen);
            msg.body.originate.destination[dlen] = 0;
            memcpy(agent->pending_orig_op, op_hex,
                   sizeof agent->pending_orig_op);
            agent->have_orig_op = 1;
            if (!gsm_link_agent_i_stage_record(agent, &msg)) {
                agent->have_orig_op = 0;
                agent->counters.ctrl_backpressure++;
            }
            break;
        }
        case GSM_LINK_CTRL_CALL_STATUS: {
            GsmLinkWireMsg msg;
            char op_hex[33];
            uint8_t op_bin[16];
            unsigned milestone;
            GsmLinkWireProgress progress;
            if (rec.payload_len < 1u) {
                agent->counters.ctrl_unsupported++;
                break;
            }
            if (rec.payload[0] & AGENT_MS_CONNECTED) {
                milestone = AGENT_MS_CONNECTED;
                progress = GSM_LINK_WIRE_PROGRESS_CONNECTED;
            } else if (rec.payload[0] & AGENT_MS_ALERTING) {
                milestone = AGENT_MS_ALERTING;
                progress = GSM_LINK_WIRE_PROGRESS_RINGING;
            } else {
                agent->counters.ctrl_unsupported++;
                break;
            }
            if (agent->have_page && !agent->call_active) {
                /* Answering the pending MT offer adopts the call. */
                if (!adopt_call(agent, agent->call_id_hex, 0)) {
                    agent->counters.ctrl_unsupported++;
                    break;
                }
                agent->have_page = 0;
            } else if (!agent->call_active) {
                agent->counters.ctrl_unsupported++;
                break;
            } else if (agent->call_is_mo &&
                       milestone == AGENT_MS_ALERTING) {
                /* Ringing on our own originated leg comes from the
                 * network, never from the emulator. */
                agent->counters.ctrl_unsupported++;
                break;
            }
            if (!op_random(agent, op_hex, op_bin))
                break;
            base_msg(agent, &msg, GSM_LINK_WIRE_CALL_STATUS, op_hex,
                     agent->session_generation);
            memcpy(msg.body.status.call_id, agent->call_id_hex, 32u);
            msg.body.status.call_id[32] = 0;
            msg.body.status.progress = progress;
            if (!gsm_link_agent_i_stage_record(agent, &msg))
                agent->counters.ctrl_backpressure++;
            break;
        }
        case GSM_LINK_CTRL_CALL_CLEAR: {
            GsmLinkWireMsg msg;
            char op_hex[33];
            uint8_t op_bin[16];
            int wire_origin;
            unsigned wire_cause;
            if (rec.payload_len != 2u) {
                agent->counters.ctrl_unsupported++;
                break;
            }
            if (!agent->call_active && !agent->have_page) {
                agent->counters.ctrl_unsupported++;
                break;
            }
            if (!op_random(agent, op_hex, op_bin))
                break;
            if (!gsm_link_wire_origin_from_local(rec.payload[0],
                                                rec.payload[1],
                                                &wire_origin,
                                                &wire_cause)) {
                wire_origin = (int)GSM_LINK_WIRE_ORIGIN_UNKNOWN;
                wire_cause = 0u;
            }
            base_msg(agent, &msg, GSM_LINK_WIRE_CALL_CLEAR, op_hex,
                     agent->session_generation);
            memcpy(msg.body.clear.call_id, agent->call_id_hex, 32u);
            msg.body.clear.call_id[32] = 0;
            msg.body.clear.origin = (GsmLinkWireOrigin)wire_origin;
            msg.body.clear.gsm_cause = wire_cause;
            drop_call_ctx(agent);
            /* Agent-owned UL half of the voice reset; the DL half
             * runs on the consumer side when the handshake echo
             * below arrives (see CALL_END_ACK). */
            gsm_link_voice_reset_ul(ep);
            if (!gsm_link_agent_i_stage_record(agent, &msg))
                agent->counters.ctrl_backpressure++;
            /* Arm the quiescence handshake: the step emits END_ACK
             * once any held from_net record has drained, so the echo
             * can never be lost behind head-of-line backpressure. */
            agent->need_end_ack = 1;
            break;
        }
        case GSM_LINK_CTRL_SMS_SUBMIT: {
            /* MO TPDU bytes ride the wire base64-encoded.  The op is
             * the harness's: ACCEPTED and ERRORs echo it back for
             * correlation. */
            GsmLinkWireMsg msg;
            char op_hex[33];
            char tpdu_b64[432];
            static const uint8_t zero_op[16] = { 0 };
            int b64_len;

            if (rec.payload_len < 1u ||
                rec.payload_len > GSM_LINK_WIRE_SMS_TPDU_MAX ||
                !memcmp(rec.op_id, zero_op, sizeof zero_op)) {
                agent->counters.ctrl_unsupported++;
                break;
            }
            gsm_link_crypto_hex32(rec.op_id, op_hex);
            b64_len = gsm_link_wire_base64_encode(rec.payload,
                                                  rec.payload_len, tpdu_b64,
                                                  sizeof tpdu_b64);
            if (b64_len < 1) {
                agent->counters.ctrl_unsupported++;
                break;
            }
            base_msg(agent, &msg, GSM_LINK_WIRE_SMS_SUBMIT, op_hex,
                     agent->session_generation);
            memcpy(msg.body.sms_submit.tpdu_b64, tpdu_b64,
                   (size_t)b64_len + 1u);
            if (!gsm_link_agent_i_stage_record(agent, &msg)) {
                agent->counters.ctrl_backpressure++;
                break;
            }
            sms_op_note(agent->sms_submit_op,
                        GSM_LINK_AGENT_SMS_SUBMIT_OPS,
                        &agent->sms_submit_op_head, op_hex);
            break;
        }
        case GSM_LINK_CTRL_SMS_RESULT: {
            /* Recipient ack for a delivered TPDU: only HANDSET_ACKED
             * and FAILED cross the wire; the op names the record. */
            GsmLinkWireMsg msg;
            char op_hex[33];
            static const uint8_t zero_op[16] = { 0 };

            if (rec.payload_len != 1u ||
                (rec.payload[0] != GSM_LINK_WIRE_SMS_HANDSET_ACKED &&
                 rec.payload[0] != GSM_LINK_WIRE_SMS_FAILED) ||
                !memcmp(rec.op_id, zero_op, sizeof zero_op)) {
                agent->counters.ctrl_unsupported++;
                break;
            }
            gsm_link_crypto_hex32(rec.op_id, op_hex);
            base_msg(agent, &msg, GSM_LINK_WIRE_SMS_RESULT, op_hex,
                     agent->session_generation);
            msg.body.sms_result.outcome = (GsmLinkWireSmsOutcome)rec.payload[0];
            msg.body.sms_result.has_tpdu = 0;
            msg.body.sms_result.has_cursor = 0;
            if (!gsm_link_agent_i_stage_record(agent, &msg)) {
                agent->counters.ctrl_backpressure++;
                break;
            }
            if (!memcmp(rec.op_id, agent->sms_unacked_op,
                        sizeof rec.op_id))
                agent->sms_have_unacked = 0;
            break;
        }
        default:
            /* to_net PAGE/WAKE have no producer yet. */
            agent->counters.ctrl_unsupported++;
            break;
        }
        if (agent->have_pending_net)
            return 0;
    }
    return 1;
}

/* Take uplink voice, pack datagrams for the active call.  Frames more
 * than 40 ms behind the newest taken timestamp never transmit. */
static void drain_voice(GsmLinkAgent *agent, struct GsmLinkEndpoint *ep,
                        uint64_t now_ms)
{
    unsigned n;

    if (!agent->call_active)
        return;
    if (now_ms - agent->datagram_window_start_ms >= 1000u) {
        agent->datagram_window_start_ms = now_ms;
        agent->datagram_window_count = 0u;
    }
    for (n = 0u; n < GSM_LINK_AGENT_STEP_VOICE; n++) {
        GsmLinkVoiceFrame frame;
        GsmLinkWireDatagram dg;
        uint8_t packed[GSM_LINK_WIRE_DATAGRAM_MAX];
        unsigned packed_len;
        int wire_kind;

        if (!gsm_link_ul_take(ep, &frame))
            break;
        if (frame.kind > GSM_LINK_FRAME_NO_DATA)
            continue;
        /* Staleness is strictly behind the newest timestamp: an
         * advancing frame (media_ts past the newest take) always
         * transmits.  The bare unsigned subtraction below would wrap
         * on any advance and drop every live frame. */
        if (agent->ul_have_ts &&
            frame.media_ts <= agent->ul_newest_ts &&
            agent->ul_newest_ts - frame.media_ts >
                GSM_LINK_AGENT_TX_STALE_TICKS) {
            agent->counters.tx_datagram_dropped_stale++;
            continue;
        }
        if (!agent->ul_have_ts || frame.media_ts > agent->ul_newest_ts)
            agent->ul_newest_ts = frame.media_ts;
        agent->ul_have_ts = 1;
        if (agent->datagram_window_count >=
            GSM_LINK_AGENT_DATAGRAM_RATE_MAX) {
            agent->counters.tx_datagram_dropped_rate++;
            continue;
        }
        wire_kind = (int)frame.kind + 1;
        memset(&dg, 0, sizeof dg);
        dg.kind = (GsmLinkWireFrameKind)wire_kind;
        dg.direction = GSM_LINK_WIRE_DIR_UPLINK;
        dg.media_epoch = agent->media_epoch;
        memcpy(dg.call_id, agent->call_id_bin, sizeof dg.call_id);
        dg.sender_session = agent->session_generation;
        dg.sequence = agent->seq_next;
        dg.timestamp = (uint32_t)(frame.media_ts & 0xFFFFFFFFu);
        if (wire_kind == GSM_LINK_WIRE_FRAME_SPEECH) {
            dg.payload = frame.codec;
            dg.payload_len = GSM_TCH_FS_CODEC_BYTES;
        }
        packed_len = gsm_link_wire_pack_datagram(&dg, packed,
                                                 sizeof packed);
        if (!packed_len)
            continue;
        if (!agent->config.transport.send_datagram ||
            !agent->config.transport.send_datagram(
                agent->config.transport.ctx, packed, packed_len)) {
            agent->counters.tx_datagram_dropped_blocked++;
            continue;
        }
        agent->seq_next++;
        agent->datagram_window_count++;
        agent->counters.tx_datagrams++;
    }
}

/* Validate an inbound datagram against the active call and queue it
 * for endpoint delivery.  Runs at inject time (no endpoint needed). */
static void accept_datagram(GsmLinkAgent *agent, const uint8_t *bytes,
                            unsigned len)
{
    GsmLinkWireDatagram dg;
    unsigned tail;

    if (!gsm_link_wire_unpack_datagram(bytes, len, &dg)) {
        agent->counters.rx_datagram_dropped++;
        return;
    }
    if (dg.direction != GSM_LINK_WIRE_DIR_DOWNLINK ||
        !agent->call_active ||
        memcmp(dg.call_id, agent->call_id_bin, sizeof dg.call_id) ||
        !dg.media_epoch ||
        !dg.sender_session) {
        agent->counters.rx_datagram_dropped++;
        return;
    }
    if (!agent->dl_have_peer_epoch) {
        agent->dl_peer_epoch = dg.media_epoch;
        agent->dl_have_peer_epoch = 1;
    } else if (dg.media_epoch != agent->dl_peer_epoch) {
        agent->counters.rx_datagram_dropped++;
        return;
    }
    if (!agent->dl_have_peer) {
        agent->dl_peer_session = dg.sender_session;
        agent->dl_have_peer = 1;
    } else if (dg.sender_session != agent->dl_peer_session) {
        agent->counters.rx_datagram_dropped++;
        return;
    }
    if (!agent->dl_have_seq) {
        agent->dl_highest_seq = dg.sequence;
        agent->dl_seen_mask = 1u;
        agent->dl_have_seq = 1;
    } else if (dg.sequence == agent->dl_highest_seq ||
               (dg.sequence < agent->dl_highest_seq &&
                (agent->dl_highest_seq - dg.sequence >=
                 GSM_LINK_AGENT_REPLAY_WINDOW ||
                 (agent->dl_seen_mask >>
                  (agent->dl_highest_seq - dg.sequence)) & 1u))) {
        agent->counters.rx_datagram_replay_dropped++;
        return;
    } else if (dg.sequence > agent->dl_highest_seq) {
        uint32_t adv = dg.sequence - agent->dl_highest_seq;
        if (adv > GSM_LINK_AGENT_REPLAY_WINDOW) {
            agent->counters.rx_datagram_dropped++;
            return;
        }
        agent->dl_seen_mask = (adv >= 32u) ? 1u :
            ((agent->dl_seen_mask << adv) | 1u);
        agent->dl_highest_seq = dg.sequence;
    } else {
        agent->dl_seen_mask |= 1u << (agent->dl_highest_seq - dg.sequence);
    }
    tail = (agent->dg_tail + 1u) & 7u;
    if (tail == agent->dg_head) {
        agent->dg_head = (agent->dg_head + 1u) & 7u;
        agent->counters.rx_datagram_dropped++;
    }
    memcpy(agent->dg_buf[agent->dg_tail], bytes, len);
    agent->dg_len[agent->dg_tail] = len;
    agent->dg_tail = tail;
    agent->counters.rx_datagrams++;
}

static void deliver_datagrams(GsmLinkAgent *agent,
                              struct GsmLinkEndpoint *ep)
{
    while (agent->dg_head != agent->dg_tail) {
        GsmLinkWireDatagram dg;
        GsmLinkVoiceFrame frame;
        unsigned idx = agent->dg_head;

        if (!gsm_link_wire_unpack_datagram(agent->dg_buf[idx],
                                           agent->dg_len[idx], &dg)) {
            agent->dg_head = (agent->dg_head + 1u) & 7u;
            continue;
        }
        memset(&frame, 0, sizeof frame);
        frame.kind = (uint8_t)(dg.kind - 1);
        frame.seq = dg.sequence;
        frame.media_ts = dg.timestamp;
        if (dg.kind == GSM_LINK_WIRE_FRAME_SPEECH && dg.payload)
            memcpy(frame.codec, dg.payload, GSM_TCH_FS_CODEC_BYTES);
        gsm_link_dl_deliver(ep, &frame);
        agent->dg_head = (agent->dg_head + 1u) & 7u;
    }
}

/* Parse and dispatch complete inbound frames (bounded per step). */
static void dispatch_inbound(GsmLinkAgent *agent,
                             struct GsmLinkEndpoint *ep)
{
    unsigned n;

    for (n = 0u; n < GSM_LINK_AGENT_STEP_CTRL; n++) {
        uint32_t reclen;
        GsmLinkWireMsg msg;

        if (agent->in_len < 4u)
            break;
        reclen = ((uint32_t)agent->in_buf[0] << 24) |
                 ((uint32_t)agent->in_buf[1] << 16) |
                 ((uint32_t)agent->in_buf[2] << 8) |
                 agent->in_buf[3];
        if (!reclen || reclen > GSM_LINK_WIRE_MAX_RECORD) {
            agent->in_len = 0u;
            agent->counters.rx_malformed_dropped++;
            break;
        }
        if (agent->in_len < 4u + reclen)
            break;
        if (gsm_link_wire_parse(agent->in_buf, 4u + reclen, &msg)) {
            agent->counters.rx_records++;
            memmove(agent->in_buf, agent->in_buf + 4u + reclen,
                    agent->in_len - 4u - reclen);
            agent->in_len -= 4u + reclen;
            if (!dispatch_record(agent, ep, &msg, agent->now_ms))
                break;
        } else {
            agent->counters.rx_malformed_dropped++;
            memmove(agent->in_buf, agent->in_buf + 4u + reclen,
                    agent->in_len - 4u - reclen);
            agent->in_len -= 4u + reclen;
        }
    }
}

/* Clear per-connection state (config, counters and phase survive). */
static void reset_session_state(GsmLinkAgent *agent)
{
    agent->have_session = 0;
    agent->session_generation = 0u;
    agent->retiring_epoch = 0u;
    agent->in_len = 0u;
    agent->out_len = 0u;
    memset(&agent->sms_stream,0,sizeof agent->sms_stream);
    agent->offered_caps=0u;
    agent->dg_head = 0u;
    agent->dg_tail = 0u;
    agent->have_page = 0;
    agent->call_active = 0;
    agent->call_is_mo = 0;
    agent->have_orig_op = 0;
    agent->register_sent = 0;
    agent->need_end_ack = 0;
    /* A loss clear/withdrawal may still await endpoint admission. Its
     * original session/epoch survive reconnect; retry_pending_net owns it. */
    agent->ul_have_ts = 0;
    agent->dl_have_seq = 0;
    agent->dl_have_peer = 0;
    agent->dg_head = 0u;
    agent->dg_tail = 0u;
    agent->datagram_window_count = 0u;
    memset(agent->pending_auth_op, 0, sizeof agent->pending_auth_op);
    memset(agent->pending_orig_op, 0, sizeof agent->pending_orig_op);
    agent->granted_caps = 0u;
    agent->sms_fetch_cursor = 0u;
    agent->sms_last_fetch_ms = 0u;
    agent->sms_have_unacked = 0;
    memset(agent->sms_unacked_op, 0, sizeof agent->sms_unacked_op);
    memset(agent->sms_fetch_op, 0, sizeof agent->sms_fetch_op);
    agent->sms_fetch_op_head = 0u;
    memset(agent->sms_submit_op, 0, sizeof agent->sms_submit_op);
    agent->sms_submit_op_head = 0u;
}

void gsm_link_agent_step(GsmLinkAgent *agent, struct GsmLinkEndpoint *ep,
                         uint64_t now_ms)
{
    int up;

    if (!agent || !ep)
        return;
    agent->now_ms = now_ms;
    up = agent->sig_have ? agent->sig_up :
        (agent->config.transport.is_up ?
         agent->config.transport.is_up(
             agent->config.transport.ctx) : 0);
    agent->sig_have = 0;
    if (!up) {
        if (!retry_pending_net(agent, ep)) {
            gsm_link_agent_transport_changed(agent, 0);
            return;
        }
        if (agent->phase != GSM_LINK_AGENT_DOWN ||
            agent->transport_was_up) {
            if ((agent->call_active || agent->have_page) &&
                !agent->clear_reported) {
                if (agent->call_active) {
                    uint8_t zero[16];
                    memset(zero, 0, sizeof zero);
                    from_net_clear(agent, ep, zero,
                                   GSM_LINK_CLEAR_ORIGIN_NETWORK, 16u,
                                   agent->call_is_mo);
                } else {
                    uint8_t payload[17];
                    payload[0] = 0u;
                    memcpy(payload + 1u, agent->page_request_bin,
                           sizeof agent->page_request_bin);
                    deliver_net(agent, ep, GSM_LINK_CTRL_PAGE, NULL,
                                agent->session_generation,
                                agent->retiring_epoch ? agent->retiring_epoch :
                                agent->config.machine_epoch, payload,
                                sizeof payload);
                }
                agent->clear_reported = 1;
            }
            if (agent->out_len) {
                agent->out_len = 0u;
                agent->counters.tx_staging_dropped++;
            }
            if (agent->transport_was_up)
                agent->counters.reconnects++;
            reset_session_state(agent);
            agent->phase = GSM_LINK_AGENT_DOWN;
        }
        agent->transport_was_up = 0;
        retry_pending_net(agent, ep);
        deliver_datagrams(agent, ep);
        return;
    }
    if (agent->phase == GSM_LINK_AGENT_DOWN) {
        if (!agent->config.credential_id[0] &&
            !agent->config.invitation[0])
            return;
        reset_session_state(agent);
        agent->clear_reported = 0;
        agent->transport_was_up = 1;
        agent->datagram_window_start_ms = now_ms;
        send_hello(agent);
        agent->phase = GSM_LINK_AGENT_HANDSHAKE;
    } else {
        agent->transport_was_up = 1;
    }
    gsm_link_agent_i_flush_out(agent);
    retry_pending_net(agent, ep);
    dispatch_inbound(agent, ep);
    if (agent->phase == GSM_LINK_AGENT_HANDSHAKE) {
        if (agent->config.credential_id[0])
            send_auth(agent);
        else
            send_enroll(agent);
        agent->phase = GSM_LINK_AGENT_AUTH;
    } else if (agent->phase == GSM_LINK_AGENT_REGISTER) {
        if (agent->local_ready && !agent->register_sent &&
            send_register(agent))
            agent->register_sent = 1;
    } else if (agent->phase == GSM_LINK_AGENT_READY) {
        if (!agent->local_ready) {
            agent->phase = GSM_LINK_AGENT_REGISTER;
            agent->register_sent = 0;
        } else {
            drain_tonet(agent, ep, now_ms);
            drain_voice(agent, ep, now_ms);
            deliver_datagrams(agent, ep);
            /* Quiescence handshake for locally-initiated clears (see
             * need_end_ack): emit END_ACK once no from_net record is
             * held, so the echo can never be lost behind head-of-line
             * backpressure.  deliver_net holds it on a full queue
             * (the flag still clears: pending_net carries the echo). */
            if (agent->need_end_ack && !agent->have_pending_net) {
                agent->need_end_ack = 0;
                (void)deliver_net(agent, ep,
                                  GSM_LINK_CTRL_CALL_END_ACK, NULL,
                                  agent->session_generation,
                                  agent->config.machine_epoch, NULL, 0u);
            }
            /* Bounded MT poll: FETCH only while no unacked outbound
             * DELIVER is outstanding; the cursor advances on every
             * content RESULT, so redelivery after reconnect replays
             * from zero. */
            if (agent->config.volatile_sms_fixture && !agent->sms_have_unacked &&
                (agent->granted_caps & GSM_LINK_WIRE_CAP_SMS) != 0u &&
                now_ms - agent->sms_last_fetch_ms >=
                    GSM_LINK_AGENT_SMS_FETCH_MS) {
                GsmLinkWireMsg fmsg;
                char op_hex[33];
                uint8_t op_bin[16];

                if (op_random(agent, op_hex, op_bin)) {
                    base_msg(agent, &fmsg, GSM_LINK_WIRE_SMS_FETCH,
                             op_hex, agent->session_generation);
                    fmsg.body.sms_fetch.cursor = agent->sms_fetch_cursor;
                    if (gsm_link_agent_i_stage_record(agent, &fmsg)) {
                        agent->sms_last_fetch_ms = now_ms;
                        sms_op_note(agent->sms_fetch_op,
                                    GSM_LINK_AGENT_SMS_FETCH_OPS,
                                    &agent->sms_fetch_op_head, op_hex);
                        agent->counters.sms_fetch_polls++;
                    } else {
                        agent->counters.ctrl_backpressure++;
                    }
                }
            }
            if (now_ms - agent->last_heartbeat_ms >=
                GSM_LINK_AGENT_HEARTBEAT_MS) {
                if (send_presence(agent))
                    agent->last_heartbeat_ms = now_ms;
            }
        }
    }
    gsm_link_agent_sms_dispatch(agent);
    gsm_link_agent_i_flush_out(agent);
    gsm_link_agent_sms_flush(agent);
}

void gsm_link_agent_inject(GsmLinkAgent *agent, unsigned stream,
                           const uint8_t *bytes, unsigned len)
{
    if (!agent || !bytes || !len)
        return;
    if (stream != 0u) {
        /* Stream 4 (SMS) is refused by policy in this piece. */
        agent->counters.sms_refused++;
        return;
    }
    if (agent->in_len + len > sizeof agent->in_buf) {
        agent->in_len = 0u;
        agent->counters.rx_malformed_dropped++;
    }
    if (len > sizeof agent->in_buf) {
        agent->counters.rx_malformed_dropped++;
        return;
    }
    memcpy(agent->in_buf + agent->in_len, bytes, len);
    agent->in_len += (unsigned)len;
}

void gsm_link_agent_inject_datagram(GsmLinkAgent *agent,
                                    const uint8_t *bytes, unsigned len)
{
    if (!agent || !bytes || !len)
        return;
    accept_datagram(agent, bytes, len);
}
