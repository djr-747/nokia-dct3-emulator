/* Internet handset-link network worker fixture tests (client side).
 *
 * No sockets, no relay, no emulator: a scripted in-memory transport
 * plays the server (HELLO ignored, AUTH answered with WELCOME,
 * REGISTER with REGISTERED, ORIGINATE with RINGING + CONNECTED) while
 * the worker thread pumps the owner bundle.  The main thread only
 * touches the endpoint SPSC queues, the worker mailbox/live cache, and
 * post-join state — the same ownership split production uses.
 *
 * What this proves (threading plumbing, not protocol logic — the nine
 * agent scenarios cover that): disabled starts no thread; a bad
 * endpoint fails start with no thread; the registration mailbox
 * crosses threads (READY + full MO round trip only happen when the
 * worker applies it); to_net posts on the main thread reach the agent
 * and from_net arrivals reach the main thread; stop joins cleanly and
 * the census is stable afterwards.
 */
#include <assert.h>
#include <dirent.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "gsm/bts/gsm_link_endpoint.h"
#include "net/gsm_link_agent.h"
#include "net/gsm_link_crypto.h"
#include "net/gsm_link_owner.h"
#include "net/gsm_link_wire.h"
#include "net/gsm_link_worker.h"
#include "link_test_tmpdir.h"

/* Deterministic PRNG (xorshift64star) for fixture entropy. */
static uint64_t wx_rand(uint64_t *s)
{
    uint64_t x = *s ? *s : 0x9E3779B97F4A7C15ull;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    *s = x;
    return x * 0x2545F4914F6CDD1Dull;
}

typedef struct Wx {
    GsmLinkEndpoint *ep;
    /* Published once the owner exists; worker-thread use.
     * __atomic: stored by the main thread after start, loaded by the
     * worker thread in send. */
    uintptr_t agent_ptr;
    /* Worker-thread-local cache of the published pointer. */
    GsmLinkAgent *agent;
    int up;              /* __atomic: scripted link state */
    int closed;
    uint64_t rng;
    uint64_t session;
    uint64_t op_seq;
    uint8_t c2s[65536];
    unsigned c2s_len;
    unsigned seen_hello;
    unsigned seen_auth;
    unsigned seen_register;
    unsigned seen_originate;
} Wx;

static uint64_t wx_wall_ms(void)
{
    struct timespec ts;

    memset(&ts, 0, sizeof ts);
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u +
           (uint64_t)(ts.tv_nsec / 1000000u);
}

static void wx_sleep_ms(unsigned ms)
{
    struct timespec nap;

    nap.tv_sec = 0;
    nap.tv_nsec = (long)ms * 1000000L;
    nanosleep(&nap, NULL);
}

static void wx_msg_base(Wx *wx, GsmLinkWireMsg *m, GsmLinkWireType type)
{
    unsigned i;

    memset(m, 0, sizeof *m);
    m->type = type;
    /* Fresh 32-hex-digit op id from the deterministic PRNG. */
    for (i = 0u; i < 32u; i++) {
        unsigned v;
        if ((i % 16u) == 0u)
            wx->op_seq = wx_rand(&wx->rng);
        v = (unsigned)((wx->op_seq >> ((i % 16u) * 4u)) & 0xFu);
        m->op_id[i] = (char)(v < 10u ? '0' + v : 'a' + (v - 10u));
    }
    m->op_id[32] = 0;
    m->has_op_id = 1;
    m->session_generation = wx->session;
    m->machine_epoch = 1u;
}

/* Server: consume complete client frames, answer immediately.  Runs on
 * the worker thread (called from transport send); inject() only
 * appends to the agent input buffer, so answering re-entrantly is
 * safe — the reply is processed on a later step. */
static void wx_server(Wx *wx)
{
    while (wx->c2s_len >= 4u) {
        uint32_t n = ((uint32_t)wx->c2s[0] << 24) |
                     ((uint32_t)wx->c2s[1] << 16) |
                     ((uint32_t)wx->c2s[2] << 8) | wx->c2s[3];
        GsmLinkWireMsg m;
        GsmLinkWireMsg r;
        uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 4u];
        unsigned wlen;

        if (n == 0u || n > GSM_LINK_WIRE_MAX_RECORD ||
            wx->c2s_len < 4u + n)
            return;
        assert(gsm_link_wire_parse(wx->c2s, 4u + n, &m));
        memmove(wx->c2s, wx->c2s + 4u + n, wx->c2s_len - 4u - n);
        wx->c2s_len -= 4u + n;
        switch (m.type) {
        case GSM_LINK_WIRE_HELLO:
            wx->seen_hello++;
            break;
        case GSM_LINK_WIRE_AUTH:
            wx->seen_auth++;
            wx_msg_base(wx, &r, GSM_LINK_WIRE_WELCOME);
            memcpy(r.body.welcome.device_id, "dev-1", 6u);
            memcpy(r.body.welcome.extension, "700001", 7u);
            r.body.welcome.session_generation = wx->session;
            r.body.welcome.lease_seconds = 90u;
            r.body.welcome.capabilities_granted =
                GSM_LINK_WIRE_CAP_VOICE | GSM_LINK_WIRE_CAP_MEDIA_FR;
            wlen = gsm_link_wire_build(&r, frame, sizeof frame);
            assert(wlen > 0u);
            gsm_link_agent_inject(wx->agent, 0u, frame, wlen);
            break;
        case GSM_LINK_WIRE_REGISTER:
            wx->seen_register++;
            wx_msg_base(wx, &r, GSM_LINK_WIRE_REGISTERED);
            r.body.registered.session_generation = wx->session;
            r.body.registered.lease_seconds = 90u;
            r.body.registered.services_granted =
                GSM_LINK_WIRE_CAP_VOICE;
            wlen = gsm_link_wire_build(&r, frame, sizeof frame);
            assert(wlen > 0u);
            gsm_link_agent_inject(wx->agent, 0u, frame, wlen);
            break;
        case GSM_LINK_WIRE_CALL_ORIGINATE:
            wx->seen_originate++;
            /* Ringing then connected, in order. */
            wx_msg_base(wx, &r, GSM_LINK_WIRE_CALL_STATUS);
            memcpy(r.body.status.call_id,
                   "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", 32u);
            r.body.status.progress = GSM_LINK_WIRE_PROGRESS_RINGING;
            wlen = gsm_link_wire_build(&r, frame, sizeof frame);
            assert(wlen > 0u);
            gsm_link_agent_inject(wx->agent, 0u, frame, wlen);
            wx_msg_base(wx, &r, GSM_LINK_WIRE_CALL_STATUS);
            memcpy(r.body.status.call_id,
                   "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", 32u);
            r.body.status.progress = GSM_LINK_WIRE_PROGRESS_CONNECTED;
            wlen = gsm_link_wire_build(&r, frame, sizeof frame);
            assert(wlen > 0u);
            gsm_link_agent_inject(wx->agent, 0u, frame, wlen);
            break;
        default:
            break;
        }
    }
}

static unsigned wx_send(void *ctx, unsigned stream, const uint8_t *bytes,
                        unsigned len)
{
    Wx *wx = (Wx *)ctx;

    (void)stream;
    if (!__atomic_load_n(&wx->up, __ATOMIC_ACQUIRE))
        return 0;
    if (!bytes || !len || wx->c2s_len + len > sizeof wx->c2s)
        return 0;
    memcpy(wx->c2s + wx->c2s_len, bytes, len);
    wx->c2s_len += len;
    /* The agent pointer is published after start (see wx_start);
     * guard the first-step race and parse the backlog once set. */
    if (!wx->agent)
        wx->agent = (GsmLinkAgent *)__atomic_load_n(&wx->agent_ptr,
                                                    __ATOMIC_ACQUIRE);
    if (wx->agent)
        wx_server(wx);
    return len;
}

static int wx_send_dg(void *ctx, const uint8_t *bytes, unsigned len)
{
    (void)ctx;
    (void)bytes;
    (void)len;
    return 0;
}

static int wx_is_up(void *ctx)
{
    return __atomic_load_n(&((Wx *)ctx)->up, __ATOMIC_ACQUIRE) ? 1 : 0;
}

static void wx_close(void *ctx)
{
    ((Wx *)ctx)->closed = 1;
}

static void wx_random(void *ctx, uint8_t *out, unsigned len)
{
    Wx *wx = (Wx *)ctx;
    unsigned i;

    for (i = 0u; i < len; i++) {
        if ((i % 8u) == 0u)
            wx->rng = wx_rand(&wx->rng);
        out[i] = (uint8_t)(wx->rng >> ((i % 8u) * 8u));
    }
}

static void wx_owner_cfg(Wx *wx, GsmLinkEndpoint *ep,
                         GsmLinkOwnerConfig *cfg)
{
    memset(cfg, 0, sizeof *cfg);
    cfg->enabled = 1;
    memcpy(cfg->device_id, "dev-1", 6u);
    memcpy(cfg->credential_id, "cred-1", 7u);
    memset(cfg->device_secret, 0x5Au, sizeof cfg->device_secret);
    cfg->machine_epoch = 5u;
    cfg->test_transport.ctx = wx;
    cfg->test_transport.send = wx_send;
    cfg->test_transport.send_datagram = wx_send_dg;
    cfg->test_transport.is_up = wx_is_up;
    cfg->test_transport.close = wx_close;
    cfg->test_transport.random_bytes = wx_random;
    wx->ep = ep;
}

/* Start the worker over the fixture transport.  Publishes the agent
 * pointer before the pump thread can send (the agent sends nothing
 * until its first step, and wx_send guards the race regardless). */
static void wx_start(Wx *wx, GsmLinkEndpoint *ep, GsmLinkWorker *w,
                     unsigned poll_ms)
{
    GsmLinkWorkerConfig wcfg;
    GsmLinkOwnerConfig ocfg;

    wx_owner_cfg(wx, ep, &ocfg);
    memset(&wcfg, 0, sizeof wcfg);
    wcfg.owner = ocfg;
    wcfg.poll_interval_ms = poll_ms;
    assert(gsm_link_worker_start(w, &wcfg, ep) == 0);
    assert(gsm_link_worker_running(w));
    __atomic_store_n(&wx->agent_ptr, (uintptr_t)&w->owner.agent,
                     __ATOMIC_RELEASE);
}

/* Disabled starts no thread and stays inert. */
static void test_disabled(void)
{
    GsmLinkWorker w;
    GsmLinkWorkerConfig cfg;
    GsmLinkEndpoint ep;

    memset(&w, 0, sizeof w);
    memset(&cfg, 0, sizeof cfg);
    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    assert(gsm_link_worker_start(&w, &cfg, &ep) == 0);
    assert(!gsm_link_worker_running(&w));
    assert(!gsm_link_worker_live(&w));
    assert(gsm_link_worker_phase(&w) == GSM_LINK_AGENT_DOWN);
    char extension[GSM_LINK_EXTENSION_CAPACITY] = "unchanged";
    assert(gsm_link_worker_extension(NULL, extension) && !extension[0]);
    assert(gsm_link_worker_extension(&w, extension) && !extension[0]);
    gsm_link_worker_stop(&w);
    assert(gsm_link_worker_counters(&w) != NULL);
    gsm_link_worker_shutdown(&w);
    printf("disabled: ok (no thread, inert)\n");
}

/* A bad endpoint fails start with no thread left behind. */
static void test_init_failure(void)
{
    GsmLinkWorker w;
    GsmLinkWorkerConfig cfg;
    GsmLinkEndpoint ep;

    memset(&w, 0, sizeof w);
    memset(&cfg, 0, sizeof cfg);
    cfg.owner.enabled = 1;
    /* .invalid never resolves: quic_open fails before any socket. */
    memcpy(cfg.owner.quic.host, "link-test.invalid", 18u);
    memcpy(cfg.owner.quic.sni, "link-test.invalid", 18u);
    cfg.owner.quic.port = 4433u;
    memcpy(cfg.owner.device_id, "dev-1", 6u);
    memcpy(cfg.owner.credential_id, "cred-1", 7u);
    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    assert(gsm_link_worker_start(&w, &cfg, &ep) != 0);
    assert(!gsm_link_worker_running(&w));
    assert(!gsm_link_worker_live(&w));
    gsm_link_worker_shutdown(&w);
    printf("init-failure: ok (no thread)\n");
}

/* Stopped-time registration applies directly (no thread owns the agent). */
static void test_registration_prestart(void)
{
    GsmLinkWorker w;
    GsmLinkOwnerConfig ocfg;
    GsmLinkWorkerConfig wcfg;
    GsmLinkEndpoint ep;
    Wx wx;

    memset(&wx, 0, sizeof wx);
    wx.up = 1;
    wx.rng = 0x12345678u;
    wx.session = 7u;
    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    wx_owner_cfg(&wx, &ep, &ocfg);
    memset(&w, 0, sizeof w);
    memset(&wcfg, 0, sizeof wcfg);
    wcfg.owner = ocfg;
    assert(gsm_link_owner_init(&w.owner, &wcfg.owner) == 0);
    gsm_link_worker_set_registration(&w, 1, 5u);
    /* White-box: no thread runs, the main thread owns the agent. */
    assert(w.owner.agent.local_ready == 1);
    gsm_link_owner_shutdown(&w.owner);
    memset(&w, 0, sizeof w);
    printf("registration-prestart: ok\n");
}

static void test_sms_binding_and_lifecycle(void)
{
    GsmLinkWorker w={0}; GsmLinkWorkerConfig cfg={0}; GsmLinkEndpoint ep; Wx wx={0};
    char directory[LINK_TEST_DIR_SIZE],database[256],path[512];
    uint8_t nonce[16]={0x63};
    assert(link_test_tmpdir(directory,"sms-worker")); snprintf(database,sizeof database,"%s/client.sqlite",directory);
    gsm_link_endpoint_init(&ep); gsm_link_endpoint_set_enabled(&ep,1);
    wx.up=1; wx.session=7u; wx.rng=0x12345678u;
    wx_owner_cfg(&wx,&ep,&cfg.owner);
    cfg.owner.sms_storage.database_path=database;
    cfg.owner.sms_storage.worker_path="tools/gsm_link_storage_worker.py";
    assert(gsm_link_worker_start(&w,&cfg,&ep)!=0 && !gsm_link_worker_running(&w));
    assert(access(database,F_OK)!=0); /* No child/database before a valid binding. */
    gsm_link_sms_port_bind(&ep.sms,4u,nonce);
    assert(gsm_link_worker_start(&w,&cfg,&ep)!=0 && !gsm_link_worker_running(&w));
    gsm_link_sms_port_bind(&ep.sms,5u,nonce);
    assert(!gsm_link_worker_start(&w,&cfg,&ep));
    __atomic_store_n(&wx.agent_ptr,(uintptr_t)&w.owner.agent,__ATOMIC_RELEASE);
    gsm_link_worker_set_registration(&w,1,5u);
    uint64_t until=wx_wall_ms()+5000u;
    while (gsm_link_worker_phase(&w)!=GSM_LINK_AGENT_READY) { assert(wx_wall_ms()<until); wx_sleep_ms(1u); }
    gsm_link_worker_stop(&w);
    assert(w.owner.sms_enabled && w.owner.sms.storage.ready && !w.owner.sms.failed);
    assert(w.owner.agent.offered_caps & GSM_LINK_WIRE_CAP_SMS);
    assert(!(w.owner.agent.granted_caps & GSM_LINK_WIRE_CAP_SMS)); /* Scripted server grants voice only. */
    gsm_link_worker_shutdown(&w);
    DIR *dir=opendir(directory); struct dirent *entry; assert(dir);
    while ((entry=readdir(dir))) {
        if (!strcmp(entry->d_name,".") || !strcmp(entry->d_name,"..")) continue;
        snprintf(path,sizeof path,"%s/%s",directory,entry->d_name); assert(!unlink(path));
    }
    assert(!closedir(dir) && !rmdir(directory));
    puts("SMS worker: bind-before-start, epoch fence, ready durable owner, join-before-storage teardown");
}

/* Threaded round trip: mailbox registration, MO originate, ringing +
 * connected delivery, clean stop with a stable census. */
static void test_threaded_roundtrip(void)
{
    GsmLinkWorker w;
    GsmLinkEndpoint ep;
    Wx wx;
    GsmLinkCtrlRecord rec;
    uint64_t deadline;
    int saw_ringing = 0;
    int saw_connected = 0;

    memset(&w, 0, sizeof w);
    memset(&wx, 0, sizeof wx);
    __atomic_store_n(&wx.up, 1, __ATOMIC_RELAXED);
    wx.rng = 0x12345678u;
    wx.session = 7u;
    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    wx_start(&wx, &ep, &w, 5u);

    /* Mailbox path: the worker is started, so this publishes rather
     * than applying directly.  Nothing below can pass unless the
     * worker thread applies it (the agent never REGISTERs while
     * local_ready is clear). */
    gsm_link_worker_set_registration(&w, 1, 5u);

    /* Wait for the pump to observe a live transport. */
    deadline = wx_wall_ms() + 10000u;
    while (!gsm_link_worker_live(&w)) {
        assert(wx_wall_ms() < deadline);
        wx_sleep_ms(5u);
    }
    /* Transport liveness precedes authentication/phone registration.
     * The presentation cache must eventually report application readiness. */
    while (gsm_link_worker_phase(&w) != GSM_LINK_AGENT_READY) {
        assert(wx_wall_ms() < deadline);
        wx_sleep_ms(5u);
    }
    char extension[GSM_LINK_EXTENSION_CAPACITY];
    assert(gsm_link_worker_extension(&w, extension));
    assert(!strcmp(extension, "700001"));

    /* MO originate from the main thread (to_net producer side). */
    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_ORIGINATE;
    memcpy(rec.payload, "700002", 7u);
    rec.payload_len = 7u;
    assert(gsm_link_ctrl_send(&ep, &rec));

    /* Drain from_net until CONNECTED on the MO leg (or timeout). */
    deadline = wx_wall_ms() + 10000u;
    while (!saw_connected) {
        assert(wx_wall_ms() < deadline);
        while (gsm_link_ctrl_recv(&ep, &rec)) {
            if (rec.kind != GSM_LINK_CTRL_CALL_STATUS ||
                rec.payload_len < 2u || rec.payload[1] != 0u)
                continue;
            if (rec.payload[0] & 2u)
                saw_ringing = 1;
            if (rec.payload[0] & 4u)
                saw_connected = 1;
        }
        if (!saw_connected)
            wx_sleep_ms(5u);
    }
    assert(saw_ringing);

    /* Hang up locally; the agent's END_ACK echo proves the
     * quiescence handshake crossed the worker thread.  The test
     * itself is the consumer side here (bare endpoint, no voice
     * flowed in this fixture). */
    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_CLEAR;
    rec.payload[0] = 1u;
    rec.payload[1] = 16u;
    rec.payload_len = 2u;
    assert(gsm_link_ctrl_send(&ep, &rec));
    {
        int saw_end_ack = 0;
        deadline = wx_wall_ms() + 10000u;
        while (!saw_end_ack) {
            assert(wx_wall_ms() < deadline);
            while (gsm_link_ctrl_recv(&ep, &rec)) {
                if (rec.kind == GSM_LINK_CTRL_CALL_END_ACK &&
                    rec.payload_len == 0u)
                    saw_end_ack = 1;
            }
            if (!saw_end_ack)
                wx_sleep_ms(5u);
        }
    }

    /* Join: after stop, worker-thread writes are visible here. */
    gsm_link_worker_stop(&w);
    assert(!gsm_link_worker_running(&w));
    assert(!gsm_link_worker_live(&w));
    assert(wx.seen_auth >= 1u);
    assert(wx.seen_register >= 1u);
    assert(wx.seen_originate >= 1u);
    assert(w.owner.agent.phase == GSM_LINK_AGENT_READY);
    assert(gsm_link_worker_extension(&w, extension));
    assert(!strcmp(extension, "700001")); /* retain assignment while offline */
    assert(gsm_link_worker_counters(&w)->tx_records >= 3u);
    assert(gsm_link_worker_counters(&w)->rx_records >= 3u);
    assert(wx.closed == 0);
    gsm_link_worker_shutdown(&w);
    assert(wx.closed == 1);
    assert(gsm_link_worker_extension(&w, extension) && !extension[0]);
    printf("threaded-roundtrip: ok (ringing+connected, auth=%u reg=%u orig=%u)\n",
           wx.seen_auth, wx.seen_register, wx.seen_originate);
}

/* Consecutive mailbox publications converge to the latest: hammer
 * the mailbox while the worker pumps (1 ms spacing forces worker
 * interleaving at the 5 ms cadence) and assert the last publication
 * wins.  A flag mailbox that clears between load and store can erase
 * the tail update here; the sequence mailbox cannot. */
static void test_registration_race(void)
{
    GsmLinkWorker w;
    GsmLinkEndpoint ep;
    Wx wx;
    unsigned i;

    memset(&w, 0, sizeof w);
    memset(&wx, 0, sizeof wx);
    __atomic_store_n(&wx.up, 1, __ATOMIC_RELAXED);
    wx.rng = 0x12345678u;
    wx.session = 7u;
    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    wx_start(&wx, &ep, &w, 5u);
    for (i = 1u; i <= 20u; i++)
        gsm_link_worker_set_registration(&w, (int)(i & 1u),
                                         (uint64_t)i);
    for (i = 0u; i < 100u; i++) {
        gsm_link_worker_set_registration(&w, (int)(i & 1u), 1000u + i);
        wx_sleep_ms(1u);
    }
    gsm_link_worker_set_registration(&w, 1, 7u);
    /* Settle on wall time only (no shared-state reads while the
     * worker runs): ~40 pumps at the 5 ms cadence converge any
     * backlog, then the join makes the assertions below safe. */
    wx_sleep_ms(200u);
    gsm_link_worker_stop(&w);
    /* Last publication wins; the worker applied through the mailbox
     * while running (a REGISTER went out only once ready was set). */
    assert(w.owner.agent.local_ready == 1);
    assert(w.owner.agent.config.machine_epoch == 7u);
    assert(wx.seen_register >= 1u);
    /* Coherence under hammer interleaving: every recorded
     * application is exactly one published pair. */
    {
        unsigned total = w.reg_hist_n;
        unsigned kept = total < GSM_LINK_WORKER_REG_HIST
                ? total
                : GSM_LINK_WORKER_REG_HIST;
        unsigned j;
        assert(total >= 1u);
        for (j = 0u; j < kept; j++) {
            unsigned app = total - kept + 1u + j;
            unsigned slot = (app - 1u) % GSM_LINK_WORKER_REG_HIST;
            unsigned long long epoch =
                (unsigned long long)w.reg_hist_epoch[slot];
            int ready = w.reg_hist_ready[slot];
            unsigned seq = w.reg_hist_seq[slot];
            int ok;
            assert((seq & 1u) == 0u && seq != 0u);
            ok = (epoch >= 1u && epoch <= 20u &&
                  ready == (int)(epoch & 1u)) ||
                 (epoch >= 1000u && epoch < 1100u &&
                  ready == (int)((epoch - 1000u) & 1u)) ||
                 (epoch == 7u && ready == 1);
            assert(ok);
        }
    }
    gsm_link_worker_shutdown(&w);
    printf("registration-race: ok (converged to last of 121 publications)\n");
}

/* Every applied mailbox pair belongs to exactly one publication:
 * publish 50 distinct (ready, epoch) pairs slowly enough for the
 * worker to apply each, then verify the whole application history.
 * A torn read (ready from update B with epoch from update A) fails
 * the per-entry coherence check. */
static void test_registration_coherent(void)
{
    GsmLinkWorker w;
    GsmLinkEndpoint ep;
    Wx wx;
    unsigned i, n;
    unsigned long long last_seq = 0ull;

    memset(&w, 0, sizeof w);
    memset(&wx, 0, sizeof wx);
    __atomic_store_n(&wx.up, 1, __ATOMIC_RELAXED);
    wx.rng = 0x12345678u;
    wx.session = 7u;
    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    wx_start(&wx, &ep, &w, 5u);
    for (i = 1u; i <= 50u; i++) {
        gsm_link_worker_set_registration(&w, (int)(i & 1u),
                                         1000u + i);
        wx_sleep_ms(12u);
    }
    wx_sleep_ms(100u);
    gsm_link_worker_stop(&w);
    /* The worker applied while running; walk every recorded
     * application (post-join reads are safe). */
    assert(w.reg_hist_n >= 1u);
    n = w.reg_hist_n < GSM_LINK_WORKER_REG_HIST
            ? w.reg_hist_n
            : GSM_LINK_WORKER_REG_HIST;
    /* Walk chronologically: application k (1-based) sits in slot
     * (k-1) % HIST; the ring keeps the newest n. */
    for (i = 0u; i < n; i++) {
        unsigned app = w.reg_hist_n - n + 1u + i;
        unsigned slot = (app - 1u) % GSM_LINK_WORKER_REG_HIST;
        unsigned long long epoch =
            (unsigned long long)w.reg_hist_epoch[slot];
        /* Even seq: only complete publications are applied. */
        assert((w.reg_hist_seq[slot] & 1u) == 0u);
        assert(w.reg_hist_seq[slot] != 0u);
        /* Strictly advancing: no publication applied twice. */
        assert((unsigned long long)w.reg_hist_seq[slot] > last_seq);
        last_seq = (unsigned long long)w.reg_hist_seq[slot];
        /* Coherent pair: this exact (ready, epoch) was published. */
        assert(epoch > 1000u && epoch <= 1050u);
        assert(w.reg_hist_ready[slot] == (int)(epoch & 1u));
        assert(w.reg_hist_ready[slot] == (int)((epoch - 1000u) & 1u));
    }
    /* Convergence still holds: the last publication wins. */
    assert(w.owner.agent.local_ready == (int)(50u & 1u));
    assert(w.owner.agent.config.machine_epoch == 1050u);
    gsm_link_worker_shutdown(&w);
    printf("registration-coherent: ok (%u applications verified)\n", n);
}

int main(void)
{
    test_disabled();
    test_init_failure();
    test_registration_prestart();
    test_sms_binding_and_lifecycle();
    test_registration_race();
    test_registration_coherent();
    test_threaded_roundtrip();
    printf("gsm_link_worker: all fixture tests passed\n");
    return 0;
}
