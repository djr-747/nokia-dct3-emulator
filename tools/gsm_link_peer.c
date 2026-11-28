/* Internet handset-link scripted peer (diagnostic counterpart).
 *
 * A standalone handset that speaks the production QUIC protocol to a
 * relay: registers, answers incoming pages per policy, optionally
 * places one MO call, publishes uplink voice frames from a fixture
 * file and records downlink voice, hangs up on request.  Exists so an
 * emulated handset has something to call without running a second
 * emulator.  This is the scripted peer of the link spec: it uses the
 * production agent + QUIC stack, never the harness.
 *
 * All configuration is environment (mirrors the emulator knobs):
 *   LINK_PEER_HOST / LINK_PEER_PORT / LINK_PEER_CA (empty = system)
 *   LINK_PEER_DEVICE_ID / LINK_PEER_CRED_ID / LINK_PEER_SECRET_FILE
 *   LINK_PEER_EPOCH (default 5)
 *   LINK_PEER_ORIGINATE=70000x   place one MO call after READY
 *   LINK_PEER_ORIGINATE_DELAY_MS=n
 *                                wait n ms after start before dialling
 *                                (lets the emulated handset boot first)
 *   LINK_PEER_CANCEL_RINGING_MS=n
 *                                cancel an originated call that is
 *                                still unanswered n ms after dialling
 *   LINK_PEER_HOLD_SECS=n        hang up the MO leg n seconds after
 *                                connect (0 = never)
 *   LINK_PEER_MT_HOLD_SECS=n     hang up an answered MT leg n seconds
 *                                after connect (0 = never)
 *   LINK_PEER_RING_DELAY_MS=n    page-to-ALERTING delay (default 0)
 *   LINK_PEER_ANSWER_DELAY_MS=n  alerting-to-CONNECT delay
 *                                (default 2000)
 *   LINK_PEER_REJECT_CAUSE=n     reject incoming pages with this GSM
 *                                cause instead of alerting (unset = answer)
 *   LINK_PEER_MEDIA=1            publish UL voice while a call is active
 *   LINK_PEER_MEDIA_FR=path      valid 33-byte GSM-FR fixture frames,
 *                                required with MEDIA=1, looped in order
 *   LINK_PEER_MEDIA_PERIOD_MS=n  UL cadence in ms (default 20: one
 *                                frame per 20 ms; raise to pace a
 *                                slower-than-realtime handset and keep
 *                                the bounded DL queue from overflowing)
 *   LINK_PEER_DL_LOG=path       append received downlink voice frames
 *                                (seq/ts/kind/codec records)
 *   LINK_PEER_UL_LOG=path       append transmitted uplink voice frames
 *   LINK_PEER_REPORT=path        write a JSON run report on exit
 *   LINK_PEER_WAIT_SECS=n        exit after n seconds (default: run until killed)
 *
 * Media uses absolute 20-ms deadlines while a leg is live. Expired source
 * slots are skipped after a stall, with visible timestamp gaps; old speech
 * is never burst to catch up. Logs milestones to stderr; exit 0 on a clean
 * served run.
 */
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

/* Graceful stop: SIGTERM/SIGINT end the loop so the run report (and
 * its post-join counter census) is still written. */
static volatile sig_atomic_t g_peer_stop;

static void peer_on_signal(int sig)
{
    (void)sig;
    g_peer_stop = 1;
}

#include "gsm/bts/gsm_link_endpoint.h"
#include "net/gsm_link_agent.h"
#include "net/gsm_link_worker.h"
#include "net/gsm_link_quic.h"

#define LINK_PEER_VERSION 2u
/* One traffic group per 20 ms frame; the endpoint derives the sender
 * timestamp from the fourth-burst frame number. */
#define LINK_PEER_FN_STEP 4u
#define LINK_PEER_FN_MODULUS 2715648u
#define LINK_PEER_FRAME_BYTES GSM_TCH_FS_CODEC_BYTES

/* First FN of traffic group k under the endpoint's FN-to-group map
 * (gsm_link_endpoint.c link_group_for_fn).  Publishing frame k on this
 * FN makes the endpoint derive sender timestamp exactly k*160, so the
 * media timeline advances by one frame per transmission with no
 * duplicated timestamps (a flat +4 FN step lands on the FN12 SACCH
 * boundary and repeats a group). */
static uint32_t peer_fn_for_frame(uint64_t k)
{
    uint32_t mf = (uint32_t)(k / 6u);
    uint32_t t = (uint32_t)(k % 6u) * 4u;
    uint32_t within = t < 12u ? t : t + 1u;

    return (mf * 26u + within) % LINK_PEER_FN_MODULUS;
}

static const char *env_or(const char *name, const char *dflt)
{
    const char *v = getenv(name);
    return (v && *v) ? v : dflt;
}

static int read_secret(const char *path, uint8_t out[32])
{
    FILE *f;
    int c;
    unsigned n = 0u, hi = 1u, acc = 0u;

    if (!path || !*path)
        return 0;
    f = fopen(path, "r");
    if (!f)
        return 0;
    while ((c = fgetc(f)) != EOF) {
        unsigned v;
        if (c == ' ' || c == '\t' || c == '\n' || c == '\r')
            continue;
        if (c >= '0' && c <= '9')
            v = (unsigned)(c - '0');
        else if (c >= 'a' && c <= 'f')
            v = (unsigned)(c - 'a') + 10u;
        else if (c >= 'A' && c <= 'F')
            v = (unsigned)(c - 'A') + 10u;
        else {
            fclose(f);
            return 0;
        }
        if (hi) {
            acc = v << 4;
            hi = 0u;
        } else {
            if (n >= 32u) {
                fclose(f);
                return 0;
            }
            out[n++] = (uint8_t)(acc | v);
            hi = 1u;
        }
    }
    fclose(f);
    return n == 32u && hi;
}

static uint64_t wall_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)(ts.tv_nsec / 1000000u);
}

/* Voice frame log record (little-endian): seq u64, media_ts u64,
 * kind u8, codec 33 bytes. */
#define LINK_PEER_LOG_RECORD_BYTES 50u

static void log_voice_frame(FILE *f, uint64_t seq, uint64_t ts,
                            uint8_t kind, const uint8_t *codec)
{
    uint8_t rec[LINK_PEER_LOG_RECORD_BYTES];
    unsigned i;

    if (!f || !codec)
        return;
    for (i = 0u; i < 8u; i++) {
        rec[i] = (uint8_t)(seq >> (8u * i));
        rec[8u + i] = (uint8_t)(ts >> (8u * i));
    }
    rec[16u] = kind;
    memcpy(rec + 17u, codec, LINK_PEER_FRAME_BYTES);
    fwrite(rec, 1, sizeof rec, f);
}

/* Load concatenated 33-byte fixture frames; returns count (0 = none).
 * The buffer holds a whole number of frames and loops forever. */
static unsigned load_fixture_frames(const char *path, uint8_t **out,
                                    unsigned max_frames)
{
    FILE *f;
    long bytes;
    unsigned count;
    uint8_t *buf;

    *out = NULL;
    if (!path || !*path)
        return 0u;
    f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "link-peer: cannot open media fixture '%s'\n",
                path);
        return 0u;
    }
    if (fseek(f, 0, SEEK_END) != 0) {
        fclose(f);
        return 0u;
    }
    bytes = ftell(f);
    rewind(f);
    if (bytes <= 0L || (bytes % LINK_PEER_FRAME_BYTES) != 0L) {
        fprintf(stderr, "link-peer: media fixture '%s' is not a whole "
                "number of %u-byte frames\n", path,
                LINK_PEER_FRAME_BYTES);
        fclose(f);
        return 0u;
    }
    count = (unsigned)(bytes / LINK_PEER_FRAME_BYTES);
    if (count > max_frames)
        count = max_frames;
    buf = malloc((size_t)count * LINK_PEER_FRAME_BYTES);
    if (!buf) {
        fclose(f);
        return 0u;
    }
    if (fread(buf, LINK_PEER_FRAME_BYTES, count, f) != count) {
        free(buf);
        fclose(f);
        return 0u;
    }
    fclose(f);
    for (unsigned i = 0u; i < count; ++i) {
        if ((buf[(size_t)i * LINK_PEER_FRAME_BYTES] >> 4) != 0xDu) {
            fprintf(stderr, "link-peer: invalid GSM-FR frame %u\n", i);
            free(buf);
            return 0u;
        }
    }
    *out = buf;
    fprintf(stderr, "link-peer: media fixture '%s': %u frames\n", path,
            count);
    return count;
}

static int to_net(GsmLinkEndpoint *ep, uint8_t kind,
                  const uint8_t *payload, unsigned len)
{
    GsmLinkCtrlRecord rec;
    memset(&rec, 0, sizeof rec);
    rec.kind = kind;
    if (len > sizeof rec.payload)
        return 0;
    memcpy(rec.payload, payload, len);
    rec.payload_len = (uint8_t)len;
    return gsm_link_ctrl_send(ep, &rec);
}

int main(void)
{
    GsmLinkWorker worker;
    GsmLinkEndpoint ep;
    GsmLinkOwnerConfig cfg;
    GsmLinkCtrlRecord rec;
    const char *host;
    const char *sni;
    const char *ca;
    const char *dev;
    const char *cred;
    const char *secret_path;
    const char *originate;
    unsigned long originate_delay_ms;
    unsigned long cancel_ringing_ms;
    unsigned long port;
    unsigned long epoch;
    unsigned long wait_secs;
    unsigned long hold_secs;
    int media;
    unsigned long ring_delay_ms;
    unsigned long answer_delay_ms;
    unsigned long media_period_ms;
    unsigned long mt_hold_secs;
    int reject_cause;
    const char *media_fr;
    const char *dl_log_path;
    const char *ul_log_path;
    const char *report_path;
    uint8_t *fixture;
    unsigned fixture_frames;
    FILE *dl_log;
    FILE *ul_log;
    uint64_t start_ms;
    uint64_t next_ul_ms = 0u;
    uint64_t ul_frame_index = 0u;
    uint64_t connected_ms = 0u;
    uint64_t page_ms = 0u;
    uint64_t alerted_ms = 0u;
    uint64_t ul_sent = 0u;
    uint64_t dl_recv = 0u;
    int dialed = 0;
    int hungup = 0;
    int cancelled = 0;
    uint64_t originate_ms = 0u;
    int mt_hungup = 0;
    int in_call = 0;
    int mo_leg = 0;
    int saw_dl = 0;
    int registration_noted = 0;
    int pages = 0;
    int withdraws = 0;
    int rejects = 0;
    int connects = 0;
    int clears = 0;
    unsigned last_clear_origin = 0u, last_clear_cause = 0u;
    unsigned long pumps = 0u;
    /* Milestone timeline for the run report (cap keeps it bounded). */
    static uint64_t mile_ms[64];
    static uint64_t mile_dl_frames[64];
    static char mile_ev[64][16];
    unsigned miles = 0u;

    host = env_or("LINK_PEER_HOST", "127.0.0.1");
    sni = env_or("LINK_PEER_SNI", "");
    ca = env_or("LINK_PEER_CA", "");
    dev = env_or("LINK_PEER_DEVICE_ID", "");
    cred = env_or("LINK_PEER_CRED_ID", "");
    secret_path = env_or("LINK_PEER_SECRET_FILE", "");
    originate = env_or("LINK_PEER_ORIGINATE", "");
    originate_delay_ms =
        strtoul(env_or("LINK_PEER_ORIGINATE_DELAY_MS", "0"), NULL, 0);
    cancel_ringing_ms =
        strtoul(env_or("LINK_PEER_CANCEL_RINGING_MS", "0"), NULL, 0);
    port = strtoul(env_or("LINK_PEER_PORT", "4433"), NULL, 0);
    epoch = strtoul(env_or("LINK_PEER_EPOCH", "5"), NULL, 0);
    wait_secs = strtoul(env_or("LINK_PEER_WAIT_SECS", "0"), NULL, 0);
    hold_secs = strtoul(env_or("LINK_PEER_HOLD_SECS", "0"), NULL, 0);
    mt_hold_secs = strtoul(env_or("LINK_PEER_MT_HOLD_SECS", "0"), NULL, 0);
    ring_delay_ms = strtoul(env_or("LINK_PEER_RING_DELAY_MS", "0"), NULL, 0);
    answer_delay_ms =
        strtoul(env_or("LINK_PEER_ANSWER_DELAY_MS", "2000"), NULL, 0);
    media_period_ms =
        strtoul(env_or("LINK_PEER_MEDIA_PERIOD_MS", "20"), NULL, 0);
    if (media_period_ms < 1u)
        media_period_ms = 1u;
    {
        const char *rej = getenv("LINK_PEER_REJECT_CAUSE");

        reject_cause = (rej && *rej) ? atoi(rej) : -1;
    }
    media_fr = env_or("LINK_PEER_MEDIA_FR", "");
    dl_log_path = env_or("LINK_PEER_DL_LOG", "");
    ul_log_path = env_or("LINK_PEER_UL_LOG", "");
    report_path = env_or("LINK_PEER_REPORT", "");
    media = getenv("LINK_PEER_MEDIA") != NULL;
    fixture = NULL;
    fixture_frames = 0u;
    dl_log = NULL;
    ul_log = NULL;
    if (media)
        fixture_frames =
            load_fixture_frames(media_fr, &fixture, 32768u);
    if (media && fixture_frames == 0u) {
        fprintf(stderr, "link-peer: media requires a readable GSM-FR fixture\n");
        return 2;
    }
    if (dl_log_path[0]) {
        dl_log = fopen(dl_log_path, "wb");
        if (!dl_log)
            fprintf(stderr, "link-peer: cannot open DL log '%s'\n",
                    dl_log_path);
    }
    if (ul_log_path[0]) {
        ul_log = fopen(ul_log_path, "wb");
        if (!ul_log)
            fprintf(stderr, "link-peer: cannot open UL log '%s'\n",
                    ul_log_path);
    }
    if (!sni[0])
        sni = host;
    if (!dev[0] || !cred[0] || port == 0u || port > 65535u) {
        fprintf(stderr, "link-peer: need LINK_PEER_DEVICE_ID + LINK_PEER_CRED_ID + LINK_PEER_PORT\n");
        return 2;
    }
    memset(&cfg, 0, sizeof cfg);
    cfg.enabled = 1;
    if (strlen(host) >= sizeof cfg.quic.host ||
        strlen(sni) >= sizeof cfg.quic.sni ||
        strlen(dev) >= sizeof cfg.device_id ||
        strlen(cred) >= sizeof cfg.credential_id ||
        strlen(ca) >= sizeof cfg.quic.ca_bundle_path) {
        fprintf(stderr, "link-peer: string too long\n");
        return 2;
    }
    memcpy(cfg.quic.host, host, strlen(host) + 1u);
    memcpy(cfg.quic.sni, sni, strlen(sni) + 1u);
    memcpy(cfg.quic.ca_bundle_path, ca, strlen(ca) + 1u);
    cfg.quic.port = (uint16_t)port;
    memcpy(cfg.device_id, dev, strlen(dev) + 1u);
    memcpy(cfg.credential_id, cred, strlen(cred) + 1u);
    if (!read_secret(secret_path, cfg.device_secret)) {
        fprintf(stderr, "link-peer: need LINK_PEER_SECRET_FILE with 64 hex digits\n");
        return 2;
    }
    cfg.machine_epoch = (uint64_t)epoch;
    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    {
        /* The network worker owns the owner bundle (agent + QUIC) on
         * its own thread; this loop only drains arrivals and posts. */
        GsmLinkWorkerConfig wcfg;

        memset(&wcfg, 0, sizeof wcfg);
        wcfg.owner = cfg;
        if (gsm_link_worker_start(&worker, &wcfg, &ep) != 0) {
            fprintf(stderr, "link-peer: worker start failed\n");
            return 2;
        }
    }
    gsm_link_worker_set_registration(&worker, 1, cfg.machine_epoch);
    fprintf(stderr, "link-peer: %s calling %s:%lu\n", dev, host, port);
    signal(SIGTERM, peer_on_signal);
    signal(SIGINT, peer_on_signal);
    start_ms = wall_ms();
    for (;;) {
        uint64_t now = wall_ms();
        unsigned n;
        if (g_peer_stop)
            break;
        if (wait_secs && now - start_ms >= wait_secs * 1000u)
            break;
        /* The worker thread pumps the owner; this loop only drains.
         * pumps counts loop iterations, not owner pumps. */
        ++pumps;
        if (!registration_noted && gsm_link_worker_phase(&worker) == GSM_LINK_AGENT_READY) {
            registration_noted = 1;
            fprintf(stderr, "link-peer: registered\n");
        }
        /* Inbound control. */
        while (gsm_link_ctrl_recv(&ep, &rec)) {
            if (rec.kind == GSM_LINK_CTRL_PAGE && rec.payload_len == 17u &&
                rec.payload[0] == 0u) {
                /* Offer withdrawn (caller cancelled / relay dropped
                 * the call): the pending page dies; never alert or
                 * connect for it afterwards. */
                if (page_ms || alerted_ms) {
                    page_ms = 0u;
                    alerted_ms = 0u;
                    ++withdraws;
                    if (miles < 64u) {
                        mile_dl_frames[miles] = dl_recv;
                        mile_ms[miles] = now - start_ms;
                        memcpy(mile_ev[miles], "withdraw", 9u);
                        miles++;
                    }
                    fprintf(stderr, "link-peer: page withdrawn\n");
                }
            } else if (rec.kind == GSM_LINK_CTRL_PAGE &&
                       rec.payload_len == 17u &&
                       rec.payload[0] == 1u) {
                if (miles < 64u) {
                    mile_dl_frames[miles] = dl_recv;
                    mile_ms[miles] = now - start_ms;
                    memcpy(mile_ev[miles], "page", 5u);
                    miles++;
                }
                ++pages;
                page_ms = now;
                alerted_ms = 0u;
                /* Fresh leg: no connected/hold state may leak in from
                 * the previous call (its hold timer would otherwise
                 * fire into this leg before it even alerts). */
                connected_ms = 0u;
                in_call = 0;
                mo_leg = 0;
                mt_hungup = 0;
                if (reject_cause >= 0) {
                    uint8_t clear[2] = { 1u, (uint8_t)reject_cause };
                    fprintf(stderr, "link-peer: rejecting cause %d\n",
                            reject_cause);
                    (void)to_net(&ep, GSM_LINK_CTRL_CALL_CLEAR,
                                 clear, sizeof clear);
                    ++rejects;
                    page_ms = 0u;
                } else {
                    fprintf(stderr, "link-peer: incoming call\n");
                }
            } else if (rec.kind == GSM_LINK_CTRL_CALL_STATUS &&
                       rec.payload_len >= 2u && rec.payload[1] == 0u &&
                       (rec.payload[0] & 4u) != 0u) {
                if (!in_call && miles < 64u) {
                    mile_dl_frames[miles] = dl_recv;
                    mile_ms[miles] = now - start_ms;
                    memcpy(mile_ev[miles], "mo-connected", 13u);
                    miles++;
                }
                connected_ms = now;
                in_call = 1;
                mo_leg = 1;
                ++connects;
                fprintf(stderr, "link-peer: MO leg connected\n");
            } else if (rec.kind == GSM_LINK_CTRL_CALL_STATUS &&
                       rec.payload_len >= 2u && rec.payload[1] == 0u &&
                       (rec.payload[0] & 2u) != 0u) {
                /* Public remote ALERTING: a test coordinator may now press
                 * the receiving handset's ordinary answer key. */
                fprintf(stderr, "link-peer: MO leg alerting\n");
                if (miles < 64u) {
                    mile_dl_frames[miles] = dl_recv;
                    mile_ms[miles] = now - start_ms;
                    memcpy(mile_ev[miles], "mo-alerting", 12u);
                    miles++;
                }
            } else if (rec.kind == GSM_LINK_CTRL_CALL_CLEAR) {
                if (miles < 64u) {
                    mile_dl_frames[miles] = dl_recv;
                    mile_ms[miles] = now - start_ms;
                    memcpy(mile_ev[miles], "clear", 6u);
                    miles++;
                }
                connected_ms = 0u;
                page_ms = 0u;
                alerted_ms = 0u;
                in_call = 0;
                mo_leg = 0;
                ++clears;
                last_clear_origin = rec.payload_len >= 2u ? rec.payload[0] : 0u;
                last_clear_cause = rec.payload_len >= 2u ? rec.payload[1] : 0u;
                fprintf(stderr, "link-peer: peer cleared origin=%u cause=%u\n",
                        last_clear_origin, last_clear_cause);
            }
        }
        /* Alert after the ring delay, then connect the MT leg after
         * the answer delay. */
        if (page_ms && !alerted_ms && now - page_ms >= ring_delay_ms) {
            uint8_t alerting[1] = { 2u };
            (void)to_net(&ep, GSM_LINK_CTRL_CALL_STATUS,
                         alerting, sizeof alerting);
            alerted_ms = now;
            if (miles < 64u) {
                mile_dl_frames[miles] = dl_recv;
                mile_ms[miles] = now - start_ms;
                memcpy(mile_ev[miles], "alerting", 9u);
                miles++;
            }
            fprintf(stderr, "link-peer: MT leg alerting\n");
        }
        if (alerted_ms && !in_call &&
            now - alerted_ms >= answer_delay_ms) {
            uint8_t connected[1] = { 4u };
            (void)to_net(&ep, GSM_LINK_CTRL_CALL_STATUS,
                         connected, sizeof connected);
            connected_ms = now;
            in_call = 1;
            mo_leg = 0;
            /* Consume the alerting state: without this the branch
             * re-fires after hangup and connects the dead leg again. */
            alerted_ms = 0u;
            page_ms = 0u;
            ++connects;
            if (miles < 64u) {
                mile_dl_frames[miles] = dl_recv;
                mile_ms[miles] = now - start_ms;
                memcpy(mile_ev[miles], "mt-connected", 13u);
                miles++;
            }
            fprintf(stderr, "link-peer: MT leg connected\n");
        }
        /* Outbound dial once READY (optionally after a boot delay). */
        if (originate[0] && !dialed &&
            now - start_ms >= originate_delay_ms &&
            gsm_link_worker_live(&worker)) {
            uint8_t payload[32];
            size_t n = strlen(originate);
            if (n > sizeof payload - 1u)
                n = sizeof payload - 1u;
            memcpy(payload, originate, n);
            payload[n] = 0u;
            (void)to_net(&ep, GSM_LINK_CTRL_CALL_ORIGINATE,
                         payload, (unsigned)(n + 1u));
            dialed = 1;
            originate_ms = now;
            if (miles < 64u) {
                mile_dl_frames[miles] = dl_recv;
                mile_ms[miles] = now - start_ms;
                memcpy(mile_ev[miles], "originate", 10u);
                miles++;
            }
            fprintf(stderr, "link-peer: dialling %s\n", originate);
        }
        /* Caller cancels an unanswered originated call. */
        if (dialed && !cancelled && !in_call && cancel_ringing_ms &&
            originate_ms &&
            now - originate_ms >= cancel_ringing_ms) {
            uint8_t clear[2] = { 1u, 16u };
            (void)to_net(&ep, GSM_LINK_CTRL_CALL_CLEAR, clear,
                         sizeof clear);
            cancelled = 1;
            if (miles < 64u) {
                mile_dl_frames[miles] = dl_recv;
                mile_ms[miles] = now - start_ms;
                memcpy(mile_ev[miles], "mo-cancel", 10u);
                miles++;
            }
            fprintf(stderr, "link-peer: cancelling ringing call\n");
        }
        /* Hold timer on the MO leg. */
        if (dialed && !hungup && mo_leg && hold_secs && connected_ms &&
            now - connected_ms >= hold_secs * 1000u) {
            uint8_t clear[2] = { 1u, 16u };
            (void)to_net(&ep, GSM_LINK_CTRL_CALL_CLEAR, clear,
                         sizeof clear);
            hungup = 1;
            in_call = 0;
            connected_ms = 0u;
            if (miles < 64u) {
                mile_dl_frames[miles] = dl_recv;
                mile_ms[miles] = now - start_ms;
                memcpy(mile_ev[miles], "mo-hangup", 10u);
                miles++;
            }
            fprintf(stderr, "link-peer: hanging up MO leg\n");
        }
        /* Hold timer on an answered MT leg. */
        if (!mo_leg && !mt_hungup && in_call && mt_hold_secs &&
            connected_ms &&
            now - connected_ms >= mt_hold_secs * 1000u) {
            uint8_t clear[2] = { 1u, 16u };
            (void)to_net(&ep, GSM_LINK_CTRL_CALL_CLEAR, clear,
                         sizeof clear);
            mt_hungup = 1;
            in_call = 0;
            connected_ms = 0u;
            alerted_ms = 0u;
            page_ms = 0u;
            if (miles < 64u) {
                mile_dl_frames[miles] = dl_recv;
                mile_ms[miles] = now - start_ms;
                memcpy(mile_ev[miles], "mt-hangup", 10u);
                miles++;
            }
            fprintf(stderr, "link-peer: hanging up MT leg\n");
        }
        /* Uplink voice only while a leg is live: one frame per 20 ms
         * tick, fixture bytes in order, sequence and FN-derived sender
         * timestamp advancing every frame. */
        if (!in_call)
            next_ul_ms = 0u;
        if (media && in_call && (!next_ul_ms || now >= next_ul_ms)) {
            GsmBtsTchFsUlFrame ul;
            /* Keep the source clock on absolute deadlines. Basing every
             * deadline on the actual wakeup accumulates scheduler jitter
             * and makes even a local receiver permanently outrun us.
             * After a stall, skip expired source slots instead of bursting
             * old speech; timestamps expose the gap to the receiver. */
            uint64_t missed = next_ul_ms ?
                (now - next_ul_ms) / media_period_ms : 0u;
            ul_frame_index += missed;
            next_ul_ms = next_ul_ms ?
                next_ul_ms + (missed + 1u) * media_period_ms :
                now + media_period_ms;
            uint64_t slot = ul_frame_index % fixture_frames;
            uint32_t fn = peer_fn_for_frame(ul_frame_index);
            unsigned j;
            memset(&ul, 0, sizeof ul);
            ul.seq = ul_sent + 1u;
            for (j = 0u; j < GSM_TCH_FS_BURSTS; j++)
                ul.burst_fn[j] = fn;
            memcpy(ul.codec,
                   fixture + (size_t)slot * LINK_PEER_FRAME_BYTES,
                   LINK_PEER_FRAME_BYTES);
            gsm_link_ul_publish(&ep, &ul);
            /* Log the exact metadata published: wire sequence plus the
             * sender timestamp the endpoint derives (frame k maps to
             * group k, i.e. k*160 samples). */
            log_voice_frame(ul_log, ul.seq, ul_frame_index * 160u, 0u,
                            ul.codec);
            ++ul_sent;
            ++ul_frame_index;
        }
        /* This protocol peer records packets; it has no audio device or
         * local playout clock. Drain raw frames without inventing a group
         * clock that advances only when a packet exists (DTX and packet
         * gaps would otherwise make that clock stall/reanchor/drop).
         * Preserve raw wire metadata for independent verification. */
        {
            for (n = 0u; n < 8u; n++) {
                GsmLinkVoiceFrame frame;
                if (!gsm_link_dl_take(&ep, &frame))
                    break;
                log_voice_frame(dl_log, frame.seq, frame.media_ts,
                                frame.kind, frame.codec);
                ++dl_recv;
                if (!saw_dl) {
                    saw_dl = 1;
                    fprintf(stderr,
                            "link-peer: downlink media flowing\n");
                }
            }
        }
        {
            struct timespec nap = { 0, 1000000L };
            nanosleep(&nap, NULL);
        }
    }
    if (dl_log)
        fclose(dl_log);
    if (ul_log)
        fclose(ul_log);
    free(fixture);
    /* Counters are worker-owned while the thread runs: stop (join)
     * before reading the census, exactly like the emulator's own
     * end-of-run census. */
    gsm_link_worker_stop(&worker);
    if (report_path[0]) {
        FILE *rf = fopen(report_path, "w");
        unsigned i;
        if (rf) {
            const GsmLinkAgentCounters *c =
                gsm_link_worker_counters(&worker);
            fprintf(rf, "{\"version\":%u,\"pumps\":%lu,\"pages\":%d,"
                    "\"withdraws\":%d,"
                    "\"rejects\":%d,\"connects\":%d,\"clears\":%d,"
                    "\"last_clear_origin\":%u,\"last_clear_cause\":%u,"
                    "\"ul_sent\":%llu,\"dl_recv\":%llu,"
                    "\"fixture_frames\":%u,"
                    "\"tx_records\":%llu,\"rx_records\":%llu,"
                    "\"tx_datagrams\":%llu,\"rx_datagrams\":%llu,"
                    "\"tx_drop_rate\":%llu,\"tx_drop_stale\":%llu,"
                    "\"tx_drop_blocked\":%llu,\"rx_drop\":%llu,"
                    "\"rx_drop_replay\":%llu,\"reconnects\":%llu,"
                    "\"dl_depth\":%u,\"dl_dropped\":%u,"
                    "\"dl_stale\":%u,\"dl_consumed\":%u,"
                    "\"dl_requests\":%u,"
                    "\"milestones\":[",
                    LINK_PEER_VERSION, pumps, pages, withdraws,
                    rejects, connects,
                    clears, last_clear_origin, last_clear_cause,
                    (unsigned long long)ul_sent,
                    (unsigned long long)dl_recv, fixture_frames,
                    (unsigned long long)c->tx_records,
                    (unsigned long long)c->rx_records,
                    (unsigned long long)c->tx_datagrams,
                    (unsigned long long)c->rx_datagrams,
                    (unsigned long long)c->tx_datagram_dropped_rate,
                    (unsigned long long)c->tx_datagram_dropped_stale,
                    (unsigned long long)c->tx_datagram_dropped_blocked,
                    (unsigned long long)c->rx_datagram_dropped,
                    (unsigned long long)c->rx_datagram_replay_dropped,
                    (unsigned long long)c->reconnects,
                    gsm_link_dl_depth(&ep),
                    gsm_link_dl_dropped(&ep),
                    gsm_link_dl_stale(&ep),
                    gsm_link_dl_consumed(&ep),
                    gsm_link_dl_requests(&ep));
            for (i = 0u; i < miles; i++)
                fprintf(rf, "%s{\"t_ms\":%llu,\"event\":\"%s\",\"dl_frames\":%llu}",
                        i ? "," : "",
                        (unsigned long long)mile_ms[i], mile_ev[i],
                        (unsigned long long)mile_dl_frames[i]);
            fprintf(rf, "]}\n");
            fclose(rf);
        } else {
            fprintf(stderr, "link-peer: cannot open report '%s'\n",
                    report_path);
        }
    }
    fprintf(stderr, "link-peer: done pumps=%lu dl_frames=%llu ul_frames=%llu\n", pumps,
            (unsigned long long)dl_recv, (unsigned long long)ul_sent);
    gsm_link_worker_shutdown(&worker);
    return 0;
}
