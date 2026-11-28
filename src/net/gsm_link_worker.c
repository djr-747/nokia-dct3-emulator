/* Internet handset-link network worker.  See gsm_link_worker.h.
 *
 * The worker thread is the sole owner of the agent + QUIC driver while
 * started.  Its loop is: apply a pending registration mailbox update,
 * run one bounded owner pump (socket I/O, TLS/QUIC processing, agent
 * step, endpoint queue exchange), publish liveness, sleep until the
 * next cadence tick.  Wall-clock reads and sleeps happen on this
 * thread only — never inside the MCU instruction loop.
 *
 * No machine, DSP or firmware state is touched here: the only shared
 * objects are the endpoint's lock-free SPSC queues (single producer /
 * single consumer per direction, release/acquire publication per
 * gsm_link_endpoint.h) and the atomic mailbox/cache fields.
 */
#include "net/gsm_link_worker.h"

#include <string.h>
#include <time.h>

#include "gsm/bts/gsm_link_endpoint.h"

static uint64_t worker_now_ms(void)
{
    struct timespec ts;

    memset(&ts, 0, sizeof ts);
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u +
           (uint64_t)(ts.tv_nsec / 1000000u);
}

static void worker_publish_extension(GsmLinkWorker *w)
{
    const char *extension = w->owner.agent.assigned_extension;
    if (!strcmp(w->extension_published, extension)) return;
    unsigned seq = __atomic_load_n(&w->extension_seq, __ATOMIC_RELAXED);
    __atomic_store_n(&w->extension_seq, seq + 1u, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    for (unsigned i = 0; i < GSM_LINK_EXTENSION_CAPACITY; ++i)
        __atomic_store_n(&w->extension_cached[i], extension[i], __ATOMIC_RELAXED);
    __atomic_store_n(&w->extension_seq, seq + 2u, __ATOMIC_RELEASE);
    memcpy(w->extension_published, extension, sizeof w->extension_published);
}

static void *gsm_link_worker_main(void *arg)
{
    GsmLinkWorker *w = (GsmLinkWorker *)arg;
    struct timespec nap;

    for (;;) {
        uint64_t now_ms;
        int live;

        if (!__atomic_load_n(&w->running, __ATOMIC_ACQUIRE))
            break;
        /* Registration mailbox (odd/even seqlock with the proven
         * barrier placement): apply an even seq newer than the last
         * applied one only when a re-read after the payload returns
         * the same seq.  The acquire fences order the three read
         * phases; paired with the producer's release fence + release
         * store, any publish landing inside the read straddles the
         * odd marker or moves the re-read, so the pump skips and
         * converges next time — a torn (ready, epoch) pair can never
         * be applied, on any architecture the C11 model covers. */
        {
            unsigned s1 = __atomic_load_n(&w->reg_seq, __ATOMIC_ACQUIRE);
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if (!(s1 & 1u) && s1 != w->reg_applied) {
                int ready =
                    __atomic_load_n(&w->reg_ready, __ATOMIC_RELAXED);
                uint64_t epoch =
                    __atomic_load_n(&w->reg_epoch, __ATOMIC_RELAXED);
                unsigned s2;
                __atomic_thread_fence(__ATOMIC_ACQUIRE);
                s2 = __atomic_load_n(&w->reg_seq, __ATOMIC_ACQUIRE);
                if (s1 == s2) {
                    unsigned slot;
                    gsm_link_agent_set_registration(&w->owner.agent,
                                                    ready, epoch);
                    w->reg_applied = s1;
                    slot = w->reg_hist_n % GSM_LINK_WORKER_REG_HIST;
                    w->reg_hist_ready[slot] = ready;
                    w->reg_hist_epoch[slot] = epoch;
                    w->reg_hist_seq[slot] = s1;
                    w->reg_hist_n++;
                }
            }
        }
        now_ms = worker_now_ms();
        live = gsm_link_owner_poll(&w->owner, w->ep, now_ms);
        worker_publish_extension(w);
        if (!live) {
            gsm_link_dl_recommend_rtt(w->ep, 0u);
            w->next_rtt_sample_ms = 0u;
        } else if (now_ms >= w->next_rtt_sample_ms) {
            uint32_t rtt = w->owner.external_transport ? 0u :
                           gsm_link_quic_rtt_ms(&w->owner.quic);
            gsm_link_dl_recommend_rtt(w->ep, rtt);
            w->next_rtt_sample_ms = now_ms + 250u;
        }
        __atomic_store_n(&w->phase_cached, w->owner.agent.phase, __ATOMIC_RELEASE);
        __atomic_store_n(&w->live_cached, live, __ATOMIC_RELEASE);
        nap.tv_sec = 0;
        nap.tv_nsec = (long)w->poll_interval_ms * 1000000L;
        nanosleep(&nap, NULL);
    }
    return NULL;
}

int gsm_link_worker_start(GsmLinkWorker *w, const GsmLinkWorkerConfig *cfg,
                          struct GsmLinkEndpoint *ep)
{
    if (!w || !cfg || !ep)
        return -1;
    if (cfg->owner.enabled && cfg->owner.sms_storage.database_path &&
        (!gsm_link_sms_port_enabled(&ep->sms) || ep->sms.machine_epoch!=cfg->owner.machine_epoch)) return -1;
    memset(w, 0, sizeof *w);
    w->poll_interval_ms = cfg->poll_interval_ms ?
                          cfg->poll_interval_ms :
                          GSM_LINK_WORKER_POLL_MS;
    if (gsm_link_owner_init(&w->owner, &cfg->owner) != 0) {
        memset(w, 0, sizeof *w);
        return -1;
    }
    if (!w->owner.enabled)
        return 0;
    w->ep = ep;
    gsm_link_dl_recommend_rtt(ep, 0u);
    __atomic_store_n(&w->running, 1, __ATOMIC_RELEASE);
    __atomic_store_n(&w->live_cached, 0, __ATOMIC_RELEASE);
    if (pthread_create(&w->thread, NULL, gsm_link_worker_main, w) != 0) {
        gsm_link_owner_shutdown(&w->owner);
        memset(w, 0, sizeof *w);
        return -1;
    }
    __atomic_store_n(&w->started, 1, __ATOMIC_RELEASE);
    return 0;
}

void gsm_link_worker_stop(GsmLinkWorker *w)
{
    if (!w)
        return;
    if (!__atomic_load_n(&w->started, __ATOMIC_ACQUIRE))
        return;
    __atomic_store_n(&w->started, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&w->running, 0, __ATOMIC_RELEASE);
    pthread_join(w->thread, NULL);
    gsm_link_dl_recommend_rtt(w->ep, 0u);
    w->next_rtt_sample_ms = 0u;
    __atomic_store_n(&w->phase_cached, GSM_LINK_AGENT_DOWN, __ATOMIC_RELEASE);
    w->ep = NULL;
}

GsmLinkAgentPhase gsm_link_worker_phase(const GsmLinkWorker *w)
{
    if (!w || !__atomic_load_n(&w->started, __ATOMIC_ACQUIRE))
        return GSM_LINK_AGENT_DOWN;
    return (GsmLinkAgentPhase)__atomic_load_n(&w->phase_cached, __ATOMIC_ACQUIRE);
}

int gsm_link_worker_extension(const GsmLinkWorker *w,
                              char out[GSM_LINK_EXTENSION_CAPACITY])
{
    if (!out) return 0;
    if (!w) { out[0] = '\0'; return 1; }
    for (unsigned attempt = 0; attempt < 2u; ++attempt) {
        char copy[GSM_LINK_EXTENSION_CAPACITY];
        unsigned s1 = __atomic_load_n(&w->extension_seq, __ATOMIC_ACQUIRE);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (s1 & 1u) continue;
        for (unsigned i = 0; i < sizeof copy; ++i)
            copy[i] = __atomic_load_n(&w->extension_cached[i], __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (s1 == __atomic_load_n(&w->extension_seq, __ATOMIC_ACQUIRE)) {
            copy[sizeof copy - 1u] = '\0';
            memcpy(out, copy, sizeof copy);
            return 1;
        }
    }
    return 0;
}

void gsm_link_worker_shutdown(GsmLinkWorker *w)
{
    if (!w)
        return;
    gsm_link_worker_stop(w);
    gsm_link_owner_shutdown(&w->owner);
    memset(w, 0, sizeof *w);
}

void gsm_link_worker_set_registration(GsmLinkWorker *w, int ready,
                                       uint64_t machine_epoch)
{
    if (!w)
        return;
    if (!__atomic_load_n(&w->started, __ATOMIC_ACQUIRE)) {
        /* No thread owns the agent: apply directly. */
        gsm_link_agent_set_registration(&w->owner.agent, ready,
                                        machine_epoch);
        return;
    }
    /* Mailbox publish (odd/even seqlock with the proven barrier
     * placement): bump to odd (write in progress), then a release
     * fence so the marker is globally visible before the payload,
     * then the payload, then bump to even with release (publication
     * complete, payload visible before the marker). */
    __atomic_store_n(&w->reg_seq,
                     __atomic_load_n(&w->reg_seq, __ATOMIC_RELAXED) + 1u,
                     __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(&w->reg_ready, ready ? 1 : 0, __ATOMIC_RELAXED);
    __atomic_store_n(&w->reg_epoch, machine_epoch, __ATOMIC_RELAXED);
    __atomic_store_n(&w->reg_seq,
                     __atomic_load_n(&w->reg_seq, __ATOMIC_RELAXED) + 1u,
                     __ATOMIC_RELEASE);
}

int gsm_link_worker_live(GsmLinkWorker *w)
{
    if (!w || !__atomic_load_n(&w->started, __ATOMIC_ACQUIRE))
        return 0;
    return __atomic_load_n(&w->live_cached, __ATOMIC_ACQUIRE) ? 1 : 0;
}

int gsm_link_worker_running(GsmLinkWorker *w)
{
    if (!w)
        return 0;
    return __atomic_load_n(&w->started, __ATOMIC_ACQUIRE) ? 1 : 0;
}

const GsmLinkAgentCounters *gsm_link_worker_counters(GsmLinkWorker *w)
{
    if (!w)
        return NULL;
    return &w->owner.agent.counters;
}
