/* Internet handset-link network worker.
 *
 * The worker is the ONLY thread that touches sockets, TLS, QUIC and the
 * agent.  It owns one GsmLinkOwner bundle (agent + QUIC driver) and
 * pumps it on a fixed cadence; the peer's execution owner never calls
 * into the owner bundle while the worker runs.  Cross-thread contact is
 * bounded SPSC queue traffic, a value-only RTT recommendation on the
 * borrowed endpoint, and the atomic
 * mailboxes and observer caches below — no writable machine, DSP or
 * firmware pointers are held here, and no mutex, allocation or logging
 * occurs on the pump path.
 *
 * Threading contract:
 *  - Before start / after stop (joined): the caller owns the bundle.
 *    init, census reads and shutdown all happen there.
 *  - While started: the worker thread exclusively owns owner.agent and
 *    owner.quic.  The peer thread may only use the endpoint queues
 *    (to_net producer, from_net consumer, voice UL producer), the
 *    registration mailbox, and the live cache.  In particular the peer
 *    thread must NOT call gsm_link_owner_poll / set_registration / live
 *    on the owned bundle while the worker runs.
 *  - Registration updates from the peer thread go through the mailbox
 *    (ready + epoch, coalesced, idempotent); the worker applies them
 *    with gsm_link_agent_set_registration at the top of each pump, on
 *    the thread that owns the agent.  set_registration callers must all
 *    live on one thread (the peer's execution owner).
 *  - stop() joins the thread; the join is the happens-before edge that
 *    makes post-stop census reads safe.
 *
 * Disabled (enabled == 0) starts no thread, opens no socket and pumps
 * nothing: start succeeds and the bundle stays inert, by construction.
 */
#ifndef GSM_LINK_WORKER_H
#define GSM_LINK_WORKER_H

#include <stddef.h>
#include <stdint.h>

#include <pthread.h>

#include "net/gsm_link_owner.h"
#include "net/gsm_link_status.h"

#ifdef __cplusplus
extern "C" {
#endif

struct GsmLinkEndpoint;

/* Default pump cadence in milliseconds.  Bounds peer->agent post
 * latency without a wake pipe: a to_net record waits at most this
 * long for the next pump. */
#define GSM_LINK_WORKER_POLL_MS 5u

typedef struct GsmLinkWorkerConfig {
    GsmLinkOwnerConfig owner;
    unsigned poll_interval_ms; /* 0 selects GSM_LINK_WORKER_POLL_MS */
} GsmLinkWorkerConfig;

/* Mailbox application history depth (worker-thread writes). */
#define GSM_LINK_WORKER_REG_HIST 32u

typedef struct GsmLinkWorker {
    GsmLinkOwner owner;         /* worker thread owns while started */
    struct GsmLinkEndpoint *ep; /* borrowed; valid only while started */
    int started;                /* read via __atomic (set before create/after join) */
    pthread_t thread;
    /* Pump loop flag (peer thread publishes, worker consumes). */
    int running;                /* __atomic */
    /* Last poll result (worker publishes, peer thread reads). */
    int live_cached;            /* __atomic */
    int phase_cached;           /* __atomic, observer-only transport phase */
    /* Observer-only relay assignment. Worker-local comparison avoids cache
     * writes unless WELCOME changes it. Atomic bytes plus the same seqlock
     * ordering as registration give readers a coherent bounded copy. */
    char extension_published[GSM_LINK_EXTENSION_CAPACITY]; /* worker-local */
    char extension_cached[GSM_LINK_EXTENSION_CAPACITY];    /* __atomic bytes */
    unsigned extension_seq;     /* __atomic, worker is the sole producer */
    /* Registration mailbox (peer thread publishes, worker applies).
     * Odd/even seqlock with the proven barrier placement (Linux
     * seqlock ordering): the producer bumps seq to odd, issues a
     * release fence so the marker is globally visible before the
     * payload, writes the payload, then bumps seq to even with
     * release.  The worker applies an even seq newer than the last
     * applied one only when a re-read after the payload (separated
     * by acquire fences) returns the same seq — pairing (ready,
     * epoch) from two different publications is impossible on any
     * architecture the C11 model covers: any publish landing inside
     * the read straddles the odd marker or moves the re-read, so the
     * pump skips and converges next time.  Consecutive publications
     * coalesce to the latest payload (the state is idempotent) and
     * no publication is ever erased.  Wraps at 2^32 (requires 4G
     * publications between two 5 ms pumps to alias). */
    unsigned reg_seq;           /* __atomic, producer-owned */
    int reg_ready;              /* __atomic payload */
    uint64_t reg_epoch;         /* __atomic payload */
    unsigned reg_applied;       /* worker-thread-local last applied seq */
    /* Application history (worker-thread writes, valid after stop):
     * every applied (ready, epoch, seq) for mailbox observability
     * and fixture verification.  Circular past REG_HIST. */
    int reg_hist_ready[GSM_LINK_WORKER_REG_HIST];
    uint64_t reg_hist_epoch[GSM_LINK_WORKER_REG_HIST];
    unsigned reg_hist_seq[GSM_LINK_WORKER_REG_HIST];
    unsigned reg_hist_n;        /* total applications, worker-local */
    unsigned poll_interval_ms;
    uint64_t next_rtt_sample_ms; /* worker-owned; no host clock on radio side */
} GsmLinkWorker;

/* Start the worker on a borrowed endpoint.  The endpoint must outlive
 * the worker and must see no concurrent reset while started.  Returns 0
 * on success (including disabled, which starts no thread and is inert).
 * Returns nonzero when the owner fails to init or the thread cannot be
 * created; the worker is zeroed and safe to shut down. */
int gsm_link_worker_start(GsmLinkWorker *w, const GsmLinkWorkerConfig *cfg,
                          struct GsmLinkEndpoint *ep);
/* Stop the pump thread and rejoin ownership of the bundle.  Safe on a
 * never-started or already-stopped worker.  After stop returns, census
 * reads via gsm_link_worker_counters are safe. */
void gsm_link_worker_stop(GsmLinkWorker *w);
/* Stop (if started) then shut the owner bundle down. */
void gsm_link_worker_shutdown(GsmLinkWorker *w);
/* Publish a registration update.  While started it lands in the
 * mailbox for the next pump; while stopped it applies directly (no
 * thread owns the agent, so no race). */
void gsm_link_worker_set_registration(GsmLinkWorker *w, int ready,
                                       uint64_t machine_epoch);
/* Last worker-observed liveness.  0 unless the worker is started and
 * its latest pump reported live. */
int gsm_link_worker_live(GsmLinkWorker *w);
/* Worker-published phase is read through the value-only gsm_link_status.h
 * interface; never inspect owner.agent while running. */
/* Whether the pump thread is currently started. */
int gsm_link_worker_running(GsmLinkWorker *w);
/* Agent counters.  Valid only while the worker is stopped (before
 * start or after stop); while started the worker thread owns them. */
const GsmLinkAgentCounters *gsm_link_worker_counters(GsmLinkWorker *w);

#ifdef __cplusplus
}
#endif

#endif /* GSM_LINK_WORKER_H */
