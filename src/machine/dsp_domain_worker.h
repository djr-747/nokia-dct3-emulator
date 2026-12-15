#ifndef DCT3_DSP_DOMAIN_WORKER_H
#define DCT3_DSP_DOMAIN_WORKER_H

#include <stdint.h>

/* T3 (threaded DSP/BTS plan §6): exact-grant domain worker.
 *
 * One worker thread owns domain execution. The main thread issues one
 * grant at a time and waits for its completion before proceeding, so
 * the interleaving is exactly the inline reference (plan §3, exact
 * scheduler). This is a transport/ownership proof, not a speedup:
 * rendezvous cost per grant is expected to make it slower.
 *
 * Synchronization scope is deliberately narrow: this mutex/condvar
 * pair coordinates grant lifecycle only (sleeping waits, plan §6).
 * It is never held while domain code runs, never touches shared RAM,
 * and is not a data-path lock. Payload/data synchronization belongs
 * to the transport queues and, later, the ring publication protocol.
 *
 * The tick callback belongs to one machine and runs on one executor
 * at a time. The caller owns the opaque pointer and keeps it alive
 * until the worker is destroyed.
 *
 * ATD3 batch form: the callback is offered `available` issued ticks
 * and processes between 1 and that many, returning the count done.
 * Per-tick semantics inside the batch are unchanged (stamps, inputs,
 * service hook, frontier); batching only amortizes loop, callback,
 * and setup overhead across grants.
 */

typedef uint64_t (*DspDomainWorkFn)(void *opaque, uint64_t available);
typedef struct DspDomainWorker DspDomainWorker;

/* Returns NULL on thread-creation failure (caller reports and falls
 * back per its startup policy). On web builds always NULL: no worker
 * exists there and execution stays inline. */
DspDomainWorker *dsp_domain_worker_create(DspDomainWorkFn fn, void *opaque);

/* The callback's units are submitted events. Park until the issuer publishes
 * another event or requests shutdown. Issue and wait use event sequences. */
DspDomainWorker *dsp_domain_worker_create_for_events(DspDomainWorkFn fn, void *opaque);

/* Run exactly one tick on the worker and wait for it to finish.
 * Returns 0 on completion, -1 if the worker is stopped/failed or the
 * call is (illegally) made from the worker thread itself. */
int dsp_domain_worker_grant(DspDomainWorker *w);

/* T5d-2 windowed issue: set the worker's target frontier (absolute
 * completed-tick count) and signal, WITHOUT waiting. The worker runs
 * ticks until its completed count reaches the target. The worker
 * never executes a tick that was not issued, so it can lag the
 * issuer but never lead it. */
void dsp_domain_worker_issue(DspDomainWorker *w, uint64_t target);

/* The sole tick issuer can complete unpublished ticks through seq when
 * all published work has completed. Returns 1 if the issuer ran the
 * ticks, or 0 if it should publish them to the worker instead. */
int dsp_domain_worker_run_unpublished(DspDomainWorker *w, uint64_t seq);

/* The sole issuer can own a quiescent worker indefinitely while it refrains
 * from publishing. On handback, synchronize its completed prefix before
 * exposing any additional target. Neither operation grants work. */
int dsp_domain_worker_claim_issuer(DspDomainWorker *w, uint64_t seq);
void dsp_domain_worker_end_issuer(DspDomainWorker *w, uint64_t seq);

/* Wait until the worker's completed count reaches `seq` (or the
 * worker stops/fails). Returns 0 when reached, -1 otherwise. */
int dsp_domain_worker_wait(DspDomainWorker *w, uint64_t seq);

/* Optional per-call observation, written only by the waiting caller. It never
 * changes publication, spin, sleep or wake policy. NULL uses the normal path. */
typedef struct DspDomainWaitObservation {
    uint64_t target, completed_at_entry;
    unsigned spin_polls, condition_waits;
    int ready_at_entry;
} DspDomainWaitObservation;
int dsp_domain_worker_wait_observed(DspDomainWorker *w, uint64_t seq,
                                    DspDomainWaitObservation *observation);
int dsp_domain_worker_grant_observed(DspDomainWorker *w,
                                     DspDomainWaitObservation *observation);


int dsp_domain_worker_failed(const DspDomainWorker *w);

/* Stop and join the worker. Caller must not be mid-grant and must not
 * grant again afterwards. Safe on NULL. */
void dsp_domain_worker_destroy(DspDomainWorker *w);

typedef struct DspEventWorker DspEventWorker;
struct DspTransportMsg;

/* Publish any effects before returning so the owner can observe them after
 * waiting for the event sequence. The callback must complete independently
 * of the owner, and the event pointer expires when the callback returns. */
typedef void (*DspEventFn)(void *context, const struct DspTransportMsg *event);

/* The creating owner submits events, waits for completion, and tears down
 * the worker. Callbacks run in the submitted order. */
DspEventWorker *dsp_event_worker_create(DspEventFn process, void *context);

/* Copy the event and return its sequence, or zero if it cannot be queued.
 * After backpressure the owner can join prior work and retry the event. */
uint64_t dsp_event_worker_try_submit(DspEventWorker *worker,
                                     const struct DspTransportMsg *event);

/* Join effects through a submitted sequence. Sequence zero is a no-op. */
int dsp_event_worker_wait(DspEventWorker *worker, uint64_t sequence);

/* Finish pending events and join before releasing the callback context. */
void dsp_event_worker_destroy(DspEventWorker *worker);

#endif
