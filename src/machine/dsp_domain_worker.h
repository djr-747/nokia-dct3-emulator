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
 * The tick callback runs on the worker thread. It must be the domain
 * tick for exactly one machine; the opaque pointer is owned by the
 * caller and must outlive the worker.
 *
 * ATD3 batch form: the callback is offered `available` issued ticks
 * and processes between 1 and that many, returning the count done.
 * Per-tick semantics inside the batch are unchanged (stamps, inputs,
 * service hook, frontier); batching only amortizes loop, callback,
 * and setup overhead across grants.
 */

typedef uint64_t (*DspDomainTickFn)(void *opaque, uint64_t available);
typedef struct DspDomainWorker DspDomainWorker;

/* Returns NULL on thread-creation failure (caller reports and falls
 * back per its startup policy). On web builds always NULL: no worker
 * exists there and execution stays inline. */
DspDomainWorker *dsp_domain_worker_create(DspDomainTickFn fn, void *opaque);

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

#endif
