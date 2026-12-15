/* T3 exact-grant worker + T5d windowed issue. See dsp_domain_worker.h.
 *
 * Wait protocol (T5d speed pass): the issuer publishes the target with
 * a publication store and wakes a parked worker for each publication
 * (the domain batches issues, and flushes at dependencies). The worker spins briefly
 * for the next target before sleeping, and sleeps with a timed
 * backstop, so no wakeup can be lost even if a kick races the
 * sleep transition. done is worker-published (release); waiters use
 * the fast atomic read first and only take the mutex when they
 * actually have to sleep. Exact grants remain one-tick rendezvous.
 */

#include "machine/dsp_domain_worker.h"
#include <stddef.h>

#if !defined(__EMSCRIPTEN__) || defined(__EMSCRIPTEN_PTHREADS__)

#include <pthread.h>
#include <stdint.h>
#include <stdlib.h>
#include <time.h>

struct DspDomainWorker {
    pthread_t th;
    pthread_mutex_t mu;
    pthread_cond_t cv_grant;
    pthread_cond_t cv_done;
    DspDomainWorkFn fn;
    void *opaque;
    int event_driven;
    uint64_t target;   /* atomic: issuer-owned */
    /* Keep opposing writers off the same host cache line. Padding
     * rather than over-alignment also works with ordinary calloc. */
    unsigned char target_padding[64];
    uint64_t done;     /* atomic: written by the current executor */
    unsigned char done_padding[64];
    uint64_t parked;   /* atomic: sleep/publication handshake (see below) */
    int stop;          /* atomic */
    int failed;
    uint64_t waiters;      /* atomic: threads currently parked in wait() */
    uint64_t wait_target;  /* atomic: lowest sequence a waiter awaits;
                            * the worker signals only when done reaches it */
};

static uint64_t w_load(const uint64_t *p)
{
    return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}
static void w_store(uint64_t *p, uint64_t v)
{
    __atomic_store_n(p, v, __ATOMIC_RELEASE);
}

static void worker_kick(DspDomainWorker *w)
{
    pthread_mutex_lock(&w->mu);
    pthread_cond_signal(&w->cv_grant);
    pthread_mutex_unlock(&w->mu);
}

/* 100 ms monotonic backstop on both platforms. Darwin takes a relative delay. */
static void wait_with_backstop(pthread_cond_t *cond, pthread_mutex_t *mutex)
{
    const long timeout_ns = 100000000L;
#ifdef __APPLE__
    const struct timespec delay = { .tv_sec = 0, .tv_nsec = timeout_ns };
    pthread_cond_timedwait_relative_np(cond, mutex, &delay);
#else
    struct timespec deadline;
    clock_gettime(CLOCK_MONOTONIC, &deadline);
    deadline.tv_nsec += timeout_ns;
    if (deadline.tv_nsec >= 1000000000L) {
        deadline.tv_nsec -= 1000000000L;
        ++deadline.tv_sec;
    }
    pthread_cond_timedwait(cond, mutex, &deadline);
#endif
}

static void *domain_worker_main(void *arg)
{
    DspDomainWorker *w = arg;
    uint64_t done = 0;
    for (;;) {
        uint64_t target = w_load(&w->target);
        done = w_load(&w->done);
        while (done < target) {
            uint64_t n;
            if (__atomic_load_n(&w->stop, __ATOMIC_ACQUIRE)) goto out;
            n = w->fn(w->opaque, target - done);
            if (!n || n > target - done) n = 1;  /* contract: 1..available */
            done += n;
            w_store(&w->done, done);
            /* Wake waiters only when their published target is reached,
             * not after every intermediate tick. */
            if (__atomic_load_n(&w->waiters, __ATOMIC_RELAXED) &&
                done >= w_load(&w->wait_target)) {
                pthread_mutex_lock(&w->mu);
                pthread_cond_broadcast(&w->cv_done);
                pthread_mutex_unlock(&w->mu);
            }
            target = w_load(&w->target);
            done = w_load(&w->done);
        }
        if (__atomic_load_n(&w->stop, __ATOMIC_ACQUIRE)) break;
        /* Keep the low-latency spin and timed backstop for co-sim tick
         * grants. Event submissions can park immediately. */
        if (!w->event_driven) {
            int spin;
            for (spin = 0; spin < 512; ++spin) {
                if (w_load(&w->target) != done ||
                    __atomic_load_n(&w->stop, __ATOMIC_ACQUIRE))
                    break;
#if defined(__x86_64__) || defined(__i386__)
                __asm__ volatile("pause");
#endif
            }
            if (spin < 512) continue;
        }
        pthread_mutex_lock(&w->mu);
        /* Close the completion/registration race at catch-up under the
         * same mutex used by wait(): a caller that missed the unlocked
         * waiter check is either notified here, or observes completion
         * after acquiring this mutex. No timed recovery is needed. */
        if (w_load(&w->waiters) && done >= w_load(&w->wait_target))
            pthread_cond_broadcast(&w->cv_done);
        /* SC pairs with issue's target-store/parked-load: either the
         * publisher observes this announcement and notifies, or this
         * recheck observes its work and skips sleep. Both cannot miss. */
        __atomic_store_n(&w->parked, 1u, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&w->target, __ATOMIC_SEQ_CST) == done &&
            !__atomic_load_n(&w->stop, __ATOMIC_ACQUIRE)) {
            if (w->event_driven)
                pthread_cond_wait(&w->cv_grant, &w->mu);
            else
                wait_with_backstop(&w->cv_grant, &w->mu);
        }
        __atomic_store_n(&w->parked, 0u, __ATOMIC_SEQ_CST);
        pthread_mutex_unlock(&w->mu);
    }
out:
    return NULL;
}

static DspDomainWorker *worker_create(DspDomainWorkFn fn, void *opaque,
                                     int event_driven)
{
    DspDomainWorker *w;
    if (!fn) return NULL;
    w = calloc(1, sizeof *w);
    if (!w) return NULL;
    w->fn = fn;
    w->opaque = opaque;
    w->event_driven = event_driven;
    pthread_mutex_init(&w->mu, NULL);
#ifdef __APPLE__
    pthread_cond_init(&w->cv_grant, NULL);
    pthread_cond_init(&w->cv_done, NULL);
#else
    {
        /* Monotonic deadlines for the timed backstops: immune to
         * wall-clock adjustments while a run is in flight. */
        pthread_condattr_t attr;
        pthread_condattr_init(&attr);
        pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
        pthread_cond_init(&w->cv_grant, &attr);
        pthread_cond_init(&w->cv_done, &attr);
        pthread_condattr_destroy(&attr);
    }
#endif
    if (pthread_create(&w->th, NULL, domain_worker_main, w) != 0) {
        pthread_cond_destroy(&w->cv_done);
        pthread_cond_destroy(&w->cv_grant);
        pthread_mutex_destroy(&w->mu);
        free(w);
        return NULL;
    }
    return w;
}

DspDomainWorker *dsp_domain_worker_create(DspDomainWorkFn fn, void *opaque)
{
    return worker_create(fn, opaque, 0);
}

DspDomainWorker *dsp_domain_worker_create_for_events(DspDomainWorkFn fn, void *opaque)
{
    return worker_create(fn, opaque, 1);
}

void dsp_domain_worker_issue(DspDomainWorker *w, uint64_t target)
{
    if (!w) return;
    __atomic_store_n(&w->target, target, __ATOMIC_SEQ_CST);
    /* Publication is already batched by the domain. A dependency flush
     * can leave its next batch ending at ANY sequence, not just a
     * multiple of 32. The SC sleep handshake makes notification necessary
     * only while parked, without relying on a later wait or backstop. */
    if (__atomic_load_n(&w->parked, __ATOMIC_SEQ_CST)) worker_kick(w);
}

int dsp_domain_worker_claim_issuer(DspDomainWorker *w, uint64_t seq)
{
    return w_load(&w->target) == seq && w_load(&w->done) == seq;
}

void dsp_domain_worker_end_issuer(DspDomainWorker *w, uint64_t seq)
{
    w_store(&w->done, seq);
    __atomic_store_n(&w->target, seq, __ATOMIC_SEQ_CST);
}

int dsp_domain_worker_run_unpublished(DspDomainWorker *w, uint64_t seq)
{
    uint64_t target = w_load(&w->target);
    uint64_t done = w_load(&w->done);
    if (done != target || seq <= done)
        return 0;

    /* The worker has completed every published callback. The issuer
     * owns the unpublished suffix and can execute it before advancing
     * the target. The worker acquires target before reloading done. */
    do {
        uint64_t n = w->fn(w->opaque, seq - done);
        if (!n || n > seq - done)
            abort();
        done += n;
    } while (done < seq);
    w_store(&w->done, done);
    __atomic_store_n(&w->target, done, __ATOMIC_SEQ_CST);
    return 1;
}

static __attribute__((always_inline)) inline int worker_wait(
    DspDomainWorker *w, uint64_t seq, DspDomainWaitObservation *observation)
{
    int rc;
    if (observation) *observation = (DspDomainWaitObservation){ .target = seq };
    if (!w) return -1;
    if (pthread_equal(pthread_self(), w->th)) return -1;
    uint64_t completed = w_load(&w->done);
    if (observation) observation->completed_at_entry = completed;
    if (completed >= seq) {
        if (observation) observation->ready_at_entry = 1;
        return 0;
    }
    /* Bus crossings commonly wait for a tick already executing on the
     * other CPU. Give that short dependency a bounded chance to finish
     * before entering the mutex/condvar path. This does not grant work
     * or change its guest-time boundary; a delayed/parked worker still
     * uses the sleeping wait below. */
    for (unsigned spin = 0; spin < 128; ++spin) {
        if (observation) ++observation->spin_polls;
        if (w_load(&w->done) >= seq) return 0;
#if defined(__x86_64__) || defined(__i386__)
        __asm__ volatile("pause");
#endif
    }
    /* Every publisher (issue/grant) owns its wakeup. Waiting must not
     * need a redundant grant notification to make async work progress. */
    /* Publish the awaited sequence (lowest wins) so the worker signals
     * once, when it is reached, instead of after every tick. */
    {
        uint64_t cur = w_load(&w->wait_target);
        while ((cur == 0 || seq < cur) &&
               !__atomic_compare_exchange_n(&w->wait_target, &cur, seq,
                                            0, __ATOMIC_RELEASE,
                                            __ATOMIC_RELAXED)) {
        }
    }
    pthread_mutex_lock(&w->mu);
    __atomic_add_fetch(&w->waiters, 1u, __ATOMIC_ACQ_REL);
    /* Monotonic timed backstop only. Catch-up rechecks/broadcasts under
     * this same mutex, closing registration races when issued work ends.
     * Always recheck done after a wake, including spurious wakes. */
    while (w_load(&w->done) < seq && !w->failed &&
           !__atomic_load_n(&w->stop, __ATOMIC_ACQUIRE)) {
        if (observation) ++observation->condition_waits;
        wait_with_backstop(&w->cv_done, &w->mu);
    }
    if (__atomic_sub_fetch(&w->waiters, 1u, __ATOMIC_ACQ_REL) == 0)
        w_store(&w->wait_target, 0);
    rc = (w_load(&w->done) >= seq && !w->failed) ? 0 : -1;
    pthread_mutex_unlock(&w->mu);
    return rc;
}

int dsp_domain_worker_wait(DspDomainWorker *w, uint64_t seq)
{
    return worker_wait(w, seq, NULL);
}

int dsp_domain_worker_wait_observed(DspDomainWorker *w, uint64_t seq,
                                    DspDomainWaitObservation *observation)
{
    return worker_wait(w, seq, observation);
}

int dsp_domain_worker_grant(DspDomainWorker *w)
{
    uint64_t want;
    if (!w) return -1;
    if (pthread_equal(pthread_self(), w->th)) return -1;
    want = w_load(&w->done) + 1u;
    w_store(&w->target, want);
    worker_kick(w);
    return dsp_domain_worker_wait(w, want);
}

int dsp_domain_worker_grant_observed(DspDomainWorker *w,
                                     DspDomainWaitObservation *observation)
{
    uint64_t want;
    if (observation) *observation = (DspDomainWaitObservation){0};
    if (!w) return -1;
    if (pthread_equal(pthread_self(), w->th)) return -1;
    want = w_load(&w->done) + 1u;
    w_store(&w->target, want);
    worker_kick(w);
    return dsp_domain_worker_wait_observed(w, want, observation);
}

int dsp_domain_worker_failed(const DspDomainWorker *w)
{
    return (!w || w->failed) ? 1 : 0;
}

void dsp_domain_worker_destroy(DspDomainWorker *w)
{
    if (!w) return;
    __atomic_store_n(&w->stop, 1, __ATOMIC_RELEASE);
    worker_kick(w);
    pthread_join(w->th, NULL);
    pthread_cond_destroy(&w->cv_done);
    pthread_cond_destroy(&w->cv_grant);
    pthread_mutex_destroy(&w->mu);
    free(w);
}

#else  /* __EMSCRIPTEN__: no worker; execution stays inline */

DspDomainWorker *dsp_domain_worker_create(DspDomainWorkFn fn, void *opaque)
{
    (void)fn; (void)opaque;
    return NULL;
}
DspDomainWorker *dsp_domain_worker_create_for_events(DspDomainWorkFn fn, void *opaque)
{
    return dsp_domain_worker_create(fn, opaque);
}
int dsp_domain_worker_grant(DspDomainWorker *w) { (void)w; return -1; }
void dsp_domain_worker_issue(DspDomainWorker *w, uint64_t target) { (void)w; (void)target; }
int dsp_domain_worker_run_unpublished(DspDomainWorker *w, uint64_t seq)
{
    (void)w;
    (void)seq;
    return 0;
}
int dsp_domain_worker_claim_issuer(DspDomainWorker *w, uint64_t seq)
{
    (void)w; (void)seq;
    return 0;
}
void dsp_domain_worker_end_issuer(DspDomainWorker *w, uint64_t seq)
{
    (void)w; (void)seq;
}
int dsp_domain_worker_wait(DspDomainWorker *w, uint64_t seq) { (void)w; (void)seq; return -1; }
int dsp_domain_worker_wait_observed(DspDomainWorker *w, uint64_t seq,
                                    DspDomainWaitObservation *observation)
{
    if (observation) *observation = (DspDomainWaitObservation){ .target = seq };
    return dsp_domain_worker_wait(w, seq);
}
int dsp_domain_worker_grant_observed(DspDomainWorker *w,
                                     DspDomainWaitObservation *observation)
{
    if (observation) *observation = (DspDomainWaitObservation){0};
    return dsp_domain_worker_grant(w);
}

int dsp_domain_worker_failed(const DspDomainWorker *w) { (void)w; return 1; }
void dsp_domain_worker_destroy(DspDomainWorker *w) { (void)w; }

#endif
