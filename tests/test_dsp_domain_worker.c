/* T3 exact-grant worker contract tests: each grant runs exactly one
 * tick, on the worker thread, in order; lifecycle is repeatable. */
#include "machine/dsp_domain_worker.h"

#include <assert.h>
#include <stdio.h>
#include "test_dsp_sync_stats.h"

#ifndef __EMSCRIPTEN__
#include <pthread.h>
#include <time.h>
#include <string.h>

typedef struct TickLog {
    unsigned count;
    pthread_t last_thread;
    unsigned order[64];
} TickLog;

static uint64_t counting_tick(void *opaque, uint64_t available)
{
    TickLog *log = opaque;
    unsigned n;
    (void)available;
    log->last_thread = pthread_self();
    /* Atomic pair with the test thread's loads: the windowed test reads
     * count after waiting only for a prefix, while later ticks land. */
    n = __atomic_load_n(&log->count, __ATOMIC_RELAXED);
    if (n < 64) log->order[n] = n;
    __atomic_store_n(&log->count, n + 1, __ATOMIC_RELEASE);
    return 1;
}

/* Batch consumer: drains everything offered, in order. */
static uint64_t batch_tick(void *opaque, uint64_t available)
{
    TickLog *log = opaque;
    uint64_t i;
    for (i = 0; i < available; ++i)
        counting_tick(opaque, 1);
    return available;
}

static unsigned tick_count(const TickLog *log)
{
    return __atomic_load_n(&log->count, __ATOMIC_ACQUIRE);
}

static void test_grants_exact(void)
{
    TickLog log = {0};
    pthread_t main_thread = pthread_self();
    DspDomainWorker *w = dsp_domain_worker_create(counting_tick, &log);
    assert(w != NULL);
    for (unsigned i = 0; i < 64; ++i)
        assert(dsp_domain_worker_grant(w) == 0);
    assert(tick_count(&log) == 64);
    for (unsigned i = 0; i < 64; ++i)
        assert(log.order[i] == i);
    assert(!pthread_equal(log.last_thread, main_thread));
    assert(dsp_domain_worker_failed(w) == 0);
    dsp_domain_worker_destroy(w);
}

static void test_windowed_issue(void)
{
    TickLog log = {0};
    DspDomainWorker *w = dsp_domain_worker_create(counting_tick, &log);
    assert(w != NULL);
    dsp_domain_worker_issue(w, 50);
    assert(dsp_domain_worker_wait(w, 25) == 0);
    /* At least the waited prefix is complete, in order. */
    assert(tick_count(&log) >= 25);
    for (unsigned i = 0; i < 25; ++i)
        assert(log.order[i] == i);
    assert(dsp_domain_worker_wait(w, 50) == 0);
    assert(tick_count(&log) == 50);
    for (unsigned i = 0; i < 50; ++i)
        assert(log.order[i] == i);
    dsp_domain_worker_destroy(w);
}

static void test_async_issue_without_wait(void)
{
    TickLog log = {0};
    struct timespec pause = {0, 1000000L};
    DspDomainWorker *w = dsp_domain_worker_create(counting_tick, &log);
    assert(w != NULL);
    /* An unaligned async target must progress independently of the wait
     * API's own wakeup. The generous bound checks liveness, not speed. */
    nanosleep(&pause, NULL);
    dsp_domain_worker_issue(w, 17);
    for (unsigned i = 0; i < 2000 && tick_count(&log) < 17; ++i)
        nanosleep(&pause, NULL);
    assert(tick_count(&log) == 17);
    for (unsigned i = 0; i < 17; ++i) assert(log.order[i] == i);
    /* Exercise repeated park/issue races, including targets on either
     * side of the old numeric batch boundary, still without wait(). */
    for (unsigned n = 18; n <= 64; ++n) {
        dsp_domain_worker_issue(w, n);
        for (unsigned i = 0; i < 2000 && tick_count(&log) < n; ++i)
            nanosleep(&pause, NULL);
        assert(tick_count(&log) == n);
        assert(log.order[n - 1] == n - 1);
    }
    dsp_domain_worker_destroy(w);
}

typedef struct ReentrantWaitProbe {
    DspDomainWorker *worker;
    int wait_result, grant_result;
    DspDomainWaitObservation wait, grant;
} ReentrantWaitProbe;

static uint64_t reentrant_wait_tick(void *opaque, uint64_t available)
{
    ReentrantWaitProbe *p = opaque;
    (void)available;
    memset(&p->wait, 0xA5, sizeof p->wait);
    memset(&p->grant, 0xA5, sizeof p->grant);
    p->wait_result = dsp_domain_worker_wait_observed(p->worker, 1u, &p->wait);
    p->grant_result = dsp_domain_worker_grant_observed(p->worker, &p->grant);
    return 1;
}

static void test_reentrant_observation(void)
{
    ReentrantWaitProbe p = {0};
    p.worker = dsp_domain_worker_create(reentrant_wait_tick, &p);
    assert(p.worker);
    assert(dsp_domain_worker_grant(p.worker) == 0);
    assert(p.wait_result == -1 && p.grant_result == -1);
    assert(p.wait.target == 1u && !p.wait.ready_at_entry && !p.wait.spin_polls && !p.wait.condition_waits);
    assert(!p.grant.target && !p.grant.ready_at_entry && !p.grant.spin_polls && !p.grant.condition_waits);
    dsp_domain_worker_destroy(p.worker);
}

static void test_wait_observation(void)
{
    TickLog log = {0};
    DspDomainWaitObservation observed;
    DspDomainWorker *w = dsp_domain_worker_create(counting_tick, &log);
    assert(w);
    memset(&observed, 0xA5, sizeof observed);
    assert(dsp_domain_worker_wait_observed(w, 0u, &observed) == 0);
    assert(observed.target == 0u && observed.completed_at_entry == 0u);
    assert(observed.ready_at_entry && !observed.spin_polls && !observed.condition_waits);
    for (unsigned i = 1; i <= 20; ++i) {
        assert(dsp_domain_worker_grant_observed(w, &observed) == 0);
        assert(observed.target == i && observed.completed_at_entry <= i);
        assert(observed.spin_polls <= 128u);
        assert(tick_count(&log) == i);
        if (observed.ready_at_entry) {
            assert(observed.completed_at_entry >= observed.target);
            assert(!observed.spin_polls && !observed.condition_waits);
        } else assert(observed.completed_at_entry < observed.target);
    }
    dsp_domain_worker_issue(w, 50u);
    assert(dsp_domain_worker_wait_observed(w, 33u, &observed) == 0);
    assert(observed.target == 33u && tick_count(&log) >= 33u);
    assert(dsp_domain_worker_wait(w, 50u) == 0);
    assert(dsp_domain_worker_wait_observed(w, 25u, &observed) == 0);
    assert(observed.ready_at_entry && observed.completed_at_entry == 50u);
    assert(!observed.spin_polls && !observed.condition_waits);
    assert(dsp_domain_worker_grant_observed(w, NULL) == 0);
    assert(tick_count(&log) == 51u);
    dsp_domain_worker_destroy(w);
    memset(&observed, 0xA5, sizeof observed);
    assert(dsp_domain_worker_wait_observed(NULL, 12u, &observed) == -1);
    assert(observed.target == 12u && !observed.ready_at_entry);
    assert(!observed.completed_at_entry && !observed.spin_polls && !observed.condition_waits);
    puts("dsp sync wait observation: exact, prefix, ready, reset, NULL PASS");
}

static void test_repeated_lifecycle(void)
{
    for (unsigned cycle = 0; cycle < 50; ++cycle) {
        TickLog log = {0};
        DspDomainWorker *w = dsp_domain_worker_create(counting_tick, &log);
        assert(w != NULL);
        for (unsigned i = 0; i < 20; ++i)
            assert(dsp_domain_worker_grant(w) == 0);
        assert(tick_count(&log) == 20);
        dsp_domain_worker_destroy(w);
    }
    dsp_domain_worker_destroy(NULL);   /* safe no-op */
}

static uint64_t delayed_tick(void *opaque, uint64_t available)
{
    struct timespec delay = {0, 2000000L};
    (void)available;
    nanosleep(&delay, NULL);
    return counting_tick(opaque, 1);
}

static void test_delayed_completion(void)
{
    TickLog log = {0};
    DspDomainWorker *w = dsp_domain_worker_create(delayed_tick, &log);
    assert(w != NULL);
    /* No batch kick at target 3. wait() must wake a parked worker,
     * survive ticks longer than its spin budget, and await the whole
     * dependency rather than returning after its bounded spin. */
    dsp_domain_worker_issue(w, 3);
    assert(dsp_domain_worker_wait(w, 3) == 0);
    assert(tick_count(&log) == 3);
    for (unsigned i = 0; i < 3; ++i) assert(log.order[i] == i);
    dsp_domain_worker_destroy(w);
}

/* ATD3: a batch consumer drains offered grants in order, and waits
 * for intermediate sequences observe the published prefix. */
static void test_batch_consumer(void)
{
    TickLog log = {0};
    DspDomainWorker *w = dsp_domain_worker_create(batch_tick, &log);
    assert(w != NULL);
    dsp_domain_worker_issue(w, 50u);
    assert(dsp_domain_worker_wait(w, 25u) == 0);
    assert(tick_count(&log) >= 25u);
    assert(dsp_domain_worker_wait(w, 50u) == 0);
    assert(tick_count(&log) == 50u);
    for (unsigned i = 0; i < 50; ++i) assert(log.order[i] == i);
    assert(dsp_domain_worker_grant(w) == 0);
    assert(tick_count(&log) == 51u);
    dsp_domain_worker_destroy(w);
    puts("dsp domain worker: batch consumer drains in order PASS");
}
#endif

int main(void)
{
#ifndef __EMSCRIPTEN__
    test_grants_exact();
    test_windowed_issue();
    test_async_issue_without_wait();
    test_repeated_lifecycle();
    test_delayed_completion();
    test_batch_consumer();
    test_wait_observation();
    test_reentrant_observation();
#endif
    test_sync_stats();
    puts("dsp_domain_worker: exact grants on worker thread PASS");
    return 0;
}
