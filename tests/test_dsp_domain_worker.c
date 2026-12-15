/* T3 exact-grant worker contract tests: each grant runs exactly one
 * tick, on the worker thread, in order; lifecycle is repeatable. */
#include "machine/dsp_domain_worker.h"
#include "machine/dsp_transport.h"
#include "dsp/hle/upload_verify.h"
#include "dsp/host/dsp_hpi.h"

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
    for (unsigned n = 51; n <= 64; n += 2) {
        assert(dsp_domain_worker_run_unpublished(w, n) == 1);
        assert(tick_count(&log) == n);
        assert(pthread_equal(log.last_thread, pthread_self()));
        assert(dsp_domain_worker_grant(w) == 0);
        assert(tick_count(&log) == n + 1);
        assert(!pthread_equal(log.last_thread, pthread_self()));
    }
    for (unsigned i = 0; i < 64; ++i)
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

typedef struct EventLog {
    pthread_mutex_t lock;
    pthread_cond_t changed;
    pthread_t owner;
    unsigned processed;
    int first_started;
    int release_first;
} EventLog;

static void receive_event(void *context, const DspTransportMsg *event)
{
    EventLog *log = context;
    const uint64_t sequence = (uint64_t)log->processed + 1u;
    assert(!pthread_equal(log->owner, pthread_self()));
    assert(event->kind == DSP_MSG_BUS_TRANSACTION);
    assert(event->rtc_mono == 3u * sequence);
    assert(event->epoch == (sequence <= DSP_TRANSPORT_CAP + 1u ? 1u : 2u));
    assert(event->len == 1u && event->payload[0] == (uint8_t)sequence);
    if (sequence == 1u) {
        pthread_mutex_lock(&log->lock);
        log->first_started = 1;
        pthread_cond_signal(&log->changed);
        while (!log->release_first)
            pthread_cond_wait(&log->changed, &log->lock);
        pthread_mutex_unlock(&log->lock);
    }
    ++log->processed;
}

static uint64_t submit_event(DspEventWorker *worker, uint64_t epoch, uint64_t sequence)
{
    DspTransportMsg event = {
        .epoch = epoch,
        .rtc_mono = 3u * sequence,
        .kind = DSP_MSG_BUS_TRANSACTION,
        .len = 1,
        .payload = { (uint8_t)sequence },
    };
    return dsp_event_worker_try_submit(worker, &event);
}

static void test_event_worker(void)
{
    EventLog log = {
        .lock = PTHREAD_MUTEX_INITIALIZER,
        .changed = PTHREAD_COND_INITIALIZER,
        .owner = pthread_self(),
    };
    DspEventWorker *worker = dsp_event_worker_create(receive_event, &log);
    assert(worker != NULL);
    assert(dsp_event_worker_wait(worker, 0) == 0);
    assert(dsp_event_worker_wait(worker, 1) == -1);
    assert(submit_event(worker, 1, 1) == 1);

    pthread_mutex_lock(&log.lock);
    while (!log.first_started)
        pthread_cond_wait(&log.changed, &log.lock);
    const uint64_t last = DSP_TRANSPORT_CAP + 1u;
    for (uint64_t sequence = 2; sequence <= last; ++sequence)
        assert(submit_event(worker, 1, sequence) == sequence);
    assert(submit_event(worker, 2, last + 1u) == 0);
    log.release_first = 1;
    pthread_cond_signal(&log.changed);
    pthread_mutex_unlock(&log.lock);
    assert(dsp_event_worker_wait(worker, last) == 0);
    assert(log.processed == last);

    for (uint64_t sequence = last + 1; sequence <= last + 256; ++sequence) {
        assert(submit_event(worker, 2, sequence) == sequence);
        assert(dsp_event_worker_wait(worker, sequence) == 0);
        assert(log.processed == sequence);
    }
    assert(submit_event(worker, 2, last + 257) == last + 257);
    dsp_event_worker_destroy(worker);
    assert(log.processed == last + 257);
    pthread_cond_destroy(&log.changed);
    pthread_mutex_destroy(&log.lock);
    puts("dsp event worker: FIFO effects, backpressure, wake and drain PASS");
}

static void test_hpi_receive_ownership(void)
{
    /* The published receive span wraps, but a wide bus access never does. */
    assert(dsp_hpi_ring_readable(0xe2, 2, 0x80, 100, 0xe2, 0x82));
    assert(dsp_hpi_ring_readable(0x80, 2, 0x80, 100, 0xe2, 0x82));
    assert(!dsp_hpi_ring_readable(0xe3, 2, 0x80, 100, 0xe2, 0x82));
    assert(!dsp_hpi_ring_readable(0x81, 2, 0x80, 100, 0xe2, 0x82));
    assert(!dsp_hpi_ring_readable(0x82, 1, 0x80, 100, 0xe2, 0x82));
    assert(!dsp_hpi_ring_readable(0x80, 1, 0x80, 100, 0x80, 0x80));
    assert(!dsp_hpi_ring_readable(0x80, 1, 0x80, 100, 0, 0x82));
    assert(!dsp_hpi_ring_readable(0x80, 0, 0x80, 100, 0xe2, 0x82));
}

static void test_hpi_send_ownership(void)
{
    assert(dsp_hpi_ring_writable(0, 2, 0, 82, 0, 0));
    assert(dsp_hpi_ring_writable(80, 1, 0, 82, 0, 0));
    assert(!dsp_hpi_ring_writable(80, 2, 0, 82, 0, 0));
    assert(!dsp_hpi_ring_writable(81, 1, 0, 82, 0, 0));
    assert(!dsp_hpi_ring_writable(82, 1, 0, 82, 0, 0));
    assert(dsp_hpi_ring_writable(80, 2, 0, 82, 4, 80));
    assert(dsp_hpi_ring_writable(1, 2, 0, 82, 4, 80));
    assert(!dsp_hpi_ring_writable(2, 2, 0, 82, 4, 80));
    assert(!dsp_hpi_ring_writable(4, 1, 0, 82, 4, 80));
    assert(!dsp_hpi_ring_writable(80, 1, 0, 82, 81, 80));
    assert(!dsp_hpi_ring_writable(0, 1, 0, 82, 82, 0));
    assert(!dsp_hpi_ring_writable(0, 1, 0, 82, 0, 82));
}

static void test_upload_verifier(void)
{
    assert(!dsp_crc_stream_controls_overlap(0x7a, 1));
    assert(dsp_crc_stream_controls_overlap(0x7a, 2));
    assert(dsp_crc_stream_controls_overlap(0x81, 2));
    assert(!dsp_crc_stream_controls_overlap(0x82, 1));
    uint16_t shared[DSP_HPI_WORD_COUNT] = {
        [0x7b] = 0x100, [0x7c] = 0x300, [0x7e] = 4,
        [0x7f] = 1, [0x80] = 0, [0x81] = 2,
        [0x100] = 0x2468, [0x101] = 0x1357,
        [0x300] = 0xabcd, [0x301] = 0xdef0,
    };
    DspUploadVerify verifier;
    DspUploadAck ack;
    const uint16_t trailer[2] = {0x1234, 0x4321};
    uint32_t result = 0;
    dsp_crc_stream_begin(&verifier);
    assert(!dsp_crc_stream_result(&verifier, trailer, &result) && result == 0);
    assert(!dsp_crc_stream_ack(&verifier, shared));
    assert(shared[0x80] == 0 && shared[0x7e] == 4);

    shared[0x7f] = 0;
    assert(dsp_crc_stream_prepare(&verifier, shared, &ack));
    assert(ack.instructions == 234u);
    assert(dsp_crc_stream_ack(&verifier, shared));
    assert(verifier.checksum == 0xf24c66b4u && !verifier.drained);
    assert(shared[0x7f] == 1 && shared[0x80] == 0 && shared[0x7e] == 2);

    shared[0x7c] = DSP_HPI_WORD_COUNT - 1;
    assert(!dsp_crc_stream_ack(&verifier, shared));
    assert(verifier.checksum == 0xf24c66b4u);
    assert(shared[0x80] == 0 && shared[0x7e] == 2);

    shared[0x7c] = 0x300;
    assert(dsp_crc_stream_prepare(&verifier, shared, &ack));
    assert(ack.instructions == 240u);
    assert(dsp_crc_stream_ack(&verifier, shared));
    assert(verifier.checksum == 0xe5302dc9u && verifier.drained);
    assert(shared[0x80] == 1 && shared[0x7e] == 0);
    assert(!dsp_crc_stream_ack(&verifier, shared));
    assert(dsp_crc_stream_result(&verifier, trailer, &result));
    assert(result == 0x7f528a98u && verifier.checksum == 0xe5302dc9u);
    puts("dsp upload verifier: buffer ownership, CRC and bounds PASS");
}
static void test_grouped_upload_verifier(void)
{
    /* The two grouped Loader1 revisions relocate the loop by one word. */
    static const uint16_t body[] = {
        0x6bf8, 0x0013, 0x0800, 0x7210, 0x0881, 0x7717, 0, 0xe900,
        0x771a, 0x000e, 0xf072, 0, 0x32f8, 0x0017, 0x4a0b, 0x4a0c,
        0x4a0d, 0x57f8, 0x0060, 0xf682, 0x1c93, 0x8a0d, 0x8a0c, 0x8a0b,
        0x6bf8, 0x0017, 0xffff, 0xf500, 0x56f8, 0x0060, 0xf330, 0xffff,
        0xf600, 0x4ef8, 0x0060, 0x7712, 1, 0x6bf8, 0x0010, 0xfff0,
        0xf074, 0x861f, 0x6c80, 0, 0xfc00,
    };
    for (unsigned entry = 0xfae; entry <= 0xfaf; ++entry) {
        uint16_t shared[DSP_HPI_WORD_COUNT] = {
            [0x7b] = 0x100, [0x7c] = 0x300, [0x7e] = 32,
            [0x7f] = 0, [0x80] = 0, [0x81] = 16,
        };
        uint16_t *loader = shared + (0xf00 - DSP_HPI_DATA_BASE);
        uint16_t *routine = shared + (entry - DSP_HPI_DATA_BASE);
        loader[0] = 0xf7bb;
        loader[0x1d] = loader[0x34] = loader[0x45] = 0xf074;
        loader[0x1e] = loader[0x35] = entry;
        loader[0x46] = 0xf66;
        loader[0x68] = 0x7713;
        loader[0x69] = 0xf64;
        loader[0x64] = 0x1234;
        loader[0x65] = 0x4321;
        memcpy(routine, body, sizeof body);
        routine[11] = entry + 27;
        routine[43] = entry + 5;
        for (unsigned i = 0; i < 16; ++i) {
            shared[0x100 + i] = (uint16_t)((i * 0x1a39u) ^ 0xace1u);
            shared[0x300 + i] = (uint16_t)(((i + 16) * 0x1a39u) ^ 0xace1u);
        }

        DspUploadVerify verifier;
        DspUploadAck ack;
        dsp_crc_stream_begin(&verifier);
        shared[0x81] = 15;
        assert(!dsp_crc_stream_prepare(&verifier, shared, &ack));
        assert(shared[0x7f] == 0 && shared[0x7e] == 32);
        shared[0x81] = 16;
        assert(dsp_crc_stream_prepare(&verifier, shared, &ack));
        assert(ack.checksum == 0x0bbaba20u && ack.instructions == 311u);
        dsp_crc_stream_publish(&verifier, shared, &ack);
        assert(shared[0x7f] == 1 && shared[0x80] == 0 && shared[0x7e] == 16);

        assert(dsp_crc_stream_prepare(&verifier, shared, &ack));
        assert(ack.checksum == 0x246f4458u && ack.instructions == 315u);
        dsp_crc_stream_publish(&verifier, shared, &ack);
        uint32_t final;
        const uint16_t *trailer = dsp_crc_rom6_trailer(shared);
        assert(trailer == loader + 0x64);
        assert(dsp_crc_stream_result(&verifier, trailer, &final));
        assert(final == 0x81376614u && verifier.checksum == 0x246f4458u);

        routine[11]++;
        assert(dsp_crc_rom6_trailer(shared) == loader + 0x6e);
    }
    puts("dsp upload verifier: grouped checksum, relocation and trailer PASS");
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
    test_event_worker();
    test_upload_verifier();
    test_grouped_upload_verifier();
    test_hpi_receive_ownership();
    test_hpi_send_ownership();
#endif
    test_sync_stats();
    puts("dsp_domain_worker: exact grants on worker thread PASS");
    return 0;
}
