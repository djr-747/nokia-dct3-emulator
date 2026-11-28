#include "machine/dsp_sync_observer.h"
#include <time.h>

static uint64_t monotonic_ns(void)
{
    struct timespec time;
    clock_gettime(CLOCK_MONOTONIC, &time);
    return (uint64_t)time.tv_sec * 1000000000u + (uint64_t)time.tv_nsec;
}

int dsp_sync_observe_wait(DspDomainWorker *worker, uint64_t target, int grant,
                           DspSyncEvent *event, DspSyncObserverFn observer,
                           void *opaque)
{
    uint64_t start = monotonic_ns();
    event->result = grant
        ? dsp_domain_worker_grant_observed(worker, &event->wait)
        : dsp_domain_worker_wait_observed(worker, target, &event->wait);
    event->wait_ns = monotonic_ns() - start;
    observer(opaque, event);
    return event->result;
}
