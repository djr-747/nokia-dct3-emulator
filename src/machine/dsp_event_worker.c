#include "machine/dsp_domain_worker.h"
#include "machine/dsp_transport.h"

#include <stdlib.h>

struct DspEventWorker {
    DspTransport pending;
    DspDomainWorker *thread;
    DspEventFn process;
    void *context;
    uint64_t submitted;
};

static uint64_t process_events(void *opaque, uint64_t available)
{
    DspEventWorker *worker = opaque;
    for (uint64_t count = 0; count < available; ++count) {
        DspTransportMsg event;
        /* The owner publishes each input before extending the frontier. */
        if (!dsp_transport_try_pop(&worker->pending, &event)) abort();
        worker->process(worker->context, &event);
    }
    return available;
}

DspEventWorker *dsp_event_worker_create(DspEventFn process, void *context)
{
    if (!process) return NULL;
    DspEventWorker *worker = calloc(1, sizeof *worker);
    if (!worker) return NULL;
    dsp_transport_init(&worker->pending);
    worker->process = process;
    worker->context = context;
#if !defined(__EMSCRIPTEN__) || defined(__EMSCRIPTEN_PTHREADS__)
    worker->thread = dsp_domain_worker_create_for_events(process_events, worker);
    if (!worker->thread) {
        free(worker);
        return NULL;
    }
#endif
    return worker;
}

uint64_t dsp_event_worker_try_submit(DspEventWorker *worker, const DspTransportMsg *event)
{
    if (!worker || worker->submitted == UINT64_MAX ||
        !dsp_transport_try_push(&worker->pending, event)) return 0;
    ++worker->submitted;
    if (worker->thread)
        dsp_domain_worker_issue(worker->thread, worker->submitted);
    else
        process_events(worker, 1u);
    return worker->submitted;
}

int dsp_event_worker_wait(DspEventWorker *worker, uint64_t sequence)
{
    if (!worker || sequence > worker->submitted) return -1;
    return worker->thread ? dsp_domain_worker_wait(worker->thread, sequence) : 0;
}

void dsp_event_worker_destroy(DspEventWorker *worker)
{
    if (!worker) return;
    dsp_event_worker_wait(worker, worker->submitted);
    dsp_domain_worker_destroy(worker->thread);
    free(worker);
}
