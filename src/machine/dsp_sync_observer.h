#ifndef DCT3_DSP_SYNC_OBSERVER_H
#define DCT3_DSP_SYNC_OBSERVER_H
#include <stdint.h>
#include "machine/dsp_domain_worker.h"

typedef enum DspSyncReason {
    DSP_SYNC_UNCLASSIFIED,
    DSP_SYNC_BUS_READ,
    DSP_SYNC_BUS_WRITE,
    DSP_SYNC_WINDOW_LIMIT,
    DSP_SYNC_EXACT_MODE,
    DSP_SYNC_OBSERVER_EXACT,
    DSP_SYNC_UNSAFE_MEMORY,
    DSP_SYNC_PCM_INPUT,
    DSP_SYNC_LEGACY_SERVICE,
    DSP_SYNC_GUI_PRESENTATION,
    DSP_SYNC_MONITOR_ATTACH,
    DSP_SYNC_SNAPSHOT,
    DSP_SYNC_WARM_RESET,
    DSP_SYNC_SHUTDOWN,
    DSP_SYNC_EXECUTION_TRANSFER,
    DSP_SYNC_BACKEND_REBIND,
    DSP_SYNC_SERVICE_CONFIGURATION,
    DSP_SYNC_INTERRUPT_POLL,
    DSP_SYNC_REASON_COUNT
} DspSyncReason;

/* One main-owner wait observation. Queue publication and event admission
 * happen as before; this value describes the existing coordination only. */
typedef struct DspSyncEvent {
    DspSyncReason reason;
    uint64_t epoch, issued, wait_ns;
    DspDomainWaitObservation wait;
    uint32_t address;
    unsigned access_size;
    int has_access, had_worker, result;
} DspSyncEvent;
typedef void (*DspSyncObserverFn)(void *opaque, const DspSyncEvent *event);

/* Internal observation transport; callers retain the ordinary wait path while
 * disabled. This helper adds no grant, publication or scheduling decision. */
int dsp_sync_observe_wait(DspDomainWorker *worker, uint64_t target, int grant,
                           DspSyncEvent *event, DspSyncObserverFn observer,
                           void *opaque);

#endif
