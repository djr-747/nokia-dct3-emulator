#ifndef DCT3_REGISTRATION_BTS_TRACE_H
#define DCT3_REGISTRATION_BTS_TRACE_H

#include <stdint.h>

#include "harness/provenance/registration_bts_observer.h"

/* A typed composition-layer edge.  This is lifecycle telemetry, not a
 * registration verdict: consumers must join it with current handset truth. */
typedef struct RegistrationBtsTraceDelta {
    uint64_t sequence;
    GsmBtsRegistrationStage stage;
    GsmBtsRegistrationBarrier barrier;
    uint32_t source_epoch;
    uint32_t assignment_epoch;
    uint32_t cell_epoch;
    uint64_t source_token;
    uint64_t assignment_token;
    uint64_t stage_token;
} RegistrationBtsTraceDelta;

typedef void (*RegistrationBtsTraceSink)(
    const RegistrationBtsTraceDelta *delta, void *ctx);

typedef struct RegistrationBtsTrace {
    GsmBtsRegistrationObserver observer;
    RegistrationBtsTraceSink sink;
    void *sink_ctx;
    uint64_t next_sequence;
    RegistrationBtsTraceDelta last_delta;
    uint8_t have_last;
} RegistrationBtsTrace;

void registration_bts_trace_init(RegistrationBtsTrace *trace,
                                 RegistrationBtsTraceSink sink,
                                 void *sink_ctx);

/* Restore the terminal baseline without emitting new protocol edges. */
int registration_bts_trace_restore_idle(RegistrationBtsTrace *trace,
                                        const GsmBtsRegistrationLedger *ledger);

/* Consume one BTS snapshot. Returns 1 when a new delta was emitted, 0 when
 * the observer state did not advance, and -1 for a NULL trace. */
int registration_bts_trace_step(RegistrationBtsTrace *trace,
                                const GsmBtsRegistrationLedger *ledger,
                                GsmBtsRegistrationBarrier barrier);

#endif /* DCT3_REGISTRATION_BTS_TRACE_H */
