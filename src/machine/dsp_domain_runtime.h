#ifndef DCT3_DSP_DOMAIN_RUNTIME_H
#define DCT3_DSP_DOMAIN_RUNTIME_H

#include "machine/dsp_domain.h"
#include "machine/dsp_domain_worker.h"
#include "machine/dsp_transport.h"

/* Per-machine threaded runtime. Heap-owned; the machine holds only an
 * opaque pointer (Dct3Machine.domain_rt) that snapshots never copy and
 * warm-reboot/teardown detach explicitly. */
typedef struct DspDomainRun {
    struct Dct3Machine *mach;
    void *ctx;                 /* bound by main while worker is parked */
    DspDomainWorker *worker;
    /* Generation-stable bindings, read by both threads. Keep them
     * away from the issuer's and executor's per-tick writes below. */
    uint64_t *grant_rtc;
    uint64_t frontier_base;
    /* T7a: active and requested execution ownership. A frontend request
     * only records requested_threaded; dsp_domain_tick applies it at the
     * next common boundary, before that tick executes, so exactly one
     * executor owns the domain at any time. */
    int threaded;
    int requested_threaded;
    int request_pending;
    /* Shared read-only during a run of parallel grants. Keep clear of
     * both the issuer writes and the executor's services_base.clock. */
    int services_valid;
    /* T5b: worker->main timestamped IRQ/FIQ edges. The worker never
     * mutates Mad2 interrupt state directly; main applies the edges
     * at grant completion, the same admission point as inline. */
    DspTransport to_main;
    int edge_overflow;
    /* T6: worker-owned codec PCM SPSC. The DSP worker is the only
     * producer; the main thread is the only consumer and drains after
     * each exact grant. This replaces the threaded path's previous
     * direct write into the frontend's unified PCM ring, whose other
     * producer is the main thread's buzzer renderer. */
    uint64_t *codec_cycles;
    uint32_t *codec_rates;
    int16_t *codec_samples;
    uint64_t codec_head;
    uint64_t codec_tail;
    int codec_overflow;
    DspDomainCodecPcmFn codec_consumer;
    void *codec_consumer_opaque;
    /* T5d-1: main->worker deferred publication writes (first class:
     * DSPIF doorbell strobes), applied by the worker at tick start
     * through the backend-registered replay callback. */
    DspTransport to_worker;
    /* Payload writes belong to an exact boundary between two grants.
     * The worker consumes them normally. Main can consume the last
     * boundary only once it has parked the worker. */
    DspTransport *upload_writes;
    DspDomainInputReplayFn input_replay;
    void *input_replay_opaque;
    /* F4b: functional peer/protocol/media service, invoked at the
     * tick admission point on the executing thread. */
    DspDomainServiceFn service;
    void *service_opaque;
    int applying_inputs;
    int input_overflow;
    /* Main updates the issue sequence every instruction. Do not share its
     * line with worker input/control writes or generation-stable services,
     * even when the allocation base is not cache-line aligned. */
    unsigned char control_issuer_guard[64];
    /* T5d-2: ticks issued by main in parallel mode (main-owned), and
     * the dsp_steps value when the current worker generation started.
     * Both lag accounting and worker targets are generation-relative;
     * dsp_domain_frontier() stays in global dsp_steps. */
    uint64_t issued;
    /* Highest published sequence, or the issuer's completed sequence
     * while it owns the parked worker. Waits and handoffs reconcile it. */
    uint64_t issue_published;
    uint64_t quiet_retry_at;
    /* F1: emulated time captured when each tick was issued, one slot
     * per issued sequence (ring; outstanding issues are capped below
     * the ring size, so a pending tick's stamp is never overwritten).
     * The worker executes with this immutable timeline instead of
     * reading the live owner clock, which main keeps advancing.
     * exec_seq and the service clock belong to the current executor. */
    /* Separate main-owned issue accounting from worker-private tick
     * state even when calloc's base is not cache-line aligned. */
    /* One unpublished grant can stay with the issuer until an early
     * dependency consumes it or a handoff writes its stamp to the ring. */
    uint64_t issuer_stamp;
    int issuer_owns;
    int issuer_enabled;
    /* Last certified grant (with its stamp also retained in grant_rtc),
     * and exclusive service/hardware bound. Only the retained issuer
     * accesses these fields; the completed frontiers stay at the last tick. */
    uint64_t quiet_seq;
    uint64_t quiet_until;
    const bool *quiet_ready;
    DspDomainQuietServiceFn quiet_offer;
    DspDomainQuietServiceFn still_quiet;
    uint64_t exec_seq;
    unsigned char executor_padding[64];
    /* Causal horizon: guest stamp of the last completed tick,
     * release-published before the step frontier. Every worker event
     * stamped <= horizon is guaranteed queued and visible to the
     * owner; events after it may still be in flight. Barrier
     * narrowing (F3) must consult this, never timing evidence. */
    uint64_t frontier_rtc;
    /* Completed dsp_steps, published with the horizon after a tick.
     * Only this progress group needs per-tick cross-thread traffic. */
    uint64_t frontier;
    /* F2: lifecycle identity of the current worker generation.
     * Bumped every time a worker is created; queued edges/inputs carry
     * the epoch of the generation that produced/received them, and
     * consumers reject messages from a dead generation instead of
     * admitting stale interrupts or writes into the new one. */
    uint64_t epoch;
    /* Bindings are composed while parked. Only the executor updates clock
     * at admission, with the captured stamp and pre-increment step count. */
    unsigned char services_padding[64];
    DspTickServices services_base;
    /* Lifecycle-bound completion owner; append without moving hot fields. */
    DspDomainServiceFn after_tick_service;
    void *after_tick_opaque;
    DspSyncObserverFn sync_observer;
    void *sync_observer_opaque;
    DspDomainPlaybackSampleFn codec_playback_publish;
    DspDomainPlaybackCommitFn codec_playback_commit;
    uint64_t codec_playback_frontier;
    /* Paired origins, immutable while parallel grants are outstanding. */
    uint64_t first_mcu_step;
    uint64_t first_grant;
} DspDomainRun;

#endif
