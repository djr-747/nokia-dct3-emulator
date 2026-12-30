#ifndef DCT3_DSP_DOMAIN_H
#define DCT3_DSP_DOMAIN_H

/* T1 (threaded DSP/BTS plan): the one DSP/radio/BTS domain engine handle.
 *
 * The domain owns, on its execution side: the C54x core and bridge, the
 * handset COBBA/RF state the DSP drives, the BTS and the normal network
 * peer. Today the engine runs inline on the caller thread; T3 adds a
 * threaded adapter behind this same handle. The scheduler must not call
 * backend tick entry points directly — it issues one reference grant
 * through here, so the inline/threaded choice lives at exactly one seam.
 *
 * A DspDomain is a handle, not state: all mutable domain state stays in
 * its current owners (Dct3Machine sub-objects, bridge context) until T2
 * makes it instance-owned. Constructing one is free and side-effectless.
 */

#include <stdbool.h>
#include <stdint.h>
#include "machine/dsp_sync_observer.h"

struct Dct3Machine;

typedef struct DspDomain {
    struct Dct3Machine *mach;   /* composition root (state owner) */
    void *backend_ctx;          /* native backend instance context */
} DspDomain;

void dsp_domain_init(DspDomain *dom, struct Dct3Machine *mach,
                     void *backend_ctx);

/* The pure inline tick body: exactly the pre-extraction scheduler
 * behaviour (build the narrow tick-services view, advance the pump
 * counter, run one native tick). Ordering is contractual — see
 *. The threaded worker runs
 * this same body on its own thread; there is no second implementation. */
void dsp_domain_tick_inline(DspDomain *dom);

/* One reference grant through the selected adapter (DSP54_EXEC,
 * T0-frozen): inline runs the body on the caller thread; threaded
 * issues an exact rendezvous grant to the machine's domain worker.
 * Default is inline, permanently available as the reference. */
void dsp_domain_tick(DspDomain *dom);

/* Effective DSP54_EXEC mode, read once: 0 inline, 1 threaded,
 * -1 unknown value. The shell validates with this before the first
 * step (fail-before-start, T0) so no frontend env parsing is needed. */
int dsp_domain_exec_mode(void);

/* DSP54_THREAD_SCHED, read once: 0 exact, 1 parallel-requested.
 * Parallel currently resolves to exact grants (no window class is
 * proven yet); this records the request so the effective policy has
 * one source of truth. */
int dsp_domain_sched_mode(void);

/* Diagnostic joins. On the issuer, count all submitted DSP grants.
 * On the executor, identify the MCU instruction that issued this grant.
 * Neither observer may sample the other thread's live step counter. */
uint64_t dsp_domain_issued_step(const struct Dct3Machine *mach);
uint64_t dsp_domain_grant_mcu_step(const struct Dct3Machine *mach);

/* Completed domain frontier (dsp_steps) for a threaded machine, or 0
 * when no worker exists. Domain state is committed up to this value. */
uint64_t dsp_domain_frontier(struct Dct3Machine *mach);
/* Causal horizon in emulated time: every worker event stamped at or
 * before the returned value is guaranteed queued and visible to the
 * owner. Events stamped after it may still be in flight, so passing
 * that guest time without a sync is a bounded-late region that needs
 * a per-class proof (T5d design), never timing evidence. Inline mode
 * returns the owner's current emulated time. */
uint64_t dsp_domain_causal_horizon(struct Dct3Machine *mach);

/* Sample the MCU interrupt inputs after admitting any due DSP edge
 * that could change the exception selected at this boundary. */
void dsp_domain_preempt_poll(struct Dct3Machine *mach, int allow_fiq, int allow_irq,
                            int *fiq, int *irq);

/* Split a native C54x wait-loop grant around the handset serving-state sample,
 * matching the ordinary tick and interrupt order. A false issue result has
 * already run the ordinary tick and requires dsp_domain_preempt_poll. A
 * true result requires dsp_domain_wait_poll on the same instruction. */
bool dsp_domain_wait_issue(struct Dct3Machine *mach, bool allow_fiq);
bool dsp_domain_wait_poll(struct Dct3Machine *mach, int *fiq, int *irq);
/* Record original instruction stamps within an existing quiet window
 * while the MCU issuer owns the DSP. Increasing offsets describe one
 * iteration, with the last offset its period. Return the number of
 * admitted iterations. Zero leaves the DSP grant state untouched. */
unsigned dsp_domain_wait_quiet_span(struct Dct3Machine *mach, bool allow_fiq, bool allow_irq,
                                    const uint8_t *offsets, unsigned count, unsigned limit);

/* T7a live execution-mode transfer. Records a frontend request for a
 * native-composition machine; this does not itself move execution.
 * dsp_domain_tick applies the request before a tick at the next common
 * boundary, joining the old worker (when switching off) or creating
 * the new one (when switching on), so exactly one executor is active.
 * Call only when no domain grant is in flight. Returns 1 when the
 * request was recorded, 0 for an unsupported machine/build. */
int dsp_domain_request_threaded(struct Dct3Machine *mach, int enabled);

/* Active ownership after any applied transfer (not a pending request),
 * and whether a recorded request is still waiting for a boundary. */
int dsp_domain_threaded(struct Dct3Machine *mach);
int dsp_domain_request_pending(struct Dct3Machine *mach);

/* T6 codec PCM producer split. In threaded mode the DSP worker is the
 * only producer of raw codec samples; it publishes them (with their
 * emulated timestamp and rate) into a domain-owned SPSC. The main
 * thread drains the queue after each grant and invokes the registered
 * consumer, which owns buzzer mixing and frontend sink delivery.
 * Inline execution never queues: publish returns 0 and the caller
 * keeps its direct path. */
typedef void (*DspDomainCodecPcmFn)(void *opaque,
                                    struct Dct3Machine *mach,
                                    uint64_t sample_cycle,
                                    uint32_t sample_rate_hz,
                                    int16_t sample);
void dsp_domain_set_codec_pcm_consumer(struct Dct3Machine *mach,
                                       DspDomainCodecPcmFn fn,
                                       void *opaque);
/* Returns 1 when queued for the main-thread consumer, 0 when the
 * caller should use its direct (inline) path, -1 on queue overflow
 * (the next grant boundary halts rather than dropping a sample). */
/* Native host playback receives raw samples and an exclusive DSP-time
 * frontier. Bind on an owner boundary before the next grant. */
typedef void (*DspDomainPlaybackSampleFn)(uint64_t cycle, uint32_t rate,
                                          int16_t sample);
typedef void (*DspDomainPlaybackCommitFn)(uint64_t cycle);
int dsp_domain_set_codec_playback(struct Dct3Machine *mach,
                                  DspDomainPlaybackSampleFn publish,
                                  DspDomainPlaybackCommitFn commit);
int dsp_domain_publish_codec_frame(struct Dct3Machine *mach,
                                   uint64_t cycle, uint32_t rate, int16_t sample);
int dsp_domain_publish_codec_pcm(struct Dct3Machine *mach,
                                 uint64_t sample_cycle,
                                 uint32_t sample_rate_hz,
                                 int16_t sample);

/* T5d-1 input deferral. In threaded mode, a funnel-3 publication
 * write (first class: the DSPIF doorbell strobe) is queued with its
 * emulated timestamp and applied by the worker at the start of the
 * next tick, in order, through the registered replay callback (the
 * backend's own handler). Returns 1 when queued (caller skips its
 * direct effect), 0 when the caller should apply directly (inline,
 * no replay registered, or a replay already in progress). */
typedef void (*DspDomainInputReplayFn)(void *opaque, uint32_t addr,
                                       int size, uint32_t value);
void dsp_domain_set_input_replay(struct Dct3Machine *mach,
                                 DspDomainInputReplayFn fn,
                                 void *opaque);
int dsp_domain_defer_input(struct Dct3Machine *mach, uint32_t addr,
                           int size, uint32_t value);

/* Queue an MCU-owned cold upload store after the currently issued
 * DSP grant. Returns zero for unsupported access or full queue so the
 * bus takes its synchronous path. */
int dsp_domain_try_queue_upload(struct Dct3Machine *mach, void *backend,
                                uint32_t address, int size, uint32_t value);

/* Read an already published payload with no pending interrupt visibility
 * dependency. All other accesses keep the normal bus join. */
int dsp_domain_read_owned_hpi(struct Dct3Machine *mach, void *backend,
                             uint32_t address, int size, int interrupts_blocked,
                             uint32_t *out);

/* F4b domain service hook. A registered service runs once per domain
 * tick at the admission point — after deferred inputs are applied,
 * before the native tick — on whichever thread executes the tick
 * (the worker in threaded mode, the owner inline), with the tick's
 * captured emulated time and pre-increment step count. This is the
 * ownership point for functional peer/protocol/media consumption:
 * services registered here must be domain-state-only (no host UI, no
 * owner-thread state) and must not block. Registration is
 * lifecycle-time; passing NULL clears the service. */
typedef bool (*DspDomainQuietServiceFn)(void *opaque, uint64_t through);
typedef void (*DspDomainServiceFn)(void *opaque,
                                   struct Dct3Machine *mach,
                                   uint64_t rtc_mono,
                                   uint64_t dsp_steps);
void dsp_domain_set_service(struct Dct3Machine *mach,
                            DspDomainServiceFn fn,
                            void *opaque);

/* Optional promises from the bound tick service. The service owns ready and
 * external changes to it require materialization. offer certifies that there
 * is no service work through the proposed clock, and still_quiet checks new
 * inputs. Changing the service binding clears these promises. */
int dsp_domain_set_quiet_service(struct Dct3Machine *mach, DspDomainServiceFn service,
                                 const bool *ready,
                                 DspDomainQuietServiceFn offer,
                                 DspDomainQuietServiceFn still_quiet);
/* Resolve a deferred issuer-owned prefix before changing an external input.
 * Cross-thread observations still use the ordinary domain sync boundary. */
void dsp_domain_materialize(struct Dct3Machine *mach);
/* Park the old execution timeline before replacing guest state. The next
 * grant starts a fresh worker generation with the restored clocks. */
int dsp_domain_prepare_restore(struct Dct3Machine *mach, uint64_t restored_rtc);

/* Executing-thread completion service: after the native tick, before its
 * causal horizon/frontier are published. Receives captured time and the
 * completed step count. Same domain-only/nonblocking contract as above.
 * Owner-thread registration joins outstanding work first; NULL clears it.
 * Returns 0 if the native domain cannot register the service. */
int dsp_domain_set_after_tick_service(struct Dct3Machine *mach,
                                      DspDomainServiceFn fn, void *opaque);

/* T5d-2: wait for all issued windowed ticks to complete and drain
 * their edges/PCM. Lifecycle boundaries (snapshot, warm reset,
 * shutdown) call this before touching domain state. Returns 0 when
 * synchronized (including when no worker exists), -1 on failure. */
int dsp_domain_sync(struct Dct3Machine *mach);

/* Issuer only. Make an existing partial batch runnable before a host wait.
 * This neither issues another tick nor joins the worker. */
void dsp_domain_publish_issued(struct Dct3Machine *mach);
/* Opt-in main-owner coordination observer. Registration joins prior work.
 * The callback runs synchronously on the waiting owner and must not re-enter
 * the domain. Diagnostic overhead requires disabled runs for speed scoring. */
int dsp_domain_set_sync_observer(struct Dct3Machine *mach,
                                  DspSyncObserverFn observer, void *opaque);
int dsp_domain_sync_reason(struct Dct3Machine *mach, DspSyncReason reason);
int dsp_domain_sync_access(struct Dct3Machine *mach, DspSyncReason reason,
                           uint32_t address, unsigned size);


/* Stop and join the machine's threaded runtime if one exists (warm
 * reboot before machine_init memsets the machine, teardown). The next
 * threaded grant recreates it lazily. No-op when inline. */
void dsp_domain_detach(struct Dct3Machine *mach);

#endif
