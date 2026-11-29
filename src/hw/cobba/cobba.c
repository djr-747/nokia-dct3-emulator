// COBBA RX RF front-end sample source — see cobba.h for the architecture note.
//
// Grounding (5110 NSE-1 v5.30 A, DSP vec16 ISR live disasm 0x3238-0x3268): the DSP reads
// 32 words per frame from port 0x27 into a BK=16 circular buffer @0x80; a REAL-coefficient
// FIR (coeffs @0x21A9) runs separately over even words (-> accum A) and odd words
// (-> accum B) — the stream is interleaved I,Q,I,Q..., ONE signed 16-bit component per
// read — then SQDST power accumulation into the 32-bit cell [0xA8], log2 conversion at
// 0x48D0 (exp/norm + mantissa*1541 interpolation), level -> [0xAB], sweep accumulate
// result[ch] += [0xAB]>>2 at 0x9BD, bubble-sort 0x9DD (records = (negated ch, accum)
// pairs at [0xE14+2k]) and a post-transform 0x9EE before the d2m 0x8B post.
//
// Why a constant-envelope tone and not white noise: the per-pass measurement is close to
// a single filtered-sample magnitude, so white noise hands every channel one draw from an
// exponential distribution — measured floor spread was +-6000 accum units, drowning a
// 50 dB programmed gradient. A GMSK carrier is constant-envelope (rotating phase, fixed
// magnitude); |FIR(tone)|^2 is constant -> zero measurement variance, exact monotone
// levels. The phase restarts on every tune so each pass over a channel is identical
// (the same determinism the rom4 HLE applies to its serving-RSSI pattern).
//
// Native co-sim enables the RF source and immutable BTS timeline by default.
// Explicit DSP54_RFMODEL=0 or DSP54_RF_BTS=0 remains an A/B escape hatch.
// Useful controls (native co-sim only):
//   DSP54_RF_CELLS=arfcn:dbm,...   cells on the air (default follows the installed
//                                  lab carrier at -60 — "1:-60" on legacy carriers)
//   DSP54_RF_NOISE=<dbm>           explicit deterministic noise impairment (default off)
//   DSP54_RF_FS=<dbm>              dBm mapping to full-scale amplitude (calibration)
//   DSP54_RF_AMP=<0..32767>        raw amplitude override, ALL channels (calibration)
//   DSP54_RF_TONE=<0..15>          phase step in 1/16 turns per complex sample
//                                  (default 1; -1 = white-noise source for A/B)
//   DSP54_RFLOG=1                  one line per tuned-channel change + per synth word
//   DSP54_RF_CHTAP=synth           take the channel from the RF SYNTHESIZER programming
//                                  (cobba_rf_synth) instead of the bridge's cell tap
//   DSP54_RF_SYNTHDISC=1           opt-in hardware discriminator: while the frozen BTS
//                                  config and synth channel disagree, suppress coherent
//                                  scheduled bursts and return deterministic low-level noise
//   DSP54_RF_CONTINUOUS=0           diagnostic opt-out from configured-carrier
//                                  idle/dummy bursts (scheduled providers remain)
//   DSP54_RF_CTSI_BCCH_SCH=1       diagnostic absolute-T3 A/B: choose a post-FCCH SCH
//                                  whose following multiframe contains BCCH frames 2..5
//   DSP54_RF_FCCH=0                disable scheduled FCCH/SCH/BCCH bursts (A/B only)
//   DSP54_RF_NO_SDCCH_ASSIGN=1    keep broadcast/RACH receive, suppress IA/SDCCH
//                                  scheduling (diagnostic unanswered-access policy)
//   DSP54_RF_SDCCH_RELEASE_DELAY_FRAMES=<0..8>
//                                  diagnostic BTS-side release rephase: add a
//                                  bounded number of GSM frames to the queued
//                                  RR Release air FN while the SDCCH assignment
//                                  remains authoritative.  Default 0 is the
//                                  canonical scheduler path.
//   DSP54_RF_FCCHSTEP=<0..15>      FCCH tone phase step per complex sample (default 2)
//   DSP54_RF_CHFORCE=<arfcn>       pin the modelled channel (A/B: isolates "is it the tap
//                                  or the burst?" without touching either tap)
//   DSP54_RF_FIFOCURSORTRACE=1     diagnostic source-cursor ledger (bounded to 256 blocks)
//   DSP54_RF_FIFOCURSORTRACE_FULL=1  diagnostic override: retain the full cursor ledger
//   DSP54_RF_SCHPROV=1             bounded observer: source/decoded SCH FN and
//                                  P27/AGCH correlation (never feeds scheduling)
//   DSP54_RF_SCHPROV_MAX=<N>       observer row cap per SCH/correlation stream

#include "mad2/cobba.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_gmsk.h"
#include "gsm/l1/gsm_pch.h"
#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_si.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/gsm_radio_tch_audio.h"
#include "models/model.h"
#include "harness/rf_trace.h"
#include "dsp/mdi/mdi.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>

int g_rf_captrace_on = 0;
/* Diagnostic only: replace captured FCCH/SCH/idle frames with a synthetic
 * CCCH waveform.  Real BTS operation keeps the 51-multiframe air schedule. */
/* Consumer-side diagnostic only.  This observes the normalized P1 ledger
 * cursor after RF decoding; it neither advances time nor decides whether a
 * page, RACH, or assignment is admitted. */

#define RF_POST_ACQ_GAIN_Q15 0x2000u /* modelled 1/4 level; silicon control unresolved */

/* SDCCH/8 downlink block starts in the 51-multiframe.  Subslots 5..7 follow
 * the SACCH gap, so this cannot be reduced to subslot*4. */
const uint8_t rf_sdcch8_start_mod51[8] =
    { 0u, 4u, 8u, 12u, 16u, 25u, 29u, 33u };

/* Investigation-only finite capture image.  The active P04 image remains in
 * the legacy fields below so the default path and snapshot prefixes are
 * unchanged; this side buffer retains the immediately preceding 672-word
 * image plus all source/generation metadata needed to apply the same arm
 * guards when a delayed P03 edge consumes it. */

// Diagnostic-observer routing: NULL until mad2_init binds the live machine.
CobbaRfState *g_cobba_rf_route = 0;
static uint64_t g_rf_observer_epoch;

static uint64_t cobba_rf_observer_epoch_next(void)
{
    if (g_rf_observer_epoch == UINT64_MAX)
        g_rf_observer_epoch = 1u;
    else
        ++g_rf_observer_epoch;
    return g_rf_observer_epoch;
}

static void cobba_rf_sample_observer_emit(
    CobbaRfSampleObserverContext *context, void *rf_opaque,
    const CobbaRfSampleResult *sample)
{
    CobbaRfSampleEvent event;
    CobbaRfSampleObserver observer;
    void *opaque;

    if (!context || !context->observer || !sample ||
        (context->rf && context->rf != rf_opaque))
        return;
    memset(&event, 0, sizeof event);
    event.sequence = ++context->sequence;
    event.diagnostic_provider = sample->diagnostic_provider;
    event.diagnostic_window = sample->diagnostic_window;
    event.diagnostic_offset = sample->diagnostic_offset;
    event.source_qs = sample->source_qs;
    event.source_fn = sample->source_fn;
    event.source_pos = sample->source_pos;
    event.source_block = sample->source_block;
    event.capture_epoch = sample->capture_epoch;
    event.capture_index = sample->capture_index;
    event.fifo_dropped = sample->fifo_dropped;
    event.fifo_underruns = sample->fifo_underruns;
    event.source_arfcn = sample->source_arfcn;
    event.arfcn = sample->arfcn;
    event.value = (int16_t)sample->value;
    event.status = sample->status;
    event.reason = sample->reason;
    event.source = (uint8_t)sample->source;
    event.burst = sample->burst ? sample->burst : '-';
    event.lane = sample->lane ? sample->lane : '-';

    if (event.value == 0)
        event.status |= COBBA_RF_SAMPLE_STATUS_ZERO;
    if (event.fifo_dropped != context->fifo_dropped_seen)
        event.status |= COBBA_RF_SAMPLE_STATUS_FIFO_DROP;
    if (event.fifo_underruns != context->fifo_underruns_seen)
        event.status |= COBBA_RF_SAMPLE_STATUS_UNDERRUN;
    context->fifo_dropped_seen = event.fifo_dropped;
    context->fifo_underruns_seen = event.fifo_underruns;

    /* A scan source intentionally has no absolute frame cursor: its P
     * provenance and block are still useful, but source_qs remains zero.
     * For timed sources a discontinuity marks a gap; no sample is inserted. */
    if ((event.status & COBBA_RF_SAMPLE_STATUS_PROVENANCE) &&
        event.burst != 'P' &&
        !(event.status & COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC)) {
        if (context->source_have &&
            event.source_qs != context->last_source_qs + 1u)
            event.status |= COBBA_RF_SAMPLE_STATUS_SOURCE_GAP;
        context->last_source_qs = event.source_qs;
        context->source_have = 1u;
    }
    if (event.status & COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC)
        context->source_have = 0u;
    context->last_sample_status = event.status;

    observer = context->observer;
    opaque = context->opaque;
    observer(opaque, &event);
}

void cobba_rf_sample_observer_context_init(
    CobbaRfSampleObserverContext *context,
    CobbaRfSampleObserver observer, void *opaque)
{
    if (!context)
        return;
    memset(context, 0, sizeof *context);
    context->observer = observer;
    context->opaque = opaque;
    context->owner_epoch = cobba_rf_observer_epoch_next();
    dsp54_rf_signal_join_init(&context->signal_join);
}

void cobba_rf_sample_observer_set_producer(
    CobbaRfSampleObserverContext *context,
    CobbaRfProducerObserver observer, void *opaque)
{
    if (!context)
        return;
    context->producer_observer = observer;
    context->producer_opaque = opaque;
}

void cobba_rf_sample_observe_returned(
    void *rf, uint16_t cell_arfcn, uint16_t value,
    uint16_t status, CobbaRfSampleObserverContext *context)
{
    CobbaRfState *state = (CobbaRfState *)rf;
    CobbaRfSampleResult sample;

    if (!rf || !context)
        return;
    memset(&sample, 0, sizeof sample);
    sample.arfcn = cell_arfcn;
    sample.source_arfcn = 0xFFFFu;
    sample.value = value;
    sample.status = status;
    sample.source = COBBA_RF_SAMPLE_SOURCE_UNKNOWN;
    sample.reason = COBBA_RF_SAMPLE_REASON_DISABLED;
    sample.capture_index = UINT32_MAX;
    sample.fifo_dropped = state->handset.fifo_dropped;
    sample.fifo_underruns = state->handset.fifo_underruns;
    sample.burst = '-';
    sample.lane = '-';
    cobba_rf_sample_observer_emit(context, rf, &sample);
}

// Per-machine default state (refactor Phase 6): the canonical defaults,
// also used for test-owned fixtures. Called from mad2_init for the owned
// instance.
/* Departure-anchor lifetime: disarms state recorded by a previous RF
 * lifetime. Defined next to the anchor; called from state_init below. */
static void rf_same_cell_anchor_disarm(void);
/* Dwell-holdover lifetime: same boundary, defined next to the latch. */
static void rf_dwell_holdover_disarm(void);

/* 0x8E4-advance payload-hash guard (test-only oracle, no production
 * behavior). The DSP commits D2M frames by advancing the MDIRCV producer
 * (DSP 0x8E4) over the 0x880-based ring image; a deferred tail-commit that
 * races scratch reuse lands header-good/payload-torn. These helpers are
 * pure: the caller supplies the committed span words in order, as observed
 * at one producer advance. _span_hash folds the span (FNV-1a) so repeated
 * commits of the same logical frame compare equal across runs and
 * per-run-random payloads are caught; _span_records validates the span
 * walk (frame-word lengths, no overrun past the observed advance) and
 * returns the record count, or -1 on a torn span. No peeks, no logging,
 * no state. */
uint32_t cobba_d2m_span_hash(const uint16_t *words, unsigned n)
{
    uint32_t hash = 2166136261u;
    unsigned i;

    if (!words)
        return 0u;
    for (i = 0u; i < n; ++i) {
        hash ^= (uint32_t)words[i];
        hash *= 16777619u;
    }
    hash ^= n;
    hash *= 16777619u;
    return hash;
}

int cobba_d2m_span_records(const uint16_t *words, unsigned n)
{
    unsigned pos = 0u;
    int records = 0;

    if (!words)
        return -1;
    while (pos < n) {
        unsigned len = (unsigned)(words[pos] >> 8);
        unsigned rec = 1u + (len + 1u) / 2u;
        if (rec > n - pos || rec >= MDI_RING_SLOTS)
            return -1;
        pos += rec;
        ++records;
    }
    return records;
}

void cobba_rf_state_init(CobbaRfState *st) {
    /* Fresh RF runtime: no prior acquisition exists, so a departure anchor
     * recorded by a previous lifetime (earlier boot, earlier test machine)
     * is meaningless here. Disarm it: otherwise the first same-cell tune
     * of the new lifetime could restore a lock it never earned. */
    rf_same_cell_anchor_disarm();
    rf_dwell_holdover_disarm();
    if (!st) return;
    memset(st, 0, sizeof *st);
    st->lastch = 0xFFFFFFFFu;
    st->handset.synth_arfcn = 0xFFFFu;
    for (unsigned i = 0; i < RF_FIFO_WORDS; ++i)
        st->handset.fifo_src_arfcn[i] = 0xFFFFu;
    st->observer.capdump_any = 1;
    st->observer.capdump_hi = 0xFFFFFFFFu;
    st->observer.ccch_fillbyte = 0xF0u;
    st->observer.ccch_fillfsbyte = 0xF0u;
    st->radio.dummy_epoch = UINT_MAX;
    st->radio.assigned_idle_epoch = UINT_MAX;
    st->radio.assigned_idle_tsc = UINT_MAX;
}

void cobba_rf_apply_model_profile(CobbaRfState *st,
                                  const ModelProfile *profile)
{
    if (!st)
        return;
    st->radio.legacy_rf_rx_window = (uint8_t)(
        profile && profile->rf_topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU);
    st->radio.rf_offchannel_noise =
        (uint8_t)(profile && profile->rf_offchannel_noise);
}

/* Audible lab-cell default follows the installed BTS carrier. The install
 * entry calls rf_lazy() before the config copy lands, so the lazy default
 * can never see the carrier; the install re-seeds afterwards instead.
 * An explicit DSP54_RF_CELLS list always wins (rf_lazy parses it; the seed
 * leaves it alone). On legacy carriers this writes exactly the historical
 * {1:-60}, so 3210/5110/6150/7110 behavior is unchanged. */
void cobba_rf_seed_lab_cells(CobbaRadio *radio, uint16_t carrier_arfcn)
{
    uint16_t carrier;

    if (!radio)
        return;
    if (radio->cells_explicit)
        return;
    carrier = carrier_arfcn;
    if (carrier < 1u || carrier > 1023u)
        carrier = 1u;
    radio->cell_arfcn[0] = carrier;
    radio->cell_dbm[0] = -60;
    radio->ncells = 1;
}

/* The BTS timeline is sampled from the 13 MHz master clock, but all three
 * downlink service ledgers have quarter-symbol (cycle / 12) resolution.  Keep
 * this execution-only cursor outside g_rf so the historical snapshot ABI is
 * unchanged.  A fresh call after restore/configuration is forced to service
 * once even when its cycle lands in the restored quarter-symbol. */

/* Master-service-invalidate folded into cobba_sync.c (Phase 9.9b). */

/* Master-service-mark-dirty folded into cobba_sync.c (Phase 9.9b). */

/* The pipeline swap scratch is process-local diagnostic storage.  It is kept
 * out of the D54SNAP context because the finite RF front end is not part of
 * that ABI; the opt-in run must therefore begin from a cold machine. */

/* True while the codec-FIFO drain is serving the retained tail of an image
 * superseded by a mid-drain P04 completion.  Process-local like the swap
 * scratch: the shift never exists outside an active readout transaction, so
 * no snapshot field is required. */

/* The two-deep capture history is physical front-end state.  A fixed
 * generation-1 choice is not equivalent to following a four-burst decoder
 * transaction when a P03 group begins on different sides of a 51-multiframe
 * boundary, so retain the bank phases and the latched group owner explicitly. */

/* P04 bank phase and the in-flight four-edge P03 transaction are execution
 * state.  They are kept outside g_rf so the historical v3..v9 raw-g_rf
 * snapshot prefix remains byte-identical; snapshot v10 appends this record. */

/* Capture block/image/pipeline folded into cobba_capture.c (Phase 9.8s). */
void rf_capture_pipeline_clear_previous(CobbaRadio *radio);


/* Direction is captured at the recovered RX/TX PLL builder entry and follows
 * the exact two DARAM queue stores to the later port-31/32 replay.  It is
 * deliberately independent of call state, descriptor values, and firmware
 * RAM contents. */


void rf_sch_provenance_record(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_locked, uint32_t bts_phase_qs, uint32_t bts_lock_fn, uint64_t bts_lock_read, int ctsi_sync_pending, uint64_t air_qs, uint32_t encoded_fn,
                                     uint32_t pos);


/* The only transmitter-side channel configuration accepted by the native
 * bridge is the complete op02 transaction.  Keep this v3-prefix structure's
 * layout unchanged: registered-idle machine snapshots serialize it raw.  The
 * fields proven after v3 live in the separately serialized extension below. */




/* Frozen receiver assignment, installed by the BTS/IA owner rather than
 * borrowed from the AGCH fixture.  TX scheduling never consults this state. */

/* Generic, byte-transparent SDCCH/8 downlink ledger.  It is intentionally
 * independent from the UA/LU/Release ledgers above: no LAPDm classifier or
 * response builder is reachable from this state. */
/* RF_SDCCH_DL_SPAN_QS now lives in cobba_sdcch.c (Phase 9.8i). */
void rf_sdcch_dl_invalidate(GsmBtsState *bts);



/* Observer-only reason latched by the SABM->UA enqueue routine.
 * Ordinals now live in cobba.h (Phase 9.8m). */
/* UA-result-name folded into cobba_ua.c (Phase 9.9c). */

/* A native AGCH IA is a BTS transaction in two distinct phases: queue the
 * exact L2 block alongside its physical CCCH air record, then activate its
 * receiver assignment only after that record has crossed the complete air
 * block.  Keep the parsed tuple private while it is pending so enqueueing a
 * response cannot make the BTS receiver accept a handset-facing event early.
 */

/* The assignment state is declared before the scheduler object, but its
 * lifecycle transitions still feed the cached boundary trace. */
int rf_release_ack_admit(GsmBtsState *bts, CobbaRadio *radio,
                         CobbaObserverState *obs, int bts_on,
                         const GsmUlBlock *decoded);
int rf_disc_enqueue(GsmBtsState *bts, CobbaRadio *radio,
                    CobbaHandset *handset, CobbaObserverState *obs,
                    int bts_on, uint32_t bts_phase_qs,
                    const GsmUlBlock *decoded);
void rf_p1_generation_bump(CobbaRadio *radio);

/* Drop only the receiver-owned assignment tuple.  The scheduler/collector
 * lifecycle is reset by the caller at the same boundary, but keeping this
 * small helper separate makes it impossible for a native op02 replacement to
 * leave an old TSC/ARFCN record looking valid while the rest of the bridge is
 * being reinitialized. */
/* Assignment-invalidate-state folded into cobba_svc.c (Phase 9.9b). */

/* AGCH-pending-clear folded into cobba_svc.c (Phase 9.9c). */




/* One native TCH/F p39 generation exposes the eight physical bursts of a
 * FACCH diagonal separately.  Keep that receive transaction independent of
 * the four-lane xCCH collector: its ordinal, stealing half, and actual burst
 * FNs are all physical provenance and must survive until the eighth burst is
 * decoded.  This state is appended to the v4 snapshot extension below; no v3
 * field or serialized type is resized. */

/* Back-to-back FACCH blocks share four physical bursts: the predecessor's
 * H_l half and the successor's H_u half are present in the same normal burst.
 * Keep the successor decoder separate until the predecessor completion has
 * been published to the protocol stream. */
/* SACCH and FACCH can be present concurrently on TCH/F.  Sharing the receive
 * accumulator would let an interleaved both-half SACCH burst erase the first
 * four FACCH bursts before the H_l half arrives. */



/* Continuing dedicated-channel RF block service ledger.  The DSP block clock
 * reports one note per serviced block while a traffic-family descriptor is
 * armed.  This is transport bookkeeping only: it records that the frozen
 * traffic channel kept being serviced, carries no L2 content, and owns no
 * call policy.  Consumers join it to their own frozen-tuple state by the
 * identity snapshot taken at each accepted note. */
/* Process-local observer state.  A restored snapshot must earn new codec
 * frames in the current execution rather than inheriting readiness. */
/* Completed-event ring for the P1 stream (NOT serialized). */

/* Traffic FACCH is a distinct eight-burst physical transport.  It cannot be
 * folded into the four-burst UA arrays below without corrupting the v3
 * snapshot prefix or lying about the air transaction.  One delivered record
 * is retained separately so a delayed capture cursor cannot be relabelled by
 * the next queued FACCH block. */


/* Dedicated-mode DL SACCH serving state. */
/* A successor is fully coded and timed while the current FACCH transaction
 * is still pending.  Its first half shares the predecessor's final four
 * burst positions (the physical FACCH diagonal), with complementary stolen
 * halves combined before modulation.  It remains transient and fail-closed
 * across snapshots. */
/* Read-only compatibility cursor for cobba_rf_tx_ul_take_block().  Production
 * protocol dispatch owns and immediately drains the collector completion
 * FIFO; this observer may report only the latest dispatched block and can
 * never apply backpressure to the receiver. */

/* P1 UL-queue owners folded into harness/p1_stream.c (Phase 9.8s). */


/* RF trace switches are process-local observer state, not emulated hardware
 * state; they must therefore never be serialized into a machine snapshot.  A
 * snapshot predating the current launch would otherwise restore
 * g_rf.observer.tx_trace_init=1/on=0 and prevent this launch's requested trace from
 * ever being applied.  Environment parsing for these switches lives only in
 * rf_lazy(&g_rf) (hotpath guard); this apply-only helper installs the last-parsed
 * configuration and is re-run after every snapshot load. */


/* Trace-env-refresh folded into harness/diagnostics/tx_trace.c (Phase 9.8y). */

/* Cross-file helpers arrive via gsm/radio/radio_ports.h
 * (TX lane data path lives in cobba_tx_service.c, native-config
 * cluster in gsm_radio_native.c). */
/* Folded Phase 9.8y owners below; cross-file ports arrive via
 * gsm/radio/radio_ports.h and gsm/bts/gsm_bts_ports.h. */
void rf_tx_trace_env_refresh(CobbaObserverState *ob);
int rf_bts_sacch_dl_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t air_qs, uint32_t fn,
    uint32_t pos, uint16_t arfcn, int16_t *direct_sample);
int rf_bts_page_sample(GsmBtsState *bts, CobbaRadio *radio, int bts_on, uint32_t fn, uint32_t pos,
    int16_t *direct_sample);
int rf_bts_agch_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, uint32_t fn, uint32_t pos,
    int16_t *direct_sample);
int rf_bts_agch_serves_pos(const CobbaRadio *radio, uint32_t pos);
int rf_bts_facch_dl_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t air_qs, uint32_t fn,
    uint32_t pos, uint16_t arfcn, int16_t *direct_sample);
int rf_bts_disc_sample(GsmBtsState *bts, CobbaRadio *radio,
    CobbaObserverState *obs, int bts_on,
    uint64_t air_qs, uint32_t fn,
    uint32_t pos, uint16_t arfcn, int16_t *direct_sample);
void rf_tx_trace_collector(CobbaRadio *radio, GsmBtsState *bts,
    CobbaObserverState *obs, unsigned event, unsigned reason,
    uint16_t addr, unsigned stage, uint64_t generation);
/* Single definition of the co-sim sub-knob policy (decl in cobba.h).
 * Moved out of the header in Phase 9.1 so includers (bridge, tests) share
 * one implementation instead of inlining environment access. */
int dsp54_cosim_subknob_enabled(const char *name)
{
    const char *value = name ? getenv(name) : NULL;
    if (value && *value)
        return atoi(value) != 0;
    return getenv("DSP54_COSIM") != NULL;
}


/* Reentrytrace stays in the hub until Phase-11 observer roles land. */

void rf_reentrytrace(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, uint64_t emit_qs, int sync_pending, int release_resync, const char *event)
{
    if (!obs->reentrytrace_on || obs->reentrytrace_n >= 4096u || !radio->acquisition.rpf)
        return;
    int in_range = 0;
    for (unsigned i = 0; i < 2u; ++i)
        if (radio->fn >= obs->reentrytrace_lo[i] &&
            radio->fn <= obs->reentrytrace_hi[i])
            in_range = 1;
    if (!in_range)
        return;
    ++obs->reentrytrace_n;
    rf_trace_reentry(obs->reentrytrace_n, event, radio->fn,
                     radio->last_sched_pos,
                     radio->last_burst ? radio->last_burst : '-',
                     (unsigned long long)bts->clock.qs,
                     (unsigned long long)emit_qs,
                     handset->rx_enabled ? 1u : 0u,
                     handset->fifo_count, handset->fifo_dropped,
                     handset->fifo_underruns,
                     radio->capture_valid ? 1u : 0u,
                     radio->capture_active ? 1u : 0u,
                     radio->capture_cursor, radio->capture_count,
                     radio->rx_assignment.valid ? 1u : 0u,
                     radio->rx_assignment.locked ? 1u : 0u,
                     radio->rx_assignment.generation,
                     radio->rx_assignment.config_epoch,
                     radio->rx_assignment.native_config_epoch,
                     radio->native_channel.valid ? radio->native_channel.channel_type : 0u,
                     sync_pending ? 1u : 0u,
                     release_resync ? 1u : 0u,
                     radio->acquisition.fcch_reference_valid ? 1u : 0u);
}

void rf_lazy(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset,
             CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs,
             int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg) {
    /* radio->init is committed only after the immutable configuration below
     * has been installed.  Snapshot restore clears tx_trace_init before its
     * required refresh, so this fast path never bypasses host-trace setup. */
    if (radio->init && obs->tx_trace_init)
        return;
    /* Hoisted: DSP54_RF_UA_TRACE was parsed twice below (tx-trace cfg and
     * ua-trace cfg); one read serves both. */
    const char *ua_trace_shared = getenv("DSP54_RF_UA_TRACE");
    if (!obs->tx_trace_cfg_valid) {
        const char *tx_trace = getenv("DSP54_RF_TX_TRACE");
        const char *tx_trace_max = getenv("DSP54_RF_TX_TRACE_MAX");
        const char *ua_trace = ua_trace_shared;
        const char *ua_vector_trace = getenv("DSP54_UA_VECTORTRACE");
        const char *ua_vector_max = getenv("DSP54_UA_VECTORTRACE_MAX");

        obs->tx_trace_cfg.tx_on = tx_trace && *tx_trace && atoi(tx_trace);
        obs->tx_trace_cfg.tx_max_events =
            tx_trace_max && *tx_trace_max
                ? (unsigned)strtoul(tx_trace_max, NULL, 0) : 0u;
        obs->tx_trace_cfg.ua_on =
            (ua_trace && *ua_trace && atoi(ua_trace)) ||
            (ua_vector_trace && *ua_vector_trace && atoi(ua_vector_trace));
        obs->tx_trace_cfg.ua_vector_on = ua_vector_trace && *ua_vector_trace &&
                                         atoi(ua_vector_trace);
        obs->tx_trace_cfg.ua_vector_max_windows_arg =
            ua_vector_max && *ua_vector_max
                ? (unsigned)strtoul(ua_vector_max, NULL, 0)
                : 0u;
        obs->tx_trace_cfg_valid = 1;
    }
    if (!obs->tx_trace_init)
        rf_tx_trace_env_refresh(obs);
    if (!obs->observer_cfg.valid) {
        const char *sv = getenv("DSP54_RF_SERVETRACE");
        const char *rt = getenv("DSP54_RF_REENTRYTRACE");
        const char *bw = getenv("DSP54_BCCH_TRACE_WINDOW");

        obs->observer_cfg.log_on = getenv("DSP54_RFLOG") ? 1 : 0;
        obs->observer_cfg.xcchmap_on = getenv("DSP54_XCCHMAP") ? 1 : 0;
        if (bw && *bw) {
            char *end;
            unsigned long lo = strtoul(bw, &end, 0);
            if (end != bw) {
                obs->observer_cfg.bcch_trace_window_lo = (uint32_t)lo;
                obs->observer_cfg.bcch_trace_window_hi = (uint32_t)lo;
                if (*end == ',') {
                    const char *rest = end + 1;
                    unsigned long hi = strtoul(rest, &end, 0);
                    if (end != rest)
                        obs->observer_cfg.bcch_trace_window_hi = (uint32_t)hi;
                }
                obs->observer_cfg.bcch_trace_window_on = 1;
            }
        }
        if (sv && *sv) {
            char *end;
            unsigned long lo = strtoul(sv, &end, 0);
            if (end != sv) {
                obs->observer_cfg.servetrace_lo = (uint32_t)lo;
                obs->observer_cfg.servetrace_hi = (uint32_t)lo;
                if (*end == ',') {
                    const char *rest = end + 1;
                    unsigned long hi = strtoul(rest, &end, 0);
                    if (end != rest)
                        obs->observer_cfg.servetrace_hi = (uint32_t)hi;
                }
                obs->observer_cfg.servetrace_on = 1;
            }
        }
        if (rt && *rt) {
            for (unsigned ri = 0; ri < 2u; ++ri) {
                char *end;
                unsigned long lo = strtoul(rt, &end, 0);
                if (end == rt)
                    break;
                obs->observer_cfg.reentrytrace_lo[ri] = (uint32_t)lo;
                obs->observer_cfg.reentrytrace_hi[ri] = (uint32_t)lo;
                if (*end == ':' || *end == '-') {
                    const char *rest = end + 1;
                    unsigned long hi = strtoul(rest, &end, 0);
                    if (end != rest)
                        obs->observer_cfg.reentrytrace_hi[ri] = (uint32_t)hi;
                }
                obs->observer_cfg.reentrytrace_on = 1;
                if (*end != ',')
                    break;
                rt = end + 1;
            }
        }
        obs->observer_cfg.valid = 1;
    }
    if (radio->init) return;
    radio->init = 1;
    const char *v = getenv("DSP54_RFMODEL");
    const char *cosim = getenv("DSP54_COSIM");
    if (obs->tx_callback_seen && !obs->tx_callback_reported) {
        obs->tx_callback_reported = 1;
        rf_tx_trace_collector(radio, bts, obs,
                              COBBA_RF_TX_EVENT_DATA_CALLBACK,
                              COBBA_RF_TX_REASON_NONE,
                              obs->tx_first_callback_addr,
                              obs->tx_first_callback_stage,
                              obs->tx_first_callback_generation);
    }
    /* Native co-sim is a hardware execution mode, so it gets its RF front end
     * and immutable serving-cell clock without a second launch recipe.  An
     * explicit =0 remains a useful bring-up escape hatch. */
    radio->on = v ? atoi(v) != 0 : cosim != NULL;
    /* A receiver-disabled port read is not a FIFO underrun.  The FIFO clock
     * becomes meaningful only after the first receive-block edge. */
    handset->fifo_clocked = 0;
    handset->rx_enabled = 0;
    obs->noise_dbm = -110; obs->fs_dbm = -40; obs->raw_amp = -1;
    obs->burst_amp = -1; obs->tone_step = 1;
    *lcg = 0x1234567u;
    /* The serving identity is installed by mad2_init immediately after the
     * shared SIM/ROM6 selector runs.  Keep this pre-install state inert rather
     * than baking a second PLMN into the native RF source.  (bts is
     * already zeroed by the memset above: epoch 0, unfrozen, zero config.) */
    radio->capture_pipeline_on = dsp54_cosim_subknob_enabled(
        "DSP54_RF_CAPTURE_P03_PIPELINE");
    {
        const char *ct = getenv("DSP54_RFCAPTRACE");
        g_rf_captrace_on = ct && *ct && atoi(ct) != 0 ? 1 : 0;
        obs->capdump_range = getenv("DSP54_RFCAPDUMP");
        obs->capdump_any = 1;
        if (obs->capdump_range && *obs->capdump_range) {
            const char *colon = strchr(obs->capdump_range, ':');
            obs->capdump_lo = (uint32_t)strtoul(obs->capdump_range, 0, 0);
            obs->capdump_hi = (uint32_t)strtoul(colon ? colon + 1 : obs->capdump_range, 0, 0);
            obs->capdump_any = 0;
        }
        {
            const char *fb = getenv("DSP54_RF_FILLBYTE");
            if (fb && *fb) {
                unsigned v = (unsigned)strtoul(fb, 0, 0);
                obs->ccch_fillbyte = v & 0xFFu;
            }
        }
        {
            const char *fb = getenv("DSP54_RF_FILLFSBYTE");
            if (fb && *fb) {
                unsigned v = (unsigned)strtoul(fb, 0, 0);
                obs->ccch_fillfsbyte = v & 0xFFu;
            }
        }
        {
            const char *ps = getenv("DSP54_RF_POSSHIFT");
            if (ps && *ps)
                obs->ccch_pos_shift = (int)strtol(ps, 0, 0);
        }
        obs->norelease_test = getenv("DSP54_RF_NORELEASE") != 0;
        obs->nocap_fs = getenv("DSP54_RF_NOCAP_FS") != 0;
        {
            const char *ff = getenv("DSP54_RF_FILL_FS");
            if (ff && *ff)
                obs->fill_fs = strtol(ff, 0, 0) != 0;
        }
    }
    {
        const char *rach_trace = getenv("DSP54_RACH_TRACE");
        obs->rach_trace_on = rach_trace && *rach_trace && atoi(rach_trace) != 0;
        obs->rach_trace_left = obs->rach_trace_on ? 1024u : 0u;
    }
    {
        const char *p1_trace = getenv("DSP54_P1_STREAM_TRACE");
        const char *p1_trace_max = getenv("DSP54_P1_STREAM_TRACE_MAX");
        obs->p1_stream_trace_left =
            p1_trace && *p1_trace && atoi(p1_trace) != 0 ? 64u : 0u;
        if (obs->p1_stream_trace_left && p1_trace_max && *p1_trace_max)
            obs->p1_stream_trace_left =
                (unsigned)strtoul(p1_trace_max, 0, 0);
    }
    {
        const char *agch_trace = getenv("DSP54_AGCH_TRACE");
        obs->agch_trace_on = agch_trace && *agch_trace && atoi(agch_trace) != 0;
        obs->agch_trace_left = obs->agch_trace_on ? 512u : 0u;
    }
    {
        const char *ua_trace = ua_trace_shared;
        const char *vector_trace = getenv("DSP54_UA_VECTORTRACE");
        const char *vector_max = getenv("DSP54_UA_VECTORTRACE_MAX");
        obs->ua_trace_on = (ua_trace && *ua_trace && atoi(ua_trace) != 0) ||
                           (vector_trace && *vector_trace && atoi(vector_trace) != 0);
        obs->ua_trace_left = obs->ua_trace_on ? 512u : 0u;
        obs->ua_vector_max_windows = 64u;
        obs->ua_vectortrace_on = vector_trace && *vector_trace && atoi(vector_trace) != 0;
        if (vector_max && *vector_max) {
            unsigned max = (unsigned)strtoul(vector_max, 0, 0);
            if (max < obs->ua_trace_left)
                obs->ua_trace_left = max;
            if (max != 0u)
                obs->ua_vector_max_windows = max;
        }
    }
    if ((v = getenv("DSP54_RF_NOISE")) && *v) obs->noise_dbm = atoi(v);
    if ((v = getenv("DSP54_RF_FS"))    && *v) obs->fs_dbm    = atoi(v);
    if ((v = getenv("DSP54_RF_AMP"))   && *v) obs->raw_amp   = atoi(v);
    if ((v = getenv("DSP54_RF_BURSTAMP")) && *v) obs->burst_amp = atoi(v);
    if ((v = getenv("DSP54_RF_TONE"))  && *v) obs->tone_step = atoi(v);
    if ((v = getenv("DSP54_RF_TRANSPORT_PATTERN")) && *v)
        obs->transport_pattern = atoi(v) != 0;
    if ((v = getenv("DSP54_RF_TRANSPORT_BCCH")) && *v)
        obs->transport_bcch = atoi(v) != 0;
    radio->acquisition.rpf = 5000;
    handset->chforce = -1;
    v = getenv("DSP54_RF_BTS");
    *bts_on = v && *v ? atoi(v) != 0 : radio->on && cosim != NULL;
    if ((v = getenv("DSP54_RF_CTSI_ORACLE")) && *v)
        *ctsi_oracle = atoi(v) != 0;
    if ((v = getenv("DSP54_RF_CTSI_BCCH_SCH")) && *v)
        *ctsi_bcch_sch = atoi(v) != 0;
    if ((v = getenv("DSP54_RF_BTS_PHASE")) && *v)
        *bts_phase_qs = (uint32_t)strtoul(v, NULL, 0);
    if ((v = getenv("DSP54_RF_CHFORCE")) && *v) handset->chforce = atoi(v);
    if ((v = getenv("DSP54_RF_CHTAP"))   && *v) handset->synthtap = (*v == 's');
    /* A DSP-driven receiver programmed off the camped carrier hears
     * incoherent noise, never exact zeros or the camped cell's coherent
     * bursts: exact-zero dwells corrupt the ROM-4 scan calibration (3210:
     * 7 SEARCH rounds, rejected SCH, then a neighbor-excursion park with no
     * return tune and serving loss) while coherent leakage fabricates
     * phantom neighbors (5130: -66 dBm on empty DCS slots). The default
     * follows the cosim harness: on where the DSP ROM drives the synth,
     * off for standalone RF unit fixtures. A never-programmed front end
     * and dedicated-window sampling keep their legacy contracts.
     * Model profile owns the default (rf_offchannel_noise: 3210 needs
     * noise for its scan calibration; the other ROM4s depend on the
     * exact-zero floor, so default-off regressed none of them).
     * DSP54_RF_SYNTHDISC explicitly overrides either way (also pinned by
     * the RF BTS contract guard). */
    handset->synth_discriminator = radio->rf_offchannel_noise;
    if ((v = getenv("DSP54_RF_SYNTHDISC")) && *v)
        handset->synth_discriminator = atoi(v) != 0;
    handset->continuous_carrier = 1; /* C0 idle/dummy bursts; explicit =0 keeps the carrier quiet. */
    if ((v = getenv("DSP54_RF_CONTINUOUS")) && *v)
        handset->continuous_carrier = atoi(v) != 0;
    if ((v = getenv("DSP54_RF_RPF"))   && *v && atoi(v) > 0) radio->acquisition.rpf = atoi(v);
    {
        const char *p = getenv("DSP54_RF_SCHPROV");
        const char *maxp = getenv("DSP54_RF_SCHPROV_MAX");
        obs->schprov_on = p && *p && atoi(p) != 0;
        obs->schprov_max = 32u;
        if (maxp && *maxp) {
            unsigned max = (unsigned)strtoul(maxp, NULL, 0);
            if (max > 0u)
                obs->schprov_max = max > 1024u ? 1024u : max;
        }
        obs->schprov_n = 0u;
        obs->schprov_corr_n = 0u;
        obs->schprov_last_valid = 0;
    }
    handset->ctsi_sch_edge_qs = 32u;
    if ((v = getenv("DSP54_RF_CTSIEDGE")) && *v)
        handset->ctsi_sch_edge_qs = (unsigned)strtoul(v, NULL, 0) % (unsigned)radio->acquisition.rpf;
    if ((v = getenv("DSP54_RF_OFFSET")) && *v) radio->nreads = (uint32_t)strtoul(v, 0, 0);
    /* A usable RF model carries the scheduled serving-cell bursts by default.
     * The old second opt-in left RFMODEL as a continuous tone/noise source and
     * could never deliver actual SCH/BCCH data.  Keep =0 only as an A/B escape. */
    radio->acquisition.fcch_on = radio->on;
    if ((v = getenv("DSP54_RF_FCCH")) && *v) radio->acquisition.fcch_on = atoi(v) != 0;
    handset->no_sdcch_assign = 0;
    if ((v = getenv("DSP54_RF_NO_SDCCH_ASSIGN")) && *v)
        handset->no_sdcch_assign = atoi(v) != 0;
    handset->sdcch_release_delay_frames = 0u;
    if ((v = getenv("DSP54_RF_SDCCH_RELEASE_DELAY_FRAMES")) && *v) {
        long delay = strtol(v, NULL, 0);
        if (delay < 0)
            delay = 0;
        if (delay > 8)
            delay = 8;
        handset->sdcch_release_delay_frames = (unsigned)delay;
    }
    radio->acquisition.fcch_len = 592;
    if ((v = getenv("DSP54_RF_FCCHLEN")) && *v && atoi(v) > 0) radio->acquisition.fcch_len = atoi(v);
    radio->acquisition.fcch_step = 2;                    // +1/4 turn per symbol (see the FCCH note)
    if ((v = getenv("DSP54_RF_FCCHSTEP")) && *v) radio->acquisition.fcch_step = atoi(v) & 15;
    if ((v = getenv("DSP54_RF_IQMODE")) && *v) radio->acquisition.iqmode = atoi(v) & 7;
    handset->noise_force = getenv("DSP54_RF_NOISE") != NULL;
    handset->xcchmap_on = obs->observer_cfg.xcchmap_on;

    handset->wavephase_set = getenv("DSP54_RF_WAVEPHASE") != NULL;
    if (handset->wavephase_set) {
        const char *p = getenv("DSP54_RF_WAVEPHASE");
        handset->wavephase = (int)(strtoul(p ? p : "", NULL, 0) & 1u);
    }
    handset->c1legacy_presync = getenv("DSP54_RF_C1LEGACY_PRESYNC") != NULL;
    handset->schsample_on = getenv("DSP54_SCHSAMPLES") != NULL;
    {
        const char *p = getenv("DSP54_RF_FORCE_SI");
        if (p && *p) {
            unsigned v_si = (unsigned)strtoul(p, NULL, 0);
            if (v_si < 4u) {
                handset->force_si_valid = 1;
                handset->force_si = (int)v_si;
            }
        }
    }
    {
        const char *p = getenv("DSP54_RF_SCHBURSTQ");
        if (p) {
            handset->sch_burst_q_set = 1;
            handset->sch_burst_q = (int)strtoul(p, NULL, 0);
        }
    }
    {
        const char *p = getenv("DSP54_RF_SCHDC_I");
        if (p && *p) {
            handset->schdc_i_set = 1;
            handset->schdc_i = (int)strtol(p, NULL, 0);
        }
        p = getenv("DSP54_RF_SCHDC_Q");
        if (p && *p) {
            handset->schdc_q_set = 1;
            handset->schdc_q = (int)strtol(p, NULL, 0);
        }
    }
    {
        const char *p = getenv("DSP54_RF_SYNCLEN");
        if (p && *p && atoi(p) > 0)
            handset->synclen = atoi(p);
        p = getenv("DSP54_RF_SYNCADV");
        if (p && *p) {
            handset->syncadv_set = 1;
            handset->syncadv = (int)strtoul(p, NULL, 0);
        }
        p = getenv("DSP54_RF_SCHLEAD");
        if (p && *p) {
            handset->schlead_set = 1;
            handset->schlead = (int)strtol(p, NULL, 0);
        }
        p = getenv("DSP54_RF_BCCHLEAD");
        if (p && *p) {
            handset->bcchlead_set = 1;
            handset->bcchlead = (int)strtol(p, NULL, 0);
        }
        p = getenv("DSP54_RF_SCHLEADSTEP");
        if (p && *p) {
            handset->schleadstep_set = 1;
            handset->schleadstep = (int)strtol(p, NULL, 0);
        }
        p = getenv("DSP54_RF_BCCHLEADSTEP");
        if (p && *p) {
            handset->bcchleadstep_set = 1;
            handset->bcchleadstep = (int)strtol(p, NULL, 0);
        }
        obs->fifotrace_on = getenv("DSP54_RF_FIFOTRACE") != NULL;
        /* RF_FIFOPROV is deliberately opt-in: recording the air origin of
         * every queued word adds work in the block producer.  It is also the
         * only mode that arms the first receive-window ledger in independent
         * BTS mode, where the legacy align-frame hook is intentionally inert. */
        obs->fifoprov_mode2 = getenv("DSP54_RF_FIFOPROV_MODE2") != NULL;
        obs->fifoprov_xcch = getenv("DSP54_RF_FIFOPROV_XCCH") != NULL;
        obs->fifoprov_on = getenv("DSP54_RF_FIFOPROV") != NULL ||
                           obs->fifoprov_mode2 || obs->fifoprov_xcch;
        obs->fifocursortrace_on = getenv("DSP54_RF_FIFOCURSORTRACE") != NULL;
        obs->fifocursortrace_full =
            getenv("DSP54_RF_FIFOCURSORTRACE_FULL") != NULL;
        radio->release_anchor_enabled = 0;
        radio->release_anchor_enabled =
            getenv("DSP54_RF_RELEASE_ANCHOR") != NULL;
        rf_observer_env_refresh(handset, obs, log_on);
        /* Diagnostic only: retain the BTS emission cursor across delayed FIFO
         * block edges after the first RX seed.  The default intentionally
         * re-anchors a block to the current master interval, so this switch
         * is the smallest A/B for the source-time gaps found by FIFOPROV. */
        obs->source_contig_on = getenv("DSP54_RF_SOURCE_CONTIGUOUS") != NULL;
        obs->fcchpairtrace_on = getenv("DSP54_FCCHPAIRTRACE") != NULL;
    }
    const char *c = getenv("DSP54_RF_CELLS");
    radio->cells_explicit = (c != NULL && *c != '\0');
    /* No explicit cell list: the audible lab cell is the installed BTS
     * carrier at -60 dBm. The machine install (single source: BTS_ARFCN env,
     * else the profile default, else 1) moves the cell AND the assignment
     * together, but the level table kept the legacy "1:-60" default — so a
     * single-band 1800/1900 lab on 600 transmitted bursts the handset could
     * never hear (tune-600 at the noise floor, scan peaks elsewhere, no SCH
     * commit, op83 stuck at the 0000 prefix, zero RACH). Pre-install state
     * (cfg 0, legacy fixtures without a machine install) keeps "1:-60". */
    char carrier_default[16];
    if ((!c || !*c) && radio->ncells == 0) {
        unsigned carrier = (bts && bts->cfg.arfcn >= 1u &&
                            bts->cfg.arfcn <= 1023u)
                           ? bts->cfg.arfcn : 1u;
        snprintf(carrier_default, sizeof carrier_default, "%u:-60", carrier);
        c = carrier_default;
    }
    if (!c || !*c)
        c = "";
    while (*c && radio->ncells < RF_MAX_CELLS) {
        char *e; long a = strtol(c, &e, 0);
        if (e == c || *e != ':') break;
        long d = strtol(e + 1, &e, 0);
        radio->cell_arfcn[radio->ncells] = (uint16_t)a;
        radio->cell_dbm[radio->ncells]   = (int)d;
        radio->ncells++;
        if (*e != ',') break;
        c = e + 1;
    }
    if (*log_on && *bts_on)
        rf_trace_bts_timeline_note();
}

/* BCCH-trace-window folded into cobba_sync.c (Phase 9.9c). */

/* Invert only the SCH information-bit packing for an observer row.  This is
 * deliberately not a demodulator and its result never enters the RF source
 * or timing state: the generated external burst is already owned by the
 * immutable BTS cursor.  Keeping the inverse here lets a trace prove that
 * the FN carried by the source SCH agrees with the FN used to schedule it. */
/* SCH provenance moved to cobba_sch.c (Phase 9.8v). */

/* Bounded, read-only lifecycle ledger for TS0 re-entry.  The ranges are
 * frame numbers and this helper never feeds state back into the RF model. */
/* Reentrytrace folded into harness/diagnostics/tx_trace.c (Phase 9.9c). */

void rf_refresh_air_cursor(GsmBtsState *bts, CobbaRadio *radio,
                           int bts_on, uint32_t bts_phase_qs);

/* AGCH-invalidate folded into cobba_svc.c (Phase 9.9c). */

int cobba_rf_enabled(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state; rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg); return rf->radio.on; }

/* BTS config moved to cobba_config.c (Phase 9.8v). */
int rf_bts_config_copy(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t emit_qs, int sync_pending, int release_resync, int *dirty, uint64_t *service_qs, int *valid, const CobbaRfBtsConfig *config);

void cobba_rf_reconfigure_bts(CobbaRfOwner *o, const CobbaRfBtsConfig *config) {
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    int bts_locked = *o->bts_locked;
    uint64_t bts_emit_qs = *o->bts_emit_qs;
    int ctsi_sync_pending = *o->ctsi_sync_pending;
    int ctsi_release_resync = *o->ctsi_release_resync;
    int *master_dirty = o->rf_master_service_dirty;
    uint64_t *master_qs = o->rf_master_service_qs;
    int *master_valid = o->rf_master_service_valid;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (!config)
        return;
    if (!rf_bts_config_copy(bts, radio, handset, obs, *bts_on, bts_locked, bts_emit_qs, ctsi_sync_pending, ctsi_release_resync, master_dirty, master_qs, master_valid, config)) {
        rf_trace_bts_config_reconfigure_rejected(GSM_AGCH_FIXED_TN,
                                                 GSM_AGCH_FIXED_SUBSLOT,
                                                 GSM_AGCH_FIXED_TSC,
                                                 GSM_AGCH_FIXED_ARFCN);
        return;
    }
    rf_trace_bts_config_reconfigure(bts->cfg.plmn, bts->cfg.lac,
                                    bts->cfg.cid, bts->cfg.arfcn,
                                    bts->cfg.bsic);
}

int cobba_rf_cell_dbm_set(CobbaRfOwner *o, uint16_t arfcn, int dbm)
{
    if (!o || !o->radio)
        return 0;
    CobbaRadio *radio = o->radio;
    if (radio->ncells < 0 || radio->ncells > RF_MAX_CELLS)
        return 0;
    for (int i = 0; i < radio->ncells; ++i) {
        if (radio->cell_arfcn[i] == arfcn) {
            radio->cell_dbm[i] = dbm;
            return 1;
        }
    }
    return 0;
}
uint32_t cobba_rf_time(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    if (rf->bts_on)
        rf_refresh_air_cursor(&rf->bts, &rf->radio, rf->bts_on, rf->bts_phase_qs);
    return rf->radio.nreads;
}
/* Air sync + alignment moved to cobba_sync.c (Phase 9.8r). */

/* Contract copy folded into harness/diagnostics/contract.c (Phase 9.8y). */

/* Contract state folded into harness/diagnostics/contract.c (Phase 9.8y). */

/* Contract peek folded into harness/diagnostics/contract.c (Phase 9.8y). */

/* RACH-next-fn folded into cobba_rach.c (Phase 9.9a). */

/* RACH-lock-valid folded into cobba_rach.c (Phase 9.9a). */

/* RACH-scheduled-qs folded into cobba_rach.c (Phase 9.9a). */

/* RACH-epoch folded into cobba_rach.c (Phase 9.9a). */

/* RACH-trace-take folded into cobba_rach.c (Phase 9.8z). */

/* AGCH-trace-take folded into cobba_ua.c (Phase 9.8z). */

/* UA-trace-take folded into cobba_ua.c (Phase 9.8z). */

/* Vector-hash-words folded into cobba_ua.c (Phase 9.8z). */

/* Vector-hash-capture folded into cobba_ua.c (Phase 9.8y). */

/* Vectortrace-arm folded into cobba_ua.c (Phase 9.8y). */

/* Vectortrace-enabled folded into cobba_ua.c (Phase 9.8y). */

/* Called by the bridge after each port-0x27 read.  It assembles exactly one
 * finite 608-word mode-2 window and reports provenance/hash only; no FIFO or
 * scheduler state is changed. */
/* Vectortrace-ingest folded into cobba_ua.c (Phase 9.8y). */

/* LU-accept/release/DISC/FACCH-DL invalidate moved to cobba_ua.c (Phase 9.8q). */

/* Dedicated-link lifecycle moved to cobba_ua.c (Phase 9.8m). */
int rf_dedicated_link_established(GsmBtsState *bts, CobbaRadio *radio);
void rf_agch_trace_l2(GsmBtsState *bts, CobbaObserverState *obs, const char *kind);
int rf_facch_dl_state_assignment_ok(const GsmBtsRxAssignment *a,
        const CobbaRfNativeChannel *native, int lock_valid,
        const GsmBtsFacchDlState *s);

/* Dedicated UL enqueue moved to cobba_ded.c (Phase 9.8n). */

/* AGCH + dedicated services moved to cobba_svc.c (Phase 9.8o). */

/* Reverse the resident 0x423C..0x4271 P27 serializer.  Each four-word group
 * exposes three source words; the high byte of the third source word crosses
 * into the following group.  Nine recovered words cover 144 bits, comfortably
 * beyond the regular RACH's 88 active bits. */
/* RACH uplink moved to cobba_rach.c (Phase 9.8k). */

/* BTS session ledger emitters live in cobba_ledger.c (Phase 9.8c). */


/* === DL TCH bearer filler === */

/* TCH filler + SACCH-DL bearer moved to cobba_bearer.c (Phase 9.8f). */

/* P1 bridge cursor.  This is intentionally a consumer-side cursor over the
 * immutable ledgers; it does not modify them or perform any RF/DSP service. */

/* Monotonic producer publication generation for the normalized P1 stream.
 * This is process-local observer state: it is not emulated hardware and is
 * intentionally absent from snapshots.  Native co-sim has one producer
 * thread, so a plain counter is sufficient. */

/* P1 generation/stream cluster moved to harness/p1_stream.c (Phase 9.8e). */

/* Advance folded into cobba_sync.c (Phase 9.8u). */

void cobba_rf_skip(CobbaRfOwner *o, uint32_t quarter_symbols) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    if (rf->bts_on) {
        /* The next FIFO block is positioned by the master-cycle snapshot in
         * cobba_rf_clock_block(st), never by this receiver-off interval. */
        rf->radio.interval_reads = 0;
        rf_refresh_air_cursor(&rf->bts, &rf->radio, rf->bts_on, rf->bts_phase_qs);
        return;
    }
    if (!rf->radio.on || !rf->radio.acquisition.fcch_on || quarter_symbols == 0u)
        return;
    rf->radio.nreads += quarter_symbols;
    rf_refresh_air_cursor(&rf->bts, &rf->radio, rf->bts_on, rf->bts_phase_qs);
}

// dBm -> peak amplitude, relative to full-scale at g_rf.fs_dbm. Each -6 dB halves the
// amplitude; the 0..5 dB fraction is a Q15 table of 10^(-k/20) (no libm dependency).
static uint16_t rf_amp_for_dbm(const CobbaObserverState *ob, int dbm) {
    int64_t att = (int64_t)ob->fs_dbm - (int64_t)dbm; // dB below full-scale
    if (att <= 0) return 32767;
    static const uint16_t frac[6] = { 32767, 29204, 26028, 23197, 20675, 18426 };
    if ((uint64_t)att / 6u >= 15u) return 0;
    unsigned oct = (unsigned)((uint64_t)att / 6u);
    unsigned rem = (unsigned)((uint64_t)att % 6u);
    return (uint16_t)(((uint32_t)frac[rem]) >> oct);
}

// Q15 cos(2*pi*k/16); sin(k) = cos((k-4) & 15).
static const int16_t rf_cos16[16] = {
    32767, 30274, 23170, 12540, 0, -12540, -23170, -30274,
    -32767, -30274, -23170, -12540, 0, 12540, 23170, 30274
};

/* Deterministic wideband floor.  A bare LCG high word has strong lagged linear
 * structure; the resident FCCH detector normalizes amplitude and correlates
 * differential complex samples, so that structure produced repeatable false
 * bursts even at -110 dBm.  This counter/hash finalizer avalanches each word
 * before scaling while retaining reproducible runs. */
static int16_t rf_noise_sample(uint32_t *lcg)
{
    uint32_t x = (*lcg += 0x9e3779b9u);
    x ^= x >> 16;
    x *= 0x21f0aaadu;
    x ^= x >> 15;
    x *= 0x735a2d97u;
    x ^= x >> 15;
    return (int16_t)(x >> 16);
}

/* Pre-synchronization RSSI scans are an RF-front-end operation, not a
 * scheduled downlink receive. The BTS already runs on its independent air
 * clock, but the handset has not yet learned the BTS frame/slot phase. It
 * tunes one ARFCN, opens RX for a short dwell, and measures carrier power
 * without interpreting a timed burst. Keep this producer separate from
 * cobba_rf_clock_block()/rf_generate_sample(): it must not advance nreads,
 * bts_emit_qs, FN, or any other air-time cursor.
 *
 * The configured cell table supplies the deterministic carrier level on a
 * matching channel. Other channels receive a hashed noise floor. A
 * block-local seed and phase make each block repeatable and independent of
 * BTS/master clock phase without perturbing the later timed source's LCG,
 * channel, phase, or I/Q lane. The normal FIFO overwrite and block-generation
 * semantics remain in force. 'P' provenance means power-scan; FN and QS
 * remain zero. Position records only this block's word offset. */
void cobba_rf_clock_scan_block(CobbaRfOwner *o, uint16_t tuned_arfcn, unsigned words)
{
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *observer = o->observer;
    if (!radio || !handset || !observer)
        return;
    /* Explicit physical selection wins over any caller's historical tap. */
    if (handset->synth_arfcn == COBBA_RF_ARFCN_NO_MATCH)
        tuned_arfcn = COBBA_RF_ARFCN_NO_MATCH;
    handset->fifo_clocked = 1;
    uint32_t source_block = ++handset->fifo_block_generation;
    int cell_dbm = observer->noise_dbm;
    int matched = 0;
    for (int i = 0; i < radio->ncells; ++i) {
        if (radio->cell_arfcn[i] == tuned_arfcn) {
            cell_dbm = radio->cell_dbm[i];
            matched = 1;
            break;
        }
    }
    uint16_t carrier_amp = observer->raw_amp >= 0
                         ? (uint16_t)observer->raw_amp
                         : rf_amp_for_dbm(observer, cell_dbm);
    uint16_t noise_amp = rf_amp_for_dbm(observer, observer->noise_dbm);
    uint32_t scan_lcg = 0x6d2b79f5u ^
                        ((uint32_t)tuned_arfcn * 0x9e3779b9u) ^
                        (source_block * 0x85ebca6bu);
    unsigned scan_phase = 0u;
    unsigned scan_lane = 0u;
    for (unsigned i = 0; i < words; ++i) {
        unsigned lane = scan_lane;
        int16_t noise = rf_noise_sample(&scan_lcg);
        int32_t sample = ((int32_t)noise * (int32_t)noise_amp) >> 15;
        if (matched) {
            /* One complex tone is sufficient for a power dwell. The
             * receiver's FIR/SQDST integrates both lanes, so this carries
             * stable energy without pretending to be a GSM burst. */
            int16_t c = lane ? rf_cos16[(scan_phase - 4u) & 15u]
                             : rf_cos16[scan_phase & 15u];
            sample += ((int32_t)c * (int32_t)carrier_amp) >> 15;
            if (lane)
                scan_phase = (scan_phase + 1u) & 15u;
        }
        scan_lane ^= 1u;
        sample = cobba_rf_adc_scale(handset, sample);
        if (handset->fifo_count == RF_FIFO_WORDS) {
            handset->fifo_head =
                (handset->fifo_head + 1u) % RF_FIFO_WORDS;
            handset->fifo_count--;
            handset->fifo_dropped++;
        }
        unsigned tail = (handset->fifo_head + handset->fifo_count) %
                        RF_FIFO_WORDS;
        handset->fifo[tail] = (uint16_t)(int16_t)sample;
        handset->fifo_src_arfcn[tail] =
            tuned_arfcn <= 1023u || tuned_arfcn == COBBA_RF_ARFCN_NO_MATCH
                ? tuned_arfcn : 0xFFFFu;
        handset->fifo_src_qs[tail] = 0u;
        handset->fifo_src_fn[tail] = 0u;
        handset->fifo_src_pos[tail] = i;
        handset->fifo_src_block[tail] = source_block;
        handset->fifo_src_capture_epoch[tail] = 0u;
        handset->fifo_src_capture_index[tail] = UINT32_MAX;
        handset->fifo_src_from_capture[tail] = 0u;
        handset->fifo_fcch_already_observed[tail] = 0u;
        handset->fifo_src_burst[tail] = 'P';
        handset->fifo_src_lane[tail] = lane ? 'Q' : 'I';
        handset->fifo_diagnostic_provider[tail] = 0u;
        handset->fifo_diagnostic_window[tail] = 0u;
        handset->fifo_diagnostic_offset[tail] = 0u;
        handset->fifo_count++;
    }
}

/* Osmocom's two-pulse Laurent approximation for GSM BT=0.3 GMSK, evaluated
 * at 4 samples/symbol and decimated to COBBA's 2 complex samples/symbol.
 * Keeping this here makes the synthetic carrier exercise the resident DSP's
 * real equalizer with the waveform it was designed for; the former abrupt
 * +/-90-degree rectangular-MSK phase steps are retained only for FCCH/SCH
 * bring-up until their paths are migrated too. */
static unsigned rf_gmsk_laurent_sample_offset(const CobbaRadio *radio,
    const CobbaHandset *handset, uint64_t start_absolute_qs)
{
    if (radio && handset && radio->acquisition.sch_capture_armed &&
        handset->wavephase_set)
        return (unsigned)handset->wavephase & 1u;
    return (unsigned)(start_absolute_qs & 1u);
}

void rf_gmsk_laurent_2sps_at_qs(CobbaRadio *radio, CobbaHandset *handset,
    const uint8_t bits[148], uint64_t start_absolute_qs, int16_t out[336][2]) {
    static const float c0[16] = {
        0.0f, 0.00446348606f, 0.0284385729f, 0.103184855f,
        0.256065552f, 0.476375085f, 0.705961177f, 0.871291644f,
        0.929453645f, 0.871291644f, 0.705961177f, 0.476375085f,
        0.256065552f, 0.103184855f, 0.0284385729f, 0.00446348606f
    };
    static const float c1[8] = {
        0.0f, 0.00816373112f, 0.0284385729f, 0.0564158904f,
        0.0705463553f, 0.0564158904f, 0.0284385729f, 0.00816373112f
    };
    enum { N4 = 672 };
    int16_t x0[N4][2], x1[N4][2];
    memset(x0, 0, sizeof(x0));
    memset(x1, 0, sizeof(x1));

    /* NO precoding here: the resident DSP image derotates the free-running
     * C0 carrier (-90 deg/symbol, same derotator as its FCCH hunt path) and
     * slices residual signs absolutely.  Raw signs therefore decode to true
     * bits; any precoding (XOR or XNOR) lands in the residual as data and
     * decodes to a wrong cell (observed: SCH BSIC 62 instead of 5, MCU
     * abandons the cell, ROM4 guards fail).  This matches osmo-trx
     * modulateBurstLaurent bit-for-bit: raw signs, free rotation, C1 from
     * signed C0.  Do NOT "fix" this to the exact-CPM convention — the local
     * gsm_gmsk 16-state demod implements the opposite (non-derotating)
     * convention and its verdict does not transfer to the DSP image. */
    /* C0 coefficients: one padded zero, 148 burst bits, one padded zero. */
    for (unsigned i = 0; i < 150u; i++) {
        unsigned p = 4u * i;
        int bit = (i == 0u || i == 149u) ? 0 : bits[i - 1u];
        int sign = bit ? 1 : -1;
        unsigned ph = p & 15u;
        x0[p][0] = (int16_t)(sign * rf_cos16[ph]);
        x0[p][1] = (int16_t)(sign * rf_cos16[(ph - 4u) & 15u]);
    }

    /* C1 phase coefficients, matching osmo-trx modulateBurstLaurent(). */
    /* Osmocom forms each C1 coefficient from the already signed C0
     * coefficient: c1 = c0 * j * phase.  The C0 sign is essential; using
     * only j*phase silently corrupts C1 whenever the associated raw bit is
     * zero.  The first coefficient uses bit 1 and the fixed start phase -1. */
    {
        int legacy_c1 = !radio->acquisition.sch_capture_armed && handset->c1legacy_presync;
        int sign = legacy_c1 ? 1 : (bits[1] ? 1 : -1);
        unsigned ph = (8u + 12u) & 15u;
        x1[8][0] = (int16_t)(sign * rf_cos16[ph]);
        x1[8][1] = (int16_t)(sign * rf_cos16[(ph - 4u) & 15u]);
    }
    for (unsigned i = 2u; i <= 148u; i++) {
        unsigned p = 4u * (i + 1u);
        int phase = ((bits[i - 1u] ^ bits[i - 2u]) ? 1 : -1);
        int legacy_c1 = !radio->acquisition.sch_capture_armed && handset->c1legacy_presync;
        int sign = legacy_c1 ? 1 :
                   (i < 148u ? (bits[i] ? 1 : -1) : -1);
        unsigned ph = (p + (phase > 0 ? 4u : 12u)) & 15u;
        x1[p][0] = (int16_t)(sign * rf_cos16[ph]);
        x1[p][1] = (int16_t)(sign * rf_cos16[(ph - 4u) & 15u]);
    }

    /* Normal queued bursts are sampled on the absolute even-QS lattice.
     * Their half-sample offset is therefore derived from the real burst
     * origin. DSP54_RF_WAVEPHASE remains the existing UNFAITHFULL diagnostic
     * override while SCH capture is armed. */
    unsigned decim_phase = rf_gmsk_laurent_sample_offset(
        radio, handset, start_absolute_qs);
    for (unsigned n = 0; n < 336u; n++) {
        unsigned k = 2u * n + decim_phase;
        float re = 0.0f, im = 0.0f;
        for (unsigned j = 0; j < 16u && j <= k; j++) {
            /* osmo-trx START_ONLY evaluates x[n-(L-1)+j] * h[j].
             * In causal-history notation x[n-j], the tap is L-1-j.
             * These tables are nearly but not exactly symmetric. */
            re += ((float)x0[k - j][0] / 32768.0f) * c0[15u - j];
            im += ((float)x0[k - j][1] / 32768.0f) * c0[15u - j];
        }
        for (unsigned j = 0; j < 8u && j <= k; j++) {
            re += ((float)x1[k - j][0] / 32768.0f) * c1[7u - j];
            im += ((float)x1[k - j][1] / 32768.0f) * c1[7u - j];
        }
        int32_t ri = (int32_t)(re * 24576.0f);
        int32_t ii = (int32_t)(im * 24576.0f);
        if (ri > 32767) ri = 32767; else if (ri < -32767) ri = -32767;
        if (ii > 32767) ii = 32767; else if (ii < -32767) ii = -32767;
        out[n][0] = (int16_t)ri;
        out[n][1] = (int16_t)ii;
    }
}

void rf_gmsk_laurent_2sps(CobbaRadio *radio, CobbaHandset *handset,
    const uint8_t bits[148], int16_t out[336][2])
{
    /* Compatibility form for legacy callers whose historical origin is 0. */
    rf_gmsk_laurent_2sps_at_qs(radio, handset, bits, 0u, out);
}

static int rf_bts_cbch_enabled(const GsmBtsState *bts)
{
    return bts->frozen && bts->cfg.ccch_conf == 0u &&
           (bts->cfg.bs_ag_blks_res & 7u) != 0u;
}

static int rf_bts_cbch_sample(const GsmBtsState *bts, CobbaRadio *radio,
                              CobbaHandset *handset, uint64_t air_qs,
                              uint32_t fn, unsigned pos, int16_t *sample)
{
    const unsigned origin = GSM_BTS_CBCH_TN * RF_SLOT_QS;
    unsigned block, burst;
    if (pos < origin || pos >= origin + RF_NORMAL_BURST_QS ||
        !rf_bts_cbch_enabled(bts) ||
        !gsm_bts_cbch_burst(fn, GSM_BTS_CBCH_TN, &block, &burst))
        return 0;

    /* Every block repeats bit-for-bit and every frame has an even number of
     * quarter symbols. Cache the waveform by training sequence and by the
     * two existing Laurent modulator settings that affect its samples. */
    static int16_t wave[GSM_BTS_CBCH_BLOCKS][4][336][2];
    static unsigned cached_mode = UINT_MAX;
    unsigned tsc = bts->cfg.bsic & 7u;
    unsigned legacy = !radio->acquisition.sch_capture_armed && handset->c1legacy_presync;
    unsigned offset = rf_gmsk_laurent_sample_offset(radio, handset, origin);
    unsigned mode = tsc | (legacy << 3) | (offset << 4);
    if (cached_mode != mode) {
        uint8_t blocks[GSM_BTS_CBCH_BLOCKS][GSM_BTS_SI_L2_BYTES];
        gsm_bts_cbch_cell_info_l2(blocks);
        for (unsigned i = 0; i < GSM_BTS_CBCH_BLOCKS; i++) {
            uint8_t coded[4][114];
            gsm_bcch_encode(blocks[i], coded);
            for (unsigned j = 0; j < 4u; j++) {
                uint8_t bits[148];
                gsm_normal_burst(coded[j], tsc, bits);
                rf_gmsk_laurent_2sps_at_qs(radio, handset, bits, origin, wave[i][j]);
            }
        }
        cached_mode = mode;
    }
    /* TN3 starts on an odd quarter symbol. Keep I/Q on the absolute air
     * lattice, including the leading half sample, as on other odd slots. */
    uint64_t start_qs = air_qs - (pos - origin);
    return gsm_gmsk_serial_sample_at_qs(wave[block][burst], 336u,
                                      start_qs, air_qs, sample) == 1;
}

/* Minimal BTS common-control fill.  The nine non-combined CCCH blocks in a
 * BCCH-Norm 51-multiframe start at these T3 values.  A block is four
 * consecutive normal bursts; the burst index is therefore derived from the
 * absolute air T3 within the block, never from the multiframe number. */
static const uint8_t g_bts_ccch_block_starts[9] = {
    6u, 12u, 16u, 22u, 26u, 32u, 36u, 42u, 46u
};

static int rf_bts_ccch_burst(uint32_t fn, unsigned *burst)
{
    unsigned t3 = (unsigned)(fn % 51u);
    for (unsigned block = 0; block < 9u; block++) {
        unsigned start = g_bts_ccch_block_starts[block];
        if (t3 >= start && t3 < start + 4u) {
            if (burst)
                *burst = t3 - start;
            return 1;
        }
    }
    return 0;
}


/* An opt-in carrier-occupancy source for non-TS0 slots.  Keep it separate from
 * the scheduled common-control cache: the latter is part of the camp contract
 * and must remain byte/waveform-identical when this discriminator is enabled. */

/* Dummy-init folded into cobba_page.c (Phase 9.8y). */

/* Continuous-sampler folded into cobba_page.c (Phase 9.8y). */

/* Dedicated SDCCH idle is an empty network-originated LAPDm UI frame, not
 * the Paging Fill payload used by the opt-in generic carrier source above.
 * Keep a separate waveform/cache so enabling the assigned bearer does not
 * alter that older diagnostic contract.  The exact 03 03 01 + 20*2B frame is
 * also used by the repository's ROM6 network-side dedicated filler. */

/* Idle-init folded into cobba_page.c (Phase 9.8y). */

/* Fill an otherwise idle downlink SDCCH/8 block with a standards-shaped
 * normal burst.  This is an air-source fallback only: all explicit BTS
 * providers (FACCH/SACCH/UA/LU/Release/DISC/SDCCH/TCH) run before it in
 * rf_generate_sample().  The predicate is deliberately limited to the
 * independently clocked BTS, its frozen configuration, and the atomically
 * frozen BTS/IA assignment.  It does not consult handset lock state, native
 * epochs, capture/replay state, descriptors, DSP RAM/PCs, call state, or a
 * host/source cursor.
 *
 * SDCCH/8 downlink blocks start at the canonical 51-multiframe T3 positions
 * above.  Match the explicit bearer providers' TN-relative capture origin:
 * 56 quarter-symbols of leading margin, then the 336-complex-sample shaped
 * waveform.  The remaining slot interval is the GSM guard/unused tail. */
/* Assigned-idle sampler folded into cobba_page.c (Phase 9.8u). */

/* Paging + BTS air samples moved to cobba_page.c (Phase 9.8l). */
void rf_bts_ccch_init(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs);

/* DISC air sampler folded into cobba_page.c (Phase 9.8u). */

/* Snapshot the frozen wire config into the Phase-7 cell identity type.
 * Field-for-field copy (layouts are intentionally identical); the builders
 * in gsm/bts consume GsmBtsConfig so SI assembly no longer reaches into
 * the RF runtime struct directly. Public for HLE engines (Phase 8.3). */
/* Config-snapshot folded into cobba_config.c (Phase 9.8y). */

/* Build the SACCH/8 block belonging to subslot 0 in the real 102-frame
 * SDCCH/8 multiplex.  SACCH carries a two-octet L1 header followed by a
 * LAPDm UI frame; SI5 and SI6 are the mandatory serving-cell information. */
/* SACCH-SI build folded into cobba_bearer.c (Phase 9.9d). */

/* SACCH-prepare folded into cobba_page.c (Phase 9.8y). */

/* Emit the downlink SACCH/8 schedule for assigned subslot 0.  The existing
 * UA/LU/Release handlers remain first in rf_generate_sample(), so a queued
 * transaction response owns its exact block and cannot be overwritten by
 * SACCH filling. */
/* SACCH air sampler folded into cobba_page.c (Phase 9.8u). */
int rf_bts_sacch_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, int bts_locked, uint32_t fn, uint32_t pos, uint16_t arfcn,
                        int16_t *direct_sample);
int rf_bts_tch_sacch_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, int bts_locked, uint32_t fn, uint32_t pos, uint16_t arfcn,
                        int16_t *direct_sample);
int rf_bts_assigned_idle_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, int bts_on, uint32_t fn, uint32_t pos,
                                uint16_t arfcn, int16_t *direct_sample);

// === Synthesizer tap ====================================================================
// RE'd from the 5110 mask ROM (fn 0x3FFB RX / 0x4006 TX, live-dump constants):
//
//   A = ARFCN;  A += [0x216B]        ; divider offset (measured 0x13A6 = 5030)
//   if ([0x216A] & 2) call 0x4049    ; packing 1  (16-bit word, tag bits 1:0 = 3)
//   if ([0x216A] & 4) call 0x402E    ; packing 2  (dual-modulus, prescaler 64)
//   if (AR2 == 49) { port(0x31) = AL; port(0x32) = AH; }   else queue the pair
//
// packing 2 (0x402E, the one this build uses — [0x216A] measured 0x0004):
//   Q = N >> 6 ; R = N & 63 ; word = (Q << 7) | R ; word.high |= 0x0030
// packing 1 (0x4049):
//   word = ((N << 3) & 0xFE00) | ((N << 2) & 0xFC) | 3
//
// Sanity check on the offset: ARFCN 1 -> N 5031 at a 200 kHz raster = 1006.2 MHz first
// LO = 935.2 MHz (GSM900 downlink ARFCN 1) + 71.0 MHz IF. That is the 5110's RX IF, so
// the constant really is a synthesizer divider and not a scratch value.
/* Synth programming moved to cobba_synth.c (Phase 9.8x). */

/* Same-cell return anchor: measurement-excursion suspend + post-TCH-release
 * re-lock repair.
 *
 * An unassigned departure from validated on-cell timing suspends instead of
 * resetting: bts_locked and the timing-map valid flag survive the dwell,
 * and the re-lock otherwise exists only via hunt→SCH→align_sch —
 * which never runs on a same-cell return.  After a TCH release the phone
 * scans off the serving cell and back, so every post-reset P04 latches
 * UNLOCKED with 0 published and follow-on AGCH assignments install but are
 * never heard (6110 MT answer-then-dead).  The DSP needs no re-kick: the
 * idle program runs throughout.
 *
 * The anchor snapshots a departure from validated on-cell timing: leaving
 * the serving carrier while locked with the timing map current (the
 * cobba_rf_timing_map_current validity check is the guard).  The suspend
 * drops nothing — fields and the BTS clock survive — so a return whose
 * recorded cell/epoch/phase still matches live timing only confirms the
 * retained state.  A blind restore previously drifted
 * 5110/6110 standby on stale mappings, so an absent or mismatched anchor
 * restores nothing: the return arm still rephases and the hunt + SCH
 * handoff own the re-lock as before.  Departures from untuned/off-cell
 * state record nothing.  An assigned return with an armed anchor means an
 * AGCH installed while away (unheard, so unconfirmed): the same intact
 * timing check then also releases the phone-side claim and restores the
 * lock, so idle TS0 captures resume for the next attempt. */
static struct {
    int armed;
    uint16_t arfcn;
    uint8_t bts_source;
    uint32_t bts_epoch;
    uint32_t phase_qs;
    uint32_t rpf;
} rf_same_cell_anchor;

static void rf_same_cell_anchor_record(const GsmBtsState *bts,
                                       const CobbaRadio *radio,
                                       int bts_on, uint32_t bts_phase_qs,
                                       uint16_t arfcn)
{
    rf_same_cell_anchor.armed = 1;
    rf_same_cell_anchor.arfcn = arfcn;
    rf_same_cell_anchor.bts_source = (uint8_t)(bts_on != 0);
    rf_same_cell_anchor.bts_epoch = bts->epoch;
    rf_same_cell_anchor.phase_qs = bts_phase_qs;
    rf_same_cell_anchor.rpf = (uint32_t)(unsigned)radio->acquisition.rpf;
}

static int rf_same_cell_anchor_intact(const GsmBtsState *bts,
                                      const CobbaRadio *radio,
                                      int bts_on, uint32_t bts_phase_qs,
                                      uint16_t arfcn)
{
    return rf_same_cell_anchor.armed &&
           arfcn == bts->cfg.arfcn &&
           rf_same_cell_anchor.arfcn == bts->cfg.arfcn &&
           bts->frozen && bts->epoch != 0u &&
           rf_same_cell_anchor.bts_source == (uint8_t)(bts_on != 0) &&
           rf_same_cell_anchor.bts_epoch == bts->epoch &&
           rf_same_cell_anchor.phase_qs == bts_phase_qs &&
           rf_same_cell_anchor.rpf != 0u &&
           rf_same_cell_anchor.rpf ==
               (uint32_t)(unsigned)radio->acquisition.rpf;
}

/* Lifetime boundary for the departure anchor (forward-declared near the top
 * of this file): a fresh RF runtime has no prior acquisition, so disarm. */
static void rf_same_cell_anchor_disarm(void)
{
    rf_same_cell_anchor.armed = 0;
}

/* In-flight BCCH dwell holdover.  The timed-output path flickers the
 * synthesizer constantly (serving-cell, measurement, and unmodeled-count
 * tunes several times per frame), so no continuity- or validation-gated
 * content gate survives the dwell: on this path the SCH handoff never
 * runs, so the serving lock is never set and the timing map never
 * validates, even though the DSP firmware itself camps and dwells on the
 * frozen cell for thousands of frames.  The live drain then mixes on-cell
 * bursts with noise.  This latch records demonstrated dwell airtime as
 * served words instead: while the synthesizer sits on the serving carrier,
 * every materialized word extends a streak that only a sustained departure
 * (a full multiframe of serves on a concrete other carrier) resets — the
 * flicker episodes, NO_MATCH parks, and untuned/dormant gaps leave it
 * alone.  A NO_MATCH drain that follows a real dwell — a multiframe of
 * cumulative on-cell serve — keeps serving the dwell carrier while the
 * drain is recent.  A hunt never builds the streak (brief visits; a
 * sustained sweep resets it), a genuine departure clears it after a
 * multiframe, and the hold expires a few frames past the last on-cell
 * word, so only the NO_MATCH episode that continues a demonstrated dwell
 * is held. */
#define COBBA_DWELL_STREAK_WORDS (51u * 5000u)
#define COBBA_DWELL_HOLD_FRAMES 16u
#define COBBA_DWELL_RESET_WORDS (51u * 5000u)
static struct {
    uint16_t carrier;
    uint32_t streak;
    uint32_t other_run;
    uint32_t last_fn;
} rf_dwell_holdover;

/* ROM6 BCCH dwell hold.  The ROM6 timed-output path never validates SCH, so
 * the P04 latch never fires and P27 BCCH reads land off the B window (the
 * B branch below never takes them): the 80/33 readout stays garbage and the
 * MCU never camps.  Once a genuine on-cell dwell reaches BCCH age (the DSP
 * has SCH-locked and is Viterbi-waiting), hold the BCCH branch open with a
 * genuine live-cell SI rotation so the misaligned reads still collect
 * decodable codewords.  One shot per tune; S/F/C (sync, PCH/AGCH) always
 * pass through untouched.  Non-PLUSSA topologies only (ROM6); ROM4 never
 * arms it. */
#define COBBA_BHOLD_DWELL_FN 900u
#define COBBA_BHOLD_LEN_WORDS 2000000u
static struct {
    uint16_t carrier;
    uint32_t first_fn;
    uint32_t hold_start_streak;
    uint32_t hold_idx;
    uint8_t armed;
    uint8_t active;
} rf_bhold = { 0u, 0u, 0u, 0u, 1u, 0u };

static void rf_dwell_holdover_disarm(void)
{
    rf_dwell_holdover.carrier = 0u;
    rf_dwell_holdover.streak = 0u;
    rf_dwell_holdover.other_run = 0u;
    rf_dwell_holdover.last_fn = 0u;
    rf_bhold.carrier = 0u;
    rf_bhold.first_fn = 0u;
    rf_bhold.hold_start_streak = 0u;
    rf_bhold.hold_idx = 0u;
    rf_bhold.armed = 1u;
    rf_bhold.active = 0u;
}

void cobba_rf_receiver_tune(CobbaRfOwner *o, uint16_t arfcn)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    int *bts_locked = o->bts_locked;
    uint64_t bts_emit_qs = *o->bts_emit_qs;
    int *ctsi_sync_pending = o->ctsi_sync_pending;
    int *ctsi_release_resync = o->ctsi_release_resync;
    int *master_dirty = o->rf_master_service_dirty;
    uint64_t *master_qs = o->rf_master_service_qs;
    int *master_valid = o->rf_master_service_valid;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (!radio->on || (arfcn > 1023u && arfcn != COBBA_RF_ARFCN_NO_MATCH))
        return;
    /* The synthesizer is handset-side RX state; the frozen assignment is
     * BTS-owned uplink receiver state.  Dedicated-mode neighbour measurements
     * may retune RX away from the serving carrier and back without releasing
     * the BTS assignment.  Only an unassigned handset retune starts a fresh
     * acquisition.  Native op02/release/BTS lifecycle edges remain the owners
     * of assignment replacement and clearing. */
    if (handset->synth_arfcn != arfcn &&
        !radio->rx_assignment.valid) {
        /* Departure from validated on-cell timing with no dedicated
         * assignment is a neighbour-measurement excursion, not a loss:
         * snapshot the anchor and SUSPEND instead of resetting, so the
         * camped serving state (lock, timing map, captures) survives the
         * dwell.  The synth gate keeps off-cell content out of the DSP
         * while away, and the BTS-side timeline/identity still fail closed
         * underneath: a cell that truly goes away drops the timeline or
         * its frozen config and the serving verdict follows.  The
         * same-cell return below confirms intact timing and re-arms TS0;
         * a return whose timing moved on resets through the fresh-hunt
         * path as before.  ARFCN-0 dwells are excluded: the resident task
         * walks the synth through immediate 1→0→1 micro-excursions during
         * the camp tune dance (all observed pre-dedicated), and anchoring
         * those re-times the camp (measured 28 qs RACH shift) and perturbs
         * the downstream scan schedule.  Genuine post-release scans leave
         * to traffic channels. */
        int excursion_suspends =
            handset->synth_arfcn == bts->cfg.arfcn &&
            bts->cfg.arfcn != 0u && bts->cfg.arfcn <= 1023u &&
            arfcn != 0u &&
            *bts_locked &&
            cobba_rf_timing_map_current(bts, radio, *bts_on, *bts_phase_qs);
        if (excursion_suspends)
            rf_same_cell_anchor_record(bts, radio, *bts_on, *bts_phase_qs,
                                       bts->cfg.arfcn);
        if (!excursion_suspends) {
            CobbaRfOwner cobba_owner = *o;
            cobba_owner.bts = bts;
            cobba_owner.radio = radio;
            cobba_owner.handset = handset;
            cobba_owner.observer = obs;
            cobba_owner.bts_on = bts_on;
            cobba_owner.bts_phase_qs = bts_phase_qs;
            cobba_owner.ctsi_oracle = ctsi_oracle;
            cobba_owner.ctsi_bcch_sch = ctsi_bcch_sch;
            cobba_owner.log_on = log_on;
            cobba_owner.lcg = lcg;
            cobba_owner.bts_locked = bts_locked;
            cobba_owner.bts_emit_qs = &(bts_emit_qs);
            cobba_owner.ctsi_sync_pending = ctsi_sync_pending;
            cobba_owner.ctsi_release_resync = ctsi_release_resync;
            cobba_owner.rf_master_service_dirty = master_dirty;
            cobba_owner.rf_master_service_qs = master_qs;
            cobba_owner.rf_master_service_valid = master_valid;
            cobba_rf_reset_acquisition(&cobba_owner);
        }
        /* Dwell-holdover arm/disarm.  A departure from the serving carrier
         * to NO_MATCH with validated on-cell timing latches the dwell
         * carrier for the drain that follows, even when the serving lock
         * has already decayed (the suspend above needs it, the reset below
         * clears the map flag, but the timing content still describes the
         * live frozen cell).  Any concrete-carrier tune ends the episode.
         * handset->synth_arfcn still holds the departure carrier here; the
         * commit at the end of this function publishes the new one. */
        /* A return dwell back onto the modeled cell re-arms TS0 acquisition:
         * a fresh hunt cleared the lock with no P03-close to seed the CTSI
         * epoch, so arm the pending TS0 return explicitly; a suspended
         * excursion kept the lock, so the re-arm just re-phases it.
         * Retunes onto any other carrier (dead-air scans) keep the
         * cleared state. */
        if (arfcn == bts->cfg.arfcn) {
            /* Same-cell return with intact timing: the departure anchor
             * still describes the live cell/epoch/phase, so restore (or,
             * after a suspended excursion, confirm) the lock and the map
             * flag.  Otherwise keep the cleared state for the SCH handoff. */
            if (rf_same_cell_anchor_intact(bts, radio, *bts_on, *bts_phase_qs,
                                           arfcn)) {
                *bts_locked = 1;
                radio->timing_map.valid = 1u;
            }
            rf_same_cell_anchor.armed = 0;
            CobbaRfOwner cobba_owner2 = *o;
            cobba_owner2.bts = bts;
            cobba_owner2.radio = radio;
            cobba_owner2.handset = handset;
            cobba_owner2.observer = obs;
            cobba_owner2.bts_on = bts_on;
            cobba_owner2.bts_phase_qs = bts_phase_qs;
            cobba_owner2.ctsi_oracle = ctsi_oracle;
            cobba_owner2.ctsi_bcch_sch = ctsi_bcch_sch;
            cobba_owner2.log_on = log_on;
            cobba_owner2.lcg = lcg;
            cobba_owner2.bts_locked = bts_locked;
            cobba_owner2.ctsi_sync_pending = ctsi_sync_pending;
            cobba_owner2.ctsi_release_resync = ctsi_release_resync;
            cobba_rf_ctsi_ts0_return_arm(&cobba_owner2, 1);
        }
    }
    else if (handset->synth_arfcn != arfcn &&
             arfcn == bts->cfg.arfcn &&
             bts->cfg.arfcn != 0u && bts->cfg.arfcn <= 1023u &&
             rf_same_cell_anchor.armed) {
        /* Assigned same-cell return after an unassigned departure: an AGCH
         * delivered while the receiver was away installed an assignment the
         * handset never heard (the synth was off-cell, so no SCH commit
         * could confirm it).  With intact timing, release the phone-side
         * claim (locked) so idle TS0 captures resume instead of serving
         * the unheard SDCCH slot, and restore the lock with the surviving
         * map.  A suspended excursion retains the lock through the dwell,
         * so the release no longer keys on a cleared lock: intact timing
         * alone gates it, and the anchor still proves the CTSI mapping
         * never moved.  The BTS uplink reservation (valid) is untouched,
         * and no reset or rephase runs.  Valid must stay: clearing it as
         * well stops P04 publication right after the return (measured:
         * last CAPDUMP is the return frame), so the DSP hears nothing
         * further.  The stale valid-but-unlocked claim left behind is
         * instead neutered at the P03 arm gate, which lets idle TS0 images
         * through while it stands.  A return whose timing drifted keeps
         * its state for the handoff; dedicated-mode excursions never arm
         * the anchor, so established calls are untouched. */
        if (rf_same_cell_anchor_intact(bts, radio, *bts_on, *bts_phase_qs,
                                       arfcn)) {
            radio->rx_assignment.locked = 0;
            *bts_locked = 1;
            radio->timing_map.valid = 1u;
        }
        rf_same_cell_anchor.armed = 0;
    }
    handset->synth_arfcn = arfcn;
}

uint16_t cobba_rf_receiver_channel(CobbaRfOwner *o)
{
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    return rf->handset.synth_arfcn;
}

/* Resolve the exact receiver channel used by rf_generate_sample() before it
 * updates lastch. Each FIFO word records this at its own production point. */
static uint16_t rf_resolve_sample_source_arfcn(
    GsmBtsState *bts, CobbaHandset *handset, uint32_t lastch,
    uint16_t cell_arfcn)
{
    uint16_t arfcn;
    /* A known oscillator selection outside modeled carriers is explicit,
     * not a stale tap. Neither diagnostic tap selection nor legacy held/BTS
     * fallback may turn it back into a coherent carrier. */
    if (handset->synth_arfcn == COBBA_RF_ARFCN_NO_MATCH)
        return COBBA_RF_ARFCN_NO_MATCH;
    arfcn = handset->synthtap ? handset->synth_arfcn : cell_arfcn;

    if (handset->chforce >= 0)
        arfcn = (uint16_t)handset->chforce;
    // Values that are not ARFCNs at all (the cell tap goes stale mid-hunt:
    // measured 30488, 12614, 7950, 2114, ...) mean "no retune" — hold the
    // last valid channel, exactly as the RF module keeps its synthesizer
    // setting until reprogrammed.
    // UNFAITHFULL: with no held channel, dormant-tune (0xFFFF) falls back to
    // the configured BTS ARFCN, though receiver tuning is unproven. Faithfully
    // derive/retain the RX PLL channel from observed synth programming and
    // gate coherent content on a known match. Pre-install (cfg 0) stays quiet.
    if (arfcn > 1023u) {
        if (lastch <= 1023u)
            arfcn = (uint16_t)lastch;
        else if (handset->synth_arfcn == 0xFFFFu &&
                 bts->cfg.arfcn >= 1u && bts->cfg.arfcn <= 1023u)
            arfcn = bts->cfg.arfcn;
        else
            arfcn = 0u;
    }
    return arfcn;
}

uint16_t cobba_rf_sample_source_arfcn(CobbaRfOwner *o,
                                     uint16_t cell_arfcn)
{
    CobbaRfState *rf;

    if (!o || !o->state)
        return 0xFFFFu;
    rf = o->state;
    /* The diagnostic transport pattern is not generated from the RF model. */
    if (rf->observer.transport_pattern)
        return 0xFFFFu;
    return rf_resolve_sample_source_arfcn(
        &rf->bts, &rf->handset, rf->lastch, cell_arfcn);
}

static void rf_producer_observe(
    CobbaRfSampleObserverContext *context, GsmBtsState *bts,
    CobbaRadio *radio, int bts_on, int bts_locked, uint32_t fn,
    uint32_t pos, uint64_t air_qs, uint16_t arfcn,
    unsigned provider, unsigned hit, unsigned sdcch_hit,
    unsigned dedicated_subprovider, unsigned dedicated_hit,
    uint16_t sample)
{
    CobbaRfProducerDecision event;
    const GsmBtsRxAssignment *assignment;
    const GsmBtsSdcchDlState *sdcch;
    unsigned slot_pos = UINT16_MAX;
    const GsmBtsSdcchDl *record;

    if (!context || !context->producer_observer || !bts || !radio)
        return;
    memset(&event, 0, sizeof event);
    assignment = &radio->rx_assignment;
    sdcch = &bts->sdcch_dl;
    record = &sdcch->pub;
    event.fn = fn;
    event.pos = pos;
    event.source_qs = air_qs;
    event.provider = (uint8_t)provider;
    event.dedicated_subprovider = (uint8_t)dedicated_subprovider;
    event.dedicated_hit = dedicated_hit ? 1u : 0u;
    event.hit = hit ? 1u : 0u;
    event.sample = sample;
    event.assignment_locked = assignment->locked ? 1u : 0u;
    event.config_frozen = assignment->config_frozen ? 1u : 0u;
    event.assignment_generation = assignment->generation;
    event.config_epoch = assignment->config_epoch;
    event.tn = assignment->tn;
    event.sdcch_start_qs = sdcch->start_qs;
    event.sdcch_end_qs = sdcch->end_qs;
    if (record->tn < 8u && pos >= (unsigned)record->tn * 625u)
        slot_pos = pos - (unsigned)record->tn * 625u;
    event.slot_pos = slot_pos < UINT16_MAX ? (uint16_t)slot_pos : UINT16_MAX;
    event.sdcch_eligible = (uint8_t)(
        (sdcch->valid || sdcch->pub.history_valid) && bts->frozen &&
        bts_on && bts_locked && assignment->valid &&
        assignment->locked && assignment->config_frozen &&
        assignment->generation != 0u &&
        assignment->generation == bts->assignment_generation &&
        assignment->generation == record->assignment_generation &&
        assignment->config_epoch != 0u &&
        assignment->config_epoch == record->cfg_epoch &&
        assignment->config_epoch == bts->epoch &&
        assignment->arfcn == arfcn && assignment->arfcn == record->arfcn &&
        assignment->bsic == record->bsic &&
        assignment->channel_type == (uint8_t)(8u + record->subslot) &&
        assignment->tn == record->tn &&
        assignment->subslot == record->subslot &&
        assignment->tsc == record->tsc &&
        assignment->arfcn == bts->cfg.arfcn &&
        assignment->bsic == bts->cfg.bsic);
    event.sdcch_span = (uint8_t)(event.sdcch_eligible &&
        air_qs >= sdcch->start_qs && air_qs < sdcch->end_qs);
    event.sdcch_fallback = (uint8_t)(event.sdcch_span && !sdcch_hit);
    event.source_arfcn = arfcn;
    /* The producer callback is chronological: it fires from the generator
     * before the word enters the circular FIFO.  Latch only the first event
     * for the bridge's pending block; never recover it later by sorting the
     * FIFO's modulo-frame positions (which reverses a 4999 -> 0 boundary). */
    if (context->producer_latch_pending &&
        !context->producer_latch_seen) {
        Dsp54RfSignalJoinProducer *latch = &context->producer_latch;

        latch->source_qs = event.source_qs;
        latch->source_arfcn = event.source_arfcn;
        latch->source_fn = event.fn;
        latch->source_pos = event.pos;
        latch->lane = rf_serial_lane(radio, event.pos & 1u);
        if (event.provider == COBBA_RF_PRODUCER_TRANSPORT)
            latch->physical = 0u;
        context->producer_latch_seen = 1u;
    }
    context->producer_observer(context->producer_opaque, &event);
}

uint16_t rf_generate_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, int *bts_locked, uint64_t *bts_emit_qs, int *ctsi_sync_pending, int ctsi_release_resync, uint32_t bts_lock_fn, uint64_t bts_lock_read, int *master_dirty, uint64_t *master_qs, int *master_valid, uint32_t *transport_seq, uint32_t *transport_last_seq, uint32_t *lastch, unsigned *phase, unsigned *parity, unsigned *nlog, uint16_t cell_arfcn, char *sample_lane, CobbaRfSampleObserverContext *producer_context) {
    unsigned selected_provider = COBBA_RF_PRODUCER_TONE;
    unsigned selected_hit = 0u;
    unsigned sdcch_hit = 0u;
    unsigned dedicated_subprovider = COBBA_RF_DEDICATED_NONE;
    unsigned dedicated_hit = 0u;
    uint32_t producer_fn = radio->fn;
    uint32_t producer_pos = radio->last_sched_pos;
    uint64_t producer_air_qs = *bts_emit_qs + (uint64_t)*bts_phase_qs;
    if (sample_lane) *sample_lane = '-';
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    *transport_last_seq = UINT32_MAX;
    if (obs->transport_pattern) {
        /* Full-period affine sequence with alternating high-bit whitening.  It
         * spans signed 16-bit values and makes drops, duplicates and I/Q swaps
         * immediately visible.  The diagnostic sequence has its own counter;
         * in BTS mode it must not turn nreads back into a read-driven air clock. */
        uint32_t n = (*transport_seq)++;
        if (*bts_on)
            (*bts_emit_qs)++;
        else
            radio->nreads++;
        *transport_last_seq = n;
        uint16_t v = (uint16_t)(0x1357u + n * 0x9e37u);
        v = (uint16_t)(v ^ ((n & 1u) ? 0x8000u : 0u));
        rf_producer_observe(producer_context, bts, radio, *bts_on,
                            *bts_locked, radio->fn, radio->last_sched_pos,
                            producer_air_qs, 0xFFFFu,
                            COBBA_RF_PRODUCER_TRANSPORT,
                            1u, 0u, COBBA_RF_DEDICATED_NONE, 0u, v);
        return v;
    }
    uint16_t amp;
    // Channel selection. `DSP54_RF_CHTAP=synth` uses the synthesizer programming (the
    // physically right answer — see cobba_rf_synth). The default still uses the caller's
    // cell tap because the DSP's own tune path is dormant in the co-sim (measured: ONE
    // port-0x31 write in a 300M-step run), so a synth-only model would sit on the noise
    // floor forever and lose the working RSSI report.
    uint16_t arfcn = rf_resolve_sample_source_arfcn(
        bts, handset, *lastch, cell_arfcn);
    /* ROM6 capture-poison guard.  The DSP pipelines an unmodeled PLL count
     * (e.g. 4546/4400, resolving NO_MATCH) ahead of the demod drain of the
     * burst it just received on-cell: the timed-output sink retunes the
     * synthesizer before the P27 readout completes, and the live drain
     * below would substitute noise for the on-cell burst (garbage L3 in
     * the 80/33 readout, silent MCU).  NO_MATCH names known programming
     * outside the modeled channels, not affirmative evidence of departure:
     * while the receiver holds a validated lock on the frozen serving
     * cell, or a dwell streak demonstrating continuous on-cell serve (the
     * lock and timing map are never built on the timed-output path even
     * while the DSP camps for thousands of frames), evaluate
     * the content gates against that carrier so the drain keeps serving
     * the on-cell burst.  The hunt, which never dwells, and any concrete
     * other-carrier tune keep honest noise.  ROM4 never programs NO_MATCH,
     * so its path is untouched by construction. */
    /* Dwell-streak accounting: words materialized while the synthesizer
     * sits on the serving carrier extend the dwell streak (a carrier switch
     * restarts it).  NO_MATCH, untuned, and dormant words are neutral:
     * they neither grow the streak nor break the other-carrier run, so a
     * holdover episode and the tune flicker around it keep the demonstrated
     * dwell.  Only a sustained run of serves on a concrete other carrier
     * (a full multiframe — far longer than any flicker episode) resets it,
     * marking a genuine departure. */
    if (bts && bts->cfg.arfcn >= 1u && bts->cfg.arfcn <= 1023u) {
        if (handset->synth_arfcn == bts->cfg.arfcn) {
            if (rf_dwell_holdover.carrier != bts->cfg.arfcn) {
                rf_dwell_holdover.carrier = bts->cfg.arfcn;
                rf_dwell_holdover.streak = 0u;
            }
            if (rf_dwell_holdover.streak < UINT32_MAX)
                rf_dwell_holdover.streak++;
            rf_dwell_holdover.other_run = 0u;
            rf_dwell_holdover.last_fn = radio->fn;
        }
        else if (handset->synth_arfcn != COBBA_RF_ARFCN_NO_MATCH &&
                 handset->synth_arfcn != COBBA_RF_ARFCN_UNTUNED &&
                 handset->synth_arfcn != 0xFFFFu) {
            if (rf_dwell_holdover.other_run < UINT32_MAX)
                rf_dwell_holdover.other_run++;
            if (rf_dwell_holdover.other_run >= COBBA_DWELL_RESET_WORDS) {
                rf_dwell_holdover.carrier = 0u;
                rf_dwell_holdover.streak = 0u;
                rf_dwell_holdover.other_run = 0u;
                rf_dwell_holdover.last_fn = 0u;
            }
        }
        else {
            rf_dwell_holdover.other_run = 0u;
        }
    }
    /* Dwell-holdover consult: the NO_MATCH episode continues a demonstrated
     * dwell (a multiframe of cumulative on-cell serve) on the frozen
     * serving cell and is still inside the hold window.  Covers the
     * never-validated timed-output dwell the lock term below cannot see;
     * the lock term covers the suspended one.  Anything else (hunt parking,
     * concrete carrier, reconfigured cell, stale episode) falls through to
     * honest noise. */
    int rx_dwell_holdover =
        bts && rf_dwell_holdover.carrier == bts->cfg.arfcn &&
        bts->frozen && bts->epoch != 0u &&
        rf_dwell_holdover.streak >= COBBA_DWELL_STREAK_WORDS &&
        radio->fn >= rf_dwell_holdover.last_fn &&
        radio->fn - rf_dwell_holdover.last_fn <= COBBA_DWELL_HOLD_FRAMES;
    int rx_on_cell_fallback = handset->synth_arfcn == COBBA_RF_ARFCN_NO_MATCH &&
                              bts && (*bts_locked || rx_dwell_holdover) &&
                              bts->frozen &&
                              bts->cfg.arfcn >= 1u && bts->cfg.arfcn <= 1023u;
    uint16_t tune_arfcn = rx_on_cell_fallback ? bts->cfg.arfcn
                                              : handset->synth_arfcn;
    if (rx_on_cell_fallback)
        arfcn = bts->cfg.arfcn;
    /* ROM6 BCCH dwell-hold trigger.  Re-arm on every carrier change; dwell
     * age is last-on-cell-FN minus tune-start FN (FN-walk, not word count,
     * so a slow/stalling P27 drain still measures true dwell).  Fires once
     * per tune at BCCH age on a frozen serving cell, non-PLUSSA only; the
     * hold window below is streak-bounded and self-extinguishing. */
    if (rf_dwell_holdover.carrier != rf_bhold.carrier) {
        rf_bhold.carrier = rf_dwell_holdover.carrier;
        rf_bhold.first_fn = rf_dwell_holdover.last_fn;
        rf_bhold.armed = 1u;
        rf_bhold.active = 0u;
        rf_bhold.hold_idx = 0u;
    }
    if (rf_bhold.active &&
        (rf_dwell_holdover.carrier != (bts ? bts->cfg.arfcn : 0u) ||
         rf_dwell_holdover.streak - rf_bhold.hold_start_streak >=
             COBBA_BHOLD_LEN_WORDS))
        rf_bhold.active = 0u;
    if (rf_bhold.armed && !radio->legacy_rf_rx_window && bts && bts->frozen &&
        bts->epoch != 0u &&
        rf_dwell_holdover.carrier == bts->cfg.arfcn &&
        rf_dwell_holdover.last_fn >= rf_bhold.first_fn &&
        rf_dwell_holdover.last_fn - rf_bhold.first_fn >= COBBA_BHOLD_DWELL_FN) {
        rf_bhold.active = 1u;
        rf_bhold.armed = 0u;
        rf_bhold.hold_start_streak = rf_dwell_holdover.streak;
        rf_bhold.hold_idx = 0u;
    }
    if (rf_dwell_holdover.last_fn < rf_bhold.first_fn)
        rf_bhold.first_fn = rf_dwell_holdover.last_fn;
    /* NOTE: the B-hold fire/dwell trace lived here (TEMP-DIAG-REMOVE);
     * deleted to keep the RF path env-clean per the hotpath/rfbts gates.
     * b_hold itself is live logic consumed below. */
    int b_hold = rf_bhold.active && bts && bts->frozen &&
                 rf_dwell_holdover.carrier == bts->cfg.arfcn &&
                 tune_arfcn == bts->cfg.arfcn;
    /* Optional hardware-faithful frequency discriminator.  The network owns a
     * frozen BTS channel; until the RF PLL is on that channel, the receiver
     * sees only deterministic low-level incoherent I/Q, never a coherent
     * scheduled FCCH/SCH/BCCH burst attenuated to the noise floor.  The switch
     * is parsed once in rf_lazy(); this comparison deliberately leaves the
     * immutable BTS clock and all scheduler bookkeeping below untouched. */
    int incoherent_offchannel = rx_on_cell_fallback ? 0
        : cobba_rf_receiver_incoherent(handset, bts);
    int dbm = obs->noise_dbm;
    if (obs->raw_amp >= 0) amp = (uint16_t)obs->raw_amp;
    else {
        for (int i = 0; i < radio->ncells; i++)
            if (radio->cell_arfcn[i] == arfcn) { dbm = radio->cell_dbm[i]; break; }
        amp = rf_amp_for_dbm(obs, dbm);
    }
    if (incoherent_offchannel) {
        dbm = obs->noise_dbm;
        amp = rf_amp_for_dbm(obs, dbm);
    }
    if (arfcn != *lastch) {
            CobbaRfOwner cobba_owner = { 0 };
            cobba_owner.bts = bts;
            cobba_owner.radio = radio;
            cobba_owner.handset = handset;
            cobba_owner.observer = obs;
            cobba_owner.bts_on = bts_on;
            cobba_owner.bts_phase_qs = bts_phase_qs;
            cobba_owner.ctsi_oracle = ctsi_oracle;
            cobba_owner.ctsi_bcch_sch = ctsi_bcch_sch;
            cobba_owner.log_on = log_on;
            cobba_owner.lcg = lcg;
            cobba_owner.bts_locked = bts_locked;
            cobba_owner.bts_emit_qs = bts_emit_qs;
            cobba_owner.ctsi_sync_pending = ctsi_sync_pending;
            cobba_owner.ctsi_release_resync = &(ctsi_release_resync);
            cobba_owner.rf_master_service_dirty = master_dirty;
            cobba_owner.rf_master_service_qs = master_qs;
            cobba_owner.rf_master_service_valid = master_valid;

        /* The caller-provided tap can change during dedicated-mode neighbour
         * measurements just like the handset RX synthesizer above.  That
         * retunes the sampled downlink, but it cannot release the independent
         * frozen BTS uplink receiver assignment.  Native op02/release/BTS
         * lifecycle edges remain the only dedicated-assignment owners.
         * While a measurement excursion is suspended (departure anchor
         * armed by the synth commit above), the tap follows the same
         * excursion: skip the reset so the retained serving state survives
         * the dwell.  The commit owns the excursion lifecycle; an unarmed
         * tap change still resets exactly as before. */
        if (*lastch != 0xFFFFFFFFu &&
            !radio->rx_assignment.valid &&
            !rf_same_cell_anchor.armed)
            cobba_rf_reset_acquisition(&cobba_owner);
        *lastch = arfcn;
        *phase = 0; *parity = 0;
        *lcg = 0x1234567u ^ (arfcn * 2654435761u);
        if (*log_on && *nlog < 4096) { (*nlog)++;
            rf_trace_tune(arfcn, dbm, amp); }
    }
    int step = obs->tone_step;
    int direct = 0;
    int16_t direct_sample = 0;
    int bts_ua_active = 0;
    if (radio->acquisition.fcch_on) {
        uint64_t sched_read64 = *bts_on
                              ? *bts_emit_qs + (uint64_t)*bts_phase_qs
                              : (uint64_t)radio->nreads + radio->sync_advance;
        uint64_t rpf = (uint64_t)(unsigned)radio->acquisition.rpf;
        uint32_t pos = (uint32_t)(sched_read64 % rpf); // read index within the frame
        uint32_t rx_window_origin = radio->legacy_rf_rx_window ? 56u : 0u;
        radio->fn = (uint32_t)(sched_read64 / rpf);
        producer_fn = radio->fn;
        producer_pos = pos;
        producer_air_qs = sched_read64;
        if (*bts_on)
            (*bts_emit_qs)++;
        else
            radio->nreads++;
        radio->interval_reads++;
        char bt = gsm_ts0_sched(radio->fn % 51u);
        char bt0 = bt;
        /* Structured acquisition hold: once forced_reads reaches
         * forced_struct (and while unlocked), substitute the faithful GSM
         * 51-multiframe TS0 schedule addressed in held-sample terms for
         * the scheduled air type/position. One held frame advances one FN,
         * so F/S recur at their real every-10-frames cadence, BCCH blocks
         * land once per 51, and each BCCH block carries the next SI in the
         * 8-TC rotation. The F/S/B synthesis below is shared, so codewords
         * stay the genuine live-cell encodings. Earlier held reads stay
         * pure tone (the existing branch below); non-TS0 slots of SCH/BCCH
         * frames are tone-filled in-chain for hunt energy, while C/I
         * frames fall through to the same baseline scheduled air would
         * render. Restored with the air FN after synthesis. */
        uint32_t hold_saved_fn = radio->fn;
        int hold_struct = 0;
        int hold_fill = 0;
        if (radio->forced_fcch && radio->forced_struct && !*bts_locked &&
            radio->forced_reads >= radio->forced_struct) {
            uint32_t hold_pos = radio->forced_reads - radio->forced_struct;
            uint32_t hold_cyc = hold_pos / 255000u;
            uint32_t hold_off = (hold_pos / 5000u) % 51u;
            uint32_t hold_lpos = hold_pos % 5000u;
            if (radio->forced_reads == radio->forced_struct)
                radio->forced_fn0 = (radio->fn / 51u) * 51u;
            radio->fn = radio->forced_fn0 + hold_cyc * 51u + hold_off;
            pos = hold_lpos;
            bt = gsm_ts0_sched(hold_off);
            if ((bt == 'S' || bt == 'B') && hold_lpos >= 625u) {
                bt = 'D';
                hold_fill = 1;
            }
            bt0 = bt;
            hold_struct = 1;
        }
        if (obs->fill_fs && radio->capture_replay &&
            (bt == 'F' || bt == 'S' || bt == 'I'))
            bt = 'C';
        radio->last_burst = bt;
        radio->last_sched_pos = pos;
        /* Diagnostic speech playlist only: cached no-op unless TCHFILL_FR
         * loaded, otherwise at most one wave re-synthesis per 4-FN group. */
        /* The normal fixed-source path just reads the BTS publication.
         * An unprepared group keeps the established sample-time fallback. */
        int tch_ready = 0;
        if (radio->tch_audio.bound && radio->tch_audio.connected &&
            radio->tch_audio.mode == GSM_RADIO_TCH_AUDIO_FISH && radio->tch_audio.ready &&
            radio->tchfill.fr_group == radio->tch_audio.ready_group) {
            unsigned tch_mod = radio->fn % 26u;
            uint32_t tch_group = (radio->fn / 26u) * 6u +
                (tch_mod - (tch_mod >= 12u)) / 4u;
            tch_ready = radio->tchfill.fr_group == tch_group;
        }
        if (!tch_ready) {
            CobbaRfOwner cobba_owner2 = { 0 };
            cobba_owner2.bts = bts;
            cobba_owner2.radio = radio;
            cobba_owner2.handset = handset;
            cobba_owner2.observer = obs;
            cobba_owner2.bts_on = bts_on;
            cobba_owner2.bts_phase_qs = bts_phase_qs;
            cobba_owner2.ctsi_oracle = ctsi_oracle;
            cobba_owner2.ctsi_bcch_sch = ctsi_bcch_sch;
            cobba_owner2.log_on = log_on;
            cobba_owner2.lcg = lcg;
            cobba_rf_tchfill_advance(&cobba_owner2, radio->fn);
        }
        {
            const GsmBtsRxAssignment *fa = &radio->rx_assignment;
            CobbaRfOwner cobba_owner3 = { 0 };
            cobba_owner3.bts = bts;
            cobba_owner3.radio = radio;
            cobba_owner3.handset = handset;
            cobba_owner3.observer = obs;
            cobba_owner3.bts_on = bts_on;
            cobba_owner3.bts_phase_qs = bts_phase_qs;
            cobba_owner3.ctsi_oracle = ctsi_oracle;
            cobba_owner3.ctsi_bcch_sch = ctsi_bcch_sch;
            cobba_owner3.log_on = log_on;
                cobba_owner3.lcg = lcg;

            if (!radio->tchfill.on && !radio->tchfill.explicit_disable &&
                fa->valid && fa->locked && fa->config_frozen &&
                fa->channel_type == 1u && fa->subslot == 0u &&
                *bts_on && bts->frozen)
                cobba_rf_tchfill_enable(&cobba_owner3, fa->tsc);
        }
        int __ded_hit = 0;
        unsigned __ded_who = COBBA_RF_DEDICATED_NONE;
        /* CSD follows BTS admission and the frozen traffic assignment. */
        int traffic_lock = *bts_locked;
        if (gsm_bts_traffic_is_csd(&bts->traffic_assignment.pub,
                                   radio->rx_assignment.generation))
            traffic_lock = cobba_rf_rach_lock_valid(bts, *bts_on, traffic_lock);
        if (!__ded_hit &&
            (__ded_hit = rf_bts_facch_dl_sample(bts, radio, obs, *bts_on, traffic_lock, sched_read64, radio->fn, pos, arfcn,
                                                &direct_sample)))
            { __ded_who = COBBA_RF_DEDICATED_FACCH_DL; }
        if (!__ded_hit &&
            (__ded_hit = rf_bts_sacch_dl_sample(bts, radio, obs, *bts_on, traffic_lock, sched_read64, radio->fn, pos, arfcn,
                                                &direct_sample)))
            { __ded_who = COBBA_RF_DEDICATED_SACCH_DL; }
        if (!__ded_hit &&
            (__ded_hit = rf_bts_ua_sample(bts, radio, obs, *bts_on, sched_read64, radio->fn, pos, arfcn,
                                          &direct_sample)))
            { __ded_who = COBBA_RF_DEDICATED_UA; }
        if (!__ded_hit &&
            (__ded_hit = rf_bts_lu_accept_sample(bts, radio, obs, *bts_on, sched_read64, radio->fn, pos, arfcn,
                                                 &direct_sample)))
            { __ded_who = COBBA_RF_DEDICATED_LU_ACCEPT; }
        if (!__ded_hit &&
            (__ded_hit = rf_bts_release_sample(bts, radio, obs, *bts_on, sched_read64, radio->fn, pos, arfcn,
                                               &direct_sample)))
            { __ded_who = COBBA_RF_DEDICATED_RELEASE; }
        if (!__ded_hit &&
            (__ded_hit = rf_bts_disc_sample(bts, radio, obs, *bts_on, sched_read64, radio->fn, pos, arfcn,
                                            &direct_sample)))
            { __ded_who = COBBA_RF_DEDICATED_DISC; }
        CobbaRfOwner cobba_owner4 = { 0 };
        cobba_owner4.bts = bts;
        cobba_owner4.radio = radio;
        cobba_owner4.handset = handset;
        cobba_owner4.observer = obs;
        cobba_owner4.bts_on = bts_on;
        cobba_owner4.bts_phase_qs = bts_phase_qs;
        cobba_owner4.ctsi_oracle = ctsi_oracle;
        cobba_owner4.ctsi_bcch_sch = ctsi_bcch_sch;
        cobba_owner4.log_on = log_on;
        cobba_owner4.lcg = lcg;
        cobba_owner4.bts_locked = bts_locked;
        if (!__ded_hit &&
            (__ded_hit = cobba_rf_sdcch_dl_sample(&cobba_owner4, sched_read64, radio->fn, pos, arfcn,
                                                  &direct_sample)))
            { __ded_who = COBBA_RF_DEDICATED_SDCCH_DL; }
        if (__ded_hit) {
            /* A dedicated response owns only its exact physical TN/burst
             * windows; common-control and unstolen traffic gaps remain
             * untouched elsewhere. */
            direct = 1;
            bts_ua_active = 1;
            selected_provider = COBBA_RF_PRODUCER_DEDICATED;
            selected_hit = 1u;
            dedicated_hit = 1u;
            dedicated_subprovider = __ded_who;
            sdcch_hit = __ded_who == COBBA_RF_DEDICATED_SDCCH_DL;
        }
        else if (rf_bts_sacch_sample(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg, *bts_locked, radio->fn, pos, arfcn,
                                     &direct_sample) ||
                 rf_bts_tch_sacch_sample(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg, *bts_locked, radio->fn, pos, arfcn,
                                     &direct_sample)) {
            direct = 1;
            bts_ua_active = 1;
            selected_provider = COBBA_RF_PRODUCER_SACCH;
            selected_hit = 1u;
        }
        else if (rf_bts_tchfill_sample(bts, radio, handset, *bts_on, traffic_lock, sched_read64, radio->fn, pos, arfcn,
                                       &direct_sample)) {
            direct = 1;
            bts_ua_active = 1;
            selected_provider = COBBA_RF_PRODUCER_TCH_FILL;
            selected_hit = 1u;
        }
        else if (*bts_on && bts->frozen &&
                 rf_bts_assigned_idle_sample(bts, radio, handset, *bts_on,
                                              radio->fn, pos, arfcn,
                                              &direct_sample)) {
            /* An assigned SDCCH owns its idle bursts as well as explicit
             * signalling. TS0 capture padding can extend into adjacent TN1;
             * it must not overwrite the beginning of this physical burst. */
            direct = 1;
            selected_provider = COBBA_RF_PRODUCER_ASSIGNED_IDLE;
            selected_hit = 1u;
        }
        else if (*bts_on && !hold_struct &&
                 (tune_arfcn == bts->cfg.arfcn || tune_arfcn == 0xFFFFu) &&
                 arfcn == bts->cfg.arfcn &&
                 rf_bts_cbch_sample(bts, radio, handset, sched_read64,
                                    radio->fn, pos, &direct_sample)) {
            direct = 1;
            selected_provider = COBBA_RF_PRODUCER_CBCH;
            selected_hit = 1u;
        }
        else if (bt == 'F' && pos == 0u) {
            /* This is an observed transmitted FCCH edge, not a lookup made by
             * the handset correction path.  SCH prediction uses only this
             * edge plus the fixed one-frame FCCH->SCH relationship. */
            radio->acquisition.last_fcch_qs = sched_read64;
            radio->acquisition.last_fcch_valid = 1;
        }
        if (*log_on && pos == 0 && *nlog < 4096) {
            (*nlog)++;
            rf_trace_frame(radio->fn, bt ? bt : '-',
                           (unsigned long long)sched_read64);
        }
        // The FCCH tone rotation is FIXED BY THE DETECTOR, not chosen: the hunt ISR's
        // 8-tap FIR (0x330C-0x3322) accumulates even port words into A and odd into B and
        // emits ONE complex word pair per SYMBOL (32 reads = 16 complex in, 8 complex out
        // — a 2:1 decimation), then the correlator at 0x332B-0x3342 consumes 4 of those
        // complex outputs as
        //     re = I0 + Q1 - I2 - Q3 ,  im = Q0 - I1 - Q2 + I3
        // which is exactly "multiply sample k by (-j)^k and sum" = a coherent derotation
        // of -90 degrees PER SYMBOL. So the tone it integrates to DC is +1/4 turn per
        // symbol (+67.7 kHz, the textbook FCCH). Our `step` is in 1/16 turns per COMPLEX
        // SAMPLE and there are 2 samples per symbol, so step = +2. (The old 14 = -2 gave
        // -1/4 turn per symbol; against a -90 deg/symbol derotator that alternates +-1 and
        // sums to zero — measured: [0x1344] never incremented once in a 300M run.)
        // DSP54_RF_FCCHSTEP=<k> overrides for A/B.
        /* UNFAITHFULL legacy capture-derived origin: handset capture arming
         * moves transmitted SCH from 0 to 56 quarter symbols, even with the
         * independent BTS enabled. Separate the handset capture window from
         * BTS airtime before removing this dependency. The historical offset
         * aligned correlator peaks; it does not establish transmitter timing.
         * The explicit diagnostic override also applies while unarmed. */
        unsigned sch_burst_q = radio->acquisition.sch_capture_armed ? 56u : 0u;
        if (handset->sch_burst_q_set)
            sch_burst_q = (unsigned)handset->sch_burst_q;
        /* A dedicated response is already a complete physical sample for this
         * exact FN/TN window.  Do not let the TS0/default source chain below
         * replace it merely because the same frame is F/S/B/C or idle. */
        if (direct) {
            /* Keep the settled waveform selected above. */
        }
        else if (radio->forced_fcch && !hold_struct) {
            step = radio->acquisition.fcch_step;
            radio->forced_fcch--;
            radio->forced_reads++;
        }
        else if (bt == 'F' && pos < (uint32_t)radio->acquisition.fcch_len &&
                 (bts->cfg.arfcn < 1u || bts->cfg.arfcn > 1023u ||
                  tune_arfcn == bts->cfg.arfcn ||
                  tune_arfcn == 0xFFFFu)) step = radio->acquisition.fcch_step;
        else if (hold_struct && bt == 'F' &&
                 (bts->cfg.arfcn < 1u || bts->cfg.arfcn > 1023u ||
                  tune_arfcn == bts->cfg.arfcn ||
                  tune_arfcn == 0xFFFFu)) {
            /* Structured-hold FCCH guard: the burst window above carries the
             * tone; the guard period and idle slots are exact-zero air — the
             * same isolated-channel baseline a scheduled FCCH frame falls
             * through to.  Full-frame hold tone carried no energy variation
             * for the resident hunt peak-tracker to trip on, so its
             * correlator never fired.  Explicit zero here also wins over the
             * pre-lock lab-cell tone hold below, which would otherwise
             * refill the guard on a dormant-tune receiver. */
            direct_sample = 0;
            direct = 1;
        }
        else if (bt == 'S' &&
                 !radio->acquisition.sch_capture_armed &&
                 handset->sch_burst_q_set &&
                 (bts->cfg.arfcn < 1u || bts->cfg.arfcn > 1023u ||
                  tune_arfcn == bts->cfg.arfcn ||
                  tune_arfcn == 0xFFFFu) &&
                 pos < sch_burst_q) {
            /* Hunt-phase placement guard: with an explicit pre-sync origin,
             * the leading margin is exact-zero air (the same isolated-channel
             * baseline the BCCH branch emits below its 56 origin), winning
             * over tone holds and refills exactly like the framed FCCH
             * guard.  Inert unless the override is set while unarmed. */
            direct_sample = 0;
            direct = 1;
        }
        /* UNFAITHFULL legacy extent: handset capture arming also extends the
         * transmitted SCH window from 592 to 672 quarter symbols on the
         * independent BTS path. Capture margins belong in the receiver window,
         * separately from BTS airtime. */
        else if (bt == 'S' &&
                 (bts->cfg.arfcn < 1u || bts->cfg.arfcn > 1023u ||
                  tune_arfcn == bts->cfg.arfcn ||
                  tune_arfcn == 0xFFFFu) &&
                 pos >= sch_burst_q &&
                 pos < ((radio->acquisition.sch_capture_armed ||
                         handset->sch_burst_q_set) ?
                        672u + sch_burst_q :
                        592u)) {
            /* Feed SCH through the same BT=0.3 two-pulse Laurent GMSK model
             * as normal bursts.  The former rectangular-MSK phase steps had
             * the right symbols but the wrong pulse response, so the resident
             * synchronization equalizer rejected virtually every burst. */
            static uint32_t sb_fn = UINT32_MAX;
            static unsigned sb_mode = UINT32_MAX;
            static int16_t sb_wave[336][2];
            unsigned mode = (radio->acquisition.sch_capture_armed ? 1u : 0u) |
                            (handset->wavephase_set ? (unsigned)handset->wavephase << 2 : 0u) |
                            (handset->c1legacy_presync ? 8u : 0u);
            if (sb_fn != radio->fn || sb_mode != mode) {
                sb_fn = radio->fn;
                sb_mode = mode;
                uint8_t bits[148];
                gsm_sch_burst(radio->fn, bts->cfg.bsic, bits);
                rf_sch_provenance_record(bts, radio, obs, *bts_locked, *bts_phase_qs, bts_lock_fn, bts_lock_read, *ctsi_sync_pending, sched_read64, radio->fn, pos);
                /* Differential precoding now lives inside
                 * rf_gmsk_laurent_2sps_at_qs (true-bits contract); the old
                 * call-site XOR diagnostic is gone — it would double-precode. */
                rf_gmsk_laurent_2sps(radio, handset, bits, sb_wave);
            }
            /* The Calypso SCH window is intentionally wider than the air
             * burst: OsmocomBB documents a 23-symbol margin on each side
             * (L1_SB_MARGIN_Q = 23*4) and subtracts 23 from the DSP TOA.
             * Place the shaped burst after that leading margin.  Acquisition
             * retains its already-proven origin until the real SCH capture is
             * armed. */
            unsigned wave_pos = pos - sch_burst_q;
            unsigned cs = wave_pos >> 1;
            unsigned component = wave_pos & 1u;
            int16_t i = sb_wave[cs][0], q = sb_wave[cs][1];
            switch (radio->acquisition.iqmode) {
            case 1: direct_sample = component ? i : q;  break; /* Q,I */
            case 2: direct_sample = component ? q : -i; break; /* -I,Q */
            case 3: direct_sample = component ? -q : i; break; /* I,-Q */
            case 4: direct_sample = component ? -q : -i; break; /* -I,-Q */
            case 5: direct_sample = component ? -i : -q; break; /* -Q,-I */
            case 6: direct_sample = component ? -i : q; break; /* Q,-I */
            case 7: direct_sample = component ? i : -q; break; /* -Q,I */
            default: direct_sample = component ? q : i; break; /* I,Q */
            }
            direct = 1;
        }
        /* Broadcast energy follows the tuned carrier, not the acquisition
         * lock: the BTS transmits BCCH regardless of handset state, and a
         * scanning receiver dwells on-channel while still unlocked — gating
         * content on the lock starved every unlocked scan dwell of SI (no
         * LAI, no RACH) while SCH (lock-free) kept working.  The lock still
         * owns P04 publish timing; content only needs the synth on-carrier.
         * A settled lock survives a measurement excursion (see reset), but
         * the camped cell's bursts must not leak into the excursion's
         * off-channel reads — nor into a differently-tuned receiver.  An
         * UNPROGRAMMED synth (0xFFFF: direct-API and dormant-tune flows that
         * never call receiver_tune) keeps the old behavior — only a synth
         * programmed to a different carrier suppresses. */
        else if (((radio->acquisition.xcch_on ||
                   (*bts_on &&
                    (tune_arfcn == bts->cfg.arfcn ||
                     tune_arfcn == 0xFFFFu))) &&
                  bt == 'B' && pos >= rx_window_origin &&
                  pos < rx_window_origin + 672u) ||
                 (b_hold && bt != 'S' && bt != 'F' && bt != 'C')) {
            if (obs->transport_bcch) {
                uint32_t n = (*transport_seq)++;
                uint16_t v = (uint16_t)(0x1357u + n * 0x9e37u);
                *transport_last_seq = n;
                v = (uint16_t)(v ^ ((n & 1u) ? 0x8000u : 0u));
                rf_producer_observe(producer_context, bts, radio, *bts_on,
                                    *bts_locked, radio->fn, pos,
                                    sched_read64, 0xFFFFu,
                                    COBBA_RF_PRODUCER_TRANSPORT,
                                    1u, 0u, COBBA_RF_DEDICATED_NONE, 0u, v);
                return v;
            }
            /*
             * Frames 2..5 are one complete BCCH control block.  Until this branch
             * existed the scheduler advertised `B`, but the sample source fell
             * through to noise for all four bursts: the resident xCCH decoder had
             * literally never been given a BCCH codeword.
             *
             * Broadcast the same coherent GSM-900 system-information set used by the
             * registering ROM-4 HLE oracle.  The eight-TC schedule is the BCCH-Norm
             * mapping across consecutive 51-frame multiframes; selecting here changes
             * only the air payload, not the proven capture/modulation/DSP path.
             *
             * L2 payloads come from the centralized Phase-7 builders
             * (gsm_bts_si*_l2) fed by a snapshot of the frozen cell config;
             * coding/modulation below is untouched.
             */
            static uint8_t si_l2[4][23];
            static int16_t nb_wave[4][4][336][2];
            static unsigned ready_epoch = UINT_MAX;
            if (ready_epoch != bts->epoch) {
                GsmBtsConfig cfg;
                cobba_rf_bts_config_snapshot(bts, &cfg);
                gsm_bts_si1_l2(&cfg, si_l2[0]);
                gsm_bts_si2_l2(&cfg, si_l2[1]);
                gsm_bts_si3_native_l2(&cfg, si_l2[2]);
                if (rf_bts_cbch_enabled(bts))
                    gsm_bts_si4_cbch_l2(&cfg, si_l2[3]);
                else
                    gsm_bts_si4_l2(&cfg, si_l2[3]);
                for (unsigned si = 0; si < 4u; si++) {
                    uint8_t coded[4][114];
                    gsm_bcch_encode(si_l2[si], coded);
                    for (unsigned b = 0; b < 4u; b++) {
                        uint8_t bits[148];
                        gsm_normal_burst(coded[b], bts->cfg.bsic, bits);
                        rf_gmsk_laurent_2sps(radio, handset, bits, nb_wave[si][b]);
                    }
                }
                ready_epoch = bts->epoch;
            }
            /* A logical BCCH request is metadata from the receiver.  An
             * independent BTS chooses the payload from the absolute air FN;
             * the request cannot reposition or rewrite the network schedule. */
            uint32_t logical_fn = (*bts_on && *bts_locked)
                                ? radio->fn
                                : (radio->bcch_fn_valid ? radio->bcch_fn : radio->fn);
            unsigned tc = (unsigned)((logical_fn / 51u) & 7u);
            unsigned si = gsm_bts_si_bcch_tc(tc);
            /* ROM6 dwell-hold override.  A genuine in-window B keeps its own
             * FN-derived indices; a hold-taken read walks a genuine live-cell
             * SI rotation (same nb_wave codewords the normal path serves),
             * advancing one word per hold-served read so the DSP collects
             * consecutive decodable bursts despite the off-window timing. */
            unsigned hold_lane = pos & 1u;
            int hold_override = b_hold && !(bt == 'B' &&
                                            pos >= rx_window_origin &&
                                            pos < rx_window_origin + 672u);
            if (hold_override) {
                tc = (unsigned)((rf_bhold.hold_idx / 2688u) & 7u);
                si = gsm_bts_si_bcch_tc(tc);
            }
            /* Diagnostic only: replay one known-good BCCH payload across all
             * traffic-channel counters to separate codeword sensitivity from
             * capture/equalizer lifecycle.  Production leaves the resident
             * FN→SI mapping untouched. */
            if (handset->force_si_valid)
                si = (unsigned)handset->force_si;
            unsigned burst = (unsigned)(radio->fn % 51u) - 2u;
            if (hold_override)
                burst = (unsigned)((rf_bhold.hold_idx % 2688u) / 672u);
            /* Receiver-window origin is topology-derived; waveform position
             * zero follows the start of this physical receive interval. */
            if (handset->xcchmap_on && pos == rx_window_origin &&
                rf_bcch_trace_window_contains(obs, radio->fn)) {
                static unsigned map_n;
                map_n++;
                if (map_n <= 64u)
                    rf_trace_xcchmap_burst(radio->fn, pos, logical_fn,
                                           tc, si, burst);
            }
            unsigned cs = (pos - rx_window_origin) >> 1;
            if (hold_override) {
                cs = (unsigned)((rf_bhold.hold_idx % 672u) >> 1);
                hold_lane = rf_bhold.hold_idx & 1u;
                rf_bhold.hold_idx++;
            }
            direct_sample = nb_wave[si][burst][cs][hold_lane];
            direct = 1;
            selected_provider = COBBA_RF_PRODUCER_BCCH;
            selected_hit = 1u;
        }
        else if (*bts_on && bt == 'C' &&
                 (tune_arfcn == bts->cfg.arfcn ||
                  tune_arfcn == 0xFFFFu) &&
                 rf_bts_agch_serves_pos(radio, pos) &&
                 (({ int __agch_hit = rf_bts_agch_sample(bts, radio, obs, *bts_on,
                                                    radio->fn, pos,
                                                    &direct_sample);
                    __agch_hit; }))) {
            /* A queued Immediate Assignment answers this handset's own
             * decoded RACH, which already proves sync: serve it without
             * the serving lock.  Measurement excursions clear the RX lock
             * between the SCH handoff that camped the phone and the grant
             * it is waiting for; gating the grant on the lock makes the
             * phone miss every IA and re-RACH forever.  The sample path
             * never marks delivery; rf_agch_service() does that at the
             * timeline crossing. */
            direct = 1;
            selected_provider = COBBA_RF_PRODUCER_AGCH;
            selected_hit = 1u;
        }
        /* Scheduled C-frame air follows the BTS frame independently of
         * handset synchronization. Receiver tuning and receive/capture gates
         * still determine which physical samples reach the DSP. */
        else if (*bts_on && bt == 'C' &&
                 (tune_arfcn == bts->cfg.arfcn ||
                  tune_arfcn == 0xFFFFu) &&
                 (!radio->legacy_rf_rx_window || *bts_locked) &&
                 pos >= rx_window_origin &&
                 pos < rx_window_origin + 672u) {
            unsigned burst = 0;
            int page_hit = rf_bts_page_sample(bts, radio, *bts_on, radio->fn, pos, &direct_sample);
            if (page_hit) {
                /* A queued Paging Request Type 1 owns its subscriber paging
                 * block the same way; rf_page_service() marks delivery. */
            } else {
                int have_ccch_burst;
                if (obs->fill_fs && radio->capture_replay &&
                    (bt0 == 'F' || bt0 == 'S' || bt0 == 'I')) {
                    /* UNFAITHFULL: the explicit fill discriminator has no real
                     * CCCH block boundary to inherit on these frames. Keep its
                     * historical four-frame diagnostic sequence local to the
                     * substituted F/S/I image; it must not override the real
                     * CCCH block map. */
                    burst = (unsigned)(radio->fn & 3u);
                    have_ccch_burst = 1;
                } else {
                    have_ccch_burst = rf_bts_ccch_burst(radio->fn, &burst);
                }
                if (!have_ccch_burst) {
                    /* gsm_ts0_sched() labels the non-F/S/B/I remainder C;
                     * the explicit table above decides which of those frames
                     * actually carry a CCCH block. If no real page or CCCH
                     * payload owns this C0 interval, the configured-carrier
                     * dummy helper may supply its physical idle burst. */
                    direct_sample = 0;
                    if (!handset->noise_force && handset->continuous_carrier &&
                        bts->frozen && arfcn == bts->cfg.arfcn &&
                        (tune_arfcn == bts->cfg.arfcn ||
                         tune_arfcn == 0xFFFFu))
                        (void)rf_bts_continuous_sample(
                            bts, radio, handset, obs, *bts_on, radio->fn,
                            pos, &direct_sample);
                } else {
                    rf_bts_ccch_init(bts, radio, handset, obs);
                    /* The explicit diagnostic shift is relative to the
                     * zero-origin air waveform, not a receiver margin. */
                    int64_t relative_pos = (int64_t)pos -
                                           (int64_t)rx_window_origin -
                                           (int64_t)obs->ccch_pos_shift;
                    if (relative_pos >= 0 && relative_pos < 672) {
                        unsigned wave_pos = (unsigned)relative_pos;
                        unsigned cs = wave_pos >> 1;
                        int16_t (*fs_wave)[336][2] = NULL;
                        if (obs->fill_fs && radio->capture_replay &&
                            (bt0 == 'F' || bt0 == 'S') &&
                            obs->ccch_fillfsbyte != obs->ccch_fillbyte)
                            fs_wave = radio->ccch_fs_wave;
                        direct_sample = fs_wave
                            ? fs_wave[burst][cs][wave_pos & 1u]
                            : radio->ccch_wave[burst][cs][wave_pos & 1u];
                    }
                }
            }
            direct = 1;
            selected_provider = COBBA_RF_PRODUCER_CCCH;
            selected_hit = 1u;
        }
        /* GSM TS 45.002 §6.5.1(i) dummy bursts follow the absolute BTS
         * frame/timeslot phase. Keep this after every scheduled provider so
         * real TS0 payloads take priority; the helper leaves guard intervals
         * empty. */
        else if (!handset->noise_force && *bts_on && bts->frozen &&
                 (tune_arfcn == bts->cfg.arfcn ||
                  tune_arfcn == 0xFFFFu) &&
                 !radio->legacy_rf_rx_window &&
                 arfcn == bts->cfg.arfcn &&
                 rf_bts_continuous_sample(bts, radio, handset, obs, *bts_on, radio->fn, pos, &direct_sample)) {
            /* The helper follows absolute FN/position, preserves special
             * TS0 frames, and leaves the GSM guard interval at zero. */
            direct = 1;
            selected_provider = COBBA_RF_PRODUCER_CONTINUOUS;
            selected_hit = 1u;
        }
        else if (handset->noise_force) {
            /* Explicit impairment mode.  A deterministic noise realization is
             * useful for receiver testing, but is not the neutral ingestion
             * baseline: its repeatable false candidates can dominate the
             * resident peak history. */
            step = -1;
        }
        else if (hold_fill) {
            /* Structured-hold tone fill for non-TS0 slots of SCH/BCCH
             * frames. Dedicated branches above still win when armed. */
            step = radio->acquisition.fcch_step;
        }
        else if (*bts_on && !*bts_locked &&
                 handset->synth_arfcn == 0xFFFFu &&
                 bts->frozen && bts->epoch != 0u) {
            /* UNFAITHFULL pre-lock lab-cell hold: an untuned receiver gets
             * a synthetic FCCH tone rather than its programmed RF input.
             * A dormant-tune receiver (synth never
             * programmed) runs no sweep to land it on the BCCH carrier, so
             * the exact-zero baseline below would starve its hunt of the
             * energy a real swept search always finds.  Hold the FCCH tone
             * here — the same tester-cell input the FCCH inject models
             * explicitly — until lock, tune, or an explicit impairment
             * takes over.  Narrow by construction: locked, tuned,
             * uninstalled, BTS-off, and noise-forced flows keep the
             * exact-zero baseline. */
            step = radio->acquisition.fcch_step;
        }
        else {
            /* Ideal isolated-channel baseline.  Only explicitly scheduled
             * bursts are present; unused air is exactly zero. */
            direct_sample = 0;
            direct = 1;
        }
        if (hold_struct) {
            radio->fn = hold_saved_fn;
            radio->forced_fcch--;
            radio->forced_reads++;
        }
    }
    if (incoherent_offchannel && !bts_ua_active &&
        handset->synth_arfcn != 0xFFFFu) {
        /* The scheduler above still advances the immutable air clock and keeps
         * burst provenance current, but its coherent waveform must not escape
         * an off-channel RF tap.  A never-programmed (0xFFFF) front end keeps
         * the deliberate pre-lock serve, and assignment-authorized dedicated
         * windows keep their coherent bursts (the BTS transmits regardless
         * of UE tune); every other off-channel dwell — idle scans, neighbor
         * excursions, and the unmatched selector — hears honest noise. */
        direct = 0;
        step = -1;
        amp = rf_amp_for_dbm(obs, obs->noise_dbm);
    }
    if (direct) {
        /* UNFAITHFULL legacy fixed gain shortcut: no delivered gain register
         * controls this historical post-acquisition level adjustment.
         * FCCH acquisition runs at the hunt gain.  Once synchronization has
         * armed the scheduled-burst path, this model applies the observed
         * PLUSSA/COBBA post-acquisition gain boundary: carrying the hunt level
         * through the resident STH ...,2 preprocessing overdrives SCH/xCCH by
         * exactly four.  The settled level is derived from the selected RF
         * amplitude so RF_FS/raw dBm changes remain coherent.  BURSTAMP remains
         * an explicit A/B override of this modeled analog transition; the exact
         * silicon gain register/control bit is unresolved. */
        uint16_t direct_amp = amp;
        if (radio->acquisition.agc_settled && !handset->rx_gain_valid)
            direct_amp = obs->burst_amp >= 0
                       ? (uint16_t)obs->burst_amp
                       : (uint16_t)(((uint32_t)amp * RF_POST_ACQ_GAIN_Q15) >> 15);
        int32_t sample = ((int32_t)direct_sample * (int32_t)direct_amp) >> 15;
        /* Diagnostic for the COBBA ADC common-mode contract.  The resident
         * calibration subtracts independent I/Q offsets before its mode-2
         * FIR; a zero-centred synthetic ADC therefore leaves a large false
         * DC component.  Keep this post-sync/SCH-only until measurement
         * establishes whether these offsets belong in the default model. */
        if (radio->last_burst == 'S' && radio->acquisition.sch_capture_armed) {
            if (radio->last_sched_pos & 1u) {
                if (handset->schdc_q_set)
                    sample += (int32_t)handset->schdc_q;
            } else if (handset->schdc_i_set) {
                sample += (int32_t)handset->schdc_i;
            }
        }
        /* Burst-boundary RX-gain latch (delivery, not model).  The DSP
         * programs the RX gain asynchronously on its own hunt cadence;
         * applying a program the instant it arrives tears an in-flight
         * Viterbi burst (observed: a 4096->2048 program landing mid-SCH
         * halves the second-half level, 46dB->11dB half-burst SNR,
         * undecodable).  Hardware latches gain to burst/strobe
         * boundaries, so hold the active gain across a contiguous
         * S/B/C burst window (one FN, pos<672) and adopt newly
         * programmed gain at window/frame boundaries.  Same wave, same
         * programmed values, only boundary-aligned in time. */
        static uint32_t latch_fn = UINT32_MAX;
        static uint32_t latch_pos = 0u;
        static char latch_burst = '-';
        static uint32_t latch_gain_q15 = 32768u;
        static int latch_gain_valid = 0;
        int latch_continue =
            (producer_fn == latch_fn) &&
            (producer_pos >= latch_pos) &&
            (producer_pos < 672u) &&
            (latch_burst == 'S' || latch_burst == 'B' ||
             latch_burst == 'C') &&
            (radio->last_burst == latch_burst);
        int live_valid = handset->rx_gain_valid ? 1 : 0;
        if (!latch_continue || live_valid != latch_gain_valid) {
            latch_gain_q15 = handset->rx_gain_q15;
            latch_gain_valid = live_valid;
        }
        latch_fn = producer_fn;
        latch_pos = producer_pos;
        latch_burst = radio->last_burst ? radio->last_burst : '-';
        int16_t scaled;
        if (latch_gain_valid) {
            int64_t latched =
                (int64_t)sample * (int64_t)latch_gain_q15 / 32768;
            /* ROM6 STH gain restores the measured dedicated burst level
             * when the programmed analog gain sits at its lowest ordinal.
             * The handset's BCCH/CCCH configuration ends the boost even
             * while the BTS retains the assignment for its release timer. */
            if (radio->rx_assignment.valid && radio->rx_assignment.locked &&
                !rf_native_channel_idle_configured(radio))
                latched *= 16;
            if (latched > 32767)
                latched = 32767;
            else if (latched < -32768)
                latched = -32768;
            scaled = (int16_t)latched;
        } else {
            if (sample > 32767)
                sample = 32767;
            else if (sample < -32768)
                sample = -32768;
            scaled = (int16_t)sample;
        }
        if (radio->last_burst == 'S' && radio->acquisition.sch_capture_armed &&
            handset->schsample_on) {
            static unsigned schsample_n;
            schsample_n++;
            if (schsample_n <= 800u)
                rf_trace_schsamp(schsample_n, radio->fn,
                                 radio->last_sched_pos,
                                 (radio->last_sched_pos & 1u) ? 'Q' : 'I',
                                 scaled);
        }
        if (sample_lane)
            *sample_lane = rf_serial_lane(radio, radio->last_sched_pos & 1u);
        rf_producer_observe(producer_context, bts, radio, *bts_on,
                            *bts_locked, producer_fn, producer_pos,
                            producer_air_qs, arfcn, selected_provider,
                            selected_hit, sdcch_hit, dedicated_subprovider,
                            dedicated_hit, (uint16_t)scaled);
        return (uint16_t)scaled;
    }
    if (step < 0) {                     // white-noise source (A/B reference)
        if (sample_lane && radio->acquisition.fcch_on)
            *sample_lane = rf_serial_lane(radio, radio->last_sched_pos & 1u);
        if (radio->acquisition.fcch_on) amp = rf_amp_for_dbm(obs, obs->noise_dbm);
        int32_t u = rf_noise_sample(lcg);
        uint16_t scaled = (uint16_t)cobba_rf_adc_scale(
            handset, (u * (int32_t)amp) >> 15);
        rf_producer_observe(producer_context, bts, radio, *bts_on,
                            *bts_locked, producer_fn, producer_pos,
                            producer_air_qs, arfcn, COBBA_RF_PRODUCER_NOISE,
                            1u, sdcch_hit, dedicated_subprovider,
                            dedicated_hit, scaled);
        return scaled;
    }
    // Constant-envelope tone: even read = I = A*cos, odd read = Q = A*sin, then advance.
    // The diagnostic IQ modes permute/sign those axes with the same mapping as the
    // SCH branch above: the radio presents the same (I,Q) pair and only the port-0x27
    // serialization differs. The hunt correlator consumes this tone, so hunt-phase
    // presentation A/B (order swap, rotation, sign) must reach it here; mode 0 is
    // bit-identical to the historical serialization.
    int16_t ti = rf_cos16[*phase & 15u], tq = rf_cos16[(*phase - 4u) & 15u];
    int16_t c;
    switch (radio->acquisition.iqmode) {
    case 1: c = *parity ? ti : tq;  break; /* Q,I */
    case 2: c = *parity ? tq : -ti; break; /* -I,Q */
    case 3: c = *parity ? -tq : ti; break; /* I,-Q */
    case 4: c = *parity ? -tq : -ti; break; /* -I,-Q */
    case 5: c = *parity ? -ti : -tq; break; /* -Q,-I */
    case 6: c = *parity ? -ti : tq; break; /* Q,-I */
    case 7: c = *parity ? ti : -tq; break; /* -Q,I */
    default: c = *parity ? tq : ti; break; /* I,Q */
    }
    if (sample_lane) *sample_lane = rf_serial_lane(radio, *parity);
    if (*parity) *phase = (*phase + (unsigned)step) & 15u;
    *parity ^= 1u;
    uint16_t scaled = (uint16_t)cobba_rf_adc_scale(
        handset, ((int32_t)c * (int32_t)amp) >> 15);
    rf_producer_observe(producer_context, bts, radio, *bts_on,
                        *bts_locked, producer_fn, producer_pos,
                        producer_air_qs, arfcn, COBBA_RF_PRODUCER_TONE,
                        1u, sdcch_hit, dedicated_subprovider,
                        dedicated_hit, scaled);
    return scaled;
}

/* Name the waveform component serialized on a port-0x27 word.  The normal
 * source is I,Q for even,odd waveform components; the diagnostic IQ modes
 * permute/sign those axes.  Sign does not change the physical lane name. */
/* Frame capture + clock moved to cobba_capture.c (Phase 9.8p). */

/* Quiet-block folded into cobba_capture.c (Phase 9.8y). */

static void cobba_rf_sample_result_finish(
    CobbaRfState *rf, CobbaRfSampleResult *sample)
{
    sample->fifo_dropped = rf->handset.fifo_dropped;
    sample->fifo_underruns = rf->handset.fifo_underruns;
    if (sample->value == 0u)
        sample->status |= COBBA_RF_SAMPLE_STATUS_ZERO;
}

static CobbaRfSampleResult cobba_rf_sample_result_complete(
    CobbaRfState *rf, CobbaRfSampleResult sample,
    CobbaRfSampleObserverContext *observer_context)
{
    if (observer_context)
        cobba_rf_sample_observer_emit(observer_context, rf, &sample);
    return sample;
}

static CobbaRfSampleResult cobba_rf_sample_impl(
    void *rf_opaque, uint16_t cell_arfcn,
    CobbaRfSampleObserverContext *observer_context)
{
    CobbaRfState *rf = (CobbaRfState *)rf_opaque;
    CobbaRfSampleResult sample;

    memset(&sample, 0, sizeof sample);
    sample.arfcn = cell_arfcn;
    sample.source_arfcn = 0xFFFFu;
    sample.capture_index = UINT32_MAX;
    sample.burst = '-';
    sample.lane = '-';
    /* UNFAITHFULL: admitted input needs no receiver setup. The first read
     * must not lazily initialize radio/RX flags or the immutable air source. */
    if (!rf->handset.fifo_count ||
        !rf->handset.fifo_diagnostic_provider[rf->handset.fifo_head])
        rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    rf->handset.last_sample_from_fifo = 0;
    rf->handset.last_sample_empty = 0;
    rf->handset.last_sample_prov_valid = 0;
    rf->handset.last_sample_src_qs = 0;
    rf->handset.last_sample_src_fn = 0;
    rf->handset.last_sample_src_pos = 0;
    rf->handset.last_sample_src_block = 0;
    rf->handset.last_sample_capture_epoch = 0u;
    rf->handset.last_sample_capture_index = UINT32_MAX;
    rf->handset.last_sample_from_capture = 0;
    rf->handset.last_sample_src_burst = '-';
    rf->handset.last_sample_src_lane = '-';
    rf->handset.last_sample_prov_index = UINT_MAX;
    if (rf->handset.fifo_count != 0u) {
        unsigned before = rf->handset.fifo_count;
        unsigned head = rf->handset.fifo_head;
        unsigned diagnostic = rf->handset.fifo_diagnostic_provider[head] != 0u;
        uint16_t value = rf->handset.fifo[rf->handset.fifo_head];
        sample.fcch_already_observed =
            rf->handset.fifo_fcch_already_observed[head];
        rf->handset.fifo_fcch_already_observed[head] = 0u;
        sample.source_arfcn = rf->handset.fifo_src_arfcn[head];
        rf->handset.fifo_head = (rf->handset.fifo_head + 1u) % RF_FIFO_WORDS;
        rf->handset.fifo_count--;
        rf->handset.last_sample_capture_epoch =
            rf->handset.fifo_src_capture_epoch[head];
        rf->handset.last_sample_capture_index =
            rf->handset.fifo_src_capture_index[head];
        rf->handset.last_sample_from_capture =
            rf->handset.fifo_src_from_capture[head] ? 1 : 0;
        /* Capture-image provenance is transport state even with diagnostics
         * disabled.  Live-stream words carry it only when the optional
         * ledger populated this FIFO entry. */
        if (!diagnostic && rf->handset.fifo_src_burst[head]) {
            rf->handset.last_sample_src_qs = rf->handset.fifo_src_qs[head];
            rf->handset.last_sample_src_fn = rf->handset.fifo_src_fn[head];
            rf->handset.last_sample_src_pos = rf->handset.fifo_src_pos[head];
            rf->handset.last_sample_src_block = rf->handset.fifo_src_block[head];
            rf->handset.last_sample_src_burst = rf->handset.fifo_src_burst[head]
                                        ? rf->handset.fifo_src_burst[head] : '-';
            rf->handset.last_sample_src_lane = rf->handset.fifo_src_lane[head]
                                       ? rf->handset.fifo_src_lane[head] : '-';
            rf->handset.last_sample_prov_valid = 1;
        }
        if (!diagnostic &&
            (rf->observer.fifo_trace_left || rf->observer.fifoprov_armed)) {
            rf->handset.last_sample_prov_index = rf->observer.fifo_trace_index;
            rf->observer.fifo_trace_index++;
            /* The consumer-scoped mode-2 ledger is deliberately finite: one
             * SCH xCCH capture is 23 blocks (736 words).  Stop carrying
             * provenance into later receive windows once that exact consumer
             * vector has been observed; otherwise subsequent retries/windows
             * look like a continuation of the first capture.  Keep the last
             * sample's metadata live for the PORTR observer below. */
            if ((rf->observer.fifoprov_mode2 || rf->observer.fifoprov_xcch) &&
                rf->observer.fifoprov_armed &&
                rf->observer.fifo_trace_total != 0u &&
                rf->observer.fifo_trace_index >= rf->observer.fifo_trace_total) {
                rf->observer.fifoprov_armed = 0;
                rf->observer.fifo_trace_left = 0;
            }
        }
        if (!diagnostic && rf->observer.fifo_trace_left) {
            rf_trace_fifotrace_sample(rf->observer.fifo_trace_frame,
                                      (rf->observer.fifo_trace_total ? rf->observer.fifo_trace_total : 672u) -
                                          rf->observer.fifo_trace_left,
                                      value, before, rf->handset.fifo_count,
                                      rf->radio.fn, rf->radio.last_sched_pos,
                                      rf->radio.last_burst ? rf->radio.last_burst : '-',
                                      (unsigned long long)rf->handset.fifo_src_qs[head],
                                      rf->handset.fifo_src_fn[head],
                                      rf->handset.fifo_src_pos[head],
                                      rf->handset.fifo_src_burst[head]
                                          ? rf->handset.fifo_src_burst[head] : '-');
            rf->observer.fifo_trace_left--;
        }
        if (rf->observer.ua_trace_on && rf->handset.last_sample_prov_valid) {
            rf_sacch_dl_consume_source(&rf->bts, &rf->observer, rf->handset.last_sample_src_qs,
                                       rf->handset.last_sample_src_burst);
        }
        rf->handset.last_sample_from_fifo = 1;
        sample.value = value;
        sample.reason = COBBA_RF_SAMPLE_REASON_FIFO;
        sample.source = rf->handset.last_sample_from_capture
                      ? COBBA_RF_SAMPLE_SOURCE_CAPTURE
                      : COBBA_RF_SAMPLE_SOURCE_FIFO;
        sample.source_qs = rf->handset.last_sample_src_qs;
        sample.source_fn = rf->handset.last_sample_src_fn;
        sample.source_pos = rf->handset.last_sample_src_pos;
        sample.source_block = rf->handset.last_sample_src_block;
        sample.capture_epoch = rf->handset.last_sample_capture_epoch;
        sample.capture_index = rf->handset.last_sample_capture_index;
        sample.status = COBBA_RF_SAMPLE_STATUS_FIFO;
        if (rf->handset.last_sample_prov_valid)
            sample.status |= COBBA_RF_SAMPLE_STATUS_PROVENANCE;
        if (rf->handset.last_sample_from_capture)
            sample.status |= COBBA_RF_SAMPLE_STATUS_CAPTURE;
        sample.burst = rf->handset.last_sample_src_burst;
        sample.lane = rf->handset.last_sample_src_lane;
        if (diagnostic) {
            sample.source = COBBA_RF_SAMPLE_SOURCE_DIAGNOSTIC;
            sample.status |= COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC |
                             COBBA_RF_SAMPLE_STATUS_PROVENANCE;
            sample.diagnostic_provider = rf->handset.fifo_diagnostic_provider[head];
            sample.diagnostic_window = rf->handset.fifo_diagnostic_window[head];
            sample.diagnostic_offset = rf->handset.fifo_diagnostic_offset[head];
            sample.source_qs = UINT64_MAX;
            sample.source_fn = UINT32_MAX;
            sample.source_pos = UINT32_MAX;
            sample.source_block = rf->handset.fifo_src_block[head];
            sample.burst = rf->handset.fifo_src_burst[head];
            sample.lane = rf->handset.fifo_src_lane[head];
        }
        cobba_rf_sample_result_finish(rf, &sample);
        return cobba_rf_sample_result_complete(rf, sample, observer_context);
    }
    /* Reads while the receiver is closed are transport observations, not
     * FIFO starvation.  In independent-BTS mode they must not synthesize a
     * direct sample either: only the peripheral block edge may expose air.
     * Exception: a locked TCH assignment.  The BTS keeps transmitting after
     * the assignment binds, but the DSP holds its stream switch shut across
     * the retune; real air does not stop for that switch, and the DSP's TCH
     * sync reads must see it to reopen.  While a locked TCH assignment is
     * installed, shut reads fall through to the live-air serve below.
     * SDCCH-shut reads keep the legacy RX_CLOSED behavior. */
    if (!rf->handset.rx_enabled &&
        !(rf->radio.rx_assignment.valid && rf->radio.rx_assignment.locked &&
          rf->radio.rx_assignment.config_frozen &&
          rf->radio.rx_assignment.channel_type == 1u &&
          rf->radio.rx_assignment.subslot == 0u && rf->bts_on &&
          rf->radio.on)) {
        rf->handset.last_sample_empty = 1;
        sample.reason = COBBA_RF_SAMPLE_REASON_RX_CLOSED;
        sample.source = COBBA_RF_SAMPLE_SOURCE_UNKNOWN;
        sample.status = COBBA_RF_SAMPLE_STATUS_RX_CLOSED;
        cobba_rf_sample_result_finish(rf, &sample);
        return cobba_rf_sample_result_complete(rf, sample, observer_context);
    }
    /* UNFAITHFULL: production P27 reads arrive through
     * dsp54_bridge_ports.c and can see RX open, an empty FIFO, and no
     * scheduled RF block edge yet (fifo_clocked is still false). This
     * fallback lets that DSP read call rf_generate_sample() and advance RF
     * scheduling outside the independent hardware edge. Keep it for this
     * reachable pre-clock window. The faithful path queues samples on the
     * CTSI RF edge via cobba_rf_clock_block()/cobba_rf_clock_scan_block();
     * P27 then consumes the FIFO or reports an underrun. Once the first edge
     * has clocked the FIFO, an empty read is already treated as an underrun. */
    if (rf->handset.fifo_clocked) {
        rf->handset.last_sample_empty = 1;
        rf->handset.fifo_underruns++;
        if (rf->observer.fifo_trace_left || rf->observer.fifoprov_armed) {
            rf->handset.last_sample_prov_index = rf->observer.fifo_trace_index;
            rf->observer.fifo_trace_index++;
        }
        if (rf->observer.fifo_trace_left) {
            rf_trace_fifotrace_underrun(rf->observer.fifo_trace_frame,
                                        (rf->observer.fifo_trace_total ? rf->observer.fifo_trace_total : 672u) -
                                            rf->observer.fifo_trace_left,
                                        rf->radio.fn, rf->radio.last_sched_pos,
                                        rf->radio.last_burst ? rf->radio.last_burst : '-');
            rf->observer.fifo_trace_left--;
        }
        sample.reason = COBBA_RF_SAMPLE_REASON_FIFO_UNDERRUN;
        sample.source = COBBA_RF_SAMPLE_SOURCE_UNKNOWN;
        sample.status = COBBA_RF_SAMPLE_STATUS_UNDERRUN;
        cobba_rf_sample_result_finish(rf, &sample);
        return cobba_rf_sample_result_complete(rf, sample, observer_context);
    }
    {
        uint32_t rpf = rf->radio.acquisition.rpf
                     ? (uint32_t)(unsigned)rf->radio.acquisition.rpf : 1u;

        /* Preserve the pre-read cursor for unsynchronized direct reads. The
         * typed result owns these coordinates even when no host observer is
         * attached; calculating them does not advance or select RF behavior. */
        sample.source_qs = rf->bts_on
                         ? rf->bts_emit_qs + (uint64_t)rf->bts_phase_qs
                         : (uint64_t)rf->radio.nreads + rf->radio.sync_advance;
        sample.source_fn = (uint32_t)(sample.source_qs / rpf);
        sample.source_pos = (uint32_t)(sample.source_qs % rpf);
        sample.burst = gsm_ts0_sched(sample.source_fn % 51u);
        if (!rf->observer.transport_pattern)
            sample.source_arfcn = rf_resolve_sample_source_arfcn(
                &rf->bts, &rf->handset, rf->lastch, cell_arfcn);
        sample.value = rf_generate_sample(
            &rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on,
            &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch,
            &rf->log_on, &rf->lcg, &rf->bts_locked, &rf->bts_emit_qs,
            &rf->ctsi_sync_pending, rf->ctsi_release_resync,
            rf->bts_lock_fn, rf->bts_lock_read,
            &rf->rf_master_service_dirty, &rf->rf_master_service_qs,
            &rf->rf_master_service_valid, &rf->transport_seq,
            &rf->transport_last_seq, &rf->lastch, &rf->phase, &rf->parity,
            &rf->nlog, cell_arfcn, &sample.lane, observer_context);
        sample.reason = COBBA_RF_SAMPLE_REASON_PRECLOCK_DIRECT;
        sample.source = COBBA_RF_SAMPLE_SOURCE_DIRECT;
        sample.status = COBBA_RF_SAMPLE_STATUS_DIRECT |
                        COBBA_RF_SAMPLE_STATUS_PROVENANCE;
        if (rf->radio.acquisition.fcch_on) {
            /* rf_generate_sample() owns the schedule edge. Read the
             * coordinates it committed instead of reconstructing the burst
             * label from the pre-call cursor; this preserves fill
             * substitutions and the configured I/Q serialization lane. */
            sample.source_fn = rf->radio.fn;
            sample.source_pos = rf->radio.last_sched_pos;
            sample.source_qs = (uint64_t)sample.source_fn *
                               (uint64_t)(rf->radio.acquisition.rpf
                                          ? (unsigned)rf->radio.acquisition.rpf
                                          : 1u) + sample.source_pos;
            sample.burst = rf->radio.last_burst
                         ? rf->radio.last_burst : '-';
        } else {
            /* Unsynchronized direct reads still have a monotonic receiver
             * cursor. Keep its frame position, but no scheduled burst label. */
            sample.burst = '-';
        }
        cobba_rf_sample_result_finish(rf, &sample);
        return cobba_rf_sample_result_complete(rf, sample, observer_context);
    }
}

uint16_t cobba_rf_sample(CobbaRfOwner *o, uint16_t cell_arfcn)
{
    return cobba_rf_sample_result(o, cell_arfcn, NULL).value;
}

CobbaRfSampleResult cobba_rf_sample_result(
    CobbaRfOwner *o, uint16_t cell_arfcn,
    CobbaRfSampleObserverContext *context)
{
    return cobba_rf_sample_result_at(o, cell_arfcn, context, NULL);
}

CobbaRfSampleResult cobba_rf_sample_result_at(
    CobbaRfOwner *o, uint16_t cell_arfcn,
    CobbaRfSampleObserverContext *context,
    const struct CobbaRfFcchTraceCoordinate *coordinate)
{
    (void)coordinate;
    return cobba_rf_sample_impl(o->state, cell_arfcn, context);
}

uint16_t cobba_rf_sample_with_observer(
    void *rf, uint16_t cell_arfcn,
    CobbaRfSampleObserverContext *context)
{
    return cobba_rf_sample_impl(rf, cell_arfcn, context).value;
}

int cobba_rf_last_sample_from_fifo(CobbaRfOwner *o)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    return handset->last_sample_from_fifo;
}

int cobba_rf_last_sample_empty(CobbaRfOwner *o)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    return handset->last_sample_empty;
}

int cobba_rf_last_sample_capture_source(CobbaRfOwner *o, uint32_t *capture_epoch, uint32_t *capture_index)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (capture_epoch)
        *capture_epoch = handset->last_sample_capture_epoch;
    if (capture_index)
        *capture_index = handset->last_sample_capture_index;
    return handset->last_sample_prov_valid && handset->last_sample_from_fifo &&
           handset->last_sample_from_capture;
}

int cobba_rf_fifo_prov_mode2_enabled(CobbaRfOwner *o)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    return obs->fifoprov_mode2 || obs->fifoprov_xcch;
}

int cobba_rf_fifo_prov_sch_enabled(CobbaRfOwner *o)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    return obs->fifoprov_mode2;
}

int cobba_rf_fifo_prov_xcch_enabled(CobbaRfOwner *o)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    return obs->fifoprov_xcch;
}

void cobba_rf_fifo_prov_arm_mode2(CobbaRfOwner *o, uint16_t desc, uint16_t win, uint16_t b1)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (!(obs->fifoprov_mode2 || obs->fifoprov_xcch))
        return;
    obs->fifo_trace_frame = 2u;
    obs->fifo_trace_total = (unsigned)win * 32u;
    obs->fifo_trace_left = obs->fifo_trace_total;
    obs->fifo_trace_index = 0u;
    obs->fifoprov_armed = 1;
    rf_trace_fifoprov_mode2_arm(obs->fifo_trace_total, handset->fifo_count,
                                handset->fifo_clocked ? 1u : 0u, desc, win, b1,
                                radio->fn, radio->last_sched_pos,
                                handset->fifo_block_generation);
}

int cobba_rf_last_sample_source(CobbaRfOwner *o, uint64_t *src_qs, uint32_t *src_fn, uint32_t *src_pos, char *src_burst, char *src_lane, uint32_t *src_block)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (src_qs) *src_qs = handset->last_sample_src_qs;
    if (src_fn) *src_fn = handset->last_sample_src_fn;
    if (src_pos) *src_pos = handset->last_sample_src_pos;
    if (src_burst) *src_burst = handset->last_sample_src_burst;
    if (src_lane) *src_lane = handset->last_sample_src_lane;
    if (src_block) *src_block = handset->last_sample_src_block;
    return handset->last_sample_prov_valid && handset->last_sample_from_fifo;
}

int cobba_rf_last_sample_provenance(CobbaRfOwner *o, uint64_t *src_qs, uint32_t *src_fn, uint32_t *src_pos, char *src_burst, char *src_lane, uint32_t *src_block, unsigned *index)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    CobbaRfOwner cobba_owner = *o;
    cobba_owner.bts = bts;
    cobba_owner.radio = radio;
    cobba_owner.handset = handset;
    cobba_owner.observer = obs;
    cobba_owner.bts_on = bts_on;
    cobba_owner.bts_phase_qs = bts_phase_qs;
    cobba_owner.ctsi_oracle = ctsi_oracle;
    cobba_owner.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner.log_on = log_on;
    cobba_owner.lcg = lcg;
    int valid = cobba_rf_last_sample_source(&cobba_owner,src_qs, src_fn, src_pos,
                                            src_burst, src_lane, src_block);
    if (index)
        *index = handset->last_sample_prov_index;
    /* The decoder checker consumes only a deliberately armed, finite vector.
     * Setup-source observers use cobba_rf_last_sample_source(...) instead. */
    return valid && handset->last_sample_prov_index != UINT_MAX;
}

/* Set-RX folded into cobba_config.c (Phase 9.8y). */

int cobba_rf_bts_timeline(CobbaRfOwner *o)
{
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    return rf->bts_on;
}

unsigned cobba_rf_fifo_count(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state; rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg); return rf->handset.fifo_count; }
uint32_t cobba_rf_fifo_dropped(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state; rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg); return rf->handset.fifo_dropped; }
uint32_t cobba_rf_fifo_underruns(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state; rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg); return rf->handset.fifo_underruns; }

void cobba_rf_fifo_flush_capture(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    /* A mode-10 setup block may still occupy the bridge FIFO when the ROM
     * changes to mode 2 without dropping port-3 RX enable.  It is not part of
     * the newly armed SCH window.  Do not rewind the network time or clear
     * transport counters: only discard the stale peripheral words. */
    rf->handset.fifo_head = 0;
    rf->handset.fifo_count = 0;
    memset(rf->handset.fifo_fcch_already_observed, 0,
           sizeof rf->handset.fifo_fcch_already_observed);
}

uint32_t cobba_rf_transport_last_seq(uint32_t last_seq)
{
    return last_seq;
}

/* ---- Whole-RF-state snapshot (whole-machine resume support) ----
 * Serializer lives in cobba_snapshot.c (Phase 9.8b); the load path
 * follows in a later slice. */


void cobba_rf_observer_env_refresh(CobbaRfOwner *o)
{
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    rf_observer_env_refresh(&rf->handset, &rf->observer, &rf->log_on);
}
