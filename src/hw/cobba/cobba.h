/* RF hub API (refactor Phase 9.12): declarations for the entry points
 * defined in hw/cobba/cobba.c (sample/clock/receive core, synth tap,
 * CTSI/align, config install, observer refresh). Included by the
 * mad2/cobba.h umbrella; consumers migrate to this header directly. */
#ifndef HW_COBBA_COBBA_H
#define HW_COBBA_COBBA_H

#include <stdint.h>

/* Explicit receiver selections, distinct from never-programmed 0xFFFF. */
#define COBBA_RF_ARFCN_NO_MATCH 0xFFFDu
#define COBBA_RF_ARFCN_UNTUNED 0xFFFEu
#include <stddef.h>
#include "dsp/host/dsp_radio.h"
#include "gsm/radio/clocks.h"
#include "gsm/bts/gsm_bts.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_owner.h"

/* Owned state struct lives in the mad2/cobba.h umbrella (Phase 10 moves it
 * to the machine package); forward-declared here like the umbrella does. */
#ifndef COBBA_RF_STATE_TYPEDEF
#define COBBA_RF_STATE_TYPEDEF
typedef struct CobbaRfState CobbaRfState;
#endif

/* Binding changes the device identity only. Keep the selected board facts
 * through detach and reattach. The borrowed token is never dereferenced. */
static inline void cobba_rf_bind_radio(DspRadioPort *port, CobbaRfState *rf)
{
    port->rf_endpoint = (struct DspRadioEndpoint *)(void *)rf;
}

/* Optional host-only stamp used by the production FCCH diagnostic seam.  The
 * definition lives with the detector header so this public RF API need only
 * carry an opaque pointer. */

/* Observation result for the existing P04 receive-latch decision.  The
 * values identify the branch taken by the real latch path; callers must not
 * use them to select capture behavior. */
typedef enum CobbaRfLatchResult {
    COBBA_RF_LATCH_OFF = 0,
    COBBA_RF_LATCH_UNLOCKED = 1,
    COBBA_RF_LATCH_NO_PRIOR_TS0 = 2,
    COBBA_RF_LATCH_FRAME_AIR_BEFORE_LEAD = 3,
    COBBA_RF_LATCH_FIRST_AIR_BEFORE_PHASE = 4,
    COBBA_RF_LATCH_PUBLISHED = 5,
    COBBA_RF_LATCH_ASSIGNMENT_LOST = 6
} CobbaRfLatchResult;

/* Nonzero when the synthetic RX source is enabled. Native co-sim enables it by
 * default; DSP54_RFMODEL=0 is the explicit diagnostic escape hatch. */
int cobba_rf_enabled(CobbaRfOwner *o);

/* Keep the first configured match for both sample generation and field
 * measurements. Reject an invalid count before touching either array. */
static inline int cobba_rf_cell_index(const CobbaRadio *radio, uint16_t arfcn)
{
    if (radio && (unsigned)radio->ncells <= RF_MAX_CELLS)
        for (int i = 0; i < radio->ncells; ++i)
            if (radio->cell_arfcn[i] == arfcn)
                return i;
    return -1;
}

/* Update an already configured RF cell's field level. Returns nonzero on an
 * exact ARFCN match; otherwise leaves all RF state untouched. This does not
 * retune the handset or alter RF timing. */
int cobba_rf_cell_dbm_set(CobbaRfOwner *o, uint16_t arfcn, int dbm);

/* Resolve a standard native co-sim sub-knob.  An explicit non-empty value
 * wins (atoi semantics: =0 disables, any non-zero value enables); when the
 * sub-knob is unset, presence of DSP54_COSIM supplies the default.  Callers
 * pass the resolved value down — libraries never parse (Phase 11
 * RuntimeConfig). */
int dsp54_cosim_subknob_enabled(const char *name);

/* One network-owned serving-cell snapshot install/configure seam. */
void cobba_rf_install_bts_config(CobbaRfOwner *o, const CobbaRfBtsConfig *config);
int cobba_rf_install_scan_cell(CobbaRfOwner *o, const CobbaRfBtsConfig *config, int dbm);
void cobba_rf_reconfigure_bts(CobbaRfOwner *o, const CobbaRfBtsConfig *config);

/* Audible lab-cell default follows the installed BTS carrier (see cobba.c).
 * Called by the BTS install after the config copy lands; explicit
 * DSP54_RF_CELLS always wins. */
void cobba_rf_seed_lab_cells(CobbaRadio *radio, uint16_t carrier_arfcn);

/* Resolve the effective channel for the next generated RF word without
 * advancing radio state. Diagnostic transport words have no RF channel and
 * return 0xFFFF. */
uint16_t cobba_rf_sample_source_arfcn(CobbaRfOwner *o,
                                     uint16_t cell_arfcn);

/* Next RX sample component on the currently tuned channel (interleaved I,Q —
 * one signed 16-bit component per call, matching the DSP's port-0x27 read
 * granularity). */
uint16_t cobba_rf_sample(CobbaRfOwner *o, uint16_t cell_arfcn);

/* Observer-only record for one component returned by the port-0x27 receive
 * path.  This is deliberately a value record: the callback must not retain
 * pointers into RF state or write back into the emulation.  The source
 * coordinates are valid when COBBA_RF_SAMPLE_STATUS_PROVENANCE is set;
 * `source_qs == 0` is a real value for an untimed power-scan source. */
enum CobbaRfSampleSource {
    COBBA_RF_SAMPLE_SOURCE_UNKNOWN = 0,
    COBBA_RF_SAMPLE_SOURCE_FIFO = 1,
    COBBA_RF_SAMPLE_SOURCE_CAPTURE = 2,
    COBBA_RF_SAMPLE_SOURCE_DIRECT = 3,
    COBBA_RF_SAMPLE_SOURCE_DIAGNOSTIC = 4
};

enum CobbaRfSampleStatus {
    COBBA_RF_SAMPLE_STATUS_PROVENANCE = 1u << 0,
    COBBA_RF_SAMPLE_STATUS_FIFO = 1u << 1,
    COBBA_RF_SAMPLE_STATUS_CAPTURE = 1u << 2,
    COBBA_RF_SAMPLE_STATUS_ZERO = 1u << 3,
    COBBA_RF_SAMPLE_STATUS_RX_CLOSED = 1u << 4,
    COBBA_RF_SAMPLE_STATUS_UNDERRUN = 1u << 5,
    COBBA_RF_SAMPLE_STATUS_FIFO_DROP = 1u << 6,
    COBBA_RF_SAMPLE_STATUS_SOURCE_GAP = 1u << 7,
    COBBA_RF_SAMPLE_STATUS_DIRECT = 1u << 8,
    /* The P27 word came from the legacy/fixed input path while the native
     * RF model was disabled.  It is still an observed returned component,
     * but has no RF source coordinates to report. */
    COBBA_RF_SAMPLE_STATUS_DISABLED = 1u << 9,
    COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC = 1u << 10
};

/* One atomic port-0x27 read outcome. PRECLOCK_DIRECT names the legacy direct
 * generator path used before hardware block clocking starts; it does not
 * imply that a DSP read may advance air time after the FIFO clock is active. */
/* Stable P27 result reason code. Keep its storage byte-sized because the
 * observer ring retains 65,536 sample events. */
typedef uint8_t CobbaRfSampleReason;
enum {
    COBBA_RF_SAMPLE_REASON_FIFO = 0,
    COBBA_RF_SAMPLE_REASON_RX_CLOSED = 1,
    COBBA_RF_SAMPLE_REASON_FIFO_UNDERRUN = 2,
    COBBA_RF_SAMPLE_REASON_PRECLOCK_DIRECT = 3,
    COBBA_RF_SAMPLE_REASON_DISABLED = 4
};

typedef struct CobbaRfSampleEvent {
    /* Explicit diagnostic coordinates only; all zero on ordinary input.
     * Physical source_qs/fn/pos are MAX sentinels for diagnostic windows. */
    uint64_t diagnostic_offset;
    uint32_t diagnostic_provider;
    uint32_t diagnostic_window;
    uint64_t sequence;
    uint64_t source_qs;
    uint32_t source_fn;
    uint32_t source_pos;
    uint32_t source_block;
    uint32_t capture_epoch;
    uint32_t capture_index;
    uint32_t fifo_dropped;
    uint32_t fifo_underruns;
    /* Channel at the FIFO producer; `arfcn` remains the read-time tune tap. */
    uint16_t source_arfcn;
    uint16_t arfcn;
    int16_t value;
    uint16_t status;
    CobbaRfSampleReason reason;
    uint8_t source;
    char burst;
    char lane;
} CobbaRfSampleEvent;

/* Value and source metadata returned by the same read that consumes P27.
 * This is transient host data, not emulated/snapshot state. `status` carries
 * source flags from the read; observer-context-only flags such as a detected
 * source gap remain on CobbaRfSampleEvent. */
typedef struct CobbaRfSampleResult {
    /* Provider coordinates are independent of physical source coordinates. */
    uint64_t diagnostic_offset;
    uint32_t diagnostic_provider;
    uint32_t diagnostic_window;
    uint64_t source_qs;
    uint32_t source_fn;
    uint32_t source_pos;
    uint32_t source_block;
    uint32_t capture_epoch;
    uint32_t capture_index;
    uint32_t fifo_dropped;
    uint32_t fifo_underruns;
    /* Channel at the FIFO producer; `arfcn` remains the read-time tune tap. */
    uint16_t source_arfcn;
    uint16_t arfcn;
    uint16_t value;
    uint16_t status;
    uint8_t fcch_already_observed;
    CobbaRfSampleReason reason;
    enum CobbaRfSampleSource source;
    char burst;
    char lane;
} CobbaRfSampleResult;

typedef void (*CobbaRfSampleObserver)(void *opaque,
                                      const CobbaRfSampleEvent *event);

/* Producer-side decision snapshot for one generated quarter-symbol.  This is
 * host observation only: it records the selected provider and the SDCCH
 * assignment/timing facts available at the existing provider chain. */
typedef struct CobbaRfProducerDecision {
    uint32_t fn;
    uint32_t pos;
    uint32_t assignment_generation;
    uint32_t config_epoch;
    uint64_t source_qs;
    uint64_t sdcch_start_qs;
    uint64_t sdcch_end_qs;
    uint16_t sample;
    /* Channel at the producer, before the P27 read-time tune tap. */
    uint16_t source_arfcn;
    uint16_t slot_pos;
    uint8_t provider;
    uint8_t dedicated_subprovider;
    uint8_t dedicated_hit;
    uint8_t hit;
    uint8_t assignment_locked;
    uint8_t config_frozen;
    uint8_t sdcch_eligible;
    uint8_t sdcch_span;
    uint8_t sdcch_fallback;
    uint8_t tn;
} CobbaRfProducerDecision;

enum CobbaRfDedicatedSubprovider {
    COBBA_RF_DEDICATED_NONE = 0,
    COBBA_RF_DEDICATED_FACCH_DL = 1,
    COBBA_RF_DEDICATED_SACCH_DL = 2,
    COBBA_RF_DEDICATED_UA = 3,
    COBBA_RF_DEDICATED_LU_ACCEPT = 4,
    COBBA_RF_DEDICATED_RELEASE = 5,
    COBBA_RF_DEDICATED_DISC = 6,
    COBBA_RF_DEDICATED_SDCCH_DL = 7
};

enum CobbaRfProducer {
    COBBA_RF_PRODUCER_UNKNOWN = 0,
    COBBA_RF_PRODUCER_TRANSPORT = 1,
    COBBA_RF_PRODUCER_DEDICATED = 2,
    COBBA_RF_PRODUCER_SACCH = 3,
    COBBA_RF_PRODUCER_TCH_FILL = 4,
    COBBA_RF_PRODUCER_BCCH = 5,
    COBBA_RF_PRODUCER_AGCH = 6,
    COBBA_RF_PRODUCER_CCCH = 7,
    COBBA_RF_PRODUCER_ASSIGNED_IDLE = 8,
    COBBA_RF_PRODUCER_CONTINUOUS = 9,
    COBBA_RF_PRODUCER_NOISE = 10,
    COBBA_RF_PRODUCER_TONE = 11,
    COBBA_RF_PRODUCER_CBCH = 12
};

typedef void (*CobbaRfProducerObserver)(void *opaque,
                                        const CobbaRfProducerDecision *event);

/* Monitor-owned callbacks and counters stay outside RF snapshots. */
#ifndef COBBA_RF_SAMPLE_OBSERVER_CONTEXT_TYPEDEF
#define COBBA_RF_SAMPLE_OBSERVER_CONTEXT_TYPEDEF
typedef struct CobbaRfSampleObserverContext CobbaRfSampleObserverContext;
#endif
struct CobbaRfSampleObserverContext {
    CobbaRfSampleObserver observer;
    CobbaRfProducerObserver producer_observer;
    void *opaque;
    void *producer_opaque;
    /* Optional host ownership guard.  This pointer is never serialized with
     * CobbaRfState; attachers set it to the RF instance they own. */
    const void *rf;
    uint64_t sequence;
    uint64_t last_source_qs;
    uint32_t fifo_dropped_seen;
    uint32_t fifo_underruns_seen;
    /* Host-only baseline state for a sidecar that has no initial RF view. */
    uint8_t counts_seeded;
    uint16_t last_sample_status;
    unsigned source_have;
};

void cobba_rf_sample_observer_set_producer(
    CobbaRfSampleObserverContext *context,
    CobbaRfProducerObserver observer, void *opaque);

void cobba_rf_sample_observer_context_init(
    CobbaRfSampleObserverContext *context,
    CobbaRfSampleObserver observer, void *opaque);

/* Consume exactly one P27 component and return its value, disposition and
 * transport provenance. A NULL observer context disables host observation
 * without changing the result or the emulated read path. */
CobbaRfSampleResult cobba_rf_sample_result(
    CobbaRfOwner *o, uint16_t cell_arfcn,
    CobbaRfSampleObserverContext *context);

/* Sample through the same P27 path while synchronously reporting the actual
 * returned component.  The context is caller-owned and therefore one can be
 * supplied per machine; a NULL context is equivalent to cobba_rf_sample(). */
uint16_t cobba_rf_sample_with_observer(
    void *rf, uint16_t cell_arfcn,
    CobbaRfSampleObserverContext *context);

/* These bind and compare the host observer's identity without reading or
 * initializing the receiver. Bind a freshly initialized observer only. */
void cobba_rf_sample_observer_bind_owner(CobbaRfSampleObserverContext *context,
                                         const CobbaRfOwner *owner);
bool cobba_rf_sample_observer_owns(const CobbaRfSampleObserverContext *context,
                                   const CobbaRfOwner *owner);

/* Report a P27 word that was returned by a non-native/disabled path.  This
 * does not consume RF state or advance any clock; it only feeds the supplied
 * host observer with an unknown source and the requested status bits. */
void cobba_rf_sample_observe_returned(
    const CobbaRfOwner *owner, uint16_t value, uint16_t status,
    CobbaRfSampleObserverContext *context);

/* Clock one hardware RX block into the port-0x27 FIFO. The timed form
 * samples the air interval ending at the compare edge in master QS.
 * Port reads only consume already-clocked words. */
void cobba_rf_clock_block(CobbaRfOwner *o, uint16_t cell_arfcn, unsigned words);
void cobba_rf_clock_block_at(CobbaRfOwner *o, uint16_t cell_arfcn,
                             unsigned words, uint64_t end_qs);

/* Explicit UNFAITHFULL diagnostic input. This copies one complete 32-word
 * I,Q window into an EMPTY existing FIFO; it neither samples live air nor
 * changes radio/RX/PLL/capture flags, clocks, or interrupt state. Source
 * identity/offset are caller-owned provenance, never physical air time.
 * A window starts on I (even first_word); words retain signed-16-bit bits.
 * IDs must be nonzero, ARFCN <=1023 or 0xFFFF (unknown), burst nonzero.
 * Admission failures do not change any machine state. No implicit repeat,
 * padding or fallback window exists after these 32 words are consumed.
 * Normal FIFO overwrite/flush semantics can discard admitted words; each
 * surviving word retains its own origin. Full RF state reset clears them;
 * a DSP-only reset leaves this peripheral FIFO intact. Snapshot schema 19
 * preserves the queue and origin without serializing caller pointers. */
typedef struct CobbaRfDiagnosticWindow {
    const int16_t *words;
    unsigned count;
    uint32_t provider_id;
    uint32_t window_id;
    uint64_t first_word;
    uint16_t source_arfcn;
    char burst;
} CobbaRfDiagnosticWindow;

typedef enum CobbaRfWindowAdmission {
    COBBA_RF_WINDOW_OK = 0,
    COBBA_RF_WINDOW_INVALID = 1,
    COBBA_RF_WINDOW_BUSY = 2,
    COBBA_RF_WINDOW_GENERATION_EXHAUSTED = 3
} CobbaRfWindowAdmission;

CobbaRfWindowAdmission cobba_rf_enqueue_diagnostic_window(
    CobbaRfOwner *o, const CobbaRfDiagnosticWindow *window);
/* True only when the NEXT existing FIFO word has diagnostic origin. */
int cobba_rf_diagnostic_window_pending(CobbaRfOwner *o);
/* Side-effect-free queue observation: no lazy initialization, sample pop,
 * air service or receiver flag changes. owner_identity is an opaque,
 * process-local comparison token, never a serializable pointer or state
 * access capability. Empty queues retain count/generation/owner identity;
 * all head provenance fields are zero. Returns 0 for missing owner/output,
 * clearing a supplied output. Ordinary head words have provider_id=0. */
typedef struct CobbaRfDiagnosticQueueStatus {
    const void *owner_identity;
    unsigned count;
    uint32_t generation, head_generation;
    uint32_t provider_id, window_id;
    uint64_t word_offset;
} CobbaRfDiagnosticQueueStatus;
int cobba_rf_diagnostic_queue_status(const CobbaRfOwner *o,
    CobbaRfDiagnosticQueueStatus *out);
/* Clock one unsynchronized RSSI/power-scan block into port-0x27. This models
 * the receiver dwell before the handset has learned BTS frame phase: the
 * synthesizer is tuned to `tuned_arfcn`, the ADC is opened, and `words`
 * deterministic I/Q samples are integrated without consuming or realigning
 * the independently running BTS/master timeline. */
void cobba_rf_clock_scan_block(CobbaRfOwner *o, uint16_t tuned_arfcn, unsigned words);
/* Service the independently running BTS emission for `words` quarter-symbols
 * without touching the port-0x27 FIFO. This runs the same per-word downlink
 * schedule cobba_rf_clock_block() executes (emission cursor, frame/DL
 * service) and discards the samples, so a receiver dwell that serves scan
 * tone into the FIFO does not freeze BTS frame generation. */
void cobba_rf_service_bts_air(CobbaRfOwner *o, uint16_t cell_arfcn, unsigned words);
/* Clock a receiver/DMA setup block without sampling the live stream. */
void cobba_rf_clock_quiet_block(CobbaRfOwner *o, unsigned words);

/* COBBA receive capture: the recurrent RF-control write on port 0x04 latches
 * the already-received current-frame burst; the later mode-2 transition
 * exposes that finite capture through the port-0x27 FIFO. */
CobbaRfLatchResult cobba_rf_latch_frame_capture(CobbaRfOwner *o,
    uint16_t cell_arfcn, GsmRadioCaptureGeometry geometry);
uint64_t cobba_rf_capture_ready_cycle(CobbaRfOwner *owner,
    GsmRadioCaptureGeometry geometry, uint64_t compare,
    uint64_t *begin, uint64_t *progressive_slot);
CobbaRfLatchResult cobba_rf_latch_streaming_capture(CobbaRfOwner *owner,
    uint16_t channel, GsmRadioCaptureGeometry geometry, uint64_t slot);
CobbaRfLatchResult cobba_rf_latch_frame_capture_with_observer(
    CobbaRfOwner *o, uint16_t cell_arfcn,
    GsmRadioCaptureGeometry geometry,
    CobbaRfSampleObserverContext *producer_context);
int cobba_rf_latched_capture_available(CobbaRfOwner *o);
int cobba_rf_latched_capture_setup_pending(CobbaRfOwner *o);
int cobba_rf_activate_latched_capture_offset(CobbaRfOwner *o, unsigned offset);
void cobba_rf_capture_setup_state(CobbaRfOwner *o, CobbaRfCaptureSetupState *out);
uint32_t cobba_rf_capture_epoch(CobbaRfOwner *o);
int cobba_rf_latched_capture_setup_arm(CobbaRfOwner *o);
int cobba_rf_latched_capture_setup_arm_previous(CobbaRfOwner *o);
int cobba_rf_latched_capture_setup_arm_completed_frame(CobbaRfOwner *o);
const char *cobba_rf_latched_capture_setup_arm_reason(CobbaRfOwner *o);
void cobba_rf_latched_capture_setup_invalidate(CobbaRfOwner *owner);
int cobba_rf_latched_capture_setup_discard(CobbaRfOwner *o, unsigned words);

/* MIGRATION DEBT: these accessors expose the last read through persistent RF
 * fields for remaining UA/CTSI/diagnostic callers. Move those callers to the
 * per-read result before removing this compatibility surface. */
int cobba_rf_last_sample_from_fifo(CobbaRfOwner *o);
int cobba_rf_last_sample_empty(CobbaRfOwner *o);
int cobba_rf_last_sample_capture_source(CobbaRfOwner *o, uint32_t *capture_epoch, uint32_t *capture_index);
int cobba_rf_xcch_active(CobbaRfOwner *o);
unsigned cobba_rf_fifo_count(CobbaRfOwner *o);
uint32_t cobba_rf_fifo_dropped(CobbaRfOwner *o);
uint32_t cobba_rf_fifo_underruns(CobbaRfOwner *o);
void cobba_rf_discard_closed_capture(CobbaRfOwner *o);
void cobba_rf_fifo_flush_capture(CobbaRfOwner *o);
enum { COBBA_FIFO_PROV_SCH = 1u, COBBA_FIFO_PROV_XCCH = 2u };
unsigned cobba_rf_fifo_prov_modes(CobbaRfOwner *o);
void cobba_rf_fifo_prov_arm_mode2(CobbaRfOwner *o, uint16_t desc, uint16_t win, uint16_t b1);

/* Diagnostic transport-pattern metadata. UINT32_MAX means the most recent
 * sample was an ordinary sample, not a tagged pattern word. */
uint32_t cobba_rf_transport_last_seq(uint32_t last_seq);

/* Reconcile receiver reads with the continuously running air-time clock. */
void cobba_rf_advance(CobbaRfOwner *o, uint32_t quarter_symbols);
void cobba_rf_skip(CobbaRfOwner *o, uint32_t quarter_symbols);
struct GsmRadioTxIqObserver;
/* Machine-scheduled RF edges. Service at or after the returned deadline. */
uint64_t cobba_rf_next_wake(const CobbaRfState *rf);
void cobba_rf_service_wake(CobbaRfState *rf, uint64_t cycle,
                           const struct GsmRadioTxIqObserver *observer);
/* RX enable, timeline, xCCH alignment, SCH injection, last-event cursors. */
void cobba_rf_set_rx_enabled(CobbaRfOwner *o, int enabled);
int cobba_rf_bts_timeline(CobbaRfOwner *o);
void cobba_rf_set_bcch_fn(CobbaRfOwner *o, uint32_t fn);
void cobba_rf_arm_xcch(CobbaRfOwner *o);
int cobba_rf_xcch_pending(CobbaRfOwner *o);
void cobba_rf_align_next_xcch(CobbaRfOwner *o);
void cobba_rf_align_frame(CobbaRfOwner *o, unsigned frame51);
void cobba_rf_inject_fcch(CobbaRfOwner *o, uint32_t quarter_symbols,
                          uint32_t struct_at);
char cobba_rf_last_burst(CobbaRfOwner *o);
void cobba_rf_sync_advance(CobbaRfOwner *o, uint32_t quarter_symbols);
void cobba_rf_sync_fcch(CobbaRfOwner *o, uint32_t quarter_symbols_until_burst);
void cobba_rf_detector_sync(CobbaRfOwner *o, uint16_t now_block, uint16_t target_block);
int cobba_rf_detector_synced(CobbaRfOwner *o);
void cobba_rf_reset_acquisition(CobbaRfOwner *o);
void cobba_rf_align_sch(CobbaRfOwner *o);
/* Handset-side CTSI mapping handoff. */
int cobba_rf_ctsi_sync_pending(CobbaRfOwner *o);
int cobba_rf_ctsi_release_resync(CobbaRfOwner *o);
void cobba_rf_ctsi_sync_consume(CobbaRfOwner *o);
void cobba_rf_ctsi_ts0_return_arm(CobbaRfOwner *o, int on_cell_return);
unsigned cobba_rf_ctsi_sch_edge_qs(CobbaRfOwner *o);
int cobba_rf_next_sch_capture_qs(CobbaRfOwner *o, uint64_t from_air_qs, uint64_t *target_air_qs);
int cobba_rf_fcch_relative_sch_capture_qs(CobbaRfOwner *o, uint64_t from_air_qs, uint64_t *target_air_qs);
int cobba_rf_ctsi_oracle_enabled(CobbaRfOwner *o);
int cobba_rf_ctsi_bcch_sch_enabled(CobbaRfOwner *o);

/* RF synthesizer programming tap + typed module boundary. */
void cobba_rf_synth(CobbaRfOwner *o, uint16_t lo, uint16_t hi, uint16_t cfg, uint16_t off, enum CobbaRfSynthPath path);
/* Select an ARFCN, or NO_MATCH for known programming outside modeled channels.
 * NO_MATCH keeps ADC clocks active while suppressing coherent carrier content. */
void cobba_rf_receiver_tune(CobbaRfOwner *o, uint16_t arfcn);
typedef struct CobbaRfTune {
    uint16_t channel;
    bool delivered;
    bool changed_unassigned;
    bool mapped;
    bool locked;
} CobbaRfTune;
CobbaRfTune cobba_rf_receiver_apply(CobbaRfOwner *owner, DspRadioRxEffect effect);
void cobba_rf_expire_scan_lock(CobbaRfOwner *owner);
uint16_t cobba_rf_receiver_channel(CobbaRfOwner *o);
void cobba_rf_receiver_untune(CobbaHandset *handset);
/* Generic physical ADC amplitude control; no serial protocol decoding here.
 * An unprogrammed handset reads as unity (32768). Scaling saturates to S16. */
void cobba_rf_receiver_gain_set(CobbaRfOwner *o, uint32_t gain_q15);
uint32_t cobba_rf_receiver_gain_q15(const CobbaHandset *handset);
int16_t cobba_rf_adc_scale(const CobbaHandset *handset, int32_t sample);
int cobba_rf_receiver_incoherent(const CobbaHandset *handset,
                                 const GsmBtsState *bts);

/* Synth provenance builder (owned by cobba_synth.c, same package). */
void cobba_rf_synth_builder_begin(CobbaRfSynthProvenance *prov, enum CobbaRfSynthPath path);
void cobba_rf_synth_queue_write(CobbaRfSynthProvenance *prov, uint16_t addr, int high_word);
void cobba_rf_synth_queue_invalidate(CobbaRfSynthProvenance *prov, uint16_t addr);
enum CobbaRfSynthPath cobba_rf_synth_queue_path(const CobbaRfSynthProvenance *prov, uint16_t pair_addr);
enum CobbaRfSynthPath cobba_rf_synth_builder_path(const CobbaRfSynthProvenance *prov);

/* Reparse process-local, observer-only logging/range knobs after restoring
 * a machine snapshot.  Never changes timing, protocol, or policy. */
void cobba_rf_observer_env_refresh(CobbaRfOwner *o);

/* GMSK modulator owned by the hub; waveform helper for all air paths. */
void rf_gmsk_laurent_2sps(CobbaRadio *radio, CobbaHandset *handset, const uint8_t bits[148], int16_t out[336][2]);
void rf_gmsk_laurent_2sps_at_qs(CobbaRadio *radio, CobbaHandset *handset,
    const uint8_t bits[148], uint64_t start_absolute_qs, int16_t out[336][2]);
/* Per-machine defaults and board configuration. */
void cobba_rf_state_init(CobbaRfState *st);
void cobba_rf_use_independent_ccch(CobbaRfState *st);
void cobba_rf_settle_rx_gain(CobbaRfOwner *o);
struct ModelProfile;
/* Restore board wiring without replacing a saved ADC reference. */
void cobba_rf_bind_board(CobbaRfState *st, const struct ModelProfile *profile);
void cobba_rf_apply_model_profile(CobbaRfState *st,
                                  const struct ModelProfile *profile);

#endif
