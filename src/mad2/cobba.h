// COBBA (analog baseband codec) chip model — RX RF front-end sample source.
//
// On DCT3 the DSP never sees raw RF: the RF module downconverts the tuned channel to
// analog baseband I/Q and the COBBA's RX ADCs digitize and stream the words to the MAD
// DSP (port 0x27 on the 5110/early-MAD2 co-sim). This module models that stream: a per-channel
// signal source whose consumer passes in the currently tuned channel. It is deliberately
// C54x-free — the DSP bridge owns the port dispatch and the tuned-channel tap; this file
// owns the signal. (The COBBA serial/parallel REGISTER models still live in the bridge,
// src/dsp/c54x/mad2_dsp_c54x.c — planned to migrate here with the knob-registry work.)
//
// Phase 9.12: this header is the compatibility umbrella. API declarations live
// in the per-package headers below; shared types and the owned state struct
// stay here until the Phase 10 machine move. Consumers migrate to the
// package headers directly; no new shared declarations are added here.
#ifndef MAD2_COBBA_H
#define MAD2_COBBA_H

#include <stdint.h>
#include "gsm/bts/gsm_bts_clock.h"
#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_sdcch_dl.h"
#include "gsm/bts/gsm_bts_rx_assignment.h"
#include "gsm/bts/gsm_bts_tch_fs_ul.h"
#include "gsm/bts/gsm_bts_facch_dl.h"
#include "gsm/bts/gsm_bts_codec_frame.h"
#include "gsm/bts/gsm_bts_traffic_assignment.h"
#include <stddef.h>
#include <stdlib.h>
#include "gsm/l1/gsm_rach.h"
#include "gsm/l1/gsm_agch.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/radio.h"

/* Per-package API surfaces (Phase 9.12 split) plus the narrowed radio
 * ports they build on.  The umbrella keeps every previously visible
 * declaration reachable; consumers migrate to the package headers
 * directly in later slices. */
#include "hw/cobba/cobba.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include "machine/cobba_snapshot.h"

// Forward declaration of the owned RF/BTS runtime state (defined below).
// Lets API declarations name CobbaRfState * before the full definition.
#ifndef COBBA_RF_STATE_TYPEDEF
#define COBBA_RF_STATE_TYPEDEF
typedef struct CobbaRfState CobbaRfState;
#endif

/* Contract snapshots and the P1 observation stream now live in their owning
 * package headers (Phase 9B-9); the umbrella keeps them reachable. */
#include "harness/diagnostics/contract.h"
#include "harness/p1_stream.h"

/* Preserve the physical RX/TX ownership of divider words while the resident
 * DSP queues them for later port-31/32 replay.  Builder entry and queue-store
 * observations are execution provenance only; neither API reads or alters
 * firmware RAM. */

/* RF state dimensions shared by the state struct below. */
/* Two 32-word setup blocks followed by the 19-block xCCH consumer. */

/* More satellite state types (refactor Phase 6): dependencies of the
 * capture-image types below. */

/* Lane commit format ordinals (moved from cobba.c in Phase 9.8d; shared by
 * cobba.c overlap identity and the cobba_tx.c lane collector). */

/* Logical successor state for the four shared bursts of back-to-back FACCH. */

/* Observer-only UA result reason (moved from cobba.c in Phase 9.8m;
 * shared by cobba.c result naming and the cobba_ua.c enqueue path). */


/* CobbaRf satellite state types (refactor Phase 6).  Moved from
 * cobba.c with their data; member types of CobbaRfState. */

/* Functional acquisition state (refactor Phase 9.6r, ADR-002): the FCCH
 * edge observation plus the detector air/handset time mapping that lets
 * CTSI correction use the fixed FCCH->SCH interval without searching the
 * BTS FN schedule. Nested in CobbaRadio; transient, never serialized. */

/* Radio context (refactor Phase 9.6c, ADR-002): the TX engine core lives
 * in the nested radio runtime; lanes/traffic/receiver/waveforms follow in
 * later slices. V-list entries re-home in place, snapshot-transparent. */

/* Handset hardware context (refactor Phase 9.7a, ADR-002): COBBA
 * ADC/FIFO transaction state — FIFO/PCM words with source coordinates,
 * last-sample provenance, RX enable, and the FIFO producer generation.
 * A sibling of radio/observer/BTS in CobbaRfState; transient, never
 * serialized. */

/* Per-machine observer context (refactor Phase 9.6r, ADR-002): trace
 * switches and budgets, event ledgers, provenance/correlation records,
 * and diagnostic rings. A sibling of handset/radio/BTS in CobbaRfState;
 * execution-only, never participates in air timing, burst selection, or
 * functional snapshot restore. Transitional home is this header; the Phase
 * 11 destination is harness/diagnostics. Quarantine of the 9.6j–p
 * observer fields is tracked in
 * docs/architecture/observer-quarantine-inventory.md. */

/* Owned RF/BTS runtime state (refactor Phase 6).  The anonymous
 * file-static struct in cobba.c, named so machine instances can own
 * it; plain data except the cached env-string pointer (re-parsed on
 * load, never serialized - see the snapshot field list). */
struct CobbaRfState {
    /* Cell environment + amplitude/sample-source/transport-stimulus
     * overrides live in the radio runtime (Phase 9.7f: CobbaRadio
     * init/on/ncells/cell_*); the overrides ride in the observer context
     * (Phase 9.7f: CobbaObserverState); transient, never serialized.
     * Bridge transport counters and logging stay: classified with the
     * CTSI/bridge split. */
    uint32_t transport_seq, transport_last_seq;
    int      log_on;
    uint32_t lcg;
    uint32_t lastch;
    unsigned phase, parity, nlog;
    // FCCH burst gating (DSP54_RF_FCCH=1): the tone is emitted only during slot 0 of
    // frames whose FN mod 51 carries FCCH ({0,10,20,30,40}); everywhere else the carrier
    // transmits constant-amplitude noise (a BCCH carrier never stops transmitting). The
    // 5110 detector REQUIRES this shape (RE'd spec, handoff): it pairs detection events
    // by spacing {10,11,20,21,...} frames +-9 blocks and ABORTS after 500 above-threshold
    // blocks — a continuous tone degenerates the spacing and trips the abort, which is
    // why the ungated tone always ended in NO_PSW_FOUND.
    //
    // TIMEBASE (DSP54_RF_RPF), pinned off the DSP's own block clock: the hunt ISR
    // (0x32F4) consumes exactly 32 port reads per invocation and the bridge paces it at
    // 32 quarter-symbols, i.e. ONE read per quarter-symbol = 4 reads = 2 complex samples
    // per symbol (2x oversampling). A GSM frame is 1250 symbols = 5000 qs, so a frame is
    // **5000 reads** and the FCCH burst (148 symbols) is 592 reads at frame start; the
    // symbol index inside the burst is pos >> 2. Cross-check from the detector itself:
    // block03 compares the block counter [0x1257] against 1523 and subtracts 1719 from
    // the 32-bit spacing accumulator [0x1262] — 1562 blocks x 32 qs = 49984 qs = 10
    // frames, 1719 x 32 = 11 frames, which only works out with 5000 qs (= 5000 reads)
    // per frame. (999f52b's "20000" inverted the 32-reads-per-32-qs ratio and stretched
    // every model frame to 4 real frames, so the burst spacing the detector pairs on
    // could never land in the +-9-block window.)
    /* Acquisition control (FCCH/xCCH arm, SCH capture arm, AGC latch)
     * lives in the nested acquisition runtime (Phase 9.7e:
     * CobbaRadioAcquisition); transient, never serialized. The AGC latch
     * stays separate from sch_capture_armed: the latter also selects
     * waveform/origin/source behavior, while the latch describes the
     * post-acquisition gain applied to receive-capture samples. */
    /* Independent BTS mode: the network owns the absolute air clock.  The BTS
     * cadence is derived from the monotonic 13 MHz cycle source; the handset's
     * SCH result records a mapping only and never rewrites this source phase. */
    int      bts_on, bts_locked;
    int      ctsi_sync_pending;
    int      ctsi_release_resync;
    int      ctsi_oracle;
    /* Diagnostic-only discriminator: after FCCH, choose the next SCH whose
     * known 51-multiframe position is followed by BCCH frames 2..5.  This
     * deliberately exposes the absolute-schedule knowledge a real handset
     * obtains only after decoding SCH; production correction leaves it off. */
    int      ctsi_bcch_sch;
    uint64_t bts_lock_read;
    uint32_t bts_lock_fn;
    uint32_t bts_phase_qs;
    /* Network-side runtime owned by the BTS package (Phase 9.4a: the master
     * air clock lives here now, relocated from a bare CobbaRfState field).
     * Per-machine via the enclosing state; not snapshotted, only run. */
    GsmBtsState bts;
    uint64_t bts_emit_qs;
    /* FCCH edge observation + detector air/handset mapping live in the
     * nested acquisition runtime (Phase 9.6r: CobbaRadioAcquisition);
     * the hunt engine joins it in Phase 9.7e; functional acquisition,
     * never serialized. */
    /* External-SCH provenance is an opt-in observer living in the
     * per-machine observer context (Phase 9.6r: CobbaObserverState
     * schprov_*); retained only to correlate a later physical P27/AGCH
     * event, never serialized. */
    /* Sample-path configuration (SCH deadline edge, noise/SCH/xCCH/SI/DC
     * knobs, alignment overrides) lives in the handset context (Phase
     * 9.7c: CobbaHandset); parsed once in rf_lazy(), transient, never
     * serialized. The 32-qs arming rule and no-getenv rationale move with
     * the fields. */
    /* FIFO trace/provenance switches + FCCH-pair trace live in the
     * per-machine observer context (Phase 9.7a); env-parsed diagnostic
     * gates, transient, never serialized. source_contig_on/source_seeded
     * stay: source-selection state, classified with the next slice. */
    /* source_contig_on (env diagnostic gate) lives in the observer
     * context (Phase 9.7d); source_seeded (serve-path source state) lives
     * in the handset context (Phase 9.7d: CobbaHandset.source_seeded);
     * transient, never serialized. */
    /* Bounded diagnostic trace rings (FIFO cursor, per-block serve
     * discriminator, re-entry) live in the observer context (Phase 9.6t:
     * CobbaObserverState); all transient, never serialized. Per-block
     * serve record: for every 32-word block producer, which source the
     * FIFO words came from (latched capture vs live emit cursor) plus
     * the capture/cursor state at block entry. Windowed by air FN,
     * hard-capped. */
    /* Post-release serve-phase re-anchor.  When the receiver assignment is
     * invalidated (SDCCH detour over, TS0/CCCH resumed), the handset-local
     * RX schedule keeps the sub-frame drift it accumulated on the detour, so
     * the live-served words around each BCCH readout land at drifted air
     * positions and the equalizer slices a shifted window.  While this
     * anchor is armed, the emit cursor re-anchors to the frozen p04 capture
     * window phase (frame-relative burst positions) whenever a new capture
     * image is latched, and the source cursor is held contiguous so a
     * master-time reseed cannot yank it back to live air mid-readout.  This
*  restores the steady serve phase without moving BTS/master time and
     * without touching the pre-release/acquisition path (opt-in
     * DSP54_RF_RELEASE_ANCHOR=1; armed only by the assignment-invalidate
     * seam, cleared on a new assignment epoch or acquisition reset). */
    /* Capture pipeline control lives in the nested radio runtime (Phase
     * 9.6q: CobbaRadio capture_release_anchor..bcch_fn_valid); front-end
     * completion facts, transient, never serialized. */
    /* Detector synced flag lives in the nested acquisition runtime
     * (Phase 9.7e: CobbaRadioAcquisition.detector_synced); transient,
     * never serialized. Contract readers consume it via the snapshot
     * copy, not this field. */
    /* FIFO/PCM words + source coordinates + last-sample provenance + RX
     * enable + producer generation live in the handset context (Phase
     * 9.7a: CobbaHandset); ADC/FIFO transaction state, transient, never
     * serialized. Source coordinates stay unconditional: functional
     * FACCH/SACCH delivery must not depend on an observer knob; only
     * printing them remains optional. */
    /* Capture image buffer + epochs + P04 token + pipeline switches live in
     * the nested radio runtime (Phase 9.6q: CobbaRadio capture group incl
     * src coords, count, cursor, valid, active, epoch, generations, token,
     * assigned_slot_carried, epoch_counter, previous, pipeline switches,
     * replay, last_sched_pos, last_burst); transient, never serialized.
     * Kept
     * semantics: mode-2 setup discriminator belongs to the peripheral
     * capture transaction; the P04 token is independent of FIFO producer
     * generations; assigned_slot_carried is a front-end completion fact;
     * epoch_counter stays separate from capture_epoch; capture_previous is
     * opt-in two-deep P04 history. */
    /* Synth tap + carrier/assign policy + CHFORCE override + synth
     * counters live in the handset context (Phase 9.7b: CobbaHandset
     * synth tap, carrier and assign policy, CHFORCE, synth counters);
     * transient, never serialized. See the handset decl for tap
     * semantics. */
    /* Serving-cell identity lives in the nested BTS runtime (Phase 9.5e:
     * GsmBtsState.cfg/epoch/frozen); these slots are removed. */
    /* RACH/AGCH/UA session state lives in the nested BTS runtime (Phase
     * 9.4f); these slots are removed. Sequence generators ride in the
     * sessions (Phase 9.6m: GsmBtsAgch.seq_next, GsmBtsRach.decode_seq_next,
     * GsmBtsState.rach_epoch); trace switches ride in the observer context
     * (Phase 9.6t: CobbaObserverState rach/agch/ua_trace_*); all transient,
     * never serialized. */
    /* Observer-only native UA vector ledger (inert unless
     * DSP54_UA_VECTORTRACE is enabled, never participates in RF timing),
     * RACH prev-service stamp, and FIFO trace ring live in the observer
     * context (Phase 9.6t: CobbaObserverState); all transient, never
     * serialized. */

/* Satellite RF/BTS runtime state, owned per machine (refactor Phase 6).
 * Moved here from file-static globals in cobba.c; appended after the
 * original members so existing offsets are preserved. */
    /* Capture-dump range, CCCH fill overrides, and release/capture/FS
     * test hooks live in the per-machine observer context (Phase 9.7d);
     * env-parsed diagnostic injection, transient, never serialized. Master
     * service stays: machine-scheduler state, classified with the
     * machine slice. */
    /* P1 stream trace budget lives in the observer context (Phase 9.6t:
     * CobbaObserverState.p1_stream_trace_left); transient, never
     * serialized. */
    uint64_t rf_master_service_qs;
    int rf_master_service_valid;
    int rf_master_service_dirty;
#ifdef COBBA_RF_TEST_HOOKS
    unsigned rf_master_service_count;
#endif
    /* Capture setup swap image lives in the handset context (Phase 9.7b:
     * CobbaHandset capture_swap/capture_shifted_drain); transient, never
     * serialized. */
    /* Capture block phase lives in the nested radio runtime (Phase 9.6l:
     * CobbaRadio.capture_block_phase); the V-list re-homes the entry in
     * place. */
    /* Synth provenance lives in the observer context (Phase 9.6u:
     * CobbaObserverState.synth_provenance); the V-list re-homes the entry
     * in place. */
    /* SACCH air waveform lives in the nested radio runtime (Phase 9.6g);
     * the V-list re-homes the entries in place. */
    /* Live receiver front-end lives in the nested radio runtime (Phase
     * 9.6f); snapshotted entries re-home in place. */
    /* BTS assignment generation counter lives in the nested BTS runtime
     * (Phase 9.6j: GsmBtsState.assignment_generation); the V-list re-homes
     * the entry in place. */
    /* SDCCH downlink session lives in the nested BTS runtime (Phase 9.4j:
     * GsmBtsState.sdcch_dl); the V-list re-homes the entry in place. The
     * last-service QS guard rides in the session (Phase 9.6k:
     * GsmBtsSdcchDlState.last_qs/have_qs); the V-list re-homes the entries
     * in place. */
    /* Pending traffic-assignment session lives in the nested BTS runtime
     * (Phase 9.4o: GsmBtsState.traffic_assignment); the V-list re-homes
     * the entry in place. */
    /* Last UA outcome lives in the observer context (Phase 9.7f:
     * CobbaObserverState.ua_result_reason); diagnostic record, transient,
     * never serialized. */
    /* AGCH staged successor lives in the session (Phase 9.6i:
     * GsmBtsAgch.staged_assignment/staged_valid); the V-list re-homes
     * the entries in place. */
    /* TX engine core lives in the nested radio runtime (Phase 9.6c:
     * CobbaRadio.scheduler/air/air_count); the V-list re-homes the
     * entries in place. */
    CobbaRadio radio;
    /* Observer/diagnostic state lives in the per-machine observer context
     * (Phase 9.6r: CobbaObserverState); execution-only, never serialized
     * as functional state. */
    CobbaObserverState observer;
    /* Handset hardware state lives in the handset context (Phase 9.7a:
     * CobbaHandset); ADC/FIFO transaction state, transient, never
     * serialized. */
    CobbaHandset handset;
    /* Uplink decode groups live in the nested radio runtime (Phase 9.6e);
     * snapshotted entries re-home in place, transient groups move
     * unserialized. */
    /* Uplink GSM-FR speech observation lives in the nested BTS runtime
     * (Phase 9.4p: GsmBtsState.tch_fs_ul); transient, never serialized. */
    /* Traffic-service identity lives in the nested BTS runtime (Phase 9.4g:
     * GsmBtsState.traffic_svc); the V-list re-homes the entry in place. */
    /* Codec-frame observer lives in the nested BTS runtime (Phase 9.4n:
     * GsmBtsState.codec_frame); transient, never serialized. */
    /* TCH fill bearer lives in the nested radio runtime (Phase 9.6g);
     * transient, never serialized. */
    /* FACCH downlink completion queue lives in the nested BTS runtime
     * (Phase 9.10m-n22: GsmBtsState.facch_dl_staged/promoted/done_*);
     * transient, never serialized (cleared on snapshot load by design). */
    /* SACCH downlink session lives in the nested BTS runtime (Phase 9.4h:
     * GsmBtsState.sacch_dl); the V-list re-homes the entry in place. */
    /* Uplink observer staging lives in the per-machine observer context
     * (Phase 9.6u: CobbaObserverState ul_observer_pending/ul_observer_block);
     * the V-list re-homes the entries in place. */
    /* P1 UL queue lives in the nested radio runtime (Phase 9.6l:
     * CobbaRadio.p1_ul_queue); the V-list re-homes the entry in place. */
    /* TX trace/callback observer block lives in the per-machine observer
     * context (Phase 9.6s: CobbaObserverState tx_trace, tx_callback,
     * tx_first_callback); the V-list re-homes the entries in place. */
    /* TX lanes/traffic/overlap/candidate/speech staging lives in the
     * nested radio runtime (Phase 9.6d); snapshotted entries re-home in
     * place, transient staging moves unserialized. */
    /* CCCH-ready flag lives in the nested radio runtime (Phase 9.6h);
     * the V-list re-homes the entry in place. */
    /* AGCH/UA air waveforms live in the nested radio runtime (Phase 9.6g);
     * the V-list re-homes the entries in place. */
    /* LU-accept session state lives in the nested BTS runtime (Phase 9.4d:
     * GsmBtsState.lu_accept); the V-list re-homes the entry in place. */
    /* UA/LU air-waveform history lives in the nested radio runtime (Phase
     * 9.6g); the V-list re-homes the entries in place. */
    /* Release session state lives in the nested BTS runtime (Phase 9.4e:
     * GsmBtsState.release); the V-list re-homes the entry in place. */
    /* DISC session state lives in the nested BTS runtime (Phase 9.4c:
     * GsmBtsState.disc); the V-list re-homes the entry in place. */
    /* Release/DISC air waveforms live in the nested radio runtime (Phase
     * 9.6h); the V-list re-homes the entries in place. */
    /* AGCH history stamp lives in the nested radio runtime (Phase 9.6g);
     * the V-list re-homes the entries in place. */
    /* Observer trace-window configuration lives in the per-machine
     * observer context (Phase 9.7d: CobbaObserverState.observer_cfg);
     * transient, never serialized. */
    /* P1 stream + transient generation live in the nested radio runtime
     * (Phase 9.6l: CobbaRadio.p1_stream/p1_generation); the V-list re-homes
     * the stream entry in place. */
    /* CCCH/dummy/idle air waveforms live in the nested radio runtime
     * (Phase 9.6h); the V-list re-homes the entries in place. */
    /* Paging session state lives in the nested BTS runtime (Phase 9.4b:
     * GsmBtsState.page); this slot is removed, not padded, so the V-list
     * below re-homes the entry at the same position (byte-identical). */
    /* Paging air waveform lives in the nested radio runtime (Phase 9.6h);
     * the V-list re-homes the entries in place. */
};

// Per-machine default state and diagnostic-observer routing live in the
// hw/cobba/cobba.h package header (Phase 9.12 split).

#endif
