#include <stddef.h>
#include <string.h>
/* Internal contracts for the C54x/MAD2 bridge (dsp54 refactor Unit 3).
 *
 * Dsp54BridgeCtx is the per-Mad2 ownership root for the bridge: allocated by
 * the backend's DspOps.init, stored in Mad2.dsp_backend, freed by destroy.
 * Unit 3 moves the lifecycle/core-pointer state here; later units migrate
 * the protocol domains (HPI, ports, mailbox, CTSI, TX lanes, tick pacing)
 * into this record so that no execution-affecting bridge state remains
 * file-static.  This header is private to src/dsp/c54x and the focused
 * bridge-contract tests. */
#ifndef DSP54_BRIDGE_INTERNAL_H
#define DSP54_BRIDGE_INTERNAL_H

#include <stdint.h>

#include "dsp54_bridge_hot_env.h"

#include "calypso_c54x.h"
#include "dsp54_machine_stamp.h"
#include "dsp54_bridge_rf_edge.h"
#include "dsp54_rf_producer_contract.h"
#include "dsp54_bridge_cobba.h"
#include "dsp54_bridge_rf_counter.h"
#include "dsp54_bridge_timed_output.h"
#include "dsp54_bridge_requests.h"
#include "dsp54_bridge_synth.h"
#include "dsp54_bridge_txlanes.h"
#include "dsp54_coded_xcch_tx.h"
#include "dsp54_diag_rx_conjugation.h"
#include "dsp/host/dsp54_tx_ram_oracle_observer.h"
#include "dsp/host/dsp_driver.h"
#include "dsp/host/dsp_services.h"
#include "dsp/mdi/mdi_trace.h"
#include "machine/machine.h" // slice 3.3 transitional machine_from_mad2()

struct Mad2;
struct Dsp54;
struct CobbaRfCaptureSetupState;

/* Typed TX RAM collector subowner. */
typedef struct Dsp54CodedXcchTxRuntime {
    Dsp54CodedXcchTxState collector;
    uint8_t lanes_ready;
} Dsp54CodedXcchTxRuntime;

/* Heap-owned RF bridge state kept outside the raw snapshot contract.  The
 * coded-xCCH collector is ordinary modeled RF behavior; only the conjugation
 * member below is diagnostic policy.  The reserved pointer slot below aliases
 * this transient owner. */
typedef struct Dsp54RfRuntime {
    Dsp54CodedXcchTxRuntime coded_xcch_tx;
    /* Image-family-specific native TX mailbox. ROM4 exposes the eight-word
     * lane ritual at 0x0284; ROM6 executes the identical ritual at 0x2A84.
     * Keep the physical address in the DSP owner and normalize only at the
     * shared radio collector boundary. */
    uint16_t tx_lane_base;
    /* Diagnostic-only policy state; never owns coded publication. */
    Dsp54DiagRxConjugationState rx_conjugation;
    /* Per-instance because C54x borrows this interest bitmap. */
    uint64_t data_write_interest[UINT16_MAX / 64u + 1u];
} Dsp54RfRuntime;

/* Install the MAD2 store callback's immutable interest bitmap before DSP
 * execution. `rf_runtime` is the already-validated per-instance owner; NULL
 * selects the shared baseline bitmap without policy/env lookup. */
void mad2_dsp_data_write_observers_init(
    struct Dsp54 *dsp, Dsp54RfRuntime *rf_runtime);

Dsp54MachineStamp dsp54_machine_stamp(const struct Mad2 *m);
C54xCorePointerDecision dsp54_diag_core_pointer_observe(
    const struct C54xState *state,
    C54xCorePointerObservation *observation);

enum {
    FCCH_EPOCH_IDLE,
    FCCH_EPOCH_REFINEMENT,
    FCCH_EPOCH_READY,
    FCCH_EPOCH_COMMITTED,
    FCCH_EPOCH_CAPTURED,
    FCCH_EPOCH_LOCKED
};

typedef struct {     int64_t phase_bias_qs;
    uint16_t p0e_last;
    uint16_t p0f_last;
    uint64_t p0f_generation;
    uint64_t ft_next_snapshot;
    /* Persistent event-target discriminator state.  `p0f_target_qs` is in the
     * private SCH-rebased local quarter-symbol epoch, not host RTC time. */
    uint64_t p0f_target_qs;
    uint32_t p0f_target_period_qs;
    uint16_t p0f_target_phase_qs;
    int p0f_target_valid;
    int64_t shared_air_offset_qs;
    int shared_epoch_valid;
    /* Unified opt-in state.  The frame compare is kept in host-cycle units
     * because the bridge pump is host-cycle driven; the epoch and p0F target
     * remain quarter-symbol quantities. */
    int unified_valid;
    uint64_t unified_frame_next;
    uint64_t unified_frame_period_cycles;
    uint64_t unified_generation;
    uint64_t unified_anchor_generation;
    uint32_t rf_anchor_epoch_seen;
    uint32_t unified_phase_qs;
    int unified_phase_valid;
    int unified_rephase_pending;
    int unified_terminal_edge;
    int unified_suppress_stale;
    unsigned log_n;
    int p0f_armed;
} Dsp54CtsiEpoch;

typedef struct {     int valid;
    int frame_anchored;
    uint32_t count;
    uint32_t period;
    uint64_t tick_cycle;
    uint32_t shadow_period;
    unsigned shadow_edges;
    int shadow_valid;
    unsigned generation;
    unsigned log_n;
} Dsp54CounterBlock;

/* The serving CTSI counter keeps running while another logical channel owns
 * the live programming surface.  Save that hardware bank on the first
 * dedicated descriptor and restore it when the resident commits back to a
 * serving descriptor.  This is appended to Dsp54BridgeCtx so v4 raw-context
 * snapshots remain prefix-compatible with later envelopes. */
typedef struct {
    Dsp54CounterBlock saved_counter;
    int dedicated;
    int traffic_dedicated;
    int saved_valid;
    int restore_pending;
    int save_eligible;
    unsigned generation;
    /* Stable local phase left by the cold 4944->5000 shadow transition,
     * measured against the repeating handset-local SCH frame deadline. */
    uint32_t phase_trim_qs;
    int phase_trim_valid;
    /* A traffic-return op02 can carry a one-frame local epoch correction
     * while the retained serving counter has already delivered that boundary
     * terminal.  Keep the retired slots for snapshot layout compatibility;
     * the external install-boundary bank below owns live return timing. */
    int return_terminal_pending;
    uint16_t return_terminal_timing;
    uint16_t return_terminal_reserved;
    uint64_t return_terminal_after_generation;
} Dsp54CtsiServingBank;

/* A same-tick P10 sample followed by P0E=0x249E installs a replacement frame
 * bank.  A pre-traffic seed may arrive with no finite P04 image; the cold
 * serving bootstrap instead exposes P04=0x0834 and uses the explicit initial
 * installation state below.  Later transactions may reuse the already-valid
 * retained bank while that same serving receive profile is visible.  The
 * following ordinary 0x0ED8 compare advances to the next 5000-qs terminal
 * once.  `pending` is a tiny transaction state machine:
     * 0=idle, 1=await first later 0x0ED8, 2=await the exact next 0x1387 restore,
     * 3=await the initial generic 0x1387 serving-bank installation.
 * Keep only bus-visible counter/compare provenance here; no resident PC,
 * private DARAM, logical descriptor, call state, or BTS cursor participates. */
typedef struct {
    uint64_t arm_rtc;
    uint64_t arm_tick_cycle;
    uint64_t arm_p0f_generation;
    uint32_t period_qs;
    uint32_t arm_count;
    uint32_t arm_counter_generation;
    uint16_t sampled_p10;
    uint16_t pending;
} Dsp54CtsiInstallBoundary;

/* Persistent 5000-quarter-symbol phase bank used by the external P0F event
 * comparator.  The live P10 counter may be reprogrammed by a transient P0E
 * terminal (for example 0x15F8/5625 qs), but the P0F GSM event bank keeps its
 * own whole-qstep phase lattice.  This state is intentionally appended at the
 * bridge-context tail so older snapshot prefixes remain byte-compatible. */
typedef struct {
    int      valid;
    uint32_t phase_qs;
    uint64_t tick_cycle;
} Dsp54CtsiP0fPhaseBank;


/* Hardware-visible selection latch for the P0F compare path.  Selection is
 * distinct from retained phase validity: after serving return the path stays
 * selected (PRE_TRAFFIC) while the retained bank is invalid, so the compare
 * naturally uses the visible P10 counter until a fresh seed.  The intermediate
 * traffic-observed state is distinct from both pre-traffic and off. */
#define DSP54_CTSI_P0F_SELECTED_OFF             0u
#define DSP54_CTSI_P0F_SELECTED_PRE_TRAFFIC     1u
#define DSP54_CTSI_P0F_SELECTED_TRAFFIC_OBSERVED 2u

/* FCCH-inject arm transitions shared by the tick and the focused unit test:
 * due() is the exact arm predicate, fired() advances one-shot/EVERY. */
int dsp54_fcch_inject_due(const Dsp54HotEnv *env, uint64_t dsp_steps);
void dsp54_fcch_inject_fired(Dsp54HotEnv *env, uint64_t dsp_steps);

/* FCCH->SCH timer-phase join (Unit 11, was a monolith file-static) */
typedef struct {
    int pending_service;
    uint64_t generation;
    uint64_t correction_host;
    uint64_t programmed_deadline;
    uint64_t serviced_host;
    uint64_t serviced_master_qs;
} Dsp54CtsiSchPhaseJoin;

/* ---- Remaining semantic scalars (Unit 9 bulk migration) ---- */
typedef struct {
    int b195trace_on;
    uint32_t b195trace_lo;
    uint32_t b195trace_hi;
    int daramtrace_init;
    int daramtrace_on;
    uint32_t daramtrace_lo;
    uint32_t daramtrace_hi;
    int ratio_num;
    int intvec;
    int log;
    int intrepeat;
    int reserved_frameint;
    int reserved_frameper;
    uint64_t reserved_frameafter;
    int p27_init;
    int p27_on;
    unsigned long long dspint_edges;
    uint64_t host_cycle;
    uint64_t dsp_advanced_cycle;
    uint64_t intrepeat_next_cycle;
    uint64_t reserved_frame_next_cycle;
    int ctsi_port0e_shadow_pending;
    uint16_t ctsi_port0e_shadow_value;
    unsigned ctsi_port0e_shadow_edges;
    unsigned ctsi_port0e_shadow_generation;
    int ctsi_counter_immediate_frame_pending;
    uint64_t ctsi_counter_immediate_frame_deadline;
    int ctsi_port10_latch_valid;
    uint16_t ctsi_port10_latched_value;
    uint64_t ctsi_port10_latched_rtc;
    int hwtrace;
    unsigned hwtrace_max;
    unsigned hwtrace_arm_n;
    unsigned hwtrace_timer_arm_n;
    unsigned hwtrace_timer_fire_n;
    unsigned hwtrace_xcch_timer_arm_n;
    unsigned hwtrace_xcch_timer_fire_n;
    unsigned hwtrace_block_n;
    unsigned hwtrace_xcch_block_n;
    unsigned hwtrace_int0_n;
    unsigned hwtrace_xcch_int0_n;
    unsigned hwtrace_cobba_n;
    unsigned hwtrace_report_n;
    unsigned hwtrace_report_max;
    int reserved_p2d_init;
    uint16_t reserved_p2d_val;
    int reserved_p2d_toggle;
    uint16_t reserved_p2d_state;
    uint32_t port1_addr;
    uint32_t port1_waddr;
    uint16_t port0_latch;
    int port_init;
    int rflog;
    int rf_capture_readout_armed;
    int rfprodtrace;
    unsigned rfprodtrace_n;
    int fcchpairtrace;
    int rf_nobcchalign;
    int schtimer_diag_armed;
    unsigned ctsi_int2_window_log_n;
    uint64_t ctsi_tick_rtc;
    uint64_t ctsi_mode4_terminal_target;
    uint64_t ctsi_mode4_terminal_last_write;
    unsigned ctsi_mode4_terminal_anchor_n;
    int ctsi_presch_compare_held;
    int ctsi_presch_compare_released;
    uint32_t ctsi_presch_compare_qs;
    uint64_t ctsi_presch_compare_deadline;
    int ctsi_terminal_deferred;
    uint64_t ctsi_terminal_deferred_host;
    unsigned ctsi_terminal_defer_n;
    unsigned ctsi_terminal_replace_n;
    unsigned ctsi_port10_trace_n;
    unsigned ctsi_port1315_trace_n;
    unsigned ctsi_port1315_prelock_n;
    unsigned ctsi_port1315_write_n;
    unsigned ctsi_port1315_write_prelock_n;
    unsigned ctsi_port0d_trace_n;
    unsigned ctsi_port0e_trace_n;
    unsigned ctsi_port0e_read_trace_n;
    unsigned ctsi_port0f_trace_n;
    unsigned ctsi_58e0_trace_n;
    uint16_t rxstream_on;
    unsigned ctsi_port0f_prelock_n;
    unsigned ctsi_port12_trace_n;
    uint16_t ctsi_port0e_last_write;
    uint64_t ctsi_port0e_anchor_host;
    uint16_t ctsi_port0e_anchor_value;
    uint16_t ctsi_port0f_last_write;
    uint64_t ctsi_port0f_generation;
    int ctsi_shadow_pending;
    uint16_t ctsi_shadow_value;
    uint64_t ctsi_shadow_program_generation;
    uint64_t ctsi_shadow_program_epoch;
    uint64_t ctsi_shadow_program_host;
    uint64_t ctsi_shadow_bank_generation;
    uint64_t ctsi_shadow_active_generation;
    unsigned ctsi_shadow_program_n;
    unsigned ctsi_shadow_commit_n;
    uint16_t ctsi_port0f_script_prev;
    int ctsi_port0f_script_valid;
    unsigned ctsi_port0f_script_seq;
    uint64_t ctsi_trace_epoch_generation;
    unsigned ctsi_arm_ledger_n;
    unsigned ctsi_frame_ledger_n;
    unsigned ctsi_frame_xcch_ledger_n;
    unsigned ctsi_frame_sequence_n;
    int ctsi_persist_frame_valid;
    /* Execution-affecting state formerly hidden in c54x_tick() function
     * statics.  These must travel with the D54SNAP context so a cross-process
     * resume observes the same edge baselines and lifecycle phase as a cold
     * continuation.  Diagnostic counters/latches remain process-local. */
    uint64_t hint_irq_seen;
    /* C54x BSCR.b3 rising-edge counter.  Although maintained by the core,
     * this is execution state (the host HINT->IRQ4 comparator consumes its
     * absolute value), so carry it in the bridge snapshot across processes. */
    uint64_t bscr_hint_edges;
    uint16_t ring_fiq_rcv;
    uint16_t ring_fiq_snd;
    int      rf_aligned_stream;
    /* Former process-local FIFO provenance observer latch. Retained only to
     * preserve the raw v4-v7 context prefix; current snapshots keep it zero. */
    int      reserved_rf_prov_mode2_armed;
    uint16_t rf_xcch_last_mode;
    int      reserved_seed_daram_done;  /* Preserve the bridge snapshot layout. */
    uint16_t rf_capture_setup_last_mode;
    uint16_t rf_capture_setup_last_desc;
    int      ts0_seen0080;
    uint64_t cobba_cb_next;
    int      cobba_loopback_done;
    uint64_t cobba_loopback_echo_cycle;
    int cobbalog;
    uint16_t cobba_p2d_last;
    int rf_windowtrace;
    unsigned rf_window_seq;
    Dsp54RfSynthState synth;
    unsigned port040b_trace_n;
    int ratio_den;
    uint32_t port2_addr;
    /* Reserved raw v4-v7 snapshot slot. Port 3 is a hardware readback latch,
     * not an alias into DSP-private/HPI memory. */
    uint32_t reserved_port3_addr;
    uint32_t port2_waddr;
    uint16_t p27_val;

    /* Preserve the raw-v8 slot layout for snapshot compatibility. The old
     * RACH join remains retired; its first pointer-sized slot aliases the
     * nonserialized per-instance RF diagnostic runtime. */
    union {
        struct Dsp54 *reserved_rach_dsp; /* ABI-compatible retired name */
        Dsp54RfRuntime *rf_runtime;
    };
    uint16_t reserved_rach_w1838;
    int reserved_rach_write_mask;
    unsigned reserved_rach_epoch;
    unsigned reserved_rach_pending_epoch;
    int reserved_rach_pending;
} Dsp54Sem;

typedef struct Dsp54BridgeCtx {
    struct Mad2*  owner;   /* owning Mad2 instance */
    struct Dsp54* dsp;     /* C54x core handle (was file-static g_dsp) */
    int           state;   /* bridge availability (was g_state):
                              0 = untried, 1 = active, -1 = unavailable */
    CobbaP39State p39;     /* P39 partial-transaction state (Unit 4) */
    DspDriverState drv;   /* backend-owned driver handshake (F-A): mailbox
                             acks, code-block upload, self-test, heartbeat,
                             running latch — one backend active per boot */
    DspTickServices tick_svc; /* hot scheduler view retained while the C54x
                             core invokes synchronous port callbacks */
    /* Bridge-owned stable BTS-service port. Its member pointers are derived
     * from the dispatch-fresh RF service and rebound after context restore. */
    GsmRfRachServiceContext rach_service;

    /* HPI control space (Unit 5 slice 2) */
    int  cosim_active;                 /* was g_cosim (DSP54_COSIM selection) */
    unsigned long long dspint_edges;   /* doorbell strobes seen (diag-gated log) */

    /* Reset-edge state (Unit 5 slice 3; was g_dsp_run/g_release_n). dsp_run is
     * zero-init (held) and only the 0x20002 release edge ever sets it. */
    int  dsp_run;
    int  release_count;

    /* Mailbox / host-command domain (Unit 6): CMDLEVEL comparator line state
     * and the CTSI ownership-probe latches that gate its bit-3 edge. */
    int  cmdlevel_knob;                /* -1 unparsed; DSP54_CMDLEVEL */
    int  cmdlevel_state;               /* current comparator level */
    unsigned long long cmdlevel_edges;
    int  serving3800_held, serving3800_released;
    uint64_t serving3800_hold_host;
    unsigned serving3800_hold_n;
    int  terminal_held, terminal_released;
    uint64_t terminal_hold_host;
    unsigned terminal_hold_n;

    int  hpivec;                       /* host-cmd doorbell vector (-1 unparsed) */
    int  commlog;                      /* DSP54_COMMLOG knob cache (-1 unread) */

    /* CTSI domain state (Unit 7 slice 1) */
    Dsp54CtsiEpoch     epoch;
    Dsp54CounterBlock  counter;

    /* Slot timer (slice 2).  scale defaults to 12 host cycles per qs. */
    int      slottimer_knob;      /* -1 unparsed */
    long     slottimer_scale;
    uint64_t slottimer_deadline;  /* 0 = disarmed */
    uint16_t slottimer_framelen;
    uint32_t slottimer_qs;
    unsigned long long slottimer_fires;
    /* P0E periodic frame cadence.  A port-0x0E write arms the shared compare
     * when idle; the expiry re-arms iff no port-0x0F write intervened
     * (generation-guarded: every P0F write bumps ctsi_port0f_generation at
     * the write boundary, retiring the P0E cadence with zero P0F-path diff).
     * Zero-init is the correct initial state (disarmed). */
    int      slottimer_p0e_armed;     /* 1 = pending deadline is P0E-sourced */
    uint64_t slottimer_p0e_armed_gen; /* port0f generation sampled at P0E arm */
    /* Frame-sync executor state.  These values used to be function-static
     * locals in c54x_tick(), so a fresh-process machine snapshot restored the
     * C54x core and bridge context but restarted the live frame deadline from
     * host time.  Keep only the execution-affecting deadline and cadence
     * baselines here; diagnostic counters remain process-local. */
    uint64_t frame_tick_next;
    int64_t  frame_tick_last_cur;
    uint16_t frame_tick_last_mode;

    /* Free-running local frame compare (slice 2) */
    int      free_frame_valid;
    uint64_t free_frame_next;
    unsigned free_frame_generation;

    /* Read-only FCCH->SCH timer-phase join (Unit 11): carries one correction
     * generation through the first serviced frame edge and the subsequent
     * mode-2 provenance arm; never changes a deadline or RF cursor. */
    Dsp54CtsiSchPhaseJoin sch_phase_join;

    /* Tick pacing (Unit 8 slice 1): sub-instruction remainder of the
     * host->DSP clock-ratio conversion. */
    uint64_t dsp_cycle_remainder;

    /* COBBA parallel port adapter (Unit 8 slice 2) */
    Dsp54CobbaPar cobba_par;

    /* COBBA serial register-file adapter (Unit 11 item 3) */
    Dsp54CobbaRegs cobba_regs;

    /* Remaining semantic scalars (Unit 9 bulk migration) */
    Dsp54Sem sem;

    /* Snapshot envelope cache (Unit 10): captured core image bytes */
    void*   snap_cache;
    size_t  snap_len;

    /* RF block producer (slice 2) */
    uint64_t rf_block_next;
    unsigned rf_block_generation;
    uint64_t rf_block_retained_next;
    int      rf_block_retained_valid;
    int      rf_block_retune_seeded;

    /* Appended in D54SNAP v5; do not insert older-schema fields after this
     * point without adding an explicit snapshot migration. */
    Dsp54CtsiServingBank ctsi_serving_bank;

    /* Appended in D54SNAP v8. The resident ROM reads P03 before modifying its
     * setup and enable bits, so the complete external port latch is hardware
     * state. Bit 0 continues to drive sem.rxstream_on. */
    uint16_t port3_latch;

    /* Appended in D54SNAP v9. P04 is the external finite receive-profile
     * publication. Its observed 0032 measurement profile keeps the shared
     * CTSI cadence, while capture profiles use the 32-qs FIFO producer. The
     * following P03 falling edge consumes the publication. */
    uint16_t port4_latch;

    /* Appended in D54SNAP v10. This peripheral classifier records the
     * handset-local FCCH detector terminal and progress through the external
     * P04/P29 SCH acquisition transaction. */
    uint64_t fcch_epoch_origin_qs;
    uint16_t fcch_epoch_stage;
    uint16_t fcch_epoch_p29_stage;

    /* Appended in D54SNAP v11. P04 publishes a finite receive image; the
     * complete closed-gate setup -> two open-gate P29 updates transaction
     * transfers ownership of that image to the subsequent P27 readout. */
    uint16_t capture_p29_stage;

    /* Appended in D54SNAP v12. Keep the raw P0F word and its hardware timer
     * bank with the active compare.  The live delay is phase transformed and
     * later P0F writes may target an inactive shadow bank, so neither is a
     * faithful substitute for the compare that actually expires. */
    uint16_t ctsi_port0f_active_value;
    uint16_t ctsi_port0f_active_phasebank;

    /* Appended in D54SNAP v13.  Hardware-visible retained-P0F ownership:
     * 0=off, 1=retained pre-traffic, 2=traffic observed awaiting the exact
     * serving-return P03 edge. */
    uint16_t ctsi_port0f_phasebank_selected;
    uint16_t ctsi_p29_sweep_state;

    /* Appended in D54SNAP v14. External ordinary-P29 image classifier state;
     * diagnostic evidence only, not a receiver-clock ownership latch. */
    uint16_t ctsi_p29_image_state;

    /* Appended in D54SNAP v15. External P03/P04/P0F capture-source lifetime.
     * A completed 0834/01F4
     * phase-bank window holds the frame-source INT0 quiet from P03 falling
     * edge until the next P03 rising edge. */
    uint16_t ctsi_rx_frame_hold;

    /* Appended in D54SNAP v16.  Hardware-visible DSP-to-COBBA transmit
     * transaction: P21 control 0x0A00, exactly fifteen P27 words, then P21
     * 0x0600.  This replaces the retired private-DARAM RACH observer. */
    struct {
        uint16_t words[15];
        uint16_t count;
        uint16_t active;
        uint16_t overflow;
    } p27_tx;

    /* Investigation-only TX frame epoch.  This state is deliberately
     * separate from the legacy free_frame_* scaffold (RX/frame-executor
     * ownership) and from the live P10/P0E counter.  It is seeded only by a
     * validated local SCH/P29 commit and then advanced on the 5000-qs lattice.
     * Keep it at the context tail so older snapshot prefixes remain stable. */
    int      tx_frame_epoch_valid;
    uint64_t tx_frame_epoch_next;
    unsigned tx_frame_epoch_generation;
    uint32_t tx_frame_epoch_phase_qs;

    /* Appended in D54SNAP v17.  A finite external P0F event sequence owns
     * the GSM frame identity of the following P21/P27 RACH transaction.  The
     * 01F4 write starts the sequence; 03E8, 0612 and 09C4 advance it.  P21
     * 0A00 binds that start cycle to the payload, whose later 09C4 expiry is
     * a distinct release edge. */
    uint64_t rach_tx_script_start_cycle;
    uint64_t p27_tx_request_cycle;
    uint16_t rach_tx_script_stage;
    uint16_t p27_tx_request_valid;

    /* Appended in D54SNAP v18. One-shot external P10/P0E frame-bank
     * handover, consumed by the later P0F=0x0ED8 compare. */
    Dsp54CtsiInstallBoundary ctsi_install_boundary;

    /* Appended in D54SNAP v19.  The selected P0F event bank advances on a
     * persistent 5000-qs lattice, independent of transient P0E terminal
     * programming in the visible P10 counter. */
    Dsp54CtsiP0fPhaseBank ctsi_p0f_phasebank;

    /* Appended in D54SNAP v25.  pa4-strobed measurement-engine completion:
     * strobe-prefix progress, arm deadline (core-instruction time base)
     * and pending-completion flag. Plain integers: snapshot-safe, calloc-
     * zeroed on context creation. */
    Dsp54MeasEngine meas_engine;

    /* Appended in D54SNAP v26.  NSK/NSB search-dwell channel walk: the
     * consecutive-deduped ARFCN of every unlocked tune, newest at
     * hist_n - 1.  A dwell on a previously walked channel is the
     * out-of-sequence verify revisit (production 5130: ...885,600,512...),
     * which needs timed burst-context words; first-visit sequential power
     * dwells keep the scan-block tone.  Plain integers: snapshot-safe,
     * calloc-zeroed on context creation.  Read only by the NSK/NSB dwell
     * predicates, so other models keep exact behavior. */
#define SEARCH_DWELL_HIST_N 256u
    uint16_t search_dwell_hist[SEARCH_DWELL_HIST_N];
    uint32_t search_dwell_hist_n;
/* Appended in D54SNAP v27. Pre-P04 dwell persistence: consecutive RX
 * clock blocks served on the current tune without an intervening synth
 * retune (reset in synth_tune). A power-scan dwell completes in a
 * handful of blocks; the nominated-cell hunt persists for thousands
 * (observed 5130: ~800K-step open window, then op8A). Past
 * SEARCH_SERVE_PERSIST_BLOCKS the serving arm switches the dwell from
 * scan tone to live air. Calloc-zeroed on creation; read only by the
 * NSK/NSB dwell serve. */
#define SEARCH_SERVE_PERSIST_BLOCKS 64u
    uint32_t search_serve_n;

    /* Appended in D54SNAP v29. Shared handset-local RF counter used by the
     * topology-owned PA09 compare scheduler; image protocols may bind their
     * own additional timer adapters independently. */
    uint8_t selected_image_protocol;
    uint8_t selected_image_protocol_valid;
    Dsp54BridgeRfCounter rf_frame_counter;
    Dsp54Pa09CompareState pa09_compare;

    /* Appended in D54SNAP v30. Testable ROM6 timed-output hypothesis. The
     * pending P04 output deadline/generation is independent of PA15 and the
     * 32-quarter-symbol RF block producer. */
    Dsp54BridgeTimedOutput timed_output;

    /* Appended in D54SNAP v31. Independent peripheral request/mask
     * state. API HPI words 0x0854/0x0855 remain payload storage and do not
     * initialize this state. PA2 becomes readable after an explicit PORTW. */
    Dsp54BridgeRequests requests;

    /* Appended in D54SNAP v33. ROM6 acquisition punch-train probe
     * (single-shot reaction test): counts once-per-frame P0E=0x1387
     * punches at stable phase under the ROM6 protocol and performs one
     * validated-SCH handoff. No re-arm: after the single commit the DSP's
     * own reaction (retap rate, dedicated progress) is the measurement.
     * Plain integers: snapshot-safe, calloc-zeroed on context creation. */
    uint64_t rom6_acq_last_punch_rtc;
    uint32_t rom6_acq_train;
    uint32_t rom6_acq_phase_ref;
    uint8_t rom6_acq_committed;

    /* Appended in D54SNAP v43. Bench scalar probes (preserve/restore,
     * 2026-11-13) prove P0C writable readback mask 0x003C: OR FFFF reads
     * 0x003C, singles 0x04/0x08/0x10/0x20 each stick, 0x01/0x40/0x0200 read
     * back 0, full mask still set after 8192+65536 NOPs. Only the proven
     * mask is retained; its control function is unverified. Calloc-zeroed
     * on creation (baseline 0). */
    uint16_t port0c_latch;

    /* Appended in D54SNAP v44. Bench probes prove P13 writable readback
     * mask 0x000F, held after 8192+65536 NOPs. Function unverified. */
    uint16_t port13_latch;

    /* D54SNAP v45. Last sampled legacy MCU mailbox tail belongs to this bridge.
     * Restore retains the baseline, and reset establishes a fresh one. */
    uint16_t mdi_post_tail;
    uint8_t mdi_post_seen;

    /* ATD1/ATD3g: earliest grant-stamp cycle at which selected bridge
     * services can next fire, computed by
     * dsp54_bridge_compute_next_due. NOT published per tick and NOT
     * consumed by any scheduling decision: the bound covers selected
     * deadlines only (ATD2 showed real work firing earlier), so it is
     * reachable only through the test shim until a consumer has a
     * complete due-work proof. Transient: serialized as zero. */
    uint64_t next_due_mono;
    uint64_t next_due_generation;

    /* Immediate FIFO IRQ ownership survives P0F expiry and P03 close.
     * The next receive arm or a different P04 profile replaces it. */
    uint8_t rf_block_irq_owner;
    uint64_t rf_early_common_slot;

} Dsp54BridgeCtx;

/* Request adapters own protocol selection, diagnostics and fault policy. */
int dsp54_bridge_requests_selected(const Dsp54BridgeCtx *ctx); /* ROM6 policy. */
int dsp54_bridge_request_ports_independent(const Dsp54BridgeCtx *ctx);
void dsp54_bridge_interrupt(Dsp54BridgeCtx *ctx, int vec);
uint16_t dsp54_bridge_requests_read_pa1(const Dsp54BridgeCtx *ctx);
uint16_t dsp54_bridge_requests_peek_pa2(const Dsp54BridgeCtx *ctx,
                                       uint8_t *valid);
int dsp54_bridge_requests_read_pa2(Dsp54BridgeCtx *ctx,
                                  Dsp54MachineStamp now, uint16_t *mask);
void dsp54_bridge_requests_write_pa2(Dsp54BridgeCtx *ctx, uint16_t mask);
uint16_t dsp54_bridge_requests_assert(Dsp54BridgeCtx *ctx,
                                     Dsp54MachineStamp now,
                                     uint16_t source_bits);
uint16_t dsp54_bridge_requests_ack(Dsp54BridgeCtx *ctx,
                                  uint16_t acknowledge_bits);
void dsp54_bridge_requests_mcu_fiq_ack(Dsp54BridgeCtx *ctx,
                                      Dsp54MachineStamp now,
                                      const DspFiqAckEvent *event);
void dsp54_bridge_requests_timed_output_complete(Dsp54BridgeCtx *ctx,
                                           Dsp54MachineStamp now);

/* ROM6 P04 timed-output adapter. The caller projects neutral handset time
 * and the host-cycle stamp; this boundary owns neither core nor BTS state. */
int dsp54_bridge_timed_output_selected(const Dsp54BridgeCtx *ctx);
int dsp54_bridge_timed_output_port_write(Dsp54BridgeCtx *ctx,
                                         uint16_t port, uint16_t value,
                                         Dsp54MachineStamp now,
                                         uint64_t host_cycle);
void dsp54_bridge_timed_output_counter_reprogrammed(Dsp54BridgeCtx *ctx,
                                                    Dsp54MachineStamp now,
                                                    uint64_t host_cycle);
void dsp54_bridge_timed_output_service(Dsp54BridgeCtx *ctx,
                                      Dsp54MachineStamp now,
                                      uint64_t host_cycle);

void dsp54_ctsi_counter_advance(Dsp54BridgeCtx* c, Dsp54MachineStamp now);
void dsp54_ctsi_counter_sync(Dsp54BridgeCtx* c, Dsp54MachineStamp now);
void dsp54_ctsi_counter_program_p0e(Dsp54BridgeCtx* c, Dsp54MachineStamp now,
                                    uint16_t value,
                                    int frame_anchor_commit);
int dsp54_ctsi_install_boundary_p0e(Dsp54BridgeCtx *c, Dsp54MachineStamp now,
                                    uint16_t value,
                                    int frame_anchor_commit,
                                    uint16_t port4_latch,
                                    uint16_t sampled_p10,
                                    uint64_t p0f_generation);
uint64_t dsp54_ctsi_install_boundary_adjust_p0f(
    Dsp54BridgeCtx *c, Dsp54MachineStamp now, uint16_t value,
    uint64_t p0f_generation, uint64_t ticks);
uint32_t dsp54_ctsi_counter_value(Dsp54BridgeCtx* c, Dsp54MachineStamp now);
uint16_t dsp54_diag_pc(void);



#endif /* DSP54_BRIDGE_INTERNAL_H */

/* ---- CTSI adapter exports (Unit 11: bodies live in dsp54_bridge_ctsi.c) ---- */
struct Dsp54Status;
struct CobbaRfContractState;

/* ---- Monolith helpers shared with the tick TU (Unit 11 item 2) ---- */
void hot_env_lazy(void);
void dsp54_portledger_env_lazy(void);
void port_lazy(void);
void slottimer_lazy(void);
void dsp54_mcu_hpi_write(uint32_t a, uint16_t value);
void cmdlevel_eval(uint64_t dsp_steps);
void dsp54_cmdlevel_cache_invalidate(void);
uint16_t dsp54_cmdlevel_request_word(uint16_t raw_port1,
                                     uint16_t mdisnd_tail,
                                     uint16_t mdisnd_head);
uint16_t mcu_word(DspMem mem, uint32_t a);
void mcu_set_word(DspMem mem, uint32_t a, uint16_t v);
int  p03schedtrace_pc(uint16_t pc);
void p03schedtrace_emit(uint64_t rtc_mono, uint64_t dsp_steps, uint16_t pc, const char *event,
                        uint16_t p03);
void hwtrace_rf_state(const struct CobbaRfContractState *rf);
void hwtrace_cobba_state(void);
void pcm_capture_codec_frame(struct Mad2 *m, uint16_t pa, uint16_t val,
                             uint64_t cycle, uint32_t rate);
void c54x_lazy_init(struct Mad2 *m);
void c54x_tick(void *ctx, const DspTickServices *svc);
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
/* Bridge-harness seam: service one due slottimer compare without running a
 * full tick (no DSP stepping, no FRAMETICK).  Test-only.  The RF aggregate
 * travels as void* so this seam adds no debt-counted reference to it. */
void dsp54_ctsi_test_service_slottimer(Dsp54MachineStamp now, void *rf);
#endif
/* HPI ring-byte reader for the shared MDI tracer (body in tick TU). The CTSI
 * seam above is live (test_ctsi_slottimer). */
uint8_t c54x_mdi_peek(const struct Mad2 *m, void *ctx, uint32_t mcu_addr);
/* Shared-HPI ring sampler (body in tick TU; Dct3Machine* param is 9B
 * owner-method work). */
int c54x_ring_snapshot_sample(struct Dct3Machine *mach, int full_required);
/* 9A-13 transitional hub helpers (composition edge, defined in
 * mad2_dsp_c54x.c which may keep machine.h; 9B owner-method work). */
void c54x_hub_pending_snapshot(void *ctx, unsigned *irq, unsigned *fiq);
int c54x_hub_ccont_frame_bit(void *ctx);
int c54x_hub_pcm_sample(void *ctx, int16_t *sample);
void c54x_hub_pcm_capture(void *ctx, int pc_on, uint16_t frame_word,
                          uint64_t cycle, uint32_t rate);
void c54x_hub_lazy_init(void *ctx);
void c54x_hub_mailbox_tick(void *ctx);
void c54x_hub_ring_snapshot_sample(void *ctx);
void c54x_hub_mdi_cosim_poll(void *ctx);
void c54x_hub_mdi_idle_heartbeat(void *ctx);
const MdiCursorSnapshot *dsp54_ring_snapshot_current(void);
void dsp54_ring_snapshot_invalidate(void);

/* ---- COBBA adapter exports (Unit 11 item 3: bodies in dsp54_bridge_cobba.c) ---- */
struct CobbaRfState;
struct CobbaRfContractState;
void dsp54_bridge_slottimer_service(Dsp54BridgeCtx *bridge,
                                    Dsp54MachineStamp now,
                                    const DspTickServices *services);
int host_obs_admit(void);
/* Instance-routed gated contract peek for bridge behavioral sites (refactor
 * Phase 6 flip): fail-closed like dsp54_diag_rf_contract_state. Slice 3.4
 * narrowed the port: takes the owning machine's CobbaRfState directly
 * instead of the whole Mad2. Body in dsp54_bridge_diag.c. */
void bridge_rf_contract_peek(struct CobbaRfState *rf,
                             struct CobbaRfContractState *out);
void cobba_lazy(void);
void cobba_par_lazy(void);
void cobba_p39_control(uint16_t val);
void cobba_p39_write(uint16_t val);
int  cobba_p39_read(uint16_t *value);
void cobba_spc_write(uint16_t mmr, uint16_t val);
/* ---- Backend lifecycle / snapshot envelope (Unit 11 final slice:
 * lifecycle bodies in dsp54_bridge_lifecycle.c; envelope and staging bodies
 * in dsp54_bridge_snapshot.c; active-context pointer and Dsp54HotEnv remain
 * owned by dsp54_bridge_lifecycle.c) ---- */
void   c54x_reset_ctx(void *ctx, const DspHostServices *svc);
int    c54x_backend_can_warm_reset(const Dsp54BridgeCtx* c);
void   dsp54_rf_monitor_invalidate_core_binding(Dsp54BridgeCtx *c);
void   c54x_backend_warm_reset_bind_p39(Dsp54BridgeCtx *c,
                                        const DspTickServices *tick_services);
void   c54x_backend_warm_reset_bind_p39_from_machine(Dsp54BridgeCtx *c,
                                                     const void *mach_cookie);
void   c54x_backend_set_tick_resolver(DspTickServices (*fn)(const void *));
void   c54x_backend_warm_reset_rebind_oracle(Dsp54BridgeCtx *c,
                                             struct Dsp54 *dsp);
void   c54x_backend_bind_descriptor_oracle(Dsp54BridgeCtx *bridge,
                                           struct Dsp54 *dsp,
                                           const void *program,
                                           size_t program_bytes,
                                           int selected_rom6);
void   c54x_backend_warm_reset(Dsp54BridgeCtx* c,
                               const DspTickServices *tick_services,
                               Dsp54MachineStamp stamp, uint16_t pc);
void   c54x_backend_destroy(void *ctx);
void dsp54_bridge_snapshot_set_active_ctx(Dsp54BridgeCtx *ctx);
void dsp54_core_snap_stage_dir(const char *dir);
const char *dsp54_core_tmp_path(void);
size_t c54x_snapshot_size_impl(struct Mad2* m);
int    c54x_snapshot_save_impl(struct Mad2* m, void* buf, size_t len);
int    c54x_snapshot_load_impl(Dsp54BridgeCtx* c, const void* buf, size_t len,
                               const struct Dct3Machine* mach,
                               const DspRadioPort* live_radio);


/* ---- Port-dispatch exports (Unit 11 item 4: bodies in dsp54_bridge_ports.c) ---- */
void portledger_emit(Dsp54MachineStamp now, uint16_t pa, char dir,
                     uint16_t val, int writer_pc_available,
                     uint16_t writer_pc);
int dsp54_p27_tx_observe(Dsp54BridgeCtx *c, uint16_t pa, uint16_t val);
void dsp54_rach_tx_p0f_observe(Dsp54BridgeCtx *c, uint16_t value,
                               uint64_t write_cycle);
int dsp54_p27_tx_release(Dsp54BridgeCtx *c, uint16_t active_p0f,
                         uint64_t *request_cycle);
uint16_t c54x_port_read(void *opaque, uint16_t pa);
void c54x_port_write(void *opaque, uint16_t pa, uint16_t val);
void c54x_port_write_with_pc(void *opaque, uint16_t pa, uint16_t val,
                             uint16_t pc);
Dsp54BridgeCtx *dsp54_bridge_active_ctx(void);
void dsp54_bridge_activate_ctx(Dsp54BridgeCtx *c);
void hot_env_lazy(void);
void rf_window_note_block(unsigned events);
int rf_window_core_state(uint16_t *mode, uint16_t *desc,
                         uint16_t *count, uint16_t *b1);
uint16_t c54x_rf_channel(struct CobbaRfState *rf);
int dsp54_tick_ratio_budget(uint64_t elapsed_host_cycles, uint64_t num,
                            uint64_t den, uint64_t *remainder);
const char *ctsi_compare_bank_label(void);
void ctsi_58e0_trace(Dsp54MachineStamp now, const struct Dsp54Status *st, const char *edge);
void ctsi_int2_window_arm_log(Dsp54MachineStamp now, uint64_t old_deadline, uint64_t new_deadline, uint32_t qs);
void ctsi_int2_window_expiry_begin(Dsp54MachineStamp now, uint64_t deadline, uint32_t qs);
uint16_t ctsi_epoch_port10(Dsp54MachineStamp now);
const char *ctsi_trace_compare_action(uint64_t old_deadline, uint64_t new_deadline, uint64_t now);
void ctsi_frame_ledger(const char *event, Dsp54MachineStamp now, uint64_t old_deadline, uint64_t new_deadline);
int64_t ctsi_shared_local_qs(Dsp54MachineStamp now);
int ctsi_shared_counter_enabled(void);
int ctsi_epoch_candidate_enabled(void);
uint16_t ctsi_port10_return_value(Dsp54MachineStamp now);
uint16_t ctsi_port0e_return_value(Dsp54MachineStamp now);

/* Bounded, opt-in RX phase ledger.  These hooks only record the external
 * P03 edge and the first subsequent 32-qs producer/INT0 edge; they never
 * select a deadline or mutate CTSI/RF state. */
void ctsi_rx_edge_ledger_p03(Dsp54MachineStamp now, struct CobbaRfState *rf, uint16_t old_p03,
                             uint16_t new_p03, uint16_t p04_latch,
                             uint16_t p0f_active, uint64_t arm_now,
                             uint64_t old_rf_next, uint64_t new_rf_next);
void ctsi_rx_edge_ledger_block(Dsp54MachineStamp now, struct CobbaRfState *rf, const char *path,
                               uint64_t deadline, uint64_t next_deadline,
                               uint64_t events);
void ctsi_rx_edge_ledger_p27_setup(
    Dsp54MachineStamp now, struct CobbaRfState *rf, uint16_t value,
    const struct CobbaRfCaptureSetupState *before,
    unsigned activated, unsigned discarded);
void ctsi_rx_edge_ledger_port(Dsp54MachineStamp now, struct CobbaRfState *rf, int is_write,
                              uint16_t pa, uint16_t value);
void ctsi_rx_edge_ledger_flush(void);
void ctsi_port1315_trace(Dsp54MachineStamp now, int is_write, uint16_t pa, uint16_t value);
void ctsi_epoch_log(const char *event, Dsp54MachineStamp now, uint64_t old_ft_next, uint64_t new_ft_next, uint64_t old_deadline, uint64_t new_deadline, int64_t delta_qs);
void ctsi_epoch_reset(void);
uint64_t ctsi_frame_roll_strict(uint64_t deadline, uint64_t now, uint64_t period);
uint64_t ctsi_free_frame_period_cycles(void);
/* Investigation-only TX frame epoch.  It is seeded by the validated local
 * SCH/P29 commit and then rolled on the nominal 5000-qs lattice; it never
 * reloads or rephases the live P10/P0E counter. */
int ctsi_tx_frame_epoch_advance(Dsp54MachineStamp now);
int ctsi_frame_clock_domain_changed(uint64_t old_period,
                                    uint64_t new_period,
                                    uint64_t cycles_per_qs);
int ctsi_frame_terminal_deliverable(uint64_t period,
                                    int rx_enabled,
                                    uint64_t cycles_per_qs);
int ctsi_rx_frame_hold_begin(uint16_t port4_latch,
                             uint16_t active_port0f_value,
                             int active_phasebank);
uint16_t ctsi_p03_compare_completion(uint16_t port3_latch,
                                     uint16_t active_port0f_value,
                                     int active_phasebank);
void ctsi_int0_deliver(Dsp54MachineStamp now, const char *source, uint64_t events);
Dsp54RfProducerOwnership dsp54_bridge_rf_produce_window(struct CobbaRfState *rf,
                                    uint16_t channel, uint64_t elapsed_qs,
                                    Dsp54RfProducerTrigger trigger);
void dsp54_bridge_descriptor_oracle_service(Dsp54BridgeCtx *bridge,
    Dsp54MachineStamp now, struct CobbaRfOwner *owner, uint64_t cycles_per_qs);
void ctsi_rx_block_async_service(Dsp54MachineStamp now, struct CobbaRfState *rf);
void p0000_window_p03(Dsp54MachineStamp now, struct CobbaRfState *rf,
                      uint16_t old_p03, uint16_t new_p03, uint16_t p04_latch,
                      uint16_t p0f_active, uint64_t arm_now,
                      uint64_t old_rf_next, uint64_t new_rf_next);
void p0000_window_block(Dsp54MachineStamp now, struct CobbaRfState *rf,
                        const char *path, uint64_t deadline,
                        uint64_t next_deadline, uint64_t events);
void p0000_window_p27(Dsp54MachineStamp now, struct CobbaRfState *rf,
                      uint16_t rv);
void p0000_window_p0f(Dsp54MachineStamp now, struct CobbaRfState *rf,
                      uint64_t deadline);
void p0000_window_flush(void);
int ctsi_fcch_p29_sequence_advance(uint16_t *sequence_stage,
                                   uint16_t value, int p03_enabled,
                                   uint16_t port4_latch);
int ctsi_capture_p29_sequence_advance(uint16_t *sequence_stage,
                                      uint16_t value, int p03_enabled,
                                      uint16_t port4_latch);
int ctsi_measurement_p29_sweep_advance(uint16_t *sequence_state,
                                       uint16_t value, int p03_enabled,
                                       uint16_t port4_latch);
int ctsi_measurement_p29_sweep_complete(uint16_t sequence_state);
int ctsi_measurement_p29_image_advance(uint16_t *sequence_state,
                                       uint16_t value, int p03_enabled,
                                       uint16_t port4_latch);
int ctsi_measurement_p29_image_complete(uint16_t sequence_state);
uint64_t ctsi_rx_block_last_delivery_host(void);
void ctsi_rx_block_note_delivery(uint64_t host);
int ctsi_rx_short_block_profile_active(void);
int ctsi_rx_deferred_block_profile_active(void);
int ctsi_rx_immediate_block_profile_active(void);
int ctsi_rx_scan_block_profile_active(void);
int ctsi_rx_search_dwell_profile_active(int bts_locked, uint16_t synth_arfcn);
int ctsi_rx_search_audible_dwell_active(uint16_t channel, uint16_t camped_arfcn,
                                        const CobbaRadio *radio, int noise_dbm);
int ctsi_rx_search_verify_dwell_active(uint16_t synth_arfcn);
void ctsi_search_dwell_record_tune(struct Dsp54BridgeCtx *bc,
                                   uint16_t channel);
int ctsi_rx_sch_terminal_profile_active(void);
int ctsi_rx_profile_known(void);
int ctsi_unknown_profile_halt_armed(void);
void ctsi_unknown_profile_halt(Dsp54MachineStamp now, const char *trigger,
                               uint16_t written);
int ctsi_fcch_epoch_commit(Dsp54MachineStamp now, uint64_t origin_qs);
int ctsi_sch_epoch_commit(Dsp54MachineStamp now, struct CobbaRfState *rf,
                          uint64_t origin_qs);
int ctsi_fcch_sweep_origin(uint64_t close_qs, int sweep_complete,
                           uint64_t *origin_qs);
int ctsi_fcch_origin_stale(uint64_t origin_qs, uint64_t now_qs);
int ctsi_fcch_refinement_complete(uint16_t epoch_stage, uint16_t p04,
                                   uint16_t active_p0f, int phasebank);
uint16_t ctsi_fcch_close_stage(uint16_t current_stage,
                               int detector_terminal);
int ctsi_unified_active_word(uint16_t val, uint32_t *phase_qs);
void ctsi_candidate_log(const char *event, uint64_t old_frame, uint64_t new_frame);
void ctsi_candidate_frame_set(Dsp54MachineStamp now, unsigned long long *frame, unsigned long long value, const char *event);
void ctsi_candidate_frame_add(struct Mad2 *m, unsigned long long *frame, unsigned long long delta, const char *event);
void ctsi_candidate_frame_rephase(Dsp54MachineStamp now, unsigned long long *frame, uint64_t delta_qs);
void ctsi_candidate_reset_on_dsp_hold(Dsp54MachineStamp now);
void ctsi_candidate_p0f_program(Dsp54MachineStamp now, uint16_t value, uint64_t old_deadline, uint64_t deadline);
void ctsi_candidate_p0f_expiry(Dsp54MachineStamp now, uint64_t deadline);
