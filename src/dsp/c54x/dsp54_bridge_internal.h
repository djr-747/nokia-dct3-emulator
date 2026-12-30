/* Private C54x device and scheduler contracts. Each handset owns its
 * bridge through DspOps for the lifetime of the selected backend. */
#ifndef DSP54_BRIDGE_INTERNAL_H
#define DSP54_BRIDGE_INTERNAL_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "dsp54_bridge_hpi.h"
#include "dsp54_bridge_bus.h"
#include "dsp54_bridge_hot_env.h"
#include "dsp54_bridge_port_trace.h"
#include "dsp/host/dsp54_p27_trace.h"

#include "dsp54_device.h"
#include "dsp54_machine_stamp.h"
#include "dsp54_bridge_rf_edge.h"
#include "dsp54_rf_producer_contract.h"
#include "dsp54_bridge_cobba.h"
#include "dsp54_bridge_rf_counter.h"
#include "dsp54_bridge_timed_output.h"
#include "dsp54_bridge_irq.h"
#include "dsp54_bridge_ports_internal.h"
#include "dsp54_bridge_synth.h"
#include "dsp54_rx_sequence.h"
#include "dsp54_tx_port.h"
#include "dsp54_bridge_txlanes.h"
#include "dsp54_coded_xcch_tx.h"
#include "dsp54_diag_rx_conjugation.h"
#include "dsp54_bridge_window.h"
#include "dsp/host/dsp54_tx_ram_oracle_observer.h"
#include "dsp/host/dsp_driver.h"
#include "dsp/host/dsp_services.h"
#include "machine/machine.h"

struct Mad2;
struct Dsp54;

/* Heap-owned RF bridge state. The snapshot saves the native collector
 * by value and reconstructs the write bitmap on restore. Diagnostic
 * conjugation state belongs to the live process. */
typedef struct Dsp54RfRuntime {
    Dsp54CodedXcchTxState coded_xcch_tx;
    /* Image-family-specific native TX mailbox. ROM4 exposes the eight-word
     * lane ritual at 0x0284; ROM5 and ROM6 use 0x2A84.
     * Keep the physical address in the DSP owner and normalize only at the
     * shared radio collector boundary. */
    uint16_t tx_lane_base;
    /* Diagnostic-only policy state; never owns coded publication. */
    Dsp54DiagRxConjugationState rx_conjugation;
    Dsp54WindowObservation window;
    /* Per-instance because C54x borrows this interest bitmap. */
    uint64_t data_write_interest[UINT16_MAX / 64u + 1u];
    /* Local offer only. The snapshot serializes just the native collector. */
    uint64_t tail_since, tail_until;
    uint64_t tail_timing_generation, tail_anchor_generation;
    Dsp54Pa09TraceSelection pa09_trace;
} Dsp54RfRuntime;

static inline uint16_t dsp54_bridge_tx_lane_base(uint8_t protocol)
{
    return protocol == DSP54_RF_PROTOCOL_ROM5 || protocol == DSP54_RF_PROTOCOL_ROM6
        ? 0x2A84u : 0x0284u;
}

/* Install the MAD2 store callback's immutable interest bitmap before DSP
 * execution. `rf_runtime` is the already-validated per-instance owner; NULL
 * selects the detached map until a radio context is installed. */
void mad2_dsp_data_write_observers_init(
    struct Dsp54 *dsp, Dsp54RfRuntime *rf_runtime);

Dsp54MachineStamp dsp54_machine_stamp(const struct Mad2 *m);
/* An explicit 7/2 override has the same numeric defaults as CLKMD.
 * Keep the selected source on the receiving board across core resets. */
enum Dsp54ClockSource {
    DSP54_CLOCK_UNCONFIGURED,
    DSP54_CLOCK_FIRMWARE,
    DSP54_CLOCK_FIXED
};

/* Trace choices belong to the receiving process. A reset keeps its
 * resolved settings and starts fresh output counts. */
typedef struct {
    Dsp54BridgeBus bus;
    Dsp54PortLog ports;
} Dsp54BridgeTracePolicy;

typedef struct {
    Dsp54BridgeTracePolicy policy;
    Dsp54P27Trace p27;
    Dsp54P27History readout;
    unsigned p03_reads, p03_closes, fcch_sweeps;
    Dsp54CtsiCounts ctsi;
    unsigned ctsi_frame_ledger_n;
    unsigned ctsi_frame_xcch_ledger_n;
    unsigned ctsi_frame_sequence_n;
    unsigned rf_window_seq;
    unsigned port040b_trace_n;
    uint64_t dspint_edges;
    uint64_t cmdlevel_edges;
} Dsp54BridgeTrace;

/* Grant, interrupt and peripheral state shared by the tick and ports. */
typedef struct {
    uint64_t host_cycle;
    uint64_t dsp_advanced_cycle;
    int ratio_num;
    int ratio_den;
    Dsp54RfRuntime *rf_runtime;
    uint8_t clock_source;
    uint16_t rxstream_on;
    uint16_t ring_fiq_rcv;
    uint16_t ring_fiq_snd;
    /* The host HINT to IRQ4 comparator consumes the absolute count of
     * BSCR.b3 rising edges. Both baselines must travel with the core. */
    uint64_t hint_irq_seen;
    uint64_t bscr_hint_edges;
    uint64_t ctsi_port0f_generation;
    uint64_t rf_sync_generation;
    uint64_t cobba_cb_next;
    uint64_t cobba_loopback_echo_cycle;
    int cobba_loopback_done;
    int rf_capture_readout_armed;
    uint16_t port0_latch;
    uint16_t cobba_p2d_last;
    Dsp54RfSynthState synth;
} Dsp54Sem;

typedef struct Dsp54BridgeCtx {
    struct Mad2 *owner;
    struct Dsp54 *dsp;
    int state;                 /* 0 untried, 1 active, -1 unavailable */
    int cosim_active;
    int dsp_run;
    uint8_t selected_image_protocol;
    uint8_t selected_image_protocol_valid;
    uint8_t cmdlevel_sample_current; /* ROM5/6 PA1/PA2 sample cache */

    /* Tick dispatch and synchronous port callbacks share this grant. */
    DspTickServices tick_svc;
    uint64_t dsp_cycle_remainder;
    /* Clock origin for ports sampled between two host ticks. */
    uint64_t slice_rtc, slice_dsp, slice_remainder;
    Dsp54Sem sem;
    Dsp54BridgeRequests requests;
    uint32_t frame_period_cycles;
    uint64_t frame_tick_next;
    uint64_t rf_block_next;
    unsigned rf_block_generation;

    /* The validated SCH origin stays fixed until reacquisition. RX keeps
     * its long compare across retunes. Both are absolute MCU cycles. */
    uint64_t sch_frame_origin;
    uint64_t rx_frame_next;
    Dsp54BridgeRfCounter rf_frame_counter;
    Dsp54BridgeTimedOutput timed_output;

    /* The dispatch-fresh RF service supplies borrowed pointers on restore. */
    GsmRfRachServiceContext rach_service;
    CobbaP39State p39;
    Dsp54CobbaPar cobba_par;
    Dsp54CobbaRegs cobba_regs;
    DspDriverState drv;
    int release_count;
    uint8_t cold_upload_payload, cold_upload_mcu_banks;
    Dsp54HpiResident resident_hpi;

    /* Appended in D54SNAP v8. The resident ROM reads P03 before modifying its
     * setup and enable bits, so the complete external port latch is hardware
     * state. Bit 0 continues to drive sem.rxstream_on. */
    uint16_t port3_latch;

    /* Appended in D54SNAP v9. P04 is the external finite receive-profile
     * publication. Its observed 0032 measurement profile keeps the shared
     * CTSI cadence, while capture profiles use the 32-qs FIFO producer. The
     * following P03 falling edge consumes the publication. */
    uint16_t port4_latch;

    /* Contiguous D54SNAP v10 through v15 receive registers. */
    Dsp54RxSequence rx;

    /* D54SNAP v16 P21/P27 payload followed by v17 request timing. */
    Dsp54TxBuffer p27_tx;
    Dsp54TxControl tx;

    /* Appended in D54SNAP v25.  pa4-strobed measurement-engine completion:
     * strobe-prefix progress, arm deadline (elapsed DSP clocks)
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

    /* D54SNAP v33. Keep the commit flag outside the aligned timing
     * record so the following P0C latch retains its original offset. */
    Dsp54AcquisitionCadence acquisition;
    uint8_t acquisition_committed;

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

    /* Immediate FIFO IRQ ownership survives P0F expiry and P03 close.
     * ROM4 retains it across P04 writes until the next P03 arm. */
    uint8_t rf_block_irq_owner;

    Dsp54AccessoryPort accessory;
    /* Keep the acquisition window after the small scheduler fields. */
    Dsp54Pa09CompareState pa09_compare;

    /* Last member. No trace choices or quotas cross snapshot boundaries. */
    Dsp54BridgeTrace trace;
} Dsp54BridgeCtx;

#define DSP54_BRIDGE_SNAPSHOT_BYTES offsetof(Dsp54BridgeCtx, trace)

bool dsp54_legacy_requests_quiet(const Dsp54BridgeCtx *bridge,
                                 const MdiCursorSnapshot *sample);

/* ROM5/6 P04 timed-output adapter. The caller projects neutral handset time
 * and the host-cycle stamp; this boundary owns neither core nor BTS state. */
int dsp54_bridge_timed_output_selected(const Dsp54BridgeCtx *ctx);
static inline int dsp54_bridge_summa_selected(const Dsp54BridgeCtx *ctx)
{
    return ctx && ctx->tick_svc.radio.dsp_image_protocol == DSP54_RF_PROTOCOL_ROM6 &&
           ctx->tick_svc.radio.rf_topology == DSP54_RF_TOPOLOGY_SUMMA_CRFU3;
}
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

uint16_t dsp54_diag_pc(void);

/* Port and clock services. */
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
bool dsp54_grant_stats_active(void);
#endif
#ifdef DSP54_TEST_HOOKS
void dsp54_mcu_hpi_write(uint32_t a, uint16_t value);
#endif
void c54x_reset_radio_interface(Dsp54BridgeCtx *bc);
void c54x_write_reset_control(Dsp54BridgeCtx *bc, const DspHostServices *svc,
                              uint32_t addr, int size, uint32_t value);
void c54x_project_tick_services(void *ctx, const DspHostServices *svc);
void c54x_lazy_init(struct Mad2 *m);
void c54x_tick(void *ctx, const DspTickServices *svc);
/* Native composition helpers implemented in mad2_dsp_c54x.c. */
void c54x_hub_mailbox_tick(void *ctx);

void dsp54_bridge_slottimer_service(Dsp54BridgeCtx *bridge,
                                    Dsp54MachineStamp now);
struct CobbaRfOwner;
struct CobbaRfTxTiming;
bool dsp54_bridge_run_grant(Dsp54BridgeCtx *bridge, struct CobbaRfOwner *projection,
                            Dsp54MachineStamp now);
void dsp54_bridge_rf_master_at(struct CobbaRfOwner *owner, uint64_t rtc);
void dsp54_bridge_accif_service(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now);

int c54x_native_tx_timing(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                          struct CobbaRfTxTiming *out);
int c54x_native_tx_timing_or_service_empty(Dsp54BridgeCtx *bridge,
                                          Dsp54MachineStamp now, struct CobbaRfOwner *owner,
                                          struct CobbaRfTxTiming *timing);

/* Borrow the tick's radio for this dispatch. Cold calls use scratch. */
struct CobbaRfOwner *dsp54_port_radio_owner(Dsp54BridgeCtx *bridge,
                                           struct CobbaRfOwner *scratch);
/* ---- Backend lifecycle / snapshot envelope (Unit 11 final slice:
 * lifecycle bodies in dsp54_bridge_lifecycle.c; envelope and staging bodies
 * in dsp54_bridge_snapshot.c; active-context pointer and Dsp54HotEnv remain
 * owned by dsp54_bridge_lifecycle.c) ---- */
void   c54x_reset_ctx(void *ctx, const DspHostServices *svc);
int    c54x_backend_can_warm_reset(const Dsp54BridgeCtx* c);
void   dsp54_rf_monitor_invalidate_core_binding(Dsp54BridgeCtx *c);
void   c54x_backend_bind_p39(Dsp54BridgeCtx *c);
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
size_t c54x_snapshot_size(void *ctx);
bool   c54x_snapshot_accepts_size(void *ctx, size_t size);
int    c54x_snapshot_save(void *ctx, void *buf, size_t len);
int    c54x_snapshot_compare(const Dsp54BridgeCtx *ctx, const void *buf, size_t len);
int    c54x_snapshot_prepare(void *ctx, const void *buf, size_t len,
                              const DspHostServices *svc, DspSnapshotRestore *out);
void   c54x_snapshot_rebind(Dsp54BridgeCtx *c, const DspHostServices *svc);


static inline Dsp54TxPort dsp54_tx_port(Dsp54BridgeCtx *ctx)
{
    return (Dsp54TxPort){ &ctx->p27_tx, &ctx->tx };
}

extern Dsp54BridgeCtx *const *const dsp54_bridge_binding;
void dsp54_bridge_activate_ctx(Dsp54BridgeCtx *c);
uint64_t dsp54_tick_ratio_clocks(uint64_t elapsed_host_cycles, uint64_t num,
                                uint64_t den, uint64_t *remainder);

/* Earliest MCU clock whose grant contains the next DSP issue. The saved
 * remainder belongs to the start of this grant, and used includes stalls
 * and any instruction clocks carried in from the preceding grant. */
uint64_t dsp54_tick_mcu_issue_offset(uint64_t used, uint64_t num,
                                    uint64_t den, uint64_t remainder);
#include "dsp54_bridge_ctsi_registers.h"

/* Project the SCH phase without making the number of service calls
 * part of the radio clock. Zero denotes no validated acquisition. */
static inline uint64_t ctsi_sch_frame_next(const Dsp54BridgeCtx *bridge, uint64_t now)
{
    return bridge->sch_frame_origin
        ? ctsi_frame_roll_strict(bridge->sch_frame_origin, now, GSM_MCU_CYCLES_PER_FRAME)
        : 0u;
}

static inline uint64_t ctsi_sch_frame_generation(const Dsp54BridgeCtx *bridge,
                                                  uint64_t next)
{
    return 1u + (next - bridge->sch_frame_origin) / GSM_MCU_CYCLES_PER_FRAME;
}

#if defined(DSP54_TEST_HOOKS)
Dsp54RfProducerOwnership dsp54_bridge_rf_produce_window(struct CobbaRfOwner *rf,
    uint16_t channel, uint64_t elapsed_qs, Dsp54RfProducerTrigger trigger);
#endif
void dsp54_bridge_descriptor_oracle_service(Dsp54BridgeCtx *bridge,
    Dsp54MachineStamp now, struct CobbaRfOwner *owner, uint64_t cycles_per_qs);
uint64_t ctsi_rx_block_service(Dsp54MachineStamp now, struct CobbaRfOwner *rf,
                               Dsp54RfBlockService service);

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

#endif /* DSP54_BRIDGE_INTERNAL_H */
