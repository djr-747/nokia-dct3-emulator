/* dsp54_bridge_diag: non-semantic diagnostics for the C54x/MAD2 bridge
 * (dsp54 refactor Unit 11).  Everything in this module is inert unless its
 * DSP54_* environment knob is explicitly set; none of it mutates state the
 * canonical path reads.  Families move here out of the bridge body so the
 * runner stays canonical-only. */
#ifndef DSP54_BRIDGE_DIAG_H
#define DSP54_BRIDGE_DIAG_H

#include <stddef.h>
#include <stdint.h>

#include "calypso_c54x.h"
#include "dsp/host/dsp_services.h" /* DspMem for the narrowed initlog tick */
#include "dsp/host/dsp54_rf_edge_trace.h"
#include "dsp54_voice_trace.h"
#include "harness/diagnostics/dsp54_a5_p0f_contract.h"
#include "models/dsp54_model_contract.h"

struct Dsp54;
struct Dsp54Status;
struct Mad2;
struct CobbaRfContractState;
struct CobbaRfOwner;

#define DSP54_DARAMTRACE_MAX_RANGES 8u
typedef struct Dsp54DaramTraceRange {
    uint32_t lo;
    uint32_t hi;
} Dsp54DaramTraceRange;

typedef struct Dsp54CoreEventObservation {
    uint16_t pc;
    uint16_t st1;
    uint16_t imr;
    uint16_t pmst;
    uint16_t ifr_before;
    uint16_t ifr_after;
    uint16_t ifr_known;
    uint8_t idle;
} Dsp54CoreEventObservation;

/* The bridge may inspect DSP PC/register/private-DARAM state only through
 * these explicitly diagnostic seams. They fail closed (zeroed status/data)
 * unless DSP54_PRIVATE_OBS=1 explicitly unlocks private observation.
 * DSP54_PRIVATE_OBS_AUDIT=1 reports reached/allowed counts; canonical runs
 * require both to remain zero. */
void dsp54_diag_private_observation_audit_init(void);
int dsp54_diag_private_observation_enabled(void);
void dsp54_diag_install_core_observers(Dsp54RfProtocol selected_protocol);
/* DARAMREADTRACE: bounded, read-only DATA-space observer.  The bridge installs
 * it on the existing C54x edge hook only when DSP54_DARAMREADTRACE parses
 * successfully and DSP54_PRIVATE_OBS=1 unlocks live PC/state output. */
void dsp54_diag_daramreadtrace_install(struct Dsp54 *dsp);
void dsp54_diag_daramreadtrace_edge(void *opaque, int space, int access,
                                    uint32_t addr, uint16_t value);
int dsp54_diag_core_pointer_clock_stamp(uint64_t *dsp_steps,
                                        uint64_t *host_cycle);
uint64_t dsp54_diag_private_observation_count(void);
void dsp54_diag_status(const struct Dsp54 *dsp, struct Dsp54Status *out);
uint16_t dsp54_diag_data_peek(const struct Dsp54 *dsp, uint16_t addr);
struct Dsp54Rom6RequestRow;
int dsp54_diag_rom6_request_observe(const struct Dsp54 *dsp, int image_bound,
                                    struct Dsp54Rom6RequestRow *row);
uint16_t dsp54_diag_pc(void);
/* Narrow P39 observer: reads only the tuple words and PC needed to correlate
 * an explicitly enabled P39TRACE event.  Unlike the general private-DARAM
 * seam above, this print-only accessor does not unlock or expose any other
 * core state and is never consulted by execution paths. */
int dsp54_diag_p39_local_observe(const struct Dsp54 *dsp,
                                 uint16_t local[4], uint16_t *pc);
/* COREPCWHEN policy at the exact pre-instruction boundary. Private observation
 * is redacted unless DSP54_PRIVATE_OBS=1; the five A4 targets retain their
 * narrow live-RAM rows, while the 0x220B RSSI row also requires the exact
 * selected ROM6 protocol. Other profiles keep the legacy row. */
C54xCorePointerDecision dsp54_diag_core_pointer_observe_profile(
    const struct C54xState *state,
    C54xCorePointerObservation *observation,
    int selected_rom6_profile);
uint32_t dsp54_diag_mcu_pc(const struct Mad2 *m);
int dsp54_diag_core_event_observe(const struct C54xState *state,
                                  uint16_t ifr_before, uint16_t ifr_after,
                                  Dsp54CoreEventObservation *out);

/* Private-DARAM mutation is a separate diagnostic authority. Poke
 * experiments fail closed unless DSP54_PRIVATE_MUTATION=1; the audit counts
 * both attempted and admitted mutations. */
int dsp54_diag_api_poke(struct Dsp54 *dsp, uint16_t word_offset,
                        uint16_t value);
int dsp54_diag_data_poke(struct Dsp54 *dsp, uint16_t addr, uint16_t value);

/* Host/BTS cursor and contract snapshots are likewise diagnostic-only. They
 * fail closed unless DSP54_HOST_OBS=1; DSP54_HOST_OBS_AUDIT=1 counts reached
 * and allowed observations. Hardware-facing FIFO/sample/capture operations
 * do not cross this observer seam. */
void dsp54_diag_rf_contract_state(struct CobbaRfContractState *out);
/* Side-effect-free state projection for an already admitted route.  Internal
 * diagnostic callers must obtain the route through dsp54_diag_rf_route(). */
void dsp54_diag_rf_contract_peek(struct CobbaRfOwner *owner,
                                 struct CobbaRfContractState *out);
/* CTSI alignment observer: opt-in, PRIVATE_OBS-gated, and capped.  The
 * snapshot helper deliberately bypasses HOST_OBS so alignment captures are
 * not redacted by the older host-observation policy. */
int dsp54_diag_rf_alignment_trace_enabled(void);
int dsp54_diag_rf_alignment_snapshot(struct CobbaRfContractState *out);
int dsp54_diag_rf_alignment_contract_state(
    struct CobbaRfContractState *out);
void dsp54_diag_rf_alignment_trace_emit(
    const char *edge, uint64_t host_cycle, uint64_t dsp_steps,
    uint64_t rtc_mono, uint16_t p03_old, uint16_t p03_new,
    uint16_t p04, uint16_t p29, uint64_t local_qs, uint64_t origin_qs,
    uint32_t rx_origin_qs, const struct CobbaRfContractState *before,
    const struct CobbaRfContractState *after);
uint64_t dsp54_diag_rf_alignment_trace_count(void);
int dsp54_diag_rf_alignment_trace_saturated(void);
#if defined(DSP54_TEST_HOOKS)
void dsp54_diag_rf_alignment_trace_test_reset(void);
#endif
int dsp54_diag_host_observation_enabled(void);
uint32_t dsp54_diag_rf_last_frame(void);
uint32_t dsp54_diag_rf_last_pos(void);
char dsp54_diag_rf_last_burst(void);
uint32_t dsp54_diag_rf_time(void);
int dsp54_diag_rf_bts_timeline(void);
unsigned dsp54_diag_rf_fifo_count(void);
uint32_t dsp54_diag_rf_fifo_dropped(void);
uint32_t dsp54_diag_rf_fifo_underruns(void);
uint32_t dsp54_diag_rf_transport_last_seq(void);
int dsp54_diag_rf_fifo_prov_mode2_enabled(void);
int dsp54_diag_rf_fifo_prov_sch_enabled(void);
int dsp54_diag_rf_fifo_prov_xcch_enabled(void);
void dsp54_diag_rf_fifo_prov_arm_mode2(uint16_t desc, uint16_t win,
                                       uint16_t b1);
int dsp54_diag_rf_last_sample_provenance(uint64_t *src_qs,
                                         uint32_t *src_fn,
                                         uint32_t *src_pos,
                                         char *src_burst,
                                         char *src_lane,
                                         uint32_t *src_block,
                                         unsigned *index);

/* RXDIFF: bounded data-store differential observer over the equalizer/FIFO
 * working window (DSP54_RXDIFFTRACE=<lo>-<lo>[,<lo>-<hi>] air frames). */
void dsp54_diag_rxdiff_write(struct Dsp54* dsp, uint16_t addr,
                             uint16_t old_val, uint16_t new_val);

/* DARAMTRACE: diagnostic-only DATA writes.  The optional inclusive host-step
 * gate is DSP54_DARAMTRACE_AFTER/UNTIL; malformed explicit bounds fail closed.
 * The legacy single range remains
 * DSP54_DARAMTRACE=<lo>[,<hi>].  A hyphenated list, or the explicit
 * DSP54_DARAMTRACE_RANGES knob, accepts up to eight comma/semicolon-separated
 * ranges (for example 0x0080-0x00cd,0x0518-0x0519). */
unsigned dsp54_diag_daramtrace_range_count(Dsp54DaramTraceRange *out,
                                            unsigned capacity);
uint64_t dsp54_diag_daramtrace_emitted(void);
int dsp54_diag_daramtrace_saturated(void);
/* Optional inclusive host-step gates.  An unset pair preserves the legacy
 * always-admit behavior; a malformed explicitly set bound fails closed. */
int dsp54_diag_daramtrace_host_admit(uint64_t host_cycle);
int dsp54_diag_p27source_host_admit(uint64_t host_cycle);
void dsp54_diag_daramtrace_write(struct Dsp54* dsp, uint16_t addr,
                                 uint16_t old_val, uint16_t new_val);
/* FOUND2627: first read-only observation of DATA[0x2627].bit7 rising.  The
 * observer is inert unless DSP54_2627TRACE=1, PRIVATE_OBS=1, and the normal
 * DARAM write selector includes 0x2627 (for example DARAMTRACE=0x2627). */
uint64_t dsp54_diag_2627_trace_count(void);
int dsp54_diag_2627_trace_saturated(void);
#if defined(DSP54_TEST_HOOKS)
void dsp54_diag_daramtrace_test_reset(void);
void dsp54_diag_host_step_gates_test_reset(void);
void dsp54_diag_2627_trace_test_reset(void);
#endif

/* 195BWRITE: stores to cell 0x195B inside a frame window
 * (DSP54_195BTRACE[=<lo>,<hi>]). */
void dsp54_diag_195b_write(struct Dsp54* dsp, uint16_t old_val,
                           uint16_t new_val);

/* HWTRACE bounded-trace quotas.  The counters live here so the bridge body
 * keeps its existing gate-and-print shape without owning trace state. */
typedef enum {
    DSP54_DIAG_Q_ARM,
    DSP54_DIAG_Q_TIMER_ARM,
    DSP54_DIAG_Q_XCCH_TIMER_ARM,
    DSP54_DIAG_Q_TIMER_FIRE,
    DSP54_DIAG_Q_XCCH_TIMER_FIRE,
    DSP54_DIAG_Q_BLOCK,
    DSP54_DIAG_Q_XCCH_BLOCK,
    DSP54_DIAG_Q_INT0,
    DSP54_DIAG_Q_XCCH_INT0,
    DSP54_DIAG_Q_COBBA,
    DSP54_DIAG_Q_KIND_COUNT
} Dsp54DiagQuota;
int  dsp54_diag_hwtrace_active(void);
int  dsp54_diag_hwtrace_take(unsigned *count);      /* count == &quota(kind) */
unsigned *dsp54_diag_hwtrace_quota(Dsp54DiagQuota q);
int  dsp54_diag_hwtrace_take_report(void);

/* CTSI counter/free-frame diagnostics retain their historical bounded
 * quotas, but their state belongs to this diagnostics module. */
int  dsp54_diag_ctsi_counter_admit(int enabled);
int  dsp54_diag_ctsi_install_admit(int enabled);
int  dsp54_diag_ctsi_freeframe_admit(void);
void dsp54_diag_ctsi_install_reset(void);

/* DSPIFAUDIT: every MCU access to the DSPIF/CTSI MMIO blocks
 * (DSP54_DSPIFAUDIT). */
struct Mad2;
void dsp54_diag_dspif_audit(uint64_t dsp_steps, uint32_t mcu_pc,
                            const char* dir,
                            uint32_t addr, int size, uint32_t value);

/* Write-path observer bundle: INITLOG / HIWIN / WRSCAN.  `cosim` feeds
 * the WRSCAN summary line. */
void dsp54_diag_write_observers(struct Mad2* m, uint32_t addr, int size,
                                uint32_t value, int cosim);

/* Tick-side observers (Unit 11 item 2). */
int  dsp54_diag_commlog_level(void);
void dsp54_diag_commlog_read_cell(struct Dsp54* dsp, uint64_t dsp_steps,
                                  uint32_t mcu_pc,
                                  uint32_t addr);
void dsp54_diag_commlog_write(uint64_t dsp_steps, uint32_t mcu_pc,
                              uint32_t addr, int size, uint32_t value);
void dsp54_diag_commlog_portr(uint64_t dsp_steps, unsigned pa, uint16_t rv);
void dsp54_diag_commlog_portw(uint64_t dsp_steps, unsigned pa, uint16_t val);
void dsp54_diag_commlog_hint(uint64_t dsp_steps, int edge,
                             unsigned long long e);
void dsp54_diag_commlog_ringtick(struct Dsp54* dsp, uint64_t dsp_steps);
int dsp54_diag_initlog_enabled(void);
void dsp54_diag_initlog_dsp_tick(DspMem mem, uint64_t dsp_steps,
                                 unsigned fiq_pending);

/* RF-window transport ledger (Unit 11 item 4: bodies in diag module). */
void rf_windowtrace_lazy(void);
int  rf_window_mode2(void);
int  rf_window_mode2_valid(void);
void rf_window_end_mode2(const char *why);
void rf_window_observe_mode(void);
void rf_window_begin(void);
void rf_window_note_read(uint16_t sample);
void rf_window_note_block(unsigned events);
void rf_window_end(void);
void dsp54_diag_rssi_sweep_init(unsigned limit);
void dsp54_diag_rssi_sweep_window_begin(void);
void dsp54_diag_rssi_sweep_note_read(uint16_t sample);
void dsp54_diag_rssi_sweep_note_block(unsigned events);
void dsp54_diag_rssi_sweep_write(struct Dsp54 *dsp, uint16_t addr,
                                 uint16_t old_val, uint16_t new_val);
int rf_window_core_state(uint16_t *mode, uint16_t *desc,
                         uint16_t *p04, uint16_t *p29);
void dsp54_diag_rf_window_note_core_write(uint16_t addr, uint16_t value);
int dsp54_diag_rf_window_mode_desc_state(uint16_t *mode, uint16_t *desc);

/* Trace formatters shared by the bridge/tick bodies. */
int  p03schedtrace_pc(uint16_t pc);
void p03schedtrace_emit(uint64_t rtc_mono, uint64_t dsp_steps, uint16_t pc, const char *event,
                        uint16_t p03);
void hwtrace_rf_state(const struct CobbaRfContractState *rf);
void hwtrace_cobba_state(void);


/* PCMCAP: DSP54_PCMCAP codec-output tap. The authoritative source is one
 * held McBSP/DXR word at the fixed codec-frame boundary; legacy I/O-port
 * 0x20/0x21 writes are control/flush traffic and must never enter this PCM
 * stream. Inert unless the knob names a sink file. Self-gates on first call. */
struct Mad2;
void pcm_capture_codec_frame(struct Mad2* m, uint16_t pa, uint16_t val,
                             uint64_t cycle, uint32_t rate);
int  pcm_capture_active(void);   /* sink file open? (periphmap "modeled" flag) */

/* Step-function seam (Unit 11 item 5): the tick body's pre-step diag.
 * GATELOG is a read-only sampler; SPLEAK, when armed, PERFORMS the
 * ratio-1 DSP slice itself and returns 1 so the caller skips its
 * canonical step and post-slice services (legacy semantics). */
void dsp54_diag_gatelog_tick(struct Dsp54 *dsp, uint64_t dsp_steps);
int  dsp54_diag_spleak_enabled(void);
int  dsp54_diag_spleak_step(struct Dsp54 *dsp, uint64_t dsp_steps, int run,
                            unsigned ratio1_steps);

#endif /* DSP54_BRIDGE_DIAG_H */
