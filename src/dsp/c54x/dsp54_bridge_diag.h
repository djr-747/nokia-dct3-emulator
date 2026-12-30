/* dsp54_bridge_diag: non-semantic diagnostics for the C54x/MAD2 bridge
 * (dsp54 refactor Unit 11).  Everything in this module is inert unless its
 * DSP54_* environment knob is explicitly set; none of it mutates state the
 * canonical path reads.  Families move here out of the bridge body so the
 * runner stays canonical-only. */
#ifndef DSP54_BRIDGE_DIAG_H
#define DSP54_BRIDGE_DIAG_H

#include <stddef.h>
#include <stdint.h>

#include "dsp/host/dsp54_rf_edge_trace.h"
#include "dsp54_voice_trace.h"
#include "harness/diagnostics/dsp54_a5_p0f_contract.h"
#include "models/dsp54_model_contract.h"

struct Dsp54;
struct Dsp54Status;
struct Mad2;
struct CobbaRfContractState;
struct CobbaRfOwner;

/* The bridge may inspect DSP PC/register/private-DARAM state only through
 * these explicitly diagnostic seams. They fail closed (zeroed status/data)
 * unless DSP54_PRIVATE_OBS=1 explicitly unlocks private observation.
 * DSP54_PRIVATE_OBS_AUDIT=1 reports reached/allowed counts; canonical runs
 * require both to remain zero. */
void dsp54_diag_private_observation_audit_init(void);
int dsp54_diag_private_observation_enabled(void);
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
uint32_t dsp54_diag_mcu_pc(const struct Mad2 *m);
/* Private-DARAM mutation is a separate diagnostic authority. Poke
 * experiments fail closed unless DSP54_PRIVATE_MUTATION=1; the audit counts
 * both attempted and admitted mutations. */
int dsp54_diag_data_poke(struct Dsp54 *dsp, uint16_t addr, uint16_t value);

/* Host/BTS cursor and contract snapshots are likewise diagnostic-only. They
 * fail closed unless DSP54_HOST_OBS=1; DSP54_HOST_OBS_AUDIT=1 counts reached
 * and allowed observations. Hardware-facing FIFO/sample/capture operations
 * do not cross this observer seam. */
void dsp54_diag_rf_contract_state(struct CobbaRfContractState *out);
int host_obs_admit(void);
/* The supplied radio may be detached. Keep the same host observation gate. */
void bridge_rf_contract_peek(struct CobbaRfOwner *owner,
                             struct CobbaRfContractState *out);
/* The capped alignment trace requires private observation. Its radio
 * snapshot also checks the host observation permission. */
int dsp54_diag_rf_alignment_trace_enabled(void);
int dsp54_diag_rf_alignment_snapshot(struct CobbaRfContractState *out);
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
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
struct Dsp54BridgeCtx;
void dsp54_diag_fifo_window(const struct Dsp54BridgeCtx *bridge,
                            struct CobbaRfOwner *owner);
#endif
void dsp54_diag_rf_window_note_core_write(const struct Dsp54 *dsp,
                                          uint16_t addr, uint16_t value);

int dsp54_diag_p27source_host_admit(uint64_t host_cycle);

/* Quiet scheduling needs every active frame observer to be idle. */
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
int dsp54_diag_hwtrace_active(void);
#else
static inline int dsp54_diag_hwtrace_active(void) { return 0; }
#endif

int  dsp54_diag_commlog_level(void);
void dsp54_diag_commlog_portr(uint64_t dsp_steps, unsigned pa, uint16_t rv);
void dsp54_diag_commlog_portw(uint64_t dsp_steps, unsigned pa, uint16_t val);
void dsp54_diag_hint(const struct Dsp54 *dsp, uint64_t dsp_steps, uint64_t edge, int log);
void dsp54_diag_commlog_ringtick(struct Dsp54* dsp, uint64_t dsp_steps);

/* RF-window transport ledger (Unit 11 item 4: bodies in diag module). */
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
                         uint16_t *count, uint16_t *b1);

/* Optional raw host-endian signed 16-bit output, one word per frame. */
void dsp54_diag_pcm_sample(int16_t sample);

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
/* PCTRACE and PCWHEN run before the DSP clock grant. */
void dsp54_diag_pre_step(const struct Dsp54 *dsp, uint64_t dsp_steps);
#endif

#endif /* DSP54_BRIDGE_DIAG_H */
