/* Private aliases for the bridge bound by the MAD2 lifecycle. */
#ifndef DSP54_BRIDGE_PRELUDE_H
#define DSP54_BRIDGE_PRELUDE_H

#include "dsp54_bridge_internal.h"

/* Borrow the current binding at each use. Only the lifecycle can
 * rebind it, including when a reset or restore replaces the context. */
#define g_bc (*dsp54_bridge_binding)

/* The radio follows the selected bridge through attach, restore and
 * teardown. An unbound bridge cannot borrow another handset's radio. */
static inline const DspRadioPort *dsp54_active_radio(void)
{
    const Dsp54BridgeCtx *bridge = g_bc;
    return bridge ? &bridge->tick_svc.radio : NULL;
}

#define g_rflog (g_bc->trace.policy.ports.rflog)
#define g_rf_capture_readout_armed (g_bc->sem.rf_capture_readout_armed)
#define g_fcchpairtrace (g_bc->trace.policy.ports.fcchpairtrace)
#define g_rxstream_on (g_bc->sem.rxstream_on)
#define g_ctsi_port0f_generation (g_bc->sem.ctsi_port0f_generation)
#define g_rf_sync_generation (g_bc->sem.rf_sync_generation)
#define g_rf_windowtrace (g_bc->trace.policy.ports.rf_windowtrace)
#define g_rf_window_seq (g_bc->trace.rf_window_seq)
#define g_synth_lo (g_bc->sem.synth.staged_lo)
#define g_rf_block_next (g_bc->rf_block_next)
#define g_rf_block_generation (g_bc->rf_block_generation)
#define g_dsp (g_bc->dsp)
#define g_state (g_bc->state)
#define g_ratio_num (g_bc->sem.ratio_num)
#define g_ratio_den (g_bc->sem.ratio_den)
#define g_port0c_latch (g_bc->port0c_latch)
#define g_port3_latch (g_bc->port3_latch)
#define g_port4_latch (g_bc->port4_latch)
#define g_log (g_bc->trace.policy.ports.log)
#define g_host_cycle (g_bc->sem.host_cycle)
#define g_cosim (g_bc->cosim_active) // DSP54_COSIM (Unit 5: lives in the bridge context)
#define g_dsp_run (g_bc->dsp_run) // co-sim DSP gated by the MCU's DSP-reset-ctrl (0x20002 bit0):
#define g_ctsi_frame_ledger_n (g_bc->trace.ctsi_frame_ledger_n)
#define g_ctsi_frame_sequence_n (g_bc->trace.ctsi_frame_sequence_n)
#define g_ctsi_frame_xcch_ledger_n (g_bc->trace.ctsi_frame_xcch_ledger_n)
#define g_frame_tick_next (g_bc->frame_tick_next)

#endif /* DSP54_BRIDGE_PRELUDE_H */
