/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef DSP54_BRIDGE_CTSI_REGISTERS_H
#define DSP54_BRIDGE_CTSI_REGISTERS_H

const char *ctsi_compare_bank_label(void);
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
void ctsi_58e0_trace(Dsp54MachineStamp now, const struct Dsp54Status *st, const char *edge);
#endif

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

#endif /* DSP54_BRIDGE_CTSI_REGISTERS_H */
