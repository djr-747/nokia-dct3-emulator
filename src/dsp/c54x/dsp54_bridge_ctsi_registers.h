/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef DSP54_BRIDGE_CTSI_REGISTERS_H
#define DSP54_BRIDGE_CTSI_REGISTERS_H

#include "dsp54_machine_stamp.h"
#include <stdint.h>
#include <stdbool.h>

struct Dsp54BridgeCtx;
struct CobbaRfOwner;

/* Apply one P0D–P12 write and return the value that reached the timer. */
uint16_t dsp54_bridge_timer_write(struct Dsp54BridgeCtx *ctx, struct CobbaRfOwner *owner,
                                  Dsp54MachineStamp now, uint16_t pa, uint16_t value);
void dsp54_bridge_tx_compare(struct Dsp54BridgeCtx *ctx, uint16_t value, uint64_t write_cycle);

int ctsi_fcch_epoch_commit(Dsp54MachineStamp now, uint64_t origin_qs);
int ctsi_sch_epoch_commit(Dsp54MachineStamp now, struct CobbaRfOwner *rf,
                          uint64_t origin_qs);

void ctsi_set_frame_deadline(Dsp54MachineStamp now, uint64_t deadline,
                             const char *event);
void ctsi_epoch_reset(void);
void ctsi_counter_acquire(struct Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                          uint16_t phase, uint64_t first_block);
uint64_t ctsi_frame_roll_strict(uint64_t deadline, uint64_t now, uint64_t period);

/* Service the active DSP's frame clock after a grant and before audio. */
void dsp54_bridge_frame_service(struct Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                                struct CobbaRfOwner *rf, bool timed_output);
bool ctsi_frame_clock_domain_changed(uint32_t old_cycles, uint32_t new_cycles);
bool ctsi_frame_terminal_deliverable(uint32_t period_qs, bool rx_open, bool serial_rx);
void ctsi_int0_deliver(Dsp54MachineStamp now, const char *source, uint64_t events);

#endif /* DSP54_BRIDGE_CTSI_REGISTERS_H */
