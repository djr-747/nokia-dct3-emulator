#ifndef DSP54_CTSI_P0F_H
#define DSP54_CTSI_P0F_H

#include <stdint.h>

#include "dsp54_machine_stamp.h"

struct Dsp54BridgeCtx;

uint32_t dsp54_ctsi_p0f_phasebank_value(struct Dsp54BridgeCtx *c,
                                        Dsp54MachineStamp now);
uint32_t dsp54_ctsi_p0f_compare_phase(struct Dsp54BridgeCtx *c,
                                    Dsp54MachineStamp now, uint16_t target_qs,
                                    int *retained_bank);
uint32_t dsp54_ctsi_p0f_phase_delta(uint32_t phase_qs,
                                    uint16_t target_qs);
uint32_t dsp54_ctsi_p0f_phasebank_delta(struct Dsp54BridgeCtx *c,
                                        Dsp54MachineStamp now,
                                        uint16_t target_qs);
void dsp54_ctsi_p0f_phasebank_seed(struct Dsp54BridgeCtx *c);
int dsp54_ctsi_p0f_phasebank_owns_compare(const struct Dsp54BridgeCtx *c);
int dsp54_ctsi_p0f_new_assignment(struct Dsp54BridgeCtx *c);
void dsp54_ctsi_p0f_retire_for_assignment(struct Dsp54BridgeCtx *ctx,
                                          unsigned valid,
                                          uint32_t generation,
                                          uint16_t arfcn,
                                          uint8_t bsic);
int dsp54_ctsi_p0f_traffic_mark_guard(
    const struct Dsp54BridgeCtx *c, uint16_t p03_old, uint16_t p03_new,
    uint16_t p04_old);
int dsp54_ctsi_p0f_traffic_mark(
    struct Dsp54BridgeCtx *c, uint16_t p03_old, uint16_t p03_new,
    uint16_t p04_old);
int dsp54_ctsi_p0f_serving_return_guard(
    const struct Dsp54BridgeCtx *c, uint16_t p03_old, uint16_t p03_new,
    uint16_t p04_old);
int dsp54_ctsi_p0f_serving_return(
    struct Dsp54BridgeCtx *c, uint16_t p03_old, uint16_t p03_new,
    uint16_t p04_old);

#endif /* DSP54_CTSI_P0F_H */
