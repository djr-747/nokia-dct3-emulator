#ifndef DSP54_RF_REFILL_TRACE_EDGE_H
#define DSP54_RF_REFILL_TRACE_EDGE_H

#include <stdint.h>

struct CobbaRfContractState;

int dsp54_rf_refill_trace_edge_admit(uint64_t dsp_steps);
void dsp54_rf_refill_trace_edge_begin(
    const struct CobbaRfContractState *before,
    uint32_t fifo_generation_before);
void dsp54_rf_refill_trace_edge_finish(
    const struct CobbaRfContractState *after,
    uint32_t fifo_generation_after,
    uint64_t host_cycle,
    uint64_t mono_cycle,
    uint64_t dsp_steps,
    uint64_t deadline,
    uint64_t next_deadline,
    uint64_t events,
    uint32_t bridge_generation);
void dsp54_rf_refill_trace_edge_reset(void);

#endif
