#ifndef DSP54_RF_REFILL_TRACE_H
#define DSP54_RF_REFILL_TRACE_H

#include <stdint.h>

struct CobbaRfContractState;

#if C54X_DIAGNOSTIC_BUILD
int dsp54_rf_refill_trace_admit(uint64_t dsp_steps);
void dsp54_rf_refill_trace_begin(
    const struct CobbaRfContractState *before,
    uint32_t fifo_generation_before);
void dsp54_rf_refill_trace_finish(
    const struct CobbaRfContractState *after,
    uint32_t fifo_generation_after,
    uint64_t host_cycle,
    uint64_t mono_cycle,
    uint64_t dsp_steps,
    uint64_t deadline,
    uint64_t next_deadline,
    uint64_t events,
    uint32_t bridge_generation);
void dsp54_rf_refill_trace_reset(void);
#else
static inline int dsp54_rf_refill_trace_admit(uint64_t dsp_steps)
{
    (void)dsp_steps;
    return 0;
}

static inline void dsp54_rf_refill_trace_begin(
    const struct CobbaRfContractState *before,
    uint32_t fifo_generation_before)
{
    (void)before;
    (void)fifo_generation_before;
}

static inline void dsp54_rf_refill_trace_finish(
    const struct CobbaRfContractState *after,
    uint32_t fifo_generation_after,
    uint64_t host_cycle,
    uint64_t mono_cycle,
    uint64_t dsp_steps,
    uint64_t deadline,
    uint64_t next_deadline,
    uint64_t events,
    uint32_t bridge_generation)
{
    (void)after;
    (void)fifo_generation_after;
    (void)host_cycle;
    (void)mono_cycle;
    (void)dsp_steps;
    (void)deadline;
    (void)next_deadline;
    (void)events;
    (void)bridge_generation;
}

static inline void dsp54_rf_refill_trace_reset(void)
{
}
#endif

#endif
