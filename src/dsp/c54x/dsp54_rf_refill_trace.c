#include "dsp54_rf_refill_trace.h"

#if C54X_DIAGNOSTIC_BUILD

#include "dsp54_bridge_diag.h"
#include "harness/diagnostics/dsp54_rf_refill_trace_edge.h"

int dsp54_rf_refill_trace_admit(uint64_t dsp_steps) {
    return dsp54_diag_host_observation_enabled() &&
           dsp54_rf_refill_trace_edge_admit(dsp_steps);
}

void dsp54_rf_refill_trace_begin(const struct CobbaRfContractState *before,
                                 uint32_t fifo_generation_before)
{
    dsp54_rf_refill_trace_edge_begin(before, fifo_generation_before);
}

void dsp54_rf_refill_trace_finish(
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
    dsp54_rf_refill_trace_edge_finish(after, fifo_generation_after,
                                      host_cycle, mono_cycle, dsp_steps,
                                      deadline, next_deadline, events,
                                      bridge_generation);
}

void dsp54_rf_refill_trace_reset(void)
{
    dsp54_rf_refill_trace_edge_reset();
}

#endif
