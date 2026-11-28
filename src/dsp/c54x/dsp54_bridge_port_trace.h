#ifndef DSP54_BRIDGE_PORT_TRACE_H
#define DSP54_BRIDGE_PORT_TRACE_H

#include "dsp54_machine_stamp.h"
#include <stdint.h>

struct Dsp54;
struct CobbaRfSampleObserverContext;
struct CobbaRfSampleResult;

int host_obs_admit(void);
void p27_write_trace_observe(Dsp54MachineStamp now, uint16_t pa,
                             uint16_t val);
void rf_capture_lifecycle_emit(Dsp54MachineStamp now,
                               void *rf_state,
                               const char *event, const char *reason);
void rf_capture_setup_trace_p04(
    Dsp54MachineStamp now, void *rf_state,
    const void *before, const void *after);
void rf_capture_setup_trace_p29(Dsp54MachineStamp now,
                               void *rf_state,
                               uint16_t value, unsigned old_stage,
                               unsigned capture_terminal);
void rf_capture_setup_trace_p27(
    Dsp54MachineStamp now, void *rf_state,
    const void *before,
    unsigned activated, unsigned discarded);
void rf_capture_p03_assigned_handoff(Dsp54MachineStamp now,
                                     void *rf_state);
void p29trace_emit(Dsp54MachineStamp now, void *rf_state,
                   char dir, uint16_t pa, uint16_t val);
void p27_source_trace(Dsp54MachineStamp now,
                      const void *sample);
void p27_source_trace_with_observer(
    Dsp54MachineStamp now, const void *sample,
    struct CobbaRfSampleObserverContext *observer);
void dsp54_rf_signal_join_p27_observe(
    const struct CobbaRfSampleResult *sample,
    struct CobbaRfSampleObserverContext *observer,
    uint32_t counter_epoch);
void dsp54_p27_tx_trace_request_state(uint16_t *stage, uint16_t *valid);
void *dsp54_diag_rf_route(void);

#endif
