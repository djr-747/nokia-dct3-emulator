#ifndef DSP_HOST_DSP54_RF_EDGE_TRACE_H
#define DSP_HOST_DSP54_RF_EDGE_TRACE_H

#include <stdint.h>

typedef enum Dsp54RfEdgeFaultKind {
    DSP54_RF_EDGE_FAULT_UNSUPPORTED = 0,
    DSP54_RF_EDGE_FAULT_UNKNOWN,
} Dsp54RfEdgeFaultKind;

typedef enum Dsp54RfEdgePcStatus {
    DSP54_RF_EDGE_PC_PRIVATE_DISABLED = 0,
    DSP54_RF_EDGE_PC_CORE_UNAVAILABLE,
    DSP54_RF_EDGE_PC_AVAILABLE,
} Dsp54RfEdgePcStatus;

/* Copied fault facts only.  Image/protocol/board values retain the numeric
 * domains projected by DspRadioPort; no owner or core handle crosses here. */
typedef struct Dsp54RfEdgeTraceEvent {
    Dsp54RfEdgeFaultKind kind;
    Dsp54RfEdgePcStatus pc_status;
    uint8_t context_available;
    uint8_t image_id;
    uint8_t synth_model;
    uint8_t rf_topology;
    uint8_t image_error;
    uint8_t protocol;
    /* Unknown P04 outcomes are observed and continue through dispatch. */
    uint8_t continue_after_emit;
    uint16_t port;
    uint16_t old_value;
    uint16_t new_value;
    uint16_t dsp_pc;
    uint64_t host_cycle;
    uint64_t mono_cycle;
    uint64_t dsp_steps;
    /* Ordinal among observed unknown P04 writes; zero otherwise. */
    uint64_t observation_ordinal;
} Dsp54RfEdgeTraceEvent;

/* Narrow bridge diagnostic projection.  Unavailable PC is represented by
 * status, never by treating a redacted zero as live core state. */
Dsp54RfEdgePcStatus dsp54_rf_edge_private_pc_status(int core_ready,
                                                   uint16_t *pc);

/* Emit/flush synchronously without retaining the event or choosing whether
 * execution stops.  The bridge makes that decision at its fault boundary. */
void dsp54_rf_edge_fault_emit(const Dsp54RfEdgeTraceEvent *event);
void dsp54_rf_edge_fault_terminate(void);

#ifdef DSP54_TEST_HOOKS
void dsp54_rf_edge_fault_test_termination(int return_instead_of_exit,
                                         int reset_count);
unsigned dsp54_rf_edge_fault_test_termination_count(void);
#endif

#endif /* DSP_HOST_DSP54_RF_EDGE_TRACE_H */
