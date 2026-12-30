#ifndef DSP54_BRIDGE_PORT_TRACE_H
#define DSP54_BRIDGE_PORT_TRACE_H

#include "dsp54_machine_stamp.h"
#include "dsp/host/dsp54_port_trace.h"
#include <stdint.h>

struct Dsp54;
struct Dsp54BridgeRfCounter;
struct Dsp54BridgeRequests;
struct CobbaRfOwner;
struct CobbaRfCaptureSetupState;
struct CobbaRfSampleResult;

/* A single host observation supplies all the air timing on a trace row. */
typedef struct Dsp54TraceAir {
    uint64_t master_qs, emitted_qs;
    uint32_t frame, pos;
    unsigned bts_locked;
    unsigned last_fcch_valid, fcch_reference_valid;
    unsigned detector_synced, sch_capture_armed;
    char burst;
} Dsp54TraceAir;

Dsp54TraceAir dsp54_trace_air(void);

/* Run-local counts. Neither save nor restore transfers a trace budget. */
typedef struct {
    unsigned p0e_reads, p0e_writes, p0f_writes, p0f_before_lock;
    unsigned p10_reads, p12_writes;
    unsigned tuple_reads, tuple_writes, tuple_reads_before_lock, tuple_writes_before_lock;
} Dsp54CtsiCounts;

typedef struct Dsp54CtsiTrace {
    const struct Dsp54 *dsp;
    const struct Dsp54BridgeRfCounter *counter;
    Dsp54MachineStamp now;
    uint64_t host_cycle, generation;
} Dsp54CtsiTrace;

void dsp54_rx_trace_acquisition(const struct Dsp54 *core, Dsp54RxEdge edge,
                                uint16_t value, uint16_t before, uint16_t after, bool terminal);
void dsp54_rx_trace_stream(Dsp54CtsiTrace point, uint64_t epoch,
                           uint16_t old_gate, uint16_t gate, bool cleared);

void dsp54_ctsi_trace_read(Dsp54CtsiTrace trace, Dsp54CtsiCounts *counts,
                           uint16_t pa, uint16_t value, uint64_t sync_generation);
void dsp54_ctsi_trace_write(Dsp54CtsiTrace trace, Dsp54CtsiCounts *counts,
                            uint16_t pa, uint16_t value, uint16_t old_top,
                            uint64_t frame_deadline, uint64_t old_deadline,
                            const struct Dsp54BridgeRequests *requests);

struct Dsp54BridgeCtx;
void p27_write_trace_observe(struct Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                             uint16_t pa, uint16_t val);
void rf_capture_lifecycle_emit(Dsp54MachineStamp now,
                               struct CobbaRfOwner *owner,
                               const char *event, const char *reason);
int rf_capture_setup_trace_take(Dsp54MachineStamp now);
void rf_capture_setup_trace_p04(
    Dsp54MachineStamp now, struct CobbaRfOwner *owner,
    const struct CobbaRfCaptureSetupState *before,
    const struct CobbaRfCaptureSetupState *after);
void rf_capture_setup_trace_p29(Dsp54MachineStamp now,
                               struct CobbaRfOwner *owner,
                               uint16_t value, unsigned old_stage,
                               unsigned capture_terminal);
void rf_capture_setup_trace_p27(
    Dsp54MachineStamp now, struct CobbaRfOwner *owner,
    const struct CobbaRfCaptureSetupState *before,
    unsigned activated, unsigned discarded);
void rf_capture_p03_assigned_handoff(Dsp54MachineStamp now,
                                     struct CobbaRfOwner *owner);
void p29trace_emit(Dsp54MachineStamp now, struct CobbaRfOwner *owner,
                   char dir, uint16_t pa, uint16_t val);
void p27_source_trace(Dsp54MachineStamp now, const struct CobbaRfSampleResult *sample);

#endif
