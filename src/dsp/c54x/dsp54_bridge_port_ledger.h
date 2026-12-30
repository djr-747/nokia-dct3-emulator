/* Read-only view borrowed for one port observation. */
#ifndef DSP54_BRIDGE_PORT_LEDGER_H
#define DSP54_BRIDGE_PORT_LEDGER_H

#include "dsp54_machine_stamp.h"
#include "dsp/host/dsp54_port_trace.h"

typedef struct {
    const struct Dsp54 *core;
    const struct Dsp54BridgeRfCounter *counter;
    Dsp54MachineStamp now;
    uint64_t host_cycle, frame_tick_next, rx_frame_next, sch_frame_origin;
    uint64_t compare_generation;
    uint16_t rxstream_on;
} Dsp54PortSample;

void dsp54_ledger_record(const Dsp54PortSample *sample, uint16_t pa, char dir,
                         uint16_t val, bool writer_pc_available, uint16_t writer_pc,
                         bool include_pc);
void dsp54_setup_record(const Dsp54PortSample *sample, uint16_t pa, uint16_t val,
                        const Dsp54PortTrace *trace, unsigned *count);
bool dsp54_setup_control_port(uint16_t pa);

#endif
