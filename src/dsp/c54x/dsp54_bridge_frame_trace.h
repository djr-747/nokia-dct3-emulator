/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef DSP54_BRIDGE_FRAME_TRACE_H
#define DSP54_BRIDGE_FRAME_TRACE_H

#include "dsp54_machine_stamp.h"

void dsp54_frame_trace_suppressed(uint64_t host, Dsp54MachineStamp now, uint64_t events);

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
#include "dct3_dsp54.h"
#include "dsp54_bridge_port_trace.h"
#include "dsp54_ports_trace.h"
#include <stdbool.h>

typedef struct {
    const Dsp54 *dsp;
    Dsp54MachineStamp now;
    uint64_t host, deadline, next, events;
    uint32_t period_qs;
} Dsp54FrameEvent;

/* One expired deadline. The timer and block samples precede delivery,
 * while the interrupt sample brackets only the interrupt itself. */
typedef struct {
    Dsp54FrameEvent edge;
    bool ledger, hardware, block, block_xcch, int0, int0_xcch;
    uint16_t int0_mode, int0_desc;
    Dsp54TraceAir air;
    CobbaRfContractState rf_before;
    Dsp54Status ledger_before, int0_before;
} Dsp54FrameTrace;

void dsp54_frame_trace_begin(Dsp54FrameTrace *trace, Dsp54FrameEvent edge, bool radio_on);
void dsp54_frame_trace_block(const Dsp54FrameTrace *trace, uint64_t elapsed_qs);
void dsp54_frame_trace_before_int0(Dsp54FrameTrace *trace);
void dsp54_frame_trace_end(const Dsp54FrameTrace *trace, uint64_t sync_generation,
                           uint64_t p0f_generation);
#endif

#endif
