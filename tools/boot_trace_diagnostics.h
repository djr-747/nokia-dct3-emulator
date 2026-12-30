#ifndef BOOT_TRACE_DIAGNOSTICS_H
#define BOOT_TRACE_DIAGNOSTICS_H

#include "boot_trace_run.h"
#include "host/guest_step.h"

bool boot_trace_diagnostics_configure(BootTraceRun *run, const BootTraceConfig *cfg);
void boot_trace_set_active_dump(BootTraceRun *run);

/* A terminating dump precedes input. Observe watchpoints after replay
 * and any diagnostic overrides but before the CPU executes. */
BootTraceStep boot_trace_before_input(BootTraceRun *run, uint32_t pc);
void boot_trace_before_step(BootTraceRun *run, uint32_t pc);
bool boot_trace_fidelity_step(BootTraceRun *run);
void boot_trace_step_traced(BootTraceRun *run, uint32_t pc, BootTraceWindow *flow);
void boot_trace_interrupt(BootTraceRun *run, BootTraceControlFlow *trace,
                          uint32_t prior_pc, GuestInterrupt event);

void boot_trace_diagnostics_report(const BootTraceRun *run);
void boot_trace_diagnostics_close(BootTraceRun *run);

#endif
