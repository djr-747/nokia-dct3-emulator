#ifndef BOOT_TRACE_CALLS_H
#define BOOT_TRACE_CALLS_H

#include "boot_trace_run.h"

void boot_trace_p1_native(BootTraceRun *run,
                          const NativeD2mReport *native_report);
void boot_trace_p1_provision(BootTraceRun *run,
                             const BootTraceArmRequest *request);
void boot_trace_p1_events(BootTraceRun *run);
void boot_trace_mo_native(BootTraceRun *run,
                          const NativeD2mReport *native_report);
void boot_trace_mo_arm(BootTraceRun *run,
                       const BootTraceArmRequest *request);
void boot_trace_mo_events(BootTraceRun *run);
void boot_trace_mo_call_step(BootTraceRun *run, GsmMixedLeg leg);
void boot_trace_p1_call_step(BootTraceRun *run, GsmMixedLeg leg);

#endif
