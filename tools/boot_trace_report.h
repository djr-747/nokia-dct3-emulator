#ifndef BOOT_TRACE_REPORT_H
#define BOOT_TRACE_REPORT_H

#include "boot_trace_run.h"

void boot_trace_report_header(const BootTraceRun *run);
void boot_trace_report_arm_boot(const BootTraceRun *run, bool preview_flash);
void boot_trace_disassemble(DCT3Core *core, uint32_t addr, int count, int thumb);
void boot_trace_events_start(BootTraceRun *run, const BootTraceConfig *cfg);
void boot_trace_events_sample(BootTraceRun *run);

void boot_trace_report_run(BootTraceRun *run, const BootTraceConfig *cfg, uint64_t cycles);
int boot_trace_report_verdict(BootTraceRun *run);

#endif
