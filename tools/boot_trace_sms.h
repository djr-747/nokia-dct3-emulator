#ifndef BOOT_TRACE_SMS_H
#define BOOT_TRACE_SMS_H

#include "boot_trace_run.h"

void boot_trace_mo_sms_diag(const GsmMoSmsAdapter *adapter);
void boot_trace_mt_sms_diag(const GsmMtSmsAdapter *adapter);

void boot_trace_mo_sms_native(BootTraceRun *run,
                              const NativeD2mReport *native_report);
void boot_trace_mo_sms_arm(BootTraceRun *run, GsmMixedLeg gsm_mixed_active_leg,
                           const MixedMoSmsArmRequest *request);
void boot_trace_mo_sms_events(BootTraceRun *run);
void boot_trace_mo_sms_step(BootTraceRun *run, GsmMixedLeg leg);
void boot_trace_sms_loopback_step(BootTraceRun *run);

void boot_trace_mt_sms_native(BootTraceRun *run,
                              const NativeD2mReport *native_report);
void boot_trace_mt_sms_arm(BootTraceRun *run,
                           const BootTraceArmRequest *request);
void boot_trace_mt_sms_events(BootTraceRun *run);
void boot_trace_mt_sms_service(BootTraceRun *run, uint64_t steps);
void boot_trace_mt_sms_step(BootTraceRun *run, GsmMixedLeg leg);

#endif
