#ifndef BOOT_TRACE_IDLE_H
#define BOOT_TRACE_IDLE_H

#include "boot_trace_run.h"

uint64_t boot_trace_next_frontend_rtc(const BootTraceRun *run, bool replay_armed);

#if DCT3_HAS_C54X && defined(DCT3_SDL) && !defined(DCT3_RELEASE)
#include "core/dct3_thumb_scan.h"

typedef struct {
    unsigned steps;
    bool continue_after_tick;
} WaitBatchOutcome;

WaitBatchOutcome boot_trace_idle_wait(BootTraceRun *run, BootTraceRegistration *census,
                                      unsigned phase, uint64_t stop, uint64_t trace_step);
#endif

#endif
