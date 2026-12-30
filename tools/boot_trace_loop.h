#ifndef BOOT_TRACE_LOOP_H
#define BOOT_TRACE_LOOP_H

#include "boot_trace_run.h"

/* The outer driver owns the machine. Only an explicit reboot starts
 * another interpreter pass with fresh per-boot clocks and inputs. */
typedef enum {
    BT_CONTINUE,
    BT_EXIT,
    BT_REBOOT
} BootTracePhase;

// The machine starts rtc_mono at zero on each boot. Headless budgets
// and instructions span boots. The GUI starts a fresh run at restart.
static inline uint64_t boot_trace_active_cycles(const BootTraceRun *run)
{
    return run->prior_boot_cycles + run->h.mach.mad2.rtc_mono;
}

BootTracePhase boot_trace_execute(const BootTraceConfig *cfg, BootTraceRun *run,
                                  int *status);

#endif
