#ifndef BOOT_TRACE_FRONTEND_H
#define BOOT_TRACE_FRONTEND_H

#include "boot_trace_run.h"
#include "cosim_console.h"
#include <time.h>

/* A headless phone can otherwise outrun a real serial peer. Keep the
 * existing MBUS pacing policy. SDL already paces both serial routes. */
typedef struct {
    struct timespec wall;
    uint64_t rtc;
    bool anchored;
} BootTraceUartClock;

/* UART pacing and the two service requests restart with a GUI boot.
 * The serial connection and any unfinished key or frame script survive. */
typedef struct {
    BootTraceHostCommands commands;
    BootTraceInputs inputs;
    uint64_t input_due;
    bool probes, replay;
    BootTraceUartClock pace;
    uint64_t mbus_next;
    bool provisioning;
} BootTraceHost;

void boot_trace_inject_irq(BootTraceRun *run);
bool boot_trace_attach_audio(BootTraceRun *run, const char *selection);
BootTraceHost boot_trace_start_host(BootTraceRun *run, const BootTraceConfig *cfg);
bool boot_trace_chain_stopped(BootTraceRun *run);
bool boot_trace_checkpoint_complete(BootTraceRun *run);
void boot_trace_close_host(BootTraceRun *run);
void boot_trace_arm_inputs(BootTraceRun *run, BootTraceHost *host, const BootTraceConfig *cfg);
BootTraceStep boot_trace_poll_frontend(BootTraceRun *run, BootTraceHost *host);
BootTraceStep boot_trace_dispatch_inputs(BootTraceRun *run, BootTraceHost *host, uint32_t pc);

static inline bool boot_trace_monitor_attach_pending(const BootTraceRun *run)
{
    return !run->console->attached &&
        ((run->gui_on && run->console->monitor_enabled) ||
         cosim_console_preclock_direct_count_enabled(run->console) ||
         cosim_console_producer_observation_enabled(run->console));
}

/* Check at both idle admission and the ordinary post-tick boundary.
 * A pending host command or observer needs the synchronized path. */
static inline bool boot_trace_peer_runs_independently(const BootTraceRun *run)
{
    return run->gsm_live_peer_enabled && run->gsm_live_peer_initialized &&
        run->gsm_live_peer_domain_owned &&
        (!run->pcm_input_active || run->pcm_input_domain_owned) &&
        !boot_trace_monitor_attach_pending(run) && !run->console->protocol_action_count &&
        !native_d2m_observer_pending(&run->h.mach);
}

static inline void boot_trace_servewatch(BootTraceRun *run)
{
    const uint32_t address = run->h.mach.mad2.fw.mmi_serving_state;
    if (!address) return;
    const uint8_t serving = boot_registration_serving_at(run->c, address);
    if (serving != run->last_serving) {
        if (run->last_serving >= 0)
            provenance_servewatch_transition((uint8_t)run->last_serving, serving,
                run->steps, (unsigned long long)run->h.mach.mad2.rtc_mono,
                gsm_mo_call_p1_state_name(&run->gsm_mo), run->mo_call.cycle,
                run->gsm_p1.call.stage, run->mt_call.cycle);
        run->last_serving = serving;
    }
}

#endif
