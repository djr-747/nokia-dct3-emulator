#ifndef BOOT_TRACE_GUI_H
#define BOOT_TRACE_GUI_H

#ifdef DCT3_SDL

#include "boot_trace_run.h"
#include "gui.h"
#include <signal.h>

typedef enum {
    BOOT_GUI_CONTINUE,
    BOOT_GUI_QUIT,
    BOOT_GUI_REBOOT,
    BOOT_GUI_FAILED
} BootGuiAction;

/* The signal handler sets one process-wide, lock-free stop flag.
 * Check it between instructions without entering SDL. */
extern sig_atomic_t g_gui_stop_requested;
static inline bool gui_stop_requested(void)
{
    return __atomic_load_n(&g_gui_stop_requested, __ATOMIC_RELAXED);
}

static inline BootGuiAction boot_trace_gui_quit(BootTraceRun *run, const char *reason)
{
    run->gui_quit_requested = 1;
    run->reason = reason;
    return BOOT_GUI_QUIT;
}

/* Peek only for a close every 4K steps, leaving key and pointer events
 * in order for the next regular frame even during slow co-simulation. */
static inline bool boot_trace_gui_interrupted(BootTraceRun *run)
{
    if (gui_stop_requested())
        boot_trace_gui_quit(run, "GUI termination requested");
    else if (((uint64_t)run->steps & 0xfffu) == 0u && gui_quit_pending())
        boot_trace_gui_quit(run, "GUI window closed");
    else
        return false;
    return true;
}

static inline bool boot_trace_gui_due(const BootTraceRun *run)
{
    if (run->h.mach.mad2.rtc_mono >= run->gui_next_frame_cyc)
        return true;
#ifndef DCT3_RELEASE
    return run->flasher && flasher_port_held(run->flasher);
#else
    return false;
#endif
}

void boot_trace_gui_install_stop_handlers(void);
bool boot_trace_gui_start(BootTraceRun *run, const BootTraceConfig *cfg);
void boot_trace_gui_bind_timeline(BootTraceRun *run);
void boot_trace_gui_restart_clock(BootTraceRun *run);
bool boot_trace_gui_wait(BootTraceRun *run, const char *halt_reason);
BootGuiAction boot_trace_gui_present(BootTraceRun *run);

#endif

#endif
