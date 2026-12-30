#ifndef BOOT_TRACE_PCM_H
#define BOOT_TRACE_PCM_H

#include <stdbool.h>
#include <stdint.h>
#include "machine/machine.h"

struct BootTraceRun;
struct BootTraceConfig;

typedef struct {
    uint64_t samples, nonzero;
    uint32_t hash;
    int peak;
} BootTracePcmWindow;

bool boot_trace_pcm_configure(struct BootTraceRun *run, const struct BootTraceConfig *cfg);
void boot_trace_pcm_attach(struct BootTraceRun *run);
#ifdef DCT3_SDL
void boot_trace_pcm_attach_gui(struct BootTraceRun *run, const struct BootTraceConfig *cfg);
#endif
int boot_trace_pcm_bind_domain(struct BootTraceRun *run, bool main_service);
void boot_trace_pcm_reset_bindings(void);
void boot_trace_pcm_rearm_fixture(struct BootTraceRun *run);
void boot_trace_pcm_sync(Mad2 *machine, uint64_t rtc_mono);
void boot_trace_pcm_report_sink(const struct BootTraceRun *run);
void boot_trace_pcm_report_input(struct BootTraceRun *run);
void boot_trace_pcm_close(void);

void boot_trace_pcm_clear_window(void);
void boot_trace_pcm_start_window(void);
BootTracePcmWindow boot_trace_pcm_stop_window(void);
BootTracePcmWindow boot_trace_pcm_window(void);

void boot_trace_drain_tch_pending(Dct3Machine *mach);
static inline void boot_trace_drain_tch(Dct3Machine *mach)
{
    if (mach->cobba_rf.bts.tch_fs_ul.count)
        boot_trace_drain_tch_pending(mach);
}

#endif
