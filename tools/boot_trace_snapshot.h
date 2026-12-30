#ifndef BOOT_TRACE_SNAPSHOT_H
#define BOOT_TRACE_SNAPSHOT_H

#include <stdbool.h>
#include <stdint.h>

struct BootTraceConfig;
struct BootTraceRun;
struct CosimConsole;

/* Snapshot deadlines count completed instructions. SNAPTRACE_FROM
 * names the instruction being observed, starting at zero. */
typedef struct {
    struct CosimConsole *console;
    const char *output;
    uint64_t save_at, trace_next, trace_every;
    bool keep_running;
    bool local_peer;
} BootTraceSnapshot;

BootTraceSnapshot boot_trace_snapshot_plan(const struct BootTraceConfig *cfg,
                                           struct CosimConsole *console);
bool boot_trace_snapshot_load(struct BootTraceRun *run, struct CosimConsole *console);
bool boot_trace_snapshot_trace(struct BootTraceRun *run, BootTraceSnapshot *plan);

/* Park the DSP before IRQ selection. Save the vector after IRQ entry. */
bool boot_trace_snapshot_prepare(struct BootTraceRun *run, BootTraceSnapshot *plan);
bool boot_trace_snapshot_save(struct BootTraceRun *run, BootTraceSnapshot *plan);

#endif
