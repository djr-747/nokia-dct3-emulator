#ifndef BOOT_TRACE_LINK_H
#define BOOT_TRACE_LINK_H

#include <stdbool.h>

struct BootTraceRun;
struct CosimConsole;
struct BootTraceConfig;

bool boot_trace_install_scan_cell(struct BootTraceRun *run);
bool boot_trace_init_cell(struct BootTraceRun *run, const struct BootTraceConfig *cfg);
bool boot_trace_bind_cell(struct BootTraceRun *run);
bool boot_trace_peer_restart(struct BootTraceRun *run);

/* The local peer is common to all native builds. Restore reuses its
 * coordinator and any queued actions already read from the snapshot. */
bool boot_trace_peer_connect(struct BootTraceRun *run, struct CosimConsole *console,
                             bool restored, const char *phase);

#ifndef DCT3_RELEASE
/* Drain only on the execution owner. Stop both owners before replacing
 * the endpoint or releasing the enclosing run. */
void boot_trace_link_drain(struct BootTraceRun *run);
void boot_trace_link_suspend(struct BootTraceRun *run);
void boot_trace_link_finish(struct BootTraceRun *run);
#endif

#endif
