#ifndef BOOT_TRACE_SCENARIOS_H
#define BOOT_TRACE_SCENARIOS_H

#include "boot_trace_run.h"
#include "machine/dsp_sync_observer.h"

struct CosimConsole;

static inline bool boot_trace_scenario_owns_tch(const BootTraceRun *run)
{
    return !run->pcm_fixture &&
           (run->mixed_mo_sms_domain_owned || run->mt_sms_domain_owned);
}

/* Configure only after the machine and its endpoints are ready. */
bool boot_trace_scenarios_configure(BootTraceRun *run, const BootTraceConfig *cfg,
                                    struct CosimConsole *console);
int boot_trace_prepare_replay(BootTraceRun *run, const BootTraceConfig *cfg);
void boot_trace_live_peer_bind_owner(BootTraceRun *run, bool restored);
int boot_trace_mt_sms_bind_domain(BootTraceRun *run);
void boot_trace_mixed_bind(BootTraceRun *run);

/* The main thread submits commands before synchronously draining events.
 * A domain-owned peer accepts queued input on its own tick. */
DspSyncReason boot_trace_main_gsm_sync_reason(const BootTraceRun *run);
void boot_trace_peer_commands(BootTraceRun *run, struct CosimConsole *console);

/* Keep the leg sampled before the instruction until final handoff. */
bool boot_trace_service_scenarios(BootTraceRun *run, GsmMixedLeg leg, bool legacy);
void boot_trace_scenario_heartbeat(BootTraceRun *run, GsmMixedLeg leg);

#endif
