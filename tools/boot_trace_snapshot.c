/* Machine images and native host state have different lifetimes. Only
 * a local handset peer can travel with the image. */
#include "boot_trace_snapshot.h"

#include <stdlib.h>

#include "boot_trace_link.h"
#include "boot_trace_run.h"
#include "gsm_live_peer_snapshot.h"
#include "machine/dsp_domain.h"

BootTraceSnapshot boot_trace_snapshot_plan(const BootTraceConfig *cfg, CosimConsole *console)
{
    const uint64_t every = cfg->snaptrace_every ? strtoull(cfg->snaptrace_every, NULL, 0) : 0;
    const uint64_t from = cfg->snaptrace_from ? strtoull(cfg->snaptrace_from, NULL, 0) : 0;
    const uint64_t at = cfg->snapshot_at ? strtoull(cfg->snapshot_at, NULL, 0) : 0;
    return (BootTraceSnapshot){
        .console = console,
        .output = cfg->snapshot_out,
        .save_at = cfg->snapshot_out ? at : UINT64_MAX,
        .keep_running = cfg->snapshot_cont && atoi(cfg->snapshot_cont),
        .trace_every = every,
        .trace_next = every ? from : UINT64_MAX,
    };
}

static GsmLivePeerSnapshotTarget snapshot_target(BootTraceRun *run, CosimConsole *console,
                                                  RegistrationCompletion *saved)
{
    return (GsmLivePeerSnapshotTarget){
        .peer = &run->gsm_live_peer,
        .script = &run->gsm_live_peer_script,
        .worker_actions = &run->lp_gui_queue,
        .console = console,
        .registration = saved,
    };
}

static bool host_quiet(BootTraceRun *run, CosimConsole *console, const char *operation)
{
    char reason[128];
    if (!cosim_console_snapshot_busy(console, &run->gsm_live_peer, reason, sizeof reason))
        return true;
    provenance_err("[gsm-live-peer] SNAPSHOT %s rejected: %s "
                   "(host peer state/actions are not in the machine snapshot)\n",
                   operation, reason);
    return false;
}

static void restore_registration(BootTraceRun *run, const RegistrationCompletion *saved)
{
    /* Retain completed idle history. Require new evidence of service
     * from the rebound machine before allowing another transaction. */
    RegistrationRun *reg = &run->registration.run;
    const uint64_t step = (uint64_t)run->steps;
    registration_run_barrier(reg, GSM_BTS_REGISTRATION_LOAD_BARRIER, step);
    boot_registration_bind(&run->registration, run->c, &run->h.mach, false);
    CobbaRfOwner owner = cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
    GsmBtsRegistrationLedger ledger;
    cobba_rf_registration_ledger(&owner, &ledger);
    registration_run_restore_idle(reg, &ledger, step);
    if (saved) registration_run_restore_completion(reg, saved, &ledger, step);
}

bool boot_trace_snapshot_load(BootTraceRun *run, CosimConsole *console)
{
    if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT) != 0)
        return false;
    const bool local = gsm_live_peer_snapshot_local(&run->gsm_live_peer);
    if (!local && !host_quiet(run, console, "IN")) return false;
#ifndef DCT3_RELEASE
    boot_trace_link_suspend(run);
#endif
    RegistrationCompletion saved = {0};
    GsmLivePeerSnapshotTarget target = snapshot_target(run, console, &saved);
    int restored;
    long resumed = gsm_live_peer_snapshot_load(run->snapshot_in_path, run->c, &run->h.mach,
            &run->replay_tl, local ? &target : NULL, &restored);
    if (resumed < 0) return false;
    /* Seed this process once. A GUI reboot retains the running flash.
     * The instruction budget remains an absolute target. */
    run->snapshot_in_path = NULL;
    run->steps = resumed;
    restore_registration(run, restored ? &saved : NULL);
    return boot_trace_peer_connect(run, console, restored, "snapshot resume") &&
           boot_trace_restart_scenarios(run, BOOT_RESTART_SNAPSHOT);
}

bool boot_trace_snapshot_trace(BootTraceRun *run, BootTraceSnapshot *plan)
{
    const struct ARMCore *cpu = &run->c->cpu;
    /* Sample the completed instruction, including its DSP grant. A
     * quiet prefix can be local or already in flight on the worker. */
    if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT) != 0)
        return false;
    uint64_t trace_completed = (uint64_t)run->steps + 1u;
    uint32_t post_pc = (uint32_t)cpu->gprs[15] -
        (cpu->cpsr.t ? 4u : 8u);
    uint64_t ram_fnv = mach_fnv1a(run->c->ram, DCT3_RAM_SIZE);
    provenance_out("[snaptrace] completed=%llu pc=%06X cpsr=%08X rtc=%llu dsp=%llu "
           "lcd=%llu ram=%016llx\n",
           (unsigned long long)trace_completed, post_pc & 0xFFFFFFu,
           (unsigned)cpu->cpsr.packed,
           (unsigned long long)run->h.mach.mad2.rtc_mono,
           (unsigned long long)run->h.mach.mad2.dsp_steps,
           (unsigned long long)run->h.mach.mad2.display.data_writes,
           (unsigned long long)ram_fnv);
    if (UINT64_MAX - plan->trace_next < plan->trace_every)
        plan->trace_next = UINT64_MAX;
    else
        plan->trace_next += plan->trace_every;
    return true;
}

bool boot_trace_snapshot_prepare(BootTraceRun *run, BootTraceSnapshot *plan)
{
    if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT) != 0) return false;
    plan->local_peer = gsm_live_peer_snapshot_local(&run->gsm_live_peer);
    if (run->csd_generation) {
        provenance_err("[gsm-live-peer] SNAPSHOT OUT rejected: active CSD host session\n");
        return false;
    }
    if (!plan->local_peer && gsm_live_peer_script_busy(&run->gsm_live_peer_script)) {
        provenance_err("[gsm-live-script] SNAPSHOT OUT rejected: pending "
                       "headless action schedule is host-owned\n");
        return false;
    }
    if (!plan->local_peer && !host_quiet(run, plan->console, "OUT")) return false;
    if (run->gsm_p1_enabled && run->gsm_p1.call.stage != GSM_CALL_IDLE) {
        provenance_err("[gsm-call] SNAPSHOT OUT rejected: active stage=%s (P1 state is host-owned)\n",
                       gsm_call_stage_name(run->gsm_p1.call.stage));
        return false;
    }
    CobbaRfOwner owner = cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
    if (run->gsm_mo_enabled && run->mo_call.armed &&
        run->gsm_mo.call.state != GSM_MO_CALL_READY &&
        !gsm_mo_call_p1_can_rearm(&run->gsm_mo, gsm_bts_registration_known(&owner))) {
        provenance_err("[gsm-mo] SNAPSHOT OUT rejected: non-quiescent state=%s "
                       "(MO state is host-owned)\n", gsm_mo_call_p1_state_name(&run->gsm_mo));
        return false;
    }
    return true;
}

bool boot_trace_snapshot_save(BootTraceRun *run, BootTraceSnapshot *plan)
{
    /* Count the instruction just retired. The next prefetch and interrupt
     * vector have already been installed at this boundary. */
    const long completed = run->steps + 1;
    const RegistrationRun *reg = &run->registration.run;
    RegistrationCompletion saved = {0};
    if (reg->have_completion && !reg->reset_ledger.count) saved = reg->completion;
    GsmLivePeerSnapshotTarget target = snapshot_target(run, plan->console, &saved);
    if (gsm_live_peer_snapshot_write(plan->output, run->c, &run->h.mach, completed,
            &run->replay_tl, plan->local_peer ? &target : NULL) != 0)
        return false;
    plan->save_at = UINT64_MAX;
    if (!plan->keep_running)
        provenance_out("[mach] SNAPSHOT OUT complete — exiting at step %ld "
                       "(budget was %ld; SNAPSHOT_CONT=1 to keep running)\n",
                       completed, run->budget);
    return true;
}
