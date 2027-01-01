/* Shared headless and SDL instruction loop. The MCU step, device
 * ticks and vector entry use the same guest primitives as WebAssembly. */
#include "boot_trace_loop.h"
#include "boot_trace_diagnostics.h"
#include "boot_trace_frontend.h"
#include "boot_trace_gui.h"
#include "boot_trace_idle.h"
#include "boot_trace_link.h"
#include "boot_trace_pcm.h"
#include "boot_trace_power.h"
#include "boot_trace_report.h"
#include "boot_trace_scenarios.h"
#include "boot_trace_snapshot.h"
#include "gui.h"
#include "host/audio.h"
#include "host/guest_step.h"
#include "machine/dsp_domain.h"

#include <stdlib.h>

static void boot_trace_warm_reset_rebind(void *opaque, DCT3Core *core,
                                         Dct3Machine *machine)
{
    BootTraceRun *run = (BootTraceRun *)opaque;
    if (!run || !core || !machine) return;
#ifdef DCT3_SDL
    if (run->gui_on && machine->mad2.reset_ctrl == MAD2_RESET_SOFTWARE)
        boot_trace_gui_restart_clock(run);
#endif
    boot_trace_io_bind(&run->h);
    emu_set_audio_sink(&machine->mad2, run->audio_sink);
    gui_buzzer_playback_attach(&machine->mad2);
    /* The C54x lifecycle retires core-bound monitor/oracle pointers during the
     * machine reset. Retire and attach the frontend sidecar at this boundary,
     * so the next machine tick can publish against the new backend identity. */
    cosim_console_detach(run->console);
    cosim_console_clear_protocol_actions(run->console);
    (void)cosim_console_bind_machine(run->console, machine);
    (void)cosim_console_try_attach(run->console);
    harness_init(&run->hc, machine, 0, run->SPIN_LIMIT,
                 (int64_t)run->steps + HARNESS_WILD_PC_GRACE_STEPS);
}

/* Record the request while the pre-reset cause and completed step are
 * still available. The machine owns the volatile reset and rebind. */
static BootTraceStep boot_trace_consume_warm_reset(BootTraceRun *run, PowerStart start)
{
    Dct3Machine *mach = &run->h.mach;
    const WatchdogSource watchdog = mach->mad2.wdt.tripped;
    if (start != POWER_START_NONE) {
        mach->mad2.reset_request = MAD2_RESET_COLD;
    } else if (mach->diag.reset_total != run->reg_last_reset_total) {
        run->reg_last_reset_total = mach->diag.reset_total;
        registration_run_note_reset_request(&run->registration.run, mach->diag.reset_last_reason,
                                            (uint64_t)run->steps + 1u);
    }
    const uint64_t active = boot_trace_active_cycles(run);
    MachineWarmResetHooks hooks = { NULL, boot_trace_warm_reset_rebind, run };
    MachineWarmResetResult result = machine_warm_reset(run->c, mach, &hooks);
    if (result != MACHINE_WARM_RESET_DONE) {
        provenance_err("[reset] warm reset request rejected by machine lifecycle\n");
        run->reason = "RESET lifecycle rejected";
        return BT_STEP_ERROR;
    }
    /* SDL owns the power-cycle path. A firmware restart has already
     * rebuilt the machine and must keep its SRAM, cause and step count. */
    const bool replace = run->gui_on && mach->mad2.reset_ctrl != MAD2_RESET_SOFTWARE;
    if (!replace) {
        boot_trace_report_arm_boot(run, false);
        /* Rebuilding MAD2 restarts its clock at zero. Start the
         * accessory controller on that clock, as on a full SDL boot. */
        if (!boot_trace_serial_rebind(&run->serial, mach)) {
            run->reason = "serial endpoint rebind failed";
            return BT_STEP_ERROR;
        }
        if (!mu4_native_reset(run->mu4, mach)) {
            run->reason = "music board reset failed";
            return BT_STEP_ERROR;
        }
        if (!boot_trace_install_scan_cell(run) || !boot_trace_bind_cell(run)) {
            run->reason = "network setup failed after reset";
            return BT_STEP_ERROR;
        }
        if (!boot_trace_peer_restart(run)) {
            run->reason = "local peer setup failed after reset";
            return BT_STEP_ERROR;
        }
        run->prior_boot_cycles = active;
#ifdef DCT3_SDL
        if (run->gui_on) boot_trace_gui_bind_timeline(run);
#endif
    }
    run->string_call.caller = 0;
    if (watchdog) {
        run->watchdog_reset = run->gui_on;
        provenance_out("[reset] %s watchdog expired at cycle %llu, restarting\n",
                       watchdog == WDT_CCONT ? "CCONT" : "MAD",
                       (unsigned long long)active);
    } else if (start == POWER_START_RTC)
        boot_power_report_alarm(mach);
    else if (start == POWER_START_NONE)
        provenance_out("[reset] firmware request consumed; warm reset complete\n");
    registration_run_barrier(&run->registration.run,
                             GSM_BTS_REGISTRATION_RESET_BARRIER,
                             (uint64_t)run->steps);
    return replace ? BT_STEP_REBOOT : BT_STEP_SKIP;
}

/* Observe every instruction that reaches the harness, including the
 * fast path with all optional probes disabled. Only faults need a dump. */
static inline BootTraceStep boot_trace_observe(BootTraceRun *run, uint64_t *next_frontend_rtc)
{
    HarnessStatus state = harness_observe(&run->hc, &run->h.mach, run->c, run->steps);
    if (state == HARNESS_CONTINUE)
        return BT_STEP_READY;
    if (state == HARNESS_POWERED_OFF && !run->gui_on) {
        PowerStart start = boot_power_headless(&run->power_events, &run->h.mach);
        if (start != POWER_START_NONE) {
            if (boot_trace_consume_warm_reset(run, start) != BT_STEP_SKIP)
                return BT_STEP_ERROR;
            *next_frontend_rtc = 0;
            return BT_STEP_RETRY; /* No instruction retired while the RTC ran. */
        }
    }
    if (state == HARNESS_FAULT_HALT)
        harness_fault_report(&run->hc, &run->h.mach, run->c, run->hc.fault_reason);
    if (run->gsm_mixed_chain_enabled)
        run->mixed.runtime_fault = 1;
    run->reason = run->hc.fault_reason;
    if (!run->reason)
        run->reason = state == HARNESS_FAULT_HALT ? "harness fault" : "powered off";
    return BT_STEP_STOP;
}

/* A backend halt wins even when it coincides with the cycle budget. */
static void boot_trace_finish_stop(BootTraceRun *run, uint64_t bench_limit)
{
    if (bench_limit && boot_trace_active_cycles(run) >= bench_limit) {
        run->reason = "budget reached";
        run->gui_quit_requested = 1;
    }
    if (run->h.mach.dsp_event_halted)
        run->reason = "HLE v2 halted on an unmodeled DSP request";
}

/* The driver creates new clocks at each GUI boot. The serial transport
 * and script cursors have a longer lifetime in BootTraceRun. */
typedef struct {
    BootTraceExecToggle requests[BOOT_TRACE_EXEC_TOGGLE_MAX];
    size_t count, next;
    bool waiting;
} ExecutionSchedule;

typedef struct {
    BootTraceHost host;
    BootTraceControlFlow trace;
    BootTraceSnapshot snapshot;
    BootTraceRegistration *census;
    ExecutionSchedule schedule;
    uint64_t bench_limit, heartbeat, next_frontend_rtc;
    bool legacy, defer_frontend, lean_post, idle_wait;
} BootTraceLoop;

static bool boot_trace_prepare_loop(BootTraceLoop *loop, BootTraceRun *run,
                                    const BootTraceConfig *cfg)
{
    loop->trace = boot_trace_config_control_flow(cfg);
    loop->host = boot_trace_start_host(run, cfg);
    if (run->snapshot_in_path && *run->snapshot_in_path) {
        if (!boot_trace_snapshot_load(run, run->console))
            return false;
        provenance_out("[arm-boot] snapshot resume at step %ld\n", run->steps);
        fflush(stdout);
        boot_trace_pcm_clear_window();
    }
    loop->snapshot = boot_trace_snapshot_plan(cfg, run->console);
    boot_trace_arm_inputs(run, &loop->host, cfg);

    /* A mixed chain can switch legs between steps. Keep the legacy
     * service path armed for the lifetime of the entire chain. */
    loop->legacy = run->gsm_p1_enabled || run->gsm_mo_enabled ||
        run->gsm_mo_sms_enabled || run->gsm_mt_sms_enabled ||
        run->gsm_sms_loopback_enabled || run->gsm_mixed_chain_enabled;
    if (cfg->gsm_heartbeat_steps)
        loop->heartbeat = strtoull(cfg->gsm_heartbeat_steps, NULL, 0);
    if (cfg->dsp54_exec_toggle_at &&
        !boot_trace_config_parse_exec_toggles(cfg->dsp54_exec_toggle_at,
            loop->schedule.requests, BOOT_TRACE_EXEC_TOGGLE_MAX, &loop->schedule.count)) {
        provenance_err("[dsp-domain] DSP54_EXEC_TOGGLE_AT invalid: %s\n",
                       cfg->dsp54_exec_toggle_at);
        return false;
    }
#ifdef DCT3_SDL
    if (run->gui_on) boot_trace_gui_bind_timeline(run);
#endif
    const bool main_service = boot_trace_main_gsm_sync_reason(run) == DSP_SYNC_LEGACY_SERVICE;
    if (!boot_trace_pcm_bind_domain(run, main_service)) {
        provenance_err("[dsp-domain] PCM input ownership setup failed\n");
        return false;
    }
    if (!boot_trace_mt_sms_bind_domain(run)) {
        provenance_err("[dsp-domain] MT SMS ownership setup failed\n");
        return false;
    }
    if (!boot_trace_sync_stats_bind(&run->h.mach, &run->sync_stats,
                                    cfg->dsp54_sync_stats)) {
        provenance_err("[dsp-sync-stats] observer setup failed\n");
        return false;
    }
    if (cfg->dsp54_bench_mcu_cycles)
        loop->bench_limit = strtoull(cfg->dsp54_bench_mcu_cycles, NULL, 10);
    if (run->registration.run.have_source && observation_wants(&run->obs_req, OBS_FEATURE_REG_CENSUS))
        loop->census = &run->registration;

    /* Only static admission decisions belong here. Recheck live queues
     * and monitor attachment after the device tick on every step. */
    loop->defer_frontend = !loop->host.probes && !loop->legacy;
    /* A trace checkpoint has an exact step boundary. The normal tail
     * still owns that instruction, before interrupt entry. */
    const bool quiet_post = !loop->legacy && !loop->heartbeat &&
        !loop->snapshot.output && !run->fidelity_pending &&
        !run->events.mask && !run->overrides.irq_mask;
    loop->lean_post = quiet_post && !loop->snapshot.trace_every;
#if DCT3_HAS_C54X && defined(DCT3_SDL) && !defined(DCT3_RELEASE)
    loop->idle_wait = run->gui_on && loop->defer_frontend && quiet_post &&
        !loop->trace.flow.enabled && !run->history.jumps && !loop->trace.interrupts.enabled &&
        !run->h.io.mbus_left && !loop->schedule.count && !run->replay_ck.enabled &&
        (!loop->census || !dsp_domain_threaded(&run->h.mach)) &&
        !harness_step_observers_active() &&
        run->h.mach.dsp_composition == DSP_COMPOSITION_C54X;
#endif
    if (run->gsm_mixed_chain_enabled)
        boot_trace_mixed_bind(run);
    return true;
}

/* A completed idle batch owns its instruction count. A batch that
 * encounters a reset, a backend halt or an observer leaves its last
 * tick to the same completion path as an ordinary instruction. */
static inline BootTraceStep boot_trace_advance(BootTraceLoop *loop, BootTraceRun *run,
                                               uint32_t pc)
{
    bool deferred = loop->defer_frontend &&
        run->h.mach.mad2.rtc_mono < loop->next_frontend_rtc;
#ifdef DCT3_SDL
    if (deferred && run->gui_on &&
        (gui_stop_requested() || ((uint64_t)run->steps & 0xfffu) == 0u))
        deferred = false;
#endif
#if DCT3_HAS_C54X && defined(DCT3_SDL) && !defined(DCT3_RELEASE)
    const struct ARMCore *cpu = &run->c->cpu;
    if (loop->idle_wait && deferred && cpu->cpsr.t) {
        const unsigned phase = dct3_thumb_wait_phase(cpu->prefetch[0]);
        if (phase < 8u || dct3_thumb_nop_entry(cpu) || dct3_thumb_scan_entry(cpu) ||
            dct3_thumb_byte_scan_entry(cpu)) {
            uint64_t stop = loop->next_frontend_rtc;
            if (loop->bench_limit && stop > loop->bench_limit - run->prior_boot_cycles)
                stop = loop->bench_limit - run->prior_boot_cycles;
            WaitBatchOutcome batch = boot_trace_idle_wait(
                run, loop->census, phase, stop, loop->snapshot.trace_next);
            if (batch.continue_after_tick) return BT_STEP_READY;
            if (batch.steps) return BT_STEP_RETRY;
        }
    }
#endif
    if (!deferred) {
        BootTraceStep poll = boot_trace_poll_frontend(run, &loop->host);
        if (poll != BT_STEP_READY)
            return poll;
    }
    BootTraceStep observed = boot_trace_observe(run, &loop->next_frontend_rtc);
    if (observed != BT_STEP_READY)
        return observed;
    if (loop->host.probes || (loop->host.replay && !deferred)) {
        BootTraceStep input = boot_trace_dispatch_inputs(run, &loop->host, pc);
        if (input != BT_STEP_READY)
            return input;
    }
    /* A scripted tray edge uses instruction steps instead of RTC cycles. */
    if (loop->defer_frontend && !deferred)
        loop->next_frontend_rtc = run->sim_host.events ? 0 :
            boot_trace_next_frontend_rtc(run, loop->host.replay);
    if (loop->trace.flow.enabled || run->history.jumps)
        boot_trace_step_traced(run, pc, &loop->trace.flow);
    else
        guest_step_advance(&run->h.mach, run->c, NULL, NULL);
    return BT_STEP_READY;
}

/* Submit a scheduled mode change after retirement. The DSP domain
 * applies it at the next tick and acknowledges it through the request. */
static bool boot_trace_service_schedule(ExecutionSchedule *schedule, Dct3Machine *mach,
                                        uint64_t completed)
{
    if (schedule->waiting && !dsp_domain_request_pending(mach)) {
        provenance_out("[dsp-domain] exec threaded=%d @step=%llu\n",
                       dsp_domain_threaded(mach), (unsigned long long)completed);
        schedule->waiting = false;
    }
    if (schedule->next >= schedule->count)
        return true;
    const BootTraceExecToggle *request = &schedule->requests[schedule->next];
    if (completed < request->completed_step)
        return true;
    if (!dsp_domain_request_threaded(mach, request->threaded)) {
        provenance_err("[dsp-domain] exec toggle rejected @step=%llu\n",
                       (unsigned long long)completed);
        return false;
    }
    schedule->waiting = true;
    ++schedule->next;
    return true;
}

/* Synchronize only while a host consumer needs the shared radio or
 * speech state. A fully domain-owned live peer can keep its window
 * open between bus accesses. */
static BootTraceStep boot_trace_host_services(BootTraceRun *run, bool legacy,
                                              GsmMixedLeg leg)
{
    const DspSyncReason sync = dsp_domain_sched_mode() == 1
        ? boot_trace_main_gsm_sync_reason(run) : DSP_SYNC_UNCLASSIFIED;
    if (sync != DSP_SYNC_UNCLASSIFIED && dsp_domain_sync_reason(&run->h.mach, sync) != 0) {
        provenance_err("[dsp-domain] threaded frontier sync failed before GSM drains; halting\n");
        return BT_STEP_ERROR;
    }
    if (!run->pcm_input_domain_owned && run->pcm_input_active)
        boot_trace_pcm_sync(&run->h.mach.mad2,
                           run->h.mach.mad2.rtc_mono);
    /* Attach as soon as lazy init publishes the backend, while parked.
     * Steady GUI collection happens at the presentation boundary; its
     * ordinary monitor indices must never race the domain producer. */
    if (boot_trace_monitor_attach_pending(run)) {
        if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_MONITOR_ATTACH) != 0) {
            return BT_STEP_ERROR;
        }
        (void)cosim_console_try_attach(run->console);
    }
    if (run->gsm_live_peer_enabled && run->gsm_live_peer_initialized) {
        boot_trace_peer_commands(run, run->console);
    }
    /* Live peers and domain-owned scenarios consume the BTS speech queue
     * on its producer thread. Synchronized legacy consumers drain here. */
    if (!run->gsm_live_peer_domain_owned && !boot_trace_scenario_owns_tch(run))
        boot_trace_drain_tch(&run->h.mach);
    boot_trace_servewatch(run);
    if (!legacy && !run->gsm_live_peer_enabled)
        return BT_STEP_READY;
    if (!boot_trace_service_scenarios(run, leg, legacy))
        return BT_STEP_ERROR;
    if (run->gsm_mixed_chain_enabled && boot_trace_chain_stopped(run))
        return BT_STEP_STOP;
    return BT_STEP_READY;
}

/* Telemetry sees the completed instruction before exception entry.
 * A saved machine includes the new vector and its prefetched words. */
static inline BootTraceStep boot_trace_deliver_interrupt(BootTraceLoop *loop,
                                                         BootTraceRun *run,
                                                         uint32_t pc, bool lean)
{
    BootTraceSnapshot *snapshot = &loop->snapshot;
    bool save = false;
    if (!lean) {
        if ((uint64_t)run->steps >= snapshot->trace_next &&
            !boot_trace_snapshot_trace(run, snapshot))
            return BT_STEP_ERROR;
        if (run->fidelity_pending && !boot_trace_fidelity_step(run))
            return BT_STEP_ERROR;
        save = (uint64_t)run->steps + 1u >= snapshot->save_at;
        if (save && !boot_trace_snapshot_prepare(run, snapshot))
            return BT_STEP_ERROR;
    }
    harness_post_step(&run->hc, &run->h.mach, run->c);
    if (!lean) {
        if (run->events.mask)
            boot_trace_events_sample(run);
        if (run->overrides.irq_mask)
            boot_trace_inject_irq(run);
    }
    struct ARMCore *cpu = &run->c->cpu;
    GuestInterrupt event = guest_interrupt_poll(&run->h.mach, cpu);
    if (event.line >= 0)
        boot_trace_interrupt(run, &loop->trace, pc, event);
    guest_interrupt_enter(&run->h.mach, cpu, event, &run->hc, run->steps);
    if (save) {
        if (!boot_trace_snapshot_save(run, snapshot))
            return BT_STEP_ERROR;
        if (!snapshot->keep_running)
            return BT_STEP_SAVED;
    }
    if (run->replay_ck.enabled && boot_trace_checkpoint_complete(run))
        return BT_STEP_STOP;
    return BT_STEP_READY;
}

static inline BootTraceStep boot_trace_complete_tick(BootTraceLoop *loop, BootTraceRun *run,
                                                     uint32_t pc, GsmMixedLeg leg)
{
    const uint64_t completed = (uint64_t)run->steps + 1u;
    if (run->h.mach.dsp_event_halted)
        return BT_STEP_SKIP; /* Count the halted instruction, then leave the loop. */
    if (loop->schedule.count &&
        !boot_trace_service_schedule(&loop->schedule, &run->h.mach, completed))
        return BT_STEP_ERROR;

    /* A reset retires the old CPU before any observer or vector entry. */
    if (guest_warm_reset_pending(&run->h.mach)) {
        loop->next_frontend_rtc = 0;
        return boot_trace_consume_warm_reset(run, POWER_START_NONE);
    }
    if (loop->census)
        boot_registration_sample(loop->census, completed, 1u);

    const bool autonomous = !loop->legacy && boot_trace_peer_runs_independently(run);
    if (autonomous) {
        boot_trace_servewatch(run);
    } else {
        BootTraceStep service = boot_trace_host_services(run, loop->legacy, leg);
        if (service != BT_STEP_READY)
            return service;
    }
    if (loop->heartbeat && (loop->legacy || run->gsm_live_peer_enabled) &&
        completed % loop->heartbeat == 0u)
        boot_trace_scenario_heartbeat(run, leg);
    return boot_trace_deliver_interrupt(loop, run, pc, autonomous && loop->lean_post);
}

BootTracePhase boot_trace_execute(const BootTraceConfig *cfg, BootTraceRun *run,
                                  int *status)
{
    BootTraceLoop loop = {0};
    if (!boot_trace_prepare_loop(&loop, run, cfg)) {
        *status = 2;
        return BT_EXIT;
    }

    BootTraceStep step = BT_STEP_READY;
    while (run->steps < run->budget && !run->h.mach.dsp_event_halted &&
           (!loop.bench_limit || boot_trace_active_cycles(run) < loop.bench_limit)) {
        /* Capture these before a host request or device tick can change them. */
        const struct ARMCore *cpu = &run->c->cpu;
        const uint32_t pc = (uint32_t)cpu->gprs[ARM_PC] - (cpu->cpsr.t ? 4u : 8u);
        const GsmMixedLeg leg = run->gsm_mixed_chain_enabled
            ? gsm_mixed_chain_leg(&run->gsm_mixed_chain) : GSM_MIXED_LEG_FAILED;

        step = boot_trace_advance(&loop, run, pc);
        if (step == BT_STEP_READY)
            step = boot_trace_complete_tick(&loop, run, pc, leg);
        if (step == BT_STEP_RETRY)
            continue;
        if (step != BT_STEP_READY && step != BT_STEP_SKIP)
            break;
        ++run->steps;
    }
    if (step == BT_STEP_REBOOT)
        return BT_REBOOT;
    if (step == BT_STEP_ERROR) {
        *status = 2;
        return BT_EXIT;
    }
    if (step == BT_STEP_SAVED) {
        gui_shutdown();
        *status = 0;
        return BT_EXIT;
    }
    boot_trace_finish_stop(run, loop.bench_limit);
    return BT_CONTINUE;
}
