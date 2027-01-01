/* Wall-clock and cycle-driven services for the native frontend.
 * Host polling precedes the harness. Input dispatch follows it. */
#include "boot_trace_frontend.h"
#include "boot_trace_diagnostics.h"
#include "boot_trace_gui.h"
#include "boot_trace_power.h"
#include "dsp/host/dsp54_rx_conjugation_control.h"
#include "host/audio.h"
#include "host/guest_step.h"
#include "machine/dsp_domain.h"
#include "mbus_bridge.h"
#include "services/identity_provision.h"

#include <mgba/internal/arm/isa-inlines.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>

static const char *rx_conjugation_request_status_name(
        Dsp54RxConjugationRequestStatus status)
{
    switch (status) {
    case DSP54_RX_CONJUGATION_REQUEST_ENABLED: return "enabled";
    case DSP54_RX_CONJUGATION_REQUEST_NOT_C54_BACKEND: return "not-c54-backend";
    case DSP54_RX_CONJUGATION_REQUEST_NOT_BOUND: return "not-bound";
    case DSP54_RX_CONJUGATION_REQUEST_BEFORE_TARGET: return "before-target";
    case DSP54_RX_CONJUGATION_REQUEST_ALREADY_ENABLED: return "already-enabled";
    case DSP54_RX_CONJUGATION_REQUEST_REFUSED_POLICY: return "refused-policy";
    case DSP54_RX_CONJUGATION_REQUEST_ALLOCATION_FAILED: return "allocation-failed";
    case DSP54_RX_CONJUGATION_REQUEST_CLOCK_MISMATCH: return "clock-mismatch";
    default: return "unknown-status";
    }
}

static void boot_trace_apply_pokes(BootTraceRun *run)
{
    const BootTraceOverrides *o = &run->overrides;
    if (run->steps < o->after)
        return;
    for (unsigned i = 0; i < o->count; ++i)
        run->c->ram[o->address[i] & DCT3_RAM_MASK] = o->value[i];
}

void boot_trace_inject_irq(BootTraceRun *run)
{
    const BootTraceOverrides *o = &run->overrides;
    if (run->steps >= o->irq_after && run->steps % o->irq_period == 0)
        run->h.mach.mad2.irq_pending |= o->irq_mask;
}

/* CALL replaces the instruction at this iteration. The callee receives
 * the interrupted PC in LR. Its normal register effects remain visible. */
static bool boot_trace_fire_call(BootTraceRun *run, uint32_t pc)
{
    BootTraceFirmwareCall *call = &run->call;
    struct ARMCore *cpu = &run->c->cpu;
    long index = run->call_count;
    if (index >= call->count || run->steps < call->due || cpu->privilegeMode != MODE_SYSTEM)
        return false;

    uint32_t fn = index < (long)call->function_count ? call->functions[index] : call->function;
    uint32_t r0 = index < (long)call->r0_count ? call->r0[index] : call->args[0];
    cpu->gprs[0] = r0;
    for (int i = 1; i < 4; ++i)
        cpu->gprs[i] = call->args[i];
    cpu->gprs[ARM_LR] = pc | (cpu->cpsr.t ? 1u : 0u);
    cpu->gprs[ARM_PC] = fn & ~1u;
    _ARMSetMode(cpu, MODE_THUMB);
    cpu->cpsr.t = 1;
    cpu->cycles += ThumbWritePC(cpu);
    provenance_out("CALL[%ld]: 0x%08X(r0=%08X r1=%08X r2=%08X r3=%08X)  "
                   "fired @step %ld  (was PC=%08X SP=%08X)\n",
                   index, fn, r0, call->args[1], call->args[2], call->args[3],
                   run->steps, pc, (uint32_t)cpu->gprs[ARM_SP]);
    ++run->call_count;
    run->call_fire_step = run->steps;
    /* System mode can arrive late. Keep the requested phase for later calls. */
    call->due = boot_trace_next_call(call->due, call->interval);
    harness_reset_spin(&run->hc);
    return true;
}

static const char *boot_trace_matrix_edge(Dct3Machine *machine, int row, int col, bool down)
{
    return machine_matrix_key(machine, row, col, down) ? "RTE-2HJ MBUS" : "keypad IRQ0";
}

static uint64_t boot_trace_input_due(const BootTraceInputs *input)
{
    uint64_t next = input->power_release;
    if (input->slide_open < next) next = input->slide_open;
    if (input->slide_close < next) next = input->slide_close;
    if (input->key_down < next) next = input->key_down;
    if (input->key_up < next) next = input->key_up;
    return next;
}

static bool boot_trace_take_input(uint64_t *deadline, uint64_t now)
{
    if (*deadline == UINT64_MAX || *deadline > now)
        return false;
    *deadline = UINT64_MAX;
    return true;
}

/* Dispatch simultaneous inputs in the original order before REPLAY.
 * A single KEYPRESS with zero hold produces both edges in this poll. */
static uint64_t boot_trace_apply_inputs(BootTraceRun *run, BootTraceInputs *input)
{
    Dct3Machine *machine = &run->h.mach;
    const unsigned long long now = machine->mad2.rtc_mono;

    if (boot_trace_take_input(&input->power_release, now)) {
        machine->mad2.keypad.special_cols = 0;
        machine->mad2.irq_pending |= 0x01;
        provenance_out("KEYRELEASE: power key released + keypad IRQ0 raised at cycle %llu (step %ld)\n",
                       now, run->steps);
    }
    if (boot_trace_take_input(&input->slide_open, now)) {
        machine_slide_set(machine, 1);
        provenance_out("SLIDEOPEN: reed switch -> open + cover IRQ at cycle %llu\n", now);
    }
    if (boot_trace_take_input(&input->slide_close, now)) {
        machine_slide_set(machine, 0);
        provenance_out("SLIDECLOSE: reed switch -> closed + cover IRQ at cycle %llu\n", now);
    }
    if (boot_trace_take_input(&input->key_down, now)) {
        const char *route = boot_trace_matrix_edge(machine, input->row, input->col, true);
        provenance_out("KEYPRESS: key DOWN (row %u,col %u) + %s at cycle %llu\n",
                       input->row, input->col, route, now);
    }
    if (boot_trace_take_input(&input->key_up, now)) {
        const char *route = boot_trace_matrix_edge(machine, input->row, input->col, false);
        provenance_out("KEYPRESS: key UP + %s at cycle %llu\n", route, now);
    }
    return boot_trace_input_due(input);
}

/* Keep input order at a shared deadline. A newly pressed key can release
 * on the next host poll at the earliest, even with a zero-length hold. */
static void boot_trace_keyseq_step(BootTraceRun *run)
{
    const uint64_t now = run->h.mach.mad2.rtc_mono;
    size_t pending = 0;

    if (!run->key_event_due)
        provenance_out("[keyseq] %zu presses parsed\n", run->key_event_count);
    run->key_event_due = UINT64_MAX;
    for (size_t i = 0; i < run->key_event_count; ++i) {
        BootTraceKeyEvent key = run->key_events[i];
        const bool roll = key.action == BOOT_ROLL_UP || key.action == BOOT_ROLL_DOWN;
        if (roll && key.cycle < run->roller_due)
            key.cycle = run->roller_due;
        if (key.cycle <= now) {
            if (roll) {
                const bool up = key.action == BOOT_ROLL_UP;
                if (machine_roller_step(&run->h.mach, &run->roller_phase, up)) {
                    run->roller_due = now > UINT64_MAX - 216000u
                        ? UINT64_MAX : now + 216000u;
                    provenance_out("[keyseq] ROLL %s @rtc %llu\n",
                                   up ? "UP" : "DOWN", (unsigned long long)now);
                }
                continue;
            }
#ifdef DCT3_NME3
            if (key.action == BOOT_CRADLE_LIFT || key.action == BOOT_CRADLE_REPLACE) {
                const bool lift = key.action == BOOT_CRADLE_LIFT;
                if (machine_rte2hj_hook(&run->h.mach, lift))
                    provenance_out("[keyseq] HANDSET %s @rtc %llu\n",
                                   lift ? "LIFT" : "REPLACE", (unsigned long long)now);
                continue;
            }
            if (key.action == BOOT_DIMMER) {
                if (machine_set_dimmer(&run->h.mach, key.duty))
                    provenance_out("[keyseq] BACKL %u%% @rtc %llu\n", key.duty,
                                   (unsigned long long)now);
                continue;
            }
            if (key.action == BOOT_IGNITION_ON || key.action == BOOT_IGNITION_OFF) {
                const bool on = key.action == BOOT_IGNITION_ON;
                if (machine_set_ignition(&run->h.mach, on))
                    provenance_out("[keyseq] IGNS %s @rtc %llu\n", on ? "ON" : "OFF",
                                   (unsigned long long)now);
                continue;
            }
#endif
            const bool press = key.action == BOOT_KEY_PRESS;
            if (key.power) {
                Mad2 *m = &run->h.mach.mad2;
                const KeyLine *pwr = emu_keyline(m->model, KK_PWR);
                if (!pwr) continue;
                if (pwr->special)
                    emu_key_special(m, pwr->special, press);
                else
                    boot_trace_matrix_edge(&run->h.mach, pwr->row, pwr->col, press);
            } else {
                boot_trace_matrix_edge(&run->h.mach, key.row, key.col, press);
            }
            if (!press) {
                provenance_out("[keyseq] RELEASE @rtc %llu\n", (unsigned long long)now);
                continue;
            }
            if (key.power)
                provenance_out("[keyseq] PRESS PWR @rtc %llu\n", (unsigned long long)now);
            else
                provenance_out("[keyseq] PRESS (%d,%d) @rtc %llu\n",
                               key.row, key.col, (unsigned long long)now);
            key.action = BOOT_KEY_RELEASE;
            key.cycle = key.release_cycle;
        }
        if (key.cycle < run->key_event_due)
            run->key_event_due = key.cycle;
        run->key_events[pending++] = key;
    }
    run->key_event_count = pending;
}

/* Pace the service tool independently of the live bridge. Wait for RX
 * enable and an empty FIFO before raising FIQ2. A positive minimum gap
 * lets the firmware's RX task drain each byte at wire speed. */
static void boot_trace_mbus_step(BootTraceRun *run)
{
    const BootTraceMbusScript *script = &run->mbus_script;
    const BootTraceMbusFrame *frame = &script->frames[run->mbus_frame];
    MbusState *bus = &run->h.mach.mad2.mbus;
    if (!run->mbus_announced) {
        run->mbus_announced = true;
        provenance_out("[mbus] %zu frame(s), inject steps:", script->count);
        for (size_t i = 0; i < script->count; ++i)
            provenance_out(" [%zu]=%zuB@%ld", i, script->frames[i].length, script->frames[i].step);
        provenance_out(" (RX-enable gated)\n");
    }
    /* Report completion on the poll following the last push. The next
     * frame waits for its own start step and the same wire gap. */
    if (run->mbus_byte == frame->length) {
        provenance_out("[mbus] frame %zu delivered: fw read %llu MBUS bytes total @step %ld\n",
                       run->mbus_frame, (unsigned long long)bus->rx_bytes, run->steps);
        ++run->mbus_frame;
        run->mbus_byte = 0;
        return;
    }
    if (run->steps < frame->step ||
        (script->gap > 0 && run->mbus_last_step >= 0 &&
         run->steps - run->mbus_last_step < script->gap) ||
        !mbus_rx_enabled(bus) || mbus_rx_count(bus))
        return;
    uint8_t byte = frame->bytes[run->mbus_byte];
    if (mbus_rx_push(bus, &run->h.mach.mad2.fiq_pending, byte)) {
        ++run->mbus_byte;
        run->mbus_last_step = run->steps;
        if (script->log)
            provenance_out("[mbus] frame %zu inject [%zu/%zu] 0x%02X @step %ld\n",
                           run->mbus_frame, run->mbus_byte, frame->length, byte, run->steps);
    }
}

/* The 5510 has three independent sockets. Validate the whole selection
 * before changing either board. Other phones keep one analog accessory. */
bool boot_trace_attach_audio(BootTraceRun *run, const char *selection)
{
    Dct3Machine *machine = &run->h.mach;
    if (!strcmp(selection, "none"))
        return machine_attach_audio_accessory(machine, DCT3_ACCESSORY_NONE) &&
               (!run->mu4 || (machine_set_mu4_stereo(machine, false) &&
                              machine_set_mu4_line_in(machine, false)));
    if (!strcmp(selection, "handsfree"))
        return machine_attach_audio_accessory(machine, DCT3_ACCESSORY_HANDSFREE);
    if (!run->mu4)
        return !strcmp(selection, "headset") &&
               machine_attach_audio_accessory(machine, DCT3_ACCESSORY_HEADSET);

    bool mono = false, stereo = false, line = false;
    for (const char *p = selection; ; ) {
        const size_t n = strcspn(p, ",");
        if (!mono && n == 7 && !memcmp(p, "headset", n))
            mono = true;
        else if (!stereo && n == 6 && !memcmp(p, "stereo", n))
            stereo = true;
        else if (!line && n == 7 && !memcmp(p, "line-in", n))
            line = true;
        else
            return false;
        if (!p[n])
            break;
        p += n + 1;
    }
    return machine_attach_audio_accessory(machine, mono ? DCT3_ACCESSORY_HEADSET : DCT3_ACCESSORY_NONE)
        && machine_set_mu4_stereo(machine, stereo)
        && machine_set_mu4_line_in(machine, line);
}

static void boot_trace_pace_uart(BootTraceUartClock *anchor, uint64_t rtc)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    if (!anchor->anchored || rtc < anchor->rtc) {
        *anchor = (BootTraceUartClock){now, rtc, true};
        return;
    }
    const double emu_s = (double)(rtc - anchor->rtc) / GSM_MCU_HZ;
    const double wall_s = (now.tv_sec - anchor->wall.tv_sec) +
                          (now.tv_nsec - anchor->wall.tv_nsec) / 1e9;
    double ahead = emu_s - wall_s;
    if (ahead < -0.5) {
        *anchor = (BootTraceUartClock){now, rtc, true};
    } else if (ahead > .001) {
        if (ahead > .05)
            ahead = .05;
        const struct timespec pause = {0, (long)(ahead * 1e9)};
        nanosleep(&pause, NULL);
    }
}

static inline bool boot_trace_poll_serial(BootTraceRun *run, BootTraceUartClock *pace)
{
    const uint64_t now = run->h.mach.mad2.rtc_mono;
    BootTraceSerial *ports = &run->serial;
    if (now < boot_trace_serial_deadline(ports))
        return true;
    if (ports->fbus && !fbus_bridge_poll(ports->fbus, now)) {
        provenance_err("[fbus-bridge] UART I/O failure or queue overflow\n");
        return false;
    }
    if (ports->irda && !irda_bridge_poll(ports->irda, now)) {
        provenance_err("[irda] SIR I/O failure or queue overflow\n");
        return false;
    }
    ports->next_poll = now + 4096u;
    if (!run->gui_on && run->mbus_fd < 0)
        boot_trace_pace_uart(pace, now);
    return true;
}

static inline bool boot_trace_apply_rf_events(BootTraceRun *run)
{
    if (run->rf_bts_phase_pending &&
        run->h.mach.mad2.rtc_mono >= run->rf_bts_phase_cycle) {
        if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SERVICE_CONFIGURATION) != 0) {
            return false;
        }
        /* A test stimulus at the transmitter. The receiver keeps its
         * local timing and must learn the new offset from the air. */
        CobbaRfState *rf = &run->h.mach.cobba_rf;
        if (!rf->bts_on || !rf->bts.frozen) {
            provenance_err("[rf-bts-phase] no active BTS at the scheduled change\n");
            return false;
        }
        const uint32_t old_phase = rf->bts_phase_qs;
        rf->bts_phase_qs = run->rf_bts_phase_qs;
        run->rf_bts_phase_pending = false;
        provenance_out("[rf-bts-phase] rtc=%llu phase_qs=%u->%u air_qs=%llu->%llu arfcn=%u epoch=%u\n",
            (unsigned long long)run->h.mach.mad2.rtc_mono,
            old_phase, rf->bts_phase_qs,
            (unsigned long long)(rf->bts.clock.qs + old_phase),
            (unsigned long long)(rf->bts.clock.qs + rf->bts_phase_qs),
            (unsigned)rf->bts.cfg.arfcn, (unsigned)rf->bts.epoch);
    }
    while (run->rf_cell_dbm_next < run->rf_cell_dbm_count &&
           run->h.mach.mad2.rtc_mono >= run->rf_cell_dbm_changes[run->rf_cell_dbm_next].cycle) {
        const BootTraceRfCellDbmChange *change =
            &run->rf_cell_dbm_changes[run->rf_cell_dbm_next];
        if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SERVICE_CONFIGURATION) != 0) {
            return false;
        }
        uint64_t actual_cycle = run->h.mach.mad2.rtc_mono;
        CobbaRfOwner owner = cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
        int accepted = cobba_rf_cell_dbm_set(&owner, change->arfcn, change->dbm);
        provenance_out("[rf-cell-dbm] requested_cycle=%llu actual_cycle=%llu arfcn=%u dbm=%d result=%s\n",
                (unsigned long long)change->cycle,
                (unsigned long long)actual_cycle,
                (unsigned)change->arfcn, change->dbm,
                accepted ? "applied" : "rejected-unconfigured-cell");
        if (!accepted) {
            return false;
        }
        ++run->rf_cell_dbm_next;
    }
    return true;
}

#ifdef DCT3_NME3
static void set_handset_service_tap(BootTraceRun *run, bool servicing)
{
    Mad2 *mad2 = &run->h.mach.mad2;
    if (model_has_rte2hj(mad2->model))
        mad2->mbus.handset.service_tap = servicing || run->mbus_fd >= 0;
}
#endif

BootTraceHost boot_trace_start_host(BootTraceRun *run, const BootTraceConfig *cfg)
{
    if (run->mbus_fd >= 0) {
        mbus_bridge_reboot();
    } else if ((cfg->mbusport && *cfg->mbusport) || cfg->mbuspty || cfg->mbusbridge || cfg->mbustnt) {
        int echo = cfg->mbusecho ? atoi(cfg->mbusecho) : 1;
        run->mbus_fd = mbus_bridge_open(cfg->mbusport, echo);
    }
#ifdef DCT3_NME3
    set_handset_service_tap(run, false);
#endif
    return (BootTraceHost){ .commands = run->commands, .mbus_next = run->commands.mbus_period };
}

/* Tray changes use the completed instruction count. The serial port and
 * scheduled radio events use the monotonic 13 MHz hardware clock. */
static bool boot_trace_poll_services(BootTraceRun *run, BootTraceHost *host)
{
    if (run->steps >= run->sim_host.next &&
        (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT) ||
         !sim_host_event(&run->sim_host, &run->h.mach, run->steps)))
        return false;
    if (!boot_trace_poll_serial(run, &host->pace) || !boot_trace_apply_rf_events(run))
        return false;
    if (run->rx_conjugate_pending &&
        run->h.mach.mad2.rtc_mono >= run->rx_conjugate_after_cycle) {
        dsp_domain_materialize(&run->h.mach);
        uint64_t actual_cycle = run->h.mach.mad2.rtc_mono;
        Dsp54RxConjugationRequestStatus result =
            dsp54_diag_rx_conjugation_request(&run->h.mach.mad2,
                    actual_cycle, run->rx_conjugate_after_cycle,
                    run->rx_conjugate_until_cycle);
        run->rx_conjugate_pending = 0;
        provenance_out("[rx-conjugate] requested_cycle=%llu actual_cycle=%llu until_cycle=%llu result=%s status=%d\n",
                (unsigned long long)run->rx_conjugate_after_cycle,
                (unsigned long long)actual_cycle,
                (unsigned long long)run->rx_conjugate_until_cycle,
                rx_conjugation_request_status_name(result), (int)result);
        if (result != DSP54_RX_CONJUGATION_REQUEST_ENABLED &&
            result != DSP54_RX_CONJUGATION_REQUEST_ALREADY_ENABLED) {
            return false;
        }
    }
    return true;
}

static void boot_trace_provision_step(BootTraceRun *run, BootTraceHost *host)
{
    BootTraceHostCommands *cmd = &host->commands;
    if (cmd->provision != BOOT_PROVISION_OFF && run->steps >= cmd->provision_step) {
        BootTraceProvision mode = cmd->provision;
        cmd->provision = BOOT_PROVISION_OFF;
        if (mode == BOOT_PROVISION_INVALID) {
            provenance_out("[idprov] not started: use REPROVISION=verify, 1 or with-ui-reset\n");
            return;
        }
        host->provisioning = true;
        Mad2 *mad2 = &run->h.mach.mad2;
        int started = mode == BOOT_PROVISION_UI_RESET ? identity_provision_with_ui_reset(mad2)
            : identity_provision_run(mad2, mode == BOOT_PROVISION_VERIFY);
#ifdef DCT3_NME3
        set_handset_service_tap(run, started);
#endif
        if (!started)
            provenance_out("[idprov] not started: %s\n", identity_provision_status());
    }
    if (host->provisioning) {
        int state = identity_provision_state();
        if (state == IDPROV_DONE || state == IDPROV_FAILED) {
            host->provisioning = false;
#ifdef DCT3_NME3
            set_handset_service_tap(run, false);
#endif
            provenance_out("[idprov] %s: %s (step %ld, eeprom writes %llu)\n",
                           state == IDPROV_DONE ? "DONE" : "FAILED", identity_provision_status(),
                           run->steps, (unsigned long long)run->h.mach.mad2.flash.eeprom_programs);
        }
    }
}

static void boot_trace_host_commands(BootTraceRun *run, BootTraceHost *host)
{
    BootTraceHostCommands *cmd = &host->commands;
    if (cmd->provision != BOOT_PROVISION_OFF || host->provisioning)
        boot_trace_provision_step(run, host);
    Mad2 *mad2 = &run->h.mach.mad2;
    if (cmd->page_pending && !run->gsm_live_peer_enabled && mad2->rtc_mono >= cmd->page_cycle) {
        bool queued = cmd->page_nonempty && rom4_queue_incoming_page(mad2, machine_active_dsp(&run->h.mach));
        cmd->page_pending = false;
        provenance_out("[gsm] host input %s at cycle %llu (step %ld)\n",
                       queued ? "queued" : "rejected (reference DSP inactive/full)",
                       (unsigned long long)mad2->rtc_mono, run->steps);
    }
    if (run->key_event_count && mad2->rtc_mono >= run->key_event_due)
        boot_trace_keyseq_step(run);
    if (run->mbus_frame < run->mbus_script.count)
        boot_trace_mbus_step(run);

    /* RX enable can close again between serial polls. Feed at each UART
     * transition and batch only the host I/O and wall-clock pacing. */
    if (run->mbus_fd >= 0) {
        mbus_bridge_feed(mad2);
        if (mad2->rtc_mono >= host->mbus_next) {
            uint64_t period = cmd->mbus_period ? cmd->mbus_period : 1u;
            host->mbus_next += (1u + (mad2->rtc_mono - host->mbus_next) / period) * period;
            mbus_bridge_poll(mad2, run->mbus_fd);
            boot_trace_pace_uart(&host->pace, mad2->rtc_mono);
        }
    }
}

bool boot_trace_chain_stopped(BootTraceRun *run)
{
    const ProvenanceTimeline *tl = &run->replay_tl;
    if (gsm_mixed_chain_done(&run->gsm_mixed_chain) && !tl->invalid && tl->n > 0 && tl->i == tl->n)
        run->reason = "mixed chain complete";
    else if (gsm_mixed_chain_failed(&run->gsm_mixed_chain))
        run->reason = "mixed chain failed";
    else
        return false;
    return true;
}

static void boot_trace_checkpoint_child(DCT3Core* c, Dct3Machine* mach,
                                        long max_steps)
{
    struct ARMCore* cpu = &c->cpu;
    for (long step = 0; step < max_steps; ++step) {
        harness_observe_firmware(mach, cpu);
        guest_step_advance(mach, c, NULL, NULL);

        GuestInterrupt event = guest_interrupt_poll(mach, cpu);
        guest_interrupt_enter(mach, cpu, event, NULL, step);
    }
}

/* The completed instruction includes any interrupt entry and snapshot. */
bool boot_trace_checkpoint_complete(BootTraceRun *run)
{
    if (!run->replay_ck.at || run->steps + 1 != run->replay_ck.at)
        return false;
    provenance_checkpoint_run(&run->replay_ck, run->c, &run->h.mach, boot_trace_checkpoint_child);
    run->replay_ck.done = 1;
    run->reason = "REPLAY complete";
    return true;
}

void boot_trace_close_host(BootTraceRun *run)
{
    if (run->mbus_fd >= 0)
        mbus_bridge_close(run->mbus_fd);
    free(run->replay_tl.evts);
}

void boot_trace_arm_inputs(BootTraceRun *run, BootTraceHost *host, const BootTraceConfig *cfg)
{
    /* Re-arm the individual inputs on GUI reboot. KEYSEQ keeps its cursor. */
    host->inputs = run->inputs;
    host->input_due = boot_trace_input_due(&host->inputs);

    /* Only defer a poll when all step-based requests are dormant.
     * The harness observes each instruction independently of this gate. */
    host->replay = run->replay_tl.n > 0 || run->replay_tl.down;
    host->probes =
        host->commands.provision != BOOT_PROVISION_OFF ||
        host->commands.page_pending ||
        run->key_event_count ||
        run->mbus_script.count ||
        (run->power_events.next != UINT64_MAX) ||
        (run->mbus_fd >= 0) ||
        (run->ramdump_path != NULL) ||
        (run->probes.from != 0) ||
        (run->probes.irq2_count != 0) ||
        run->sendlog.enabled ||
        (host->replay && (cfg->sendlog_pc || cfg->sendlog_bytes)) ||
        (host->input_due != UINT64_MAX) ||
        (run->overrides.count > 0) ||
        (run->call.function != 0) ||
        (run->ram_watch.address != 0) ||
        (run->edges != NULL) ||
        run->probes.strings ||
        (run->watch.pc != 0) ||
        (run->events.mask != 0);
}

BootTraceStep boot_trace_poll_frontend(BootTraceRun *run, BootTraceHost *host)
{
    if (!boot_trace_poll_services(run, host))
        return BT_STEP_ERROR;
#ifdef DCT3_SDL
    if (run->gui_on && boot_trace_gui_interrupted(run))
        return BT_STEP_STOP;
#endif
    if (host->probes)
        boot_trace_host_commands(run, host);
#ifdef DCT3_SDL
    if (run->gui_on && boot_trace_gui_due(run)) {
        const BootGuiAction action = boot_trace_gui_present(run);
        if (action == BOOT_GUI_FAILED) return BT_STEP_ERROR;
        if (action == BOOT_GUI_REBOOT) return BT_STEP_REBOOT;
        if (action == BOOT_GUI_QUIT) return BT_STEP_STOP;
    }
#endif
    return BT_STEP_READY;
}

static bool replay_step(BootTraceRun *run)
{
    // A relative event can need its leg anchor before its key edge is due.
    const ProvenanceTimeline *replay = &run->replay_tl;
    uint64_t replay_now = run->h.mach.mad2.rtc_mono;
    if (replay->down ? replay_now >= replay->up_cycle :
        replay->i < replay->n &&
        (replay->evts[replay->i].relative ||
         replay_now >= replay->evts[replay->i].cycle)) {
        ReplayRunnerCtx replay_ctx = {
            .tl = &run->replay_tl,
            .roller_phase = &run->roller_phase,
            .mach = &run->h.mach,
            .steps = run->steps,
            .chain = &run->gsm_mixed_chain,
            .chain_enabled = run->gsm_mixed_chain_enabled,
            .gates = &run->replay_gates,
            .core = run->c,
            .serving_read = boot_registration_serving,
            .serving_expected = boot_registration_expected(),
            .lcd_envelope = gsm_mixed_lcd_envelope_present,
            .lcd_home_menu = gsm_mixed_lcd_home_menu_present,
        };
        const char *tl_stop = replay_runner_step(&replay_ctx);
        if (tl_stop) {
            run->reason = tl_stop;
            return false;
        }
    }
    return true;
}

BootTraceStep boot_trace_dispatch_inputs(BootTraceRun *run, BootTraceHost *host, uint32_t pc)
{
    if (host->probes) {
        BootTraceStep probe = boot_trace_before_input(run, pc);
        if (probe != BT_STEP_READY)
            return probe;
        if (run->h.mach.mad2.rtc_mono >= host->input_due)
            host->input_due = boot_trace_apply_inputs(run, &host->inputs);
    }
    if (!replay_step(run))
        return BT_STEP_STOP;
    if (!host->probes)
        return BT_STEP_READY;
    if (run->h.mach.mad2.rtc_mono >= run->power_events.next)
        boot_power_service(&run->power_events, &run->h.mach);
    if (run->overrides.count)
        boot_trace_apply_pokes(run);
    if (run->call.function) {
        if (boot_trace_fire_call(run, pc))
            return BT_STEP_SKIP;
        if (run->call_count && run->call_count >= run->call.count &&
            run->steps - run->call_fire_step >= run->call.window) {
            run->reason = "CALL window elapsed";
            return BT_STEP_STOP;
        }
    }
    boot_trace_before_step(run, pc);
    return BT_STEP_READY;
}
