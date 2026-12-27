/* Private frontend scheduling helpers for boot_trace.c. */

/* The 5510 has three independent sockets. Validate the whole selection
 * before changing either board. Other phones keep one analog accessory. */
static bool boot_trace_attach_audio(BootTraceRun *run, const char *selection)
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

/* A headless phone can otherwise outrun a real serial peer. Keep the
 * existing MBUS pacing policy. Graphical FBUS has the GUI's own clock. */
typedef struct {
    struct timespec wall;
    uint64_t rtc;
    bool anchored;
} BootTraceUartClock;

static void boot_trace_pace_uart(BootTraceUartClock *anchor, uint64_t rtc)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    const double emu_s = (double)(rtc - anchor->rtc) / GSM_MCU_HZ;
    const double wall_s = (now.tv_sec - anchor->wall.tv_sec) +
                          (now.tv_nsec - anchor->wall.tv_nsec) / 1e9;
    double ahead = emu_s - wall_s;
    if (!anchor->anchored || ahead < -0.5) {
        *anchor = (BootTraceUartClock){now, rtc, true};
    } else if (ahead > .001) {
        if (ahead > .05)
            ahead = .05;
        const struct timespec pause = {0, (long)(ahead * 1e9)};
        nanosleep(&pause, NULL);
    }
}

static inline bool boot_trace_poll_fbus(BootTraceRun *run, BootTraceUartClock *pace)
{
    const uint64_t now = run->h.mach.mad2.rtc_mono;
    if (!run->fbus || now < run->fbus_poll)
        return true;
    if (!fbus_bridge_poll(run->fbus, now)) {
        provenance_err("[fbus-bridge] UART I/O failure or queue overflow\n");
        return false;
    }
    run->fbus_poll = now + 4096u;
    if (!run->gui_on && run->mbus_fd < 0)
        boot_trace_pace_uart(pace, now);
    return true;
}

static inline bool boot_trace_monitor_attach_pending(const BootTraceRun *run)
{
    return !g_gui_cosim.attached &&
        ((run->gui_on && g_gui_cosim.monitor_enabled) ||
         cosim_console_preclock_direct_count_enabled(&g_gui_cosim) ||
         cosim_console_producer_observation_enabled(&g_gui_cosim));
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

static inline void boot_trace_servewatch(BootTraceRun *run)
{
    /* Keep the last sample through frontend phase changes and GUI reboot. */
    static int previous = -1;
    if (!g_mmi_serving_addr)
        return;
    uint8_t serving = gsm_p1_serving_state(run->c);
    if (serving != previous) {
        if (previous >= 0)
            provenance_servewatch_transition((uint8_t)previous, serving,
                run->steps, (unsigned long long)run->h.mach.mad2.rtc_mono,
                gsm_mo_call_p1_state_name(&run->gsm_mo), run->gsm_mo_cycle,
                run->gsm_p1.call.stage, run->gsm_p1_cycle);
        previous = serving;
    }
}

static bool boot_trace_peer_quiet_through(void *opaque, uint64_t through)
{
    const BootTraceRun *run = opaque;
    if (!run->quiet_peer || !run->gsm_live_peer_enabled ||
        !run->gsm_live_peer_initialized || run->mixed_mo_sms_domain_owned ||
        run->mt_sms_domain_owned || run->h.mach.native_d2m.poll_enabled ||
        !boot_trace_peer_inputs_quiet(opaque, through))
        return false;
    const GsmLivePeerScript *script = &run->gsm_live_peer_script;
    if (script->next < script->count && script->actions[script->next].cycle <= through)
        return false;
    const CobbaRfState *rf = &run->h.mach.cobba_rf;
    const int p1 = cobba_rf_p1_has_work(&rf->bts, &rf->radio);
    if (boot_trace_peer_call_quiet(run, rf, p1, through))
        return true;
#ifndef DCT3_RELEASE
    if (run->link_worker_up)
        return false;
#endif
    const GsmLivePeer *lp = &run->gsm_live_peer;
    if (run->gsm_mixed_chain_enabled || run->csd_generation || p1 || rf->bts.tch_fs_ul.count)
        return false;
    if (lp->state == GSM_LIVE_PEER_MO_CALL)
        return gsm_live_peer_mo_poll_quiet(lp, through);
    if (boot_trace_sms_active(lp))
        return gsm_live_peer_sms_poll_quiet(lp, through);
    return lp->state == GSM_LIVE_PEER_READY && lp->audio_bound && !lp->audio_connected &&
        lp->audio_bound_mode == (uint8_t)gsm_live_peer_effective_audio_mode(lp) &&
        !lp->link_was_in_call && !lp->link_notify_mask && !lp->link_mt_adapter_wanted &&
        !lp->link_mt_release_wanted && !lp->link_mt_busy_out_wanted && !lp->link_terminal_count &&
        !lp->sms_link.mt.active && !lp->sms_link.mo.routed && !lp->sms_link.terminal_count &&
        (!rf->radio.rx_assignment.valid || gsm_live_peer_waiting_for_sabm(lp));
}

#ifdef DCT3_SDL
/* GUI status/monitor rings are frontend-owned views of the domain, not
 * concurrent queues. Park once per presentation boundary before attaching,
 * collecting, rendering or applying panel mutations. No work is issued
 * again until the GUI returns to the machine loop. */
static int boot_trace_gui_boundary(BootTraceRun *run)
{
#ifndef DCT3_RELEASE
    gui_link_status_update(run->link_worker_up ? &run->link_worker : NULL, g_boot_trace_config.gsm_link);
#endif
    return cosim_console_present(&g_gui_cosim, &run->h.mach);
}

#endif

/* Earliest boundary that can require frontend work before an instruction.
 * Relative replays inspect their current leg at the ordinary step boundary. */
static uint64_t boot_trace_next_frontend_rtc(const BootTraceRun *run, bool replay_armed)
{
    uint64_t next = run->gui_on ? run->gui_next_frame_cyc : UINT64_MAX;
    if (run->fbus && run->fbus_poll < next)
        next = run->fbus_poll;
    if (run->rf_bts_phase_pending && run->rf_bts_phase_cycle < next)
        next = run->rf_bts_phase_cycle;
    if (run->rf_cell_dbm_next < run->rf_cell_dbm_count &&
        run->rf_cell_dbm_changes[run->rf_cell_dbm_next].cycle < next)
        next = run->rf_cell_dbm_changes[run->rf_cell_dbm_next].cycle;
    if (run->rx_conjugate_pending && run->rx_conjugate_after_cycle < next)
        next = run->rx_conjugate_after_cycle;
    if (replay_armed) {
        const ProvenanceTimeline *timeline = &run->replay_tl;
        uint64_t replay_next = UINT64_MAX;
        if (timeline->down) {
            replay_next = timeline->up_cycle;
        } else if (timeline->i < timeline->n) {
            if (timeline->evts[timeline->i].relative)
                return 0;
            replay_next = timeline->evts[timeline->i].cycle;
        }
        if (replay_next < next)
            next = replay_next;
    }
    return next;
}

#if DCT3_HAS_C54X && defined(DCT3_SDL) && !defined(DCT3_RELEASE)

enum { BOOT_TRACE_IDLE_BATCH_MAX = 256u };

typedef struct {
    unsigned steps;
    bool continue_after_tick;
} WaitBatchOutcome;

/* Keep the admitted stationary loop independent of the outer frontend
 * and its diagnostic/renderer locals. The ordinary tail owns resets. */
static __attribute__((noinline)) WaitBatchOutcome boot_trace_step_idle_wait(
    BootTraceRun *run, const Dct3ThumbWait *wait, unsigned step_limit,
    uint32_t raw_stop, uint16_t tail_word)
{
    DCT3Core *batch_core = run->c;
    struct ARMCore *batch_cpu = &batch_core->cpu;
    const uint32_t spin_pc = wait->spin - 2u; /* PC convention of harness_classify. */
    const unsigned first_phase = (uint32_t)batch_cpu->gprs[ARM_PC] - 2u - wait->spin;
    Dct3Machine *batch_mach = &run->h.mach;
    Mad2 *batch_mad2 = &batch_mach->mad2;
    unsigned applied = 0;
    bool interrupted = false;
    bool continue_after_tick = false;
    for (; applied < step_limit; ++applied) {
        const uint32_t phase = (uint32_t)batch_cpu->gprs[ARM_PC] - 2u - wait->spin;
        if (phase >= 8u || (phase & 1u) ||
            batch_cpu->prefetch[0] != wait->ops[phase >> 1] ||
            (uint64_t)batch_cpu->cycles + 5u >= raw_stop ||
            (phase == 4u && batch_cpu->cpsr.z))
            break;
        if (phase == 0u && step_limit - applied >= 4u &&
            (uint32_t)batch_cpu->cycles == batch_mad2->rtc_last_cyc &&
            (uint64_t)batch_cpu->cycles + 12u < raw_stop &&
            !batch_mad2->reset_request && !batch_mach->dsp_event_halted &&
            !native_d2m_observer_pending(batch_mach)) {
            static const uint8_t stamps[] = {3u, 5u, 7u, 12u};
            const uint8_t gate = batch_core->ram[wait->gate];
            unsigned limit = (raw_stop - (uint32_t)batch_cpu->cycles - 1u) / 12u;
            if (limit > (step_limit - applied) / 4u)
                limit = (step_limit - applied) / 4u;
            unsigned repeats = gate ? dsp_domain_wait_quiet_span(batch_mach,
                    !batch_cpu->cpsr.f, !batch_cpu->cpsr.i, stamps, 4u, limit) : 0;
            if (repeats) {
                const unsigned steps = repeats * 4u;
                /* LDRB, CMP, untaken BEQ, B return to this same PC.
                 * Preserve the serving probe at its first original stamp. */
                batch_mad2->mcu_steps = (uint64_t)run->steps;
                mad2_advance_clock(batch_mad2, (uint32_t)batch_cpu->cycles + 3u);
                boot_trace_servewatch(run);
                batch_cpu->gprs[wait->value_register] = gate;
                batch_cpu->cpsr.flags = 0;
                batch_cpu->cpsr.c = 1;
                batch_cpu->prefetch[1] = wait->ops[1];
                batch_cpu->cycles += repeats * 12u;
                mad2_advance_clock(batch_mad2, (uint32_t)batch_cpu->cycles);
                batch_mad2->mcu_steps += steps - 1u;
                run->steps += steps;
                applied += steps - 1u;
                continue;
            }
        }
        batch_mad2->mcu_steps = (uint64_t)run->steps;
        const unsigned target = ((phase >> 1) + 1u) & 3u;
        static const uint8_t cycles_by_phase[] = {3u, 2u, 2u, 5u};
        const unsigned clocks = cycles_by_phase[phase >> 1];
        batch_cpu->gprs[ARM_PC] = wait->spin + 2u + 2u * target;
        batch_cpu->prefetch[0] = wait->ops[target];
        batch_cpu->prefetch[1] = target < 3u ? wait->ops[target + 1u] : tail_word;
        if (phase == 0u) {
            batch_cpu->gprs[wait->value_register] = batch_core->ram[wait->gate];
        } else if (phase == 2u) {
            const int32_t value = batch_cpu->gprs[wait->value_register];
            batch_cpu->cpsr.flags = 0;
            batch_cpu->cpsr.n = ARM_SIGN(value);
            batch_cpu->cpsr.z = value == 0;
            batch_cpu->cpsr.c = ARM_BORROW_FROM(value, 0, value);
            batch_cpu->cpsr.v = ARM_V_SUBTRACTION(value, 0, value);
        }
        batch_cpu->cycles += clocks;
        mad2_advance_clock(batch_mad2, (uint32_t)batch_cpu->cycles);
        const bool direct = dsp_domain_wait_issue(batch_mach, !batch_cpu->cpsr.f);
        if (batch_mad2->reset_request || batch_mach->dsp_event_halted ||
            native_d2m_observer_pending(batch_mach)) {
            continue_after_tick = true;
            ++applied;
            break;
        }

        boot_trace_servewatch(run);
        int fiq = -1, irq = -1;
        bool produced_edge = false;
        if (direct) {
            produced_edge = dsp_domain_wait_poll(batch_mach, &fiq, &irq);
        } else {
            dsp_domain_preempt_poll(batch_mach, !batch_cpu->cpsr.f, !batch_cpu->cpsr.i,
                                    &fiq, &irq);
        }
        if (!batch_cpu->cpsr.f && fiq >= 0) {
            ARMRaiseFIQ(batch_cpu);
            batch_mad2->fiqs_raised++;
            telemetry_event_irq(batch_mad2, fiq, 1, run->steps);
            interrupted = true;
        } else if (!batch_cpu->cpsr.i && irq >= 0) {
            ARMRaiseIRQ(batch_cpu);
            batch_mad2->irqs_raised++;
            telemetry_event_irq(batch_mad2, irq, 0, run->steps);
            interrupted = true;
        }
        ++run->steps;
        if (interrupted || produced_edge) {
            ++applied;
            break;
        }
    }

    /* Admission reserves the full batch below the spin limit. Recreate
     * its final run in one block, including a loop crossing a block edge. */
    if (interrupted) {
        run->hc.spin_count = 0;
        run->hc.spin_anchor = UINT32_MAX;
    } else if (applied) {
        const unsigned last_phase = (first_phase + 2u * (applied - 1u)) & 7u;
        const uint32_t block = (spin_pc + last_phase) & ~63u;
        unsigned streak = applied;
        if ((spin_pc >> 6) != ((spin_pc + 6u) >> 6)) {
            streak = 1;
            while (streak < applied &&
                   ((spin_pc + ((last_phase - 2u * streak) & 7u)) & ~63u) == block)
                ++streak;
        }
        if (streak == applied && run->hc.spin_anchor == block)
            run->hc.spin_count += applied;
        else
            run->hc.spin_count = streak - 1u;
        run->hc.spin_anchor = block;
    }
    return (WaitBatchOutcome){applied, continue_after_tick};
}

/* Static frontend admission excludes hooks that inspect individual
 * instructions. The live peer runs on each original DSP grant, including
 * while setting up or clearing a call. Only the DSP scheduler may combine
 * grants after checking the peer and hardware deadlines. */
static __attribute__((noinline)) WaitBatchOutcome boot_trace_idle_wait(
    BootTraceRun *run, unsigned phase, uint64_t stop)
{
    const WaitBatchOutcome no_batch = {0};
    DCT3Core *core = run->c;
    struct ARMCore *cpu = &core->cpu;
    Dct3Machine *mach = &run->h.mach;
    Mad2 *m = &mach->mad2;
    const uint64_t step = (uint64_t)run->steps;
    const unsigned quit_phase = (unsigned)(step & 0xfffu);
    if (!quit_phase ||
        !run->gsm_live_peer_enabled || !run->gsm_live_peer_initialized ||
        !run->gsm_live_peer_domain_owned ||
        (g_pcmin_any_source_active && !run->pcm_input_domain_owned) ||
        gui_stop_requested() || boot_trace_monitor_attach_pending(run) ||
        g_gui_cosim.protocol_action_count || native_d2m_observer_pending(mach) ||
        cpu->executionMode != MODE_THUMB || cpu->cpsr.priv != 0x1fu ||
        cpu->cycles < 0 || cpu->nextEvent <= 0 ||
        (uint32_t)cpu->cycles < m->rtc_last_cyc || step >= run->gui_quit_at ||
        m->wdt.tripped || run->hc.spin_limit < BOOT_TRACE_IDLE_BATCH_MAX ||
        run->hc.spin_count > run->hc.spin_limit - BOOT_TRACE_IDLE_BATCH_MAX)
        return no_batch;

    if (cpu->memory.activeRegion != (const uint32_t *)core->ram ||
        cpu->memory.activeMask != DCT3_RAM_MASK ||
        cpu->memory.activeSeqCycles16 != 1 || cpu->memory.activeNonseqCycles16 != 1 ||
        cpu->memory.activeSeqCycles32 != 1 || cpu->memory.activeNonseqCycles32 != 1 ||
        cpu->memory.fetchOverrideRead || m->flash.mode != 0 ||
        (core->mem_trace && core->mem_trace_reads))
        return no_batch;
    Dct3ThumbWait wait;
    if (!dct3_thumb_wait_decode(core, phase, &wait) ||
        wait.spin + 4u >= m->model->mem.flash_base + m->model->mem.flash_size)
        return no_batch;

    const uint32_t hook_pc[] = {
        m->fw.reboot_fn, m->fw.assert_log, m->fw.reason_setter, m->fw.malloc_fail,
    };
    for (unsigned i = 0; i < sizeof(hook_pc) / sizeof(hook_pc[0]); ++i) {
        const uint32_t addr = hook_pc[i] & ~1u;
        if (addr >= wait.spin - 2u && addr <= wait.spin + 4u)
            return no_batch;
    }

    const uint16_t tail_word = ARMFetch16(cpu, wait.spin + 8u);
    const uint16_t next_word = phase < 6u ? wait.ops[(phase >> 1) + 1u] : tail_word;
    if (cpu->prefetch[1] != next_word)
        return no_batch;

    const uint64_t device_stop = machine_wait_deadline(mach);
    if (stop > device_stop)
        stop = device_stop;
    if (stop <= m->rtc_mono)
        return no_batch;
    uint64_t raw_stop = (uint32_t)cpu->nextEvent;
    const uint64_t rtc_room = stop - m->rtc_mono;
    if (raw_stop > m->rtc_last_cyc && rtc_room < raw_stop - m->rtc_last_cyc)
        raw_stop = m->rtc_last_cyc + rtc_room;

    uint64_t step_limit = (uint64_t)run->budget - step;
    if (step_limit > run->gui_quit_at - step)
        step_limit = run->gui_quit_at - step;
    if (step_limit > 4096u - quit_phase)
        step_limit = 4096u - quit_phase;
    if (step_limit > BOOT_TRACE_IDLE_BATCH_MAX)
        step_limit = BOOT_TRACE_IDLE_BATCH_MAX;
    return boot_trace_step_idle_wait(run, &wait, (unsigned)step_limit,
                                     (uint32_t)raw_stop, tail_word);
}
#endif
