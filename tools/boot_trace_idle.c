/* Native runner deadlines and quiet intervals. The peer decides how
 * far it can wait. The SDL fast path also checks the CPU and device
 * boundaries before advancing a stationary loop. */

#include "boot_trace_idle.h"
#include "boot_trace_frontend.h"
#include "boot_trace_gui.h"
#include "host/guest_step.h"
#include "machine/dsp_domain.h"

/* Earliest boundary that can require frontend work before an instruction.
 * Relative replays inspect their current leg at the ordinary step boundary. */
uint64_t boot_trace_next_frontend_rtc(const BootTraceRun *run, bool replay_armed)
{
    uint64_t next = run->gui_on ? run->gui_next_frame_cyc : UINT64_MAX;
    const uint64_t serial = boot_trace_serial_deadline(&run->serial);
    if (serial < next)
        next = serial;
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
#include <mgba/internal/arm/isa-inlines.h>

enum { BOOT_TRACE_IDLE_BATCH_MAX = 256u };

/* Group only whole turns strictly before the earliest device or host
 * boundary. The domain owns the IRQ check and each original DSP stamp. */
static inline unsigned quiet_turns(BootTraceRun *run, uint32_t raw_stop, unsigned steps,
                                   const uint8_t *stamps, unsigned count)
{
    struct ARMCore *cpu = &run->c->cpu;
    Dct3Machine *mach = &run->h.mach;
    Mad2 *m = &mach->mad2;
    const uint32_t start = (uint32_t)cpu->cycles;
    if (start != m->rtc_last_cyc || raw_stop <= start || m->reset_request ||
        mach->dsp_event_halted || native_d2m_observer_pending(mach))
        return 0;
    unsigned room = (raw_stop - start - 1u) / stamps[count - 1u];
    if (room > steps / count)
        room = steps / count;
    return room ? dsp_domain_wait_quiet_span(mach, !cpu->cpsr.f, !cpu->cpsr.i,
                                              stamps, count, room) : 0;
}

/* No store can occur in these loops. The serving probe observes the
 * same memory on the first stamp as it would on every later one. */
static inline void finish_quiet_turns(BootTraceRun *run, BootTraceRegistration *census,
                                      unsigned steps, unsigned first)
{
    Mad2 *m = &run->h.mach.mad2;
    m->mcu_steps = (uint64_t)run->steps;
    mad2_advance_clock(m, m->rtc_last_cyc + first);
    boot_trace_servewatch(run);
    mad2_advance_clock(m, (uint32_t)run->c->cpu.cycles);
    m->mcu_steps += steps - 1u;
    if (census)
        boot_registration_sample(census, (uint64_t)run->steps + 1u, steps);
    run->steps += steps;
}

/* Finish one instruction when the DSP needs its individual grant.
 * A reset or observation returns to the regular post-tick path before
 * charging the step. An interrupt completes the step and ends the batch. */
static inline bool finish_wait_step(BootTraceRun *run, BootTraceRegistration *census,
                                    bool *continue_after_tick)
{
    Dct3Machine *mach = &run->h.mach;
    struct ARMCore *cpu = &run->c->cpu;
    mach->mad2.mcu_steps = (uint64_t)run->steps;
    mad2_advance_clock(&mach->mad2, (uint32_t)cpu->cycles);
    const bool direct = dsp_domain_wait_issue(mach, !cpu->cpsr.f);
    if (mach->mad2.reset_request || mach->dsp_event_halted ||
        native_d2m_observer_pending(mach)) {
        *continue_after_tick = true;
        return false;
    }

    if (census)
        boot_registration_sample(census, (uint64_t)run->steps + 1u, 1u);
    boot_trace_servewatch(run);
    GuestInterrupt event;
    bool produced_edge = false;
    if (direct) {
        int fiq = -1, irq = -1;
        produced_edge = dsp_domain_wait_poll(mach, &fiq, &irq);
        event = guest_interrupt_select(cpu, fiq, irq);
    } else {
        event = guest_interrupt_poll(mach, cpu);
    }
    const bool interrupted = guest_interrupt_enter(mach, cpu, event, &run->hc, run->steps);
    ++run->steps;
    return !interrupted && !produced_edge;
}

/* Serial bit delays are straight-line NOPs. Keep the next pin access
 * and the instruction reaching any deadline on the ordinary path. */
static WaitBatchOutcome boot_trace_nops(BootTraceRun *run, BootTraceRegistration *census,
                                         unsigned limit, uint32_t raw_stop)
{
    static const uint8_t stamp[] = {2u};
    struct ARMCore *cpu = &run->c->cpu;
    WaitBatchOutcome out = {0};
    while (out.steps < limit && (uint64_t)cpu->cycles + 2u < raw_stop) {
        const unsigned room = limit - out.steps;
        const unsigned n = room >= 2u ? quiet_turns(run, raw_stop, room, stamp, 1u) : 0;
        if (n) {
            dct3_thumb_nop_retire(cpu, n);
            finish_quiet_turns(run, census, n, stamp[0]);
            out.steps += n;
        } else {
            dct3_thumb_nop_retire(cpu, 1u);
            ++out.steps;
            if (!finish_wait_step(run, census, &out.continue_after_tick))
                break;
        }
    }
    return out;
}

/* Keep the admitted stationary loop independent of the outer frontend
 * and its diagnostic/renderer locals. The ordinary tail owns resets. */
static __attribute__((noinline)) WaitBatchOutcome boot_trace_step_idle_wait(
    BootTraceRun *run, BootTraceRegistration *census,
    const Dct3ThumbWait *wait, unsigned step_limit,
    uint32_t raw_stop, uint16_t tail_word)
{
    DCT3Core *batch_core = run->c;
    struct ARMCore *batch_cpu = &batch_core->cpu;
    unsigned applied = 0;
    bool continue_after_tick = false;
    for (; applied < step_limit; ++applied) {
        const uint32_t phase = (uint32_t)batch_cpu->gprs[ARM_PC] - 2u - wait->spin;
        if (phase >= 8u || (phase & 1u) ||
            batch_cpu->prefetch[0] != wait->ops[phase >> 1] ||
            (uint64_t)batch_cpu->cycles + 5u >= raw_stop ||
            (phase == 4u && batch_cpu->cpsr.z))
            break;
        if (phase == 0u && step_limit - applied >= 4u) {
            static const uint8_t stamps[] = {3u, 5u, 7u, 12u};
            const uint8_t gate = batch_core->ram[wait->gate];
            unsigned repeats = gate ? quiet_turns(run, raw_stop, step_limit - applied,
                                                  stamps, 4u) : 0;
            if (repeats) {
                const unsigned steps = repeats * 4u;
                /* LDRB, CMP, untaken BEQ, B return to this same PC. */
                batch_cpu->gprs[wait->value_register] = gate;
                batch_cpu->cpsr.flags = 0;
                batch_cpu->cpsr.c = 1;
                batch_cpu->prefetch[1] = wait->ops[1];
                batch_cpu->cycles += repeats * 12u;
                finish_quiet_turns(run, census, steps, stamps[0]);
                applied += steps - 1u;
                continue;
            }
        }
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
        if (!finish_wait_step(run, census, &continue_after_tick)) {
            ++applied;
            break;
        }
    }

    return (WaitBatchOutcome){applied, continue_after_tick};
}

/* A delay may span individual DSP ticks. Only predecode the whole
 * run in a stable array, outside RAM that another bus master can change.
 * The literal and byte scans need the same unobserved flash bus. */
static bool stable_flash(const DCT3Core *core, const Dct3Machine *mach)
{
    const Mad2 *m = &mach->mad2;
    return core->io_read == mad2_read && core->io_ctx == mach &&
           core->io2_lo == m->model->mem.flash_base &&
           core->io2_hi == core->io2_lo + m->model->mem.flash_size &&
           !m->flash.reset_asserted && !m->flash.busy && !m->flash.pending_kind &&
           !m->flash.suspended && !m->flash.suspended_erase.valid;
}

static bool decode_scan(DCT3Core *core, Dct3Machine *mach, Dct3ThumbScan *scan)
{
    if (dct3_thumb_scan_entry(&core->cpu))
        return dct3_thumb_scan_decode(&core->cpu, scan);
    if (!stable_flash(core, mach))
        return false;
    return dct3_thumb_byte_scan_decode(core, BOOT_TRACE_IDLE_BATCH_MAX / THUMB_BYTE_SCAN_STEPS,
                                       scan);
}

/* A taken scan turn has no side effects outside the CPU. */
static WaitBatchOutcome boot_trace_scan(BootTraceRun *run,
    BootTraceRegistration *census, const Dct3ThumbScan *scan, unsigned limit,
    uint32_t raw_stop)
{
    if (limit > scan->turns * scan->steps)
        limit = scan->turns * scan->steps;
    const unsigned turns = quiet_turns(run, raw_stop, limit, scan->stamps, scan->steps);
    if (!turns)
        return (WaitBatchOutcome){0};
    const unsigned steps = turns * scan->steps;
    dct3_thumb_scan_retire(&run->c->cpu, scan, turns);
    finish_quiet_turns(run, census, steps, scan->stamps[0]);
    return (WaitBatchOutcome){ .steps = steps };
}

/* Static frontend admission excludes hooks that inspect individual
 * instructions. The live peer runs on each original DSP grant, including
 * while setting up or clearing a call. Only the DSP scheduler may combine
 * grants after checking the peer and hardware deadlines. */
__attribute__((noinline)) WaitBatchOutcome boot_trace_idle_wait(
    BootTraceRun *run, BootTraceRegistration *census, unsigned phase,
    uint64_t stop, uint64_t trace_step)
{
    const WaitBatchOutcome no_batch = {0};
    DCT3Core *core = run->c;
    struct ARMCore *cpu = &core->cpu;
    Dct3Machine *mach = &run->h.mach;
    Mad2 *m = &mach->mad2;
    const uint64_t step = (uint64_t)run->steps;
    const unsigned quit_phase = (unsigned)(step & 0xfffu);
    if (step >= trace_step || !quit_phase || gui_stop_requested() ||
        !boot_trace_peer_runs_independently(run) ||
        cpu->executionMode != MODE_THUMB || cpu->cpsr.priv != 0x1fu ||
        cpu->cycles < 0 || cpu->nextEvent <= 0 ||
        (uint32_t)cpu->cycles < m->rtc_last_cyc || step >= run->gui_quit_at ||
        m->reset_request || harness_spin_enabled(&run->hc))
        return no_batch;

    if (cpu->memory.activeRegion != (const uint32_t *)core->ram ||
        cpu->memory.activeMask != DCT3_RAM_MASK ||
        cpu->memory.activeSeqCycles16 != 1 || cpu->memory.activeNonseqCycles16 != 1 ||
        cpu->memory.activeSeqCycles32 != 1 || cpu->memory.activeNonseqCycles32 != 1 ||
        cpu->memory.fetchOverrideRead || m->flash.mode != 0 ||
        (core->mem_trace && core->mem_trace_reads))
        return no_batch;
    Dct3ThumbWait wait;
    Dct3ThumbScan scan;
    unsigned nops = 0;
    uint16_t tail_word = 0;
    uint32_t first, last;
    if (phase < 8u) {
        if (!dct3_thumb_wait_decode(core, phase, &wait))
            return no_batch;
        tail_word = ARMFetch16(cpu, wait.spin + 8u);
        const uint16_t next = phase < 6u ? wait.ops[(phase >> 1) + 1u] : tail_word;
        if (cpu->prefetch[1] != next)
            return no_batch;
        first = wait.spin - 2u;
        last = wait.spin + 4u;
    } else if (dct3_thumb_nop_entry(cpu)) {
        const uint32_t start = (uint32_t)cpu->gprs[ARM_PC] - 2u;
        if (!stable_flash(core, mach) || start < core->io2_lo || start >= core->io2_hi)
            return no_batch;
        const unsigned room = (core->io2_hi - start) / 2u;
        nops = dct3_thumb_nop_count(cpu, room < BOOT_TRACE_IDLE_BATCH_MAX
                                         ? room : BOOT_TRACE_IDLE_BATCH_MAX);
        if (!nops)
            return no_batch;
        first = (uint32_t)cpu->gprs[ARM_PC] - 4u;
        last = first + 2u * (nops - 1u);
    } else {
        if (!decode_scan(core, mach, &scan))
            return no_batch;
        first = scan.start - 2u;
        last = first + 2u * (scan.steps - 1u);
    }
    if (last >= m->model->mem.flash_base + m->model->mem.flash_size)
        return no_batch;

    const uint32_t hook_pc[] = {
        m->fw.reboot_fn, m->fw.assert_log, m->fw.reason_setter, m->fw.malloc_fail,
    };
    for (unsigned i = 0; i < sizeof(hook_pc) / sizeof(hook_pc[0]); ++i) {
        const uint32_t addr = hook_pc[i] & ~1u;
        if (addr >= first && addr <= last)
            return no_batch;
    }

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
    /* trace_step counts instructions before the sampled instruction.
     * Never include the sample in either a full loop or a partial tail. */
    if (step_limit > trace_step - step)
        step_limit = trace_step - step;
    if (step_limit > run->gui_quit_at - step)
        step_limit = run->gui_quit_at - step;
    if (step_limit > 4096u - quit_phase)
        step_limit = 4096u - quit_phase;
    if (step_limit > BOOT_TRACE_IDLE_BATCH_MAX)
        step_limit = BOOT_TRACE_IDLE_BATCH_MAX;
    if (nops)
        return boot_trace_nops(run, census, nops < step_limit ? nops : (unsigned)step_limit,
                               (uint32_t)raw_stop);
    if (phase >= 8u)
        return boot_trace_scan(run, census, &scan, (unsigned)step_limit, (uint32_t)raw_stop);
    return boot_trace_step_idle_wait(run, census, &wait, (unsigned)step_limit,
                                     (uint32_t)raw_stop, tail_word);
}
#endif
