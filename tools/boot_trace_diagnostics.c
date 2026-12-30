/* Native instruction probes and optional fault captures. */
#include "boot_trace_diagnostics.h"
#include "dsp/c54x/dsp54_bridge_internal.h"
#include "harness/staged_file.h"
#include "machine/dsp_domain.h"

#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* A bridge policy fault can terminate the process from inside dct3_step(),
 * before the ARM loop reaches its configured RAMDUMP trigger. Keep only the
 * currently executing run eligible for this exit-time fallback; controlled
 * returns clear it before main exits. */
static BootTraceRun *g_active_run_for_fault_dump;

struct BootTraceMemoryAccess {
    uint32_t pc, addr, oldv, newv;
    uint8_t size, wr;
};

struct BootTraceJump {
    uint32_t pc, target, lr;
    uint8_t kind, mode;
};

static long ring_reserve(BootTraceRing *ring)
{
    long index = ring->next;
    if (++ring->next == ring->capacity)
        ring->next = 0;
    if (ring->count < ring->capacity)
        ++ring->count;
    return index;
}

/* Dump in chronological order whether the ring has wrapped or not. */
static long ring_index(const BootTraceRing *ring, long i)
{
    long first = ring->count == ring->capacity ? ring->next : 0;
    return (first + i) % ring->capacity;
}

static void memlog_cb(void *ctx, uint32_t pc, uint32_t addr, int size,
                      uint32_t oldv, uint32_t newv, int is_write)
{
    BootTraceHistory *history = ctx;
    history->memory[ring_reserve(&history->memlog)] = (struct BootTraceMemoryAccess){
        .pc = pc, .addr = addr, .size = (uint8_t)size, .wr = (uint8_t)is_write,
        .oldv = oldv, .newv = newv
    };
}

static void memlog_write(FILE *f, const BootTraceHistory *history)
{
    fprintf(f, "# last %ld memory accesses before dump (oldest -> newest)\n", history->memlog.count);
    const BootTraceRing *ring = &history->memlog;
    for (long i = 0; i < ring->count; ++i) {
        const struct BootTraceMemoryAccess *r = &history->memory[ring_index(ring, i)];
        int w = r->size * 2;
        if (r->wr)
            fprintf(f, "WR%d [%06X] 0x%0*X -> 0x%0*X  pc=%06X\n",
                    r->size, r->addr, w, r->oldv, w, r->newv, r->pc & 0xFFFFFFu);
        else
            fprintf(f, "RD%d [%06X] = 0x%0*X  pc=%06X\n",
                    r->size, r->addr, w, r->newv, r->pc & 0xFFFFFFu);
    }
}

// CFTRACE: short CPU-mode tag for the control-flow / interrupt trace.
static const char* cf_mode_str(uint32_t m) {
    switch (m) {
        case 0x10: return "usr"; case 0x11: return "fiq"; case 0x12: return "irq";
        case 0x13: return "svc"; case 0x17: return "abt"; case 0x1B: return "und";
        case 0x1F: return "sys"; default: return "???";
    }
}

static const char *const branch_names[] = { "", "BL ", "BLX", "BX " };

/* TRACEFROM and IRQ2TRACE both arm the same instruction stream. An IRQ
 * starts with the next instruction. A PC match includes the hit itself. */
static void boot_trace_pc_step(BootTraceRun *run, uint32_t pc)
{
    const BootTracePcProbes *p = &run->probes;
    if (!run->pc_triggered && p->from && pc == p->from && run->steps >= p->after) {
        run->pc_triggered = true;
        run->pc_left = p->count;
        provenance_out("[trc] >>> hit %06X @step %ld\n", pc & 0xFFFFFFu, run->steps);
    }
    if (run->pc_left > 0) {
        provenance_out("[irq2] %06X\n", pc & 0xFFFFFFu);
        --run->pc_left;
    }
}

static void boot_trace_irq2(BootTraceRun *run, uint32_t pc)
{
    const BootTracePcProbes *p = &run->probes;
    if (!p->irq2_count || run->steps < p->irq2_after || run->irq2_seen >= 3)
        return;
    provenance_out("[irq2] >>> IRQ2 raised @step %ld lines=%02X mask=%02X (pc-before=%06X)\n",
                   run->steps, run->h.mach.mad2.ccont.int_lines,
                   run->h.mach.mad2.ccont.int_mask, pc & 0xFFFFFFu);
    run->pc_left = p->irq2_count;
    ++run->irq2_seen;
}

static void boot_trace_edge_step(BootTraceRun *run, uint32_t pc)
{
    const unsigned capacity = run->probes.edge_capacity;
    const uint32_t previous = run->prev_pc;
    if (run->steps < run->probes.edge_first || run->steps > run->probes.edge_last)
        return;
    if (pc - previous == 2 || pc - previous == 4)
        return;
    if (run->edge_count) {
        unsigned last = run->edge_next ? run->edge_next - 1 : capacity - 1;
        if (run->edges[last].from == previous && run->edges[last].to == pc)
            return;
    }
    run->edges[run->edge_next] = (BootTraceEdge){
        .from = previous, .to = pc, .lr = (uint32_t)run->c->cpu.gprs[14]
    };
    if (++run->edge_next == capacity)
        run->edge_next = 0;
    if (run->edge_count < capacity)
        ++run->edge_count;
}

static void boot_trace_show_edges(const BootTraceRun *run)
{
    unsigned capacity = run->probes.edge_capacity;
    unsigned idx = run->edge_count == capacity ? run->edge_next : 0;
    provenance_out("\n=== control-flow edges (last %u) ===\n", run->edge_count);
    for (unsigned i = 0; i < run->edge_count; ++i) {
        const BootTraceEdge *edge = &run->edges[idx];
        provenance_out("  %08X -> %08X   (lr=%08X)\n", edge->from, edge->to, edge->lr);
        if (++idx == capacity)
            idx = 0;
    }
}

/* Only the resolved firmware profile can identify a string routine.
 * Keep a single outstanding call, even if it calls the other variant. */
static void boot_trace_string_step(BootTraceRun *run, uint32_t pc)
{
    BootTraceString *s = &run->string_call;
    const struct ARMCore *cpu = &run->c->cpu;
    if (!s->caller) {
        const FwAddrs *fw = &run->h.mach.mad2.fw;
        if (!pc || (pc != fw->get_string && pc != fw->w_get_string))
            return;
        uint32_t lr = (uint32_t)cpu->gprs[14];
        if (lr & ~1u) {
            s->caller = lr;
            s->input = (uint32_t)cpu->gprs[0];
            s->wide = pc == fw->w_get_string;
        }
        return;
    }
    if (pc != (s->caller & ~1u))
        return;

    const uint8_t *ram = run->c->ram;
    uint32_t result = (uint32_t)cpu->gprs[0];
    uint8_t b0 = ram[s->input & DCT3_RAM_MASK];
    uint8_t b1 = ram[(s->input + 1) & DCT3_RAM_MASK];
    uint8_t b2 = ram[(s->input + 2) & DCT3_RAM_MASK];
    char text[61];
    unsigned n = 0, zeros = 0;
    for (unsigned i = 0; i < 120 && n < sizeof text - 1; ++i) {
        uint8_t ch = ram[(result + i) & DCT3_RAM_MASK];
        if (!ch) {
            if (++zeros == 2)
                break;
            continue;
        }
        zeros = 0;
        text[n++] = ch >= 0x20 && ch < 0x7F ? (char)ch : '.';
    }
    text[n] = 0;
    const char *tag = s->wide ? "w" : " ";
    if (b0 == 0x04 && b1 != 0xFF)
        provenance_out("[getstr%s] id=%04X caller=%06X -> \"%s\"\n", tag,
                       (b1 << 8) | b2, s->caller, text);
    else
        provenance_out("[getstr%s] ascii  caller=%06X -> \"%s\"\n", tag, s->caller, text);
    --run->strings_left;
    s->caller = 0;
}

static bool boot_trace_in_window(const BootTraceWindow *window, long step)
{
    return window->enabled && window->remaining > 0 && step >= window->after &&
           (!window->until || step <= window->until);
}

void boot_trace_interrupt(BootTraceRun *run, BootTraceControlFlow *trace,
                          uint32_t prior_pc, GuestInterrupt event)
{
    bool fiq = event.fiq;
    int line = event.line;
    if (fiq && run->h.io.mbus_left > 0) {
        provenance_out("[mbus] >>> deliver FIQ%d (pending=%02X mask=%02X)\n",
                       line, run->h.mach.mad2.fiq_pending, run->h.mach.mad2.fiq_mask);
        --run->h.io.mbus_left;
    } else if (!fiq && line == 2) {
        boot_trace_irq2(run, prior_pc);
    }
    bool flow = boot_trace_in_window(&trace->flow, run->steps);
    bool fire = boot_trace_in_window(&trace->interrupts, run->steps);
    if (!flow && !fire)
        return;
    const struct ARMCore *cpu = &run->c->cpu;
    const Mad2 *mad = &run->h.mach.mad2;
    uint32_t pc = (uint32_t)cpu->gprs[15] - (cpu->cpsr.t ? 4u : 8u);
    const char *name = fiq ? "FIQ" : "IRQ";
    const char *mode = fiq ? "fiq" : "irq";
    if (flow) {
        provenance_out("[cf] %s%d @%06X m=%s->%s line=%02X @%ld\n",
                       name, line, pc & 0xFFFFFFu, cf_mode_str(cpu->cpsr.priv), mode,
                       fiq ? mad->fiq_pending : mad->irq_pending, run->steps);
        --trace->flow.remaining;
    }
    if (fire) {
        provenance_out("[int] %s%d @%06X %s->%s  fact=%02X fmsk=%02X  "
                       "iact=%02X imsk=%02X  ictrl=%02X f8=%02X @%ld\n",
                       name, line, pc & 0xFFFFFFu, cf_mode_str(cpu->cpsr.priv), mode,
                       mad->fiq_pending, mad->fiq_mask, mad->irq_pending, mad->irq_mask,
                       mad->int_ctrl, mad->fiq8_ctrl, run->steps);
        --trace->interrupts.remaining;
    }
}

typedef struct {
    BootTraceHistory *history;
    BootTraceWindow *flow;
    long step;
    uint32_t pc;
    uint8_t kind, mode, width;
} BootTraceBranch;

static uint16_t boot_trace_halfword(const DCT3Core *core, uint32_t pc)
{
    return (uint16_t)((core->ram[pc & DCT3_RAM_MASK] << 8) |
                      core->ram[(pc + 1) & DCT3_RAM_MASK]);
}

/* CALLLOG can still need the branch after the console trace has closed.
 * Inspect the opcode and mode before the instruction changes either. */
static BootTraceBranch boot_trace_branch_before(BootTraceRun *run, uint32_t pc,
                                               BootTraceWindow *flow)
{
    BootTraceBranch b = { .history = &run->history, .pc = pc, .step = run->steps };
    if (boot_trace_in_window(flow, run->steps))
        b.flow = flow;
    if (!b.flow && !run->history.jumps)
        return b;
    const DCT3Core *core = run->c;
    b.mode = (uint8_t)core->cpu.cpsr.priv;
    uint16_t op = boot_trace_halfword(core, pc);
    if (core->cpu.cpsr.t) {
        b.width = 2;
        if ((op & 0xF800u) == 0xF000u) {
            uint16_t op2 = boot_trace_halfword(core, pc + 2);
            b.width = 4;
            if ((op2 & 0xF800u) == 0xF800u) b.kind = 1;
            else if ((op2 & 0xF800u) == 0xE800u) b.kind = 2;
        } else if ((op & 0xFF80u) == 0x4700u) {
            b.kind = 3;
        }
    } else {
        b.width = 4;
        uint32_t ins = ((uint32_t)op << 16) | boot_trace_halfword(core, pc + 2);
        if ((ins & 0x0F000000u) == 0x0B000000u) b.kind = 1;
        else if ((ins & 0xFE000000u) == 0xFA000000u) b.kind = 2;
        else if ((ins & 0x0FFFFFF0u) == 0x012FFF10u) b.kind = 3;
        else if ((ins & 0x0FFFFFF0u) == 0x012FFF30u) b.kind = 2;
    }
    return b;
}

static void boot_trace_branch_after(const DCT3Core *core, void *context)
{
    const BootTraceBranch *branch = context;
    const uint32_t pc = branch->pc;
    const struct ARMCore *cpu = &core->cpu;
    uint32_t target = (uint32_t)cpu->gprs[15] - (cpu->cpsr.t ? 4u : 8u);
    if (target == pc + branch->width)
        return;
    uint32_t lr = (uint32_t)cpu->gprs[14];
    if (branch->flow) {
        provenance_out("[cf] %s %06X->%06X lr=%06X m=%s @%ld\n",
                       branch_names[branch->kind], pc & 0xFFFFFFu, target & 0xFFFFFFu,
                       lr & 0xFFFFFFu, cf_mode_str(branch->mode), branch->step);
        --branch->flow->remaining;
    }
    if (branch->history->jumps) {
        BootTraceHistory *history = branch->history;
        history->jumps[ring_reserve(&history->calllog)] = (struct BootTraceJump){
            .pc = pc, .target = target, .lr = lr, .kind = branch->kind, .mode = branch->mode
        };
    }
}

void boot_trace_step_traced(BootTraceRun *run, uint32_t pc, BootTraceWindow *flow)
{
    BootTraceBranch branch = boot_trace_branch_before(run, pc, flow);
    guest_step_advance(&run->h.mach, run->c,
                       branch.kind ? boot_trace_branch_after : NULL, &branch);
}

static void callring_write(FILE *f, const BootTraceHistory *history)
{
    fprintf(f, "# last %ld calls/jumps before dump (oldest -> newest)\n", history->calllog.count);
    const BootTraceRing *ring = &history->calllog;
    for (long i = 0; i < ring->count; ++i) {
        const struct BootTraceJump *r = &history->jumps[ring_index(ring, i)];
        fprintf(f, "%s %06X -> %06X  lr=%06X  m=%s\n",
                branch_names[r->kind], r->pc & 0xFFFFFFu, r->target & 0xFFFFFFu,
                r->lr & 0xFFFFFFu, cf_mode_str(r->mode));
    }
}

static bool boot_trace_dump_due(BootTraceRun *run, uint32_t pc)
{
    if (run->steps < run->ramdump_after)
        return false;
    if ((run->ramdump_at >= 0 && run->steps >= run->ramdump_at) ||
        (run->ramdump_pc && pc == run->ramdump_pc))
        return true;
    if (!run->ramdump_watch)
        return false;
    uint8_t value = run->c->ram[run->ramdump_watch & DCT3_RAM_MASK];
    bool changed = value != run->ramdump_watch_pv;
    run->ramdump_watch_pv = value;
    return changed;
}

/* Stage the full RAM image and register seed together. Optional memory
 * and control-flow logs describe the same instruction. Publish RAM last. */
static bool boot_trace_save_dump(BootTraceRun *run, uint32_t pc)
{
    enum { REGS, MEM, CALL, RAM, FILE_COUNT };
    StagedFile files[FILE_COUNT] = {0};
    char paths[RAM][PATH_MAX];
    const char *suffix[RAM] = {
        ".regs", run->history.memlog.count ? ".memlog" : NULL, run->history.calllog.count ? ".calllog" : NULL
    };
    const char *path = run->ramdump_path;
    const char *failed_path = path;
    run->ramdump_done = 1;
    if (!staged_file_begin(&files[RAM], path))
        goto failed;
    for (size_t i = 0; i < RAM; ++i) {
        if (!suffix[i])
            continue;
        int n = snprintf(paths[i], sizeof paths[i], "%s%s", path, suffix[i]);
        if (n < 0 || (size_t)n >= sizeof paths[i]) {
            errno = ENAMETOOLONG;
            goto failed;
        }
        if (!staged_file_begin(&files[i], paths[i])) {
            failed_path = paths[i];
            goto failed;
        }
    }
    if (fwrite(run->c->ram, 1, DCT3_RAM_SIZE, files[RAM].stream) != DCT3_RAM_SIZE)
        goto failed;
    const struct ARMCore *cpu = &run->c->cpu;
    FILE *regs = files[REGS].stream;
    fprintf(regs, "# ramdump regs @ step %ld pc=0x%06X\n", run->steps, pc & 0xFFFFFFu);
    for (int i = 0; i < 16; ++i)
        fprintf(regs, "r%d=0x%08X\n", i, (uint32_t)cpu->gprs[i]);
    fprintf(regs, "cpsr=0x%08X\n", (uint32_t)cpu->cpsr.packed);
    if (files[MEM].stream)
        memlog_write(files[MEM].stream, &run->history);
    if (files[CALL].stream)
        callring_write(files[CALL].stream, &run->history);
    if (staged_file_finish_set(files, FILE_COUNT, true) != 0) {
        provenance_err("[ramdump] cannot finish %s and sidecars: %s\n", path, strerror(errno));
        return false;
    }
    provenance_err("[ramdump] wrote %s (%zu bytes) + .regs @ step %ld pc=0x%06X\n",
                   path, (size_t)DCT3_RAM_SIZE, run->steps, pc & 0xFFFFFFu);
    if (run->history.memlog.count)
        provenance_err("[memlog] wrote %s (%ld records)\n", paths[MEM], run->history.memlog.count);
    if (run->history.calllog.count)
        provenance_err("[calllog] wrote %s (%ld records)\n", paths[CALL], run->history.calllog.count);
    return true;

failed:
    provenance_err("[ramdump] cannot stage %s: %s\n", failed_path, strerror(errno));
    (void)staged_file_finish_set(files, FILE_COUNT, false);
    return false;
}

static void ramdump_on_process_exit(void)
{
    BootTraceRun *run = g_active_run_for_fault_dump;
    struct ARMCore *cpu;
    uint32_t pc;

    if (!run || !run->ramdump_path || run->ramdump_done || !run->c)
        return;

    cpu = &run->c->cpu;
    pc = (uint32_t)cpu->gprs[15] - (cpu->cpsr.t ? 4u : 8u);
    provenance_err("[ramdump] fault-exit fallback: step=%ld rtc_mono=%llu "
                   "reason=process terminated during active ARM run; "
                   "see preceding typed fault record\n",
                   run->steps,
                   (unsigned long long)run->h.mach.mad2.rtc_mono);
    (void)boot_trace_save_dump(run, pc);
}

/* At a send entry r0 holds the message and count, r1-r3 the arguments
 * and LR the caller. Only read a complete prefix from mapped RAM. */
static void boot_trace_sendlog_step(BootTraceRun *run, uint32_t pc)
{
    BootTraceSendLog *log = &run->sendlog;
    /* Report rejected options at the original first diagnostic poll,
     * after a pending dump has had the opportunity to stop the run. */
    if (log->invalid_pc) {
        provenance_err("[send] invalid SENDLOG_PC (expected up to three comma-separated addresses)\n");
        log->invalid_pc = false;
    }
    if (log->invalid_bytes) {
        provenance_err("[send] invalid SENDLOG_BYTES (expected decimal 0..32); byte prefix disabled\n");
        log->invalid_bytes = false;
    }
    if (!log->enabled || log->remaining <= 0 || run->steps < log->after ||
        (pc != log->pc[0] && pc != log->pc[1] && pc != log->pc[2]))
        return;

    --log->remaining;
    const struct ARMCore *cpu = &run->c->cpu;
    char origin[DSP_MDI_TRACE_ORIGIN_MAX];
    mdi_trace_origin_fields(&run->h.mach.mad2,
        run->h.mach.dsp_composition == DSP_COMPOSITION_C54X, origin, sizeof origin);
    char suffix[sizeof " r1bytes=" + 2 * BOOT_TRACE_SENDLOG_MAX_BYTES] = "";
    if (log->bytes) {
        char prefix[2 * BOOT_TRACE_SENDLOG_MAX_BYTES + 1];
        uint32_t addr = (uint32_t)cpu->gprs[1];
        bool available = addr < DCT3_RAM_SIZE && log->bytes <= DCT3_RAM_SIZE - addr;
        if (available) {
            static const char hex[] = "0123456789ABCDEF";
            for (unsigned i = 0; i < log->bytes; ++i) {
                uint8_t byte = run->c->ram[addr + i];
                prefix[2u * i] = hex[byte >> 4];
                prefix[2u * i + 1u] = hex[byte & 0x0Fu];
            }
            prefix[2u * log->bytes] = '\0';
        }
        snprintf(suffix, sizeof suffix, " r1bytes=%s", available ? prefix : "<unavailable>");
    }
    provenance_out("[send] %s r0=%08lX r1=%08lX r2=%08lX r3=%08lX LR=%06lX @%ld %s%s\n",
                   pc == log->pc[0] ? "snd" : (pc == log->pc[1] ? "irq" : "typed"),
                   (unsigned long)cpu->gprs[0], (unsigned long)cpu->gprs[1],
                   (unsigned long)cpu->gprs[2], (unsigned long)cpu->gprs[3],
                   (unsigned long)(cpu->gprs[14] & 0xFFFFFF), run->steps, origin, suffix);
}

/* Run once after the completed ARM step, before interrupt delivery. A
 * quiet grant can defer the DSP clock update until materialization. */
bool boot_trace_fidelity_step(BootTraceRun *run)
{
    Dct3Machine *mach = &run->h.mach;
    dsp_domain_materialize(mach);
    if (mach->mad2.dsp_steps < run->fidelity_step)
        return true;
    run->fidelity_pending = false;
    const DspOps *ops = machine_active_dsp(mach);
    if (mach->dsp_composition != DSP_COMPOSITION_C54X || !ops || !ops->snapshot_size ||
        !ops->snapshot_save || !ops->snapshot_load) {
        provenance_err("[snap] C54x snapshot operations unavailable\n");
        return false;
    }
    if (dsp_domain_sync_reason(mach, DSP_SYNC_SNAPSHOT) != 0)
        return false;

    Dsp54BridgeCtx *ctx = machine_dsp_ctx(&mach->mad2, ops);
    size_t size = ops->snapshot_size(ctx);
    void *buffer = size ? malloc(size) : NULL;
    int saved = buffer ? ops->snapshot_save(ctx, buffer, size) : -1;
    int loaded = -1, compared = -1;
    if (!saved) {
        DspHostServices services = machine_dsp_services(mach);
        loaded = ops->snapshot_load(ctx, buffer, size, &services);
        if (!loaded)
            compared = c54x_snapshot_compare(ctx, buffer, size);
    }
    free(buffer);
    provenance_out("[snap] FIDELITY %s (save=%d load=%d cmp=%d @%llu)\n",
                   compared == 0 ? "PASS" : "FAIL", saved, loaded, compared,
                   (unsigned long long)mach->mad2.dsp_steps);
    return compared == 0;
}

/* Prime the previous bytes even before RAMWATCHFROM. The first eligible
 * change must be attributed to the immediately preceding instruction. */
static void boot_trace_ram_watch_step(BootTraceRun *run)
{
    const BootTraceRamWatch *watch = &run->ram_watch;
    const struct ARMCore *cpu = &run->c->cpu;
    for (unsigned k = 0; k < watch->length; ++k) {
        uint32_t address = watch->address + k;
        uint8_t value = run->c->ram[address & DCT3_RAM_MASK];
        uint8_t previous = run->ram_watch_previous[k];
        if (value == previous)
            continue;
        run->ram_watch_previous[k] = value;
        if (run->steps < watch->after)
            continue;
        provenance_out("[ramw] [%08X] %02X -> %02X  at PC=%08X LR=%08X r0=%08X r4=%08X r5=%08X (step %ld)\n",
                       address, previous, value, run->prev_pc, (uint32_t)cpu->gprs[14],
                       (uint32_t)cpu->gprs[0], (uint32_t)cpu->gprs[4], (uint32_t)cpu->gprs[5], run->steps);
        if (++run->ram_watch_hits == watch->limit)
            break;
    }
}

static void boot_trace_watch_hit(BootTraceRun *run)
{
    const BootTraceWatch *watch = &run->watch;
    const struct ARMCore *cpu = &run->c->cpu;
    uint32_t r0 = (uint32_t)cpu->gprs[0];
    if (watch->filter_r0 && r0 != watch->r0)
        return;
    if (run->watch_tail) {
        BootTraceWatchHit *hit = &run->watch_tail[run->watch_hits++ % watch->tail];
        *hit = (BootTraceWatchHit){
            .lr = (uint32_t)cpu->gprs[14], .r0 = r0,
            .r1 = (uint32_t)cpu->gprs[1], .r2 = (uint32_t)cpu->gprs[2],
            .r5 = (uint32_t)cpu->gprs[5], .r6 = (uint32_t)cpu->gprs[6],
            .step = run->steps
        };
        return;
    }
    if (run->watch_hits >= watch->limit)
        return;
    ++run->watch_hits;
    provenance_out("[watch] %08X  LR=%08X r0=%08X r1=%08X r2=%08X r5=%08X r6=%08X r7=%08X r9=%08X (step %ld)\n",
                   watch->pc, (uint32_t)cpu->gprs[14], r0, (uint32_t)cpu->gprs[1],
                   (uint32_t)cpu->gprs[2], (uint32_t)cpu->gprs[5], (uint32_t)cpu->gprs[6],
                   (uint32_t)cpu->gprs[7], (uint32_t)cpu->gprs[9], run->steps);
    if (watch->buffer) {
        uint32_t address = (uint32_t)cpu->gprs[1];
        provenance_out("        r1buf:");
        for (unsigned k = 0; k < watch->bytes; ++k)
            provenance_out("%02X", run->c->ram[(address + k) & DCT3_RAM_MASK]);
        provenance_out("\n");
    }
    uint32_t sp = (uint32_t)cpu->gprs[13];
    provenance_out("        stack:");
    for (unsigned k = 0; k < 12; ++k) {
        uint32_t word = boot_trace_ram_word(run->c, sp + k * 4);
        if (word - run->prof->mem.flash_base < 0x200000u)
            provenance_out(" %08X", word);
    }
    provenance_out("\n");
}

static void boot_trace_watch_tail(const BootTraceRun *run)
{
    const long capacity = run->watch.tail;
    long total = run->watch_hits < capacity ? run->watch_hits : capacity;
    provenance_out("\n=== WATCHTAIL %08X (last %ld of %ld hits) ===\n",
                   run->watch.pc, total, run->watch_hits);
    for (long i = run->watch_hits - total; i < run->watch_hits; ++i) {
        const BootTraceWatchHit *hit = &run->watch_tail[i % capacity];
        provenance_out("  step %-10ld LR=%08X r0=%08X r1=%08X r2=%08X r5=%08X r6=%08X\n",
                       hit->step, hit->lr, hit->r0, hit->r1, hit->r2, hit->r5, hit->r6);
    }
}

static long ring_capacity(const char *text, long fallback)
{
    long value = text ? atol(text) : 0;
    return value > 0 ? value : fallback;
}

bool boot_trace_diagnostics_configure(BootTraceRun *run, const BootTraceConfig *cfg)
{
    const char *invalid = boot_trace_config_overrides(cfg, &run->overrides);
    if (invalid) {
        provenance_err("[diagnostic] invalid %s\n", invalid);
        return false;
    }
    if (cfg->irqinject)
        provenance_out("IRQINJECT: mask=0x%02X every %ld steps from step %ld\n",
                       run->overrides.irq_mask, run->overrides.irq_period, run->overrides.irq_after);
    run->watch = boot_trace_config_watch(cfg);
    if (run->watch.tail > 0) {
        run->watch_tail = calloc((size_t)run->watch.tail, sizeof *run->watch_tail);
        if (!run->watch_tail) {
            provenance_err("[watch] cannot allocate WATCHTAIL for %ld hits\n", run->watch.tail);
            return false;
        }
    }
    if (cfg->poke)
        provenance_out("POKE: %u byte(s) forced each step\n", run->overrides.count);
    run->probes = boot_trace_config_pc_probes(cfg);
    run->strings_left = run->probes.strings ? run->probes.string_limit : 0;
    if (run->probes.edge_capacity) {
        run->edges = calloc(run->probes.edge_capacity, sizeof *run->edges);
        if (!run->edges) {
            provenance_err("[edges] cannot allocate EDGES for %u entries\n", run->probes.edge_capacity);
            return false;
        }
    }

    if (!boot_trace_config_firmware_call(cfg, &run->call)) {
        provenance_err("[call] invalid CALLR0LIST or CALLFNLIST (up to %d values each)\n",
                       BOOT_TRACE_CALL_LIST_MAX);
        return false;
    }
    run->ram_watch = boot_trace_config_ram_watch(cfg);
    if (run->ram_watch.address) {
        for (unsigned k = 0; k < run->ram_watch.length; ++k)
            run->ram_watch_previous[k] = run->c->ram[(run->ram_watch.address + k) & DCT3_RAM_MASK];
    }

    // RAMDUMP=<path>: snapshot full RAM (for disfw --ram). Trigger by step (RAMDUMPAT),
    // PC hit (RAMDUMPPC), or a byte change at RAMDUMPWATCH — all gated by RAMDUMPAFTER
    // (cycle window). RAMDUMPSTOP=1 ends the run after the dump.
    run->ramdump_path = cfg->ramdump;
    run->ramdump_at = cfg->ramdumpat    ? atol(cfg->ramdumpat) : -1;
    run->ramdump_pc = (uint32_t)strtoul(cfg->ramdumppc    ? cfg->ramdumppc    : "0", NULL, 0);
    run->ramdump_watch = (uint32_t)strtoul(cfg->ramdumpwatch ? cfg->ramdumpwatch : "0", NULL, 0);
    run->ramdump_after = cfg->ramdumpafter ? atol(cfg->ramdumpafter) : 0;
    run->ramdump_stop = cfg->ramdumpstop ? 1 : 0;
    run->ramdump_done = 0;
    run->ramdump_watch_pv = run->ramdump_watch ? run->c->ram[run->ramdump_watch & DCT3_RAM_MASK] : 0;

    BootTraceHistory *history = &run->history;
    if (cfg->memlog) {
        long capacity = ring_capacity(cfg->memlogn, 512);
        history->memlog.capacity = capacity;
        history->memory = calloc((size_t)capacity, sizeof *history->memory);
        if (!history->memory) {
            provenance_err("[ramdump] cannot allocate MEMLOG for %ld entries\n", capacity);
            return false;
        }
        dct3_set_mem_trace(run->c, history, memlog_cb, cfg->memlogrd ? 1 : 0);
    }
    if (cfg->calllog) {
        long capacity = ring_capacity(cfg->calllogn, 256);
        history->calllog.capacity = capacity;
        history->jumps = calloc((size_t)capacity, sizeof *history->jumps);
        if (!history->jumps) {
            provenance_err("[ramdump] cannot allocate CALLLOG for %ld entries\n", capacity);
            return false;
        }
    }
    return true;
}

void boot_trace_set_active_dump(BootTraceRun *run)
{
    static bool registered;
    if (run && run->ramdump_path && !registered) {
        if (atexit(ramdump_on_process_exit) != 0)
            provenance_err("[ramdump] warning: could not register fault-exit fallback\n");
        else
            registered = true;
    }
    g_active_run_for_fault_dump = run;
}

BootTraceStep boot_trace_before_input(BootTraceRun *run, uint32_t pc)
{
    if (run->ramdump_path && !run->ramdump_done && boot_trace_dump_due(run, pc)) {
        if (!boot_trace_save_dump(run, pc)) {
            return BT_STEP_ERROR;
        }
        if (run->ramdump_stop) {
            run->reason = "RAMDUMP done";
            return BT_STEP_STOP;
        }
    }
    if (run->probes.from || run->pc_left > 0)
        boot_trace_pc_step(run, pc);
    if (run->sendlog.enabled || run->sendlog.invalid_pc || run->sendlog.invalid_bytes)
        boot_trace_sendlog_step(run, pc);
    return BT_STEP_READY;
}

void boot_trace_before_step(BootTraceRun *run, uint32_t pc)
{
    if (run->ram_watch.address && run->ram_watch_hits < run->ram_watch.limit)
        boot_trace_ram_watch_step(run);
    if (run->edges)
        boot_trace_edge_step(run, pc);
    // Both probes need the previous instruction, even outside the
    // recording window. Advance it only after both probes have read it.
    if (run->ram_watch.address || run->edges)
        run->prev_pc = pc;
    if (run->strings_left > 0)
        boot_trace_string_step(run, pc);
    if (run->watch.pc && pc == run->watch.pc)
        boot_trace_watch_hit(run);
}

void boot_trace_diagnostics_report(const BootTraceRun *run)
{
    if (run->edges)
        boot_trace_show_edges(run);

    if (run->watch_tail)
        boot_trace_watch_tail(run);
}

void boot_trace_diagnostics_close(BootTraceRun *run)
{
    if (run->history.memory)
        dct3_set_mem_trace(run->c, NULL, NULL, 0);
    free(run->history.memory);
    free(run->history.jumps);
    free(run->edges);
    free(run->watch_tail);
}
