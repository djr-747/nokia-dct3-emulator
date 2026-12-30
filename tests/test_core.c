// DCT3 core — Phase 1 validation harness (native, gcc).
//
// Each test loads a hand-encoded ARM/Thumb program into the flat RAM, runs it,
// and checks register/memory results. Opcodes are hand-encoded; each is
// cross-checked by mGBA's own disassembler (printed via dump_arm) — the decoder
// and executor share emitter-arm.h, so a correct disassembly implies the
// executor sees the intended instruction.

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "harness/arm_boot_image.h"

#include "core/dct3_core.h"
#include "core/dct3_clock.h"
#include <mgba/internal/arm/decoder.h>

static int g_pass, g_fail;

static void check_eq_(const char* desc, uint32_t got, uint32_t want) {
    if (got == want) { g_pass++; }
    else { g_fail++; printf("  FAIL %-24s got=0x%08X want=0x%08X\n", desc, got, want); }
}
#define CHECK_EQ(desc, got, want) check_eq_(desc, (uint32_t)(got), (uint32_t)(want))
#define CHECK(desc, cond) do { if (cond) { g_pass++; } else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

static void load_arm(DCT3Core* core, const uint32_t* prog, int n, uint32_t base) {
    for (int i = 0; i < n; ++i) dct3_write32(core, base + (uint32_t)i * 4, prog[i]);
}

// Disassemble a block so hand-encoded opcodes can be eyeballed against intent.
static void dump_arm(DCT3Core* core, const uint32_t* prog, int n, uint32_t base) {
    struct ARMInstructionInfo info;
    char buf[80];
    for (int i = 0; i < n; ++i) {
        ARMDecodeARM(prog[i], &info);
        // ARMDisassemble wants the executing PC (instruction + 8 in ARM state)
        // so branch targets resolve correctly.
        ARMDisassemble(&info, &core->cpu, NULL, base + (uint32_t)i * 4 + 8, buf, sizeof buf);
        printf("    %08X: %08X  %s\n", base + (uint32_t)i * 4, prog[i], buf);
    }
}

// --- ALU: mov / add / orr / sub / shifted move -------------------------------
static void test_alu(void) {
    printf("[alu] mov/add/orr/sub/lsl\n");
    static const uint32_t prog[] = {
        0xE3A00005, // mov  r0, #5
        0xE2801003, // add  r1, r0, #3
        0xE3A02010, // mov  r2, #0x10
        0xE3823001, // orr  r3, r2, #1
        0xE0414000, // sub  r4, r1, r0
        0xE1A05200, // mov  r5, r0, lsl #4
        0xEAFFFFFE, // b    .
    };
    DCT3Core* c = dct3_core_create();
    load_arm(c, prog, 7, 0);
    dct3_core_reset(c);
    dump_arm(c, prog, 7, 0);
    dct3_run(c, 6);
    CHECK_EQ("r0", dct3_reg(c, 0), 5);
    CHECK_EQ("r1", dct3_reg(c, 1), 8);
    CHECK_EQ("r2", dct3_reg(c, 2), 0x10);
    CHECK_EQ("r3", dct3_reg(c, 3), 0x11);
    CHECK_EQ("r4", dct3_reg(c, 4), 3);
    CHECK_EQ("r5", dct3_reg(c, 5), 0x50);
    dct3_core_destroy(c);
}

// --- Single data transfer: ldr / str / ldrb / strb ---------------------------
static void test_ldrstr(void) {
    printf("[mem] ldr/str/ldrb/strb\n");
    static const uint32_t prog[] = {
        0xE3A00C02, // mov   r0, #0x200
        0xE3A010AB, // mov   r1, #0xAB
        0xE5801000, // str   r1, [r0]
        0xE5902000, // ldr   r2, [r0]
        0xE3A03012, // mov   r3, #0x12
        0xE5C03004, // strb  r3, [r0, #4]
        0xE5D04004, // ldrb  r4, [r0, #4]
        0xE5905004, // ldr   r5, [r0, #4]
        0xEAFFFFFE, // b     .
    };
    DCT3Core* c = dct3_core_create();
    load_arm(c, prog, 9, 0);
    dct3_core_reset(c);
    dump_arm(c, prog, 9, 0);
    dct3_run(c, 8);
    CHECK_EQ("r2 (ldr)", dct3_reg(c, 2), 0xAB);
    CHECK_EQ("r4 (ldrb)", dct3_reg(c, 4), 0x12);
    // BE-32: a byte stored at address A is the most-significant byte of the
    // word at A, so reading the word back gives 0x12 in the top lane.
    CHECK_EQ("r5 (BE byte lane)", dct3_reg(c, 5), 0x12000000);
    CHECK_EQ("mem[0x200]", dct3_read32(c, 0x200), 0xAB);
    dct3_core_destroy(c);
}

// --- Block transfer: stmia / ldmia with writeback ----------------------------
static void test_ldmstm(void) {
    printf("[lsm] stmia/ldmia + writeback\n");
    static const uint32_t prog[] = {
        0xE3A00011, // mov   r0, #0x11
        0xE3A01022, // mov   r1, #0x22
        0xE3A02033, // mov   r2, #0x33
        0xE3A03044, // mov   r3, #0x44
        0xE3A0DC04, // mov   r13, #0x400
        0xE8AD000F, // stmia r13!, {r0-r3}
        0xE24D6010, // sub   r6, r13, #16
        0xE8B60780, // ldmia r6!, {r7-r10}
        0xEAFFFFFE, // b     .
    };
    DCT3Core* c = dct3_core_create();
    load_arm(c, prog, 9, 0);
    dct3_core_reset(c);
    dump_arm(c, prog, 9, 0);
    dct3_run(c, 8);
    CHECK_EQ("mem[0x400]", dct3_read32(c, 0x400), 0x11);
    CHECK_EQ("mem[0x404]", dct3_read32(c, 0x404), 0x22);
    CHECK_EQ("mem[0x408]", dct3_read32(c, 0x408), 0x33);
    CHECK_EQ("mem[0x40C]", dct3_read32(c, 0x40C), 0x44);
    CHECK_EQ("r13 writeback", dct3_reg(c, 13), 0x410);
    CHECK_EQ("r7", dct3_reg(c, 7), 0x11);
    CHECK_EQ("r8", dct3_reg(c, 8), 0x22);
    CHECK_EQ("r9", dct3_reg(c, 9), 0x33);
    CHECK_EQ("r10", dct3_reg(c, 10), 0x44);
    CHECK_EQ("r6 writeback", dct3_reg(c, 6), 0x410);
    dct3_core_destroy(c);
}

typedef struct {
    unsigned writes, reads;
    uint32_t addr, before, after;
    int size;
} TraceProbe;

static void record_transfer(void* ctx, uint32_t pc, uint32_t addr, int size,
                            uint32_t before, uint32_t after, int write) {
    TraceProbe* p = ctx;
    (void)pc;
    if (write) p->writes++;
    else p->reads++;
    p->addr = addr;
    p->before = before;
    p->after = after;
    p->size = size;
}

static void test_memory_dispatch(void) {
    printf("[memory] bind observers between instructions\n");
    DCT3Core* c = dct3_core_create();
    struct ARMCore* cpu = &c->cpu;
    struct ARMMemory* m = &cpu->memory;
    const struct ARMMemory plain = *m;
    TraceProbe p = {0};
    int cycles = 0;

    dct3_set_mem_trace(c, &p, record_transfer, 0);
    CHECK("stores only keep plain loads", m->load8 == plain.load8 &&
          m->load16 == plain.load16 && m->load32 == plain.load32 &&
          m->loadMultiple == plain.loadMultiple);
    CHECK("all stores observed", m->store8 != plain.store8 &&
          m->store16 != plain.store16 && m->store32 != plain.store32 &&
          m->storeMultiple != plain.storeMultiple);
    dct3_write32(c, 0x400, 0x12345678);
    m->store8(cpu, 0x401, -1, &cycles);
    CHECK("byte write", p.size == 1 && p.before == 0x34 && p.after == 0xff);
    m->store16(cpu, 0x402, -2, &cycles);
    CHECK("halfword write", p.size == 2 && p.before == 0x5678 && p.after == 0xfffe);
    m->store32(cpu, 0x400, 0x11223344, &cycles);
    CHECK("word write", p.size == 4 && p.before == 0x12fffffe && p.after == 0x11223344);
    CHECK_EQ("plain readback", m->load32(cpu, 0x400, &cycles), 0x11223344);
    CHECK("only three guest writes", p.reads == 0 && p.writes == 3);

    dct3_set_mem_trace(c, &p, record_transfer, 1);
    dct3_core_reset(c);
    CHECK("all reads remain observed across reset", m->load8 != plain.load8 &&
          m->load16 != plain.load16 && m->load32 != plain.load32 &&
          m->loadMultiple != plain.loadMultiple);
    CHECK_EQ("byte read", m->load8(cpu, 0x401, NULL), 0x22);
    CHECK("byte delivered", p.size == 1 && p.after == 0x22);
    CHECK_EQ("halfword read", m->load16(cpu, 0x402, NULL), 0x3344);
    CHECK("halfword delivered", p.size == 2 && p.after == 0x3344);
    CHECK_EQ("unaligned read", m->load32(cpu, 0x401, NULL), 0x44112233);
    CHECK("rotated word delivered", p.reads == 3 && p.addr == 0x401 &&
          p.size == 4 && p.before == 0x44112233 && p.after == p.before);
    cpu->gprs[0] = 0x23456789;
    cpu->gprs[2] = 0x55667788;
    CHECK_EQ("STM writeback", m->storeMultiple(cpu, 0x408, 5, LSM_DB, &cycles), 0x400);
    CHECK("one event per word", p.writes == 5 && p.addr == 0x404 &&
          p.before == 0 && p.after == 0x55667788 && p.size == 4);
    CHECK_EQ("STM data", dct3_read32(c, 0x400), 0x23456789);

    dct3_set_mem_trace(c, NULL, NULL, 1);
    CHECK("detach restores all handlers", m->load8 == plain.load8 &&
          m->load16 == plain.load16 && m->load32 == plain.load32 &&
          m->loadMultiple == plain.loadMultiple && m->store8 == plain.store8 &&
          m->store16 == plain.store16 && m->store32 == plain.store32 &&
          m->storeMultiple == plain.storeMultiple);
    m->storeMultiple(cpu, 0x410, 5, LSM_DB, &cycles);
    CHECK_EQ("plain read after detach", m->load32(cpu, 0x40c, NULL), 0x55667788);
    CHECK("no stale subscription", p.reads == 3 && p.writes == 5);
    dct3_core_destroy(c);
}

typedef struct LdmIoProbe {
    unsigned io_count, trace_count;
    uint32_t io_addr[3], io_pc[3], io_raw[3];
    uint32_t trace_addr[3], trace_pc[3], trace_value[3];
} LdmIoProbe;

static uint32_t ldm_io_read(void* opaque, uint32_t pc, uint32_t addr,
                            int size, uint32_t raw) {
    LdmIoProbe* p = opaque;
    unsigned i = p->io_count++;
    CHECK_EQ("LDM device width", size, 4);
    CHECK("bounded device probe", i < 3);
    if (i < 3) {
        p->io_addr[i] = addr;
        p->io_pc[i] = pc;
        p->io_raw[i] = raw;
    }
    return raw ^ 0xA55A0000u;
}

static void ldm_read_trace(void* opaque, uint32_t pc, uint32_t addr,
                            int size, uint32_t oldv, uint32_t value,
                            int is_write) {
    LdmIoProbe* p = opaque;
    unsigned i = p->trace_count++;
    CHECK_EQ("LDM trace is read", is_write, 0);
    CHECK_EQ("LDM trace width", size, 4);
    CHECK_EQ("LDM trace old == delivered", oldv, value);
    CHECK("bounded read probe", i < 3);
    if (i < 3) {
        p->trace_addr[i] = addr;
        p->trace_pc[i] = pc;
        p->trace_value[i] = value;
    }
}

static void test_ldm_io(void) {
    printf("[lsm-io] all block modes, mixed RAM/device ranges, read tracing\n");
    static const struct { uint32_t opcode, base, writeback; } cases[] = {
        {0xE8B0001A, 0x400, 0x40C}, // ldmia r0!, {r1,r3,r4}
        {0xE9B0001A, 0x3FC, 0x408}, // ldmib r0!, {r1,r3,r4}
        {0xE830001A, 0x408, 0x3FC}, // ldmda r0!, {r1,r3,r4}
        {0xE930001A, 0x40C, 0x400}, // ldmdb r0!, {r1,r3,r4}
    };
    static const uint32_t raw[] = {0x11223344, 0x55667788, 0x99AABBCC};
    for (unsigned mode = 0; mode < 4; ++mode) {
        for (int reads = 0; reads <= 1; ++reads) {
            DCT3Core* c = dct3_core_create();
            LdmIoProbe p = {0};
            uint32_t prog[] = {cases[mode].opcode, 0xEAFFFFFE};
            load_arm(c, prog, 2, 0);
            for (unsigned i = 0; i < 3; ++i)
                dct3_write32(c, 0x400 + i * 4, raw[i]);
            dct3_core_reset(c);
            c->cpu.gprs[0] = cases[mode].base;
            dct3_set_io_hooks(c, &p, 0x404, 0x408, ldm_io_read, NULL);
            dct3_set_io_range2(c, 0x408, 0x40C);
            dct3_set_mem_trace(c, &p, ldm_read_trace, reads);
            dct3_step(c);
            CHECK_EQ("LDM writeback", dct3_reg(c, 0), cases[mode].writeback);
            CHECK_EQ("LDM RAM word", dct3_reg(c, 1), raw[0]);
            CHECK_EQ("LDM primary device", dct3_reg(c, 3), raw[1] ^ 0xA55A0000u);
            CHECK_EQ("LDM secondary device", dct3_reg(c, 4), raw[2] ^ 0xA55A0000u);
            CHECK_EQ("LDM exactly two device reads", p.io_count, 2);
            for (unsigned i = 0; i < p.io_count && i < 2; ++i) {
                CHECK_EQ("LDM device address order", p.io_addr[i], 0x404 + i * 4);
                CHECK_EQ("LDM device faulting PC", p.io_pc[i], 0);
                CHECK_EQ("LDM device backing word", p.io_raw[i], raw[i + 1]);
            }
            CHECK_EQ("LDM read subscription", p.trace_count, reads ? 3 : 0);
            for (unsigned i = 0; i < p.trace_count && i < 3; ++i) {
                CHECK_EQ("LDM trace address order", p.trace_addr[i], 0x400 + i * 4);
                CHECK_EQ("LDM trace faulting PC", p.trace_pc[i], 0);
                CHECK_EQ("LDM trace delivered value", p.trace_value[i],
                         raw[i] ^ (i ? 0xA55A0000u : 0));
            }
            dct3_set_io_hooks(c, NULL, 0, 0, NULL, NULL);
            dct3_set_mem_trace(c, NULL, NULL, 0);
            int cycles = 7;
            uint32_t wb = c->cpu.memory.loadMultiple(&c->cpu, 0x401, 2,
                                                     LSM_IA, &cycles);
            CHECK_EQ("unaligned LDM does not rotate", dct3_reg(c, 1), raw[0]);
            CHECK_EQ("LDM single memory cycle", cycles, 8);
            CHECK_EQ("unaligned LDM writeback", wb, 0x405);
            p.io_count = 0;
            dct3_set_io_hooks(c, &p, 0x400, 0x404, ldm_io_read, NULL);
            c->cpu.memory.loadMultiple(&c->cpu, 0x401, 2, LSM_IA, NULL);
            CHECK_EQ("unaligned LDM device address", p.io_addr[0], 0x400);
            CHECK_EQ("unaligned LDM device read count", p.io_count, 1);
            CHECK_EQ("unaligned LDM device word", dct3_reg(c, 1), raw[0] ^ 0xA55A0000u);
            dct3_core_destroy(c);
        }
    }

    {
        DCT3Core* c = dct3_core_create();
        LdmIoProbe p = {0};
        uint32_t setup[] = {0xE28F6001, 0xE12FFF16}; // add r6,pc,#1; bx r6
        load_arm(c, setup, 2, 0);
        dct3_write16(c, 8, 0xC81A); // Thumb ldmia r0!, {r1,r3,r4}
        dct3_write16(c, 10, 0xE7FE);
        for (unsigned i = 0; i < 3; ++i)
            dct3_write32(c, 0x400 + i * 4, raw[i]);
        dct3_core_reset(c);
        c->cpu.gprs[0] = 0x400;
        dct3_set_io_hooks(c, &p, 0x404, 0x408, ldm_io_read, NULL);
        dct3_set_io_range2(c, 0x408, 0x40C);
        dct3_set_mem_trace(c, &p, ldm_read_trace, 1);
        dct3_run(c, 3);
        CHECK("LDM ran in Thumb", c->cpu.cpsr.t);
        CHECK_EQ("Thumb LDM writeback", dct3_reg(c, 0), 0x40C);
        CHECK_EQ("Thumb LDM RAM word", dct3_reg(c, 1), raw[0]);
        CHECK_EQ("Thumb LDM primary device", dct3_reg(c, 3), raw[1] ^ 0xA55A0000u);
        CHECK_EQ("Thumb LDM secondary device", dct3_reg(c, 4), raw[2] ^ 0xA55A0000u);
        CHECK_EQ("Thumb LDM device count", p.io_count, 2);
        CHECK_EQ("Thumb LDM trace count", p.trace_count, 3);
        CHECK_EQ("Thumb LDM device PC", p.io_pc[0], 8);
        CHECK_EQ("Thumb LDM trace PC", p.trace_pc[2], 8);
        dct3_core_destroy(c);
    }

    DCT3Core* c = dct3_core_create();
    LdmIoProbe p = {0};
    uint32_t prog[] = {0xE8B08002, 0xEAFFFFFE}; // ldmia r0!, {r1,pc}
    load_arm(c, prog, 2, 0);
    dct3_write32(c, 0x80, 0xEAFFFFFE);
    dct3_write32(c, 0x400, raw[0]);
    dct3_write32(c, 0x404, 0xA55A0080); // device delivers PC=0x80
    dct3_core_reset(c);
    c->cpu.gprs[0] = 0x400;
    dct3_set_io_hooks(c, &p, 0x404, 0x408, ldm_io_read, NULL);
    dct3_set_mem_trace(c, &p, ldm_read_trace, 1);
    dct3_step(c);
    CHECK_EQ("LDM PC device read", p.io_count, 1);
    CHECK_EQ("LDM PC trace count", p.trace_count, 2);
    CHECK_EQ("LDM PC trace before reload", p.trace_pc[1], 0);
    CHECK_EQ("LDM PC delivered target", p.trace_value[1], 0x80);
    CHECK("LDM PC pipeline reload", dct3_reg(c, 15) >= 0x80 && dct3_reg(c, 15) <= 0x88);
    dct3_core_destroy(c);
}

// --- Status registers + SP banking across mode switches ----------------------
static void test_psr(void) {
    printf("[psr] mrs/msr + SP banking\n");
    static const uint32_t prog[] = {
        0xE3A0DC05, // mov   r13, #0x500   (SYS sp)
        0xE10F0000, // mrs   r0, cpsr
        0xE321F0D2, // msr   cpsr_c, #0xD2  -> IRQ mode, I/F set
        0xE10F1000, // mrs   r1, cpsr
        0xE3A0DC06, // mov   r13, #0x600   (IRQ sp, banked)
        0xE321F0DF, // msr   cpsr_c, #0xDF  -> SYS mode
        0xE10F2000, // mrs   r2, cpsr
        0xE1A0300D, // mov   r3, r13       (should read restored SYS sp)
        0xEAFFFFFE, // b     .
    };
    DCT3Core* c = dct3_core_create();
    load_arm(c, prog, 9, 0);
    dct3_core_reset(c);
    dump_arm(c, prog, 9, 0);
    dct3_run(c, 8);
    CHECK_EQ("reset mode = SYSTEM", dct3_reg(c, 0) & 0x1F, 0x1F);
    CHECK_EQ("cpsr after msr 0xD2", dct3_reg(c, 1) & 0xFF, 0xD2);
    CHECK_EQ("cpsr after msr 0xDF", dct3_reg(c, 2) & 0xFF, 0xDF);
    CHECK_EQ("SYS sp restored", dct3_reg(c, 3), 0x500);
    CHECK_EQ("final mode SYSTEM", dct3_mode(c), 0x1F);
    dct3_core_destroy(c);
}

static void test_event_clock(void) {
    static const uint32_t loop[] = { 0xEAFFFFFE }; // b .
    DCT3Core* c = dct3_core_create();
    load_arm(c, loop, 1, 0);
    dct3_core_reset(c);
    const int32_t start = c->cpu.cycles;
    dct3_step(c);
    const int32_t cost = c->cpu.cycles - start;
    CHECK("branch costs cycles", cost > 0);
    for (int32_t gap = 0; gap <= cost + 1; ++gap) {
        const int32_t before = DCT3_EVENT_SLICE - gap;
        c->cpu.cycles = before;
        c->cpu.nextEvent = DCT3_EVENT_SLICE;
        dct3_step(c);
        CHECK_EQ("one branch across event slice",
                 dct3_elapsed_cycles(before, c->cpu.cycles), cost);
        CHECK_EQ("retain event overshoot", c->cpu.cycles,
                 gap <= cost ? cost - gap : before + cost);
        CHECK("event rescheduled in the future", c->cpu.nextEvent > c->cpu.cycles);
    }
    dct3_core_destroy(c);
}

// --- IRQ entry (vector 0x18, banking, SPSR, I-bit) and exit (subs pc,lr) ------
static void test_irq(void) {
    printf("[irq] raise -> vector/bank/spsr; subs pc,lr,#4 returns\n");
    static const uint32_t prog[] = {
        /*0x00*/ 0xE321F012, // msr  cpsr_c, #0x12   IRQ mode, I clear
        /*0x04*/ 0xE3A0DC07, // mov  r13, #0x700      IRQ sp (banked)
        /*0x08*/ 0xE321F01F, // msr  cpsr_c, #0x1F    SYS mode, I clear
        /*0x0C*/ 0xE3A08000, // mov  r8, #0
        /*0x10*/ 0xEA000002, // b    0x20             jump over IRQ vector
        /*0x14*/ 0xE1A00000, // nop
        /*0x18*/ 0xE3A090BB, // mov  r9, #0xBB         <- BASE_IRQ handler
        /*0x1C*/ 0xE25EF004, // subs pc, lr, #4        return from IRQ
        /*0x20*/ 0xE2888001, // add  r8, r8, #1        <- main loop
        /*0x24*/ 0xEAFFFFFD, // b    0x20
    };
    DCT3Core* c = dct3_core_create();
    load_arm(c, prog, 10, 0);
    dct3_core_reset(c);
    dump_arm(c, prog, 10, 0);

    dct3_run(c, 5 + 6);  // 5 setup insns, then 3 loop iterations
    CHECK("r8 incrementing pre-IRQ", dct3_reg(c, 8) >= 1);
    CHECK_EQ("pre-IRQ mode SYSTEM", dct3_mode(c), 0x1F);
    uint32_t r8_before = dct3_reg(c, 8);
    uint32_t cpsr_before = dct3_cpsr(c);

    ARMRaiseIRQ(&c->cpu);
    CHECK_EQ("IRQ mode entered", dct3_mode(c), 0x12);
    CHECK("I bit set on entry", (dct3_cpsr(c) & 0x80) != 0);
    CHECK_EQ("spsr = prior cpsr", (uint32_t)c->cpu.spsr.packed, cpsr_before);
    CHECK("PC at IRQ vector", dct3_reg(c, 15) >= 0x18 && dct3_reg(c, 15) <= 0x20);

    dct3_step(c);  // mov r9, #0xBB
    CHECK_EQ("handler ran (r9)", dct3_reg(c, 9), 0xBB);
    dct3_step(c);  // subs pc, lr, #4 -> return + restore cpsr
    CHECK_EQ("returned to SYSTEM", dct3_mode(c), 0x1F);
    CHECK("I bit restored", (dct3_cpsr(c) & 0x80) == 0);

    dct3_run(c, 4);  // resume the loop
    CHECK("loop resumed (r8 advanced)", dct3_reg(c, 8) > r8_before);
    CHECK_EQ("r9 retained", dct3_reg(c, 9), 0xBB);
    dct3_core_destroy(c);
}

// --- Thumb: BX into Thumb state, then Thumb ALU -------------------------------
static void test_thumb(void) {
    printf("[thumb] bx into thumb; movs/adds/lsls\n");
    static const uint32_t arm_part[] = {
        0xE28F0001, // add r0, pc, #1   (pc=0x08 -> r0=0x09)
        0xE12FFF10, // bx  r0           (-> Thumb at 0x08)
    };
    static const uint16_t thumb_part[] = {
        0x2107, // movs r1, #7
        0x2202, // movs r2, #2
        0x188B, // adds r3, r1, r2
        0x008C, // lsls r4, r1, #2
        0xE7FE, // b .
    };
    DCT3Core* c = dct3_core_create();
    load_arm(c, arm_part, 2, 0);
    for (int i = 0; i < 5; ++i) dct3_write16(c, 0x08 + (uint32_t)i * 2, thumb_part[i]);
    dct3_core_reset(c);
    dump_arm(c, arm_part, 2, 0);
    dct3_run(c, 6);  // add, bx, movs, movs, adds, lsls
    CHECK("entered Thumb (T bit)", (dct3_cpsr(c) & 0x20) != 0);
    CHECK_EQ("r1", dct3_reg(c, 1), 7);
    CHECK_EQ("r2", dct3_reg(c, 2), 2);
    CHECK_EQ("r3", dct3_reg(c, 3), 9);
    CHECK_EQ("r4", dct3_reg(c, 4), 0x1C);
    dct3_core_destroy(c);
}

static void test_software_exception(int thumb, int illegal) {
    printf("[exception] %s %s entry and return\n",
           thumb ? "Thumb" : "ARM", illegal ? "undefined" : "SWI");
    DCT3Core *c = dct3_core_create();
    const uint32_t setup[] = {
        0xE321F01F, // msr cpsr_c, #0x1F -> SYSTEM, IRQ/FIQ enabled
        0xE3A0D080, // mov sp, #0x80
        0xE3A0E044, // mov lr, #0x44
    };
    uint32_t vector = illegal ? 0x04u : 0x08u;
    uint32_t resume = thumb ? 0x116u : 0x110u;
    dct3_write32(c, 0, 0xEA00003Eu); // b 0x100
    load_arm(c, setup, 3, 0x100u);
    dct3_write32(c, vector, 0xE3A0205Au); // mov r2, #0x5A
    dct3_write32(c, vector + 4u, 0xE1B0F00Eu); // movs pc, lr
    if (thumb) {
        dct3_write32(c, 0x10Cu, 0xE28F1001u); // add r1, pc, #1
        dct3_write32(c, 0x110u, 0xE12FFF11u); // bx r1 -> 0x114 Thumb
        dct3_write16(c, 0x114u, illegal ? 0xDE00u : 0xDF35u);
        dct3_write16(c, resume, 0x2042u); // movs r0, #0x42
    } else {
        dct3_write32(c, 0x10Cu, illegal ? 0xE7F000F0u : 0xEF000035u);
        dct3_write32(c, resume, 0xE3A00042u); // mov r0, #0x42
    }
    dct3_core_reset(c);
    dct3_run(c, thumb ? 6 : 4);
    uint32_t before = dct3_cpsr(c);
    CHECK_EQ("caller SYSTEM", dct3_mode(c), 0x1Fu);
    CHECK_EQ("caller SP", dct3_reg(c, 13), 0x80u);
    dct3_step(c);
    CHECK_EQ("exception mode", dct3_mode(c), illegal ? 0x1Bu : 0x13u);
    CHECK_EQ("exception LR", dct3_reg(c, 14), resume);
    CHECK_EQ("exception SPSR", c->cpu.spsr.packed, before);
    CHECK_EQ("exception ARM state", dct3_cpsr(c) & 0x20u, 0u);
    CHECK_EQ("exception IRQ masked", dct3_cpsr(c) & 0x80u, 0x80u);
    CHECK_EQ("FIQ mask preserved", dct3_cpsr(c) & 0x40u, before & 0x40u);
    CHECK_EQ("banked SP", dct3_reg(c, 13), 0u);
    CHECK_EQ("instruction recorded", illegal ? c->illegal_count : c->swi_count, 1u);
    dct3_run(c, 2); // handler body and exception return
    CHECK_EQ("handler executed", dct3_reg(c, 2), 0x5Au);
    CHECK_EQ("CPSR restored", dct3_cpsr(c), before);
    CHECK_EQ("caller SP restored", dct3_reg(c, 13), 0x80u);
    CHECK_EQ("caller LR restored", dct3_reg(c, 14), 0x44u);
    dct3_step(c);
    CHECK_EQ("resumed after exception", dct3_reg(c, 0), 0x42u);
    dct3_core_destroy(c);
}

// Stop on the first fetch from API RAM. The 956-byte case uses synthetic
// input the size of a service loader. No peripheral driver or loader binary
// is needed to exercise the clock, length, receive and timeout paths.
enum { LOADER_SIZE = 956 };
enum BootInput {
    IDLE, ERASED, RECEIVED, NO_LENGTH, EMPTY_LENGTH, SHORT_TRANSFER,
    NO_FIRST_HIGH, NO_LOW, NO_LAST_HIGH, HALF_LENGTH, HALF_WORD, ODD_LENGTH, LOADER
};
static const char *bench_page;
static DCT3Core *boot_core(void) {
    DCT3Core *c = dct3_core_create();
    if (bench_page) CHECK("bench page selected", dct3_load_arm_boot_rom(c, bench_page));
    return c;
}

typedef struct BootPort {
    enum BootInput input;
    DCT3Core *core;
    unsigned step;
    unsigned samples, bytes, control, acknowledgements, levels, bus, probes;
} BootPort;

static uint32_t boot_read(void *ctx, uint32_t pc, uint32_t addr, int size, uint32_t v) {
    static const uint8_t stream[] = { 0, 4, 0x12, 0x34, 0x56, 0x78 };
    BootPort *p = ctx;
    CHECK_EQ("boot read width", size, 1);
    switch (addr) {
    case 0x20019:
        ++p->samples;
        if (p->samples == 1) {
            CHECK_EQ("initial PUP step", p->step, 10);
            CHECK_EQ("initial PUP cycle", p->core->cpu.cycles, 26);
        }
        if (p->input == IDLE || p->input == ERASED) return 0x40;
        if (p->input == NO_FIRST_HIGH) return 0;
        if (p->input == NO_LOW && p->samples >= 2) return 0x40;
        if (p->input == NO_LAST_HIGH && p->samples >= 3) return 0;
        if (p->input == HALF_LENGTH && p->bytes == 1) return 0;
        if (p->input == HALF_WORD && p->bytes == 3) return 0;
        if (p->samples <= 4) return (p->samples & 1) ? 0 : 0x40;
        if (p->input == NO_LENGTH || (p->input == SHORT_TRANSFER && p->bytes == 4)) return 0;
        return 0x20;
    case 0x2001A:
        if (p->input == LOADER) {
            if (p->bytes >= LOADER_SIZE + 2) break;
            unsigned n = p->bytes++;
            if (n == 0) return LOADER_SIZE >> 8;
            if (n == 1) return LOADER_SIZE & 255;
            return (n - 2) & 255;
        }
        if (p->bytes >= sizeof stream) break;
        ++p->bytes;
        if (p->input == ODD_LENGTH && p->bytes == 2) return 3;
        return p->input == EMPTY_LENGTH ? 0 : stream[p->bytes-1];
    case 0x200001:
        ++p->probes;
        if (bench_page) CHECK_EQ("captured flash probe", pc, 0x7C);
        if (p->input <= ERASED) {
            CHECK_EQ("flash probe step", p->step, 19 * p->probes);
            CHECK_EQ("flash probe cycle", p->core->cpu.cycles, 58 * p->probes - 1);
        }
        return v;
    }
    CHECK("unexpected boot read", 0);
    return 0;
}

static void boot_write(void *ctx, uint32_t pc, uint32_t addr, int size, uint32_t v) {
    BootPort *p = ctx;
    if (addr >= 0x10000 && addr < 0x10000 + LOADER_SIZE) {
        CHECK_EQ("API word size", size, 2);
        CHECK_EQ("API word position", addr, 0x10000u + p->bytes - 4);
        unsigned index = (addr - 0x10000u) / 2;
        CHECK_EQ("API write cycle", p->core->cpu.cycles, 271 + index * 83);
        return;
    }
    switch (addr) {
    case 0x20018:
        ++p->control;
        CHECK_EQ("PUP control", v & 0xFF, 3);
        CHECK_EQ("PUP control cycle", p->core->cpu.cycles, 40);
        break;
    case 0x20019:
        p->levels = (p->levels << 8) | (v & 0xFF);
        ++p->acknowledgements;
        if (p->acknowledgements == 1) CHECK_EQ("clock ACK cycle", p->core->cpu.cycles, 113);
        if (p->acknowledgements == 2) CHECK_EQ("length ACK cycle", p->core->cpu.cycles, 195);
        if (p->acknowledgements == 3)
            CHECK_EQ("finish ACK cycle", p->core->cpu.cycles, 279 + (p->bytes - 4) / 2 * 83);
        break;
    case 0x40002:
        ++p->bus;
        if (bench_page) CHECK_EQ("captured BUSC store", pc, 0x84);
        if (p->input == IDLE) {
            CHECK_EQ("BUSC step", p->step, 23);
            CHECK_EQ("BUSC cycle", p->core->cpu.cycles, 66);
        }
        CHECK_EQ("system configuration byte", v & 0xFF, 0x65);
        break;
    default:
        CHECK("unexpected boot write", 0);
    }
    CHECK_EQ("boot control width", size, 1);
}

static void test_boot_window(void) {
    DCT3Core *c = boot_core();
    struct ARMCore *cpu = &c->cpu;
    dct3_write32(c, 0x0104, 0x11112222);
    dct3_write32(c, 0xFFFC, 0x33334444);
    dct3_write32(c, 0x8FFFC, 0x55556666);
    dct3_write32(c, 0x90000, 0x778899AA);
    dct3_map_arm_boot_rom(c, true);
    if (bench_page) {
        CHECK_EQ("boot page padding", cpu->memory.load16(cpu, 0x8A, NULL), 0);
        CHECK_EQ("erased tail starts", cpu->memory.load8(cpu, 0x8C, NULL), 0xFF);
    }
    CHECK_EQ("end of mirrored ROM", dct3_read32(c, 0xFFFC), UINT32_MAX);
    CHECK_EQ("first repeated instruction", dct3_read32(c, 0x104), dct3_read32(c, 4));
    unsigned mismatches = 0;
    for (uint32_t a = 0; a < 0x10000; a += 4) {
        uint32_t value = dct3_read32(c, a & 255u);
        mismatches += cpu->memory.load32(cpu, a, NULL) != value;
        mismatches += cpu->memory.load32(cpu, a + 0x80000u, NULL) != value;
    }
    CHECK_EQ("all mirrored words and internal aliases", mismatches, 0);
    cpu->memory.store32(cpu, 0x104, 0, NULL);
    cpu->memory.store8(cpu, 0xFFFF, 0, NULL);
    cpu->memory.store16(cpu, 0x8FFFE, 0, NULL);
    cpu->memory.store32(cpu, 0x10000, 0x12345678, NULL);
    CHECK_EQ("API RAM outside overlay", dct3_read32(c, 0x10000), 0x12345678);

    dct3_core_force_pc_cpsr(c, 0xFF04, 0x1F, 0);
    CHECK_EQ("ARM fetch in last page", cpu->prefetch[0], dct3_read32(c, 4));
    dct3_core_force_pc_cpsr(c, 0xFFFC, 0x1F, 0);
    CHECK_EQ("last ARM fetch in ROM", cpu->prefetch[0], UINT32_MAX);
    CHECK_EQ("next ARM fetch in API RAM", cpu->prefetch[1], 0x12345678);
    dct3_core_force_pc_cpsr(c, 0x8FFFF, 0x3F, 0);
    CHECK_EQ("last Thumb fetch in alias", cpu->prefetch[0], 0xFFFF);
    CHECK_EQ("next Thumb fetch outside alias", cpu->prefetch[1], 0x7788);
    cpu->memory.store8(cpu, 0x40001, 0, NULL);
    CHECK("unrelated BUSC byte keeps ROM", c->boot_rom_mapped);
    cpu->memory.store8(cpu, 0x40002, 0, NULL);
    CHECK("BUSC unmaps every mirror", !c->boot_rom_mapped);
    CHECK_EQ("prefetch survives remap", cpu->prefetch[0], 0xFFFF);
    CHECK_EQ("protected RAM under first mirror", dct3_read32(c, 0x104), 0x11112222);
    CHECK_EQ("protected RAM under final mirror", dct3_read32(c, 0xFFFC), 0x33334444);
    CHECK_EQ("protected RAM under alias", dct3_read32(c, 0x8FFFC), 0x55556666);
    dct3_core_force_pc_cpsr(c, 0xFFFC, 0x1F, 0);
    CHECK_EQ("instruction fetch after remap", cpu->prefetch[0], 0x33334444);
    dct3_core_destroy(c);
}

/* M8.steps. Five 256-byte pages were tested cold on three handsets.
 * Use non-uniform RAM underneath to distinguish a mirror from an
 * independent zero-filled buffer. The exception vectors and the last
 * word exercise the two edges of the documented 64 KiB window. */
static void test_sram_remap(void) {
    const uint32_t bus[] = {0x590f6520u, 0x6a0f6120u};
    for (unsigned i = 0; i < 2; ++i) {
        DCT3Core *c = boot_core();
        struct ARMCore *cpu = &c->cpu;
        const uint32_t base = 0x100000u, high = 0x80000u;
        const uint8_t config = bus[i] >> 8;
        dct3_write32(c, base, 0xe3a0002a);
        dct3_write32(c, base + 0xfffc, 0x12345678);
        dct3_write32(c, base + 0x2800, 0x87654321);
        dct3_write32(c, base + 0x2804, 0x55aaaa55);
        dct3_write32(c, base + 0x10000, 0x11223344);
        dct3_write32(c, 0x10000, 0x55667788);
        dct3_write32(c, high + 0x10000, 0x99aabbcc);
        dct3_boot_at(c, 0x200040);
        const uint32_t low = dct3_read32(c, 0);
        const uint32_t pages[] = {0, 0x100, 0xff00, high, high + 0xff00};
        for (unsigned j = 0; j < 5; ++j)
            for (unsigned off = 0; off < 256; off += 4)
                CHECK_EQ("cold page", dct3_read32(c, pages[j] + off), dct3_read32(c, off));
        cpu->memory.store32(cpu, high, 0, NULL);
        CHECK_EQ("ROM protects SRAM", dct3_read32(c, base), 0xe3a0002a);
        cpu->memory.store8(cpu, 0x20072, 0, NULL);
        cpu->memory.store8(cpu, DCT3_BUSC + 2, config, NULL);
        CHECK_EQ("instructions remain prefetched", cpu->prefetch[0], low);
        CHECK_EQ("byte select exposes vector", dct3_read32(c, 0), 0xe3a0002a);
        CHECK_EQ("byte select exposes top", dct3_read32(c, high + 0xfffc), 0x12345678);
        cpu->memory.store8(cpu, DCT3_BUSC + 2, 0x60, NULL);
        cpu->memory.store32(cpu, DCT3_BUSC, bus[i], NULL);
        const uint32_t views[] = {0x2800, 0x82800, 0x102800};
        const uint32_t saved = cpu->memory.load32(cpu, 0x2800, NULL);
        CHECK_EQ("word select exposes original", saved, 0x87654321);
        const uint32_t marker = 0x31415926;
        for (unsigned src = 0; src < 3; ++src) {
            for (unsigned pass = 0; pass < 2; ++pass) {
                uint32_t expected = pass ? ~marker : marker;
                cpu->memory.store32(cpu, views[src], expected, NULL);
                unsigned seen = 0;
                for (unsigned dst = 0; dst < 3; ++dst)
                    if (cpu->memory.load32(cpu, views[dst], NULL) == expected)
                        seen |= 1u << dst;
                CHECK_EQ("marker visibility", seen, 7);
            }
        }
        cpu->memory.store8(cpu, 0x82800, 0x12, NULL);
        cpu->memory.store8(cpu, 0x102801, 0x34, NULL);
        cpu->memory.store16(cpu, 0x2802, 0x5678, NULL);
        CHECK_EQ("big endian lanes", dct3_read32(c, 0x102800), 0x12345678);
        CHECK_EQ("unaligned rotate", cpu->memory.load32(cpu, 0x82801, NULL), 0x78123456);
        cpu->memory.store32(cpu, 0x2800, saved, NULL);
        CHECK_EQ("restore XOR", dct3_read32(c, 0x102800) ^ saved, 0);
        CHECK_EQ("adjacent word", dct3_read32(c, 0x82804), 0x55aaaa55);
        CHECK_EQ("24-bit repeat", dct3_read32(c, 0x12082800), saved);

        dct3_core_force_pc_cpsr(c, high, 0x1f, 0);
        CHECK_EQ("RAM vector fetch", cpu->prefetch[0], 0xe3a0002a);
        dct3_step(c);
        CHECK_EQ("execute vector", dct3_reg(c, 0), 42);

        /* M6.matrix switches the FIQ mask in RAM with MSR CPSR_c.
         * Both forms refill the next two ARM instructions. */
        dct3_write32(c, 0x400, 0xe121f002); /* MSR CPSR_c, r2 */
        dct3_write32(c, 0x404, 0xe321f01f); /* MSR CPSR_c, #0x1f */
        dct3_write32(c, 0x408, 0xe3a0102a); /* MOV r1, #42 */
        dct3_write32(c, 0x40c, 0xe1a00000);
        dct3_core_force_pc_cpsr(c, high + 0x400, 0x1f, 0);
        cpu->gprs[2] = 0xdf;
        dct3_step(c);
        CHECK_EQ("MSR register refill", cpu->prefetch[0], 0xe321f01f);
        CHECK_EQ("MSR register second", cpu->prefetch[1], 0xe3a0102a);
        dct3_step(c);
        CHECK_EQ("MSR immediate refill", cpu->prefetch[0], 0xe3a0102a);
        CHECK_EQ("MSR immediate second", cpu->prefetch[1], 0xe1a00000);
        dct3_step(c);
        CHECK_EQ("execute after MSR", dct3_reg(c, 1), 42);
        dct3_core_force_pc_cpsr(c, 0x8ffff, 0x3f, 0);
        CHECK_EQ("RAM end Thumb fetch", cpu->prefetch[0], 0x5678);
        CHECK_EQ("Thumb fetch leaves window", cpu->prefetch[1], 0x99aa);
        dct3_core_force_pc_cpsr(c, 0xfffc, 0x1f, 0);
        CHECK_EQ("RAM end ARM fetch", cpu->prefetch[0], 0x12345678);
        CHECK_EQ("ARM fetch leaves window", cpu->prefetch[1], 0x55667788);
        const uint8_t cross[] = {0x10, 0x20, 0x30, 0x40};
        dct3_write_bytes(c, high + 0xfffe, cross, sizeof cross);
        CHECK_EQ("bulk write follows alias", dct3_read32(c, base + 0xfffc), 0x12341020);
        CHECK_EQ("bulk write leaves window", dct3_read32(c, high + 0x10000), 0x3040bbcc);
        CHECK_EQ("next SRAM bank untouched", dct3_read32(c, base + 0x10000), 0x11223344);
        cpu->gprs[1] = 0x11220044;
        cpu->gprs[2] = 0x55660088;
        cpu->memory.storeMultiple(cpu, 0x82800, 6, LSM_IA, NULL);
        cpu->memory.loadMultiple(cpu, 0x2800, 0x18, LSM_IA, NULL);
        CHECK_EQ("STM first physical word", dct3_read32(c, base + 0x2800), 0x11220044);
        CHECK_EQ("STM second physical word", dct3_read32(c, base + 0x2804), 0x55660088);
        CHECK_EQ("LDM first word", cpu->gprs[3], 0x11220044);
        CHECK_EQ("LDM second word", cpu->gprs[4], 0x55660088);
        dct3_boot_at(c, 0x200040);
        CHECK_EQ("reset covers low RAM again", dct3_read32(c, high), low);
        CHECK_EQ("reset leaves physical RAM", dct3_read32(c, base + 0xfffc), 0x12341020);
        dct3_core_destroy(c);
    }
}

static void test_boot(enum BootInput input) {
    DCT3Core *c = boot_core();
    BootPort port = { .input = input, .core = c };
    const uint32_t entry = 0x200040;
    dct3_write32(c, DCT3_ARM_SRAM_BASE, 0x12345678);
    dct3_write32(c, 0x200000, input == ERASED ? 0x20FF0F59 : 0x20650F59);
    dct3_write32(c, entry, 0xE3A00042); // mov r0, #0x42
    dct3_boot_at(c, entry);
    CHECK("normal entry overlay", c->boot_rom_mapped);
    CHECK_EQ("reset overlay", dct3_read32(c, 0), c->cpu.prefetch[0]);
    CHECK("vector RAM hidden", dct3_read32(c, 0) != 0x12345678);
    CHECK_EQ("mirrored read", dct3_read32(c, 0x80004), dct3_read32(c, 4));
    CHECK("reset code", dct3_read32(c, 4) != 0);
    c->cpu.memory.store32(&c->cpu, 0, 0, NULL);
    c->cpu.memory.store16(&c->cpu, 0x80004, 0x1234, NULL);
    c->cpu.memory.store8(&c->cpu, 1, 0, NULL);
    CHECK_EQ("mirror backing preserved", c->ram[0x80004], 0);
    // Watch the API, PUP, BUSC and flash through a single broad range.
    dct3_set_io_hooks(c, &port, 0x10000, 0x200004, boot_read, boot_write);
    unsigned pc, n;
    for (n = 0; n < 50000; ++n) {
        pc = dct3_reg(c, ARM_PC) - (c->cpu.cpsr.t ? 2u : 4u);
        if (pc == entry || pc == 0x10000) break;
        if (input == ERASED && port.samples == 4) break;
        if (pc >= DCT3_ARM_BOOT_BYTES) break;
        if (input == IDLE && n == 24) {
            CHECK("RAM selected before BX", !c->boot_rom_mapped);
            CHECK_EQ("write protected RAM", dct3_read32(c, 0), 0x12345678);
        }
        port.step = n;
        dct3_step(c);
    }
    CHECK("bounded bootstrap", n < 50000);
    CHECK_EQ("no traps", c->stub_count + c->illegal_count + c->swi_count, 0);
    CHECK_EQ("PUP setup count", port.control, input >= RECEIVED);
    bool received = input == RECEIVED || input == ODD_LENGTH || input == LOADER;
    if (received) {
        CHECK_EQ("secondary entry", pc, 0x10000);
        CHECK("Thumb in API RAM", c->cpu.cpsr.t);
        unsigned length = input == LOADER ? LOADER_SIZE : input == ODD_LENGTH ? 2 : 4;
        CHECK_EQ("received bytes", port.bytes, length + 2);
        CHECK_EQ("Thumb entry cycle", c->cpu.cycles, 288 + (length / 2 - 1) * 83);
        CHECK_EQ("Thumb entry step", n, 105 + (length / 2 - 1) * 29);
        if (input == LOADER) {
            unsigned mismatches = 0;
            for (unsigned i = 0; i < length; ++i)
                mismatches += c->ram[0x10000 + i] != (uint8_t)i;
            CHECK_EQ("complete service transfer", mismatches, 0);
            CHECK_EQ("no extra word", c->ram[0x10000 + length], 0);
        } else {
            CHECK_EQ("API words", dct3_read32(c, 0x10000),
                     input == ODD_LENGTH ? 0x12340000 : 0x12345678);
        }
        CHECK_EQ("acknowledgements", port.acknowledgements, 3);
        CHECK_EQ("PUP output writes", port.levels, 0x408000);
        CHECK_EQ("no flash probe", port.probes, 0);
    } else if (input == ERASED) {
        CHECK("erased header retries", pc < DCT3_ARM_BOOT_BYTES && port.samples == 4);
        CHECK_EQ("probe count", port.probes, 3);
        CHECK_EQ("no transfer", port.acknowledgements, 0);
    } else {
        CHECK_EQ("external entry", pc, entry);
        CHECK("ARM in flash", !c->cpu.cpsr.t && !c->boot_rom_mapped);
        CHECK_EQ("flash probe count", port.probes, 1);
        CHECK_EQ("configuration writes", port.bus, 1);
        CHECK_EQ("RAM survived", dct3_read32(c, 0), 0x12345678);
        if (input == IDLE) {
            CHECK_EQ("idle read count", port.samples, 1);
            CHECK_EQ("idle instruction count", n, 26);
            CHECK_EQ("idle cycle count", c->cpu.cycles, 75);
            CHECK_EQ("flash entry address", dct3_reg(c, 0), entry);
            CHECK_EQ("configuration register", dct3_reg(c, 1), 0x65);
            CHECK_EQ("controller base", dct3_reg(c, 2), 0x40000);
            CHECK_EQ("idle acknowledgements", port.acknowledgements, 0);
        } else if (input >= NO_FIRST_HIGH && input <= NO_LAST_HIGH) {
            CHECK_EQ("clock timeout", port.samples, 4096);
            CHECK_EQ("no transfer on incomplete clock", port.acknowledgements, 0);
        } else {
            const unsigned bytes[] = { [NO_LENGTH] = 0, [EMPTY_LENGTH] = 2,
                [HALF_LENGTH] = 1, [SHORT_TRANSFER] = 4, [HALF_WORD] = 3 };
            CHECK_EQ("incomplete receive", port.bytes, bytes[input]);
            CHECK_EQ("transfer stopped", port.acknowledgements, port.bytes > 2 ? 2 : 1);
            unsigned expected = input == EMPTY_LENGTH ? 6 : port.bytes > 2 ?
                2053 + (port.bytes == 4 ? 2 : 0) : 259;
            CHECK_EQ("timeout sample count", port.samples, expected);
            CHECK_EQ("only complete words stored", dct3_read32(c, 0x10000),
                     input == SHORT_TRANSFER ? 0x12340000 : 0);
        }
        dct3_step(c);
        CHECK_EQ("first flash instruction", dct3_reg(c, 0), 0x42);
    }
    if (input == ERASED || received) {
        CHECK("overlay retained", c->boot_rom_mapped);
        CHECK_EQ("no BUSC write", port.bus, 0);
    }
    // An explicit diagnostic entry cancels any pending boot selection.
    dct3_boot_at(c, 0x8000);
    CHECK("diagnostic entry", !c->boot_rom_mapped);
    dct3_step(c);
    CHECK_EQ("diagnostic branch", dct3_reg(c, ARM_PC), 0x8004);
    dct3_core_destroy(c);
}

static void test_boot_selection(void) {
    DCT3Core *a = dct3_core_create(), *b = dct3_core_create();
    uint8_t page[DCT3_ARM_BOOT_BYTES + 1] = { 0xE3,0xA0,0x00,0x2A }; // mov r0, #42
    CHECK("reject wrong size", !dct3_set_arm_boot_rom(a, page, sizeof page));
    CHECK("reject null page", !dct3_set_arm_boot_rom(a, NULL, 1));
    CHECK("custom page", dct3_set_arm_boot_rom(a, page, sizeof page - 1));
    page[3] = 0x55;
    dct3_boot_at(a, 0x200040);
    CHECK("cannot swap active page", !dct3_set_arm_boot_rom(a, NULL, 0));
    CHECK_EQ("custom page copied", dct3_read32(a, 0xF000), 0xE3A0002A);
    dct3_step(a);
    CHECK_EQ("custom page executed", dct3_reg(a, 0), 42);
    dct3_boot_at(a, 0x200040);
    CHECK_EQ("subsequent reset retains page", a->cpu.prefetch[0], 0xE3A0002A);
    dct3_map_arm_boot_rom(a, false);
    CHECK("cores independent", memcmp(a->arm_boot.bytes, b->arm_boot.bytes, DCT3_ARM_BOOT_BYTES));

    const char *tmp = getenv("TMPDIR");
    char path[1024];
    snprintf(path, sizeof path, "%s/dct3-reset-XXXXXX", tmp && *tmp ? tmp : ".");
    int fd = mkstemp(path);
    CHECK("temporary reset page", fd >= 0);
    if (fd >= 0) {
        CHECK("write short page", write(fd, page, 255) == 255);
        CHECK("short page", !dct3_load_arm_boot_rom(a, path));
        CHECK("short uses built-in", !memcmp(a->arm_boot.bytes, b->arm_boot.bytes, DCT3_ARM_BOOT_BYTES));
        CHECK("complete page", write(fd, page + 255, 1) == 1);
        CHECK("selected exact page", dct3_load_arm_boot_rom(a, path));
        CHECK("file wins", !memcmp(a->arm_boot.bytes, page, DCT3_ARM_BOOT_BYTES));
        CHECK("extend page", write(fd, page + 256, 1) == 1);
        CHECK("long page", !dct3_load_arm_boot_rom(a, path));
        CHECK("long uses built-in", !memcmp(a->arm_boot.bytes, b->arm_boot.bytes, DCT3_ARM_BOOT_BYTES));
        CHECK("resize page", ftruncate(fd, DCT3_ARM_BOOT_BYTES) == 0);
        uint8_t blank[DCT3_ARM_BOOT_BYTES] = {0};
        CHECK("write blank page", pwrite(fd, blank, sizeof blank, 0) == sizeof blank);
        CHECK("reject blank page", !dct3_load_arm_boot_rom(a, path));
        memset(blank, 255, sizeof blank);
        CHECK("write erased page", pwrite(fd, blank, sizeof blank, 0) == sizeof blank);
        CHECK("reject erased page", !dct3_load_arm_boot_rom(a, path));
        CHECK("replace erased page", pwrite(fd, page, sizeof blank, 0) == sizeof blank);
        CHECK("reload page", dct3_load_arm_boot_rom(a, path));
        close(fd);
        unlink(path);
        CHECK("missing page", !dct3_load_arm_boot_rom(a, path));
        CHECK("missing uses built-in", !memcmp(a->arm_boot.bytes, b->arm_boot.bytes, DCT3_ARM_BOOT_BYTES));
    }
    dct3_core_destroy(a);
    dct3_core_destroy(b);
}

int main(int argc, char **argv) {
    printf("DCT3 core — Phase 1 validation\n\n");
    if (argc == 3 && !strcmp(argv[1], "--boot")) bench_page = argv[2];
    else if (argc != 1 && (argc != 2 || strcmp(argv[1], "--boot"))) return 2;
    printf("[reset] %s\n", bench_page ? bench_page : "built-in MAD reset program");
    if (!bench_page) test_boot_selection();
    test_boot_window();
    test_sram_remap();
    for (int i = IDLE; i <= LOADER; ++i) test_boot(i);
    if (argc > 1) {
        printf("%d passed, %d failed\n", g_pass, g_fail);
        return g_fail ? 1 : 0;
    }
    test_alu();
    test_ldrstr();
    test_ldmstm();
    test_ldm_io();
    test_memory_dispatch();
    test_psr();
    test_event_clock();
    test_irq();
    test_thumb();
    test_software_exception(0, 0);
    test_software_exception(1, 0);
    test_software_exception(0, 1);
    test_software_exception(1, 1);
    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
