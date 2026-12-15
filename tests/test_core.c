// DCT3 core — Phase 1 validation harness (native, gcc).
//
// Each test loads a hand-encoded ARM/Thumb program into the flat RAM, runs it,
// and checks register/memory results. Opcodes are hand-encoded; each is
// cross-checked by mGBA's own disassembler (printed via dump_arm) — the decoder
// and executor share emitter-arm.h, so a correct disassembly implies the
// executor sees the intended instruction.

#include <stdio.h>
#include <stdint.h>

#include "core/dct3_core.h"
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

int main(void) {
    printf("DCT3 core — Phase 1 validation\n\n");
    test_alu();
    test_ldrstr();
    test_ldmstm();
    test_ldm_io();
    test_psr();
    test_irq();
    test_thumb();
    test_software_exception(0, 0);
    test_software_exception(1, 0);
    test_software_exception(0, 1);
    test_software_exception(1, 1);
    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
