#include <assert.h>
#include "c54.h"

static void register_slices(void)
{
    uint16_t code[] = {
        0x7708, 0x4321, 0x7709, 0xfedc, 0x770a, 0xffff, /* AL, AH, AG */
        0x4909, 0x8913, 0x7701, 0x55, 0x7707, 0x0c00
    };
    C54Bus bus = { .fetch = { .words = code, .count = 12 } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.st1 = C54_SXM | C54_CPL;
    cpu.st0 = 0x1ff;
    cpu.sp = 0x21d0;
    cpu.ifr = 0xff;
    assert(c54_run_until(&cpu, 6) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == -INT64_C(0x123bcdf));
    assert(c54_run_until(&cpu, 12) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == 0xfedc && cpu.ar[3] == 0xfedc);
    assert(cpu.ifr == 0xaa && cpu.st1 == 0 && cpu.st0 == 0x1ff);
}

static void stack_and_frame(void)
{
    uint16_t code[] = { 0xeef8, 0x4a12, 0x8a14, 0xee08, 0xe748, 0xe784 };
    uint16_t data[256] = { 0 };
    C54Bus bus = { .fetch = { .words = code, .count = 6 },
                   .read = { [3] = data }, .write = { [3] = data } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = 0x205;
    cpu.sp = 0x400;
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(cpu.sp == 0x3f7 && data[0xf7] == 0x205);
    assert(c54_run_until(&cpu, 4) == C54_STOP_DEADLINE);
    assert(cpu.sp == 0x400 && cpu.ar[4] == 0x205);
    assert(c54_run_until(&cpu, 5) == C54_STOP_DEADLINE);
    assert(cpu.sp == 0x205);
    cpu.ar[4] = 0;
    assert(c54_run_until(&cpu, 6) == C54_STOP_DEADLINE);
    assert(cpu.ar[4] == 0x205);
}

/* SPRU131G table 7-9. The second push still addresses the original
 * argument list, but its destination must move down another word. */
static void stack_relative_operands(void)
{
    uint16_t code[] = {
        0x4b07, 0x4b06,     /* PSHD 7, PSHD 6 */
        0x1006, 0x1106,     /* LD 6,A then LD 6,B */
        0x8a10, 0x6f00, 0x0c40, /* POPM AR0 then LD 0,0,A (extended) */
        0xee01, 0x7001, 0x346   /* FRAME 1 then MVKD 346h,1 */
    };
    uint16_t data[256] = { [0x44] = 99, [0x45] = 1024, [0x46] = 8, [0x47] = 14 };
    C54Bus bus = { .fetch = { .words = code, .count = 10 },
                   .read = { [3] = data }, .write = { [3] = data } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.sp = 0x340;
    cpu.st1 = C54_CPL;
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.sp == 0x33f && data[0x3f] == 14);
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(cpu.sp == 0x33e && data[0x3e] == 8);
    assert(c54_run_until(&cpu, 4) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 1024 && cpu.acc[1] == 99);
    assert(c54_run_until(&cpu, 7) == C54_STOP_DEADLINE);
    assert(cpu.ar[0] == 8 && cpu.acc[0] == 14);
    assert(c54_run_until(&cpu, 10) == C54_STOP_DEADLINE);
    assert(cpu.sp == 0x340 && data[0x40] == 0 && data[0x41] == 8);

    /* A grant boundary alone preserves the conflict. An intervening
     * clock makes the new base visible to the next short operand. */
    c54_reset(&cpu, &bus, 0);
    cpu.sp = 0x340;
    cpu.st1 = C54_CPL;
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    c54_stall(&cpu, 1);
    assert(c54_run_until(&cpu, 3) == C54_STOP_DEADLINE);
    assert(cpu.sp == 0x33e && data[0x3e] == 1024);
}

/* Repeat a stack transfer across the register file, including the
 * register doing the addressing. Both baseband residents use this idiom. */
static void stack_walk(void)
{
    uint16_t code[] = {
        0x4a10, 0x7710, 14, 0xf070, 14, 0x4b90, /* save AR0, PSHD *AR0+ */
        0x7710, 28, 0xf070, 14, 0x8b88, 0x8a10  /* POPD *AR0-, POPM AR0 */
    };
    uint16_t stack[256] = { 0 };
    C54Bus bus = { .fetch = { .words = code, .count = 12 },
                   .read = { [3] = stack }, .write = { [3] = stack } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.sp = 0x400;
    cpu.trn = 0x723;
    cpu.t = 0x519;
    for (unsigned i = 0; i < 8; ++i)
        cpu.ar[i] = 0x4031 + i;
    assert(c54_run_until(&cpu, 20) == C54_STOP_DEADLINE);
    assert(cpu.pc == 6 && cpu.ar[0] == 29 && cpu.sp == 0x3f0);
    cpu.t = cpu.trn = 0;
    for (unsigned i = 0; i < 8; ++i)
        cpu.ar[i] = 0;
    for (unsigned cycle = 21; cycle <= 39; ++cycle)
        assert(c54_run_until(&cpu, cycle) == C54_STOP_DEADLINE);
    assert(cpu.pc == 11 && cpu.ar[0] == 13 && cpu.sp == 0x3ff);
    assert(cpu.trn == 0x723 && cpu.t == 0x519);
    assert(c54_run_until(&cpu, 40) == C54_STOP_DEADLINE);
    for (unsigned i = 0; i < 8; ++i)
        assert(cpu.ar[i] == 0x4031 + i);
    assert(cpu.sp == 0x400);
}

static void pop_addressing(void)
{
    uint16_t code[] = { 0xec01, 0x8b82, 0x8b8a };
    uint16_t data[256] = { 0x13, 0x5555, 0x7777 };
    C54Bus bus = { .fetch = { .words = code, .count = 3 },
                   .read = { [3] = data }, .write = { [3] = data } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.sp = 0x300;
    cpu.ar[2] = 0x12;
    /* Plain *AR2 does not modify the pointer. Both writes take effect. */
    assert(c54_run_until(&cpu, 3) == C54_STOP_DEADLINE);
    assert(cpu.ar[2] == 0x13 && cpu.ar[3] == 0x5555);
    /* No following issue needs the cursor on a lone POPD *AR2-. */
    cpu.ar[2] = 0x12;
    assert(c54_run_until(&cpu, 4) == C54_STOP_DEADLINE);
    assert(cpu.ar[2] == 0x7777 && cpu.sp == 0x303);
}

static void block_move(void)
{
    uint16_t code[] = { 0xec02, 0x7092, 0x310, 0xec02, 0x7193, 0x330 };
    uint16_t data[256] = { [0x10] = 10, [0x11] = 11, [0x12] = 12 };
    C54Bus bus = { .fetch = { .words = code, .count = 6 },
                   .read = { [3] = data }, .write = { [3] = data } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = cpu.ar[3] = 0x320;
    for (unsigned i = 1; i <= 10; ++i)
        assert(c54_run_until(&cpu, i) == C54_STOP_DEADLINE);
    assert(cpu.retired == 8 && cpu.pc == 6);
    assert(cpu.ar[2] == 0x323 && cpu.ar[3] == 0x323);
    for (unsigned i = 0; i < 3; ++i)
        assert(data[0x30 + i] == 10 + i);
}

static void memory_and_mmr(void)
{
    uint16_t code[] = {
        0x7208, 0x302,          /* MVDM 302h, AL */
        0x7209, 0x303,          /* MVDM 303h, AH */
        0xec07, 0x7308, 0x310,  /* RPT #7 / MVMD AL, 310h */
        0xec07, 0xe589          /* RPT #7 / MVDD *AR2+, *AR3+ */
    };
    uint16_t data[256] = { [2] = 0x1234, [3] = 0x5678 };
    C54Bus bus = { .fetch = { .words = code, .count = 9 },
                   .read = { [3] = data }, .write = { [3] = data } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = 0x310;
    cpu.ar[3] = 0x330;
    cpu.sp = 0x3fe;
    cpu.bk = 0x40;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 0x56781234 && cpu.sp == 0x3fe && cpu.bk == 0x40);
    assert(c54_run_until(&cpu, cpu.cycles + 10) == C54_STOP_DEADLINE);
    assert(cpu.pc == 7 && cpu.retired == 11 && !cpu.remaining);
    for (unsigned i = 0; i < 8; ++i) {
        assert(data[0x10 + i] == 0x1234);
        data[0x10 + i] += i;
    }
    assert(!data[0x18]);
    assert(c54_run_until(&cpu, cpu.cycles + 9) == C54_STOP_DEADLINE);
    assert(cpu.pc == 9 && cpu.ar[2] == 0x318 && cpu.ar[3] == 0x338);
    for (unsigned i = 0; i < 8; ++i)
        assert(data[0x30 + i] == 0x1234 + i);
}

static void address_register_pointer(void)
{
    const uint16_t code[] = { 0x6d92, 0x6d93, 0x6d88 };
    C54Bus bus = { .fetch = { .words = code, .count = 3 } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.st0 = (5u << 13) | C54_TC;
    cpu.ar[0] = 7;
    cpu.ar[2] = 2;
    cpu.ar[3] = 9;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.ar[2] == 3 && cpu.st0 == ((5u << 13) | C54_TC));
    cpu.st1 |= C54_CMPT;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.ar[3] == 10 && cpu.st0 == ((3u << 13) | C54_TC));
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.ar[3] == 9 && cpu.ar[0] == 7 && cpu.cycles == 3);
}

int main(void)
{
    register_slices();
    memory_and_mmr();
    address_register_pointer();
    stack_and_frame();
    stack_relative_operands();
    stack_walk();
    pop_addressing();
    block_move();
    return 0;
}
