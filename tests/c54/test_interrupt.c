#include <assert.h>
#include "c54.h"

static void intm_then_idle(void)
{
    uint16_t code[80] = { [0] = 0xf6bb, [1] = 0xf4e1, [2] = 0xe815,
                          [72] = 0xf495, [73] = 0xf4eb };
    uint16_t stack[256] = { 0 };
    C54Bus bus = { .fetch = { .words = code, .count = 80 },
                   .read = { [1] = stack }, .write = { [1] = stack } };
    for (unsigned when = 0; when < 3; ++when) {
        C54 cpu;
        c54_reset(&cpu, &bus, 0);
        cpu.sp = 0x200;
        cpu.imr = 4;
        cpu.st1 = C54_INTM;
        if (when == 0)
            c54_interrupt(&cpu, 4);
        if (when == 2)
            code[0] = 0xf7bb;
        assert(c54_step(&cpu) == C54_STOP_DEADLINE);
        if (when)
            c54_interrupt(&cpu, 4);
        assert(cpu.pc == 1 && cpu.sp == 0x200 && cpu.ifr == 4);
        assert(c54_step(&cpu) == C54_STOP_DEADLINE);
        assert(!cpu.idle && cpu.pc == 2 && cpu.cycles == 5 && cpu.ifr == 4);
        assert(c54_step(&cpu) == C54_STOP_DEADLINE);
        if (when == 2) {
            assert(cpu.pc == 3 && cpu.ifr == 4 && cpu.acc[0] == 21);
        } else {
            assert(cpu.pc == 73 && cpu.sp == 0x1ff && stack[255] == 2);
            assert(cpu.cycles == 9 && !cpu.ifr && cpu.retired == 3);
            assert(c54_step(&cpu) == C54_STOP_DEADLINE);
            assert(cpu.pc == 2 && cpu.sp == 0x200 && !(cpu.st1 & C54_INTM));
        }
    }
}

static void idle_and_wake(void)
{
    const uint16_t code[] = { 0xf6e1, 0xe826, 0xf495, 0xf495, 0xf49b };
    uint16_t stack[256] = { 0 };
    C54Bus bus = { .fetch = { .words = code, .count = 5 },
                   .read = { [1] = stack }, .write = { [1] = stack } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.st1 = C54_INTM;
    cpu.sp = 0x200;
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    c54_stall(&cpu, 2);
    assert(cpu.cycles == 3 && cpu.remaining == 3 && !cpu.retired);
    assert(c54_run_until(&cpu, 6) == C54_STOP_DEADLINE);
    assert(cpu.retired == 1 && cpu.idle == 2);
    c54_interrupt(&cpu, 2);
    assert(c54_run_until(&cpu, 1001) == C54_STOP_DEADLINE);
    assert(cpu.cycles == 1001 && cpu.retired == 1 && cpu.pc == 1 && cpu.ifr == 2);
    cpu.imr = 2;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(!cpu.idle && cpu.acc[0] == 38 && cpu.ifr == 2);

    c54_reset(&cpu, &bus, 0);
    cpu.sp = 0x200;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    c54_nmi(&cpu);
    assert(!cpu.idle && cpu.pc == 4 && !cpu.ifr && cpu.remaining == 6);
    assert(cpu.rtn == 1 && stack[255] == 1);
    stack[255] = 0xdead;
    assert(c54_run_until(&cpu, 9) == C54_STOP_DEADLINE);
    assert(cpu.entering && cpu.retired == 1 && cpu.remaining == 1);
    assert(c54_run_until(&cpu, 10) == C54_STOP_DEADLINE);
    assert(!cpu.entering && cpu.retired == 1 && cpu.pc == 4);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.pc == 1 && cpu.sp == 0x200 && !(cpu.st1 & C54_INTM));
}

static void repeat_and_vector(void)
{
    uint16_t code[80] = { 0xec02, 0xf495, 0xf495, [68] = 0xf495 };
    uint16_t stack[256] = { 0 };
    const uint8_t vectors[16] = { [5] = 17 };
    C54Bus bus = { .fetch = { .words = code, .count = 80 },
                   .write = { [1] = stack }, .vectors = vectors };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.sp = 0x200;
    cpu.imr = 32;
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    c54_interrupt(&cpu, 32);
    assert(c54_run_until(&cpu, 4) == C54_STOP_DEADLINE);
    assert(cpu.retired == 4 && cpu.pc == 2 && cpu.ifr == 32);
    assert(c54_run_until(&cpu, 5) == C54_STOP_DEADLINE);
    assert(cpu.pc == 68 && cpu.entering && cpu.remaining == 2 && stack[255] == 2);
    assert(c54_run_until(&cpu, 8) == C54_STOP_DEADLINE);
    assert(cpu.pc == 69 && !cpu.ifr && cpu.retired == 5);

    code[1] = 0xf4e1;
    c54_reset(&cpu, &bus, 0);
    assert(c54_run_until(&cpu, 50) == C54_STOP_DEADLINE);
    assert(cpu.idle == 1 && !cpu.repeat && cpu.retired == 2 && cpu.pc == 2);
}

/* Hardware leaves XPC live. The vector stub supplies the second
 * frame word before FRETE consumes the pair. */
static void far_interrupts(void)
{
    uint16_t code[96] = { [80] = 0x4a1e, [81] = 0xf4e5 }; /* PSHM XPC / FRETE */
    uint16_t stack[256] = { 0 };
    C54Bus bus = { .fetch = { .words = code, .count = 96 },
                   .read[2] = stack, .write[2] = stack };
    for (unsigned kind = 0; kind < 4; ++kind) {
        C54 c;
        bus.fetch.first = (1u + kind) << 16;
        c54_reset(&c, &bus, 0);
        c.xpc = 1 + kind;
        c.imr = 16;
        c.sp = 0x300;
        stack[254] = stack[255] = 0xbeef;
        unsigned resume = 0;
        if (kind == 3) {
            code[0] = 0xf7d4; /* INTR 20 */
            assert(c54_step(&c) == C54_STOP_DEADLINE);
            resume = 1;
        } else {
            if (kind == 2) {
                code[0] = 0xf4e1;
                assert(c54_step(&c) == C54_STOP_DEADLINE && c.idle);
                resume = 1;
            }
            if (kind == 1)
                c.ifr = c.imr;
            else
                c54_interrupt(&c, c.imr);
            uint64_t entry = kind == 2 ? 6 : 3;
            assert(c54_run_until(&c, c.cycles + entry) == C54_STOP_DEADLINE);
        }
        assert(!c.idle && !c.ifr && (c.st1 & C54_INTM));
        assert(c.pc == 80 && c.xpc == 1 + kind && c.sp == 0x2ff);
        assert(stack[255] == resume && stack[254] == 0xbeef);
        assert(c54_step(&c) == C54_STOP_DEADLINE);
        assert(c.sp == 0x2fe && stack[254] == 1 + kind);
        assert(c54_step(&c) == C54_STOP_DEADLINE);
        assert(c.sp == 0x300 && !(c.st1 & C54_INTM));
        assert(c.xpc == 1 + kind && c.pc == resume);
    }
}

static void software_events(void)
{
    uint16_t code[] = { 0xf4d1, 0xf7d1, 0xf7e0 };
    uint16_t stack[256] = { 0 };
    C54Bus bus = { .fetch = { .words = code, .count = 3 }, .write = { [1] = stack } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ifr = 2;
    cpu.pmst = 0xff80;
    cpu.sp = 0x200;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.pc == 0xffc4 && !cpu.st1 && cpu.ifr == 2 && stack[255] == 1);
    cpu.pc = 1;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.pc == 0xffc4 && cpu.st1 == C54_INTM && !cpu.ifr && stack[254] == 2);
    cpu.pc = 2;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.pc == 0xff80 && cpu.st1 == (C54_SXM | C54_XF | C54_INTM));
    assert(cpu.st0 == (C54_C | C54_TC) && cpu.cycles == 9);
}

int main(void)
{
    intm_then_idle();
    idle_and_wake();
    repeat_and_vector();
    far_interrupts();
    software_events();
    return 0;
}
