#include <assert.h>
#include "c54.h"

static void memory_shift(void)
{
    const uint16_t code[] = {
        0x9481,               /* LD *AR2+,1,A */
        0x6f92, 0x0d1f,       /* ADD *AR2+,-1,A,B */
        0x6ff8, 0x1020, 0x0e21, /* SUB *(1020h),1,B,A */
        0x6f92, 0x0c5e,       /* LD *AR2+,-2,A */
        0x6f92, 0x0c81,       /* STL A,1,*AR2+ */
        0x6f92, 0x0d7f,       /* STH B,-1,*AR2+ */
    };
    uint16_t page[256] = { 7, 0xfff8, 0xfff0, [0x20] = 1 };
    C54Bus bus = { .fetch = { code, 12, 0 } };
    bus.read[0x10] = bus.write[0x10] = page;
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.st1 = C54_SXM;
    cpu.ar[2] = 0x1000;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.acc[0] == 14);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.acc[1] == 10);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.acc[0] == 8);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.acc[0] == -4);
    cpu.acc[1] = -2;
    assert(c54_run_until(&cpu, 9) == C54_STOP_DEADLINE);
    assert(page[3] == 0xfff8 && cpu.remaining == 1);
    assert(c54_run_until(&cpu, 12) == C54_STOP_DEADLINE);
    assert(page[4] == 0xffff && cpu.ar[2] == 0x1005 && cpu.retired == 6);
}

static void no_partial_access(void)
{
    uint16_t code[] = { 0x6f92, 0x0e40 };
    C54Bus bus = { .fetch = { code, 1, 0 } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    assert(c54_step(&cpu) == C54_STOP_UNMAPPED);
    bus.fetch.count = 2;
    assert(c54_step(&cpu) == C54_STOP_UNSUPPORTED);
    code[1] = 0x0ca0;
    assert(c54_step(&cpu) == C54_STOP_UNSUPPORTED);
    assert(!cpu.ar[2] && !cpu.pc && !cpu.cycles && !cpu.retired);
}

static void overflow_and_store(void)
{
    const uint16_t code[] = { 0xf582, 0x9a81, 0x8492, 0xf541 };
    uint16_t page[256] = { 0 };
    C54Bus bus = { .fetch = { code, 4, 0 } };
    bus.write[1] = page;
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = 0x100;
    cpu.acc[0] = 0x40000000;
    cpu.st1 = C54_SXM | C54_OVM | 1;
    cpu.pmst = C54_SST;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == INT32_MAX && cpu.st0 == C54_OVB);
    cpu.st0 = C54_C;
    assert(c54_run_until(&cpu, 3) == C54_STOP_DEADLINE);
    assert(page[0] == 0x7fff && page[1] == 0xffff && cpu.st0 == C54_C);
    assert(cpu.acc[0] == 0x40000000 && cpu.ar[2] == 0x102);
    cpu.acc[0] = -0x40000001;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == INT32_MIN && cpu.st0 == (C54_C | C54_OVB));
}

int main(void)
{
    memory_shift();
    no_partial_access();
    overflow_and_store();
    return 0;
}
