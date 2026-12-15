#include <assert.h>
#include "c54.h"

static void filters(void)
{
    const uint16_t code[] = { 0xe101, 0x3682, 0xe201, 0xe201 };
    uint16_t data[256] = { 0x55, 0xaa };
    const C54Bus bus = { .fetch = { code, 4, 0 }, .read = { [1] = data } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = 0x100;
    cpu.ar[3] = 0x101;
    cpu.st1 = C54_SXM;
    cpu.st0 = C54_C;
    cpu.t = 0x5678;
    cpu.acc[0] = 0x77778888;
    cpu.acc[1] = 0x100;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 0x77cd0888 && cpu.acc[1] == 0x3972);
    assert(cpu.t == 0x5678 && cpu.st0 == C54_C);
    cpu.acc[0] = 0x12340000;
    cpu.acc[1] = 0x10000;
    data[0] = 0x2000;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 0x06270000 && cpu.acc[1] == 0x20000000);
    cpu.acc[0] = 0x7fff0000;
    cpu.acc[1] = 0xf0000000;
    data[0] = 0;
    data[1] = 1;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == -65536 && cpu.acc[1] == 0x12fff0001LL);
    assert(cpu.st0 == C54_OVB);
    data[0] = 2;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 65536 && cpu.acc[1] == 0x12fff0002LL);
    assert(cpu.st0 == (C54_OVB | C54_C) && cpu.t == 0x5678);
}

static void fir_repeat(void)
{
    const uint16_t code[] = { 0xec01, 0xe089, 4, 0xf495, 7, 11 };
    const uint16_t data[256] = { 1, 2, 3, 4 };
    const C54Bus bus = { .fetch = { code, 6, 0 }, .read = { [1] = data } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = 0x100;
    cpu.ar[3] = 0x102;
    cpu.acc[0] = 0x30000;
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == 21 && cpu.acc[0] == 0x40000 && cpu.remaining == 2);
    assert(c54_run_until(&cpu, 5) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == 65 && cpu.acc[0] == 0x60000 && cpu.par == 5);
    assert(cpu.retired == 3 && cpu.pc == 3 && !cpu.repeat && !cpu.t);
}

int main(void)
{
    filters();
    fir_repeat();
    return 0;
}
