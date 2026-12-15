#include <assert.h>
#include "c54.h"

static void lanes(void)
{
    const uint16_t code[] = { 0x5192, 0x5a92, 0x5f92, 0x5e92, 0x5c92, 0x5892 };
    const uint16_t data[256] = { 0x7fff, 0xffff, 0x8000, 0, 0xffda, 12,
                                 27, 0xffe3, 0x8000, 0, 0x1534, 0x3456 };
    const C54Bus bus = { .fetch = { code, 6, 0 }, .read = { [1] = data } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.st1 = C54_C16 | C54_OVM;
    cpu.ar[2] = 0x100;
    cpu.acc[0] = 0x10002;
    cpu.st0 = C54_C;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == 0x80000001LL && cpu.st0 == C54_C);
    cpu.t = 0xffff;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == -0x8000ffffLL && !cpu.st0);
    cpu.t = 36;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == -74 * 65536 + 48 && cpu.st0 == C54_C);
    cpu.t = 0xffee;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 0x2dffd1 && !cpu.st0);
    cpu.t = 1;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == -0x80000001LL && !cpu.st0);
    cpu.acc[0] = 0x56783933;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == -0x414304dd && cpu.ar[2] == 0x10c && !cpu.st0);
}

static void scalar(void)
{
    const uint16_t code[] = { 0x5a83, 0x5483 };
    const uint16_t data[256] = { 0x3456, 0x1534 };
    const C54Bus bus = { .fetch = { code, 2, 0 }, .read = { [1] = data } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.t = 0x2345;
    cpu.ar[3] = 0x101;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 0x3879579b && !cpu.st0);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 0x23452345 && cpu.st0 == C54_C);
}

static void absolute_distance(void)
{
    const uint16_t code[] = { 0xe389, 0xe384 };
    const uint16_t data[256] = { 0x55, 0xaa };
    const C54Bus bus = { .fetch = { code, 2, 0 }, .read = { [1] = data } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.st1 = C54_SXM;
    cpu.ar[2] = 0x100;
    cpu.ar[3] = 0x101;
    cpu.acc[0] = -0x54330000;
    cpu.t = 5;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == -0x550000 && cpu.acc[1] == 0x5433);
    cpu.st1 |= C54_FRCT;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(!cpu.acc[0] && cpu.acc[1] == 0x54dd && cpu.t == 5);
    assert(cpu.ar[2] == 0x102 && cpu.ar[3] == 0x102);
}

int main(void)
{
    lanes();
    scalar();
    absolute_distance();
    return 0;
}
