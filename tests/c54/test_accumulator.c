#include <assert.h>
#include "c54.h"

static void check(uint16_t op, int64_t a, int64_t b, uint16_t st0, uint16_t st1,
                  int64_t want, uint16_t flags)
{
    const C54Bus bus = { .fetch = { &op, 1, 0 } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.acc[0] = a;
    cpu.acc[1] = b;
    cpu.st0 = st0;
    cpu.st1 = st1;
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.acc[(op >> 8) & 1] == want);
    assert(cpu.acc[1 - ((op >> 8) & 1)] == ((op & 0x100) ? a : b));
    assert(cpu.st0 == flags && cpu.st1 == st1);
}

static void normalize(int64_t input, int exponent, int64_t result)
{
    const uint16_t code[] = { 0xf48e, 0xf58f };
    const C54Bus bus = { .fetch = { code, 2, 0 } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.acc[0] = input;
    cpu.st1 = C54_SXM;
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(cpu.t == (uint16_t)exponent && cpu.acc[0] == input && cpu.acc[1] == result);
}

int main(void)
{
    const int64_t min40 = -INT64_C(0x8000000000);
    normalize(0, 0, 0);
    normalize(1, 30, 0x40000000);
    normalize(-1, 31, INT32_MIN);
    normalize(-53, 25, -1778384896);
    normalize(min40, -8, INT32_MIN);
    check(0xf585, min40, 2, C54_C, C54_OVM, INT32_MAX, C54_OVB);
    check(0xf584, 0, 2, 0, 0, 0, C54_C);
    check(0xf486, 2, 2, 0, 0, 2, C54_C);
    check(0xf587, -1, 2, C54_C, 0, -1, 0);
    check(0xf59f, -1, 0, 0, 0, 0x7fff, 0);
    check(0xf49f, INT32_MAX, 0, C54_C, C54_OVM, INT32_MAX, C54_C);
    check(0xf483, min40, 0, 0, 0, INT32_MIN, C54_OVA);
    check(0xf583, 1, 2, C54_OVA | C54_OVB, 0, 2, C54_OVA);
    check(0xf491, -1, 0, 0, 0, 0xfffffffe, C54_C);
    check(0xf592, 2, 7, C54_TC | C54_C, 0, 15, C54_TC);
    check(0xf490, 2, 1, C54_C, 0, 0x80000001, 0);
    check(0xf57f, -3, 0, 0, C54_SXM, -2, C54_C);
    check(0xf560, min40, 0, 0, 0, min40, C54_C | C54_OVB);
    check(0xf494, 0, 0, 0, 0, 0, C54_TC);
    check(0xf494, -4095, 1, C54_TC, 0, -8190, 0);
    check(0xf1ff, -3, 0, 0, C54_SXM, 0x7ffffffe, C54_C);
    check(0xf0e0, -1, 1, C54_C, 0, UINT32_MAX, 0);
    return 0;
}
