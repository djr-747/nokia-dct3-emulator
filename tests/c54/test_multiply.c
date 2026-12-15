#include <assert.h>
#include "c54.h"

static void dual_read(void)
{
    const uint16_t code[] = {
        0xb189, /* MAC *AR2+, *AR3+, A, B */
        0xb884, /* MAS *AR2+, *AR2-, A */
        0xa609, /* MACSU *AR2, *AR3+, A */
    };
    uint16_t data[256] = { [1] = 0xfffc, [2] = 3, [3] = 0xffff,
                           [10] = 7, [11] = 0xfffe };
    const C54Bus bus = { .fetch = { .words = code, .count = 3 },
                         .read = { [1] = data } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.st0 = C54_C;
    cpu.ar[2] = 0x101;
    cpu.ar[3] = 0x10a;
    cpu.acc[0] = 5;
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.t == 0xfffc && cpu.acc[0] == 5 && cpu.acc[1] == -23);
    assert(cpu.ar[2] == 0x102 && cpu.ar[3] == 0x10b);
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(cpu.t == 3 && cpu.acc[0] == -4 && cpu.ar[2] == 0x103);
    assert(c54_run_until(&cpu, 3) == C54_STOP_DEADLINE);
    assert(cpu.t == 0xffff && cpu.acc[0] == -131074 && cpu.st0 == C54_C);
    assert(cpu.ar[2] == 0x103 && cpu.ar[3] == 0x10c);
}

static void fractional_limits(void)
{
    const uint16_t code[] = { 0x2881, 0x2181, 0xf166, 1 };
    uint16_t data[256] = { [4] = 0x8000 };
    const C54Bus bus = { .fetch = { .words = code, .count = 4 },
                         .read = { [1] = data } };
    for (unsigned smul = 0; smul < 2; ++smul) {
        C54 cpu;
        c54_reset(&cpu, &bus, 0);
        cpu.pmst = smul ? C54_SMUL : 0;
        cpu.st1 = C54_FRCT | C54_OVM;
        cpu.ar[1] = 0x104;
        cpu.t = 0x8000;
        cpu.acc[0] = -1;
        assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
        assert(cpu.acc[0] == INT32_MAX - (int)smul);
        assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
        assert(cpu.acc[1] == INT32_MAX && (cpu.st0 & C54_OVB));
        assert(c54_run_until(&cpu, 4) == C54_STOP_DEADLINE);
        assert(cpu.acc[1] == -65536 && (cpu.st0 & C54_OVB));
    }
}

static void rounded_and_unsigned(void)
{
    const uint16_t code[] = { 0x2281, 0x2581 };
    const C54Bus bus = { .fetch = { .words = code, .count = 2 },
                         .open_data = 0xfffe };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[1] = 0x100;
    cpu.t = 0xc000;
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 65536 && cpu.t == 0xc000);
    assert(c54_run_until(&cpu, 2) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == INT64_C(0xc000) * 0xfffe && (cpu.st0 & C54_OVB));
}

static void high_part_and_square(void)
{
    const uint16_t code[] = {
        0x3192, 0x3592, 0x3392, 0xf789, 0xf58d, 0x2692, 0x3892, 0x3a92
    };
    const uint16_t data[256] = { 3, 2, 1, 0xfffc, 5, 6 };
    const C54Bus bus = { .fetch = { code, 8, 0 }, .read = { [1] = data } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = 0x100;
    /* A(32:16) is +32768 here, where a signed 16-bit high word is negative. */
    cpu.acc[0] = INT64_C(0x80000000);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == 0x18000 && cpu.t == 3);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == 0x28000 && cpu.t == 2);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == 0x20000 && cpu.t == 1);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.acc[1] == 0x30000);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == 0x40000000 && cpu.t == 1);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 16 && cpu.t == 0xfffc);
    assert(c54_run_until(&cpu, 8) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == 5 && cpu.t == 6 && cpu.ar[2] == 0x106);

    cpu.pc = 0;
    cpu.acc[0] = -INT64_C(0x100000000);
    cpu.ar[2] = 0x100;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == -0x30000 && cpu.t == 3);
}

int main(void)
{
    high_part_and_square();
    dual_read();
    fractional_limits();
    rounded_and_unsigned();
    return 0;
}
