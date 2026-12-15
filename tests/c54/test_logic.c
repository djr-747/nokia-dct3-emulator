#include <assert.h>
#include "c54.h"

static void logical_shift(void)
{
    const uint16_t code[] = { 0xf1df, 0xf163, 0x8001, 0xf593, 0x1882, 0xf141, 0x8000 };
    const C54Bus bus = { .fetch = { code, 7, 0 }, .open_data = 0xbeef };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.acc[0] = -1;
    cpu.acc[1] = 1;
    cpu.st1 = C54_SXM | C54_OVM;
    cpu.st0 = C54_C;
    cpu.ar[2] = 0x1240;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == INT64_C(0x7ffffffffe));
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == INT64_C(0x80010000));
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.acc[1] == 0);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.acc[0] == 0xbeef);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.acc[1] == 0x1beef);
    assert(cpu.cycles == 7 && cpu.st0 == C54_C);
}

static void memory_and_test(void)
{
    const uint16_t code[] = { 0x6892, 0x8001, 0x69f8, 0x1201, 0x10,
                              0x9680, 0x3482, 0x6182, 0x18, 0x6082, 0x10 };
    uint16_t page[256] = { 0xfefe };
    C54Bus bus = { .fetch = { code, 11, 0 } };
    bus.read[0x12] = bus.write[0x12] = page;
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = 0x1200;
    cpu.t = 0xffff;
    assert(c54_run_until(&cpu, 1) == C54_STOP_DEADLINE);
    assert(page[0] == 0x8000 && cpu.ar[2] == 0x1201);
    assert(c54_run_until(&cpu, 5) == C54_STOP_DEADLINE);
    assert(page[1] == 0x10 && cpu.ar[2] == 0x1201);
    cpu.ar[2] = 0x1200;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.st0 == C54_TC);
    assert(cpu.ar[2] == 0x1201);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && !cpu.st0);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.st0 == C54_TC);
    cpu.st0 = C54_C;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE && cpu.st0 == (C54_C | C54_TC));
    assert(cpu.cycles == 11 && cpu.retired == 6);
}

static void compare_unsigned(void)
{
    const uint16_t code[] = { 0xf4af, 0xf5af, 0xf6af, 0xf7af };
    const C54Bus bus = { .fetch = { code, 4, 0 } };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[7] = 0x8000;
    cpu.ar[0] = 0x7fff;
    for (unsigned i = 0; i < 4; ++i) {
        assert(c54_step(&cpu) == C54_STOP_DEADLINE);
        assert(cpu.st0 == (i >= 2 ? C54_TC : 0));
    }
}

int main(void)
{
    logical_shift();
    memory_and_test();
    compare_unsigned();
    return 0;
}
