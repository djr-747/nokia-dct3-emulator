#include <assert.h>
#include "c54.h"

static void store_alu(void)
{
    const uint16_t code[] = { 0xc089, 0xc489, 0xcb2c, 0xe684 };
    uint16_t data[256] = { 0x33, 0x10, 0x7777 };
    C54Bus bus = { .fetch = { code, 4, 0 } };
    bus.read[1] = bus.write[1] = data;
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = 0x100;
    cpu.ar[3] = 0x110;
    cpu.ar[4] = 0x102;
    cpu.acc[0] = 0x11110000;
    cpu.acc[1] = 0x22220000;
    cpu.st0 = C54_C;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(data[16] == 0x1111 && cpu.acc[0] == 0x22550000 && !cpu.st0);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(data[17] == 0x2255 && cpu.acc[0] == -0x22120000 && !cpu.st0);
    /* Distinct pointers alias the same word. X sees the previous value. */
    cpu.st1 = 1;
    cpu.ar[0] = 1;
    cpu.bk = 8;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == 0x77770000 && data[2] == 0x4444 && cpu.ar[2] == 0x103);
    /* Shared AR with conflicting modifications. Only X advances. */
    data[3] = 0xaabb;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.t == 0xaabb && data[3] == 0xeeee && cpu.ar[2] == 0x104);
}

static void multiply(void)
{
    const uint16_t code[] = { 0xd536, 0xdd99, 0xac01, 0xaa01 };
    uint16_t data[256] = { 0xabcd, 0x4321, [16] = 0x4321 };
    C54Bus bus = { .fetch = { code, 4, 0 } };
    bus.read[1] = bus.write[1] = data;
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.ar[2] = 0x100;
    cpu.ar[3] = 0x101;
    cpu.ar[4] = 0x120;
    cpu.ar[5] = 0x110;
    cpu.acc[0] = 0x111111;
    cpu.acc[1] = 0x1111;
    cpu.t = 0x400;
    cpu.st1 = 5;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(data[32] == 0x222 && cpu.acc[1] == 0x10d0000 && cpu.ar[4] == 0x11f);
    cpu.acc[1] = 0x1111;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(data[1] == 0x222 && cpu.acc[1] == -0x10c0000 && cpu.ar[3] == 0x102);
    data[2] = 0xfffd;
    cpu.st1 = C54_SXM;
    cpu.acc[1] = 0x8000;
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[0] == -0x54330000 && cpu.acc[1] == 0x8c00);
    assert(c54_step(&cpu) == C54_STOP_DEADLINE);
    assert(cpu.acc[1] == 0x10000 && cpu.t == 0x400);
}

int main(void)
{
    store_alu();
    multiply();
    return 0;
}
