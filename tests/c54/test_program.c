#include <assert.h>
#include "c54.h"

typedef struct {
    unsigned reads, writes;
    uint32_t address;
    uint16_t value;
} Program;

static uint16_t coefficient(void *context, C54 *cpu, uint32_t addr)
{
    Program *p = context;
    assert(addr == 0xffffu + p->reads && cpu->par == addr);
    return ++p->reads;
}

static void write_word(void *context, C54 *cpu, uint32_t addr, uint16_t value)
{
    Program *p = context;
    assert(addr == cpu->par);
    p->address = addr;
    p->value = value;
    ++p->writes;
}

int main(void)
{
    const uint16_t code[] = {
        0xec01, 0x7e92,       /* read two coefficients across a page */
        0x7d83, 0xa000,       /* MVDP to the current page */
        0x7f83,               /* WRITA to an independent address */
        0xec01, 0x7a93, 0xffff
    };
    uint16_t data[256] = { [16] = 0xfffd };
    Program p = { 0 };
    C54Bus bus = {
        .fetch = { .words = code, .first = 0x20000, .count = 8 },
        .read = { [1] = data }, .write = { [1] = data },
        .context = &p, .read_program = coefficient, .write_program = write_word
    };
    C54 cpu;
    c54_reset(&cpu, &bus, 0);
    cpu.xpc = 2;
    cpu.ar[2] = 0x100;
    cpu.ar[3] = 0x110;
    cpu.acc[0] = 0xffff;
    assert(c54_run_until(&cpu, 7) == C54_STOP_DEADLINE);
    assert(cpu.par == 0x10000 && cpu.acc[0] == 0xffff && cpu.xpc == 2);
    assert(data[0] == 1 && data[1] == 2 && p.reads == 2);
    assert(c54_run_until(&cpu, 8) == C54_STOP_DEADLINE);
    assert(p.address == 0x2a000 && p.value == 0xfffd && p.writes == 1);
    assert(c54_run_until(&cpu, 11) == C54_STOP_DEADLINE);
    assert(p.writes == 1 && cpu.pc == 4);
    cpu.acc[0] = 0x3e000;
    assert(c54_run_until(&cpu, 16) == C54_STOP_DEADLINE);
    assert(p.address == 0x3e000 && cpu.acc[0] == 0x3e000 && p.writes == 2);

    cpu.xpc = 0;
    bus.fetch.first = 0;
    p.reads = 0;
    cpu.acc[0] = 7;
    assert(c54_run_until(&cpu, 21) == C54_STOP_DEADLINE);
    assert(p.reads == 2 && cpu.acc[0] == -2 && cpu.t == 0xfffd);
    assert(cpu.ar[3] == 0x112 && data[17] == 0xfffd && data[18] == 0xfffd);
    return 0;
}
