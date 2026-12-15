#include <assert.h>
#include "c54.h"

typedef struct {
    unsigned reads, writes;
    uint16_t data;
} Port;

static uint16_t read_value(void *ctx, C54 *cpu, uint16_t addr)
{
    Port *port = ctx;
    assert(addr == 0x200 && cpu->cycles == 0 && port->writes == 0);
    ++port->reads;
    return port->data;
}

static void write_value(void *ctx, C54 *cpu, uint16_t addr, uint16_t word)
{
    Port *port = ctx;
    assert(addr == 0x200 && cpu->cycles == 0 && port->reads == 1);
    ++port->writes;
    port->data = word;
}

static void compare_halves(void)
{
    /* CMPS compares signed halves. Ties choose the low word and shift
     * a one into TRN. Neither guard bits nor the old TC select the word. */
    static const struct {
        int64_t acc;
        uint16_t winner;
        unsigned low;
    } cases[] = {
        { 0x23457899, 0x7899, 1 }, { 0, 0, 1 },
        { 0x20001, 2, 0 }, { -0x75edcc, 0x1234, 1 },
        { -32768, 0xffff, 0 }, { -1, 0xffff, 1 },
        { 0x1500020001LL, 2, 0 }, { 0x7fff8000, 0x7fff, 0 }
    };
    uint16_t op, data[256] = { 0 };
    const C54Bus bus = { .fetch = { &op, 1, 0 }, .write[0] = data };
    for (unsigned src = 0; src < 2; ++src) {
        op = 0x8e1f | (src << 8);
        for (unsigned i = 0; i < sizeof cases / sizeof *cases; ++i) {
            C54 c;
            c54_reset(&c, &bus, 0);
            c.acc[src] = cases[i].acc;
            c.trn = 0x4444;
            c.st0 = 1 | (cases[i].low ? 0 : C54_TC);
            data[0x9f] = 0xa5a5;
            assert(c54_step(&c) == C54_STOP_DEADLINE);
            assert(data[0x9f] == cases[i].winner && c.pc == 1);
            assert(c.trn == 0x8888 + cases[i].low);
            assert(!!(c.st0 & C54_TC) == cases[i].low);
        }
    }
}

int main(void)
{
    compare_halves();
    /* For each comparison, expected truth mask for negative, zero, positive. */
    const uint8_t truth[] = { 0, 0, 6, 1, 5, 2, 4, 3 };
    for (unsigned source = 0; source < 4; ++source) {
        for (unsigned code = 0; code < 16; ++code) {
            for (unsigned sign = 0; sign < 3; ++sign) {
                uint16_t op = 0x9c80 | (source << 8) | code;
                Port port = { .data = 0xface };
                const C54Bus bus = { .fetch = { &op, 1, 0 }, .context = &port,
                                     .read_data = read_value, .write_data = write_value };
                C54 cpu;
                c54_reset(&cpu, &bus, 0);
                cpu.acc[0] = 0x34567890;
                cpu.acc[1] = -0x12340000;
                cpu.acc[code >> 3] = ((int)sign - 1) * INT64_C(0x100000000);
                cpu.st1 = C54_SXM | C54_OVM | 31;
                cpu.pmst = C54_SST;
                cpu.st0 = C54_C | C54_OVA;
                cpu.ar[2] = 0x200;
                cpu.t = 0x1188;
                cpu.brc = 0x2244;
                if ((code & 7) < 2) {
                    assert(c54_step(&cpu) == C54_STOP_UNSUPPORTED);
                    assert(!port.reads && !port.writes && cpu.ar[2] == 0x200);
                    continue;
                }
                uint16_t value = source == 0 ? cpu.t : source == 1 ? cpu.brc :
                    (uint16_t)((uint64_t)cpu.acc[source - 2] >> 17);
                uint16_t expected = truth[code & 7] & (1u << sign) ? value : 0xface;
                assert(c54_step(&cpu) == C54_STOP_DEADLINE);
                assert(port.reads == 1 && port.writes == 1 && port.data == expected);
                assert(cpu.ar[2] == 0x201 && cpu.st0 == (C54_C | C54_OVA));
            }
        }
    }
    return 0;
}
