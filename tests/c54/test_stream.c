#include <assert.h>
#include <stddef.h>
#include <string.h>
#include "c54.h"

/* External ROM6 codec vector. Exercise dual arithmetic, stores and both
 * MAX/MIN destinations with the same data under two grant schedules. */
static const uint16_t words[] = {
    0x5d92, 0x5285, 0x5995, 0x8e93, 0x8f94, 0x8096, 0x818e, 0xf486,
    0x4581, 0xf486, 0x8291, 0x1096, 0x118e, 0xf486, 0x1181, 0xf486,
    0x8089, 0x5dd2, 0xf587, 0xf487, 0xf586
};

typedef struct {
    C54 cpu;
    C54Bus bus;
    uint16_t data[16][256];
} Stream;

static void start(Stream *s)
{
    s->bus.fetch = (C54Fetch){ words, sizeof words / sizeof *words, 0 };
    c54_reset(&s->cpu, &s->bus, 0);
    for (unsigned i = 1; i < 16; ++i) {
        s->bus.read[i] = s->bus.write[i] = s->data[i];
        for (unsigned j = 0; j < 256; ++j)
            s->data[i][j] = (uint16_t)(i * 29 + j * 7 - 300);
    }
    for (unsigned i = 1; i <= 6; ++i)
        s->cpu.ar[i] = (4 + i) * 256;
    s->cpu.acc[0] = 0x12345;
    s->cpu.acc[1] = -0x23456;
    s->cpu.st1 = C54_SXM | C54_C16;
}

int main(void)
{
    Stream scalar = {0};
    start(&scalar);
    while (scalar.cpu.pc < scalar.bus.fetch.count) {
        assert(c54_step(&scalar.cpu) == C54_STOP_DEADLINE);
        Stream split = {0};
        start(&split);
        uint64_t end = scalar.cpu.cycles;
        assert(c54_run_until(&split.cpu, end / 2) == C54_STOP_DEADLINE);
        assert(c54_run_until(&split.cpu, end) == C54_STOP_DEADLINE);
        assert(!memcmp(&scalar.cpu, &split.cpu, offsetof(C54, limit)));
        assert(!memcmp(scalar.data, split.data, sizeof scalar.data));
    }
    assert(scalar.cpu.retired == sizeof words / sizeof *words);
    return 0;
}
