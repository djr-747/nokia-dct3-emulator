#ifndef TEST_MSP430_FIXTURE_H
#define TEST_MSP430_FIXTURE_H
#include "lib/msp430/msp430.h"
#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

enum { CODE = 0xc000, DATA = 0x210 };

typedef struct {
    Msp430 cpu;
    uint8_t bytes[65536];
    Msp430Bus bus;
    unsigned transfers[5];
    bool deny;
    uint16_t denied;
} TestMachine;

static inline uint16_t word(const TestMachine *m, uint16_t at)
{
    return m->bytes[at] | (uint16_t)(m->bytes[(uint16_t)(at + 1)] << 8);
}

static inline void put(TestMachine *m, uint16_t at, uint16_t value)
{
    m->bytes[at] = (uint8_t)value;
    m->bytes[(uint16_t)(at + 1)] = (uint8_t)(value >> 8);
}

static bool memory(void *context, Msp430Access access, uint16_t at, uint16_t *value)
{
    TestMachine *m = context;
    ++m->transfers[access];
    if (m->deny && m->denied == at)
        return false;
    switch (access) {
    case MSP430_FETCH: case MSP430_READ16:
        assert(!(at & 1));
        *value = word(m, at);
        break;
    case MSP430_READ8:
        *value = m->bytes[at];
        break;
    case MSP430_WRITE16:
        assert(!(at & 1));
        put(m, at, *value);
        break;
    case MSP430_WRITE8:
        m->bytes[at] = (uint8_t)*value;
        break;
    }
    return true;
}

static inline void init(TestMachine *m)
{
    memset(m, 0, sizeof *m);
    m->bus = (Msp430Bus){.context = m, .transfer = memory};
    put(m, MSP430_RESET_VECTOR, CODE);
    assert(msp430_reset(&m->cpu, &m->bus) == MSP430_OK);
    assert(m->cpu.cycles == 4 && m->cpu.r[0] == CODE);
    m->cpu.r[1] = 0x400;
}

static inline void prepare(TestMachine *m, uint16_t opcode, uint16_t sr)
{
    m->cpu.r[0] = CODE;
    m->cpu.r[2] = sr;
    put(m, CODE, opcode);
}

static inline void step(TestMachine *m, unsigned cycles)
{
    const uint64_t before = m->cpu.cycles;
    assert(msp430_step(&m->cpu, &m->bus) == MSP430_OK);
    assert(m->cpu.cycles == before + cycles);
}
#endif
