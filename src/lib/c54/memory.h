#ifndef C54_MEMORY_H
#define C54_MEMORY_H

#include "c54.h"
#include "alu.h"
#include "address.h"
#include "mmr.h"

static inline uint16_t read_cycle(C54 *cpu, uint16_t address, bool final)
{
    const C54Bus *bus = cpu->bus;
    const uint16_t *page = bus->read[address >> 8];
    if (page)
        return page[(uint8_t)address];
    if (final && bus->read_final)
        return bus->read_final(bus->context, cpu, address);
    if (bus->read_data)
        return bus->read_data(bus->context, cpu, address);
    uint16_t value;
    return c54_mmr_read(cpu, address, &value) ? value : bus->open_data;
}

static inline uint16_t dread(C54 *cpu, uint16_t address)
{
    return read_cycle(cpu, address, false);
}

/* A short single-memory repeat drains only at the last operand. A
 * long address always completes the repeat on its first issue. */
static inline uint16_t scalar_smem(C54 *cpu, uint16_t word, uint16_t extra)
{
    uint16_t address = c54_address(cpu, word, extra, 1);
    return read_cycle(cpu, address, cpu->repeat <= 1 || (word & 0xe0u) == 0xe0u);
}

static inline void dwrite(C54 *cpu, uint16_t address, uint16_t value)
{
    const C54Bus *bus = cpu->bus;
    uint16_t *page = bus->write[address >> 8];
    if (page)
        page[(uint8_t)address] = value;
    else if (bus->write_data)
        bus->write_data(bus->context, cpu, address, value);
    else
        c54_mmr_write(cpu, address, value);
}

static inline uint16_t smem(C54 *cpu, uint16_t word, uint16_t extra)
{
    return dread(cpu, c54_address(cpu, word, extra, 1));
}

static inline void store_smem(C54 *cpu, uint16_t word, uint16_t extra, uint16_t value)
{
    dwrite(cpu, c54_address(cpu, word, extra, 1), value);
}

/* DLD/DST place the high word at the addressed location, even when odd. */
static inline int64_t lmem(C54 *cpu, uint16_t word, uint16_t extra)
{
    uint16_t addr = c54_address(cpu, word, extra, 2);
    int64_t high = c54_extend(cpu, dread(cpu, addr));
    return high * 65536 + dread(cpu, addr ^ 1u);
}

static inline void store_lmem(C54 *cpu, uint16_t word, uint16_t extra, uint32_t value)
{
    uint16_t addr = c54_address(cpu, word, extra, 2);
    dwrite(cpu, addr, (uint16_t)(value >> 16));
    dwrite(cpu, addr ^ 1u, (uint16_t)value);
}

/* Explicit MMR operands force page zero independently of CPL and DP. */
static inline uint16_t mmr_address(C54 *cpu, uint16_t word)
{
    if (word & 0x80u)
        return c54_address(cpu, word, 0, 1) & 0x7fu;
    return word & 0x7fu;
}

static inline void c54_push(C54 *cpu, uint16_t value)
{
    dwrite(cpu, --cpu->sp, value);
}

static inline uint16_t c54_pop(C54 *cpu)
{
    uint16_t value = dread(cpu, cpu->sp);
    ++cpu->sp;
    return value;
}

/* READA/WRITA can cross a page without changing the fetch page. */
static inline uint32_t c54_program_operand(C54 *cpu, uint32_t start)
{
    cpu->par = (cpu->repeat_cached ? cpu->par + 1 : start) & 0x7fffffu;
    return cpu->par;
}

static inline uint16_t program_read(C54 *cpu, uint32_t address)
{
    const C54Bus *bus = cpu->bus;
    if (bus->read_program)
        return bus->read_program(bus->context, cpu, address);
    uint32_t offset = address - bus->fetch.first;
    return offset < bus->fetch.count ? bus->fetch.words[offset] : 0xffff;
}

static inline void program_write(C54 *cpu, uint32_t address, uint16_t value)
{
    const C54Bus *bus = cpu->bus;
    if (bus->write_program)
        bus->write_program(bus->context, cpu, address, value);
}

#endif
