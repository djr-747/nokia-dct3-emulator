#include "msp430.h"
#include "alu.h"
#include <stddef.h>

/* Bus side effects are issued once. Keep register changes local until all
 * accesses succeed so the faulting instruction remains inspectable. */
typedef struct {
    const Msp430Bus *bus;
    Msp430 *cpu;
    uint16_t r[16];
} Execution;

typedef struct {
    uint16_t address;
    bool memory;
} Operand;

/* Keep width, direction and addressing mode visible to the optimizer
 * through the operand helpers. No device or program-specific opcodes. */
#if defined(__GNUC__) || defined(__clang__)
#define MSP430_INLINE static inline __attribute__((always_inline))
#else
#define MSP430_INLINE static inline
#endif

MSP430_INLINE bool access_bus(Execution *e, Msp430Access access, uint16_t address, uint16_t *value)
{
    const Msp430Bus *bus = e->bus;
    const bool byte = access == MSP430_READ8 || access == MSP430_WRITE8;
    const bool write = access == MSP430_WRITE8 || access == MSP430_WRITE16;
    if (!byte)
        address &= 0xfffe;
    unsigned offset = (unsigned)address - bus->rom_base;
    if (!write && offset < bus->rom_size && (byte || offset + 1 < bus->rom_size)) {
        const uint8_t *p = bus->rom + offset;
        *value = byte ? *p : p[0] | (uint16_t)(p[1] << 8);
        return true;
    }
    offset = (unsigned)address - bus->ram_base;
    if (offset < bus->ram_size && (byte || offset + 1 < bus->ram_size)) {
        uint8_t *p = bus->ram + offset;
        if (write) {
            p[0] = (uint8_t)*value;
            if (!byte)
                p[1] = (uint8_t)(*value >> 8);
        } else {
            *value = byte ? *p : p[0] | (uint16_t)(p[1] << 8);
        }
        return true;
    }
    if (bus->transfer && bus->transfer(bus->context, access, address, value))
        return true;
    e->cpu->access = access;
    e->cpu->address = address;
    e->cpu->fault = MSP430_BUS_FAULT;
    return false;
}

MSP430_INLINE bool fetch(Execution *e, uint16_t *word)
{
    uint16_t pc = e->r[MSP430_PC];
    e->r[MSP430_PC] += 2;
    return access_bus(e, MSP430_FETCH, pc, word);
}

MSP430_INLINE bool read_operand(Execution *e, Operand operand, bool byte, uint16_t *value)
{
    if (operand.memory) {
        if (!access_bus(e, byte ? MSP430_READ8 : MSP430_READ16, operand.address, value))
            return false;
    } else {
        *value = e->r[operand.address];
    }
    if (byte)
        *value &= 0xff;
    return true;
}

MSP430_INLINE bool store(Execution *e, Operand operand, bool byte, uint16_t value)
{
    if (byte)
        value &= 0xff;
    if (operand.memory)
        return access_bus(e, byte ? MSP430_WRITE8 : MSP430_WRITE16, operand.address, &value);
    if (operand.address != MSP430_CG)
        e->r[operand.address] = value;
    return true;
}

MSP430_INLINE bool locate(Execution *e, Msp430Mode mode, unsigned reg, Operand *operand)
{
    operand->memory = mode != MSP430_REG;
    if (mode == MSP430_REG) {
        operand->address = (uint16_t)reg;
        return true;
    }
    /* For symbolic operands the base is the address of this particular
     * extension word. A second extension uses a different base. */
    const uint16_t base = mode == MSP430_ABSOLUTE ? 0 : e->r[reg];
    uint16_t offset = 0;
    if (mode != MSP430_INDIRECT && mode != MSP430_AUTOINC && !fetch(e, &offset))
        return false;
    operand->address = (uint16_t)(base + offset);
    return true;
}

MSP430_INLINE bool source(Execution *e, const Msp430Instruction *ins, Operand *operand, uint16_t *value)
{
    if (ins->src_mode == MSP430_CONSTANT) {
        *value = ins->constant;
        return true;
    }
    if (ins->src_mode == MSP430_IMMEDIATE)
        return fetch(e, value);
    if (!locate(e, ins->src_mode, ins->src, operand) ||
        !read_operand(e, *operand, ins->byte, value))
        return false;
    if (ins->src_mode == MSP430_AUTOINC)
        e->r[ins->src] += ins->byte && ins->src != MSP430_SP ? 1 : 2;
    return true;
}

MSP430_INLINE bool push(Execution *e, uint16_t value, bool byte)
{
    e->r[MSP430_SP] -= 2;
    return store(e, (Operand){e->r[MSP430_SP], true}, byte, value);
}

MSP430_INLINE bool pop(Execution *e, uint16_t *value)
{
    const uint16_t address = e->r[MSP430_SP];
    e->r[MSP430_SP] += 2;
    return access_bus(e, MSP430_READ16, address, value);
}

MSP430_INLINE bool execute(Execution *e, const Msp430Instruction *ins)
{
    if (ins->op == MSP430_RETI)
        return pop(e, &e->r[MSP430_SR]) && pop(e, &e->r[MSP430_PC]);

    Operand target = {0};
    uint16_t src, dst = 0;
    if (!source(e, ins, &target, &src))
        return false;
    if (ins->op == MSP430_PUSH)
        return push(e, src, ins->byte);
    if (ins->op == MSP430_CALL) {
        if (!push(e, e->r[MSP430_PC], false))
            return false;
        e->r[MSP430_PC] = src;
        return true;
    }

    if (ins->op <= MSP430_AND) {
        if (!locate(e, ins->dst_mode, ins->dst, &target))
            return false;
        /* A write-only MOV must not acknowledge a peripheral interrupt. */
        if (ins->op != MSP430_MOV && !read_operand(e, target, ins->byte, &dst))
            return false;
    }
    uint16_t result = msp430_alu(ins->op, ins->byte, src, dst, &e->r[MSP430_SR]);
    if (ins->op == MSP430_BIT || ins->op == MSP430_CMP)
        return true;
    if (!target.memory && target.address == MSP430_SR && msp430_sets_flags(ins->op))
        result = (result & ~MSP430_FLAGS) | (e->r[MSP430_SR] & MSP430_FLAGS);
    return store(e, target, ins->byte, result);
}

static Execution begin(Msp430 *cpu, const Msp430Bus *bus)
{
    Execution e = {.cpu = cpu, .bus = bus};
    for (unsigned i = 0; i < 16; ++i)
        e.r[i] = cpu->r[i];
    return e;
}

static Msp430Result finish(Execution *e, unsigned cycles)
{
    e->r[MSP430_PC] &= 0xfffe;
    e->r[MSP430_SP] &= 0xfffe;
    e->r[MSP430_SR] &= 0x01ff;
    e->r[MSP430_CG] = 0;
    for (unsigned i = 0; i < 16; ++i)
        e->cpu->r[i] = e->r[i];
    e->cpu->cycles += cycles;
    return MSP430_OK;
}

Msp430Result msp430_reset(Msp430 *cpu, const Msp430Bus *bus)
{
    *cpu = (Msp430){0};
    Execution e = begin(cpu, bus);
    if (!access_bus(&e, MSP430_READ16, MSP430_RESET_VECTOR, &e.r[MSP430_PC]))
        return cpu->fault;
    return finish(&e, 4);
}

static const Msp430Instruction *decode(Msp430Cache *cache, uint16_t opcode,
                                        Msp430Instruction *scratch)
{
    if (!cache)
        return msp430_decode(opcode, scratch) ? scratch : NULL;
    /* Mix the register and operation fields. Word zero is illegal and
     * doubles as the empty tag. Never publish a failed decode. */
    unsigned index = (uint16_t)(opcode * 0x9e37u) >> 8;
    if (!opcode || cache->line[index].tag != opcode) {
        if (!msp430_decode(opcode, scratch))
            return NULL;
        cache->line[index].ins = *scratch;
        cache->line[index].tag = opcode;
    }
    return &cache->line[index].ins;
}

Msp430Result msp430_step(Msp430 *cpu, const Msp430Bus *bus)
{
    if (cpu->fault)
        return cpu->fault;
    if (cpu->r[MSP430_SR] & MSP430_CPUOFF)
        return MSP430_SLEEP;
    Execution e = {.cpu = cpu, .bus = bus};
    Msp430Instruction scratch;
    uint16_t pc = cpu->r[MSP430_PC];
    if (!access_bus(&e, MSP430_FETCH, pc, &cpu->opcode))
        return cpu->fault;
    const Msp430Instruction *ins = decode(bus->cache, cpu->opcode, &scratch);
    if (!ins) {
        cpu->fault = MSP430_ILLEGAL;
        cpu->address = cpu->r[MSP430_PC];
        cpu->access = MSP430_FETCH;
        return cpu->fault;
    }
    /* A branch cannot fault after its fetch and changes PC alone. */
    if (ins->op >= MSP430_JNE) {
        if (msp430_branch(ins->op, cpu->r[MSP430_SR]))
            pc += ins->displacement;
        cpu->r[MSP430_PC] = (pc + 2u) & 0xfffe;
        cpu->cycles += ins->cycles;
        return MSP430_OK;
    }
    e = begin(cpu, bus);
    e.r[MSP430_PC] += 2;
    if (!execute(&e, ins))
        return cpu->fault;
    return finish(&e, ins->cycles);
}

Msp430Result msp430_interrupt(Msp430 *cpu, const Msp430Bus *bus, uint16_t vector)
{
    if (cpu->fault)
        return cpu->fault;
    if ((vector & 1) || vector >= MSP430_RESET_VECTOR ||
        (vector != MSP430_NMI_VECTOR && !(cpu->r[MSP430_SR] & MSP430_GIE)))
        return MSP430_MASKED;
    Execution e = begin(cpu, bus);
    if (!push(&e, e.r[MSP430_PC], false) || !push(&e, e.r[MSP430_SR], false) ||
        !access_bus(&e, MSP430_READ16, vector, &e.r[MSP430_PC]))
        return cpu->fault;
    e.r[MSP430_SR] = 0;
    return finish(&e, 6);
}
