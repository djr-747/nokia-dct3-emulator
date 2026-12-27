/* Classic 16-bit MSP430. No device memory, clock policy or host services. */
#ifndef DCT3_MSP430_H
#define DCT3_MSP430_H

#include <stdbool.h>
#include <stdint.h>

enum {
    MSP430_PC = 0, MSP430_SP = 1, MSP430_SR = 2, MSP430_CG = 3,
    MSP430_C = 0x01, MSP430_Z = 0x02, MSP430_N = 0x04, MSP430_GIE = 0x08,
    MSP430_CPUOFF = 0x10, MSP430_OSCOFF = 0x20, MSP430_SCG0 = 0x40,
    MSP430_SCG1 = 0x80, MSP430_V = 0x100,
    MSP430_NMI_VECTOR = 0xfffc, MSP430_RESET_VECTOR = 0xfffe
};

typedef enum {
    MSP430_MOV, MSP430_ADD, MSP430_ADDC, MSP430_SUBC, MSP430_SUB, MSP430_CMP,
    MSP430_DADD, MSP430_BIT, MSP430_BIC, MSP430_BIS, MSP430_XOR, MSP430_AND,
    MSP430_RRC, MSP430_SWPB, MSP430_RRA, MSP430_SXT, MSP430_PUSH, MSP430_CALL,
    MSP430_RETI, MSP430_JNE, MSP430_JEQ, MSP430_JNC, MSP430_JC, MSP430_JN,
    MSP430_JGE, MSP430_JL, MSP430_JMP, MSP430_OP_COUNT
} Msp430Op;

typedef enum {
    MSP430_REG, MSP430_INDEXED, MSP430_SYMBOLIC, MSP430_ABSOLUTE,
    MSP430_INDIRECT, MSP430_AUTOINC, MSP430_IMMEDIATE, MSP430_CONSTANT
} Msp430Mode;

typedef struct {
    /* Keep a decoded word small enough for the per-CPU opcode cache. */
    uint8_t op;                 /* Msp430Op */
    uint8_t src_mode, dst_mode; /* Msp430Mode */
    uint8_t src, dst, words, cycles;
    bool byte;
    int16_t displacement; /* jumps, in bytes relative to the following word */
    uint16_t constant;    /* R2/R3 generator, before byte truncation */
} Msp430Instruction;

/* Pure decode of the first word. No speculative extension or peripheral reads.
 * Constant generation uses register timing. Undefined instructions fail. */
bool msp430_decode(uint16_t word, Msp430Instruction *out);

typedef enum {
    MSP430_FETCH, MSP430_READ8, MSP430_READ16, MSP430_WRITE8, MSP430_WRITE16
} Msp430Access;

/* Optional, discardable decoder state. Tags are fetched opcodes, never
 * addresses. A RAM store or program replacement needs no invalidation.
 * Zero-initialize before first use. */
typedef struct {
    struct { uint16_t tag; Msp430Instruction ins; } line[256];
} Msp430Cache;

/* Each callback is one bus transaction. Addresses are bytes, words arrive
 * aligned and in host integer order. The device handles little-endian storage.
 * Return false to stop on an inaccessible location. A missing callback
 * faults on any access outside the supplied direct memory mappings.
 *
 * Devices may supply even-aligned ranges of ordinary little-endian memory.
 * Read/fetch of ROM and all RAM accesses then go directly to the bytes.
 * Use the callback alone when observing every transfer or mapping MMIO. */
typedef struct {
    void *context;
    bool (*transfer)(void *context, Msp430Access access, uint16_t address, uint16_t *value);
    Msp430Cache *cache;
    const uint8_t *rom;
    uint8_t *ram;
    uint16_t rom_base, ram_base;
    unsigned rom_size, ram_size;
} Msp430Bus;

typedef enum {
    MSP430_OK, MSP430_SLEEP, MSP430_MASKED, MSP430_ILLEGAL, MSP430_BUS_FAULT
} Msp430Result;

typedef struct {
    uint16_t r[16];
    uint64_t cycles; /* MCLKs charged by reset, instructions and interrupt entry */
    Msp430Result fault;
    Msp430Access access;
    uint16_t address, opcode;
} Msp430;

/* Faults are sticky until reset. The PC stays at the unissued instruction.
 * Completed bus transactions, including MMIO reads, cannot be rolled back.
 * State has no pointers and may be copied between instruction boundaries. */
Msp430Result msp430_reset(Msp430 *cpu, const Msp430Bus *bus);
Msp430Result msp430_step(Msp430 *cpu, const Msp430Bus *bus);
/* The peripheral arbiter selects an even vector address and clears the
 * corresponding single-source flag only after successful acceptance. */
Msp430Result msp430_interrupt(Msp430 *cpu, const Msp430Bus *bus, uint16_t vector);

#endif
