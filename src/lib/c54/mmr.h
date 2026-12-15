#ifndef C54_MMR_H
#define C54_MMR_H

#include "alu.h"

/* SPRU131G Table 3-3 (section 3.3.4): accumulators are three 16-bit MMR
 * slices, with only the low eight bits of AG/BG belonging to the 40-bit value. */
static inline uint16_t c54_mmr_acc_read(const C54 *cpu, unsigned acc,
                                        unsigned shift, uint64_t field_mask)
{
    uint64_t bits = (uint64_t)cpu->acc[acc] & C54_MASK40;
    return (uint16_t)((bits >> shift) & field_mask);
}

static inline void c54_mmr_acc_write(C54 *cpu, unsigned acc, unsigned shift,
                                     uint64_t field_mask, uint16_t value)
{
    uint64_t mask = field_mask << shift;
    uint64_t bits = (uint64_t)cpu->acc[acc] & C54_MASK40;
    bits = (bits & ~mask) | (((uint64_t)value << shift) & mask);
    cpu->acc[acc] = c54_s40(bits);
}

/* Address is the data-page-0 MMR offset, not an arbitrary memory alias.
 * Reserved/test and peripheral registers are left to the owning chip. */
static inline bool c54_mmr_read(const C54 *cpu, uint16_t address, uint16_t *value)
{
    switch (address) {
    case 0x00: *value = cpu->imr; return true;
    case 0x01: *value = cpu->ifr; return true;
    case 0x06: *value = cpu->st0; return true;
    case 0x07: *value = cpu->st1 & 0xfbffu; return true; /* bit 10 reads as 0 */
    case 0x08: *value = c54_mmr_acc_read(cpu, 0, 0, 0xffffu); return true; /* AL */
    case 0x09: *value = c54_mmr_acc_read(cpu, 0, 16, 0xffffu); return true; /* AH */
    case 0x0a: *value = c54_mmr_acc_read(cpu, 0, 32, 0x00ffu); return true; /* AG */
    case 0x0b: *value = c54_mmr_acc_read(cpu, 1, 0, 0xffffu); return true; /* BL */
    case 0x0c: *value = c54_mmr_acc_read(cpu, 1, 16, 0xffffu); return true; /* BH */
    case 0x0d: *value = c54_mmr_acc_read(cpu, 1, 32, 0x00ffu); return true; /* BG */
    case 0x0e: *value = cpu->t; return true;
    case 0x0f: *value = cpu->trn; return true;
    case 0x10: case 0x11: case 0x12: case 0x13:
    case 0x14: case 0x15: case 0x16: case 0x17:
        *value = cpu->ar[address - 0x10u]; return true;
    case 0x18: *value = cpu->sp; return true;
    case 0x19: *value = cpu->bk; return true;
    case 0x1a: *value = cpu->brc; return true;
    case 0x1b: *value = cpu->rsa; return true;
    case 0x1c: *value = cpu->rea; return true;
    case 0x1d: *value = cpu->pmst; return true;
    case 0x1e: *value = cpu->xpc; return true; /* XPC only on extended-address parts */
    default: return false; /* 2-5 and 1f are reserved/test locations */
    }
}

static inline bool c54_mmr_write(C54 *cpu, uint16_t address, uint16_t value)
{
    switch (address) {
    case 0x00: cpu->imr = value; return true;
    case 0x01:
        /* IFR is write-one-to-clear (SPRU131G section 6.10). */
        cpu->ifr &= (uint16_t)~value;
        return true;
    case 0x06: cpu->st0 = value; return true;
    case 0x07: {
        /* Table 4-2. Bit 10 is reserved. A memory write cannot set INTM. */
        cpu->st1 = (uint16_t)(value & 0xfbffu & (cpu->st1 | ~C54_INTM));
        return true;
    }
    case 0x08: c54_mmr_acc_write(cpu, 0, 0, 0xffffu, value); return true; /* AL */
    case 0x09: c54_mmr_acc_write(cpu, 0, 16, 0xffffu, value); return true; /* AH */
    case 0x0a: c54_mmr_acc_write(cpu, 0, 32, 0x00ffu, value); return true; /* AG */
    case 0x0b: c54_mmr_acc_write(cpu, 1, 0, 0xffffu, value); return true; /* BL */
    case 0x0c: c54_mmr_acc_write(cpu, 1, 16, 0xffffu, value); return true; /* BH */
    case 0x0d: c54_mmr_acc_write(cpu, 1, 32, 0x00ffu, value); return true; /* BG */
    case 0x0e: cpu->t = value; return true;
    case 0x0f: cpu->trn = value; return true;
    case 0x10: case 0x11: case 0x12: case 0x13:
    case 0x14: case 0x15: case 0x16: case 0x17:
        cpu->ar[address - 0x10u] = value; return true;
    case 0x18: cpu->sp = value; return true;
    case 0x19: cpu->bk = value; return true;
    case 0x1a: cpu->brc = value; return true;
    case 0x1b: cpu->rsa = value; return true;
    case 0x1c: cpu->rea = value; return true;
    case 0x1d: cpu->pmst = value; return true;
    case 0x1e: cpu->xpc = value & 0x7fu; return true; /* XPC only on extended-address parts */
    default: return false;
    }
}

#endif
