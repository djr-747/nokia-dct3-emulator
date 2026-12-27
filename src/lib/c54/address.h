#ifndef C54_ADDRESS_H
#define C54_ADDRESS_H

#include "alu.h"

/* Reverse-carry arithmetic propagates from the most-significant bit toward
 * bit zero, as required by the C54x bit-reversed address modifications. */
static inline uint16_t c54_reverse_carry(uint16_t a, uint16_t b, int subtract)
{
    uint16_t result = 0;
    unsigned carry = 0;
    int bit;

    for (bit = 15; bit >= 0; --bit) {
        unsigned av = (a >> bit) & 1u;
        unsigned bv = (b >> bit) & 1u;
        unsigned out;

        if (subtract) {
            unsigned subtrahend = bv + carry;
            out = (av - subtrahend) & 1u;
            carry = av < subtrahend;
        } else {
            unsigned sum = av + bv + carry;
            out = sum & 1u;
            carry = sum >> 1;
        }
        result |= (uint16_t)(out << bit);
    }
    return result;
}

/* Apply one signed/unsigned step within the BK-sized, power-of-two-aligned
 * circular window. BK=0 disables circular modification. */
static inline uint16_t c54_circular(C54 *cpu, uint16_t address, int32_t step)
{
    if (cpu->bk == 0)
        return (uint16_t)(address + step);

    /* TI's documented placement also works when indexed modulo BK.
     * Keep the current half for a BK-aligned power-of-two buffer. */
    unsigned mask = cpu->bk - 1u;
    if (!(cpu->bk & mask))
        return (uint16_t)((address & ~mask) | ((address + (uint32_t)step) & mask));

    /* For other sizes the enclosing region is the next power of two. */
    mask |= mask >> 1;
    mask |= mask >> 2;
    mask |= mask >> 4;
    mask |= mask >> 8;
    int32_t next = (int32_t)(address & mask) + step;
    if (next >= cpu->bk)
        next -= cpu->bk;
    else if (next < 0)
        next += cpu->bk;

    return (uint16_t)((address & ~mask) + next);
}

/* SPRU131G 7.5.5.1, table 7-9. After a one-clock stack update, a
 * category I direct operand still sees the SP sampled before the update.
 * The stack transfer itself always advances the live SP. Extended shifts,
 * MVKD, MACP, MACD and MVPD form their addresses a clock later (II).
 * MVDM uses an explicit MMR operand and never comes through this path. */
static inline uint16_t c54_direct_sp(const C54 *cpu, uint16_t word)
{
    const C54Sample *last = &cpu->history[(cpu->cycles ^ 1u) & 1u];
    if (!cpu->cycles || last->tag != cpu->cycles || cpu->direct_sp == cpu->sp)
        return cpu->sp;
    unsigned op = word >> 8;
    if (op == 0x6f || op == 0x70 || (op >= 0x78 && op <= 0x7c))
        return cpu->sp;
    return cpu->direct_sp;
}

/* Return an effective data address and apply this mode's AR update. */
static inline uint16_t c54_address(C54 *cpu, uint16_t word,
                                  uint16_t extension, unsigned stride)
{
    unsigned mode;
    unsigned arf;
    unsigned ar;
    uint16_t old;
    uint16_t next;
    int32_t offset;

    if ((word & 0x0080u) == 0) {
        uint16_t dma = word & 0x007fu;
        if (cpu->st1 & C54_CPL)
            return (uint16_t)(c54_direct_sp(cpu, word) + dma);
        return (uint16_t)(((cpu->st0 & C54_DP) << 7) | dma);
    }

    mode = (word >> 3) & 0x0fu;
    arf = word & 7u;
    ar = arf;
    if ((cpu->st1 & C54_CMPT) && mode != 15) {
        if (arf == 0)
            ar = (cpu->st0 & C54_ARP) >> 13;
        else
            cpu->st0 = (uint16_t)((cpu->st0 & (uint16_t)~C54_ARP) | (arf << 13));
    }

    old = cpu->ar[ar];
    switch (mode) {
    case 0:
        return old;
    case 1:
        cpu->ar[ar] = (uint16_t)(old - stride);
        return old;
    case 2:
        cpu->ar[ar] = (uint16_t)(old + stride);
        return old;
    case 3:
        next = (uint16_t)(old + stride);
        cpu->ar[ar] = next;
        return next;
    case 4:
        cpu->ar[ar] = c54_reverse_carry(old, cpu->ar[0], 1);
        return old;
    case 5:
        cpu->ar[ar] = (uint16_t)(old - cpu->ar[0]);
        return old;
    case 6:
        cpu->ar[ar] = (uint16_t)(old + cpu->ar[0]);
        return old;
    case 7:
        cpu->ar[ar] = c54_reverse_carry(old, cpu->ar[0], 0);
        return old;
    case 8:
        cpu->ar[ar] = c54_circular(cpu, old, -(int32_t)stride);
        return old;
    case 9:
        cpu->ar[ar] = c54_circular(cpu, old, -c54_signed(cpu->ar[0]));
        return old;
    case 10:
        cpu->ar[ar] = c54_circular(cpu, old, (int32_t)stride);
        return old;
    case 11:
        cpu->ar[ar] = c54_circular(cpu, old, c54_signed(cpu->ar[0]));
        return old;
    case 12:
        return (uint16_t)(old + extension);
    case 13:
        offset = c54_signed(extension);
        cpu->ar[ar] = (uint16_t)(old + offset);
        return cpu->ar[ar];
    case 14:
        offset = c54_signed(extension);
        cpu->ar[ar] = c54_circular(cpu, old, offset);
        return cpu->ar[ar];
    case 15:
        return extension;
    default:
        return old;
    }
}

/* X and Y use a four-bit field and can address AR2 through AR5. */
static inline uint16_t c54_xy(C54 *cpu, unsigned field)
{
    unsigned ar = 2u + (field & 3u);
    uint16_t addr = cpu->ar[ar];
    switch ((field >> 2) & 3u) {
    case 1: --cpu->ar[ar]; break;
    case 2: ++cpu->ar[ar]; break;
    case 3: cpu->ar[ar] = c54_circular(cpu, addr, c54_signed(cpu->ar[0])); break;
    }
    return addr;
}

/* A shared register uses only Xmod and is advanced just once (SPRU131G 5.5.4). */
static inline void c54_dual(C54 *cpu, uint16_t word, uint16_t *x, uint16_t *y)
{
    const unsigned xf = word >> 4;
    *x = c54_xy(cpu, xf);
    *y = ((xf ^ word) & 3u) ? c54_xy(cpu, word) : *x;
}

#endif
