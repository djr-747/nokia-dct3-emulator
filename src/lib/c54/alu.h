#ifndef C54_ALU_H
#define C54_ALU_H

#include <stdbool.h>
#include "c54.h"

#define C54_SIGN40 (UINT64_C(1) << 39)
#define C54_MASK40 ((C54_SIGN40 << 1) - 1)

/* Keep the eight guard bits, with bit 39 sign extended through the host word. */
static inline int64_t c54_s40(uint64_t value)
{
    return (int64_t)((value & C54_MASK40) ^ C54_SIGN40) - (int64_t)C54_SIGN40;
}

static inline int c54_ts(const C54 *cpu)
{
    return (int)(cpu->t & 31u) - (int)(cpu->t & 32u);
}

static inline int c54_shift5(uint16_t field)
{
    return (int)(field & 15u) - (int)(field & 16u);
}

/* For a negative arithmetic shift, shift the complement of the magnitude
 * bits and invert again. All host shifts have unsigned operands. */
static inline int64_t c54_shift(int64_t value, int shift, bool sxm)
{
    if (shift >= 0)
        return c54_s40((uint64_t)value << shift);
    if (sxm && value < 0)
        return -1 - (int64_t)((uint64_t)(-1 - value) >> -shift);
    return (int64_t)(((uint64_t)value & C54_MASK40) >> -shift);
}

static inline int64_t c54_extend(const C54 *cpu, uint16_t value)
{
    return (cpu->st1 & C54_SXM) ? (int32_t)(value ^ 0x8000u) - 32768 : value;
}

static inline int64_t c54_shift_mem(const C54 *cpu, uint16_t value, int shift)
{
    return c54_shift(c54_extend(cpu, value), shift, (cpu->st1 & C54_SXM) != 0);
}

/* SPRU131G section 4.3.3. SST saturates after shifting. The accumulator
 * and status flags are unchanged on store. */
static inline uint32_t c54_store_value(const C54 *cpu, int64_t value)
{
    if (cpu->pmst & C54_SST) {
        if (!(cpu->st1 & C54_SXM))
            return (uint64_t)value > UINT32_MAX ? UINT32_MAX : (uint32_t)value;
        if (value > INT32_MAX)
            return INT32_MAX;
        if (value < INT32_MIN)
            return (uint32_t)INT32_MIN;
    }
    return (uint32_t)value;
}

static inline int32_t c54_signed(uint16_t word)
{
    return (int32_t)(word ^ 0x8000u) - 32768;
}

/* SPRU131G 4.2.2. Overflow tests the 32-bit result even though 40 bits
 * survive when saturation is disabled. Each accumulator has a sticky flag. */
static inline int64_t c54_result(C54 *cpu, unsigned dst, int64_t value)
{
    if (value > INT32_MAX || value < INT32_MIN) {
        cpu->st0 |= dst ? C54_OVB : C54_OVA;
        if (cpu->st1 & C54_OVM)
            return value < 0 ? INT32_MIN : INT32_MAX;
    }
    return c54_s40((uint64_t)value);
}

/* A(32:16) includes one guard bit, independent of SXM. */
static inline int32_t c54_high17(int64_t value)
{
    uint32_t bits = (uint32_t)((uint64_t)value >> 16) & 0x1ffffu;
    return (int32_t)(bits ^ 0x10000u) - 65536;
}

static inline int64_t c54_product(const C54 *cpu, int32_t x, int32_t y)
{
    int64_t product = (int64_t)x * y;
    return (cpu->st1 & C54_FRCT) ? product * 2 : product;
}

/* Saturate the exceptional fractional product before accumulation when
 * requested, including when subtraction brings the final sum back in range. */
static inline int64_t c54_mac_product(const C54 *cpu, int32_t x, int32_t y)
{
    int64_t product = c54_product(cpu, x, y);
    if (product == INT64_C(0x80000000) && (cpu->pmst & C54_SMUL) &&
        (cpu->st1 & (C54_OVM | C54_FRCT)) == (C54_OVM | C54_FRCT))
        return INT32_MAX;
    return product;
}

static inline void c54_accumulate(C54 *cpu, unsigned dst, int64_t value, bool round)
{
    if (round)
        value = (value + 0x8000) & ~INT64_C(0xffff);
    cpu->acc[dst] = c54_result(cpu, dst, value);
}

static inline void c54_flag(C54 *cpu, unsigned mask, bool set)
{
    cpu->st0 = (uint16_t)((cpu->st0 & ~mask) | (set ? mask : 0));
}

/* C is carry out of bit 31 for addition, and no borrow for subtraction.
 * Only the Smem,16 forms preserve C on a missing carry or borrow. */
static inline int64_t c54_addsub(C54 *cpu, unsigned dst, int64_t left,
                                int64_t right, bool subtract, bool high)
{
    bool carry = subtract ? (uint32_t)left >= (uint32_t)right
                          : (uint32_t)left > UINT32_MAX - (uint32_t)right;
    if (!high || carry != subtract)
        c54_flag(cpu, C54_C, carry);
    return c54_result(cpu, dst, subtract ? left - right : left + right);
}

static inline uint16_t c54_store_shift(const C54 *cpu, unsigned src,
                                       int shift, bool high)
{
    int64_t value = c54_shift(cpu->acc[src], shift, cpu->st1 & C54_SXM);
    return (uint16_t)(c54_store_value(cpu, value) >> (high ? 16 : 0));
}

static inline int64_t c54_clamp32(int64_t value)
{
    return value < INT32_MIN ? INT32_MIN : value > INT32_MAX ? INT32_MAX : value;
}

/* Count redundant sign bits in a 40-bit input, discounted by the eight
 * guards. EXP defines zero separately and -1 has 39 redundant sign bits. */
static inline int c54_exponent(int64_t value)
{
    if (!value)
        return 0;
    uint64_t bits = (uint64_t)(value < 0 ? ~value : value);
    if (!bits)
        return 31;
#if defined(__GNUC__) || defined(__clang__)
    return __builtin_clzll(bits) - __builtin_clzll(1ULL << 30);
#else
    int count = 30;
    while (bits >>= 1)
        --count;
    return count;
#endif
}

/* In C16 the high lane is a signed operation with room for its 17th
 * bit. The low lane wraps in place. DADST and DSADT report whether
 * the low lane stayed in range, with opposite arithmetic signs. */
static inline int64_t c54_pair(C54 *cpu, int64_t x, int64_t y,
                               bool subtract_high, bool subtract_low)
{
    int32_t xh = c54_signed((uint16_t)((uint64_t)x >> 16));
    int32_t yh = c54_signed((uint16_t)((uint64_t)y >> 16));
    int32_t high = subtract_high ? xh - yh : xh + yh;
    int32_t low = (uint16_t)x + (subtract_low ? -(int32_t)(uint16_t)y : (uint16_t)y);
    if (subtract_high || subtract_low)
        c54_flag(cpu, C54_C, (uint32_t)low <= UINT16_MAX);
    return (int64_t)high * 65536 + (uint16_t)low;
}

#endif
