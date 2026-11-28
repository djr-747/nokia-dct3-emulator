/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Internal C54x accumulator, shifter and ALU result rules. No dispatch,
 * firmware state, host policy or diagnostic controls belong here. */
#ifndef CALYPSO_C54X_ALU_H
#define CALYPSO_C54X_ALU_H

#include "calypso_c54x.h"

/* Sign-extend 40-bit accumulator */
static inline int64_t sext40(int64_t v)
{
    /* Shift the guest sign bit to bit 63 before projecting back to 40 bits. */
    if ((int64_t)UINT64_MAX == -1 && (INT64_MIN >> 1) == INT64_MIN / 2)
        return (int64_t)((uint64_t)v << 24) >> 24;
    int64_t field = (int64_t)((uint64_t)v & ((UINT64_C(1) << 40) - 1u));
    return (field ^ (INT64_C(1) << 39)) - (INT64_C(1) << 39);
}

/* The C54x multiplier sees A(32-16), not merely A(31-16).  That is a
 * signed 17-bit operand: accumulator bit 32 is significant and is the
 * sign bit of the multiplier input. */
static inline int32_t c54x_a_hi17(int64_t value)
{
    uint32_t field = (uint32_t)(((uint64_t)sext40(value) >> 16) & 0x1FFFFu);
    return (field & 0x10000u) ? (int32_t)(field | ~0x1FFFFu)
                              : (int32_t)field;
}

/* Apply the C54x SXM fill rule to a shifted 16-bit operand.  SPRU172C
 * specifies zero-fill above the operand when SXM=0 and sign-fill when SXM=1;
 * this applies to Smem/Xmem arithmetic and LD, including immediate LD.
 * Keep right shifts explicit too: relying on C's implementation-defined signed
 * right shift would make the same instruction host-dependent. */
static inline int64_t c54x_shifted_mem(uint16_t value, int shift, uint16_t st1)
{
    int sxm = (st1 & ST1_SXM) != 0;
    int64_t base = sxm ? (int64_t)(int16_t)value : (int64_t)(uint16_t)value;

    if (shift >= 0)
        return base * ((int64_t)1 << shift);

    unsigned right = (unsigned)(-shift);
    if (!sxm)
        return (int64_t)((uint64_t)(uint16_t)value >> right);
    if (base >= 0)
        return base >> right;
    return -(((-base) + (((int64_t)1 << right) - 1)) >> right);
}

/* C16 dual-lane long arithmetic keeps the high-lane result in accumulator
 * bits 39..16 (a signed 17-bit operation sign-extended to 24 bits).  The low
 * lane remains a 16-bit result.  Keeping this helper separate from the
 * ordinary 32-bit packing prevents a carry/borrow at bit 16 from becoming
 * the sign bit of the whole accumulator. */
static inline uint32_t c54x_c16_hi24(int32_t lhs, int32_t rhs, int add)
{
    int32_t result = lhs + (add ? rhs : -rhs);
    result &= 0x1FFFF;
    if (result & 0x10000)
        result |= ~0x1FFFF;
    return (uint32_t)result & 0xFFFFFFu;
}

/* Saturate 40-bit to 32-bit (OVM mode) */
static inline int64_t sat32(int64_t v)
{
    if (v > 0x7FFFFFFF) return 0x7FFFFFFF;
    if (v < (int64_t)(int32_t)0x80000000) return (int64_t)(int32_t)0x80000000;
    return v;
}

/* SPRU131G 4.2.2: overflow is relative to the signed 32-bit body, even
 * when a previous instruction left significant guard bits. Judge the full
 * intermediate before reducing it to the architectural 40-bit accumulator.
 * Multiplier results use the same saturation but do not alter ALU carry. */
static inline int64_t c54x_acc_result(C54xState *s, int64_t result, bool dst_b)
{
    if (result > INT32_MAX || result < INT32_MIN) {
        s->st0 |= dst_b ? ST0_OVB : ST0_OVA;
        if (s->st1 & ST1_OVM)
            result = sat32(result);
    }
    return sext40(result);
}

/* A TS shift can exceed int64_t's range. Detect body overflow before the
 * unsigned 40-bit shift; never shift a negative signed C value. LD/NORM
 * do not change carry. */
static inline int64_t c54x_acc_shift(C54xState *s, int64_t value,
                                     int shift, bool dst_b)
{
    value = sext40(value);
    if (shift < 0) {
        unsigned right = (unsigned)-shift;
        int64_t result = (s->st1 & ST1_SXM)
            ? (value >= 0 ? value >> right
                         : -(((-value) + ((INT64_C(1) << right) - 1)) >> right))
            : (int64_t)(((uint64_t)value & UINT64_C(0xffffffffff)) >> right);
        return c54x_acc_result(s, result, dst_b);
    }
    bool overflow = value > ((int64_t)INT32_MAX >> shift) ||
                    value < -((INT64_C(1) << 31) >> shift);
    int64_t result = sext40((int64_t)((uint64_t)value << shift));
    if (overflow) {
        s->st0 |= dst_b ? ST0_OVB : ST0_OVA;
        if (s->st1 & ST1_OVM)
            result = value < 0 ? INT32_MIN : INT32_MAX;
    }
    return result;
}

/* Apply the C54x ALU's bit-32 ADD/SUB status and OVM rules.  Ordinary
 * accumulator forms set/clear C on carry/no-carry or no-borrow/borrow; the
 * shift-16 dual-memory forms have their documented one-direction exception
 * and remain handled at their call site.  Overflow flags are sticky. */
static inline int64_t c54x_acc_add_sub(C54xState *s, int64_t lhs,
                                       int64_t rhs, bool subtract,
                                       bool dst_b)
{
    /* lhs is an accumulator or memory value; rhs can be a wider barrel-
     * shifter intermediate and is already sign-projected by its caller. */
    lhs = sext40(lhs);
    uint32_t lhs32 = (uint32_t)lhs;
    uint32_t rhs32 = (uint32_t)rhs;
    int64_t result = subtract ? lhs - rhs : lhs + rhs;

    if (subtract) {
        if (lhs32 < rhs32) s->st0 &= (uint16_t)~ST0_C;
        else               s->st0 |= ST0_C;
    } else {
        if ((uint64_t)lhs32 + (uint64_t)rhs32 > UINT32_MAX)
            s->st0 |= ST0_C;
        else
            s->st0 &= (uint16_t)~ST0_C;
    }
    return c54x_acc_result(s, result, dst_b);
}

#endif
