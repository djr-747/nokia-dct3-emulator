#ifndef DCT3_MSP430_ALU_H
#define DCT3_MSP430_ALU_H

#include "msp430.h"

enum { MSP430_FLAGS = MSP430_N | MSP430_Z | MSP430_C | MSP430_V };

static inline bool msp430_branch(Msp430Op op, uint16_t sr)
{
    const bool n = sr & MSP430_N, v = sr & MSP430_V;
    switch (op) {
    case MSP430_JNE: return !(sr & MSP430_Z);
    case MSP430_JEQ: return sr & MSP430_Z;
    case MSP430_JNC: return !(sr & MSP430_C);
    case MSP430_JC:  return sr & MSP430_C;
    case MSP430_JN:  return n;
    case MSP430_JGE: return n == v;
    case MSP430_JL:  return n != v;
    default:         return true; /* JMP */
    }
}

static inline bool msp430_sets_flags(Msp430Op op)
{
    return op != MSP430_MOV && op != MSP430_BIC && op != MSP430_BIS && op != MSP430_SWPB;
}

/* The input width applies before the operation. In particular, a negative
 * constant generator operand in byte mode is FF rather than FFFF. */
static inline uint16_t msp430_alu(Msp430Op op, bool byte, uint16_t src,
                                  uint16_t dst, uint16_t *sr)
{
    const uint32_t mask = byte ? 0xff : 0xffff;
    const uint32_t sign = (mask + 1) >> 1;
    const uint32_t a = src & mask, b = dst & mask;
    const bool cin = *sr & MSP430_C;
    bool carry = false, overflow = false;
    uint32_t result = 0;
    switch (op) {
    case MSP430_MOV:
        return (uint16_t)a;
    case MSP430_BIC:
        return (uint16_t)(b & ~a);
    case MSP430_BIS:
        return (uint16_t)(b | a);
    case MSP430_SWPB:
        return (uint16_t)((a << 8) | (a >> 8));
    case MSP430_ADD: case MSP430_ADDC:
        result = b + a + (op == MSP430_ADDC && cin);
        carry = result > mask;
        overflow = (~(a ^ b) & (result ^ b) & sign) != 0;
        break;
    case MSP430_SUB: case MSP430_SUBC: case MSP430_CMP:
        result = b + (mask ^ a) + (op != MSP430_SUBC || cin);
        carry = result > mask; /* no borrow */
        overflow = ((a ^ b) & (result ^ b) & sign) != 0;
        break;
    case MSP430_DADD:
        /* SLAU049F page 3-36 leaves V and non-BCD results undefined.
         * Retain V. Apply one decimal correction per packed digit. */
        overflow = *sr & MSP430_V;
        carry = cin;
        for (unsigned shift = 0; shift < (byte ? 8u : 16u); shift += 4) {
            unsigned digit = ((a >> shift) & 15) + ((b >> shift) & 15) + carry;
            carry = digit > 9;
            if (carry)
                digit += 6;
            result |= (digit & 15u) << shift;
        }
        break;
    case MSP430_XOR:
        result = a ^ b;
        overflow = (a & b & sign) != 0;
        carry = result != 0;
        break;
    case MSP430_BIT: case MSP430_AND:
        result = a & b;
        carry = result != 0;
        break;
    case MSP430_RRC:
        result = (a >> 1) | (cin ? sign : 0);
        carry = a & 1;
        break;
    case MSP430_RRA:
        result = (a >> 1) | (a & sign);
        carry = a & 1;
        break;
    case MSP430_SXT:
        result = a & 0x80 ? (a | 0xff00) : (a & 0xff);
        carry = result != 0;
        break;
    default:
        return 0; /* control instructions are handled by the CPU */
    }
    result &= mask;
    *sr = (uint16_t)((*sr & ~MSP430_FLAGS) | (carry ? MSP430_C : 0) |
                     (result ? 0 : MSP430_Z) | (result & sign ? MSP430_N : 0) |
                     (overflow ? MSP430_V : 0));
    return (uint16_t)result;
}

#endif
