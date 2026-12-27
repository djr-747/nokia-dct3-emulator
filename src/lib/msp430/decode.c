#include "msp430.h"

_Static_assert(MSP430_OP_COUNT <= UINT8_MAX && MSP430_CONSTANT <= UINT8_MAX,
               "opcode and addressing mode must fit the decoded record");

/* TI SLAU049F, section 3.4, tables 3-14 through 3-16. */
static Msp430Mode indexed(unsigned reg)
{
    if (reg == MSP430_PC)
        return MSP430_SYMBOLIC;
    return reg == MSP430_SR ? MSP430_ABSOLUTE : MSP430_INDEXED;
}

static Msp430Mode source_mode(unsigned reg, unsigned as, uint16_t *constant)
{
    if (reg == MSP430_CG) {
        static const uint16_t generated[] = {0, 1, 2, 0xffff};
        *constant = generated[as];
        return MSP430_CONSTANT;
    }
    if (reg == MSP430_SR && as >= 2) {
        *constant = as == 2 ? 4 : 8;
        return MSP430_CONSTANT;
    }
    if (!as)
        return MSP430_REG;
    if (as == 1)
        return indexed(reg);
    if (as == 2)
        return MSP430_INDIRECT;
    return reg == MSP430_PC ? MSP430_IMMEDIATE : MSP430_AUTOINC;
}

static bool extension(Msp430Mode mode)
{
    return mode == MSP430_INDEXED || mode == MSP430_SYMBOLIC ||
           mode == MSP430_ABSOLUTE || mode == MSP430_IMMEDIATE;
}

static bool single(Msp430Instruction *ins, uint16_t word)
{
    if (word == 0x1300) {
        ins->op = MSP430_RETI;
        ins->cycles = 5;
        return true;
    }
    if (word < 0x1000 || word >= 0x1300)
        return false;
    ins->op = (Msp430Op)(MSP430_RRC + ((word >> 7) & 7));
    if (ins->byte && (ins->op == MSP430_SWPB || ins->op == MSP430_SXT ||
                      ins->op == MSP430_CALL))
        return false;
    ins->src = ins->dst;
    ins->src_mode = source_mode(ins->src, (word >> 4) & 3, &ins->constant);
    const Msp430Mode mode = ins->src_mode;
    ins->words += extension(mode);
    const bool reg = mode == MSP430_REG || mode == MSP430_CONSTANT;
    if (ins->op == MSP430_CALL) {
        ins->cycles = reg || mode == MSP430_INDIRECT ? 4 : 5;
    } else if (ins->op == MSP430_PUSH) {
        ins->cycles = reg ? 3 : (mode == MSP430_INDIRECT || mode == MSP430_IMMEDIATE ? 4 : 5);
    } else {
        if (mode == MSP430_IMMEDIATE || mode == MSP430_CONSTANT)
            return false;
        ins->dst_mode = mode;
        ins->cycles = reg ? 1 : (extension(mode) ? 4 : 3);
    }
    return true;
}

bool msp430_decode(uint16_t word, Msp430Instruction *out)
{
    *out = (Msp430Instruction){.words = 1};
    if ((word & 0xe000) == 0x2000) {
        out->op = (Msp430Op)(MSP430_JNE + ((word >> 10) & 7));
        out->displacement = 2 * ((int)(word & 0x1ff) - (int)(word & 0x200));
        out->cycles = 2;
        return true;
    }
    out->byte = (word & 0x40) != 0;
    out->dst = word & 15;
    if (word < 0x4000)
        return single(out, word);

    out->op = (Msp430Op)((word >> 12) - 4);
    out->src = (word >> 8) & 15;
    out->src_mode = source_mode(out->src, (word >> 4) & 3, &out->constant);
    out->dst_mode = word & 0x80 ? indexed(out->dst) : MSP430_REG;
    out->words += extension(out->src_mode) + extension(out->dst_mode);

    /* A memory-to-PC transfer can overlap the instruction fetch. Indexed
     * and indirect sources already include it, autoincrement does not. */
    switch (out->src_mode) {
    case MSP430_REG: case MSP430_CONSTANT:
        out->cycles = 1;
        break;
    case MSP430_INDIRECT: case MSP430_AUTOINC: case MSP430_IMMEDIATE:
        out->cycles = 2;
        break;
    default:
        out->cycles = 3;
        break;
    }
    if (out->dst_mode != MSP430_REG)
        out->cycles += 3;
    else if (out->dst == MSP430_PC && out->src_mode != MSP430_INDIRECT && out->cycles < 3)
        ++out->cycles;
    return true;
}
