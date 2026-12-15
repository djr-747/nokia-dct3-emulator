/* Logic operands are zero extended regardless of SXM. */
issue_AND:
    cpu->acc[d] &= scalar_smem(cpu, word, extra);
    break;
issue_OR:
    cpu->acc[d] |= scalar_smem(cpu, word, extra);
    break;
issue_XOR:
    cpu->acc[d] ^= scalar_smem(cpu, word, extra);
    break;
issue_AND_K:
issue_AND_K16:
    cpu->acc[d] = cpu->acc[s] & ((int64_t)literal << (op == D_AND_K16 ? 16 : word & 15));
    break;
issue_OR_K:
issue_OR_K16:
    cpu->acc[d] = cpu->acc[s] | ((int64_t)literal << (op == D_OR_K16 ? 16 : word & 15));
    break;
issue_XOR_K:
issue_XOR_K16:
    cpu->acc[d] = cpu->acc[s] ^ ((int64_t)literal << (op == D_XOR_K16 ? 16 : word & 15));
    break;
issue_AND_A:
    cpu->acc[d] &= c54_shift(cpu->acc[s], c54_shift5(word), false);
    break;
issue_OR_A:
    cpu->acc[d] |= c54_shift(cpu->acc[s], c54_shift5(word), false);
    break;
issue_XOR_A:
    cpu->acc[d] ^= c54_shift(cpu->acc[s], c54_shift5(word), false);
    break;
issue_ANDM:
issue_ORM:
issue_XORM: {
    uint16_t addr = c54_address(cpu, word, extra, 1);
    uint16_t old = read_cycle(cpu, addr, true);
    uint16_t result = op == D_ANDM ? old & literal :
                      op == D_ORM ? old | literal : old ^ literal;
    dwrite(cpu, addr, result);
    break;
}
issue_CMPL:
    cpu->acc[d] = ~cpu->acc[s];
    break;
issue_BIT: {
    uint16_t x = dread(cpu, c54_xy(cpu, word >> 4));
    c54_flag(cpu, C54_TC, x & (0x8000u >> (word & 15)));
    break;
}
issue_BITT:
    c54_flag(cpu, C54_TC, smem(cpu, word, extra) & (0x8000u >> (cpu->t & 15)));
    break;
issue_BITF:
    c54_flag(cpu, C54_TC, scalar_smem(cpu, word, extra) & literal);
    break;
issue_CMPM:
    c54_flag(cpu, C54_TC, scalar_smem(cpu, word, extra) == literal);
    break;
issue_CMPR: {
    unsigned x = cpu->ar[word & 7], y = cpu->ar[0];
    unsigned cc = (word >> 8) & 3;
    c54_flag(cpu, C54_TC, cc == 0 ? x == y : cc == 1 ? x < y :
                          cc == 2 ? x > y : x != y);
    break;
}
