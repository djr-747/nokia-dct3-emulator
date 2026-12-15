issue_ADD:
issue_SUB: {
    int64_t value = c54_extend(cpu, scalar_smem(cpu, word, extra));
    cpu->acc[d] = c54_addsub(cpu, d, cpu->acc[d], value, op == D_SUB, false);
    break;
}
issue_ADDS:
issue_SUBS:
issue_ADDC:
issue_SUBB: {
    unsigned value = scalar_smem(cpu, word, extra);
    if (op == D_ADDC)
        value += !!(cpu->st0 & C54_C);
    if (op == D_SUBB)
        value += !(cpu->st0 & C54_C);
    cpu->acc[d] = c54_addsub(cpu, d, cpu->acc[d], value,
                             op == D_SUBS || op == D_SUBB, false);
    break;
}
issue_ADD_TS:
issue_SUB_TS: {
    int shift = c54_ts(cpu);
    int64_t value = c54_shift_mem(cpu, scalar_smem(cpu, word, extra), shift);
    cpu->acc[d] = c54_addsub(cpu, d, cpu->acc[d], value, op == D_SUB_TS, false);
    break;
}
issue_ADD_16:
issue_SUB_16: {
    int64_t value = c54_shift_mem(cpu, smem(cpu, word, extra), 16);
    cpu->acc[d] = c54_addsub(cpu, d, cpu->acc[s], value, op == D_SUB_16, true);
    break;
}
issue_ADD_K:
issue_SUB_K:
issue_ADD_K16:
issue_SUB_K16: {
    int shift = (op == D_ADD_K16 || op == D_SUB_K16) ? 16 : word & 15u;
    int64_t value = c54_shift_mem(cpu, literal, shift);
    cpu->acc[d] = c54_addsub(cpu, d, cpu->acc[s], value,
                             op == D_SUB_K || op == D_SUB_K16, false);
    break;
}
issue_ADD_A:
issue_SUB_A:
issue_ADD_ASM:
issue_SUB_ASM: {
    int shift = c54_shift5(op == D_ADD_A || op == D_SUB_A ? word : cpu->st1);
    int64_t value = c54_shift(cpu->acc[s], shift, cpu->st1 & C54_SXM);
    cpu->acc[d] = c54_addsub(cpu, d, cpu->acc[d], value,
                             op == D_SUB_A || op == D_SUB_ASM, false);
    break;
}
issue_ADD_X:
issue_SUB_X: {
    uint16_t x = dread(cpu, c54_xy(cpu, word >> 4));
    int64_t value = c54_shift_mem(cpu, x, word & 15u);
    cpu->acc[d] = c54_addsub(cpu, d, cpu->acc[d], value, op == D_SUB_X, false);
    break;
}
issue_ADD_XY:
issue_SUB_XY: {
    uint16_t xa, ya;
    c54_dual(cpu, word, &xa, &ya);
    int64_t x = c54_shift_mem(cpu, dread(cpu, xa), 16);
    int64_t y = c54_shift_mem(cpu, dread(cpu, ya), 16);
    cpu->acc[d] = c54_addsub(cpu, d, x, y, op == D_SUB_XY, false);
    break;
}
issue_ADDM: {
    /* The memory destination is one word. Carry comes from bit 15. */
    uint16_t addr = c54_address(cpu, word, extra, 1);
    uint16_t old = read_cycle(cpu, addr, true);
    uint32_t sum = (uint32_t)old + literal;
    bool carry = sum > UINT16_MAX;
    bool sxm = (cpu->st1 & C54_SXM) != 0;
    bool overflow = sxm ? ((old ^ sum) & (literal ^ sum) & 0x8000) != 0 : carry;
    c54_flag(cpu, C54_C, carry);
    if (overflow) {
        cpu->st0 |= C54_OVA;
        if (cpu->st1 & C54_OVM)
            sum = !sxm ? UINT16_MAX : (old & 0x8000) ? 0x8000 : 0x7fff;
    }
    dwrite(cpu, addr, (uint16_t)sum);
    break;
}
issue_SUBC: {
    /* Division step. Equality emits a quotient bit of one. No OVM clamp. */
    int64_t divisor = c54_shift_mem(cpu, scalar_smem(cpu, word, extra), 15);
    int64_t diff = cpu->acc[d] - divisor;
    c54_flag(cpu, C54_C, (uint32_t)cpu->acc[d] >= (uint32_t)divisor);
    int64_t result = diff >= 0 ? diff * 2 + 1 : cpu->acc[d] * 2;
    if (result > INT32_MAX || result < INT32_MIN)
        cpu->st0 |= d ? C54_OVB : C54_OVA;
    cpu->acc[d] = c54_s40((uint64_t)result);
    break;
}
issue_RSBX:
issue_SSBX: {
    uint16_t *status = s ? &cpu->st1 : &cpu->st0;
    uint16_t bit = (uint16_t)(1u << (word & 15u));
    if (s && bit == C54_INTM)
        cpu->intm_guard = 2;
    if (op == D_SSBX)
        *status |= bit;
    else
        *status &= ~bit;
    break;
}
