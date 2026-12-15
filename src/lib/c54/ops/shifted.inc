issue_LD_X: {
    uint16_t x = dread(cpu, c54_xy(cpu, word >> 4));
    cpu->acc[d] = c54_shift_mem(cpu, x, word & 15u);
    break;
}
issue_LD_A:
issue_LD_ASM_A: {
    int shift = c54_shift5(op == D_LD_A ? word : cpu->st1);
    int64_t value = c54_shift(cpu->acc[s], shift, cpu->st1 & C54_SXM);
    cpu->acc[d] = c54_result(cpu, d, value);
    break;
}
issue_STL_ASM:
issue_STH_ASM: {
    uint16_t value = c54_store_shift(cpu, d, c54_shift5(cpu->st1), op == D_STH_ASM);
    store_smem(cpu, word, extra, value);
    break;
}
issue_STL_X:
issue_STH_X: {
    uint16_t value = c54_store_shift(cpu, d, word & 15u, op == D_STH_X);
    dwrite(cpu, c54_xy(cpu, word >> 4), value);
    break;
}
issue_SHIFT_MEM: {
    /* 6Fxx carries only the address mode. Its final word is
     * 0000 11SD fffk kkkk, with S reserved outside ADD and SUB. */
    unsigned kind = (literal >> 5) & 7;
    unsigned dst = (literal >> 8) & 1;
    unsigned src = (literal >> 9) & 1;
    int shift = c54_shift5(literal);
    if ((literal & 0xfc00) != 0x0c00 || kind > 4 || (src && kind > 1))
        return C54_STOP_UNSUPPORTED;
    if (kind >= 3) {
        uint16_t value = c54_store_shift(cpu, dst, shift, kind == 3);
        store_smem(cpu, word, extra, value);
    } else {
        int64_t value = c54_shift_mem(cpu, smem(cpu, word, extra), shift);
        cpu->acc[dst] = kind == 2 ? value :
            c54_addsub(cpu, dst, cpu->acc[src], value, kind == 1, false);
    }
    break;
}
