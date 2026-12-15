issue_LD_MAC:
issue_LD_MAS: {
    uint16_t xa, ya;
    c54_dual(cpu, word, &xa, &ya);
    int64_t load = c54_shift_mem(cpu, dread(cpu, xa), 16);
    int32_t y = c54_signed(dread(cpu, ya));
    int64_t product = c54_mac_product(cpu, y, c54_signed(cpu->t));
    int64_t base = cpu->acc[d ^ 1];
    cpu->acc[d] = load;
    c54_accumulate(cpu, d ^ 1, op == D_LD_MAC ? base + product : base - product,
                   word & 0x200u);
    break;
}
/* Latch the old accumulator for Y. Both operands may name one address. */
issue_ST_LD:
issue_ST_LD_T: {
    uint16_t xa, ya;
    c54_dual(cpu, word, &xa, &ya);
    uint16_t value = c54_store_shift(cpu, s, c54_shift5(cpu->st1), true);
    uint16_t x = dread(cpu, xa);
    if (op == D_ST_LD)
        cpu->acc[d] = c54_shift_mem(cpu, x, 16);
    else
        cpu->t = x;
    dwrite(cpu, ya, value);
    break;
}
issue_ST_ADD:
issue_ST_SUB: {
    uint16_t xa, ya;
    c54_dual(cpu, word, &xa, &ya);
    uint16_t value = c54_store_shift(cpu, s, c54_shift5(cpu->st1), true);
    int64_t x = c54_shift_mem(cpu, dread(cpu, xa), 16);
    cpu->acc[d] = c54_addsub(cpu, d, x, cpu->acc[d ^ 1], op == D_ST_SUB, false);
    dwrite(cpu, ya, value);
    break;
}
issue_ST_MPY:
issue_ST_MAC:
issue_ST_MAS: {
    uint16_t xa, ya;
    c54_dual(cpu, word, &xa, &ya);
    uint16_t value = c54_store_shift(cpu, s, c54_shift5(cpu->st1), true);
    int32_t x = c54_signed(dread(cpu, xa));
    int32_t t = c54_signed(cpu->t);
    if (op == D_ST_MPY) {
        cpu->acc[d] = c54_result(cpu, d, c54_product(cpu, x, t));
    } else {
        int64_t product = c54_mac_product(cpu, x, t);
        int64_t base = cpu->acc[d];
        c54_accumulate(cpu, d, op == D_ST_MAC ? base + product : base - product,
                       word & 0x400u);
    }
    dwrite(cpu, ya, value);
    break;
}
