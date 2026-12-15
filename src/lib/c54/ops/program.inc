issue_DELAY:
issue_LTD: {
    uint16_t addr = c54_address(cpu, word, extra, 1);
    uint16_t value = dread(cpu, addr);
    if (op == D_LTD)
        cpu->t = value;
    dwrite(cpu, (uint16_t)(addr + 1), value);
    break;
}
issue_MACD:
issue_MACP: {
    uint32_t pmad = c54_program_operand(cpu, ((uint32_t)cpu->xpc << 16) | literal);
    uint16_t addr = c54_address(cpu, word, extra, 1);
    uint16_t x = dread(cpu, addr);
    uint16_t coef = program_read(cpu, pmad);
    cpu->t = x;
    int64_t product = c54_mac_product(cpu, c54_signed(x), c54_signed(coef));
    cpu->acc[d] = c54_result(cpu, d, cpu->acc[d] + product);
    if (op == D_MACD)
        dwrite(cpu, (uint16_t)(addr + 1), x);
    if (!cpu->repeat_cached)
        ++cost;
    break;
}
issue_MVDP:
issue_MVPD:
issue_READA:
issue_WRITA: {
    bool from_a = op == D_READA || op == D_WRITA;
    uint32_t start = from_a ? (uint32_t)cpu->acc[0]
                            : ((uint32_t)cpu->xpc << 16) | literal;
    uint32_t pmad = c54_program_operand(cpu, start);
    uint16_t addr = c54_address(cpu, word, extra, 1);
    if (op == D_MVPD || op == D_READA)
        dwrite(cpu, addr, program_read(cpu, pmad));
    else
        program_write(cpu, pmad, dread(cpu, addr));
    if (!cpu->repeat_cached)
        cost += from_a ? 4 : op == D_MVDP ? 2 : 1;
    break;
}
