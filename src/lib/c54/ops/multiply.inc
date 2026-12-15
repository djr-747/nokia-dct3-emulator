/* The single-memory form uses T. Dual and memory-immediate forms load it. */
issue_MPY:
issue_MAC:
issue_MAS: {
    uint16_t operand = scalar_smem(cpu, word, extra);
    int32_t x = c54_signed(operand), y = c54_signed(cpu->t);
    int64_t value;
    if (op == D_MPY)
        value = c54_product(cpu, x, y);
    else {
        int64_t product = c54_mac_product(cpu, x, y);
        value = op == D_MAC ? cpu->acc[d] + product : cpu->acc[d] - product;
    }
    c54_accumulate(cpu, d, value, word & 0x200u);
    break;
}
issue_MPYA:
issue_MPYA_T:
    if (op == D_MPYA)
        cpu->t = smem(cpu, word, extra);
    cpu->acc[d] = c54_result(cpu, d, c54_product(cpu, c54_high17(cpu->acc[0]),
                                                c54_signed(cpu->t)));
    break;
issue_MACA:
issue_MASA: {
    cpu->t = smem(cpu, word, extra);
    int64_t product = c54_mac_product(cpu, c54_high17(cpu->acc[0]), c54_signed(cpu->t));
    int64_t value = op == D_MACA ? cpu->acc[1] + product : cpu->acc[1] - product;
    c54_accumulate(cpu, 1, value, op == D_MACA && (word & 0x200u));
    break;
}
issue_MACA_T:
issue_MASA_T: {
    int64_t product = c54_mac_product(cpu, c54_high17(cpu->acc[0]), c54_signed(cpu->t));
    int64_t value = op == D_MACA_T ? cpu->acc[s] + product : cpu->acc[s] - product;
    c54_accumulate(cpu, d, value, word & 1u);
    break;
}
issue_SQUR:
issue_SQUR_A: {
    if (op == D_SQUR)
        cpu->t = scalar_smem(cpu, word, extra);
    int32_t x = op == D_SQUR ? c54_signed(cpu->t) : c54_high17(cpu->acc[0]);
    cpu->acc[d] = c54_result(cpu, d, c54_product(cpu, x, x));
    break;
}
issue_SQURA:
issue_SQURS: {
    cpu->t = smem(cpu, word, extra);
    int32_t x = c54_signed(cpu->t);
    int64_t square = c54_product(cpu, x, x);
    cpu->acc[d] = c54_result(cpu, d, op == D_SQURA ? cpu->acc[d] + square :
                                                   cpu->acc[d] - square);
    break;
}
issue_MPYU: {
    uint16_t operand = scalar_smem(cpu, word, extra);
    cpu->acc[d] = c54_result(cpu, d, c54_product(cpu, operand, cpu->t));
    break;
}
issue_MPY_XY:
issue_MACSU:
issue_MAC_XY:
issue_MAS_XY: {
    uint16_t xa, ya;
    c54_dual(cpu, word, &xa, &ya);
    uint16_t x = dread(cpu, xa);
    int32_t y = c54_signed(dread(cpu, ya));
    cpu->t = x;
    if (op == D_MPY_XY) {
        cpu->acc[d] = c54_result(cpu, d, c54_product(cpu, c54_signed(x), y));
    } else if (op == D_MACSU) {
        cpu->acc[d] = c54_result(cpu, d, cpu->acc[d] + c54_product(cpu, x, y));
    } else {
        int64_t product = c54_mac_product(cpu, c54_signed(x), y);
        int64_t base = cpu->acc[(word >> 9) & 1u];
        c54_accumulate(cpu, d, op == D_MAC_XY ? base + product : base - product,
                       word & 0x400u);
    }
    break;
}
issue_MPY_MK:
issue_MPY_K:
    if (op == D_MPY_MK)
        cpu->t = smem(cpu, word, extra);
    cpu->acc[d] = c54_result(cpu, d, c54_product(cpu, c54_signed(cpu->t),
                                                 c54_signed(literal)));
    break;
issue_MAC_MK:
issue_MAC_K: {
    if (op == D_MAC_MK)
        cpu->t = smem(cpu, word, extra);
    int64_t product = c54_mac_product(cpu, c54_signed(cpu->t), c54_signed(literal));
    cpu->acc[d] = c54_result(cpu, d, cpu->acc[(word >> 9) & 1u] + product);
    break;
}
