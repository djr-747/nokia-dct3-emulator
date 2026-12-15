issue_DADD:
issue_DSUB:
issue_DRSUB: {
    int64_t mem = lmem(cpu, word, extra);
    int64_t acc = cpu->acc[op == D_DADD ? s : d];
    int64_t left = op == D_DRSUB ? mem : acc;
    int64_t right = op == D_DRSUB ? acc : mem;
    bool sub = op != D_DADD;
    cpu->acc[d] = (cpu->st1 & C54_C16) ? c54_pair(cpu, left, right, sub, sub) :
                                         c54_addsub(cpu, d, left, right, sub, false);
    break;
}
issue_DADST:
issue_DSUBT:
issue_DSADT: {
    int64_t mem = lmem(cpu, word, extra);
    int64_t pair = c54_extend(cpu, cpu->t) * 65536 + cpu->t;
    bool sub = op != D_DADST;
    cpu->acc[d] = (cpu->st1 & C54_C16) ? c54_pair(cpu, mem, pair, sub, op != D_DSADT) :
                                         c54_addsub(cpu, d, mem, pair, sub, false);
    break;
}
issue_FIRS:
issue_LMS:
issue_SQDST:
issue_ABDST: {
    uint16_t xa, ya;
    c54_dual(cpu, word, &xa, &ya);
    uint16_t raw_x = dread(cpu, xa);
    uint16_t raw_y = dread(cpu, ya);
    int64_t x = c54_extend(cpu, raw_x) * 65536;
    int64_t y = c54_extend(cpu, raw_y) * 65536;
    int32_t prior = c54_high17(cpu->acc[0]);
    if (op == D_LMS) {
        int64_t product = c54_mac_product(cpu, c54_signed(raw_x), c54_signed(raw_y));
        cpu->acc[0] = c54_addsub(cpu, 0, cpu->acc[0], x + 0x8000, false, true);
        cpu->acc[1] = c54_addsub(cpu, 1, cpu->acc[1], product, false, true);
    } else if (op == D_FIRS) {
        uint32_t pmad = c54_program_operand(cpu, ((uint32_t)cpu->xpc << 16) | literal);
        int32_t coeff = c54_signed(program_read(cpu, pmad));
        int64_t product = c54_mac_product(cpu, prior, coeff);
        cpu->acc[1] = c54_addsub(cpu, 1, cpu->acc[1], product, false, true);
        cpu->acc[0] = c54_addsub(cpu, 0, x, y, false, true);
        if (!cpu->repeat_cached)
            ++cost;
    } else if (op == D_SQDST) {
        cpu->acc[1] = c54_result(cpu, 1, cpu->acc[1] + c54_product(cpu, prior, prior));
        cpu->acc[0] = c54_addsub(cpu, 0, x, y, true, false);
    } else {
        int64_t distance = c54_product(cpu, prior < 0 ? -prior : prior, 1);
        cpu->acc[1] = c54_addsub(cpu, 1, cpu->acc[1], distance, false, true);
        cpu->acc[0] = c54_result(cpu, 0, x - y);
    }
    break;
}
issue_POLY: {
    int64_t coefficient = c54_shift_mem(cpu, smem(cpu, word, extra), 16);
    int64_t product = c54_mac_product(cpu, c54_high17(cpu->acc[0]), c54_signed(cpu->t));
    c54_accumulate(cpu, 0, cpu->acc[1] + product, true);
    cpu->acc[1] = coefficient;
    break;
}
