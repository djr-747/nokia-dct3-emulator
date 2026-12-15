issue_B:
issue_FB:
issue_BC:
issue_BANZ: {
    bool delayed = (word & 0x200u) != 0;
    bool take = true;
    if (op == D_BC)
        take = c54_condition(cpu, (uint8_t)word, &current);
    else if (op == D_BANZ)
        take = c54_address(cpu, word, extra, 1) != 0;
    if (take) {
        uint8_t page = op == D_FB ? word & 0x7fu : cpu->xpc;
        next = c54_branch(cpu, next, literal, page, delayed);
        if (!delayed)
            cost += 2;
    }
    if (op == D_BC)
        ++cost;
    break;
}
issue_BACC:
issue_FBACC: {
    bool delayed = (word & 0x200u) != 0;
    uint32_t address = (uint32_t)cpu->acc[d];
    uint8_t page = op == D_FBACC ? (address >> 16) & 0x7fu : cpu->xpc;
    next = c54_branch(cpu, next, (uint16_t)address, page, delayed);
    cost = delayed ? 4 : 6;
    break;
}
issue_XC: {
    unsigned count = (word & 0x200u) ? 2 : 1;
    if (c54_condition(cpu, (uint8_t)word, c54_earlier(cpu, 2, &current))) {
        cpu->xc = (uint8_t)count;
    } else {
        cpu->xc = 0;
        next = (uint16_t)(next + count);
        /* A false XC replaces the guarded words with NOPs (SPRU172C).
         * They still occupy any pending branch delay slots. */
        words += count;
        cost += count;
    }
    break;
}
issue_CMPS: {
    uint32_t data = (uint32_t)c54_earlier(cpu, 1, &current)->acc[d];
    uint16_t high = (uint16_t)(data >> 16), low = (uint16_t)data;
    bool take_low = c54_signed(low) >= c54_signed(high);
    store_smem(cpu, word, extra, take_low ? low : high);
    cpu->trn = (uint16_t)((cpu->trn << 1) | take_low);
    cpu->st0 = (cpu->st0 & ~C54_TC) | (take_low ? C54_TC : 0);
    break;
}
