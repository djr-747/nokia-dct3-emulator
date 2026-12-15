issue_LDM:
    cpu->acc[d] = dread(cpu, mmr_address(cpu, word));
    break;
issue_STLM:
    dwrite(cpu, mmr_address(cpu, word), (uint16_t)c54_store_value(cpu, cpu->acc[d]));
    break;
issue_STM:
    dwrite(cpu, mmr_address(cpu, word), literal);
    break;
issue_MAR:
    (void)c54_address(cpu, word, extra, 1);
    break;
issue_FRAME:
    cpu->sp = (uint16_t)(cpu->sp + (int)((word & 0xffu) ^ 0x80u) - 128);
    break;
issue_PSHD:
issue_PSHM: {
    uint16_t addr = op == D_PSHM ? mmr_address(cpu, word)
                                 : c54_address(cpu, word, extra, 1);
    c54_push(cpu, dread(cpu, addr));
    break;
}
issue_POPD:
issue_POPM: {
    uint16_t addr = op == D_POPM ? mmr_address(cpu, word)
                                 : c54_address(cpu, word, extra, 1);
    uint16_t value = c54_pop(cpu);
    /* SPRU131G 7.5.4, table 7-7. A repeated POPD generates its next
     * address before the popped AR value is available. When the walk
     * reaches its own MMR, the next modification takes precedence. */
    if (op == D_POPD && repeat > 1 && (word & 0x80u) &&
        (word & 0x78u) && (word & 0x78u) < 0x60u) {
        unsigned ar = word & 7u;
        if (!ar && (cpu->st1 & C54_CMPT))
            ar = (cpu->st0 & C54_ARP) >> 13;
        if (addr == 0x10u + ar) {
            uint16_t cursor = cpu->ar[ar];
            dwrite(cpu, addr, value);
            cpu->ar[ar] = cursor;
            break;
        }
    }
    dwrite(cpu, addr, value);
    break;
}
issue_MVDD: {
    uint16_t xa, ya;
    c54_dual(cpu, word, &xa, &ya);
    dwrite(cpu, ya, dread(cpu, xa));
    break;
}
issue_MVMM: {
    unsigned src = (word >> 4) & 15u, dst = word & 15u;
    if (src > 8 || dst > 8)
        return C54_STOP_UNSUPPORTED;
    uint16_t value = src == 8 ? cpu->sp : cpu->ar[src];
    if (dst == 8)
        cpu->sp = value;
    else
        cpu->ar[dst] = value;
    break;
}
issue_MVKD:
issue_MVDM: {
    uint16_t addr = op == D_MVDM ? mmr_address(cpu, word)
                                 : c54_address(cpu, word, extra, 1);
    dwrite(cpu, addr, dread(cpu, literal));
    ++literal;
    break;
}
issue_MVDK:
issue_MVMD: {
    uint16_t addr = op == D_MVMD ? mmr_address(cpu, word)
                                 : c54_address(cpu, word, extra, 1);
    dwrite(cpu, literal, dread(cpu, addr));
    ++literal;
    break;
}
