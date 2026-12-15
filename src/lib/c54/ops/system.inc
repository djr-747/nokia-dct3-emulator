issue_IDLE:
    /* K is encoded in the order 1, 3, 2. A pending source can release
     * the wait before the four entry clocks have finished. */
    if (!(cpu->imr & cpu->ifr) && !cpu->nmi)
        cpu->idle = s ? 2 : d ? 3 : 1;
    cpu->repeat = cpu->repeat_cached = 0;
    cost = 4;
    if (cpu->idle >= 2 && cpu->bus->stop_on_deep_idle && cpu->limit - cpu->cycles > cost)
        c54_end_grant(cpu, cpu->cycles + cost);
    break;
issue_INTR:
issue_TRAP: {
    unsigned vector = word & 31u;
    enter_isr(cpu, next);
    if (op == D_INTR) {
        cpu->st1 |= C54_INTM;
        for (unsigned line = 0; line < 16; ++line)
            if (vector_for(cpu, line) == vector)
                cpu->ifr &= ~(1u << line);
    }
    next = vector_pc(cpu, vector);
    cost = 3;
    break;
}
issue_RESET:
    /* Software reset keeps the current vector base and chip configuration. */
    cpu->st0 = C54_TC | C54_C;
    cpu->st1 = C54_INTM | C54_SXM | C54_XF;
    cpu->ifr = 0;
    cpu->repeat = cpu->repeat_cached = 0;
    cpu->intm_guard = cpu->xc = cpu->delay = 0;
    next = vector_pc(cpu, 0);
    cost = 3;
    break;
