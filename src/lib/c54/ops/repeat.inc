issue_NOP:
    /* A cached NOP has no fetches or operand accesses. Preserve the last
     * two issue samples and let the ordinary tail handle the final NOP,
     * including block wrap, single stepping and grant exhaustion. */
    if (cpu->repeat_cached && repeat > 1 && !delay && !cpu->xc && !cpu->intm_guard) {
        uint64_t room = cpu->limit - cpu->cycles;
        unsigned count = room < repeat ? (unsigned)room : repeat;
        if (count > 1) {
            unsigned skip = count - 1;
            cpu->cycles += skip;
            cpu->retired += skip;
            repeat -= skip;
            current.tag = cpu->cycles;
            cpu->history[(cpu->cycles - 1) & 1u] = current;
            ++current.tag;
        }
    }
    break;
/* SPRU131G sections 6.7 and 6.8. An operand of 0xffff means 65,536 issues. */
issue_RPT:
    repeat = 0;
    cpu->repeat = (uint32_t)smem(cpu, word, extra) + 1u;
    cost += 2;
    break;
issue_RPT_K:
    repeat = 0;
    cpu->repeat = (uint8_t)word + 1u;
    break;
issue_RPTZ:
    cpu->acc[d] = 0;
    /* fall through */
issue_RPT_LK:
    repeat = 0;
    cpu->repeat = (uint32_t)literal + 1u;
    break;
issue_RPTB: {
    bool delayed = (word & 0x200u) != 0;
    cpu->rsa = (uint16_t)(cpu->pc + (delayed ? 4 : 2));
    cpu->rea = literal;
    cpu->st1 |= C54_BRAF;
    cost = delayed ? 2 : 4;
    break;
}
