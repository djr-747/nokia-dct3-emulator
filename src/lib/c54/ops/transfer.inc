/* SPRU172C, chapter 4. D is bit 8 for loads and S is bit 8 for stores. */
issue_STRCD:
issue_SRCCD:
issue_SACCD: {
    /* The X read, write-back and address update occur even on a false test. */
    uint16_t addr = c54_xy(cpu, word >> 4);
    uint16_t value = dread(cpu, addr);
    if (c54_condition(cpu, 0x40u | (word & 15u), &current)) {
        if (op == D_SACCD) {
            int shift = c54_shift5(cpu->st1);
            int64_t result = c54_shift(cpu->acc[d], shift, cpu->st1 & C54_SXM);
            value = (uint16_t)((uint64_t)result >> 16);
        } else {
            value = op == D_STRCD ? cpu->t : cpu->brc;
        }
    }
    dwrite(cpu, addr, value);
    break;
}
issue_LD_K:
    cpu->acc[d] = (uint8_t)word;
    break;
issue_LD_LK:
    cpu->acc[d] = c54_shift_mem(cpu, literal, word & 15u);
    break;
issue_LD_LK16:
    cpu->acc[d] = c54_shift_mem(cpu, literal, 16);
    break;
issue_LD_DP_K:
    cpu->st0 = (cpu->st0 & ~C54_DP) | (word & C54_DP);
    break;
issue_LD_ASM_K:
    cpu->st1 = (cpu->st1 & ~C54_ASM) | (word & C54_ASM);
    break;
issue_LD_ARP_K:
    cpu->st0 = (uint16_t)((cpu->st0 & ~C54_ARP) | ((word & 7u) << 13));
    break;
issue_LD:
    cpu->acc[d] = c54_extend(cpu, scalar_smem(cpu, word, extra));
    break;
issue_LDU:
    cpu->acc[d] = scalar_smem(cpu, word, extra);
    break;
issue_LD_TS: {
    int shift = c54_ts(cpu);
    cpu->acc[d] = c54_shift_mem(cpu, scalar_smem(cpu, word, extra), shift);
    break;
}
issue_LD_16:
    cpu->acc[d] = c54_shift_mem(cpu, smem(cpu, word, extra), 16);
    break;
issue_LDR:
    cpu->acc[d] = c54_shift_mem(cpu, scalar_smem(cpu, word, extra), 16) + 0x8000;
    break;
issue_LD_T:
    cpu->t = smem(cpu, word, extra);
    break;
issue_LD_DP: {
    uint16_t value = smem(cpu, word, extra);
    cpu->st0 = (cpu->st0 & ~C54_DP) | (value & C54_DP);
    cost += 2;
    break;
}
issue_LD_ASM: {
    uint16_t value = smem(cpu, word, extra);
    cpu->st1 = (cpu->st1 & ~C54_ASM) | (value & C54_ASM);
    break;
}
issue_DLD:
    cpu->acc[d] = lmem(cpu, word, extra);
    break;
issue_DST:
    store_lmem(cpu, word, extra, c54_store_value(cpu, cpu->acc[d]));
    ++cost;
    break;
issue_STL:
    store_smem(cpu, word, extra, (uint16_t)c54_store_value(cpu, cpu->acc[d]));
    break;
issue_STH:
    store_smem(cpu, word, extra, (uint16_t)(c54_store_value(cpu, cpu->acc[d]) >> 16));
    break;
issue_ST_T:
    store_smem(cpu, word, extra, cpu->t);
    break;
issue_ST_TRN:
    store_smem(cpu, word, extra, cpu->trn);
    break;
issue_ST_LK:
    store_smem(cpu, word, extra, literal);
    break;
