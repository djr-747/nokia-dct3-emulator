issue_ABS:
issue_NEG: {
    int64_t x = cpu->acc[s];
    c54_flag(cpu, C54_C, x == 0);
    cpu->acc[d] = c54_result(cpu, d, (op == D_NEG || x < 0) ? -x : x);
    break;
}
issue_MAX:
issue_MIN: {
    /* A tie selects B, which matters to a subsequent carry test. */
    bool use_b = op == D_MAX ? cpu->acc[0] <= cpu->acc[1] : cpu->acc[0] >= cpu->acc[1];
    c54_flag(cpu, C54_C, use_b);
    cpu->acc[d] = cpu->acc[use_b];
    break;
}
issue_EXP:
    cpu->t = (uint16_t)c54_exponent(cpu->acc[d]);
    break;
issue_NORM: {
    int64_t value = c54_shift(cpu->acc[s], c54_ts(cpu), cpu->st1 & C54_SXM);
    cpu->acc[d] = c54_result(cpu, d, value);
    break;
}
issue_RND: {
    /* RND adds a bias. Unlike a rounded MAC it preserves the low word. */
    int64_t value = cpu->acc[s] + 0x8000;
    cpu->acc[d] = (cpu->st1 & C54_OVM) ? c54_clamp32(value) : c54_s40((uint64_t)value);
    break;
}
issue_SAT: {
    int64_t value = c54_clamp32(cpu->acc[d]);
    c54_flag(cpu, d ? C54_OVB : C54_OVA, cpu->acc[d] != value);
    cpu->acc[d] = value;
    break;
}
issue_ROL:
issue_ROLTC: {
    uint32_t x = (uint32_t)cpu->acc[d];
    unsigned in = !!(cpu->st0 & (op == D_ROL ? C54_C : C54_TC));
    cpu->acc[d] = (x << 1) | in;
    c54_flag(cpu, C54_C, x >> 31);
    break;
}
issue_ROR: {
    uint32_t x = (uint32_t)cpu->acc[d];
    uint32_t in = !!(cpu->st0 & C54_C);
    cpu->acc[d] = (x >> 1) | (in << 31);
    c54_flag(cpu, C54_C, x & 1);
    break;
}
issue_SFTA: {
    int shift = c54_shift5(word);
    int64_t x = cpu->acc[s];
    int carry_bit = shift < 0 ? -shift - 1 : 39 - shift;
    c54_flag(cpu, C54_C, ((uint64_t)x >> carry_bit) & 1u);
    cpu->acc[d] = c54_result(cpu, d, c54_shift(x, shift, cpu->st1 & C54_SXM));
    break;
}
issue_SFTC: {
    uint32_t body = (uint32_t)cpu->acc[d];
    bool done = !cpu->acc[d] || ((body ^ (body << 1)) >> 31);
    c54_flag(cpu, C54_TC, done);
    if (!done)
        cpu->acc[d] = c54_s40((uint64_t)cpu->acc[d] << 1);
    break;
}
issue_SFTL: {
    int shift = c54_shift5(word);
    uint32_t x = (uint32_t)cpu->acc[s];
    int carry_bit = shift < 0 ? -shift - 1 : 32 - shift;
    c54_flag(cpu, C54_C, shift && ((x >> carry_bit) & 1u));
    cpu->acc[d] = shift < 0 ? x >> -shift : x << shift;
    break;
}
