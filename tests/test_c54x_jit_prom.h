/* Firmware-free fetch geometry for the generated PROM validation path. */
static void seed_jit_prom(C54xState *s, unsigned kind, JitRptbTrace *trace)
{
    const uint16_t pc = 0x9000;
    s->pc = s->rsa = pc;
    s->rea = pc + 2;
    s->pmst = PMST_OVLY;
    s->c542 = true;
    s->prog[pc] = 0x1085; /* LD *AR5,A */
    s->prog[pc + 1] = 0xF586;
    s->prog[pc + 2] = 0x8096;
    for (unsigned i = 3; i < 64; ++i) s->prog[pc + i] = 0xF495;
    if (kind == 18) { s->c542 = false; s->xpc = 1; }
    if (kind == 19) { s->program_page1 = true; s->xpc = 1; }
    if (kind == 20) {
        s->ovly_end = 0xA000;
        for (unsigned i = 0; i < 64; ++i) s->data[pc + i] = s->prog[pc + i];
    }
    if (kind == 21) {
        s->prog[pc] = 0x8096; /* external writer changes the following code */
        s->prog[pc + 1] = 0x1085;
        s->a = 0xF495;
        trace->smc_program = 1;
    }
    if (kind == 22) {
        s->prog[pc] = 0x10E0;
        s->prog[pc + 1] = 0x3100;
        s->rea = pc + 1;
    }
    if (kind == 23) {
        s->prog[pc] = 0x8086;
        s->ar[6] = MMR_PMST;
        s->a = 0; /* OVLY=0 changes this address to the ROM6 bus law. */
    }
    if (kind == 18 || kind == 19)
        for (unsigned i = 0; i < 64; ++i)
            s->prog[0x10000u + pc + i] = s->prog[pc + i];
}
