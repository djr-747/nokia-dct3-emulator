/* Included by test_c54x_rf_transport.c: ROM6 C54x instruction-contract coverage. */

/* ROM6 3310/3330 sourceword 0x85f1..0x85f5 is RPTB 0x85f4 over the two-word
 * CALL 0x85f6.  BRC=5 means the CALL body (and therefore its callee) executes
 * six times.  Keep the real word layout here: the block boundary is the CALL's
 * operand word, so this catches RPTB accounting that treats the call target or
 * return as a completed block iteration. */
static int rptb_over_two_word_call_test(void)
{
    C54xState batch, split;
    C54xState *states[] = { &batch, &split };

    for (unsigned i = 0; i < sizeof states / sizeof states[0]; i++) {
        C54xState *s = states[i];
        memset(s, 0, sizeof *s);
        s->prog[0x85f1u] = 0xf072u; /* RPTB 0x85f4 */
        s->prog[0x85f2u] = 0x85f4u;
        s->prog[0x85f3u] = 0xf074u; /* CALL 0x85f6 (two words) */
        s->prog[0x85f4u] = 0x85f6u;
        s->prog[0x85f5u] = 0xfc00u; /* outer RET */
        s->prog[0x85f6u] = 0x108au; /* LD *AR2-, A: one call counter */
        s->prog[0x85f7u] = 0xf493u; /* CMPL A */
        s->prog[0x85f8u] = 0x1a8bu; /* OR *AR3-, A */
        s->prog[0x85f9u] = 0x6d8cu; /* MAR *AR4- */
        s->prog[0x85fau] = 0x1c84u; /* XOR *AR4, A */
        s->prog[0x85fbu] = 0x8084u; /* STL A, *AR4 */
        s->prog[0x85fcu] = 0xfc00u; /* callee RET */
        s->prog[0x9000u] = 0xf073u; /* stable return target: B 0x9000 */
        s->prog[0x9001u] = 0x9000u;
        s->pc = 0x85f1u;
        s->sp = 0x2000u;
        s->data[0x2000u] = 0x9000u; /* caller's return address */
        s->ar[2] = 0x1100u;
        s->ar[3] = 0x1200u;
        s->ar[4] = 0x1300u;
        s->brc = 5u;
        s->blob_loaded = true;
        s->running = true;
    }

    /* One block setup, six CALL/callee trips, then the caller's RET.  The
     * second execution crosses the same split inside the repeated-call loop. */
    if (c54x_run(&batch, 50) != 50 ||
        c54x_run(&split, 19) != 19 || c54x_run(&split, 31) != 31) {
        fprintf(stderr,
                "ROM6 RPTB/CALL run budget mismatch batch=%llu split=%llu\n",
                (unsigned long long)batch.insn_count,
                (unsigned long long)split.insn_count);
        return 1;
    }
    for (unsigned i = 0; i < sizeof states / sizeof states[0]; i++) {
        const C54xState *s = states[i];
        if (s->ar[2] != 0x10fau || s->pc != 0x9000u || s->sp != 0x2001u ||
            s->brc != 0u || s->rptb_active || (s->st1 & ST1_BRAF) ||
            s->rsa != 0x85f3u || s->rea != 0x85f4u) {
            fprintf(stderr,
                    "ROM6 RPTB/CALL final state[%u] pc=%04x sp=%04x ret=%04x "
                    "ar2=%04x brc=%04x active=%d st1=%04x rsa=%04x rea=%04x\n",
                    i, (uint16_t)s->pc, s->sp, s->data[0x2000u], s->ar[2],
                    s->brc, s->rptb_active, s->st1, s->rsa, s->rea);
            return 1;
        }
    }
    if (batch.pc != split.pc || batch.sp != split.sp ||
        batch.ar[2] != split.ar[2] || batch.ar[3] != split.ar[3] ||
        batch.ar[4] != split.ar[4] || batch.brc != split.brc ||
        batch.rptb_active != split.rptb_active || batch.st1 != split.st1 ||
        batch.cycles != split.cycles || batch.insn_count != split.insn_count) {
        fprintf(stderr,
                "ROM6 RPTB/CALL split mismatch pc=%04x/%04x sp=%04x/%04x "
                "ar2=%04x/%04x brc=%04x/%04x active=%d/%d st1=%04x/%04x "
                "cycles=%llu/%llu insn=%llu/%llu\n",
                (uint16_t)batch.pc, (uint16_t)split.pc, batch.sp, split.sp,
                batch.ar[2], split.ar[2], batch.brc, split.brc,
                batch.rptb_active, split.rptb_active, batch.st1, split.st1,
                (unsigned long long)batch.cycles,
                (unsigned long long)split.cycles,
                (unsigned long long)batch.insn_count,
                (unsigned long long)split.insn_count);
        return 1;
    }
    return 0;
}

/* ROM6 sourceword 0x860a/0x860b is the carry chain ROR A; ROL B.  TI's
 * semantics rotate the 32-bit body, route the outgoing body bit through C,
 * and clear bits 39:32.  Exercise both carry polarities with guard bits set;
 * split after ROR to ensure the intermediate C survives a run boundary. */
static int rom6_ror_rol_carry_chain_test(void)
{
    static const struct {
        uint32_t a_body;
        uint32_t b_body;
        uint16_t st0;
    } cases[] = {
        { 0x80000001u, 0x80000000u, ST0_TC },
        { 0x00000000u, 0x00000002u, (uint16_t)(ST0_TC | ST0_C) },
    };

    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        C54xState batch, split;
        C54xState *states[] = { &batch, &split };
        uint32_t a_carry = cases[i].a_body & 1u;
        uint32_t b_carry = cases[i].b_body >> 31;
        uint32_t want_a = (cases[i].a_body >> 1) |
                          ((cases[i].st0 & ST0_C) ? 0x80000000u : 0u);
        uint32_t want_b = (cases[i].b_body << 1) | a_carry;
        uint16_t want_st0 = (uint16_t)((cases[i].st0 & (uint16_t)~ST0_C) |
                                       (b_carry ? ST0_C : 0u));

        for (unsigned j = 0; j < sizeof states / sizeof states[0]; j++) {
            C54xState *s = states[j];
            memset(s, 0, sizeof *s);
            s->prog[0x860au] = 0xf490u; /* ROR A */
            s->prog[0x860bu] = 0xf591u; /* ROL B */
            s->pc = 0x860au;
            s->a = (int64_t)(UINT64_C(0xa5) << 32) | cases[i].a_body;
            s->b = (int64_t)(UINT64_C(0x5a) << 32) | cases[i].b_body;
            s->st0 = cases[i].st0;
            s->blob_loaded = true;
            s->running = true;
        }

        if (c54x_run(&batch, 2) != 2 ||
            c54x_run(&split, 1) != 1 || split.st0 !=
                (uint16_t)((cases[i].st0 & (uint16_t)~ST0_C) |
                           (a_carry ? ST0_C : 0u)) ||
            c54x_run(&split, 1) != 1) {
            fprintf(stderr,
                    "ROM6 ROR/ROL run/carry mismatch case=%u batch=%llu split=%llu "
                    "mid-st0=%04x\n", i,
                    (unsigned long long)batch.insn_count,
                    (unsigned long long)split.insn_count, split.st0);
            return 1;
        }
        for (unsigned j = 0; j < sizeof states / sizeof states[0]; j++) {
            const C54xState *s = states[j];
            if ((uint64_t)s->a != want_a || (uint64_t)s->b != want_b ||
                s->st0 != want_st0 ||
                (s->st0 & (uint16_t)~ST0_C) !=
                    (cases[i].st0 & (uint16_t)~ST0_C) || s->pc != 0x860cu) {
                fprintf(stderr,
                        "ROM6 ROR/ROL result case=%u state=%u pc=%04x "
                        "a=%010llx/%08x b=%010llx/%08x st0=%04x/%04x\n",
                        i, j, (uint16_t)s->pc,
                        (unsigned long long)(uint64_t)s->a, want_a,
                        (unsigned long long)(uint64_t)s->b, want_b,
                        s->st0, want_st0);
                return 1;
            }
        }
        if (batch.a != split.a || batch.b != split.b ||
            batch.st0 != split.st0 || batch.pc != split.pc ||
            batch.cycles != split.cycles || batch.insn_count != split.insn_count) {
            fprintf(stderr,
                    "ROM6 ROR/ROL split mismatch case=%u pc=%04x/%04x "
                    "a=%010llx/%010llx b=%010llx/%010llx st0=%04x/%04x\n",
                    i, (uint16_t)batch.pc, (uint16_t)split.pc,
                    (unsigned long long)(uint64_t)batch.a,
                    (unsigned long long)(uint64_t)split.a,
                    (unsigned long long)(uint64_t)batch.b,
                    (unsigned long long)(uint64_t)split.b,
                    batch.st0, split.st0);
            return 1;
        }
    }
    return 0;
}

/* Exercise the exact ROM6 MVDD encodings in a compact 0x8508 test chain: RPT #5; MVDD
 * *AR2+0%,*AR3+ (E5C9); then MVDD *AR3+,*AR2+ (E598) and
 * MVDD *AR4+,*AR2+ (E5A8).  The first move is six transfers, and the source
 * ring deliberately wraps with nonzero BK and AR0. */
static int rom6_mvdd_copy_chain_test(void)
{
    C54xState batch, split;
    C54xState *states[] = { &batch, &split };

    for (unsigned i = 0; i < sizeof states / sizeof states[0]; i++) {
        C54xState *s = states[i];
        memset(s, 0, sizeof *s);
        s->prog[0x8508u] = 0xec05u; /* RPT #5: six executions */
        s->prog[0x8509u] = 0xe5c9u; /* MVDD *AR2+0%, *AR3+ */
        s->prog[0x850au] = 0xe598u; /* MVDD *AR3+, *AR2+ */
        s->prog[0x850bu] = 0xe5a8u; /* MVDD *AR4+, *AR2+ */
        s->pc = 0x8508u;
        s->ar[0] = 2u;
        s->ar[2] = 0x1006u;
        s->ar[3] = 0x2000u;
        s->ar[4] = 0x3000u;
        s->bk = 8u;
        for (unsigned n = 0; n < 8u; n++)
            s->data[0x1000u + n] = (uint16_t)(0xa000u + n);
        for (unsigned n = 0; n < 8u; n++)
            s->data[0x2000u + n] = (uint16_t)(0xd000u + n);
        s->data[0x3000u] = 0xcafeu;
        s->blob_loaded = true;
        s->running = true;
    }

    if (c54x_run(&batch, 9) != 9 ||
        c54x_run(&split, 4) != 4 || c54x_run(&split, 5) != 5) {
        fprintf(stderr,
                "ROM6 MVDD run budget mismatch batch=%llu split=%llu\n",
                (unsigned long long)batch.insn_count,
                (unsigned long long)split.insn_count);
        return 1;
    }

    static const uint16_t copied[] = {
        0xa006u, 0xa000u, 0xa002u, 0xa004u, 0xa006u, 0xa000u
    };
    for (unsigned i = 0; i < sizeof states / sizeof states[0]; i++) {
        const C54xState *s = states[i];
        for (unsigned n = 0; n < sizeof copied / sizeof copied[0]; n++) {
            if (s->data[0x2000u + n] != copied[n]) {
                fprintf(stderr,
                        "ROM6 MVDD E5C9 copy mismatch state=%u word=%u "
                        "got=%04x expected=%04x pc=%04x ar2=%04x ar3=%04x "
                        "rpt=%d/%u data=%04x,%04x,%04x\n",
                        i, n, s->data[0x2000u + n], copied[n],
                        (uint16_t)s->pc, s->ar[2], s->ar[3], s->rpt_active,
                        s->rpt_count, s->data[0x2000u], s->data[0x2001u],
                        s->data[0x2002u]);
                return 1;
            }
        }
        if (s->data[0x1002u] != 0xd006u || s->data[0x1003u] != 0xcafeu ||
            s->ar[0] != 2u || s->bk != 8u || s->ar[2] != 0x1004u ||
            s->ar[3] != 0x2007u || s->ar[4] != 0x3001u ||
            s->pc != 0x850cu || s->rpt_active || s->rpt_count != 0u) {
            fprintf(stderr,
                    "ROM6 MVDD final state[%u] pc=%04x ar0=%04x bk=%04x "
                    "ar2=%04x ar3=%04x ar4=%04x rpt=%d/%u d1002=%04x "
                    "d1003=%04x\n", i, (uint16_t)s->pc, s->ar[0], s->bk,
                    s->ar[2], s->ar[3], s->ar[4], s->rpt_active,
                    s->rpt_count, s->data[0x1002u], s->data[0x1003u]);
            return 1;
        }
    }
    if (batch.pc != split.pc || batch.ar[0] != split.ar[0] ||
        batch.ar[2] != split.ar[2] || batch.ar[3] != split.ar[3] ||
        batch.ar[4] != split.ar[4] || batch.bk != split.bk ||
        batch.rpt_active != split.rpt_active || batch.rpt_count != split.rpt_count ||
        batch.cycles != split.cycles || batch.insn_count != split.insn_count ||
        memcmp(batch.data, split.data, sizeof batch.data) != 0) {
        fprintf(stderr,
                "ROM6 MVDD split mismatch pc=%04x/%04x ar2=%04x/%04x "
                "ar3=%04x/%04x ar4=%04x/%04x cycles=%llu/%llu insn=%llu/%llu\n",
                (uint16_t)batch.pc, (uint16_t)split.pc,
                batch.ar[2], split.ar[2], batch.ar[3], split.ar[3],
                batch.ar[4], split.ar[4],
                (unsigned long long)batch.cycles,
                (unsigned long long)split.cycles,
                (unsigned long long)batch.insn_count,
                (unsigned long long)split.insn_count);
        return 1;
    }
    return 0;
}

/* Runtime disassembly at 0x857b..0x8586 decodes these four two-word forms as
 * shifted STL pairs.  Keep the exact operands: their signed five-bit shifts,
 * accumulator selectors, and AR2/AR3 post-modifiers are all independently
 * significant. */
static int rom6_shifted_stl_pairs_test(void)
{
    C54xState batch, split;
    C54xState *states[] = { &batch, &split };
    const int64_t a_min40 = -(INT64_C(1) << 39);
    const int64_t b_max40 = (INT64_C(1) << 39) - 1;

    for (unsigned i = 0; i < sizeof states / sizeof states[0]; i++) {
        C54xState *s = states[i];
        memset(s, 0, sizeof *s);
        s->prog[0x857bu] = 0x6f92u; /* STL B,-10,*AR2+ */
        s->prog[0x857cu] = 0x0d96u;
        s->prog[0x857du] = 0x6f8au; /* STL A,-10,*AR2- */
        s->prog[0x857eu] = 0x0c96u;
        s->prog[0x857fu] = 0x6f93u; /* STL A,-15,*AR3+ */
        s->prog[0x8580u] = 0x0c91u;
        s->prog[0x8581u] = 0x6f8bu; /* STL B,-15,*AR3- */
        s->prog[0x8582u] = 0x0d91u;
        s->pc = 0x857bu;
        s->ar[2] = 0x3000u;
        s->ar[3] = 0x4000u;
        s->a = a_min40;
        s->b = b_max40;
        s->st0 = (uint16_t)(ST0_C | ST0_TC | ST0_OVA | ST0_OVB);
        s->st1 = (uint16_t)(ST1_INTM | ST1_SXM | ST1_OVM | ST1_C16 | 0x0013u);
        s->data[0x2fffu] = 0xa55au;
        s->data[0x3000u] = 0x1234u;
        s->data[0x3001u] = 0x5678u;
        s->data[0x3002u] = 0x9abcu;
        s->data[0x3fffu] = 0xc33cu;
        s->data[0x4000u] = 0xdef0u;
        s->data[0x4001u] = 0x1357u;
        s->data[0x4002u] = 0x2468u;
        s->blob_loaded = true;
        s->running = true;
    }

    if (c54x_run(&batch, 4) != 4 ||
        c54x_run(&split, 2) != 2 || c54x_run(&split, 2) != 2) {
        fprintf(stderr,
                "ROM6 shifted STL run budget mismatch batch=%llu split=%llu\n",
                (unsigned long long)batch.insn_count,
                (unsigned long long)split.insn_count);
        return 1;
    }
    for (unsigned i = 0; i < sizeof states / sizeof states[0]; i++) {
        const C54xState *s = states[i];
        if (s->data[0x3000u] != 0xffffu || s->data[0x3001u] != 0x0000u ||
            s->data[0x4000u] != 0x0000u || s->data[0x4001u] != 0xffffu ||
            s->data[0x2fffu] != 0xa55au || s->data[0x3002u] != 0x9abcu ||
            s->data[0x3fffu] != 0xc33cu || s->data[0x4002u] != 0x2468u ||
            s->ar[2] != 0x3000u || s->ar[3] != 0x4000u ||
            /* Indirect addressing leaves the arithmetic flags and ARP intact
             * in standard mode (CMPT=0); the final operand still selects AR3
             * explicitly through its encoded ARF. */
            s->st0 != (uint16_t)(ST0_C | ST0_TC | ST0_OVA | ST0_OVB |
                                  (0u << ST0_ARP_SHIFT)) ||
            s->st1 != (uint16_t)(ST1_INTM | ST1_SXM | ST1_OVM | ST1_C16 | 0x0013u) ||
            s->pc != 0x8583u) {
            fprintf(stderr,
                    "ROM6 shifted STL state[%u] pc=%04x d3000..2=%04x/%04x/%04x "
                    "d4000..2=%04x/%04x/%04x ar2=%04x ar3=%04x st0=%04x st1=%04x\n",
                    i, (uint16_t)s->pc, s->data[0x3000u], s->data[0x3001u],
                    s->data[0x3002u], s->data[0x4000u], s->data[0x4001u],
                    s->data[0x4002u], s->ar[2], s->ar[3], s->st0, s->st1);
            return 1;
        }
    }
    if (batch.pc != split.pc || batch.ar[2] != split.ar[2] ||
        batch.ar[3] != split.ar[3] || batch.st0 != split.st0 ||
        batch.st1 != split.st1 || batch.cycles != split.cycles ||
        batch.insn_count != split.insn_count ||
        memcmp(batch.data, split.data, sizeof batch.data) != 0) {
        fprintf(stderr,
                "ROM6 shifted STL split mismatch pc=%04x/%04x ar2=%04x/%04x "
                "ar3=%04x/%04x st0=%04x/%04x st1=%04x/%04x\n",
                (uint16_t)batch.pc, (uint16_t)split.pc,
                batch.ar[2], split.ar[2], batch.ar[3], split.ar[3],
                batch.st0, split.st0, batch.st1, split.st1);
        return 1;
    }
    return 0;
}


/* MAR modifies the selected auxiliary register but does not perform the
 * resolver's ordinary ARP hand-off.  The captured 6DEA/0002 form is the
 * long-offset case (two words/two cycles); retain a one-word MAR and a normal
 * non-MAR indirect user as adjacent guards for the shared resolver path. */
static int mar_arp_cycle_regression_test(void)
{
    C54xState s;

    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x6deau; /* MAR *AR2(2), extension follows */
    s.prog[0x0101u] = 0x0002u;
    s.pc = 0x0100u;
    s.ar[2] = 0x02b7u;
    s.st0 = 0x041fu; /* captured ARP=0 */
    s.st1 = 0x4100u;
    s.cycles = 10u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 || s.pc != 0x0102u || s.ar[2] != 0x02b9u ||
        s.st0 != 0x041fu || s.cycles != 12u) {
        fprintf(stderr,
                "MAR long regression AR2=%04x ARP=%u PC=%04x cycles=%llu\n",
                s.ar[2], (unsigned)((s.st0 & ST0_ARP_MASK) >> ST0_ARP_SHIFT),
                (uint16_t)s.pc, (unsigned long long)s.cycles);
        return 1;
    }

    /* Long circular offsets share the same aligned 22-word buffer as
     * post-modification. Check both an in-range advance and signed wrap. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x6df3u; /* MAR *+AR3(14)% */
    s.prog[0x0101u] = 14u;
    s.prog[0x0102u] = 0x6df4u; /* MAR *+AR4(-2)% */
    s.prog[0x0103u] = 0xfffeu;
    s.pc = 0x0100u;
    s.ar[3] = 0x2462u;
    s.ar[4] = 0x2461u;
    s.bk = 22u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 2) != 2 || s.pc != 0x0104u ||
        s.ar[3] != 0x2470u || s.ar[4] != 0x2475u) {
        fprintf(stderr, "MAR circular regression AR3=%04x AR4=%04x PC=%04x\n",
                s.ar[3], s.ar[4], (uint16_t)s.pc);
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x6082u; /* CMPM *AR2,#0x43EC */
    s.prog[0x0101u] = 0x43ecu;
    s.pc = 0x0100u;
    s.ar[2] = 0x0300u;
    s.data[0x0300u] = 0x43ecu;
    s.st0 = (uint16_t)(0x041fu | (5u << ST0_ARP_SHIFT));
    s.st1 = 0x4100u;
    s.cycles = 15u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 || s.pc != 0x0102u || s.ar[2] != 0x0300u ||
        (s.st0 & ST0_ARP_MASK) != (uint16_t)(5u << ST0_ARP_SHIFT) ||
        (s.st0 & ST0_TC) == 0u || s.cycles != 17u) {
        fprintf(stderr,
                "CMPM regression AR2=%04x ARP=%u TC=%u PC=%04x cycles=%llu\n",
                s.ar[2], (unsigned)((s.st0 & ST0_ARP_MASK) >> ST0_ARP_SHIFT),
                (unsigned)((s.st0 & ST0_TC) != 0u), (uint16_t)s.pc,
                (unsigned long long)s.cycles);
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x6ddcu; /* MAR *AR4+0%, one word */
    s.pc = 0x0100u;
    s.ar[0] = 1u;
    s.ar[4] = 0x1200u;
    s.st0 = (uint16_t)(0x041fu | (5u << ST0_ARP_SHIFT));
    s.cycles = 20u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 || s.pc != 0x0101u || s.ar[4] != 0x1201u ||
        s.st0 != (uint16_t)(0x041fu | (5u << ST0_ARP_SHIFT)) ||
        s.cycles != 21u) {
        fprintf(stderr,
                "MAR short regression AR4=%04x ARP=%u PC=%04x cycles=%llu\n",
                s.ar[4], (unsigned)((s.st0 & ST0_ARP_MASK) >> ST0_ARP_SHIFT),
                (uint16_t)s.pc, (unsigned long long)s.cycles);
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x8092u; /* CMPT=0: explicit AR2, ARP preserved */
    s.pc = 0x0100u;
    s.ar[2] = 0x0300u;
    s.a = 0x1234u;
    s.data[0x0300u] = 0x0000u;
    s.st0 = (uint16_t)(0x041fu | (5u << ST0_ARP_SHIFT));
    s.cycles = 30u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 || s.pc != 0x0101u || s.ar[2] != 0x0301u ||
        s.data[0x0300u] != 0x1234u ||
        (s.st0 & ST0_ARP_MASK) != (uint16_t)(5u << ST0_ARP_SHIFT) ||
        s.cycles != 31u) {
        fprintf(stderr,
                "non-MAR ARP regression AR2=%04x A=%04x ARP=%u PC=%04x cycles=%llu\n",
                s.ar[2], (uint16_t)s.a,
                (unsigned)((s.st0 & ST0_ARP_MASK) >> ST0_ARP_SHIFT),
                (uint16_t)s.pc, (unsigned long long)s.cycles);
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x8092u; /* CMPT=1, STL A,*AR2+: ARP becomes 2 */
    s.pc = 0x0100u;
    s.ar[2] = 0x0310u;
    s.a = 0x5678u;
    s.st0 = (uint16_t)(0x041fu | (5u << ST0_ARP_SHIFT));
    s.st1 = (uint16_t)(0x4100u | ST1_CMPT);
    s.cycles = 40u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 || s.pc != 0x0101u || s.ar[2] != 0x0311u ||
        (s.st0 & ST0_ARP_MASK) != (uint16_t)(2u << ST0_ARP_SHIFT) ||
        s.data[0x0310u] != 0x5678u || s.cycles != 41u) {
        fprintf(stderr,
                "CMPT1 ARF regression AR2=%04x ARP=%u data=%04x PC=%04x cycles=%llu\n",
                s.ar[2], (unsigned)((s.st0 & ST0_ARP_MASK) >> ST0_ARP_SHIFT),
                s.data[0x0310u], (uint16_t)s.pc,
                (unsigned long long)s.cycles);
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x8090u; /* CMPT=1, STL A,*AR0+: uses current ARP=4 */
    s.pc = 0x0100u;
    s.ar[4] = 0x0320u;
    s.a = 0x9abcu;
    s.st0 = (uint16_t)(0x041fu | (4u << ST0_ARP_SHIFT));
    s.st1 = (uint16_t)(0x4100u | ST1_CMPT);
    s.cycles = 50u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 || s.pc != 0x0101u || s.ar[4] != 0x0321u ||
        (s.st0 & ST0_ARP_MASK) != (uint16_t)(4u << ST0_ARP_SHIFT) ||
        s.data[0x0320u] != 0x9abcu || s.cycles != 51u) {
        fprintf(stderr,
                "CMPT1 ARP-selected regression AR4=%04x ARP=%u data=%04x PC=%04x cycles=%llu\n",
                s.ar[4], (unsigned)((s.st0 & ST0_ARP_MASK) >> ST0_ARP_SHIFT),
                s.data[0x0320u], (uint16_t)s.pc,
                (unsigned long long)s.cycles);
        return 1;
    }
    return 0;
}

static int arithmetic_status_regression_test(void)
{
    const uint64_t mask40 = UINT64_C(0xffffffffff);
    C54xState s;

    /* 3D97: ADD *AR7+ << 16, A, B.  No carry preserves C. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x3d97u;
    s.pc = 0x0100u;
    s.ar[7] = 0x0200u;
    s.data[0x0200u] = 0x000bu;
    s.a = 0x00000a0000ll;
    s.st0 = 0x041fu;
    s.st1 = 0xc180u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 || s.pc != 0x0101u || s.b != 0x0000150000ll ||
        (s.st0 & ST0_C) != 0u) {
        fprintf(stderr, "ADD Smem<<16 no-carry got pc=%04x B=%010llx st0=%04x\n",
                (uint16_t)s.pc, (unsigned long long)((uint64_t)s.b & mask40), s.st0);
        return 1;
    }

    /* Same encoding with a low-32-bit carry sets C, and the opposite initial
     * polarity test below confirms that no-carry never clears it. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x3d97u;
    s.pc = 0x0100u;
    s.ar[7] = 0x0200u;
    s.data[0x0200u] = 0xfff4u;
    s.a = (int64_t)UINT64_C(0xffffe20000);
    s.st0 = 0x041fu;
    s.st1 = 0xc180u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 ||
        ((uint64_t)s.b & mask40) != UINT64_C(0xffffd60000) ||
        (s.st0 & ST0_C) == 0u) {
        fprintf(stderr, "ADD Smem<<16 carry got B=%010llx st0=%04x\n",
                (unsigned long long)((uint64_t)s.b & mask40), s.st0);
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x3d97u;
    s.pc = 0x0100u;
    s.ar[7] = 0x0200u;
    s.data[0x0200u] = 0x000bu;
    s.a = 0x00000a0000ll;
    s.st0 = (uint16_t)(0x041fu | ST0_C);
    s.st1 = 0xc180u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 || s.b != 0x0000150000ll ||
        (s.st0 & ST0_C) == 0u) {
        fprintf(stderr, "ADD Smem<<16 preserve-C got B=%010llx st0=%04x\n",
                (unsigned long long)((uint64_t)s.b & mask40), s.st0);
        return 1;
    }

    /* 5A85 DADST *AR5,A in C16 mode: low lane is Lmem-T and C is
     * explicitly the no-borrow result. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x5a85u;
    s.pc = 0x0100u;
    s.ar[5] = 0x3200u;
    s.data[0x3200u] = 0x0000u;
    s.data[0x3201u] = 0xfe00u;
    s.t = 0x0015u;
    s.a = 0x00000a0000ll;
    s.st0 = 0x041fu;
    s.st1 = 0xc180u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 || s.pc != 0x0101u ||
        ((uint64_t)s.a & mask40) != UINT64_C(0x000015fdeb) ||
        (s.st0 & ST0_C) == 0u) {
        fprintf(stderr, "DADST no-borrow got pc=%04x A=%010llx st0=%04x\n",
                (uint16_t)s.pc, (unsigned long long)((uint64_t)s.a & mask40), s.st0);
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x5a85u;
    s.pc = 0x0100u;
    s.ar[5] = 0x3200u;
    s.data[0x3200u] = 0x0000u;
    s.data[0x3201u] = 0xfe00u;
    s.t = 0xffd6u;
    s.a = (int64_t)UINT64_C(0xffffe20000);
    s.st0 = (uint16_t)(0x041fu | ST0_C);
    s.st1 = 0xc180u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 ||
        ((uint64_t)s.a & mask40) != UINT64_C(0xffffd6fe2a) ||
        (s.st0 & ST0_C) != 0u) {
        fprintf(stderr, "DADST borrow got A=%010llx st0=%04x\n",
                (unsigned long long)((uint64_t)s.a & mask40), s.st0);
        return 1;
    }
    return 0;
}

static int mvmd_mmr_raw_regression_test(void)
{
    C54xState s;

    /* MVDM/MVMD use the physical five-bit MMR field.  0x08 is AL;
     * the compact 0..8 -> AR0..AR7/SP aliases belong to MVMM only. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x7308u;
    s.prog[0x0101u] = 0x3224u;
    s.pc = 0x0100u;
    s.sp = 0x02bau;
    s.a = 0x000000007fu; /* deliberately differs from SP */
    s.data[0x3224u] = 0x0000u;
    s.st0 = 0x041fu;
    s.st1 = 0xc180u;
    s.cycles = 10u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 || s.pc != 0x0102u ||
        s.data[0x3224u] != 0x007fu || s.a != 0x000000007fu ||
        s.st0 != 0x041fu || s.cycles != 12u) {
        fprintf(stderr, "MVMD AL got pc=%04x data=%04x A=%010llx "
                        "st0=%04x cycles=%llu\n",
                (uint16_t)s.pc, s.data[0x3224u],
                (unsigned long long)((uint64_t)s.a & UINT64_C(0xffffffffff)),
                s.st0, (unsigned long long)s.cycles);
        return 1;
    }

    /* Reverse direction 7208 writes DATA[dmad] into AL. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x7208u;
    s.prog[0x0101u] = 0x3224u;
    s.pc = 0x0100u;
    s.a = 0x000000123400ull;
    s.data[0x3224u] = 0xbeefu;
    s.st0 = 0x141fu;
    s.st1 = 0xc180u;
    s.cycles = 20u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 || s.pc != 0x0102u ||
        (s.a & UINT64_C(0xffff)) != UINT64_C(0xbeef) ||
        (s.a & UINT64_C(0xffff0000)) != UINT64_C(0x120000) ||
        s.st0 != 0x141fu ||
        s.cycles != 22u) {
        fprintf(stderr, "MVDM AL got pc=%04x A=%010llx st0=%04x cycles=%llu\n",
                (uint16_t)s.pc,
                (unsigned long long)((uint64_t)s.a & UINT64_C(0xffffffffff)),
                s.st0,
                (unsigned long long)s.cycles);
        return 1;
    }

    /* 0x09 is AH, not BK (BK is physical MMR 0x19). */
    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x7209u;
    s.prog[0x0101u] = 0x3224u;
    s.pc = 0x0100u;
    s.a = 0x000000123400ull;
    s.bk = 0x4567u;
    s.data[0x3224u] = 0xbeefu;
    s.st0 = 0x141fu;
    s.st1 = 0xc180u;
    s.cycles = 30u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 || s.pc != 0x0102u ||
        (s.a & UINT64_C(0xffff0000)) != UINT64_C(0xbeef0000) ||
        (s.a & UINT64_C(0xffff)) != UINT64_C(0x3400) || s.bk != 0x4567u ||
        s.st0 != 0x141fu || s.cycles != 32u) {
        fprintf(stderr, "MVDM AH got pc=%04x A=%010llx BK=%04x st0=%04x cycles=%llu\n",
                (uint16_t)s.pc,
                (unsigned long long)((uint64_t)s.a & UINT64_C(0xffffffffff)),
                s.bk, s.st0,
                (unsigned long long)s.cycles);
        return 1;
    }

    /* RPT #7 executes the two-word MVMD AL body eight times, one cycle/body;
     * dmad/EAR advances for the first seven passes and remains at the final
     * address after terminal RC=0. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0xec07u;
    s.prog[0x0101u] = 0x7308u;
    s.prog[0x0102u] = 0x3224u;
    s.pc = 0x0100u;
    s.sp = 0x02bau;
    s.a = 0x00000002bau;
    s.st0 = 0x041fu;
    s.st1 = 0xc180u;
    s.cycles = 40u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 9) != 9 || s.pc != 0x0103u || s.rpt_active ||
        s.cycles != 49u || s.st0 != 0x041fu) {
        fprintf(stderr, "MVMD AL repeat control got pc=%04x rpt=%d cycles=%llu st0=%04x\n",
                (uint16_t)s.pc, s.rpt_active,
                (unsigned long long)s.cycles, s.st0);
        return 1;
    }
    for (uint16_t addr = 0x3224u; addr <= 0x322bu; ++addr) {
        if (s.data[addr] != 0x02bau) {
            fprintf(stderr, "MVMD AL repeat data[%04x]=%04x\n", addr, s.data[addr]);
            return 1;
        }
    }
    return 0;
}

