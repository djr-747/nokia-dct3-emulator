// Group-1/Group-2 multi-condition AND pin (8210/ROM6 third derail root cause).
//
// TI: "If multiple conditions are listed, all conditions must be met"
// (SPRU131G 6.6.1, SPRU172C XC p.4-199) — Group 1 (acc-compare x OV) and
// Group 2 (TC x C x BIO) fields are ANDed. The branch evaluator returned the
// FIRST listed field only, and the XC twin ORed the fields (and misread
// Group-2 TC/C bits as OV); that took every multi-field XC in the ROM6 F374
// tail that silicon skips (F37B/F383/F39B/F3F2), derailing A@F4D9 and sliding
// FB3E->FB62-INTR31->FFFC->PC=0. This pins, through real RC + XC opcodes:
//   - Group-2 AND via RC: FC2E (F39B low-7 shape), FC3C, FC28, FC0E;
//   - Group-1 AND via RC: FC76 (AGT,AOV), FC75 (AEQ,AOV);
//   - OVA bit: branch AOV reads ST0 bit 10 (was DP bit 8);
//   - XC shapes verbatim: FFF7/F74/AE/5B/59/EF + XC singles + XC NBIO;
//   - TI-undef 01 field reads as field-absent (TRUE): FF5B-taken + FF59 cases.

#include <stdio.h>
#include <stdlib.h>

#include "calypso_c54x.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

#define TPC     0xE700u   // PROM1 probe PC (XPC-independent fetch, no OVLY)
#define RET_PC  0xE720u   // pushed return address (trap: taken must land here)
#define NOP     0xF495u
#define SP0     0x0F00u

static C54xState *fresh(uint16_t op, int64_t a, int64_t b,
                        int tc, int c, int ova, int ovb, int dp8)
{
    C54xState *s = c54x_init();
    if (!s) { printf("  FATAL: c54x_init returned NULL\n"); exit(2); }
    c54x_reset(s);
    s->prog[TPC] = op;
    s->prog[TPC + 1] = NOP;
    s->prog[TPC + 2] = NOP;
    s->prog[TPC + 3] = NOP;
    s->prog[RET_PC] = NOP;
    s->data[SP0] = RET_PC;       // 1-word near frame on TOS
    s->sp = SP0;
    s->a = a;
    s->b = b;
    if (tc) s->st0 |= ST0_TC; else s->st0 &= (uint16_t)~ST0_TC;
    if (c) s->st0 |= ST0_C; else s->st0 &= (uint16_t)~ST0_C;
    if (ova) s->st0 |= ST0_OVA; else s->st0 &= (uint16_t)~ST0_OVA;
    if (ovb) s->st0 |= ST0_OVB; else s->st0 &= (uint16_t)~ST0_OVB;
    if (dp8) s->st0 |= (1u << 8); else s->st0 &= (uint16_t)~(1u << 8);
    c54x_set_initial_pc(s, TPC);
    return s;
}

// Run an RC (immediate): 1 step suffices.
static void run_rc(uint16_t op, int64_t a, int64_t b,
                   int tc, int c, int ova, int ovb, int dp8,
                   uint16_t *pc, uint16_t *sp)
{
    C54xState *s = fresh(op, a, b, tc, c, ova, ovb, dp8);
    c54x_run(s, 1);
    *pc = s->pc; *sp = s->sp;
    free(s);
}

// Run an XC: 1 step; EXEC falls to TPC+1, SKIP jumps past the region.
static uint16_t run_xc(uint16_t op, int64_t a, int64_t b,
                       int tc, int c, int ova, int ovb)
{
    C54xState *s = fresh(op, a, b, tc, c, ova, ovb, 0);
    c54x_run(s, 1);
    uint16_t pc = s->pc;
    free(s);
    return pc;
}

int main(void)
{
    uint16_t pc, sp;

    // 1. Group-2 AND via RC: FC2E = NTC,C,NBIO (F39B low-7 shape).
    run_rc(0xFC2Eu, 0, 0, 0, 0, 0, 0, 0, &pc, &sp);   // C=0 kills the AND
    CHECK("fc2e ntc,c,nbio C=0: not taken", pc == TPC + 1 && sp == SP0);
    run_rc(0xFC2Eu, 0, 0, 0, 1, 0, 0, 0, &pc, &sp);   // all three true
    CHECK("fc2e ntc,c,nbio C=1: taken",
          pc == RET_PC && sp == (uint16_t)(SP0 + 1));

    // 2. Group-2 AND via RC: FC3C = TC,C.
    run_rc(0xFC3Cu, 0, 0, 1, 0, 0, 0, 0, &pc, &sp);
    CHECK("fc3c tc,c C=0: not taken", pc == TPC + 1 && sp == SP0);
    run_rc(0xFC3Cu, 0, 0, 1, 1, 0, 0, 0, &pc, &sp);
    CHECK("fc3c tc,c both: taken", pc == RET_PC);

    // 3. Group-2 AND via RC: FC28 = NTC,NC.
    run_rc(0xFC28u, 0, 0, 0, 1, 0, 0, 0, &pc, &sp);
    CHECK("fc28 ntc,nc C=1: not taken", pc == TPC + 1 && sp == SP0);
    run_rc(0xFC28u, 0, 0, 0, 0, 0, 0, 0, &pc, &sp);
    CHECK("fc28 ntc,nc both: taken", pc == RET_PC);

    // 4. Group-2 agreement: FC0E = C,NBIO (old first-only agreed).
    run_rc(0xFC0Eu, 0, 0, 0, 1, 0, 0, 0, &pc, &sp);
    CHECK("fc0e c,nbio: taken", pc == RET_PC);
    run_rc(0xFC0Eu, 0, 0, 0, 0, 0, 0, 0, &pc, &sp);
    CHECK("fc0e c,nbio C=0: not taken", pc == TPC + 1);

    // 5. Group-1 AND via RC: FC76 = AGT,AOV.
    // dp8=1 too: OV reads TRUE under both the old (bit8) and new (bit10)
    // decodes, so this discriminates the AND alone (old: OV-only => taken).
    run_rc(0xFC76u, -5, 0, 0, 0, 1, 0, 1, &pc, &sp);  // OV alone must not take
    CHECK("fc76 agt,aov A<0,OVA: not taken", pc == TPC + 1 && sp == SP0);
    run_rc(0xFC76u, 5, 0, 0, 0, 1, 0, 0, &pc, &sp);
    CHECK("fc76 agt,aov both: taken", pc == RET_PC);
    run_rc(0xFC76u, 5, 0, 0, 0, 0, 0, 0, &pc, &sp);
    CHECK("fc76 agt,aov no-OV: not taken", pc == TPC + 1);

    // 6. Group-1 AND via RC: FC75 = AEQ,AOV (dp8=1: same AND-only logic).
    run_rc(0xFC75u, 7, 0, 0, 0, 1, 0, 1, &pc, &sp);
    CHECK("fc75 aeq,aov A!=0,OVA: not taken", pc == TPC + 1 && sp == SP0);
    run_rc(0xFC75u, 0, 0, 0, 0, 1, 0, 0, &pc, &sp);
    CHECK("fc75 aeq,aov both: taken", pc == RET_PC);

    // 7. OVA bit: branch AOV reads ST0 bit 10, not DP bit 8.
    run_rc(0xFC70u, 0, 0, 0, 0, 1, 0, 0, &pc, &sp);
    CHECK("fc70 aov OVA=1: taken", pc == RET_PC);
    run_rc(0xFC70u, 0, 0, 0, 0, 0, 0, 1, &pc, &sp);   // DP8 set, OVA clear
    CHECK("fc70 aov DP8-only: not taken", pc == TPC + 1 && sp == SP0);
    run_rc(0xFC60u, 0, 0, 0, 0, 1, 0, 0, &pc, &sp);
    CHECK("fc60 anov OVA=1: not taken", pc == TPC + 1);
    run_rc(0xFC60u, 0, 0, 0, 0, 0, 0, 0, &pc, &sp);
    CHECK("fc60 anov OVA=0: taken", pc == RET_PC);
    run_rc(0xFC78u, 0, 0, 0, 0, 0, 1, 0, &pc, &sp);
    CHECK("fc78 bov OVB=1: taken", pc == RET_PC);

    // 8. XC F39B shape verbatim: FFAE = XC 2, NTC,C,NBIO.
    pc = run_xc(0xFFAEu, 0, 0, 0, 0, 0, 0);
    CHECK("ffae xc ntc,c,nbio C=0: skip", pc == TPC + 3);
    pc = run_xc(0xFFAEu, 0, 0, 0, 1, 0, 0);
    CHECK("ffae xc ntc,c,nbio C=1: exec", pc == TPC + 1);

    // 9. XC F37B shape verbatim: FFF7 = XC 2, ALEQ,AOV.
    pc = run_xc(0xFFF7u, 5, 0, 0, 1, 0, 0);   // C=1 baited the old OR
    CHECK("fff7 xc aleq,aov A>0: skip", pc == TPC + 3);
    pc = run_xc(0xFFF7u, 0, 0, 0, 0, 1, 0);
    CHECK("fff7 xc aleq,aov both: exec", pc == TPC + 1);

    // 10. XC F383 shape verbatim: FF74 = XC 2, ANEQ,AOV.
    pc = run_xc(0xFF74u, 0, 0, 1, 0, 0, 0);   // TC=1 baited the old OR
    CHECK("ff74 xc aneq,aov A=0: skip", pc == TPC + 3);
    pc = run_xc(0xFF74u, 9, 0, 0, 0, 1, 0);
    CHECK("ff74 xc aneq,aov both: exec", pc == TPC + 1);

    // 11. XC F3F2 shape verbatim: FF5B = XC 2, BLT + OV-01-undef.
    pc = run_xc(0xFF5Bu, 0, 5, 0, 0, 0, 0);   // !C baited the old OR
    CHECK("ff5b xc blt,01 B>0: skip", pc == TPC + 3);
    pc = run_xc(0xFF5Bu, 0, -5, 0, 1, 0, 0);  // 01 reads absent => BLT decides
    CHECK("ff5b xc blt,01 B<0: exec", pc == TPC + 1);

    // 12. XC F37D shape verbatim: FF59 = XC 2, cmp-001 + OV-01 (both undef).
    pc = run_xc(0xFF59u, 3, 4, 1, 1, 1, 1);
    CHECK("ff59 xc 01,01: exec (undef reads absent)", pc == TPC + 1);

    // 13. XC F381 shape verbatim: FFEF = XC 2, BLEQ,BNOV.
    pc = run_xc(0xFFEFu, 0, -3, 0, 0, 0, 1);
    CHECK("ffef xc bleq,bnov OVB: skip", pc == TPC + 3);
    pc = run_xc(0xFFEFu, 0, -3, 0, 0, 0, 0);
    CHECK("ffef xc bleq,bnov both: exec", pc == TPC + 1);

    // 14. XC singles preserved (unification did not move them).
    pc = run_xc(0xFF30u, 0, 0, 1, 0, 0, 0);
    CHECK("ff30 xc tc TC=1: exec", pc == TPC + 1);
    pc = run_xc(0xFF30u, 0, 0, 0, 0, 0, 0);
    CHECK("ff30 xc tc TC=0: skip", pc == TPC + 3);
    pc = run_xc(0xFF08u, 0, 0, 0, 0, 0, 0);
    CHECK("ff08 xc nc C=0: exec", pc == TPC + 1);
    pc = run_xc(0xFD45u, 0, 0, 0, 0, 0, 0);
    CHECK("fd45 xc1 aeq A=0: exec", pc == TPC + 1);
    pc = run_xc(0xFD45u, 6, 0, 0, 0, 0, 0);
    CHECK("fd45 xc1 aeq A!=0: skip", pc == TPC + 2);
    pc = run_xc(0xFF02u, 0, 0, 0, 0, 0, 0);
    CHECK("ff02 xc nbio: exec (old XC said skip)", pc == TPC + 1);
    pc = run_xc(0xFF03u, 0, 0, 1, 1, 0, 0);
    CHECK("ff03 xc bio: skip", pc == TPC + 3);

    printf("dsp cond-and: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
