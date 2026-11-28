// ED20-EDFF reserved pin (8210/ROM6 phantom-branch root cause).
//
// The ED space holds ONLY ED00/FFE0 = LD #k5,ASM (oracle tic54x-opc.c +
// SPRU172C; binutils: ED38 = ???). BCD is FA00/FF80. A legacy lift decoded
// EDxx as 2-word BCD-cond-DEFAULT-TAKEN, which fired a phantom branch on the
// 8210 boot: 0xED38@FB3E (a data word past FCALL@FB3C's return point)
// "branched" FB3E->E707 into an MVDK operand -> FCALL@E717 -> bank-1-zeros
// slide -> ... -> first-PC=0 @DSP insn 359505. This pins:
//   - ED38 (incident word), ED40, ED20, EDFF = reserved 1-word NOP
//     fall-through (PC+1, SP/A/B untouched, next word NOT consumed);
//   - LD #k5,ASM intact: ED00/ED05/ED1F set ASM and advance PC+1;
//   - real BCD FA00 still branches (the fix must not move BCD handling).
// Negative control: against the pre-fix core, the ED38 case lands on the
// would-be BCD target (PC == next word) instead of PC+1.

#include <stdio.h>
#include <stdlib.h>

#include "calypso_c54x.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

#define TPC     0xE700u   // PROM1 probe PC (XPC-independent fetch, no OVLY)
#define FAKE_TGT 0xE707u  // incident would-be BCD target word (traps a branch)
#define NOP     0xF495u

struct outcome { uint16_t pc, sp, st1; int64_t a, b; };

static C54xState *fresh(uint16_t op, uint16_t next)
{
    C54xState *s = c54x_init();
    if (!s) { printf("  FATAL: c54x_init returned NULL\n"); exit(2); }
    c54x_reset(s);   // ST1=INTM|SXM|XF, SP=0x1100, A=B=0; poke code after
    s->prog[TPC] = op;
    s->prog[TPC + 1] = next;
    s->prog[TPC + 2] = NOP;
    s->prog[TPC + 3] = NOP;
    s->prog[FAKE_TGT] = NOP;
    s->prog[FAKE_TGT + 1] = NOP;
    s->a = 0x1234;   // distinctive: reserved op must not clobber accs
    s->b = 0x5678;
    s->st0 &= (uint16_t)~ST0_TC;   // deterministic cond baseline (ED40 pin)
    c54x_set_initial_pc(s, TPC);
    return s;
}

static struct outcome run1(uint16_t op, uint16_t next)
{
    struct outcome o;
    C54xState *s = fresh(op, next);
    c54x_run(s, 1);
    o.pc = s->pc; o.sp = s->sp; o.st1 = s->st1; o.a = s->a; o.b = s->b;
    free(s);
    return o;
}

int main(void)
{
    // 1. Incident word: ED38 = 1-word NOP fall-through, no branch.
    struct outcome t = run1(0xED38u, FAKE_TGT);
    CHECK("ed38: pc+1 (no branch)", t.pc == TPC + 1);
    CHECK("ed38: not on BCD target", t.pc != FAKE_TGT);
    CHECK("ed38: sp untouched", t.sp == 0x1100u);
    CHECK("ed38: A/B untouched", t.a == 0x1234 && t.b == 0x5678);

    // 2. ED40 with TC=0: old code evaluated TC false -> 2-word
    // fall-through (PC+2); fixed core consumes exactly 1 word. (ED00-ED1F
    // are LD#ASM, so only conds >= 0x20 exercise the old BCD path.)
    struct outcome l = run1(0xED40u, FAKE_TGT);
    CHECK("ed40: pc+1 (1-word length)", l.pc == TPC + 1);
    CHECK("ed40: sp untouched", l.sp == 0x1100u);

    // 3. Range edges: ED20 (first reserved past LD#ASM) and EDFF.
    struct outcome lo = run1(0xED20u, FAKE_TGT);
    CHECK("ed20: pc+1", lo.pc == TPC + 1);
    struct outcome hi = run1(0xEDFFu, FAKE_TGT);
    CHECK("edff: pc+1", hi.pc == TPC + 1);
    CHECK("edff: sp untouched", hi.sp == 0x1100u);

    // 4. LD #k5,ASM intact across the ED00-ED1F range.
    {
        C54xState *s = fresh(0xED00u, NOP);
        s->st1 |= 0x1Fu;               // poison ASM, ED00 must clear it
        c54x_run(s, 1);
        CHECK("ed00: ASM==0", (s->st1 & ST1_ASM_MASK) == 0);
        CHECK("ed00: pc+1", s->pc == TPC + 1);
        free(s);
    }
    {
        C54xState *s = fresh(0xED05u, NOP);
        c54x_run(s, 1);
        CHECK("ed05: ASM==5", (s->st1 & ST1_ASM_MASK) == 5);
        CHECK("ed05: pc+1", s->pc == TPC + 1);
        free(s);
    }
    {
        C54xState *s = fresh(0xED1Fu, NOP);
        s->st1 &= (uint16_t)~ST1_ASM_MASK;
        c54x_run(s, 1);
        CHECK("ed1f: ASM==31", (s->st1 & ST1_ASM_MASK) == 31);
        CHECK("ed1f: pc+1", s->pc == TPC + 1);
        free(s);
    }

    // 5. Real BCD (FA00/UNC) still branches: delayed, 2 NOP slots run first.
    {
        unsetenv("CALYPSO_FA_ALWAYS");  // pin the default conditional path
        C54xState *s = fresh(0xFA00u, FAKE_TGT);
        c54x_run(s, 3);
        CHECK("fa00 BCD: reaches target after slots", s->pc == FAKE_TGT);
        free(s);
    }

    printf("dsp edxx-reserved: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
