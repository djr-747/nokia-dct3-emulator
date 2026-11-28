// RCD/RC BIO-condition pin (8210/ROM6 second derail root cause).
//
// Group-2 conditions test the BIO pin when (cc&0x03)==0x03 (BIO-low; oracle
// tic54x-dis.c sprint_condition: any bit in the field enables it, ==0x03 is
// BIO-low polarity). The core used to IGNORE the BIO field and default-take,
// so RCD@F3E0=FE17 (ntc,nc,bio, with TC=C=0) returned into FB3E and slid
// FB3F->FB62-INTR31->FFFC->PC=0. DCT3/Calypso never drives BIO (handshake is
// HPI mailbox + IRQ) and TI ties unused BIO high, so BIO-low is FALSE. This
// pins, for RC (FC, immediate) and RCD (FE, delayed 2 words):
//   - FE17/FC17 (ntc,nc,bio, TC=C=0) NOT taken; FE03/FC03 (pure BIO) NOT taken;
//   - FE02/FC02 (NBIO) taken; FE00/FE30/FE08-class exact conds unchanged;
//   - shared c54x_cond_true agrees (BCD FA03 not taken, FA00/UNC taken).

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

static C54xState *fresh(uint16_t op, int tc, int c)
{
    C54xState *s = c54x_init();
    if (!s) { printf("  FATAL: c54x_init returned NULL\n"); exit(2); }
    c54x_reset(s);
    s->prog[TPC] = op;
    s->prog[TPC + 1] = NOP;      // RCD delay slot 1
    s->prog[TPC + 2] = NOP;      // RCD delay slot 2
    s->prog[TPC + 3] = NOP;
    s->prog[RET_PC] = NOP;
    s->data[SP0] = RET_PC;       // 1-word near frame on TOS
    s->sp = SP0;
    if (tc) s->st0 |= ST0_TC; else s->st0 &= (uint16_t)~ST0_TC;
    if (c) s->st0 |= ST0_C; else s->st0 &= (uint16_t)~ST0_C;
    c54x_set_initial_pc(s, TPC);
    return s;
}

// Run an RC (immediate): 1 step suffices.
static void run_rc(uint16_t op, int tc, int c, uint16_t *pc, uint16_t *sp)
{
    C54xState *s = fresh(op, tc, c);
    c54x_run(s, 1);
    *pc = s->pc; *sp = s->sp;
    free(s);
}

// Run an RCD (delayed): taken arms 2 slot-words, commit lands on RET_PC.
static void run_rcd(uint16_t op, int tc, int c, uint16_t *pc, uint16_t *sp)
{
    C54xState *s = fresh(op, tc, c);
    c54x_run(s, 3);
    *pc = s->pc; *sp = s->sp;
    free(s);
}

int main(void)
{
    uint16_t pc, sp;

    // 1. Incident shape: FE17/FC17 (ntc,nc,bio) with TC=C=0 => NOT taken.
    run_rcd(0xFE17u, 0, 0, &pc, &sp);
    CHECK("fe17: not taken (pc past slots)", pc == TPC + 3);
    CHECK("fe17: sp untouched", sp == SP0);
    run_rc(0xFC17u, 0, 0, &pc, &sp);
    CHECK("fc17: not taken (pc+1)", pc == TPC + 1);
    CHECK("fc17: sp untouched", sp == SP0);

    // 2. Pure BIO / NBIO polarity.
    run_rcd(0xFE03u, 0, 0, &pc, &sp);
    CHECK("fe03 bio: not taken", pc == TPC + 3 && sp == SP0);
    run_rcd(0xFE02u, 0, 0, &pc, &sp);
    CHECK("fe02 nbio: taken", pc == RET_PC && sp == (uint16_t)(SP0 + 1));
    run_rc(0xFC03u, 0, 0, &pc, &sp);
    CHECK("fc03 bio: not taken", pc == TPC + 1 && sp == SP0);
    run_rc(0xFC02u, 0, 0, &pc, &sp);
    CHECK("fc02 nbio: taken", pc == RET_PC && sp == (uint16_t)(SP0 + 1));

    // 3. Exact TC/C conds unchanged (BIO field absent).
    run_rc(0xFC30u, 1, 0, &pc, &sp);   // TC, TC=1
    CHECK("fc30 tc: taken", pc == RET_PC);
    run_rc(0xFC30u, 0, 0, &pc, &sp);   // TC, TC=0
    CHECK("fc30 tc: not taken", pc == TPC + 1);
    run_rc(0xFC08u, 0, 0, &pc, &sp);   // NC, C=0
    CHECK("fc08 nc: taken", pc == RET_PC);
    run_rcd(0xFE00u, 0, 0, &pc, &sp);  // RETD unconditional
    CHECK("fe00 retd: taken", pc == RET_PC);

    // 4. Shared evaluator agrees via BCD: FA03 (bio) not taken, FA00 taken.
    {
        C54xState *s = fresh(0xFA03u, 0, 0);
        unsetenv("CALYPSO_FA_ALWAYS");
        s->prog[TPC + 1] = RET_PC;   // BCD target word (replaces slot NOP)
        c54x_run(s, 1);
        CHECK("fa03 bcd/bio: not taken (pc+2, no arm)", s->pc == TPC + 2);
        free(s);
    }
    {
        C54xState *s = fresh(0xFA00u, 0, 0);
        unsetenv("CALYPSO_FA_ALWAYS");
        s->prog[TPC + 1] = RET_PC;
        c54x_run(s, 3);
        CHECK("fa00 bcd/unc: taken after slots", s->pc == RET_PC);
        free(s);
    }

    printf("dsp rcd-bio: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
