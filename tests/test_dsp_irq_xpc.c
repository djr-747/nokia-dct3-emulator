// IRQ-entry XPC preservation pin (ROM6 vec20#2 derail root cause).
//
// Under no_xpc=1 (C542-class 1-word HW frame) the vector stub's PSHM XPC is
// the ONLY XPC save, so all 3 HW IRQ entries (pending-replay, sync-idle,
// sync-run) must leave XPC live until the stub executes. They used to force
// s->xpc=0 before the stub ran, destroying a preempted XPC=1; the ISR's FRETE
// then restored XPC=0 and the page-1 foreground resumed on page 0 (8210 ROM6
// first-PC=0 @DSP insn 359505, vec20#2 preempting main@0xE791).
// This pins, per entry site: 1-word frame shape, XPC still live at the stub's
// PSHM XPC (pushed word == preempted XPC), and FRETE restoring page 1 — plus
// the XPC=0 no-op case and the unchanged no_xpc=0 (2-word HW frame + clear).

#include <stdio.h>
#include <stdlib.h>

#include "calypso_c54x.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

#define VEC        20u         // incident vector; IPTR=0x1FF -> stub @0xFFD0
#define VEC_PC     0xFFD0u
#define IMR_BIT    4u          // vec == imr_bit + 16
#define FG_PC      0xE700u     // page-1 foreground (PROM1: XPC-independent fetch)
#define SP0        0x0F00u
#define PSHM_XPC   0x4A1Eu     // PSHM MMR 0x1E (MMR_XPC)
#define FRETE      0xF4E5u
#define NOP        0xF495u

static C54xState *fresh(int no_xpc, uint16_t xpc, int with_stub)
{
    C54xState *s = c54x_init();
    if (!s) { printf("  FATAL: c54x_init returned NULL\n"); exit(2); }
    c54x_set_no_xpc(s, no_xpc);
    c54x_reset(s);   // ST1=INTM|SXM|XF, IPTR=0x1FF; poke code/stack after
    s->st1 &= (uint16_t)~ST1_INTM;   // direct write: no intm_guard
    s->imr = (uint16_t)(1u << IMR_BIT);
    s->ifr = 0;
    s->xpc = xpc;
    s->sp = SP0;
    for (unsigned i = 0; i < 8; i++)
        s->data[(uint16_t)(SP0 - 4 + i)] = 0xBEEFu;  // anti-vacuous fill
    for (unsigned i = 0; i < 4; i++)
        s->prog[(uint16_t)(FG_PC + i)] = NOP;
    if (with_stub) {
        s->prog[VEC_PC] = PSHM_XPC;      // ROM6 stub shape: save XPC first
        s->prog[VEC_PC + 1] = FRETE;     // bare-handler tail (like TINT)
        s->prog[VEC_PC + 2] = NOP;
    } else {
        s->prog[VEC_PC] = FRETE;         // HW frame already complete (XPC class)
        s->prog[VEC_PC + 1] = NOP;
    }
    c54x_set_initial_pc(s, FG_PC);
    return s;
}

int main(void)
{
    // Evidence enters through the public core API. The possible observation
    // leaves the latch uncertain; the later definite edge resolves it and
    // follows the ordinary vector/frame path without rewriting PMST.
    {
        C54xState *s = fresh(1, 1, 1);
        uint16_t pmst_before = s->pmst;
        CHECK("CPU reset establishes known-zero IFR",
              s->ifr == 0 && s->ifr_unknown == 0);
        s->imr = 0;  // Keep the possible observation away from service.
        c54x_interrupt_evidence(s, VEC, IMR_BIT, C54X_IRQ_EDGE_POSSIBLE);
        CHECK("possible edge: IFR is not fabricated", s->ifr == 0);
        CHECK("possible edge: uncertainty is recorded",
              s->ifr_unknown == (uint16_t)(1u << IMR_BIT));
        s->imr = (uint16_t)(1u << IMR_BIT);
        c54x_interrupt_evidence(s, VEC, IMR_BIT, C54X_IRQ_EDGE_DEFINITE);
        CHECK("definite edge: uncertainty resolves", s->ifr_unknown == 0);
        CHECK("definite edge: interrupt is delivered", s->pc == VEC_PC);
        CHECK("edge evidence preserves firmware PMST", s->pmst == pmst_before);
        free(s);
    }

    // ---- 1. sync-run entry (c54x_interrupt_ex), no_xpc=1, XPC=1 ----
    {
        C54xState *s = fresh(1, 1, 1);
        c54x_interrupt_ex(s, VEC, IMR_BIT);
        CHECK("run: 1-word frame", s->sp == (uint16_t)(SP0 - 1));
        CHECK("run: [SP] is foreground ra",
              s->data[(uint16_t)(SP0 - 1)] == FG_PC);
        CHECK("run: vectors to stub", s->pc == VEC_PC);
        CHECK("run: INTM set", !!(s->st1 & ST1_INTM));
        CHECK("run: XPC still live at entry", s->xpc == 1);
        c54x_run(s, 1);   // stub PSHM XPC
        CHECK("run: stub pushes live XPC=1",
              s->data[(uint16_t)(SP0 - 2)] == 1);
        CHECK("run: XPC still live after PSHM", s->xpc == 1);
        c54x_run(s, 1);   // FRETE
        CHECK("run: FRETE resumes foreground pc", s->pc == FG_PC);
        CHECK("run: FRETE restores XPC=1", s->xpc == 1);
        CHECK("run: stack balanced", s->sp == SP0);
        CHECK("run: INTM cleared", !(s->st1 & ST1_INTM));
        free(s);
    }

    // ---- 2. pending-replay entry (IFR&IMR at boundary), no_xpc=1, XPC=1 ----
    {
        C54xState *s = fresh(1, 1, 1);
        s->ifr = (uint16_t)(1u << IMR_BIT);   // pending; replay takes it
        c54x_run(s, 1);   // replay vectors AND executes stub PSHM same iter
        CHECK("replay: stub PSHM ran (pc==vec+1)", s->pc == VEC_PC + 1);
        CHECK("replay: HW ra pushed deep",
              s->data[(uint16_t)(SP0 - 1)] == FG_PC);
        CHECK("replay: stub pushed live XPC=1 on top",
              s->data[(uint16_t)(SP0 - 2)] == 1);
        CHECK("replay: XPC still live", s->xpc == 1);
        CHECK("replay: INTM set", !!(s->st1 & ST1_INTM));
        c54x_run(s, 1);   // FRETE
        CHECK("replay: FRETE resumes foreground pc", s->pc == FG_PC);
        CHECK("replay: FRETE restores XPC=1", s->xpc == 1);
        CHECK("replay: stack balanced", s->sp == SP0);
        free(s);
    }

    // ---- 3. sync-idle entry, no_xpc=1, XPC=1 ----
    {
        C54xState *s = fresh(1, 1, 1);
        s->idle = true;
        c54x_interrupt_ex(s, VEC, IMR_BIT);
        CHECK("idle: wakes", !s->idle);
        CHECK("idle: 1-word frame (ra=pc+1)",
              s->sp == (uint16_t)(SP0 - 1) &&
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(FG_PC + 1));
        CHECK("idle: vectors to stub", s->pc == VEC_PC);
        CHECK("idle: XPC still live at entry", s->xpc == 1);
        c54x_run(s, 1);   // stub PSHM XPC
        CHECK("idle: stub pushes live XPC=1",
              s->data[(uint16_t)(SP0 - 2)] == 1);
        c54x_run(s, 1);   // FRETE
        CHECK("idle: FRETE resumes pc+1", s->pc == (uint16_t)(FG_PC + 1));
        CHECK("idle: FRETE restores XPC=1", s->xpc == 1);
        CHECK("idle: stack balanced", s->sp == SP0);
        free(s);
    }

    // ---- 4. XPC=0 no-op case (no_xpc=1): previously accidentally correct ----
    {
        C54xState *s = fresh(1, 0, 1);
        c54x_interrupt_ex(s, VEC, IMR_BIT);
        CHECK("xpc0: XPC stays 0 at entry", s->xpc == 0);
        c54x_run(s, 1);   // stub PSHM XPC
        CHECK("xpc0: stub pushes XPC=0",
              s->data[(uint16_t)(SP0 - 2)] == 0);
        c54x_run(s, 1);   // FRETE
        CHECK("xpc0: FRETE resumes foreground pc", s->pc == FG_PC);
        CHECK("xpc0: FRETE restores XPC=0", s->xpc == 0);
        CHECK("xpc0: stack balanced", s->sp == SP0);
        free(s);
    }

    // ---- 5. XPC class (no_xpc=0): 2-word HW frame + clear, unchanged ----
    {
        C54xState *s = fresh(0, 1, 0);
        c54x_interrupt_ex(s, VEC, IMR_BIT);
        CHECK("xpc-class: 2-word HW frame", s->sp == (uint16_t)(SP0 - 2));
        CHECK("xpc-class: [SP] is HW-pushed XPC (top)",
              s->data[(uint16_t)(SP0 - 2)] == 1);
        CHECK("xpc-class: [SP+1] is HW-pushed ra (deep)",
              s->data[(uint16_t)(SP0 - 1)] == FG_PC);
        CHECK("xpc-class: XPC cleared", s->xpc == 0);
        CHECK("xpc-class: vectors to stub", s->pc == VEC_PC);
        c54x_run(s, 1);   // FRETE pops the HW frame directly
        CHECK("xpc-class: FRETE resumes foreground pc", s->pc == FG_PC);
        CHECK("xpc-class: FRETE restores XPC=1", s->xpc == 1);
        CHECK("xpc-class: stack balanced", s->sp == SP0);
        CHECK("xpc-class: INTM cleared", !(s->st1 & ST1_INTM));
        free(s);
    }

    printf("dsp irq xpc: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
