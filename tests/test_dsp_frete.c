// FRETE (0xF4E5) far-return-from-interrupt decode pin (8210/ROM6 TINT path).
//
// The F4E0-FF range in c54x_exec_one is blanket-NOP'd except E1/E4/EB; F4E5
// (FRETE: pop XPC + PC, clear INTM) used to be swallowed by that NOP, so the
// 8210 TINT handler — a bare FRETE at DARAM 0x05FA — fell into RET@05FC and
// returned to PC=0 with a +1 word leak per TINT. This pins:
//   - FRETE pops 2 words (XPC first/top, PC second — the interrupt-frame
//     order, twin of delayed FRETED/F6E5), clears INTM, jumps to the PC word;
//     unconditional (no no_xpc guard: under no_xpc the HW pushes PC-only and
//     the vec19 stub's PSHM XPC is the 2nd word).
//   - Neighbors F4E0/F4E8 stay NOPs (PC+1, SP/INTM untouched).
// NOTE F4E2 is BACC A (real handler above the NOP catch-all), NOT a NOP —
// deliberately absent from the NOP set.

#include <stdio.h>
#include <stdlib.h>

#include "calypso_c54x.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

#define HND_PC   0x05FAu   // 8210 TINT handler entry (bare FRETE), DARAM via OVLY
#define RET_ADDR 0x27D0u   // synthetic foreground resume PC
#define XPC_WORD 0x0001u   // synthetic pushed-XPC word (legal: <= 2)
#define SP0      0x0FFEu   // SP with a 2-word frame at [SP0]=XPC,[SP0+1]=PC

struct outcome { uint16_t pc, sp, st1, xpc; };

static struct outcome run_one(int no_xpc, uint16_t op)
{
    struct outcome o = { 0, 0, 0, 0 };
    C54xState *s = c54x_init();
    if (!s) { printf("  FATAL: c54x_init returned NULL\n"); exit(2); }
    c54x_set_no_xpc(s, no_xpc);
    c54x_reset(s);   // ST1=INTM|SXM|XF, SP=0x1100, XPC=0; clobbers DARAM: poke after
    if (!(s->st1 & ST1_INTM)) { printf("  FATAL: reset left INTM=0\n"); exit(2); }
    s->prog[HND_PC] = op;   // belt & braces: the fetch path is OVLY->data[] here
    s->data[HND_PC] = op;
    s->prog[HND_PC + 1] = 0xF495u;  // NOP padding: fall-through/overrun is benign
    s->data[HND_PC + 1] = 0xF495u;
    s->prog[RET_ADDR] = 0xF495u;
    s->data[RET_ADDR] = 0xF495u;
    s->data[SP0] = XPC_WORD;      // top: XPC (vec19 PSHM XPC under no_xpc; HW under XPC class)
    s->data[SP0 + 1] = RET_ADDR;  // deep: HW-pushed PC
    s->sp = SP0;
    s->xpc = 0;                   // IRQ entry forces page 0 for the vector fetch
    c54x_set_initial_pc(s, HND_PC);
    c54x_run(s, 1);
    o.pc = s->pc; o.sp = s->sp; o.st1 = s->st1; o.xpc = s->xpc;
    free(s);
    return o;
}

int main(void)
{
    // 1. no_xpc=1 (8210/ROM6 TINT frame: HW PC + stub PSHM XPC on top).
    struct outcome t = run_one(1, 0xF4E5u);
    CHECK("frete no_xpc: pc == pushed PC", t.pc == RET_ADDR);
    CHECK("frete no_xpc: sp popped 2", t.sp == (uint16_t)(SP0 + 2));
    CHECK("frete no_xpc: INTM cleared", !(t.st1 & ST1_INTM));
    CHECK("frete no_xpc: xpc == pushed XPC", t.xpc == XPC_WORD);

    // 2. XPC-class (!no_xpc): HW 2-word frame, same expectations.
    struct outcome x = run_one(0, 0xF4E5u);
    CHECK("frete xpc-class: pc == pushed PC", x.pc == RET_ADDR);
    CHECK("frete xpc-class: sp popped 2", x.sp == (uint16_t)(SP0 + 2));
    CHECK("frete xpc-class: INTM cleared", !(x.st1 & ST1_INTM));
    CHECK("frete xpc-class: xpc == pushed XPC", x.xpc == XPC_WORD);

    // 3. Neighbors stay NOPs: PC+1, SP/INTM untouched.
    struct outcome n0 = run_one(1, 0xF4E0u);
    CHECK("f4e0 still NOP: pc+1", n0.pc == HND_PC + 1);
    CHECK("f4e0 still NOP: sp untouched", n0.sp == SP0);
    CHECK("f4e0 still NOP: INTM still set", !!(n0.st1 & ST1_INTM));
    struct outcome n8 = run_one(1, 0xF4E8u);
    CHECK("f4e8 still NOP: pc+1", n8.pc == HND_PC + 1);
    CHECK("f4e8 still NOP: sp untouched", n8.sp == SP0);
    CHECK("f4e8 still NOP: INTM still set", !!(n8.st1 & ST1_INTM));

    printf("dsp frete: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
