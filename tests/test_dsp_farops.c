// Far-op family audit pins (TI-spec 2-word frames, bench-proven on LEAD).
//
// FRAME LAYOUT (all modes): far CALLs push 2 words, PC-deep / XPC-on-top:
// the return PC is pushed FIRST (deep), the caller XPC SECOND (top, TOS).
// FRET pops XPC-first (top) then PC (deep) and restores XPC. This is
// SPRU172C order and it is what LEAD silicon does — proven by bench:
//   A6: FCALL...FRET round-trips with [SP0-1]=ra, [SP0-2]=XPC (det x2);
//   A5: FCALL...near-RET misbehaves (the near ret pops the XPC word as PC).
// The ti-c54x oracle (spec XPC-top-2) agrees with silicon.
//
// WHY THE OLD PINS WERE REPLACED (not silently weakened): the previous
// battery pinned 1-word PC-only frames (71/71 green) — but no silicon
// 1-word measurement ever existed; it pinned our own model. Bench A5/A6
// disproved it: silicon pushes 2 words XPC-on-top, so FCALL...near-ret
// pairs (B4FA/B4FE, FB3C, E6FA) are cold/unreachable slide artifacts, and
// every taken far return is a FRET. The old "FCALL...ret balanced" pins
// are replaced by A5-misbehavior pins (near ret pops XPC-as-PC + residue).
//
// Also pins the F7E6/F7E7 B-twins (FBACCD B / FCALAD B per SPRU172C opcode
// Z/S bits + tic54x-objdump; the old F7E0-FF blanket-NOP swallowed them),
// the already-correct FB/FBD/FBACC/FRETD/RETE behavior, and the F7E0/F7E1
// carve-out guards. IRQ frames (FRETE/FRETED, HW entry) are untouched.

#include <stdio.h>
#include <stdlib.h>

#include "calypso_c54x.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

#define H_OP   0x3000u   // far-op site (prog[]-only view: no OVLY ambiguity)
#define TGT    0x3100u   // branch/call target
#define RA_VAL 0x3200u   // synthetic return address word
#define XPCW   0x0001u   // synthetic pushed-XPC word (legal: <= 2)
#define SP0    0x0F00u   // scratch stack (data[])

static C54xState *fresh(int no_xpc, int c542)
{
    C54xState *s = c54x_init();
    if (!s) { printf("  FATAL: c54x_init returned NULL\n"); exit(2); }
    c54x_set_no_xpc(s, no_xpc);
    c54x_set_c542(s, c542);
    c54x_reset(s);   // ST1=INTM|SXM|XF, SP=0x1100, XPC=0; poke code/stack after
    s->xpc = 0;
    s->sp = SP0;
    // Sentinel-fill the frame window so a missing/short push reads 0xBEEF,
    // never a vacuous 0 (fresh-state zeros would fake-pass checks).
    for (unsigned i = 0; i < 8; i++)
        s->data[(uint16_t)(SP0 - 4 + i)] = 0xBEEFu;
    return s;
}

// Run exactly n instructions starting at pc. code[0..nwords) is laid at H_OP,
// NOP-padded after; slots for delayed ops must be inside code[].
static void run_at(C54xState *s, uint16_t pc, const uint16_t *code,
                   unsigned nwords, int ninsn)
{
    for (unsigned i = 0; i < nwords; i++)
        s->prog[(uint16_t)(pc + i)] = code[i];
    for (unsigned i = nwords; i < nwords + 4; i++)
        s->prog[(uint16_t)(pc + i)] = 0xF495u;  // NOP padding
    s->prog[TGT] = 0xF495u;
    s->prog[RA_VAL] = 0xF495u;
    c54x_set_initial_pc(s, pc);
    c54x_run(s, ninsn);
}

int main(void)
{
    // ---- 1. FRET (0xF4E4): pops XPC-first (top), PC-second (deep) ----
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;                  // preset: FRET must RESTORE it, not keep
        s->data[SP0] = XPCW;         // top: caller XPC (pushed last)
        s->data[SP0 + 1] = RA_VAL;   // deep: return PC (pushed first)
        uint16_t c[] = { 0xF4E4u };
        run_at(s, H_OP, c, 1, 1);
        CHECK("fret: pc == deep PC word", s->pc == RA_VAL);
        CHECK("fret: xpc restored from top word", s->xpc == XPCW);
        CHECK("fret: sp popped 2", s->sp == (uint16_t)(SP0 + 2));
        CHECK("fret: INTM untouched (still set)", !!(s->st1 & ST1_INTM));
        free(s);
    }

    // ---- 2. FCALL (F980): pushes 2, PC-deep / XPC-top, ret=pc+2 ----
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;                          // caller page (distinguishes words)
        uint16_t c[] = { 0xF981u, TGT };     // FCALL xpc=1 -> TGT
        run_at(s, H_OP, c, 2, 1);
        CHECK("fcall: pc == target", s->pc == TGT);
        CHECK("fcall: xpc == page bits", s->xpc == 1);
        CHECK("fcall: sp pushed 2", s->sp == (uint16_t)(SP0 - 2));
        CHECK("fcall: [SP] is caller XPC on top",
              s->data[(uint16_t)(SP0 - 2)] == 2);
        CHECK("fcall: [SP+1] is ret pc+2 deep",
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 2));
        free(s);
    }

    // ---- 3. FCALLD (FB80): pushes 2 XPC-top, ret=pc+4, 2 delay slots ----
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;
        uint16_t c[] = { 0xFB81u, TGT, 0xF495u, 0xF495u };  // FCALLD xpc=1
        run_at(s, H_OP, c, 4, 1);
        CHECK("fcalld: xpc immediate", s->xpc == 1);
        CHECK("fcalld: 2 delay slots armed", s->delay_slots == 2);
        CHECK("fcalld: delayed_pc == target", s->delayed_pc == TGT);
        CHECK("fcalld: sp pushed 2", s->sp == (uint16_t)(SP0 - 2));
        CHECK("fcalld: [SP] is caller XPC on top",
              s->data[(uint16_t)(SP0 - 2)] == 2);
        CHECK("fcalld: [SP+1] is ret pc+4 deep",
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 4));
        c54x_run(s, 2);  // run the 2 delay slots
        CHECK("fcalld: pc commits to target after slots", s->pc == TGT);
        free(s);
    }

    // ---- 4. FCALA A/B (F4E7/F5E7): pushes 2 XPC-top, ret=pc+1 ----
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;
        s->a = ((int64_t)1 << 16) | TGT;
        uint16_t c[] = { 0xF4E7u };
        run_at(s, H_OP, c, 1, 1);
        CHECK("fcala A: pc == A(15:0)", s->pc == TGT);
        CHECK("fcala A: xpc == A(22:16)", s->xpc == 1);
        CHECK("fcala A: [SP] is caller XPC on top",
              s->data[(uint16_t)(SP0 - 2)] == 2);
        CHECK("fcala A: [SP+1] is ret pc+1 deep",
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 1));
        free(s);
    }
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;
        s->b = ((int64_t)1 << 16) | TGT;
        uint16_t c[] = { 0xF5E7u };
        run_at(s, H_OP, c, 1, 1);
        CHECK("fcala B: pc == B(15:0)", s->pc == TGT);
        CHECK("fcala B: xpc == B(22:16)", s->xpc == 1);
        CHECK("fcala B: [SP] is caller XPC on top",
              s->data[(uint16_t)(SP0 - 2)] == 2);
        CHECK("fcala B: [SP+1] is ret pc+1 deep",
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 1));
        free(s);
    }

    // ---- 5. FCALAD A (F6E7): pushes 2 XPC-top, ret=pc+3, delayed ----
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;
        s->a = ((int64_t)1 << 16) | TGT;
        uint16_t c[] = { 0xF6E7u, 0xF495u, 0xF495u };
        run_at(s, H_OP, c, 3, 1);
        CHECK("fcalad A: xpc immediate", s->xpc == 1);
        CHECK("fcalad A: 2 delay slots armed", s->delay_slots == 2);
        CHECK("fcalad A: delayed_pc == A(15:0)", s->delayed_pc == TGT);
        CHECK("fcalad A: [SP] is caller XPC on top",
              s->data[(uint16_t)(SP0 - 2)] == 2);
        CHECK("fcalad A: [SP+1] is ret pc+3 deep",
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 3));
        c54x_run(s, 2);
        CHECK("fcalad A: pc commits after slots", s->pc == TGT);
        free(s);
    }

    // ---- 6. FBACCD B (0xF7E6, was blanket-NOP): branch to B, delayed ----
    {
        C54xState *s = fresh(1, 1);
        s->b = ((int64_t)1 << 16) | TGT;
        uint16_t c[] = { 0xF7E6u, 0xF495u, 0xF495u };
        run_at(s, H_OP, c, 3, 1);
        CHECK("fbaccd B: xpc == B(22:16)", s->xpc == 1);
        CHECK("fbaccd B: 2 delay slots armed", s->delay_slots == 2);
        CHECK("fbaccd B: delayed_pc == B(15:0)", s->delayed_pc == TGT);
        CHECK("fbaccd B: no push", s->sp == SP0);
        c54x_run(s, 2);
        CHECK("fbaccd B: pc commits after slots", s->pc == TGT);
        free(s);
    }

    // ---- 7. FCALAD B (0xF7E7, was blanket-NOP): like FCALAD A via B ----
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;
        s->b = ((int64_t)1 << 16) | TGT;
        uint16_t c[] = { 0xF7E7u, 0xF495u, 0xF495u };
        run_at(s, H_OP, c, 3, 1);
        CHECK("fcalad B: xpc immediate", s->xpc == 1);
        CHECK("fcalad B: 2 delay slots armed", s->delay_slots == 2);
        CHECK("fcalad B: delayed_pc == B(15:0)", s->delayed_pc == TGT);
        CHECK("fcalad B: sp pushed 2", s->sp == (uint16_t)(SP0 - 2));
        CHECK("fcalad B: [SP] is caller XPC on top",
              s->data[(uint16_t)(SP0 - 2)] == 2);
        CHECK("fcalad B: [SP+1] is ret pc+3 deep",
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 3));
        c54x_run(s, 2);
        CHECK("fcalad B: pc commits after slots", s->pc == TGT);
        free(s);
    }

    // ---- 8a. Round-trip FCALL...FRET (bench A6: balanced, XPC restored) --
    // A6 ground truth: [SP0-1]=ra (deep), [SP0-2]=XPC (top); FRET pops
    // XPC-first/PC-second and the caller page comes back.
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;
        uint16_t c[] = { 0xF981u, TGT };
        run_at(s, H_OP, c, 2, 1);          // FCALL pushes its 2-word frame
        CHECK("fcall...fret: [SP0-1] is ra (A6 deep)",
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 2));
        CHECK("fcall...fret: [SP0-2] is caller XPC (A6 top)",
              s->data[(uint16_t)(SP0 - 2)] == 2);
        s->prog[TGT] = 0xF4E4u;            // callee tail: FRET
        s->prog[TGT + 1] = 0xF495u;
        c54x_set_initial_pc(s, TGT);
        c54x_run(s, 1);
        CHECK("fcall...fret: returns past FCALL", s->pc == (uint16_t)(H_OP + 2));
        CHECK("fcall...fret: stack balanced", s->sp == SP0);
        CHECK("fcall...fret: caller XPC restored", s->xpc == 2);
        free(s);
    }

    // ---- 8b. Bench-A5 idiom FCALL...near-ret: MISBEHAVES (pinned) ----
    // Silicon chaos x3: the near ret pops the TOP word — the caller XPC —
    // as PC, misrouting into the vectors, and leaves the ra word behind
    // (sp residue). The old "balanced FCALL...ret" pin was the disproved
    // 1-word model; spec order makes the imbalance VISIBLE, as on silicon.
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;                        // nonzero page, like FCALL xpc=1
        uint16_t c[] = { 0xF981u, TGT };
        run_at(s, H_OP, c, 2, 1);          // FCALL pushes {ra-deep,XPC-top}
        s->prog[TGT] = 0xFC00u;            // callee tail: NEAR ret (1 pop)
        s->prog[TGT + 1] = 0xF495u;
        c54x_set_initial_pc(s, TGT);
        c54x_run(s, 1);
        CHECK("fcall...ret: pops XPC-as-PC (A5 misroute, NOT ra)",
              s->pc == 2 && s->pc != (uint16_t)(H_OP + 2));
        CHECK("fcall...ret: ra word left behind (sp residue)",
              s->sp == (uint16_t)(SP0 - 1) &&
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 2));
        free(s);
    }

    // ---- 8c. Gate-off (c542=0, ROM4 path): SAME 2-word XPC-top layout --
    // The fix unifies both paths: the old gate-off PC-top order was wrong
    // too (matched FCALL/FRET pairs are order-neutral, so ROM4 boots hold).
    {
        C54xState *s = fresh(1, 0);
        s->xpc = 2;
        uint16_t c[] = { 0xF981u, TGT };
        run_at(s, H_OP, c, 2, 1);
        CHECK("gateoff fcall: sp pushed 2", s->sp == (uint16_t)(SP0 - 2));
        CHECK("gateoff fcall: [SP] XPC top, [SP+1] ret deep",
              s->data[(uint16_t)(SP0 - 2)] == 2 &&
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 2));
        free(s);
    }
    {
        C54xState *s = fresh(1, 0);
        s->data[SP0] = XPCW;
        s->data[SP0 + 1] = RA_VAL;
        uint16_t c[] = { 0xF4E4u };
        run_at(s, H_OP, c, 1, 1);
        CHECK("gateoff fret: pc == deep PC, xpc == top XPC",
              s->pc == RA_VAL && s->xpc == XPCW);
        CHECK("gateoff fret: sp popped 2", s->sp == (uint16_t)(SP0 + 2));
        free(s);
    }

    // ---- 9. Neighbor pins (IRQ-frame / branch behavior; must not regress) --
    {
        C54xState *s = fresh(1, 1);   // FB: immediate, no push, no delay
        uint16_t c[] = { 0xF882u, TGT };
        run_at(s, H_OP, c, 2, 1);
        CHECK("fb: pc == target", s->pc == TGT);
        CHECK("fb: xpc set", s->xpc == 2);
        CHECK("fb: no push, no delay", s->sp == SP0 && s->delay_slots == 0);
        free(s);
    }
    {
        C54xState *s = fresh(1, 1);   // FBD: XPC immediate, PC delayed
        uint16_t c[] = { 0xFA81u, TGT, 0xF495u, 0xF495u };
        run_at(s, H_OP, c, 4, 1);
        CHECK("fbd: xpc immediate", s->xpc == 1);
        CHECK("fbd: delayed, no push",
              s->delay_slots == 2 && s->delayed_pc == TGT && s->sp == SP0);
        c54x_run(s, 2);
        CHECK("fbd: pc commits after slots", s->pc == TGT);
        free(s);
    }
    {
        C54xState *s = fresh(1, 1);   // FRETD: XPC-first pop (IRQ layout)
        s->data[SP0] = XPCW;       // top: XPC (stub-PSHM-XPC position)
        s->data[SP0 + 1] = RA_VAL; // deep: PC (HW-pushed position)
        uint16_t c[] = { 0xF6E4u, 0xF495u, 0xF495u };
        run_at(s, H_OP, c, 3, 1);
        CHECK("fretd: delayed_pc == deep PC", s->delayed_pc == RA_VAL);
        CHECK("fretd: xpc == top XPC", s->xpc == XPCW);
        CHECK("fretd: sp popped 2", s->sp == (uint16_t)(SP0 + 2));
        CHECK("fretd: INTM kept (only FRETED clears)",
              !!(s->st1 & ST1_INTM));
        c54x_run(s, 2);
        CHECK("fretd: pc commits after slots", s->pc == RA_VAL);
        free(s);
    }
    {
        C54xState *s = fresh(1, 1);   // RETE under no_xpc: 1-word pop + INTM clear
        s->data[SP0] = RA_VAL;
        uint16_t c[] = { 0xF4EBu };
        run_at(s, H_OP, c, 1, 1);
        CHECK("rete no_xpc: pc == popped PC", s->pc == RA_VAL);
        CHECK("rete no_xpc: sp popped 1", s->sp == (uint16_t)(SP0 + 1));
        CHECK("rete no_xpc: INTM cleared", !(s->st1 & ST1_INTM));
        free(s);
    }
    {
        C54xState *s = fresh(0, 0);   // RETE XPC-class: 2-word pop + INTM clear
        s->data[SP0] = XPCW;
        s->data[SP0 + 1] = RA_VAL;
        uint16_t c[] = { 0xF4EBu };
        run_at(s, H_OP, c, 1, 1);
        CHECK("rete xpc-class: pc == deep PC", s->pc == RA_VAL);
        CHECK("rete xpc-class: xpc == top XPC", s->xpc == XPCW);
        CHECK("rete xpc-class: sp popped 2", s->sp == (uint16_t)(SP0 + 2));
        CHECK("rete xpc-class: INTM cleared", !(s->st1 & ST1_INTM));
        free(s);
    }
    {
        C54xState *s = fresh(1, 1);   // FBACC A: no-push branch via A
        s->a = ((int64_t)1 << 16) | TGT;
        uint16_t c[] = { 0xF4E6u };
        run_at(s, H_OP, c, 1, 1);
        CHECK("fbacc A: pc == A(15:0)", s->pc == TGT);
        CHECK("fbacc A: xpc set, no push", s->xpc == 1 && s->sp == SP0);
        free(s);
    }
    {
        C54xState *s = fresh(1, 1);   // F7E0 (RESET slot) stays benign NOP
        uint16_t c[] = { 0xF7E0u };
        run_at(s, H_OP, c, 1, 1);
        CHECK("f7e0 still NOP: pc+1", s->pc == H_OP + 1);
        CHECK("f7e0 still NOP: sp/INTM untouched",
              s->sp == SP0 && !!(s->st1 & ST1_INTM));
        free(s);
    }
    {
        C54xState *s = fresh(1, 1);   // F7E1 still IDLE 3 (carve-out guard)
        uint16_t c[] = { 0xF7E1u };
        run_at(s, H_OP, c, 1, 1);
        CHECK("f7e1 still IDLE: idle flag", s->idle);
        free(s);
    }

    printf("dsp farops: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
