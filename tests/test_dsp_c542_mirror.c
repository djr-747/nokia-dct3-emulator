// Compatibility pins for the existing one-page ROM6 image selection.
// These synthetic tests describe the legacy map, not the physical silicon.
// Wide-accumulator bench reads now establish a distinct bit16 domain; the
// separately selected two-page mode is tested in test_dsp_program_page1.c.
// Far calls use TI's two-word PC-deep/XPC-top frame in both modes. Historical
// A5/A6 comments were not accompanied by primary board records and are not
// evidence for the mapping. Interrupt behavior is an independent contract.
//
// Sections: (A) mirror fetch pins incl. ROM4-mode banking unchanged,
// (B) 2-word XPC-top CALL-frame pins incl. the B4FE (FCALLD...RC) +
// FB3C (FCALL...RCD) A5-misbehavior pins, plus gate-off parity pins,
// (C) KEEP-pins (FRETE pop-2, HW push-1 under the production c542+no_xpc combo).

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
#define FG_PC  0xE700u   // IRQ foreground (PROM1: XPC-independent fetch)

// ---- fetch observation (edge-hook method, cf. test_dsp_ovly_window) ----
static int g_n;
static uint32_t g_addr;
static uint16_t g_val;

static void edge_tap(void *opaque, int space, int access,
                     uint32_t addr, uint16_t value)
{
    (void)opaque; (void)access;
    if (space != C54X_EDGE_SPACE_PROG)
        return;
    if (g_n == 0) { g_addr = addr; g_val = value; }
    g_n++;
}

#define P0W    0xF495u   // page-0 word (NOP: executes benignly)
#define B1W    0x5A5Au   // bank-1 shadow word (distinct per bank)
#define B2W    0x6B6Bu
#define B3W    0x7C7Cu

// Fetch one opcode at `pc` under xpc with the c542 gate on/off. OVLY stays
// set: every probe address is above the DARAM window, so prog[] is the
// fetch source (OVLY=0 would serve the off-chip bus law instead — bench:
// [0x2000,0xE000) reads FFFF with OVLY=0, PROM0 NOT visible). Page-0 holds
// P0W, banks 1-3 hold their distinct shadows. Returns the fetched value.
static uint16_t fetch_once(int c542_on, uint16_t xpc, uint16_t pc)
{
    C54xState *s = c54x_init();
    if (!s) { printf("  FATAL: c54x_init returned NULL\n"); exit(2); }
    c54x_set_no_xpc(s, 1);   // production combo (cosim default)
    c54x_set_c542(s, c542_on);
    c54x_reset(s);
    s->pmst = (uint16_t)(s->pmst | PMST_OVLY);   // keep OVLY=1 (see above)
    s->prog[pc] = P0W;
    s->prog[0x10000u | pc] = B1W;
    s->prog[0x20000u | pc] = B2W;
    s->prog[0x30000u | pc] = B3W;
    s->xpc = (uint8_t)xpc;
    c54x_set_initial_pc(s, pc);
    g_n = 0; g_addr = 0; g_val = 0;
    c54x_set_edge_hook(s, edge_tap, NULL);
    c54x_run(s, 1);
    if (g_n < 1) { printf("  FATAL: no program fetch at 0x%04X\n", pc); exit(2); }
    if (g_addr != pc) {
        printf("  FATAL: first program fetch at 0x%04X, want 0x%04X\n",
               (unsigned)g_addr, (unsigned)pc);
        exit(2);
    }
    free(s);
    return g_val;
}

// ---- frame tests (run_at method, cf. test_dsp_farops) ----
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
    // never a vacuous 0 (fresh-state zeros would fake-pass [SP]==XPC checks).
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
    // ---- A0. Non-vacuity: page-0 and shadow words all differ ----
    CHECK("plants distinct (P0/B1/B2/B3)",
          P0W != B1W && P0W != B2W && P0W != B3W &&
          B1W != B2W && B1W != B3W && B2W != B3W);

    // ---- A1. Mirror ON: xpc1/2/3 fetch == page-0 bytes everywhere ----
    CHECK("c542 xpc1 fetch 0x8000 (bank edge) == page-0",
          fetch_once(1, 1, 0x8000u) == P0W);
    CHECK("c542 xpc2 fetch 0x942E (genuine target) == page-0",
          fetch_once(1, 2, 0x942Eu) == P0W);
    CHECK("c542 xpc3 fetch 0x942E == page-0",
          fetch_once(1, 3, 0x942Eu) == P0W);
    CHECK("c542 xpc1 fetch 0xB4FE (misroute site) == page-0",
          fetch_once(1, 1, 0xB4FEu) == P0W);
    CHECK("c542 xpc2 fetch 0xDFFF (bank edge) == page-0",
          fetch_once(1, 2, 0xDFFFu) == P0W);
    CHECK("c542 xpc1 fetch 0x0010 (low) == page-0",
          fetch_once(1, 1, 0x0010u) == P0W);
    CHECK("c542 xpc2 fetch 0x3000 (low) == page-0",
          fetch_once(1, 2, 0x3000u) == P0W);
    CHECK("c542 xpc3 fetch 0xFFD0 (vector stub) == page-0",
          fetch_once(1, 3, 0xFFD0u) == P0W);
    CHECK("c542 xpc1 fetch 0xFF80 (vectors) == page-0",
          fetch_once(1, 1, 0xFF80u) == P0W);

    // ---- A2. Mirror OFF (ROM4 mode): legacy banking unchanged ----
    CHECK("rom4 xpc1 fetch 0x942E == bank-1 shadow",
          fetch_once(0, 1, 0x942Eu) == B1W);
    CHECK("rom4 xpc2 fetch 0xB4FE == bank-2 shadow",
          fetch_once(0, 2, 0xB4FEu) == B2W);
    CHECK("rom4 xpc0 fetch 0x942E == page-0",
          fetch_once(0, 0, 0x942Eu) == P0W);
    CHECK("rom4 xpc1 fetch 0xFF80 (PROM1 fixed) == page-0",
          fetch_once(0, 1, 0xFF80u) == P0W);
    CHECK("rom4 xpc1 fetch 0x3000 (low unbanked) == page-0",
          fetch_once(0, 1, 0x3000u) == P0W);

    // ---- B1. FCALL (F980): push 2 XPC-top (ret=pc+2 deep) ----
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;
        uint16_t c[] = { 0xF981u, TGT };  // FCALL xpc=1 -> TGT
        run_at(s, H_OP, c, 2, 1);
        CHECK("fcall2: pc == target", s->pc == TGT);
        CHECK("fcall2: xpc == page bits", s->xpc == 1);
        CHECK("fcall2: sp pushed 2", s->sp == (uint16_t)(SP0 - 2));
        CHECK("fcall2: [SP] XPC top, [SP+1] ret pc+2 deep",
              s->data[(uint16_t)(SP0 - 2)] == 2 &&
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 2));
        free(s);
    }

    // ---- B2. FCALLD (FB80): push 2 XPC-top (ret=pc+4 deep), 2 slots ----
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;
        uint16_t c[] = { 0xFB81u, TGT, 0xF495u, 0xF495u };  // FCALLD xpc=1
        run_at(s, H_OP, c, 4, 1);
        CHECK("fcalld2: xpc immediate", s->xpc == 1);
        CHECK("fcalld2: 2 delay slots armed", s->delay_slots == 2);
        CHECK("fcalld2: delayed_pc == target", s->delayed_pc == TGT);
        CHECK("fcalld2: sp pushed 2", s->sp == (uint16_t)(SP0 - 2));
        CHECK("fcalld2: [SP] XPC top, [SP+1] ret pc+4 deep",
              s->data[(uint16_t)(SP0 - 2)] == 2 &&
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 4));
        c54x_run(s, 2);  // run the 2 delay slots
        CHECK("fcalld2: pc commits to target after slots", s->pc == TGT);
        free(s);
    }

    // ---- B3. FRET (0xF4E4): pop XPC-first (top), PC-second, restore XPC --
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;                    // preset: must be RESTORED, not kept
        s->data[SP0] = XPCW;           // top: caller XPC (pushed last)
        s->data[SP0 + 1] = RA_VAL;     // deep: return PC (pushed first)
        uint16_t c[] = { 0xF4E4u };
        run_at(s, H_OP, c, 1, 1);
        CHECK("fret2: pc == deep PC", s->pc == RA_VAL);
        CHECK("fret2: sp popped 2", s->sp == (uint16_t)(SP0 + 2));
        CHECK("fret2: xpc restored from top word", s->xpc == XPCW);
        CHECK("fret2: INTM untouched (still set)", !!(s->st1 & ST1_INTM));
        free(s);
    }

    // ---- B4. FCALA A (F4E7) twin: push 2 XPC-top (ret=pc+1 deep) ----
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;
        s->a = ((int64_t)1 << 16) | TGT;
        uint16_t c[] = { 0xF4E7u };
        run_at(s, H_OP, c, 1, 1);
        CHECK("fcala2 A: pc == A(15:0), xpc == A(22:16)",
              s->pc == TGT && s->xpc == 1);
        CHECK("fcala2 A: sp pushed 2", s->sp == (uint16_t)(SP0 - 2));
        CHECK("fcala2 A: [SP] XPC top, [SP+1] ret pc+1 deep",
              s->data[(uint16_t)(SP0 - 2)] == 2 &&
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 1));
        free(s);
    }

    // ---- B5. FCALAD B (F7E7) twin: push 2 XPC-top (ret=pc+3), delayed --
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 0;
        s->b = ((int64_t)2 << 16) | TGT;
        uint16_t c[] = { 0xF7E7u, 0xF495u, 0xF495u };
        run_at(s, H_OP, c, 3, 1);
        CHECK("fcalad2 B: xpc immediate, slots armed, delayed==tgt",
              s->xpc == 2 && s->delay_slots == 2 && s->delayed_pc == TGT);
        CHECK("fcalad2 B: sp pushed 2", s->sp == (uint16_t)(SP0 - 2));
        CHECK("fcalad2 B: [SP] XPC top, [SP+1] ret pc+3 deep",
              s->data[(uint16_t)(SP0 - 2)] == 0 &&
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 3));
        c54x_run(s, 2);
        CHECK("fcalad2 B: pc commits after slots", s->pc == TGT);
        free(s);
    }

    // ---- B6. B4FE idiom FCALLD...RC: A5 MISBEHAVIOR (pinned) ----
    // The near RC pops the XPC word as PC (misroute) and leaves the ra
    // word behind (residue). The old "balanced" pin was the disproved
    // 1-word model; silicon (A5) shows exactly this imbalance.
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;
        uint16_t c[] = { 0xFB80u, TGT, 0xF495u, 0xF495u };
        run_at(s, H_OP, c, 4, 1);          // FCALLD pushes its 2-word frame
        c54x_run(s, 2);                     // delay slots commit to TGT
        s->prog[TGT] = 0xFC00u;             // callee tail: NEAR ret (1 pop)
        s->prog[TGT + 1] = 0xF495u;
        c54x_set_initial_pc(s, TGT);
        c54x_run(s, 1);
        CHECK("fcalld...rc: pops XPC-as-PC (A5 misroute, NOT ra)",
              s->pc == 2 && s->pc != (uint16_t)(H_OP + 4));
        CHECK("fcalld...rc: ra word left behind (sp residue)",
              s->sp == (uint16_t)(SP0 - 1) &&
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 4));
        free(s);
    }

    // ---- B7. FB3C idiom FCALL...RCD: A5 MISBEHAVIOR (pinned) ----
    {
        C54xState *s = fresh(1, 1);
        s->xpc = 2;
        uint16_t c[] = { 0xF981u, TGT };
        run_at(s, H_OP, c, 2, 1);          // FCALL pushes its 2-word frame
        s->prog[TGT] = 0xFE00u;            // callee tail: RCD unc (1 pop)
        s->prog[TGT + 1] = 0xF495u;
        s->prog[TGT + 2] = 0xF495u;
        c54x_set_initial_pc(s, TGT);
        c54x_run(s, 3);                     // RCD + 2 delay slots
        CHECK("fcall...rcd: pops XPC-as-PC (A5 misroute, NOT ra)",
              s->pc == 2 && s->pc != (uint16_t)(H_OP + 2));
        CHECK("fcall...rcd: ra word left behind (sp residue)",
              s->sp == (uint16_t)(SP0 - 1) &&
              s->data[(uint16_t)(SP0 - 1)] == (uint16_t)(H_OP + 2));
        free(s);
    }

    // ---- B8. Gate-OFF (ROM4 path): SAME 2-word XPC-top layout ----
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

    // ---- C1. KEEP: FRETE still pops 2 (IRQ frame untouched by narrowing) --
    {
        C54xState *s = fresh(1, 1);   // production combo c542+no_xpc
        s->data[SP0] = XPCW;          // top: XPC (stub-PSHM-XPC position)
        s->data[SP0 + 1] = RA_VAL;    // deep: PC (HW-pushed position)
        uint16_t c[] = { 0xF4E5u };
        run_at(s, H_OP, c, 1, 1);
        CHECK("keep frete: pc == deep PC", s->pc == RA_VAL);
        CHECK("keep frete: xpc == top XPC", s->xpc == XPCW);
        CHECK("keep frete: sp popped 2", s->sp == (uint16_t)(SP0 + 2));
        CHECK("keep frete: INTM cleared", !(s->st1 & ST1_INTM));
        free(s);
    }

    // ---- C2. KEEP: HW IRQ entry still pushes 1 (no_xpc, c542 on) ----
    {
        C54xState *s = fresh(1, 1);
        s->st1 &= (uint16_t)~ST1_INTM;   // direct write: no intm_guard
        s->imr = (uint16_t)(1u << 4);
        s->ifr = 0;
        s->xpc = 1;
        c54x_set_initial_pc(s, FG_PC);
        c54x_interrupt_ex(s, 20, 4);     // sync-run entry, IPTR=0x1FF
        CHECK("keep hw: 1-word frame", s->sp == (uint16_t)(SP0 - 1));
        CHECK("keep hw: [SP] is foreground ra",
              s->data[(uint16_t)(SP0 - 1)] == FG_PC);
        CHECK("keep hw: vectors to stub", s->pc == 0xFFD0u);
        CHECK("keep hw: INTM set, XPC live",
              !!(s->st1 & ST1_INTM) && s->xpc == 1);
        free(s);
    }

    printf("dsp c542 mirror: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
