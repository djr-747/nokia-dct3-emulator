/* DSP54_FRAMEHALT / DSP54_SPHALT live tripwires (third_party/c54x/calypso_c54x.c).
 *
 * The irqframe entry/exit SP check (DSP54_RUNAWAY, printf-only) is upgraded by
 * DSP54_FRAMEHALT=1 to HALT on mismatch, and DSP54_SPHALT=lo,hi halts the
 * moment post-exec SP leaves [lo,hi]. Both are default-off: unset/empty/
 * malformed leaves behavior bit-identical (no trips anywhere).
 *
 * HOOK SURFACE (exit opcodes that pop through irqframe_check):
 *   hooked:   RETE  F4EB (near ISR exit, pops PC [+XPC unless no_xpc])
 *             FRETE F4E5 (far ISR exit, pops XPC+PC — the ROM6 ISR exit:
 *                        vec16/vec20 tails @25D8/27CC/2866/2BA0)
 *             RETED F6EB (delayed near ISR exit — ROM6 0x9A2C/0x9A49)
 *             FRETED F6E5 (delayed far ISR exit, RETED/FRETE twin)
 *   unhooked: FRET F4E4 / FRETD F6E4 / RETFD F69B / RET / RETD / RCD —
 *             subroutine returns (no INTM clear; hooking them would trip on
 *             ordinary calls); POPM ST1 + RCD idiom has no single pop site.
 *
 * Env knobs are process-memoized (getenv tri-state), so each knob
 * configuration runs in a fork+exec'd child; the parent aggregates. Every
 * child drives the real C54x core directly (C542-class 1-word frames,
 * no_xpc=1):
 *
 *   fh_trip      FRAMEHALT=1, take vec16 + unbalanced ISR (extra PSHM, no POPM
 *                mate) + RETE  -> HALTED at the guilty RETE, nothing executes
 *                after it (executed == ISR length).
 *   fh_balanced  FRAMEHALT=1, take vec16 + balanced PSHM/POPM pair + RETE ->
 *                silent, SP/pc restored exactly (negative control).
 *   fh_frete_trip    FRAMEHALT=1, vec16-shaped take (HW PC + stub PSHM XPC) +
 *                unbalanced ISR + FRETE -> HALTED at the guilty FRETE.
 *   fh_frete_balanced  FRAMEHALT=1, vec16-shaped take + balanced ISR + FRETE
 *                -> silent, SP/pc restored, INTM cleared.
 *   fh_reted_trip / fh_reted_balanced  same pair through delayed RETED
 *                (2 delay slots; on trip the loop breaks before slot 1 runs).
 *   fh_freted_balanced  balanced take+ISR through delayed FRETED -> silent.
 *   fh_fret_keeps_note  FRET (unhooked subroutine return) neither trips nor
 *                consumes the outstanding entry note: a follow-up imbalanced
 *                RETE still trips.
 *   sp_trip      SPHALT=[0x1FFF,0x2000], two-PSHM walkout from SP=0x2000 ->
 *                first PSHM silent, second trips; HALTED with executed == 2.
 *   sp_silent    SPHALT=[0x1FFD,0x2000] covering a balanced take+ISR -> silent.
 *   runaway_only RUNAWAY=1 (FRAMEHALT unset), unbalanced ISR -> printf-only
 *                legacy behavior preserved: NOT halted.
 *   unset_silent all knobs unset, unbalanced ISR + SP excursion -> no trips.
 *   empty_silent FRAMEHALT=/SPHALT= empty, unbalanced ISR -> no trips.
 *   malformed1   SPHALT=nope -> off, no trips.
 *   malformed2   SPHALT=0x400,0x200 (lo>hi) -> off, no trips.
 */

#include "calypso_c54x.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

/* C54x single-word encodings used below (see the core's PSHM/POPM/F4xx decodes). */
#define OP_PSHM_ST0 0x4A06u
#define OP_PSHM_ST1 0x4A07u
#define OP_PSHM_XPC 0x4A1Eu   /* MMR_XPC=0x1E: the vector stub's 2nd push */
#define OP_POPM_ST1 0x8A07u
#define OP_POPM_ST0 0x8A06u
#define OP_RETE     0xF4EBu
#define OP_FRETE    0xF4E5u
#define OP_RETED    0xF6EBu
#define OP_FRETED   0xF6E5u
#define OP_FRET     0xF4E4u
#define OP_NOP      0xF4E8u   /* proven NOP: PC+1, SP/INTM untouched (frete test) */

#define FG_PC 0x9000u   /* foreground pc: the take pushes this as ra */
#define VEC16 0xFFC0u   /* vec16 slot with IPTR=0x1FF: 0xFF80 + 16*4 */

static C54xState *mk_state(void)
{
    C54xState *s = calloc(1, sizeof *s);
    if (!s) { fprintf(stderr, "oom\n"); exit(1); }
    s->running = true;
    s->no_xpc = true;      /* C542-class: HW pushes PC only (1-word frame) */
    s->pc = FG_PC;
    s->sp = 0x2000u;
    s->pmst = (uint16_t)(0x1FFu << PMST_IPTR_SHIFT);
    s->st1 = 0;            /* INTM=0 so the take vectors immediately */
    s->imr = 1u;           /* vec16 == imr bit 0 */
    s->ifr = 0;
    s->idle = false;
    return s;
}

/* Synchronous vec16 take (host seam): pushes ra=FG_PC, vectors to 0x40. */
static int do_take(C54xState *s)
{
    uint16_t expected_pc = (uint16_t)s->pc;
    c54x_interrupt_ex(s, 16, 0);
    if (s->pc != VEC16 || s->sp != 0x1FFFu ||
        s->data[0x1FFFu] != expected_pc) {
        fprintf(stderr, "take FAIL: pc=%04x sp=%04x tos=%04x\n",
                (unsigned)s->pc, s->sp, s->data[0x1FFFu]);
        return 1;
    }
    return 0;
}

static int balanced_isr(C54xState *s)
{
    s->prog[VEC16 + 0] = OP_PSHM_ST0;
    s->prog[VEC16 + 1] = OP_PSHM_ST1;
    s->prog[VEC16 + 2] = OP_POPM_ST1;
    s->prog[VEC16 + 3] = OP_POPM_ST0;
    s->prog[VEC16 + 4] = OP_RETE;
    return 5;
}

static int unbalanced_isr(C54xState *s)
{
    s->prog[VEC16 + 0] = OP_PSHM_ST0;
    s->prog[VEC16 + 1] = OP_PSHM_ST1;
    s->prog[VEC16 + 2] = OP_PSHM_ST0;   /* extra push, never popped */
    s->prog[VEC16 + 3] = OP_POPM_ST1;
    s->prog[VEC16 + 4] = OP_POPM_ST0;
    s->prog[VEC16 + 5] = OP_RETE;
    return 6;
}

/* Vec16-shaped ISR for the far exits: stub PSHM XPC first (the 2nd frame
 * word under no_xpc), then the body, then the 2-word-pop exit. */
static int frete_isr(C54xState *s, int unbalanced, uint16_t exit_op)
{
    int i = 0;
    s->prog[VEC16 + i++] = OP_PSHM_XPC;
    s->prog[VEC16 + i++] = OP_PSHM_ST0;
    s->prog[VEC16 + i++] = OP_PSHM_ST1;
    if (unbalanced)
        s->prog[VEC16 + i++] = OP_PSHM_ST0;   /* extra push, never popped */
    s->prog[VEC16 + i++] = OP_POPM_ST1;
    s->prog[VEC16 + i++] = OP_POPM_ST0;
    s->prog[VEC16 + i++] = exit_op;
    return i;
}

/* --- cases (run one per child process) --- */

static int case_fh_trip(void)
{
    C54xState *s = mk_state();
    int len = unbalanced_isr(s);
    /* Canary: the RETE pops ra=0, so without the freeze the next insn would
     * execute here and move SP. executed excludes the tripping insn itself
     * (the halt break sits before executed++, same as the DSPHALTSP break). */
    s->prog[0x0000u] = OP_PSHM_ST0;
    if (do_take(s)) { free(s); return 1; }
    int n = c54x_run(s, 100);
    int bad = (n != len - 1) || !c54x_halted() || s->pc != 0 || s->sp != 0x1FFFu;
    if (bad)
        fprintf(stderr, "fh_trip FAIL: executed=%d (want %d) halted=%d pc=%04x sp=%04x\n",
                n, len - 1, c54x_halted(), (unsigned)s->pc, s->sp);
    free(s);
    return bad;
}

static int case_fh_balanced(void)
{
    C54xState *s = mk_state();
    int len = balanced_isr(s);
    if (do_take(s)) { free(s); return 1; }
    int n = c54x_run(s, len);
    int bad = (n != len) || c54x_halted() || s->sp != 0x2000u || s->pc != FG_PC;
    if (bad)
        fprintf(stderr, "fh_balanced FAIL: executed=%d halted=%d sp=%04x pc=%04x\n",
                n, c54x_halted(), s->sp, (unsigned)s->pc);
    free(s);
    return bad;
}

/* A frame returning into the resident low-memory traffic kernel is just as
 * valid as the conventional high-ROM foreground used by the other cases.
 * The old "RA < 0x80" shortcut falsely tripped on the live 3310 TCH path at
 * RA 0x006d even though both the saved PC and SP matched exactly. */
static int case_fh_low_pc_balanced(void)
{
    C54xState *s = mk_state();
    int len = balanced_isr(s);
    s->pc = 0x006du;
    if (do_take(s)) { free(s); return 1; }
    int n = c54x_run(s, len);
    int bad = (n != len) || c54x_halted() || s->sp != 0x2000u ||
              s->pc != 0x006du;
    if (bad)
        fprintf(stderr,
                "fh_low_pc_balanced FAIL: executed=%d halted=%d sp=%04x pc=%04x\n",
                n, c54x_halted(), s->sp, (unsigned)s->pc);
    free(s);
    return bad;
}

static int case_fh_frete_trip(void)
{
    C54xState *s = mk_state();
    int len = frete_isr(s, 1, OP_FRETE);
    /* Canary: the FRETE pops ra=0 (extra-pushed ST0), so an un-frozen run
     * would execute here and move SP. */
    s->prog[0x0000u] = OP_PSHM_ST0;
    if (do_take(s)) { free(s); return 1; }
    int n = c54x_run(s, 100);
    /* Pops: XPC<-0 (extra ST0), PC<-0 (stub XPC slot holds pushed xpc=0...
     * actually the extra push shifts everything: ra word read is 0x0000),
     * sp ends one word short of the entry note. */
    int bad = (n != len - 1) || !c54x_halted() || s->pc != 0 || s->sp != 0x1FFFu;
    if (bad)
        fprintf(stderr, "fh_frete_trip FAIL: executed=%d (want %d) halted=%d pc=%04x sp=%04x\n",
                n, len - 1, c54x_halted(), (unsigned)s->pc, s->sp);
    free(s);
    return bad;
}

static int case_fh_frete_balanced(void)
{
    C54xState *s = mk_state();
    int len = frete_isr(s, 0, OP_FRETE);
    if (do_take(s)) { free(s); return 1; }
    int n = c54x_run(s, len);
    int bad = (n != len) || c54x_halted() || s->sp != 0x2000u || s->pc != FG_PC ||
              (s->st1 & ST1_INTM);
    if (bad)
        fprintf(stderr, "fh_frete_balanced FAIL: executed=%d halted=%d sp=%04x pc=%04x st1=%04x\n",
                n, c54x_halted(), s->sp, (unsigned)s->pc, s->st1);
    free(s);
    return bad;
}

/* Delayed-exit cases: body + RETED/FRETED + 2 delay slots. On trip the loop
 * breaks before slot 1 runs (slot 1 is a PSHM canary: it must not execute). */
static int case_fh_reted(int unbalanced)
{
    const char *name = unbalanced ? "fh_reted_trip" : "fh_reted_balanced";
    C54xState *s = mk_state();
    int i = 0;
    s->prog[VEC16 + i++] = OP_PSHM_ST0;
    s->prog[VEC16 + i++] = OP_PSHM_ST1;
    if (unbalanced)
        s->prog[VEC16 + i++] = OP_PSHM_ST0;   /* extra push, never popped */
    s->prog[VEC16 + i++] = OP_POPM_ST1;
    s->prog[VEC16 + i++] = OP_POPM_ST0;
    int reted_at = i;
    s->prog[VEC16 + i++] = OP_RETED;
    s->prog[VEC16 + i++] = unbalanced ? OP_PSHM_ST0 : OP_NOP;  /* slot 1 */
    s->prog[VEC16 + i++] = OP_NOP;                             /* slot 2 */
    int len = i;
    if (do_take(s)) { free(s); return 1; }
    int n = c54x_run(s, unbalanced ? 100 : len);
    int bad;
    if (unbalanced) {
        /* RETED fired (sp proves the pop) but the freeze hit before slot 1:
         * executed excludes the RETED, pc still addresses the RETED itself
         * (the `s->pc += consumed` commit sits at loop bottom, after the
         * halt break; the delayed jump never committed), canary PSHM never
         * ran (sp would be one lower). */
        bad = (n != len - 3) || !c54x_halted() ||
              s->pc != (uint16_t)(VEC16 + reted_at) || s->sp != 0x1FFFu;
        if (bad)
            fprintf(stderr, "%s FAIL: executed=%d (want %d) halted=%d pc=%04x sp=%04x\n",
                    name, n, len - 3, c54x_halted(), (unsigned)s->pc, s->sp);
    } else {
        bad = (n != len) || c54x_halted() || s->sp != 0x2000u || s->pc != FG_PC ||
              (s->st1 & ST1_INTM);
        if (bad)
            fprintf(stderr, "%s FAIL: executed=%d (want %d) halted=%d sp=%04x pc=%04x\n",
                    name, n, len, c54x_halted(), s->sp, (unsigned)s->pc);
    }
    free(s);
    return bad;
}

static int case_fh_freted_balanced(void)
{
    C54xState *s = mk_state();
    int len = frete_isr(s, 0, OP_FRETED);
    s->prog[VEC16 + len++] = OP_NOP;   /* delay slot 1 */
    s->prog[VEC16 + len++] = OP_NOP;   /* delay slot 2 */
    if (do_take(s)) { free(s); return 1; }
    int n = c54x_run(s, len);
    int bad = (n != len) || c54x_halted() || s->sp != 0x2000u || s->pc != FG_PC ||
              (s->st1 & ST1_INTM);
    if (bad)
        fprintf(stderr, "fh_freted_balanced FAIL: executed=%d (want %d) halted=%d sp=%04x pc=%04x\n",
                n, len, c54x_halted(), s->sp, (unsigned)s->pc);
    free(s);
    return bad;
}

/* FRET is a subroutine return (no INTM clear): it must neither trip nor
 * consume the outstanding entry note. Proof: take, FRET-balanced frame, then
 * an imbalanced RETE — the RETE must still trip against the original note. */
static int case_fh_fret_keeps_note(void)
{
    C54xState *s = mk_state();
    /* FRET pops XPC(top) then PC(deep): push PC-word first, XPC-word second. */
    uint16_t cont = VEC16 + 8;
    s->st0 = cont;   /* PSHM ST0 plants the continuation PC */
    s->prog[VEC16 + 0] = OP_PSHM_ST0;   /* deep: PC word = cont */
    s->prog[VEC16 + 1] = OP_PSHM_ST1;   /* top: XPC word (st1&3 value ok) */
    s->prog[VEC16 + 2] = OP_FRET;       /* pops 2, sp back to post-take, silent */
    s->prog[cont + 0] = OP_PSHM_ST0;    /* extra push, never popped */
    s->prog[cont + 1] = OP_RETE;        /* pops it -> must trip vs entry note */
    if (do_take(s)) { free(s); return 1; }
    /* Phase 1: the FRET retires silent — and must NOT clear INTM (the take
     * set it; only an ISR exit clears it). */
    int n1 = c54x_run(s, 3);
    int bad = (n1 != 3) || c54x_halted() || s->pc != cont || s->sp != 0x1FFFu ||
              !(s->st1 & ST1_INTM);
    if (bad) {
        fprintf(stderr, "fh_fret_keeps_note FAIL phase1: executed=%d halted=%d pc=%04x sp=%04x st1=%04x\n",
                n1, c54x_halted(), (unsigned)s->pc, s->sp, s->st1);
        free(s);
        return 1;
    }
    /* Phase 2: the entry note survived the FRET — the imbalanced RETE trips. */
    int n2 = c54x_run(s, 100);
    bad = (n2 != 1) || !c54x_halted();
    if (bad)
        fprintf(stderr, "fh_fret_keeps_note FAIL phase2: executed=%d (want 1) halted=%d\n",
                n2, c54x_halted());
    free(s);
    return bad;
}

static int case_sp_trip(void)
{
    C54xState *s = mk_state();
    /* OVLY=1 + DARAM plant: with OVLY=0, program [0x80, ovly_end) is the
     * off-chip bus (open-bus model), so in-window code must execute via the
     * DARAM overlay — the old prog[]-plant/OVLY=0 combo executed shadow
     * fiction, not silicon behavior. The SPHALT assertion below is unchanged. */
    s->pmst = (uint16_t)(s->pmst | PMST_OVLY);
    s->pc = 0x1000u;
    s->data[0x1000u] = OP_PSHM_ST0;   /* sp 0x2000 -> 0x1FFF: inside, silent */
    s->data[0x1001u] = OP_PSHM_ST1;   /* sp 0x1FFF -> 0x1FFE: outside, trips */
    s->data[0x1002u] = OP_PSHM_ST0;   /* must never execute */
    int n = c54x_run(s, 10);
    /* Guilty (2nd) PSHM retired (sp proves it); pc still addresses it (the
     * pc advance commits at loop bottom, after the halt break) and the 3rd
     * PSHM never ran (sp would be 0x1FFD). */
    int bad = (n != 1) || !c54x_halted() || s->sp != 0x1FFEu || s->pc != 0x1001u;
    if (bad)
        fprintf(stderr, "sp_trip FAIL: executed=%d (want 1) halted=%d sp=%04x pc=%04x\n",
                n, c54x_halted(), s->sp, (unsigned)s->pc);
    free(s);
    return bad;
}

static int case_sp_silent(void)
{
    C54xState *s = mk_state();
    int len = balanced_isr(s);
    if (do_take(s)) { free(s); return 1; }
    int n = c54x_run(s, len);
    int bad = (n != len) || c54x_halted() || s->sp != 0x2000u;
    if (bad)
        fprintf(stderr, "sp_silent FAIL: executed=%d halted=%d sp=%04x\n",
                n, c54x_halted(), s->sp);
    free(s);
    return bad;
}

/* Unbalanced ISR, knobs expected OFF: must run to budget with no halt. */
static int case_expect_silent(const char *name)
{
    C54xState *s = mk_state();
    int len = unbalanced_isr(s);
    if (do_take(s)) { free(s); return 1; }
    int n = c54x_run(s, len);
    int bad = (n != len) || c54x_halted();
    if (bad)
        fprintf(stderr, "%s FAIL: executed=%d halted=%d (want %d/0)\n",
                name, n, c54x_halted(), len);
    free(s);
    return bad;
}

/* --- parent: fork+exec each case with its knob environment --- */

struct case_def {
    const char *name;
    const char *framehalt;   /* NULL = unset, "" = empty */
    const char *sphalt;
    const char *runaway;
};

static const struct case_def kCases[] = {
    { "fh_trip",            "1",              NULL,           NULL },
    { "fh_balanced",        "1",              NULL,           NULL },
    { "fh_low_pc_balanced", "1",              NULL,           NULL },
    { "fh_frete_trip",      "1",              NULL,           NULL },
    { "fh_frete_balanced",  "1",              NULL,           NULL },
    { "fh_reted_trip",      "1",              NULL,           NULL },
    { "fh_reted_balanced",  "1",              NULL,           NULL },
    { "fh_freted_balanced", "1",              NULL,           NULL },
    { "fh_fret_keeps_note", "1",              NULL,           NULL },
    { "sp_trip",            NULL,             "0x1fff,0x2000", NULL },
    { "sp_silent",          NULL,             "0x1ffd,0x2000", NULL },
    { "runaway_only",       NULL,             NULL,           "1"  },
    { "unset_silent",       NULL,             NULL,           NULL },
    { "empty_silent",       "",               "",             NULL },
    { "malformed1",         "0",              "nope",         NULL },
    { "malformed2",         NULL,             "0x400,0x200",  NULL },
};

static int run_case_child(const char *name)
{
    if (!strcmp(name, "fh_trip")) return case_fh_trip();
    if (!strcmp(name, "fh_balanced")) return case_fh_balanced();
    if (!strcmp(name, "fh_low_pc_balanced")) return case_fh_low_pc_balanced();
    if (!strcmp(name, "fh_frete_trip")) return case_fh_frete_trip();
    if (!strcmp(name, "fh_frete_balanced")) return case_fh_frete_balanced();
    if (!strcmp(name, "fh_reted_trip")) return case_fh_reted(1);
    if (!strcmp(name, "fh_reted_balanced")) return case_fh_reted(0);
    if (!strcmp(name, "fh_freted_balanced")) return case_fh_freted_balanced();
    if (!strcmp(name, "fh_fret_keeps_note")) return case_fh_fret_keeps_note();
    if (!strcmp(name, "sp_trip")) return case_sp_trip();
    if (!strcmp(name, "sp_silent")) return case_sp_silent();
    /* runaway_only + all silent variants share the unbalanced-ISR body;
     * runaway_only additionally preserves legacy printf-only (no halt). */
    return case_expect_silent(name);
}

static void set_or_unset(const char *key, const char *val)
{
    if (!val)
        unsetenv(key);
    else
        setenv(key, val, 1);
}

int main(int argc, char **argv)
{
    if (argc == 2)
        return run_case_child(argv[1]) ? 1 : 0;
    if (argc != 1) {
        fprintf(stderr, "usage: %s [case]\n", argv[0]);
        return 2;
    }
    int fails = 0;
    for (size_t i = 0; i < sizeof kCases / sizeof kCases[0]; i++) {
        pid_t pid = fork();
        if (pid < 0) { perror("fork"); return 2; }
        if (pid == 0) {
            set_or_unset("DSP54_FRAMEHALT", kCases[i].framehalt);
            set_or_unset("DSP54_SPHALT", kCases[i].sphalt);
            set_or_unset("DSP54_RUNAWAY", kCases[i].runaway);
            char *child_argv[] = { argv[0], (char *)kCases[i].name, NULL };
            execv(argv[0], child_argv);
            perror("execv");
            _exit(2);
        }
        int st = 0;
        if (waitpid(pid, &st, 0) < 0) { perror("waitpid"); return 2; }
        int ok = WIFEXITED(st) && WEXITSTATUS(st) == 0;
        printf("%s: %s\n", kCases[i].name, ok ? "PASS" : "FAIL");
        fails += !ok;
    }
    printf("framehalt: %d/%d cases passed\n",
           (int)(sizeof kCases / sizeof kCases[0]) - fails,
           (int)(sizeof kCases / sizeof kCases[0]));
    return fails ? 1 : 0;
}
