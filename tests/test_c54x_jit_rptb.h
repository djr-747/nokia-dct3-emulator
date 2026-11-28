/* Record execution must observe repeat controls written by its own body. */
static void test_record_braf_arm(void)
{
    seed(&ga, api_a);
    seed(&gb, api_b);
    ga.prog[0x1000] = gb.prog[0x1000] = 0x8096; /* STL A,*AR6+ */
    ga.ar[6] = gb.ar[6] = MMR_ST1;
    ga.a = gb.a = ST1_BRAF | ST1_INTM;
    ga.st1 = gb.st1 = ST1_INTM;
    ga.rsa = gb.rsa = ga.rea = gb.rea = 0x1000;
    ga.brc = gb.brc = 1;
    CHECK("BRAF arm interpreter budget", c54x_run(&ga, 1) == 1);
    {
        int ex = 0;
        CHECK("BRAF arm executes a record",
              c54x_jit_try_block(&gb, &ex, 1, 0) == 1 && ex == 1);
    }
    CHECK("BRAF arm rewinds and decrements",
          ga.pc == 0x1000 && ga.brc == 0 && ga.rptb_active);
    states_equal_here("in-block BRAF arm");
}

static void test_record_nested_xc(void)
{
    seed(&ga, api_a);
    seed(&gb, api_b);
    ga.st0 = gb.st0 = ST0_TC;
    ga.prog[0x1000] = gb.prog[0x1000] = 0xFD30; /* XC1 true */
    ga.prog[0x1001] = gb.prog[0x1001] = 0xFF30; /* XC2 true */
    CHECK("nested XC interpreter budget", c54x_run(&ga, 2) == 2);
    int ex = 0;
    while (ex < 2) {
        int before = ex;
        int st = c54x_jit_try_block(&gb, &ex, 2, 0);
        if (st == 0 && ex == before)
            (void)c54x_jit_try_block(&gb, &ex, 2, 0);
        CHECK("nested XC executes records", ex > before);
        if (ex <= before) break;
    }
    CHECK("nested XC retires the updated guard",
          ga.pc == 0x1002 && ga.xc_guard == 1);
    states_equal_here("nested XC post-handler guard");
}

typedef struct JitRptbTrace {
    C54xState *state;
    unsigned count;
    unsigned smc_program;
    uint64_t bus_fetches;
    struct {
        uint32_t kind, argument, insn, pc;
        uint16_t old_value, value;
    } events[128];
} JitRptbTrace;

static JitRptbTrace rptb_trace_a, rptb_trace_b;

static void rptb_note(JitRptbTrace *t, unsigned kind, unsigned argument,
                       uint16_t old_value, uint16_t value)
{
    unsigned n = t->count++;
    CHECK("repeat trace bounded", n < 128u);
    if (n >= 128u) return;
    t->events[n].kind = kind;
    t->events[n].argument = argument;
    t->events[n].insn = t->state->insn_count;
    t->events[n].pc = t->state->pc;
    t->events[n].old_value = old_value;
    t->events[n].value = value;
}

static void rptb_write(void *opaque, uint16_t addr,
                        uint16_t old_value, uint16_t value)
{
    rptb_note(opaque, 1u, addr, old_value, value);
    JitRptbTrace *trace = opaque;
    if (trace->smc_program && addr == 0x3200)
        trace->state->prog[0x9001] = 0xF495;
}

static void rptb_interrupt(void *opaque, int vector)
{
    JitRptbTrace *t = opaque;
    rptb_note(t, 2u, (unsigned)vector, t->state->data[TIM_ADDR],
                t->state->timer_psc);
}

#include "test_c54x_jit_prom.h"

static void seed_rptb(C54xState *s, uint16_t *api, unsigned kind,
                       unsigned brc, unsigned irq, JitRptbTrace *trace)
{
    seed(s, api);
    memset(trace, 0, sizeof *trace);
    trace->state = s;
    s->data_write_cb = rptb_write;
    s->data_write_cb_opaque = trace;
    s->core_int_hook = rptb_interrupt;
    s->core_int_opaque = trace;
    for (unsigned pc = 0; pc < 0x80; ++pc) s->prog[pc] = 0xF495;
    for (unsigned pc = 0x1000; pc < 0x1040; ++pc) s->prog[pc] = 0xF495;
    s->no_xpc = true;
    s->sp = 0x3000;
    s->st1 = ST1_INTM | ST1_BRAF;
    s->rptb_active = true;
    s->rsa = 0x1000;
    s->rea = 0x1002;
    s->brc = (uint16_t)brc;
    s->a = 17;
    s->b = -4;
    s->ar[5] = 0x3100;
    s->ar[6] = 0x3200;
    s->data[0x3100] = 3;
    s->data[0x3101] = 0x8000;
    switch (kind) {
    case 0: /* Ordinary body, with externally observable stores. */
        s->prog[0x1000] = 0x1085;
        s->prog[0x1001] = 0xF486;
        s->prog[0x1002] = 0x8096;
        break;
    case 1: case 2: /* REA on the second or first word of a long LD. */
        s->prog[0x1000] = 0x10E0;
        s->prog[0x1001] = 0x3100;
        s->rea = kind == 1 ? 0x1001 : 0x1000;
        break;
    case 3: case 4: case 5: case 6: /* Taken/untaken BC, outside/fallout. */
        s->prog[0x1000] = 0xF830;
        s->prog[0x1001] = kind < 5 ? 0x1008 : 0x1002;
        s->rea = 0x1001;
        if (kind & 1u) s->st0 |= ST0_TC;
        break;
    case 7: /* Sequential code above REA must not retire a repeat. */
        s->pc = 0x1005;
        break;
    case 8: /* Preserve the interpreter's malformed/wrapped rule. */
        s->rsa = 0x1004;
        s->rea = 0x1000;
        break;
    case 9: /* Sixteen-bit PC wrap at REA. */
        s->pc = s->rsa = 0xFFFE;
        s->rea = 0xFFFF;
        s->prog[0xFFFE] = s->prog[0xFFFF] = 0xF495;
        break;
    case 10: case 11: case 12: case 13: case 14:
        s->prog[0x1000] = 0x8086; /* STL A,*AR6, no post-modification. */
        s->ar[6] = kind == 10 || kind == 14 ? MMR_ST1 :
                     kind == 11 ? MMR_BRC : kind == 12 ? MMR_REA : MMR_RSA;
        s->a = kind == 10 ? ST1_INTM : kind == 11 ? 1 :
                 kind == 14 ? ST1_INTM | ST1_BRAF : 0x1001;
        if (kind == 14) {
            s->rptb_active = false;
            s->st1 &= ~ST1_BRAF;
        }
        break;
    case 15: /* A repeated store replaces a following executable word. */
        s->pmst = PMST_OVLY;
        s->prog[0x1000] = 0x8096;
        s->prog[0x1001] = 0xF486;
        s->ar[6] = 0x1001;
        s->a = 0xF495;
        for (unsigned pc = 0x1000; pc < 0x1040; ++pc)
            api[pc - C54X_API_BASE] = s->prog[pc];
        break;
    case 16: /* The controlled XC1 replaces its guard with XC2. */
        s->st0 |= ST0_TC;
        s->prog[0x1000] = 0xFD30;
        s->prog[0x1001] = 0xFF30;
        break;
    }
    if (kind >= 17) seed_jit_prom(s, kind, trace);
    if (irq) {
        s->imr = 1u << 3;
        if (irq >= 2) s->st1 &= ~ST1_INTM;
        if (irq == 3) s->ifr = 1u << 3;
        else {
            s->timer_enabled = true;
            s->data[TCR_ADDR] = 0;
            s->data[TIM_ADDR] = 1;
            s->data[PRD_ADDR] = 3;
        }
    }
}

static void rptb_clear_bindings(C54xState *s, JitRptbTrace *t)
{
    /* Host fixture bindings differ across exec; all architectural bytes and
     * the complete ordered write/interrupt trace are still compared. */
    s->api_ram = NULL;
    s->data_write_cb = NULL;
    s->data_write_cb_opaque = NULL;
    s->core_int_hook = NULL;
    s->core_int_opaque = NULL;
    t->state = NULL;
}

static int rptb_live_child(char **argv)
{
    FILE *out = fdopen(atoi(argv[2]), "wb");
    unsigned kind = (unsigned)atoi(argv[3]), brc = (unsigned)atoi(argv[4]);
    unsigned budget = (unsigned)atoi(argv[5]), irq = (unsigned)atoi(argv[6]);
    if (!out) return 2;
    seed_rptb(&gb, api_b, kind, brc, irq, &rptb_trace_b);
    uint64_t bus_before = c54x_ovly0_bus_count();
    if (c54x_run(&gb, (int)budget) != (int)budget) return 3;
    rptb_trace_b.bus_fetches = c54x_ovly0_bus_count() - bus_before;
    rptb_clear_bindings(&gb, &rptb_trace_b);
    if (fwrite(&gb, sizeof gb, 1, out) != 1 ||
        fwrite(api_b, sizeof api_b, 1, out) != 1 ||
        fwrite(&rptb_trace_b, sizeof rptb_trace_b, 1, out) != 1 || fclose(out))
        return 4;
    return 0;
}

static const char *rptb_jit_mode = "1";

static void test_live_rptb(const char *self, unsigned kind, unsigned brc,
                            unsigned budget, unsigned irq)
{
    int fd[2], status = -1, before = fails;
    char fd_arg[24], k[24], b[24], n[24], q[24], tag[96];
    seed_rptb(&ga, api_a, kind, brc, irq, &rptb_trace_a);
    uint64_t bus_before = c54x_ovly0_bus_count();
    CHECK("repeat interpreter budget", c54x_run(&ga, (int)budget) == (int)budget);
    rptb_trace_a.bus_fetches = c54x_ovly0_bus_count() - bus_before;
    rptb_clear_bindings(&ga, &rptb_trace_a);
    if (pipe(fd) != 0) { CHECK("repeat pipe", 0); return; }
    snprintf(fd_arg, sizeof fd_arg, "%d", fd[1]);
    snprintf(k, sizeof k, "%u", kind); snprintf(b, sizeof b, "%u", brc);
    snprintf(n, sizeof n, "%u", budget); snprintf(q, sizeof q, "%u", irq);
    alarm(10);
    pid_t child = fork();
    if (child == 0) {
        close(fd[0]);
        setenv("DSP54_JIT", rptb_jit_mode, 1);
        execl(self, self, "--live-rptb-child", fd_arg, k, b, n, q, (char *)NULL);
        _exit(127);
    }
    close(fd[1]);
    if (child < 0) { close(fd[0]); alarm(0); CHECK("repeat fork", 0); return; }
    FILE *stream = fdopen(fd[0], "rb");
    if (stream) {
        CHECK("repeat child core", fread(&gb, sizeof gb, 1, stream) == 1);
        CHECK("repeat child API", fread(api_b, sizeof api_b, 1, stream) == 1);
        CHECK("repeat child effects",
              fread(&rptb_trace_b, sizeof rptb_trace_b, 1, stream) == 1);
        fclose(stream);
    } else { close(fd[0]); CHECK("repeat stream", 0); }
    CHECK("repeat child joined", waitpid(child, &status, 0) == child);
    CHECK("repeat child success", WIFEXITED(status) && WEXITSTATUS(status) == 0);
    alarm(0);
    snprintf(tag, sizeof tag, "RPTB kind=%u brc=%u budget=%u irq=%u", kind, brc, budget, irq);
    states_equal_here(tag);
    CHECK("repeat ordered writes/interrupts",
          memcmp(&rptb_trace_a, &rptb_trace_b, sizeof rptb_trace_a) == 0);
    if (fails != before) printf("FAIL fixture %s\n", tag);
}

static void test_rptb_records(const char *self)
{
    const unsigned counts[] = {0u, 1u, 3u, 65535u};
    const unsigned budgets[] = {1u, 2u, 5u, 9u, 33u};
    seed_rptb(&ga, api_a, 0, 1, 0, &rptb_trace_a);
    seed_rptb(&gb, api_b, 0, 1, 0, &rptb_trace_b);
    CHECK("active RPTB interpreter", c54x_run(&ga, 5) == 5);
    int ex = 0;
    int entry = c54x_jit_try_block(&gb, &ex, 5, 0);
    /* A prior fixture may occupy this value-validated cache slot. Its
     * first zero-retirement miss invalidates it; the retry must execute. */
    if (entry == 0 && ex == 0)
        entry = c54x_jit_try_block(&gb, &ex, 5, 0);
    CHECK("active RPTB enters records", entry == 1 && ex > 0);
    while (ex < 5) {
        int previous = ex;
        (void)c54x_jit_try_block(&gb, &ex, 5, 0);
        CHECK("active RPTB progresses", ex > previous);
        if (ex <= previous) break;
    }
    rptb_clear_bindings(&ga, &rptb_trace_a);
    rptb_clear_bindings(&gb, &rptb_trace_b);
    states_equal_here("active RPTB direct records");
    CHECK("active RPTB direct effects",
          memcmp(&rptb_trace_a, &rptb_trace_b, sizeof rptb_trace_a) == 0);
    for (unsigned mode = 1; mode <= 2; ++mode) {
    rptb_jit_mode = mode == 1 ? "1" : "2";
    for (unsigned kind = 0; kind < 24; ++kind)
        for (unsigned c = 0; c < sizeof counts / sizeof counts[0]; ++c)
            for (unsigned n = 0; n < sizeof budgets / sizeof budgets[0]; ++n)
                test_live_rptb(self, kind, counts[c], budgets[n], 0);
    for (unsigned kind = 0; kind < 7; ++kind)
        for (unsigned irq = 1; irq <= 3; ++irq)
            for (unsigned n = 0; n < sizeof budgets / sizeof budgets[0]; ++n)
                test_live_rptb(self, kind, 1, budgets[n], irq);
    for (unsigned irq = 1; irq <= 3; ++irq)
        for (unsigned n = 0; n < sizeof budgets / sizeof budgets[0]; ++n)
            test_live_rptb(self, 16, 1, budgets[n], irq);
    for (unsigned kind = 17; kind < 24; ++kind)
        for (unsigned irq = 1; irq <= 3; ++irq)
            for (unsigned n = 0; n < sizeof budgets / sizeof budgets[0]; ++n)
                test_live_rptb(self, kind, 1, budgets[n], irq);
    }
    puts("RPTB public interpreter/records/native: 1410 state/API/effect cases checked");
}
