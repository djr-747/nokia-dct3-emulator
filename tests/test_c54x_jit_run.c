/* C54x JIT record-loop lockstep (slice 2c).
 *
 * Arm A runs c54x_run (interpreter; DSP54_JIT is unset in this process
 * so the switch stays off).  Arm B drives c54x_jit_try_block directly
 * over the same program.  Both must reach bit-identical state, proving
 * the per-record replication order (fetch/captures, lk reset, handler,
 * delay_xpc, timer tick, trip, pc+=, RPTB, cycles, intm guard, xc-guard,
 * executed, hijack check, yield, running/idle).
 *
 * Fixture program is klass ops only (NOP/MAX/MIN/CASE2 incl. a 2-word
 * indirect-Smem MAC), followed by an unklassified sentinel that must
 * deopt (try_block returns 0) and then execute identically via the
 * interpreter on both arms. */
#include "calypso_c54x.h"
#include "calypso_c54x_jit.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/wait.h>

static int fails;

#define CHECK(name, cond) do { \
    if (!(cond)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, name); \
        fails++; \
    } \
} while (0)

static C54xState ga, gb;
static uint16_t api_a[0x2000], api_b[0x2000];

static void seed(C54xState *s, uint16_t *api)
{
    memset(s, 0, sizeof *s);
    memset(api, 0, 0x2000 * sizeof *api);
    s->api_ram = api;
    s->running = true;
    s->sp = 0x2000;
    s->bk = 64;
    s->pc = 0x1000;
    s->prog[0x1000] = 0xF495; /* NOP */
    s->prog[0x1001] = 0xF495; /* NOP */
    s->prog[0x1002] = 0xF586; /* MAX (bit-8 set: real MAX, not the F486 NOP) */
    s->prog[0x1003] = 0xF587; /* MIN */
    s->prog[0x1004] = 0x1085; /* CASE1 LD indirect *AR5, 1 word */
    s->prog[0x1005] = 0x20E0; /* CASE2 indirect MOD C, 2 words */
    s->prog[0x1006] = 0x0040; /* lk: data[0x40] (zeroed, benign) */
    s->prog[0x1007] = 0x8096; /* CASE89 ST A,Smem *AR6+ (Xmem/Smem 1w) */
    s->prog[0x1008] = 0x5085; /* CASE5 DADD indirect *AR5, 1 word */
    s->prog[0x1009] = 0xF486; /* MAX (FEFF mask; below catch-all range) */
    s->prog[0x100A] = 0xF830; /* F8BC BC-not-taken (cond TC==0), 2 words */
    s->prog[0x100B] = 0x1000; /* op2 target (unused, not taken) */
    s->prog[0x100C] = 0xFD30; /* XC1 cond-false: skips 0x100D */
    s->prog[0x100D] = 0xF495; /* skipped NOP (never executes) */
    s->prog[0x100E] = 0xF495; /* NOP after the skip */
    s->prog[0x100F] = 0x0000; /* sentinel: unklassified, must deopt */
}

static int states_equal_here(const char *tag)
{
    C54xState ca = ga, cb = gb;
    ca.api_ram = cb.api_ram = NULL;
    if (memcmp(&ca, &cb, sizeof ca) != 0) {
        const uint16_t *wa = (const uint16_t *)&ca;
        const uint16_t *wb = (const uint16_t *)&cb;
        size_t i;
        for (i = 0; i < sizeof ca / 2; i++)
            if (wa[i] != wb[i]) {
                printf("FAIL jit-run %s: state word %zu %04x != %04x\n",
                       tag, i, wa[i], wb[i]);
                fails++;
                return 0;
            }
    }
    if (memcmp(api_a, api_b, sizeof api_a) != 0) {
        printf("FAIL jit-run %s: api_ram differs\n", tag);
        fails++;
        return 0;
    }
    return 1;
}

#include "test_c54x_jit_rptb.h"

/* A store can replace an instruction after formation, before retirement.
 * Overlay source words and the fetch-context tag must remain live inside a
 * block, including when the replacement changes its instruction length. */
static void seed_in_block_write(C54xState *s, uint16_t *api, unsigned kind)
{
    seed(s, api);
    s->pmst = PMST_OVLY;
    s->prog[0x1000] = 0x8096; /* ST A,*AR6+ */
    s->prog[0x1001] = kind == 3u ? 0x10E0 : kind == 1u ? 0xF586 : 0xF495;
    s->prog[0x1002] = kind == 0u || kind == 3u ? 0x0040 : 0xF495;
    s->prog[0x1003] = 0xF495;
    s->ar[6] = kind == 2u ? MMR_PMST : kind == 3u ? 0x1002 : 0x1001;
    s->a = kind == 3u ? 0x0050 : kind == 0u ? 0x10E0 :
           kind == 1u ? 0xF495 : 0;
    s->b = -1;
    s->data[0x40] = 0x1234;
    s->data[0x50] = 0x5678;
    for (unsigned i = 0x1000; i <= 0x100Fu; ++i)
        api[i - C54X_API_BASE] = s->prog[i];
    if (kind == 2u)
        s->prog[0x1001] = 0xF586; /* PROM exposed by dropping OVLY. */
}

static void test_in_block_write(unsigned kind)
{
    seed_in_block_write(&ga, api_a, kind);
    seed_in_block_write(&gb, api_b, kind);
    CHECK("self-modifying interpreter budget", c54x_run(&ga, 3) == 3);
    for (unsigned attempts = 0; gb.insn_count < 3u && attempts < 16u;
         ++attempts) {
        int ex = (int)gb.insn_count;
        int st = c54x_jit_try_block(&gb, &ex, 3, 0);
        if (st == 0) {
            CHECK("deopt retains retirement count", ex == (int)gb.insn_count);
            CHECK("changed instruction interpreted", c54x_run(&gb, 1) == 1);
        } else {
            CHECK("record path retains retirement count",
                  ex == (int)gb.insn_count);
        }
    }
    CHECK("self-modifying JIT budget", gb.insn_count == 3u);
    states_equal_here(kind == 0u ? "in-block new two-word opcode" :
                      kind == 1u ? "in-block new one-word opcode" :
                      kind == 2u ? "in-block overlay mapping change" :
                                   "in-block immediate change");
}

/* Exercise the actual c54x_run opt-in splice in a fresh process. The
 * direct-helper oracle above cannot catch a wrong outer-loop fallthrough
 * after records have retired: that would reuse its pre-block opcode. */
static void test_live_in_block_write(const char *self, unsigned kind)
{
    int fd[2], status = -1;
    pid_t child;
    FILE *stream;
    char fd_arg[24], kind_arg[24];
    seed_in_block_write(&ga, api_a, kind);
    CHECK("live oracle budget", c54x_run(&ga, 3) == 3);
    if (pipe(fd) != 0) { CHECK("live pipe", 0); return; }
    snprintf(fd_arg, sizeof fd_arg, "%d", fd[1]);
    snprintf(kind_arg, sizeof kind_arg, "%u", kind);
    alarm(10);
    child = fork();
    if (child == 0) {
        close(fd[0]);
        setenv("DSP54_JIT", "1", 1);
        execl(self, self, "--live-smc-child", fd_arg, kind_arg, (char *)NULL);
        _exit(127);
    }
    close(fd[1]);
    if (child < 0) { close(fd[0]); alarm(0); CHECK("live fork", 0); return; }
    stream = fdopen(fd[0], "rb");
    if (stream) {
        CHECK("live core state", fread(&gb, sizeof gb, 1, stream) == 1);
        CHECK("live API state", fread(api_b, sizeof api_b, 1, stream) == 1);
        fclose(stream);
    } else { close(fd[0]); CHECK("live stream", 0); }
    CHECK("live child joined", waitpid(child, &status, 0) == child);
    CHECK("live child success", WIFEXITED(status) && WEXITSTATUS(status) == 0);
    alarm(0);
    states_equal_here("public run in-block write");
}

static unsigned fetch_events;
static void fetch_observer(void *opaque, int space,
                           int access, uint32_t addr, uint16_t value)
{
    (void)opaque; (void)access; (void)addr; (void)value;
    if (space == C54X_EDGE_SPACE_PROG) ++fetch_events;
}

static void install_fetch_observer(void *opaque, uint16_t addr,
                                   uint16_t old_value, uint16_t new_value)
{
    C54xState *s = opaque;
    (void)addr; (void)old_value; (void)new_value;
    s->edge_hook = fetch_observer;
}

static void test_fetch_observer_deopt(void)
{
    int ex = 0, st;
    seed(&gb, api_b);
    gb.edge_hook = fetch_observer;
    fetch_events = 0;
    st = c54x_jit_try_block(&gb, &ex, 3, 0);
    CHECK("fetch observer keeps interpreter path", st == 0);
    CHECK("fetch observer deopt retires nothing", ex == 0 && !gb.insn_count);
    CHECK("fetch observer sees no speculative validation", !fetch_events);
    seed(&ga, api_a);
    seed(&gb, api_b);
    ga.prog[0x1000] = gb.prog[0x1000] = 0x8096;
    ga.prog[0x1001] = gb.prog[0x1001] = 0xF495;
    ga.prog[0x1002] = gb.prog[0x1002] = 0xF495;
    ga.ar[6] = gb.ar[6] = 0x3000;
    ga.data_write_cb = gb.data_write_cb = install_fetch_observer;
    ga.data_write_cb_opaque = &ga;
    gb.data_write_cb_opaque = &gb;
    fetch_events = 0;
    CHECK("observer oracle retires three", c54x_run(&ga, 3) == 3);
    CHECK("observer oracle has two following fetches", fetch_events == 2u);
    fetch_events = 0;
    ex = 0;
    st = c54x_jit_try_block(&gb, &ex, 3, 0);
    CHECK("new observer returns after first record", st == 1 && ex == 1);
    CHECK("new observer sees no speculative fetch", !fetch_events);
    CHECK("observer fallback retires remaining two", c54x_run(&gb, 2) == 2);
    CHECK("observer fallback has two following fetches", fetch_events == 2u);
    ga.edge_hook = gb.edge_hook = NULL;
    ga.data_write_cb = gb.data_write_cb = NULL;
    ga.data_write_cb_opaque = gb.data_write_cb_opaque = NULL;
    states_equal_here("observer installed in block");
}

int main(int argc, char **argv)
{
    if (argc == 7 && !strcmp(argv[1], "--live-rptb-child"))
        return rptb_live_child(argv);
    if (argc == 4 && !strcmp(argv[1], "--live-smc-child")) {
        int rc;
        FILE *out = fdopen(atoi(argv[2]), "wb");
        if (!out) return 2;
        seed_in_block_write(&gb, api_b, (unsigned)atoi(argv[3]));
        rc = c54x_run(&gb, 3);
        gb.api_ram = NULL;
        if (rc != 3 || fwrite(&gb, sizeof gb, 1, out) != 1 ||
            fwrite(api_b, sizeof api_b, 1, out) != 1 || fclose(out)) return 3;
        return 0;
    }
    /* The switch is memoized on first c54x_run: make sure this process
     * tests the interpreter arm purely. */
    unsetenv("DSP54_JIT");
    seed(&ga, api_a);
    seed(&gb, api_b);
    {
        int r = c54x_run(&ga, 12);
        CHECK("interp ran 12", r == 12 && ga.insn_count == 12u);
    }
    {
        /* Drive the JIT helper directly until the klass region is done. */
        int guard = 0;
        while (gb.insn_count < 12u) {
            int ex = (int)gb.insn_count;
            int st;
            if (++guard > 32) {
                printf("FAIL jit-run: block loop did not converge\n");
                fails++;
                break;
            }
            st = c54x_jit_try_block(&gb, &ex, 12, 0);
            if (st == 0) {
                printf("FAIL jit-run: unexpected deopt at pc=0x%04x\n",
                       gb.pc);
                fails++;
                break;
            }
            if (st < 0) {
                printf("FAIL jit-run: unexpected early return at pc=0x%04x\n",
                       gb.pc);
                fails++;
                break;
            }
        }
        CHECK("jit arm retired 12", gb.insn_count == 12u);
    CHECK("jit skipped correctly", gb.pc == 0x100Fu);
    }
    states_equal_here("klass-region");

    /* Sentinel: unklassified op must deopt (return 0, zero records). */
    {
        int ex = (int)gb.insn_count;
        int st = c54x_jit_try_block(&gb, &ex, 13, 0);
        CHECK("sentinel deopts", st == 0 && (int)gb.insn_count == 12);
        CHECK("sentinel pc held", gb.pc == 0x100Fu);
    }

    /* Head gates: single-repeat/delay state must deopt without executing. */
    {
        int ex;
        gb.rpt_active = true;
        gb.rpt_count = 3;
        ex = (int)gb.insn_count;
        CHECK("repeat deopts", c54x_jit_try_block(&gb, &ex, 99, 0) == 0);
        gb.rpt_active = false;
        gb.rpt_count = 0;
        gb.delay_slots = 2;
        CHECK("delay deopts", c54x_jit_try_block(&gb, &ex, 99, 0) == 0);
        gb.delay_slots = 0;
        CHECK("gates held state", gb.insn_count == 12u && gb.pc == 0x100Fu);
    }

    /* Both arms step the sentinel through the interpreter identically
     * (one iteration each: c54x_run counts per call, not cumulative). */
    {
        int ra = c54x_run(&ga, 1);
        int rb = c54x_run(&gb, 1);
        CHECK("sentinel steps match",
              ra == 1 && rb == 1 && ga.insn_count == 13u &&
              gb.insn_count == 13u);
    }
    states_equal_here("sentinel-step");

    /* Refill: modify a covered word, rewind both pcs, run on. A stale
     * cache hit would execute the old MAX where the new NOP is. */
    ga.prog[0x1002] = 0xF495;
    gb.prog[0x1002] = 0xF495;
    ga.pc = 0x1000;
    gb.pc = 0x1000;
    {
        int r = c54x_run(&ga, 12);
        CHECK("interp reran 12", r == 12);
    }
    {
        int guard = 0;
        while (gb.insn_count < 25u) {
            int ex = (int)gb.insn_count;
            int st;
            if (++guard > 32) {
                printf("FAIL jit-run: refill loop did not converge\n");
                fails++;
                break;
            }
            st = c54x_jit_try_block(&gb, &ex, 99, 0);
            if (st == 0) {
                printf("FAIL jit-run: unexpected refill deopt at pc=0x%04x\n",
                       gb.pc);
                fails++;
                break;
            }
            if (st < 0) {
                printf("FAIL jit-run: unexpected refill return at pc=0x%04x\n",
                       gb.pc);
                fails++;
                break;
            }
        }
        CHECK("jit refilled 12", gb.insn_count == 25u);
    }
    states_equal_here("refill");

    /* XC guard arm: with TC set, XC takes the guard path; the following
     * record runs under the guard and the decrement is identical. */
    ga.st0 |= ST0_TC;
    gb.st0 |= ST0_TC;
    ga.pc = 0x100C;
    gb.pc = 0x100C;
    {
        int ra = c54x_run(&ga, 3);
        CHECK("interp guard run", ra == 3 && ga.insn_count == 28u &&
              ga.pc == 0x100Fu);
    }
    {
        int guard = 0;
        while (gb.insn_count < 28u) {
            int ex = (int)gb.insn_count;
            int st = c54x_jit_try_block(&gb, &ex, 99, 0);
            if (st == 0 || st < 0) {
                printf("FAIL jit-run: guard run stopped at pc=0x%04x\n",
                       gb.pc);
                fails++;
                break;
            }
            if (++guard > 32) {
                printf("FAIL jit-run: guard loop did not converge\n");
                fails++;
                break;
            }
        }
        CHECK("jit guard run", gb.insn_count == 28u && gb.pc == 0x100Fu);
    }
    states_equal_here("xc-guard");

    for (unsigned kind = 0; kind < 4u; ++kind) {
        test_in_block_write(kind);
        test_live_in_block_write(argv[0], kind);
    }

    test_fetch_observer_deopt();
    test_record_braf_arm();
    test_record_nested_xc();
    test_rptb_records(argv[0]);

    if (fails)
        printf("c54x jit run: %d FAILURES\n", fails);
    else
        printf("c54x jit run: PASS\n");
    return fails != 0;
}
