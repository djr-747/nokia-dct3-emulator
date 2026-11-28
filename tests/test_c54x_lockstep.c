/* C54x dispatch lockstep oracle (JIT program gate).
 *
 * Two C54xState instances are seeded identically, stepped one
 * retired instruction at a time through the public c54x_run(s,1)
 * boundary, and compared after every step: full architectural
 * state (pointer fields normalized) plus the ordered edge /
 * data-write / core-interrupt event record.  Today both arms run
 * the interpreter, which proves the comparator; when a candidate
 * engine (JIT) is selected for one arm, the same fixtures become
 * its equivalence gate.  Idle fast-forward is disabled so run(s,1)
 * retires exactly one instruction on non-idle fixtures.
 *
 * Sensitivity is proven in-process: LOCKSTEP_SELFTEST=1 flips one
 * register in arm B mid-run and the harness must report it.
 */
#include "calypso_c54x.h"
#include "calypso_c54x_jit.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAX_EVENTS 65536u

typedef struct {
    uint8_t kind; /* 1=edge 2=data_write 3=core_int */
    uint16_t addr;
    uint16_t value;
    uint16_t aux;
} Ev;

static C54xState ga, gb;
static uint16_t api_a[0x2000], api_b[0x2000];
static Ev ev_a[MAX_EVENTS], ev_b[MAX_EVENTS];
static unsigned nev_a, nev_b;
static int ev_overflow;

static void record(Ev *evs, unsigned *n, int kind, uint16_t addr,
                   uint16_t value, uint16_t aux)
{
    if (*n >= MAX_EVENTS) {
        ev_overflow = 1;
        return;
    }
    evs[*n].kind = (uint8_t)kind;
    evs[*n].addr = addr;
    evs[*n].value = value;
    evs[*n].aux = aux;
    ++*n;
}

static void on_edge(void *opaque, int space, int access,
                    uint32_t addr, uint16_t value)
{
    int arm = (int)(uintptr_t)opaque;
    record(arm ? ev_b : ev_a, arm ? &nev_b : &nev_a, 1, (uint16_t)addr,
           value, (uint16_t)(space * 4 + access));
}

static void on_write(void *opaque, uint16_t addr, uint16_t old_value,
                     uint16_t new_value)
{
    int arm = (int)(uintptr_t)opaque;
    (void)old_value;
    record(arm ? ev_b : ev_a, arm ? &nev_b : &nev_a, 2, addr, new_value, 0);
}

static void on_core_int(void *opaque, int vec)
{
    int arm = (int)(uintptr_t)opaque;
    record(arm ? ev_b : ev_a, arm ? &nev_b : &nev_a, 3, (uint16_t)vec, 0, 0);
}

static void install_hooks(C54xState *s, int arm)
{
    c54x_set_edge_hook(s, on_edge, (void *)(uintptr_t)arm);
    c54x_set_data_write_cb(s, on_write, (void *)(uintptr_t)arm);
    c54x_set_core_int_hook(s, on_core_int, (void *)(uintptr_t)arm);
}

/* ---- fixtures ---------------------------------------------------- */

static void seed_common(C54xState *s, uint16_t *api)
{
    memset(s, 0, sizeof *s);
    memset(api, 0, 0x2000 * sizeof *api);
    s->api_ram = api;
    s->blob_loaded = true;
    s->running = true;
    s->sp = 0x2000;
    s->bk = 64;
}

static void fx_mac_rpt(C54xState *s, uint16_t *api)
{
    seed_common(s, api);
    /* The FIR head word from the hot ROM block at 0x8E36, then NOPs. */
    s->prog[0x1000] = 0xB089; /* mac *ar2+,*ar3+,a */
    s->prog[0x1001] = 0xB0CD; /* mac *ar2+0%,*ar3+0%,a */
    s->prog[0x1002] = 0xA489; /* mpy *ar2+,*ar3+,a */
    s->prog[0x1003] = 0xF495; /* nop */
    s->pc = 0x1000;
    s->ar[2] = 0x0300;
    s->ar[3] = 0x0400;
    for (int i = 0; i < 64; i++) {
        s->data[0x0300 + i] = (uint16_t)(i * 3 + 1);
        s->data[0x0400 + i] = (uint16_t)(100 - i);
    }
    (void)api;
}

static void fx_dual_block(C54xState *s, uint16_t *api)
{
    /* The 0x9015 hot block from the ROM6 codec, verbatim. */
    static const uint16_t block[] = {
        0x5d92, 0x5285, 0x5995, 0x8e93, 0x8f94, 0x8096, 0x818e,
        0xf486, 0x4581, 0xf486, 0x8291, 0x1096, 0x118e, 0xf486,
        0x1181, 0xf486, 0x8089, 0x5dd2
    };
    seed_common(s, api);
    memcpy(&s->prog[0x1200], block, sizeof block);
    s->prog[0x1200 + sizeof block / sizeof block[0]] = 0xF495; /* nop */
    s->pc = 0x1200;
    s->ar[1] = 0x0500; s->ar[2] = 0x0600; s->ar[3] = 0x0700;
    s->ar[4] = 0x0800; s->ar[5] = 0x0900; s->ar[6] = 0x0A00;
    s->a = 0x12345;
    s->b = -0x23456;
    for (int i = 0; i < 256; i++)
        s->data[0x0500 + i] = (uint16_t)(i * 7 - 300);
    (void)api;
}

static void fx_rptb(C54xState *s, uint16_t *api)
{
    seed_common(s, api);
    /* stm #9,brc ; rptb end,#.. ; add *ar2+,a ; end: nop
     * Encodings planted from ROM forms; any decode behaviour is
     * comparable as long as both arms agree per step. */
    s->prog[0x1400] = 0x771D; /* stm (2-word) */
    s->prog[0x1401] = 0x0009;
    s->prog[0x1402] = 0xF7BD; /* rptbd (2-word) */
    s->prog[0x1403] = 0x1407;
    s->prog[0x1404] = 0xF495; /* nop (delay) */
    s->prog[0x1405] = 0xF495;
    s->prog[0x1406] = 0xA089; /* add *ar2+,a family */
    s->prog[0x1407] = 0xF495;
    s->pc = 0x1400;
    s->ar[2] = 0x0B00;
    for (int i = 0; i < 32; i++)
        s->data[0x0B00 + i] = (uint16_t)(i + 5);
    (void)api;
}

static void fx_ovly_selfmod(C54xState *s, uint16_t *api)
{
    seed_common(s, api);
    s->pmst = 0xFFA8; /* OVLY=1 as at reset */
    s->ovly_end = 0x2000;
    /* Program lives in the OVLY window: with OVLY=1, fetch at
     * 0x0900 reads api_ram[0x100], not prog[].  Plant the words
     * there; a store into the window rewrites a later word. */
    s->pc = 0x0900;
    api[0x0900 - 0x800] = 0x8A90;
    api[0x0901 - 0x800] = 0x0903;
    api[0x0902 - 0x800] = 0xF495;
    api[0x0903 - 0x800] = 0xF495;
    api[0x0904 - 0x800] = 0xF495;
    s->a = 0xF495; /* nop word stored over 0x0903 */
    (void)api;
}

static void fx_timer_irq(C54xState *s, uint16_t *api)
{
    seed_common(s, api);
    s->pc = 0x1600;
    for (int i = 0; i < 32; i++)
        s->prog[0x1600 + i] = 0xF495; /* nop sled */
    s->prog[0x1600 + 40] = 0xF495;
    s->timer_enabled = 1;
    s->data[TIM_ADDR] = 2;
    s->data[PRD_ADDR] = 3;
    s->data[TCR_ADDR] = 0;    /* TDDR=0, TSS=0: expiry every ~4 ticks */
    s->imr = 0x0008;          /* TINT mask bit (vec 19 family) */
    s->st1 &= (uint16_t)~(1u << 11); /* INTM=0 */
    (void)api;
}

typedef void (*Fx)(C54xState *, uint16_t *);
static void fx_maxmin(C54xState *s, uint16_t *api)
{
    /* MAX then MIN over distinct accumulator pairs, both D values. */
    seed_common(s, api);
    s->prog[0x1700] = 0xF486; /* max a */
    s->prog[0x1701] = 0xF587; /* min b */
    s->prog[0x1702] = 0xF487; /* min a */
    s->prog[0x1703] = 0xF586; /* max b */
    s->prog[0x1704] = 0xF495;
    s->pc = 0x1700;
    s->a = 0x10000;
    s->b = -0x20000;
    (void)api;
}

static const struct { const char *name; Fx fn; int steps; } FX[] = {
    { "mac_rpt", fx_mac_rpt, 300 },
    { "dual_block_9015", fx_dual_block, 300 },
    { "rptb", fx_rptb, 300 },
    { "ovly_selfmod", fx_ovly_selfmod, 120 },
    { "timer_irq", fx_timer_irq, 400 },
    { "maxmin", fx_maxmin, 120 },
};

/* ---- comparison --------------------------------------------------- */

static int states_equal(const C54xState *a, const C54xState *b,
                        const char *fx, int step)
{
    C54xState ca = *a, cb = *b;
    /* Normalize pointer-typed fields before the raw compare. */
    ca.api_ram = cb.api_ram = NULL;
    ca.api_write_cb = cb.api_write_cb = NULL;
    ca.api_write_cb_opaque = cb.api_write_cb_opaque = NULL;
    ca.data_write_cb = cb.data_write_cb = NULL;
    ca.data_write_cb_opaque = cb.data_write_cb_opaque = NULL;
    ca.data_write_interest = cb.data_write_interest = NULL;
    ca.edge_hook = cb.edge_hook = NULL;
    ca.edge_opaque = cb.edge_opaque = NULL;
    ca.core_int_hook = cb.core_int_hook = NULL;
    ca.core_int_opaque = cb.core_int_opaque = NULL;
    ca.irq_contract_fault_hook = cb.irq_contract_fault_hook = NULL;
    ca.irq_contract_fault_opaque = cb.irq_contract_fault_opaque = NULL;
    if (memcmp(&ca, &cb, sizeof ca) != 0) {
        /* Find the first differing word for the report. */
        const uint16_t *wa = (const uint16_t *)&ca;
        const uint16_t *wb = (const uint16_t *)&cb;
        for (size_t i = 0; i < sizeof ca / 2; i++)
            if (wa[i] != wb[i]) {
                fprintf(stderr,
                        "lockstep %s step %d: state word %zu %04x != %04x\n",
                        fx, step, i, wa[i], wb[i]);
                break;
            }
        return 0;
    }
    if (memcmp(api_a, api_b, sizeof api_a) != 0) {
        fprintf(stderr, "lockstep %s step %d: api_ram differs\n", fx, step);
        return 0;
    }
    if (nev_a != nev_b ||
        memcmp(ev_a, ev_b, nev_a * sizeof ev_a[0]) != 0) {
        fprintf(stderr, "lockstep %s step %d: event record differs (%u vs %u)\n",
                fx, step, nev_a, nev_b);
        return 0;
    }
    return 1;
}

/* Slice 1d gate contract: a pristine process must pass; an armed halt
 * tripwire must fail.  Hermetic via save/restore of the non-static
 * g_halt_pc. */
static int test_jit_quiet_gate_pristine(void)
{
#ifdef DSP54_TEST_HOOKS
    /* This binary builds with the diagnostic probe regions compiled in,
     * so the gate must fail closed here regardless of knob state. */
    if (c54x_jit_quiet_allowed()) {
        fprintf(stderr, "jit gate: FAIL test-hooks build not fail-closed\n");
        return 1;
    }
    printf("jit quiet gate: test-hooks build fails closed\n");
    return 0;
#else
    extern uint32_t g_halt_pc;
    uint32_t saved = g_halt_pc;
    if (!c54x_jit_quiet_allowed()) {
        fprintf(stderr, "jit gate: FAIL pristine process not quiet\n");
        return 1;
    }
    g_halt_pc = 0x1234u;
    if (c54x_jit_quiet_allowed()) {
        fprintf(stderr, "jit gate: FAIL armed halt_pc still quiet\n");
        g_halt_pc = saved;
        return 1;
    }
    g_halt_pc = saved;
    if (!c54x_jit_quiet_allowed()) {
        fprintf(stderr, "jit gate: FAIL restored halt_pc not quiet\n");
        return 1;
    }
    printf("jit quiet gate: pristine/halt_pc contract holds\n");
    return 0;
#endif
}

/* Runs LAST in main: DSP54_FRAMEHALT arming latches process-wide
 * (resolver cache plus pcring/latch side effects), so no quiet
 * expectation may follow it in this process. */
static int test_jit_quiet_gate_framehalt(void)
{
#ifdef DSP54_TEST_HOOKS
    /* Already proven fail-closed by the pristine check; nothing latching
     * left to prove in this build. */
    return 0;
#else
    setenv("DSP54_FRAMEHALT", "1", 1);
    if (c54x_jit_quiet_allowed()) {
        fprintf(stderr, "jit gate: FAIL framehalt env still quiet\n");
        return 1;
    }
    unsetenv("DSP54_FRAMEHALT");
    printf("jit quiet gate: framehalt env arms (latching, runs last)\n");
    return 0;
#endif
}

int main(void)
{
    int selftest = getenv("LOCKSTEP_SELFTEST") != NULL;
    setenv("CALYPSO_DSP_IDLE_FF", "0", 1);
    if (test_jit_quiet_gate_pristine())
        return 1;
    for (size_t f = 0; f < sizeof FX / sizeof FX[0]; f++) {
        FX[f].fn(&ga, api_a);
        memcpy(&gb, &ga, sizeof gb);
        memcpy(api_b, api_a, sizeof api_a);
        gb.api_ram = api_b;
        install_hooks(&ga, 0);
        install_hooks(&gb, 1);
        nev_a = nev_b = 0;
        ev_overflow = 0;
        int detected = 0;
        for (int step = 0; step < FX[f].steps; step++) {
            int ra = c54x_run(&ga, 1);
            int rb = c54x_run(&gb, 1);
            if (selftest && step == 50)
                gb.ar[0] ^= 0x0040; /* injected divergence */
            if (ra != rb || !states_equal(&ga, &gb, FX[f].name, step)) {
                if (selftest) {
                    detected = 1;
                    break;
                }
                fprintf(stderr, "lockstep %s: FAIL at step %d (ret %d vs %d)\n",
                        FX[f].name, step, ra, rb);
                return 1;
            }
        }
        if (selftest) {
            if (!detected) {
                fprintf(stderr, "lockstep sensitivity: injected fault NOT detected in %s\n",
                        FX[f].name);
                return 1;
            }
            printf("lockstep %s: sensitivity detected (overflow=%d)\n",
                   FX[f].name, ev_overflow);
        } else {
            printf("lockstep %s: %d steps identical (events=%u, overflow=%d)\n",
                   FX[f].name, FX[f].steps, nev_a, ev_overflow);
        }
    }
    if (test_jit_quiet_gate_framehalt())
        return 1;
    printf("c54x lockstep: PASS\n");
    return 0;
}
