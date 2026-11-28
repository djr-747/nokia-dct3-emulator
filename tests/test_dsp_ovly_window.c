// OVLY program-window bound characterization (8210/ROM6 vs ROM4 family).
//
// Pins the per-mask C54x OVLY program-window end: with OVLY=1, program-space
// fetches in [0x80, ovly_end) come from DARAM, at/above ovly_end from prog[]
// (mask ROM). The ROM6 DSP's DARAM ends at 0x2000 (bench: razor edge
// 0x1FFF->0x2000=F074), so the 8210 bound routes [0x2000,0x2800) to prog[];
// every ROM4 model (51xx/61xx/7110/8810/3210) inherits the legacy 0x2800 core
// default, under which [0x2000,0x2800) still fetches DARAM (today's behavior,
// load-bearing: the 5110 ROM holds ~500 static F-block refs there, e.g.
// MVPD-source 0x2523, plus the DARAM-resident 0x23C4 branch table).
//
// Method: fresh c54x_init()+c54x_reset() core (PMST=0xFFA8, OVLY=1, no api_ram
// so the OVLY path falls back to data[]), distinct prog[]/data[] words at the
// probe address, PC parked there, one instruction executed; the first
// program-space edge-hook read is the opcode fetch under test. The executed
// opcode's own side effects on the fresh state are irrelevant — only the
// fetched value is asserted.

#include <stdio.h>
#include <stdlib.h>

#include "calypso_c54x_inspect.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

#define PROG_VAL 0xF074u   // mask-ROM word (== the real ROM6 word at 0x27CD)
#define DATA_VAL 0x1D1Du   // DARAM word (== uninit-SRAM-style residue)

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

// Run one fetch at `pc` under `bound` (0 = fresh-core default, no setter
// call) and return the fetched opcode value.
static uint16_t fetch_once(uint16_t bound_set, int use_setter, uint16_t pc)
{
    C54xState *s = c54x_init();
    if (!s) { printf("  FATAL: c54x_init returned NULL\n"); exit(2); }
    c54x_reset(s);   // PMST=0xFFA8 (OVLY=1); clobbers DARAM, so poke after
    if (use_setter)
        c54x_set_ovly_end(s, bound_set);
    s->prog[pc] = PROG_VAL;
    s->data[pc] = DATA_VAL;
    c54x_set_initial_pc(s, pc);
    g_n = 0; g_addr = 0; g_val = 0;
    c54x_set_edge_hook(s, edge_tap, NULL);
    c54x_run(s, 1);
    if (g_n < 1) { printf("  FATAL: no program fetch observed at 0x%04X\n", pc); exit(2); }
    if (g_addr != pc) {
        printf("  FATAL: first program fetch at 0x%04X, want 0x%04X\n",
               (unsigned)g_addr, (unsigned)pc);
        exit(2);
    }
    free(s);
    return g_val;
}

static void stores_preserve_values_over_lifetime(void)
{
    static const uint32_t counts[] = { 0u, 400000000u, 400000001u, 0xFFFFFFFEu };
    static const uint16_t values[] = { 0x1116u, 0x1117u, 0x1118u };
    C54xState *s = c54x_init();
    if (!s) exit(2);
    c54x_reset(s);
    for (unsigned i = 0; i < sizeof counts / sizeof counts[0]; ++i) {
        s->insn_count = counts[i];
        for (uint16_t addr = 0x17A8u; addr <= 0x17AAu; ++addr) {
            for (unsigned j = 0; j < sizeof values / sizeof values[0]; ++j) {
                s->data[addr] = 0xBEEFu;
                c54x_test_data_store(s, addr, values[j]);
                CHECK("DARAM stores preserve arbitrary values at every age",
                      c54x_test_data_load(s, addr) == values[j]);
            }
        }
    }
    free(s);
}

int main(void)
{
    stores_preserve_values_over_lifetime();

    // 1. Fresh-core default (no setter): the legacy 0x2800 window —
    // [0x2000,0x2800) fetches DARAM. Covers every ROM4 inheriting model.
    CHECK("default bound: fetch 0x2000 -> data[]",
          fetch_once(0, 0, 0x2000u) == DATA_VAL);
    CHECK("default bound: fetch 0x27CD -> data[]",
          fetch_once(0, 0, 0x27CDu) == DATA_VAL);

    // 2. Explicit legacy bound (what the ROM4 profiles resolve): identical.
    CHECK("bound 0x2800: fetch 0x2000 -> data[]",
          fetch_once(0x2800u, 1, 0x2000u) == DATA_VAL);
    CHECK("bound 0x2800: fetch 0x27CD -> data[]",
          fetch_once(0x2800u, 1, 0x27CDu) == DATA_VAL);

    // 3. 8210/ROM6 bound: [0x2000,0x2800) fetches mask ROM (prog[]).
    CHECK("bound 0x2000: fetch 0x2000 -> prog[]",
          fetch_once(0x2000u, 1, 0x2000u) == PROG_VAL);
    CHECK("bound 0x2000: fetch 0x27CD -> prog[] (ISR entry FB)",
          fetch_once(0x2000u, 1, 0x27CDu) == PROG_VAL);

    // 4. Below-window control: 0x1000 is DARAM under both bounds.
    CHECK("bound 0x2800: fetch 0x1000 -> data[]",
          fetch_once(0x2800u, 1, 0x1000u) == DATA_VAL);
    CHECK("bound 0x2000: fetch 0x1000 -> data[]",
          fetch_once(0x2000u, 1, 0x1000u) == DATA_VAL);

    // 5. Unset (0) via the setter collapses to the legacy default.
    CHECK("bound 0 (unset): fetch 0x2000 -> data[]",
          fetch_once(0x0000u, 1, 0x2000u) == DATA_VAL);

    printf("dsp ovly window: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
