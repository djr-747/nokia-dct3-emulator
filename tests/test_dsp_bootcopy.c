// ROM6-scoped low-DARAM boot-copy pins (ROM6 IDLE-coma fix).
//
// WHY: the ROM6 low-DARAM code [0x80..0x590) is REAL firmware — the 0x00FA
// task is popped and run from it — but the NOXPC skip (introduced for the
// 5110/MAD2 in 8ce62331: its DARAM powers up clean and planted prog[0x7080+]
// words were ghosts) left it zeros under cosim for every model. The correct
// 0x00FA task-pop then ran zeros -> zero-walk 0x00FA..0x02E5 into the live
// stack -> wild MVMD closed IMR -> IDLE-coma @0xFF5D (IMR=0, IFR=0x11
// pending, INTM=0) -> doorbell masked -> MCU waits -> all-on LCD. The upload
// cannot supply it: the HPI window floor is DSP 0x800 (dsp54_hpi_read/write),
// ROM4 loader1 scatters to TARGET+0x800 (block25 `addm #2048,*(0x13)`), and
// the ROM6 blocks all target >=0x926. So the cold-boot PROM0[0x7080..]->
// DARAM[0x80..] copy must run for ROM6: the skip is scoped to ROM4 via the
// c542 gate (c54x_reset `!no_xpc || c542` + populate on the dsp54_set_c542
// 0->1 transition, which runs after dsp54_create's internal reset).
//
// Sections: (A) core c54x_reset gate (c542 runs the copy under NOXPC,
// ROM4/no_xpc-only still skips, legacy gate-off still copies, c542-alone
// copies); (B) Dsp54 lifecycle order (create->set_c542 populates incl the
// 0x00FA slot + api_ram mirror; repeat set never clobbers; gate-off create
// stays zeros end-to-end).

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "calypso_c54x.h"
#include "dct3_dsp54.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)

#define SRC_BASE 0x7080u
#define DST_BASE 0x0080u
#define NCOPY    0x2780u
#define TASK_DST 0x00FAu   /* 0x00FA task slot <- prog[0x70FA] */

// Distinct-nonzero marker per copy cell (never 0 for i < NCOPY).
static uint16_t mark(unsigned i) { return (uint16_t)(0x5000u + i); }

static uint16_t g_api[C54X_API_SIZE];

// ---- (A) core-level: the c54x_reset gate ----

static C54xState *core_with_markers(int no_xpc, int c542)
{
    C54xState *s = c54x_init();
    if (!s) { printf("  FATAL: c54x_init returned NULL\n"); exit(2); }
    c54x_set_no_xpc(s, no_xpc);
    c54x_set_c542(s, c542);
    for (unsigned i = 0; i < NCOPY; i++)
        s->prog[SRC_BASE + i] = mark(i);
    memset(g_api, 0, sizeof g_api);
    c54x_set_api_ram(s, g_api);
    c54x_reset(s);
    return s;
}

// Full-range sweep: returns mismatch count over data[DST_BASE..+NCOPY).
static unsigned sweep_data(C54xState *s)
{
    unsigned bad = 0;
    for (unsigned i = 0; i < NCOPY; i++)
        if (s->data[DST_BASE + i] != mark(i))
            bad++;
    return bad;
}

static unsigned sweep_zeros(C54xState *s)
{
    unsigned bad = 0;
    for (unsigned i = 0; i < NCOPY; i++)
        if (s->data[DST_BASE + i] != 0)
            bad++;
    return bad;
}

static void test_core(void)
{
    // A1: ROM6 production combo (no_xpc + c542) runs the copy.
    {
        C54xState *s = core_with_markers(1, 1);
        CHECK("A1 copy runs under no_xpc+c542 (full 0x2780 sweep)",
              sweep_data(s) == 0);
        CHECK("A1 0x00FA task slot populated from prog[0x70FA]",
              s->data[TASK_DST] == mark(TASK_DST - DST_BASE));
        CHECK("A1 api_ram mirror populated (0x800 + 0x27FF ends)",
              g_api[0x800u - C54X_API_BASE] == mark(0x800u - DST_BASE) &&
              g_api[0x27FFu - C54X_API_BASE] == mark(0x27FFu - DST_BASE));
        CHECK("A1 copy bounds exact (0x7F + 0x2800 untouched)",
              s->data[0x7Fu] == 0 && s->data[0x2800u] == 0);
        free(s);
    }
    // A2: ROM4 (no_xpc-only) still skips — powers up clean.
    {
        C54xState *s = core_with_markers(1, 0);
        CHECK("A2 ROM4 skip preserved (low DARAM all zeros)",
              sweep_zeros(s) == 0);
        CHECK("A2 ROM4 api_ram untouched",
              g_api[0] == 0 && g_api[C54X_API_SIZE - 1] == 0);
        free(s);
    }
    // A3: legacy gate-off (neither flag) still copies (Calypso behavior).
    {
        C54xState *s = core_with_markers(0, 0);
        CHECK("A3 legacy no-flag reset still copies", sweep_data(s) == 0);
        free(s);
    }
    // A4: c542 alone (no_xpc off) copies — pins the OR shape.
    {
        C54xState *s = core_with_markers(0, 1);
        CHECK("A4 c542-alone reset copies", sweep_data(s) == 0);
        free(s);
    }
}

// ---- (B) Dsp54-level: lifecycle order (create -> set_c542) ----

#define IMG_WORDS 0x9800u   /* covers the SRC_BASE..+NCOPY source fully */

static uint8_t *marked_image(void)
{
    static uint8_t img[2 * IMG_WORDS];
    memset(img, 0, sizeof img);
    for (unsigned i = 0; i < NCOPY; i++) {
        uint16_t v = mark(i);
        img[2 * (SRC_BASE + i)] = (uint8_t)(v >> 8);
        img[2 * (SRC_BASE + i) + 1] = (uint8_t)(v & 0xFF);
    }
    return img;
}

static void test_lifecycle(void)
{
    // Production env shape: NOXPC on (explicit beats cosim default),
    // DROM off (hermetic: the default dump only touches data[0xB000+]
    // anyway, but a missing file must not even log).
    setenv("DSP54_NOXPC", "1", 1);
    setenv("DSP54_NODROM", "1", 1);

    // B1: create -> set_c542(1) populates (the lifecycle order: the
    // create-time reset skipped, so set_c542 runs the copy).
    {
        Dsp54 *d = dsp54_create(marked_image(), sizeof(uint8_t) * 2 * IMG_WORDS);
        if (!d) { printf("  FATAL: dsp54_create returned NULL\n"); exit(2); }
        // Pre-set: still zeros (create-time reset skipped under NOXPC).
        CHECK("B1 pre-set low DARAM zeros (reset skipped)",
              dsp54_data_peek(d, TASK_DST) == 0 &&
              dsp54_data_peek(d, DST_BASE) == 0);
        dsp54_set_c542(d, 1);
        {
            unsigned bad = 0;
            for (unsigned i = 0; i < NCOPY; i++)
                if (dsp54_data_peek(d, (uint16_t)(DST_BASE + i)) != mark(i))
                    bad++;
            CHECK("B1 post-set full copy incl api mirror (peek sweep)", bad == 0);
        }
        CHECK("B1 0x00FA task bytes land",
              dsp54_data_peek(d, TASK_DST) == mark(TASK_DST - DST_BASE));
        // Transition guard: a repeat set must not clobber live DARAM.
        dsp54_test_data_store(d, 0x0100u, 0xBEEFu);
        dsp54_set_c542(d, 1);
        CHECK("B1 repeat set_c542 never re-copies (sentinel survives)",
              dsp54_data_peek(d, 0x0100u) == 0xBEEFu);
        dsp54_destroy(d);
    }
    // B2: negative control — gate-off create stays zeros end-to-end.
    {
        Dsp54 *d = dsp54_create(marked_image(), sizeof(uint8_t) * 2 * IMG_WORDS);
        if (!d) { printf("  FATAL: dsp54_create returned NULL\n"); exit(2); }
        {
            unsigned bad = 0;
            for (unsigned a = DST_BASE; a < 0x590u; a++)
                if (dsp54_data_peek(d, (uint16_t)a) != 0)
                    bad++;
            CHECK("B2 gate-off low DARAM [0x80..0x590) stays zeros", bad == 0);
        }
        CHECK("B2 gate-off 0x00FA stays zero",
              dsp54_data_peek(d, TASK_DST) == 0);
        dsp54_destroy(d);
    }
}

int main(void)
{
    test_core();
    test_lifecycle();
    printf("bootcopy: %d pass %d fail\n", g_pass, g_fail);
    return g_fail != 0;
}
