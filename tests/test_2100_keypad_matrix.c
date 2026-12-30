// 2100 keypad matrix agreement — regression test (native, gcc).
//
// Pins the 2100 (NAM-2 v5.84) profile keypad against the firmware's OWN
// keymap table: normal table @ flash 0x33E420 (25 bytes, keycode =
// table[row*5+col], 0x3E = none), served by decode fn 0x30173C over the
// DIR-aware row walk of raw-scan fn 0x2FE4A4 (gen_sig-exact vs the 8850
// decode 0x30540A; table bytes byte-identical to the 8850 table @0x33F504).
//
// Verified live 2026-10-18: headless injects at the profile (row,col) cells
// decode+commit the expected keycodes ([0x10FE49]/[0x10FE48] RAMWATCH: (1,2)
// -> 0x01, (1,1) -> 0x19), a chained 1,2,3,4,5+soft1 replay fills the
// security entry with pristine "12345" and fires verify 0x2FE992. The
// prompt then rejects for a NON-keypad reason (FFS-0x6405-backed cipher
// digest drift: stored D7:3C:33:D8 vs live encrypt D7:36:3B:DB) — so if this
// test fails after a profile edit, the matrix mapping regressed; look at
// the profile's .lines, not at the entry/verify path.
//
// Link-light on purpose: the descriptor is referenced directly (extern), so
// the registry in model.c and the DSP engines stay out. The profile's .dsp
// pointer resolves to the stand-in below; never dereferenced here.

#include <stddef.h>
#include <stdio.h>

#include "models/model.h"

// Stand-in for the ROM6 DSP engine: satisfies the profile's .dsp reference
// without linking the engine. Never dereferenced here.
const DspOps mad2_dsp_rom6;

extern const ModelProfile model_2100;

static int g_pass, g_fail;

#define CHECK(desc, cond) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s (line %d)\n", desc, __LINE__); } \
} while (0)

// Firmware normal keymap, 2100 NAM-2 v5.84 @ flash 0x33E420 (25 bytes).
// Row 0 is all 0x3E (no normal keys); the index rule is row*5+col.
static const unsigned char fw_keymap[25] = {
    0x3E, 0x3E, 0x3E, 0x3E, 0x3E,
    0x11, 0x19, 0x01, 0x02, 0x03,
    0x0E, 0x17, 0x04, 0x05, 0x06,
    0x0F, 0x18, 0x07, 0x08, 0x09,
    0x10, 0x1A, 0x0C, 0x0A, 0x0B,
};

static const KeyLine *find_line(int id) {
    int n = model_2100.keypad.n_lines;
    const KeyLine *ls = model_2100.keypad.lines;
    int i;
    if (!ls || n <= 0) return NULL;
    for (i = 0; i < n; i++)
        if (ls[i].id == (unsigned)id && !ls[i].special) return &ls[i];
    return NULL;
}

int main(void) {
    /* Profile scan facts the firmware row walk requires (RE 2026-10-18:
     * 0x2FE4A4 drives DIR=(1<<drive) + row_sig=~(1<<drive); specials on the
     * 0xE1 all-driven pass; 8850-class matrix IRQ source). */
    CHECK("family A", model_2100.keypad.family == KP_FAMILY_8210);
    CHECK("dir-aware scan", model_2100.keypad.scan == KP_SCAN_DIR_AWARE_ROW0);
    CHECK("matrix IRQ source", model_2100.keypad.uif_irq == 1);
    CHECK("PWR special col bit4", model_2100.keypad.power_special_cols == 0x10);

    /* Every matrix line must land on a non-none firmware cell, with the
     * exact keycode the firmware will decode for it. */
    {
        static const struct { int id; unsigned char kc; } kv[] = {
            {KK_1, 0x01}, {KK_2, 0x02}, {KK_3, 0x03},
            {KK_4, 0x04}, {KK_5, 0x05}, {KK_6, 0x06},
            {KK_7, 0x07}, {KK_8, 0x08}, {KK_9, 0x09},
            {KK_0, 0x0A}, {KK_STAR, 0x0C}, {KK_HASH, 0x0B},
            {KK_SOFT1, 0x19}, {KK_SOFT2, 0x1A},
            {KK_UP, 0x17}, {KK_DOWN, 0x18},
            {KK_SEND, 0x0E}, {KK_END, 0x0F},
            {KK_VOLUP, 0x10}, {KK_VOLDOWN, 0x11},
        };
        int i, all_ok = 1;
        for (i = 0; i < (int)(sizeof(kv) / sizeof(kv[0])); i++) {
            const KeyLine *kl = find_line(kv[i].id);
            if (!kl || kl->row > 4 || kl->col > 4 ||
                fw_keymap[kl->row * 5 + kl->col] != kv[i].kc)
                all_ok = 0;
        }
        CHECK("all 20 matrix keys hit firmware keycodes", all_ok);
        /* Spot pins (live-verified cells): digit 1, softkey OK. */
        {
            const KeyLine *k1 = find_line(KK_1);
            const KeyLine *ks = find_line(KK_SOFT1);
            CHECK("KK_1 at (1,2)->0x01", k1 && k1->row == 1 &&
                  k1->col == 2 && fw_keymap[7] == 0x01);
            CHECK("KK_SOFT1 at (1,1)->0x19", ks && ks->row == 1 &&
                  ks->col == 1 && fw_keymap[6] == 0x19);
        }
    }

    /* Row 0 carries no normal key in this firmware (all 0x3E): no profile
     * matrix line may claim a row-0 cell, or the firmware decodes none. */
    {
        int i, row0_ok = 1, n = model_2100.keypad.n_lines;
        const KeyLine *ls = model_2100.keypad.lines;
        for (i = 0; i < n; i++)
            if (!ls[i].special && ls[i].row == 0) row0_ok = 0;
        CHECK("no matrix line on none-row 0", row0_ok);
    }

    /* Shape: unique (row,col) seats; PWR is special-scan only. */
    {
        int seen[8][8], i, dup = 0, n = model_2100.keypad.n_lines;
        const KeyLine *ls = model_2100.keypad.lines;
        for (i = 0; i < 8; i++)
            for (int j = 0; j < 8; j++) seen[i][j] = 0;
        for (i = 0; i < n; i++) {
            if (ls[i].special) continue;
            if (seen[ls[i].row & 7][ls[i].col & 7]) dup = 1;
            seen[ls[i].row & 7][ls[i].col & 7] = 1;
        }
        CHECK("matrix seats unique", !dup);
        CHECK("21 lines (20 matrix + PWR)", n == 21);
    }
    {
        int i, pwr_ok = 0, n = model_2100.keypad.n_lines;
        const KeyLine *ls = model_2100.keypad.lines;
        for (i = 0; i < n; i++)
            if (ls[i].id == KK_PWR && ls[i].special == 0x10) pwr_ok = 1;
        CHECK("PWR special-scan only", pwr_ok);
    }

    printf("test_2100_keypad_matrix: %d pass %d fail\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
