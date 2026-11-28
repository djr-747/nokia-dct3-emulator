// Keypad cold-boot PWR hold — regression test (native, gcc).
//
// A cold boot is the user holding PWR, so the special scan (row_dir 0xE0)
// must report power held until the first matrix edge releases it. The live
// special state must otherwise idle at 0x1F: seeding it with the power mask
// stuck PWR on for every native session, so the first keypad IRQ decoded
// phantom POWER on 3310 (Menu key -> "Switch off!" dialog -> serving byte
// cleared -> blank LCD, no reset; ROM6 legs dead at the first key).
//
// Link-light: keypad.c only (irq.h is header-inline).

#include <stdint.h>
#include <stdio.h>

#include "hw/keypad/keypad.h"

static int g_pass, g_fail;

#define CHECK(desc, cond) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s (line %d)\n", desc, __LINE__); } \
} while (0)

int main(void) {
    KeypadConfig cfg;
    KeypadState st;
    uint8_t irq = 0;

    cfg.scan = KEYPAD_SCAN_PLAIN;   // 3310-class
    cfg.power_special_cols = 0x02;
    cfg.reg33_im_c = 0;
    cfg.uif_irq = 0;
    cfg.irq_src34 = 0;
    cfg.has_slide = 0;
    keypad_init(&st, &cfg);

    /* Cold boot: the special poll sees the held PWR (firmware power-on
     * reason), while the matrix itself is empty. */
    st.row_dir = 0xE0;
    CHECK("boot hold reports PWR", kbd_cols(&st) == 0x1D);
    st.row_dir = 0x1F;
    st.row_sig = 0xE0;
    CHECK("boot matrix banks empty", kbd_cols(&st) == 0x1F);

    /* First matrix edge (3310 Menu = row 4, col 3): IRQ0 rises and the boot
     * hold is gone — the follow-up special poll must read idle 0x1F, and
     * the matrix walk must see the pressed cell. */
    st.norm_cols[4] |= (uint8_t)(1u << 3);
    mad2_keypad_irq(&st, NULL, 0, 0, &irq);
    CHECK("matrix edge raises IRQ0", irq == 0x01);
    st.row_dir = 0xE0;
    CHECK("post-edge special idle", kbd_cols(&st) == 0x1F);
    st.row_dir = 0x1F;
    st.row_sig = (uint8_t)~(1u << 4);
    CHECK("matrix walk sees (4,3)", kbd_cols(&st) == (uint8_t)(0x1F & ~(1u << 3)));

    /* Release: the cell clears from the matrix too. */
    st.norm_cols[4] &= (uint8_t)~(1u << 3);
    mad2_keypad_irq(&st, NULL, 0, 0, &irq);
    CHECK("matrix walk sees release", kbd_cols(&st) == 0x1F);
    st.row_dir = 0xE0;
    CHECK("special idle after release", kbd_cols(&st) == 0x1F);

    /* Explicit shell PWR holds still surface (web PWR, emu_key_special):
     * live state, not the boot flag. */
    st.special_cols = 0x02;
    CHECK("explicit PWR hold visible", kbd_cols(&st) == 0x1D);
    st.special_cols = 0x00;
    CHECK("explicit PWR release idle", kbd_cols(&st) == 0x1F);

    /* SERIAL (5110) never takes the special path, even at DIR 0xE0. */
    cfg.scan = KEYPAD_SCAN_SERIAL;
    keypad_init(&st, &cfg);
    st.row_dir = 0xE0;
    st.row_sig = 0xE0;
    CHECK("serial ignores special", kbd_cols(&st) == 0x1F);

    if (g_fail) {
        printf("FAIL keypad-boot-hold: %d/%d\n", g_fail, g_pass + g_fail);
        return 1;
    }
    printf("PASS keypad-boot-hold: %d/%d\n", g_pass, g_pass + g_fail);
    return 0;
}
