// Keypad cold-boot PWR hold — regression test (native, gcc).
//
// On the 3310 the special scan (row_dir 0xE0) reports power held until
// the first matrix edge. Serial keypads start with the switch up. The live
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

    /* NSM-3 v5.31 A reads the special columns with row zero still
     * driven low. The ordinary matrix sweep visits row zero separately. */
    cfg.scan = KEYPAD_SCAN_DIR_AWARE_ROW0;
    cfg.power_special_cols = 0x10;
    keypad_init(&st, &cfg);
    st.row_sig = 0x1E;
    st.row_dir = 0xE1;
    CHECK("NSM-3 power on", kbd_cols(&st) == 0x0F);
    mad2_keypad_irq(&st, NULL, 0, 0, &irq);
    CHECK("NSM-3 released", kbd_cols(&st) == 0x1F);
    st.special_cols = 0x10;
    st.norm_cols[0] = 2;
    CHECK("NSM-3 dedicated pass", kbd_cols(&st) == 0x0F);
    st.row_sig = 0x1F;
    CHECK("row zero high", kbd_cols(&st) == 0x1F);
    st.row_sig = 0xFE;
    st.row_dir = 1;
    CHECK("normal row zero", kbd_cols(&st) == 0x1D);
    st.row_dir = 0xE0;
    CHECK("wrong special strobe", kbd_cols(&st) == 0x1F);
    cfg.scan = KEYPAD_SCAN_DIR_AWARE;
    keypad_init(&st, &cfg);
    st.row_sig = 0x1E;
    st.row_dir = 0xE1;
    CHECK("other boards ignore NSM-3 strobe", kbd_cols(&st) == 0x1F);
    st.row_dir = 0xE0;
    CHECK("other boards retain E0", kbd_cols(&st) == 0x0F);

    /* NSM-2 and NSE-8 read the dedicated contacts with every row
     * floating. A latched start is distinct from a physical press. */
    st.row_dir = 0;
    CHECK("NSM-2 initial switch up", kbd_cols(&st) == 0x1F);
    st.special_cols = 0x10;
    CHECK("NSM-2 live Power before first edge", kbd_cols(&st) == 0x0F);
    st.special_cols = 0;
    CHECK("NSM-2 release before first edge", kbd_cols(&st) == 0x1F);
    st.row_dir = 0xE0;
    CHECK("reading the switch does not consume a driven hold", kbd_cols(&st) == 0x0F);
    cfg.scan = KEYPAD_SCAN_PLAIN;
    cfg.power_special_cols = 1;
    keypad_init(&st, &cfg);
    st.row_dir = 0;
    st.row_sig = 0x0F;
    CHECK("NSE-8 initial switch up", kbd_cols(&st) == 0x1F);
    st.special_cols = 1;
    CHECK("NSE-8 live Power before first edge", kbd_cols(&st) == 0x1E);
    cfg.power_special_cols = 0x10;

    /* A serial matrix uses E0 for two different passes. */
    cfg.scan = KEYPAD_SCAN_SERIAL;
    keypad_init(&st, &cfg);
    st.row_dir = 0xE0;
    st.row_sig = 0xE0;
    CHECK("serial upper rows ignore power", kbd_cols(&st) == 0x1F);
    st.row_sig = 0x1F;
    CHECK("NSE-1 PWRONX latched with switch up", kbd_cols(&st) == 0x1F);
    st.special_cols = 0x10;
    irq = 0;
    mad2_keypad_irq(&st, NULL, 0, 0, &irq);
    CHECK("NSE-1 Power as first key", irq == 1 && kbd_cols(&st) == 0x0F);
    st.special_cols = 0;
    mad2_keypad_irq(&st, NULL, 0, 0, &irq);
    CHECK("NSE-1 release", kbd_cols(&st) == 0x1F);
    st.special_cols = 0x10;
    CHECK("NSE-1 held again", kbd_cols(&st) == 0x0F);
    st.row_dir = 0x02;
    st.row_sig = 0xFD;
    st.norm_cols[1] = 4;
    CHECK("serial matrix", kbd_cols(&st) == 0x1B);

    /* Dedicated pass with every row driver switched to input. */
    st.row_dir = 0;
    st.row_sig = 0x1E;
    CHECK("NSE-6 held", kbd_cols(&st) == 0x0F);
    // The later serial ISR checks the source port before scanning.
    uint8_t regs[0x100] = {0};
    irq = 0;
    st.irq_src34 = 1;
    st.reg33_im_c = 1;
    st.norm_cols[1] = 0;
    mad2_keypad_irq(&st, regs, 0xff, 0, &irq);
    CHECK("NSE-6 power source", irq == 1 && st.src34 == 0x10);
    regs[0x33] = 0x1F;
    irq = 0;
    st.special_cols = 0;
    mad2_keypad_irq(&st, regs, 0xff, 0, &irq);
    CHECK("masked release", !irq && st.src34 == 0x10 && kbd_cols(&st) == 0x1F);
    regs[0x33] = 0;
    st.special_cols = 0x10;
    st.norm_cols[1] = 4;
    st.scan = KEYPAD_SCAN_DIR_AWARE;
    CHECK("NSM-2 held", kbd_cols(&st) == 0x0F);
    st.special_cols = 0;
    CHECK("NSM-2 released", kbd_cols(&st) == 0x1F);
    st.scan = KEYPAD_SCAN_PLAIN;
    st.row_sig = 0x0F;
    st.special_cols = 1;
    CHECK("NSE-8 held", kbd_cols(&st) == 0x1E);
    st.row_sig = 0;
    CHECK("plain matrix with all rows low", kbd_cols(&st) == 0x1B);

    /* The GM8B radio has one active-high switch. Its other keys
     * belong to a remote handset, independent of the row strobes. */
    cfg.scan = KEYPAD_SCAN_DIRECT_HIGH;
    cfg.power_special_cols = 1;
    keypad_init(&st, &cfg);
    CHECK("GM8B switch released on boot", !st.boot_power_hold && kbd_cols(&st) == 0x1E);
    st.row_dir = 0x0F;
    st.norm_cols[0] = 0x1F;
    st.special_cols = 1;
    CHECK("GM8B pressed", kbd_cols(&st) == 0x1F);
    st.special_cols = 0;
    CHECK("GM8B released, rows driven", kbd_cols(&st) == 0x1E);
    st.direct_low = 2;
    CHECK("GM8B DTR", kbd_cols(&st) == 0x1C);
    st.direct_low = 4;
    CHECK("GM8B RTS", kbd_cols(&st) == 0x1A);
    st.direct_low = 6;
    st.special_cols = 1;
    CHECK("GM8B DTR + RTS + power", kbd_cols(&st) == 0x19);
    keypad_init(&st, &cfg);
    CHECK("GM8B unplugged after reset", kbd_cols(&st) == 0x1E);

    if (g_fail) {
        printf("FAIL keypad-boot-hold: %d/%d\n", g_fail, g_pass + g_fail);
        return 1;
    }
    printf("PASS keypad-boot-hold: %d/%d\n", g_pass, g_pass + g_fail);
    return 0;
}
