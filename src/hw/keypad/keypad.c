// Keypad matrix scan, keypad IRQ, slide-cover switch (refactor Phase 10):
// opaque KeypadState; model facts cached at init; IRQ via caller byte.

#include "hw/keypad/keypad.h"
#include "hw/mad2/irq.h"

void keypad_init(KeypadState *st, const KeypadConfig *cfg) {
    st->scan = cfg->scan;
    st->reg33_im_c = cfg->reg33_im_c;
    st->uif_irq = cfg->uif_irq;
    st->irq_src34 = cfg->irq_src34;
    st->has_slide = cfg->has_slide;
    st->row_sig = 0;
    st->row_dir = 0;
    // Live special state starts released; the cold-boot PWR hold is a separate
    // flag (active-low boards idle at 0x1F). Seeding
    // special_cols with the mask stuck power ON for every native session.
    st->special_cols = 0;
    st->power_mask = cfg->power_special_cols;
    st->direct_low = 0;
    // Serial boards latch PWRONX in CCONT. The switch can already be
    // up when the firmware scans it. Only a live press should pull its
    // column low, even if the user has yet to touch the matrix.
    st->boot_power_hold = cfg->scan != KEYPAD_SCAN_SERIAL &&
                          cfg->scan != KEYPAD_SCAN_DIRECT_HIGH && cfg->power_special_cols != 0;
    for (int r = 0; r < 8; ++r) st->norm_cols[r] = 0;
    st->src2b = 0;
    for (int r = 0; r < 8; ++r) st->prev_norm_cols[r] = 0;
    st->reads = 0;
    st->im_status = 0;
    st->src34 = 0;
    st->slide_open = 0;        // slide phones boot with the cover closed (rest state)
    st->cover_int_pending = 0;
}

// --- Keypad matrix -----------------------------------------------------------
// Columns are active-low: a pressed key pulls its column bit to 0. Idle = 0x1F.
// Power is wired outside the normal matrix. On the first pass the
// firmware leaves the matrix floating, then it strobes one row at a time.
static int dedicated_pass(const KeypadState *st) {
    // On the four-row keypad and the slide boards the output latch
    // selects the scan bank while all eight row drivers are inputs.
    if (!st->row_dir)
        return st->row_sig == (st->scan == KEYPAD_SCAN_PLAIN ? 0x0F : 0x1E);
    // Some boards also drive the unused row zero low. Its ordinary
    // matrix strobe (DIR=01) must still return the row's own columns.
    if (st->scan == KEYPAD_SCAN_DIR_AWARE_ROW0)
        return st->row_dir == 0xE1 && !(st->row_sig & 1);
    // The serial port also uses E0 for upper-row traffic. Only the
    // dedicated pass leaves all five matrix outputs high.
    return st->row_dir == 0xE0 &&
        (st->scan != KEYPAD_SCAN_SERIAL || st->row_sig == 0x1F);
}

uint8_t kbd_cols(const KeypadState *st) {
    int scan = st->scan;
    if (scan == KEYPAD_SCAN_DIRECT_HIGH)
        return (uint8_t)((0x1F & ~st->power_mask & ~st->direct_low) | (st->special_cols & st->power_mask));
    if (dedicated_pass(st)) {
        // A floating scan reads the live switch. CCONT has already
        // latched the start. Only the driven E0/E1 passes also sample
        // the initial hold until the first keypad edge.
        uint8_t held = st->special_cols;
        if (st->boot_power_hold && st->row_dir)
            held |= st->power_mask;
        return (uint8_t)(0x1F & ~held);
    }
    // DIR-aware scan (DIR_AWARE + SERIAL) walks rows via DIR_R: exactly ONE row is an OUTPUT
    // at a time, the rest inputs, so a row contributes only when it is both an output (DIR bit
    // set) AND driven low (row-signal bit clear). Without the DIR test mad2 ORs the leftover-low
    // rows from the strobe sequence -> the key is "found" on the wrong strobe -> wrong rawkey.
    // PLAIN (3310) leaves all rows driven, so it uses the row-signal alone.
    int dir_aware = (scan != KEYPAD_SCAN_PLAIN);
    uint8_t pressed = 0;
    for (int row = 0; row < 8; ++row) {           // normal scan: row driven low
        int sel = !((st->row_sig >> row) & 1);
        if (dir_aware) sel = sel && ((st->row_dir >> row) & 1);   // AND: row is an output
        if (sel) pressed |= st->norm_cols[row];
    }
    return (uint8_t)(0x1F & ~pressed);
}

// A NORMAL matrix keypad edge (a shell just changed norm_cols). Raise the keypad
// IRQ0 as every shell already does; additionally, for an 8850-class source-decoding
// dispatcher (uif_irq), assert the matrix interrupt-source bit (I/O 0x2B bit4)
// so the firmware's IRQ0 dispatcher (0x301714) routes to the keypad handler/scan. The
// firmware acks it by writing IM_C (0x6B), which clears the bit (see mad2_write 0x6B).
// 3310-class models (uif_irq=0) only get the IRQ0 — their IRQ0 goes straight to the ISR.
void mad2_keypad_irq(KeypadState *st, const uint8_t *mem, uint32_t mem_mask,
                     uint32_t mmio_base, uint8_t *irq_pending) {
    // First matrix edge ends the cold-boot PWR hold (boot debounce is over;
    // the user is interacting). Explicit shell PWR holds are unaffected —
    // they drive special_cols directly and reassert every hold.
    st->boot_power_hold = 0;
    // Honor the keypad-column interrupt MASK on the serial-keypad family (reg33_im_c).
    // On these models I/O 0x33 (IM_C) bits0-4 mask the matrix columns: the scan ISR
    // SETs them (|=0x1F, fw 0x290C4C/0x290D2E) while scanning/debouncing and the no-key
    // path CLEARs them (&=0xE0, fw 0x25AF3A) to re-arm. A key edge that arrives while the
    // columns are masked is suppressed by the hardware — it must NOT vector the firmware.
    // Without this gate a key RELEASE (which lands while IM_C is still masked from the
    // press scan) raised a spurious IRQ0; the IRQ handler then decoded the FSM key-state
    // cache from the still-stale rawkey ([0x10B6C8] only refreshes on the next periodic
    // scan after re-arm), latched "key held", and re-armed the auto-repeat — so a single
    // home-screen tap mis-fired the press-and-hold action (speed-dial). The press itself
    // is unaffected: IM_C is armed (cols clear) at the down-edge. See docs/5110 keypad RE.
    if (st->reg33_im_c && mem) {
        uint32_t mask = mem_mask ? mem_mask : 0x00FFFFFFu;
        uint32_t imc  = (mmio_base + 0x33u) & mask;
        if (mem[imc] & 0x1Fu) return;   // columns masked -> edge suppressed (HW behavior)
    }
    hw_raise_irq(irq_pending, 0);
    if (st->uif_irq) st->im_status |= 0x10;  // matrix source bit4
    // 5510 UIF source latch (I/O 0x2B): diff the edge just delivered and latch
    // bit1 when a column-1 cell changed (press OR release). The 5510 ISR reads
    // this on every IRQ0 and dispatches its keypad path (msg 0x41 -> PWR=60)
    // only when bit1 is set; the release edge must dispatch too (press vs
    // release is decoded from the 0x2A LEVEL), so the latch is sticky. Only
    // the 5510 bus glue reads src2b — unobservable on every other model.
    {
        uint8_t edge = 0;
        for (int r = 0; r < 8; ++r) {
            edge |= (uint8_t)(st->norm_cols[r] ^ st->prev_norm_cols[r]);
            st->prev_norm_cols[r] = st->norm_cols[r];
        }
        if (edge & 0x02u) st->src2b |= 0x02u;
    }
    // Later serial keypad (8810): the ISR (0x2DE292) won't scan on a bare IRQ0 — it first
    // reads the matrix interrupt-SOURCE at I/O 0x34 and only proceeds if a column bit is set.
    // Latch the pressed columns there so the edge actually reaches the scan. Any edge (press
    // OR release) sets it, since the firmware confirms the matrix state by scanning 0x30.
    if (st->irq_src34) {
        uint8_t cols = st->special_cols;
        for (int r = 0; r < 8; ++r) cols |= st->norm_cols[r];
        st->src34 = (uint8_t)((cols & 0x1Fu) ? (cols & 0x1Fu) : 0x1Fu);  // nonzero on release too
    }
}

uint32_t keypad_serial_slide_read(const KeypadState *st, uint32_t port, uint32_t value) {
    uint8_t bit = port == KEYPAD_SERIAL_SLIDE_LEVEL ? st->slide_open : st->cover_int_pending;
    return (value & ~KEYPAD_SERIAL_SLIDE_BIT) | bit;
}

void mad2_slide_set(KeypadState *st, const uint8_t *mem, uint32_t mem_mask,
                    uint32_t mmio_base, uint8_t *irq_pending, int open) {
    if (!st->has_slide) return;
    uint8_t v = open ? 1 : 0;
    if (st->slide_open == v) return;            // no edge
    st->slide_open = v;
    if (st->has_slide == KEYPAD_SLIDE_SERIAL_IRQ0 && mem) {
        uint32_t mask = mem_mask ? mem_mask : 0x00FFFFFFu;
        uint8_t masked = mem[(mmio_base + KEYPAD_SERIAL_SLIDE_MASK) & mask];
        uint8_t edge = mem[(mmio_base + KEYPAD_SERIAL_SLIDE_EDGE) & mask];
        // Set selects a falling edge. Closed is low, so closing is falling.
        if ((masked & KEYPAD_SERIAL_SLIDE_BIT) ||
            ((edge & KEYPAD_SERIAL_SLIDE_BIT) != !v))
            return;
    }
    if (st->has_slide == KEYPAD_SLIDE_IRQ7) {
        hw_raise_irq(irq_pending, 7);
    } else {
        st->cover_int_pending = 1;
        hw_raise_irq(irq_pending, 0);
    }
}
