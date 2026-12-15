/* Keypad matrix (UIF) peripheral (refactor Phase 10): opaque state + scan/IRQ.
 *
 * Rows driven on 0x28 (signal) / 0xA8 (direction), columns read on 0x2A.
 * The machine holds one KeypadState by value inside Mad2, seeds it from the
 * model profile via keypad_init, and passes the live IRQ-pending byte on
 * edges; this package never names Mad2 or the model profile. Scan-style and
 * model-flag facts are cached as plain ints at init (see KEYPAD_SCAN_*).
 */
#ifndef HW_KEYPAD_KEYPAD_H
#define HW_KEYPAD_KEYPAD_H

#include <stdint.h>

// Matrix scan styles. Values mirror ModelKeypadScan (models/model.h) — the
// machine maps at init and asserts the match, so this package stays fact-free.
enum {
    KEYPAD_SCAN_PLAIN = 0,   // 3310-class: 0xE0 = power special-scan; no row isolation
    KEYPAD_SCAN_DIR_AWARE,   // 8850-class: 0xE0 = power special-scan; row isolated by DIR
    KEYPAD_SCAN_SERIAL,      // early-MAD2 serial keypad (5110): 0xE0 is an upper-row phase
};

enum {
    KEYPAD_SLIDE_NONE,
    KEYPAD_SLIDE_IRQ0,  // 0x28 bit 0, active high, edge latched at 0x29.
    KEYPAD_SLIDE_IRQ7,  // 0xF1 bit 7, active low, shared GenIO interrupt.
    KEYPAD_SLIDE_SERIAL_IRQ0, // 0x31 bit 0, active high, source at 0x1F.
};

enum {
    KEYPAD_SERIAL_SLIDE_SOURCE = 0x1F,
    KEYPAD_SERIAL_SLIDE_MASK = 0x26,
    KEYPAD_SERIAL_SLIDE_EDGE = 0x27,
    KEYPAD_SERIAL_SLIDE_LEVEL = 0x31,
    KEYPAD_SERIAL_SLIDE_BIT = 0x01,
};

// Model-fixed keypad facts, cached at init.
typedef struct KeypadConfig {
    int     scan;
    uint8_t power_special_cols;  // power column mask for the special scan (3310 = 0x02, col 1)
    uint8_t reg33_im_c;          // I/O 0x33 is the keypad interrupt-MASK register
    uint8_t uif_irq;             // IRQ0 dispatcher source-decodes the matrix bit
    uint8_t irq_src34;           // matrix interrupt-source latches at I/O 0x34
    uint8_t has_slide;          // KEYPAD_SLIDE_* reed-switch wiring
} KeypadConfig;

typedef struct KeypadState {
    int      scan;
    uint8_t  reg33_im_c, uif_irq, irq_src34, has_slide;
    uint8_t  row_sig;         // 0x28 last write (active-low row select)
    uint8_t  row_dir;         // 0xA8 last write (0xE0 = special-key scan)
    uint8_t  special_cols;    // columns (bit0..4) pressed in the special scan
    uint8_t  power_mask;      // copy of power_special_cols (which col is PWR)
    uint8_t  boot_power_hold; // 1 until the first matrix edge: cold boot = user
                             // holding PWR, so the special scan reports power
                             // held for the firmware power-on reason. A real
                             // session releases it via keypad input after the
                             // boot debounce; stale holds (native shells never
                             // drive special_cols) otherwise phantom-press PWR
                             // on every keypad IRQ (3310 Menu -> "Switch off!"
                             // -> serving cleared, blank LCD, no reset).
    uint8_t  norm_cols[8];    // per-row columns pressed in the normal scan
    uint32_t reads;           // count of keypad column-port reads (scan activity)
    uint8_t  im_status;       // 8850-class UIF interrupt-source status (I/O 0x2B bit4)
    uint8_t  src34;           // later-serial matrix interrupt-source (I/O 0x34 bits[4:0])
    uint8_t  slide_open;      // slide cover state: 1 = open, 0 = closed (boot rest)
    uint8_t  cover_int_pending;  // reed-switch IRQ0 source latch
    uint8_t  src2b;             // 5510 UIF interrupt-source latch (I/O 0x2B), col-bit per
                                // matrix edge (press OR release). The 5510 ISR (0x3A73D8)
                                // dispatches its keypad path on bit1 (col 1 = PWR) and
                                // the EXT-UI-detect path on bit3 (never latched: the
                                // peer is static). Sticky: the firmware never writes
                                // 0x2B, and the release edge must dispatch too (the
                                // 0x41 handler decodes press/release from the 0x2A
                                // LEVEL). Only the 5510 bus glue reads this; other
                                // models' writes are unobservable.
    uint8_t  prev_norm_cols[8];  // norm_cols at the last delivered edge (edge diff)
} KeypadState;

void    keypad_init(KeypadState *st, const KeypadConfig *cfg);
uint8_t kbd_cols(const KeypadState *st);
uint32_t keypad_serial_slide_read(const KeypadState *st, uint32_t port, uint32_t value);

// Signal a NORMAL matrix keypad edge (a shell set/cleared norm_cols): raise
// IRQ0, and — for 8850-class source-decoding dispatchers (uif_irq) — assert
// the matrix source bit so the dispatcher routes to the keypad handler.
// mem/mmio_base feed the serial-keypad column-mask gate; NULL mem = unmasked.
void mad2_keypad_irq(KeypadState *st, const uint8_t *mem, uint32_t mem_mask,
                     uint32_t mmio_base, uint8_t *irq_pending);

// Set the slide-cover state on a slide phone: updates the cover line and
// raises the reed-switch interrupt so the firmware latches open/closed.
// No-op if the model has no slide.
void mad2_slide_set(KeypadState *st, const uint8_t *mem, uint32_t mem_mask,
                    uint32_t mmio_base, uint8_t *irq_pending, int open);

#endif // HW_KEYPAD_KEYPAD_H
