/* PCD8544/SED1565 display controller (refactor Phase 10): opaque state.
 *
 * The machine holds one DisplayState by value inside Mad2, seeds the geometry
 * from the model profile via display_init, and routes port writes through
 * lcd_command/lcd_data; this package never names Mad2 or the model profile.
 * Controller-select and framebuffer-capacity constants mirror models/model.h
 * (asserted in mad2.c), so this package stays fact-free.
 */
#ifndef HW_DISPLAY_DISPLAY_H
#define HW_DISPLAY_DISPLAY_H

#include <stdint.h>

// Framebuffer capacity: largest controller RAM (3410: 102x72 -> 104x9 banks).
// Mirrors LCD_MAX_W / LCD_MAX_BANKS (models/model.h); asserted in mad2.c.
#define DISPLAY_FB_COLS  104
#define DISPLAY_FB_BANKS 9

// Controller selects. Values mirror LcdController (models/model.h).
enum {
    DISPLAY_CTRL_PCD8544 = 0,
    DISPLAY_CTRL_CANDYBAR,
    DISPLAY_CTRL_NAVI,
    DISPLAY_CTRL_RTE2HJ,
};

// Profile-fixed geometry, cached at init.
typedef struct DisplayGeometry {
    int controller;
    int width;       // visible pixels wide
    int height;      // visible pixels tall
    int banks;       // ceil(visible height/8)
    int col_offset;  // SED1565 DDRAM column of the leftmost visible pixel
    int x_mirror;    // panel segment order reversed vs the 3310's PCD8544
} DisplayGeometry;

#ifdef DCT3_NME3
typedef struct {
    uint32_t face[8], font_end, map, table;
    uint32_t refreshes, rejected;
    uint8_t light, last_bad; /* AH89 LCD PWM target, 0 to 100 percent. */
} Rte2hjLcd;
#endif

typedef struct DisplayState {
    DisplayGeometry geo;
    // DDRAM framebuffer. Flat, strided by the ACTIVE width so banks pack with
    // no padding: byte index = bank * width + col.
    uint8_t fb[DISPLAY_FB_COLS * DISPLAY_FB_BANKS];
    int     x, y;          // DDRAM address (col 0..width-1, bank 0..banks-1)
    int     vaddr;         // V bit: 1 = vertical addressing
    int     extended;      // H bit: extended instruction set selected
    // Display-control mode (set-display command 0x08|D<<2|E): whole-screen
    // present transform over the persistent DDRAM.
    // 0=blank, 1=all-on, 2=normal, 3=inverse. Default 2.
    uint8_t mode;
    // SED1565/SSD-family present-state (DISPLAY_CTRL_NAVI); lcd mode is
    // recomputed from these so the shared renderer is unchanged. Zero on PCD8544.
    uint8_t arg_pending;   // consume the data byte of a 2-byte command
    uint8_t disp_on;
    uint8_t allpix;
    uint8_t reverse;
    uint8_t seg_remap;     // A1=reverse segment order (mirror X) / A0=normal
    uint64_t data_writes;  // producer generation (dirty hint for shells)
    uint64_t cmd_writes;
#ifdef DCT3_NME3
    Rte2hjLcd handset;
#endif
} DisplayState;

#ifdef DCT3_NME3
void display_rte2hj(DisplayState *st, const uint8_t *data, unsigned count,
                    const uint8_t *flash, uint32_t size, uint32_t base);
#endif

void display_init(DisplayState *st, const DisplayGeometry *geo);
void lcd_command(DisplayState *st, uint8_t b);
void lcd_data(DisplayState *st, uint8_t b);
// Shared framebuffer unpack: raw DDRAM bit + display-control transform.
int  mad2_lcd_px(const DisplayState *st, int x, int y);
void mad2_render_ascii(const DisplayState *st);          // dump framebuffer to stdout
int  mad2_save_pgm(const DisplayState *st, const char *path);  // PGM, 0 on success

#endif // HW_DISPLAY_DISPLAY_H
