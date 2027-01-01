/* Decode the display service on node 34. A draw list is applied to a
 * private copy so malformed text, bitmaps and missing batch terminators
 * cannot leave a partly drawn screen. Single commands and A4 may be
 * followed by unused bytes in the radio's alternating output buffers. */
#include "hw/display/rte2hj_internal.h"

#include <string.h>

typedef struct {
    const uint8_t *p;
    unsigned left;
} Commands;

static const uint8_t *take(Commands *cmd, unsigned count)
{
    if (count > cmd->left)
        return NULL;
    const uint8_t *first = cmd->p;
    cmd->p += count;
    cmd->left -= count;
    return first;
}

/* The low nibble chooses the raster operation. Inversion applies to
 * the source before the operation. Coordinates are clipped to GD42. */
static void pixel(DisplayState *st, int x, int y, bool on, uint8_t mode)
{
    if ((unsigned)x >= 84 || (unsigned)y >= 48)
        return;
    uint8_t mask = 1u << (y & 7);
    uint8_t *p = &st->fb[(y / 8) * 84 + x];
    if (mode & 0x10)
        on = !on;
    switch (mode & 15) {
    case 1: if (on) *p |= mask; else *p &= (uint8_t)~mask; break;
    case 2: if (on) *p |= mask; break;
    case 4: if (on) *p ^= mask; break;
    case 8: if (!on) *p &= (uint8_t)~mask; break;
    }
}

/* The radio draws the menu track with inclusive endpoints, then
 * stamps the thumb icon at the current list position. Coordinates
 * are bytes, so walking the complete segment is always bounded. */
static void line(DisplayState *st, const uint8_t *p)
{
    int x = p[1], y = p[2];
    int sx = x < p[3] ? 1 : -1, sy = y < p[4] ? 1 : -1;
    int dx = sx * (p[3] - x), dy = sy * (y - p[4]);
    int error = dx + dy;
    for (;;) {
        pixel(st, x, y, true, p[6]);
        if (x == p[3] && y == p[4])
            return;
        int twice = 2 * error;
        if (twice >= dy) { error += dy; x += sx; }
        if (twice <= dx) { error += dx; y += sy; }
    }
}

/* The initial card-read progress frame surrounds an 80 by 4 bitmap
 * with a one-pixel gap. The two corner pixels on each side are stepped. */
static void frame(DisplayState *st, const uint8_t *p)
{
    unsigned w = p[5], h = p[6];
    for (unsigned j = 0; j < h && p[4] + j < 48; ++j) {
        unsigned dy = j < h - j - 1 ? j : h - j - 1;
        for (unsigned i = 0; i < w && p[3] + i < 84; ++i) {
            unsigned dx = i < w - i - 1 ? i : w - i - 1;
            if (dx + dy == 2 || ((!dx || !dy) && dx + dy > 2))
                pixel(st, p[3] + i, p[4] + j, true, p[7]);
        }
    }
}

static void put(DisplayState *st, int x, int y, unsigned w, unsigned h,
                const RteBitmap *bitmap, unsigned sx, unsigned sy, uint8_t mode)
{
    if (bitmap) {
        if (sx >= bitmap->width || sy >= bitmap->height)
            return;
        if (!w || w > bitmap->width - sx)
            w = bitmap->width - sx;
        if (!h || h > bitmap->height - sy)
            h = bitmap->height - sy;
    }
    for (unsigned j = 0; j < h && y + (int)j < 48; ++j) {
        int py = y + (int)j;
        if (py < 0)
            continue;
        unsigned row = bitmap ? bitmap->top + sy + j : 0;
        for (unsigned i = 0; i < w && x + (int)i < 84; ++i) {
            bool on = !bitmap || (bitmap->data[(row / 8) * bitmap->width + sx + i] &
                                  (1u << (row % 8)));
            pixel(st, x + (int)i, py, on, mode);
        }
    }
}

static bool text(DisplayState *st, Commands *cmd, RteRom rom, bool compressed)
{
    const uint8_t *p = take(cmd, 7);
    if (!p)
        return false;
    unsigned count = p[3], high = 0;
    int x = p[1];
    const uint8_t *mask = compressed ? take(cmd, (count + 7) / 8) : NULL;
    if (compressed && !mask)
        return false;
    /* Compressed strings only carry a high byte when the corresponding
     * mask bit changes the Unicode page. It starts at zero per string. */
    for (unsigned i = 0; i < count; ++i) {
        if (!mask || (mask[i / 8] & (1u << (i % 8)))) {
            const uint8_t *hi = take(cmd, 1);
            if (!hi)
                return false;
            high = *hi << 8;
        }
        const uint8_t *lo = take(cmd, 1);
        RteBitmap glyph;
        if (!lo || !rte_glyph(&st->handset, rom, p[0], high | *lo, &glyph))
            return false;
        put(st, x, p[2] - (int)glyph.baseline, 0, 0, &glyph, 0, 0, p[6]);
        x += (int)glyph.width + (int8_t)p[5];
    }
    return true;
}

static bool command(DisplayState *st, Commands *cmd, RteRom rom, uint8_t op)
{
    const uint8_t *p;
    RteBitmap bitmap;
    switch (op) {
    case 0x74:
    case 0x7e:
        p = take(cmd, op == 0x74 ? 4 : 5);
        if (!p)
            return false;
        put(st, p[0], p[1], p[2], p[3], NULL, 0, 0, op == 0x74 ? 0x11 : p[4]);
        return true;
    case 0x64:
        p = take(cmd, 7);
        if (!p || p[0] != 2 || p[5] != 1)
            return false;
        line(st, p);
        return true;
    case 0x68:
        p = take(cmd, 8);
        if (!p || p[0] != 2 || p[1] != 1 || p[2] != 1)
            return false;
        frame(st, p);
        return true;
    case 0x60:
    case 0x98:
        return text(st, cmd, rom, op == 0x98);
    case 0x70:
    case 0x6c:
        p = take(cmd, op == 0x70 ? 8 : 9);
        if (!p)
            return false;
        if (op == 0x70) {
            if (!rte_icon(&st->handset, rom, p[7], &bitmap))
                return false;
        } else {
            const uint8_t *data = take(cmd, p[8] * ((p[7] + 7) / 8));
            if (!data || !p[8] || !p[7])
                return false;
            bitmap = (RteBitmap){data, p[8], p[7], 0, 0};
        }
        put(st, p[0], p[1], p[4], p[5], &bitmap, p[2], p[3], p[6]);
        return true;
    case 0x78:
        ++st->handset.refreshes;
        return true;
    case 0x7c:
    case 0x80:
        /* Set brightness or extinguish on power-down. The remaining
         * bytes in a standalone message describe the transition. */
        p = take(cmd, 1);
        if (!p || p[0] > 100)
            return false;
        st->handset.light = op == 0x7c ? p[0] : 0;
        return true;
    default:
        return false;
    }
}

void display_rte2hj(DisplayState *st, const uint8_t *data, unsigned count,
                    const uint8_t *flash, uint32_t size, uint32_t base)
{
    uint8_t op = 0;
    if (st->geo.controller != DISPLAY_CTRL_RTE2HJ || st->geo.width != 84 ||
        st->geo.height != 48 || !data || count < 4 || data[0] != 0x36 || data[1] != 0x0c)
        goto invalid;
    RteRom rom = {flash, flash ? size : 0, base};
    DisplayState next = *st;
    Commands cmd = {data + 3, count - 3};
    bool batch = data[3] == 0x90;
    if (batch)
        take(&cmd, 1);
    for (;;) {
        const uint8_t *current = take(&cmd, 1);
        if (!current)
            goto invalid;
        op = *current;
        if (batch && op == 0xa4)
            break;
        if (!command(&next, &cmd, rom, op))
            goto invalid;
        ++next.cmd_writes;
        if (!batch)
            break;
    }
    for (unsigned i = 0; i < 84 * 6; ++i)
        if (next.fb[i] != st->fb[i])
            ++next.data_writes;
    *st = next;
    return;
invalid:
    ++st->handset.rejected;
    st->handset.last_bad = op;
}
