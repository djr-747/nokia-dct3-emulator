/* The handset normally has its own ROM. NME-3 5.13 A also contains
 * matching PPM fonts and a table of icons. Only read the radio flash
 * view, and keep offsets (never guest or host pointers) in snapshots. */
#include "hw/display/rte2hj_internal.h"

#include <string.h>

static uint32_t word(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static unsigned half(const uint8_t *p)
{
    return (unsigned)p[0] << 8 | p[1];
}

static const uint8_t *span(RteRom rom, uint64_t at, uint64_t n)
{
    return at <= rom.size && n <= rom.size - at ? rom.data + at : NULL;
}

static bool fonts(Rte2hjLcd *lcd, RteRom rom)
{
    uint64_t pos = 0;
    const uint8_t *p;
    while ((p = span(rom, pos, 6)) && memcmp(p, "PPM\0V ", 6))
        ++pos;
    if (!p)
        return false;
    pos += 44;
    while ((p = span(rom, pos, 16))) {
        uint32_t len = word(p + 4);
        if (len < 16 || !span(rom, pos, len))
            return false;
        if (!memcmp(p + 8, "FONT", 4)) {
            if (len < 40 || word(p + 36) > (len - 40) / 44)
                return false;
            for (unsigned i = 0; i < word(p + 36); ++i) {
                uint32_t offset = (uint32_t)pos + 40 + i * 44;
                const uint8_t *name = rom.data + offset + 24;
                unsigned index = name[0] == 'f' ? 0 : name[0] == 'l' ? 2 :
                                 name[0] == 't' ? 3 : 1;
                if (name[11] != 'p')
                    index += 4;
                lcd->face[index] = offset;
            }
            lcd->font_end = (uint32_t)pos + len;
            return true;
        }
        pos += (uint64_t)len + (len & 1u);
    }
    return false;
}

bool rte_glyph(Rte2hjLcd *lcd, RteRom rom, unsigned style, unsigned code, RteBitmap *bitmap)
{
    if (!code || (style & ~0x13u) || (!lcd->font_end && !fonts(lcd, rom)))
        return false;
    if (lcd->font_end > rom.size)
        return false;
    rom.size = lcd->font_end;
    uint64_t face = lcd->face[(style & 3) + ((style & 16) ? 4 : 0)];
    const uint8_t *f = span(rom, face, 44);
    if (!face || !f)
        return false;
    unsigned count = half(f + 14) + 1;
    const uint8_t *entry = span(rom, face + word(f + 8), count * 8);
    if (!entry)
        return false;
    for (unsigned i = 0; i < count; ++i, entry += 8) {
        unsigned first = half(entry);
        if (code < first || code > half(entry + 2))
            continue;
        uint32_t attr = word(entry + 4);
        uint64_t group = face + word(f) + 12 * ((attr >> 10) & 15);
        const uint8_t *g = span(rom, group, 12);
        if (!g)
            return false;
        unsigned width = half(g + 6), height = (attr >> 5) & 31;
        if (!width || width > 84 || !height)
            return false;
        unsigned row = (attr >> 14) + height * (code - first);
        uint64_t start = group + word(g) + (uint64_t)(row / 8) * width;
        unsigned top = row % 8;
        const uint8_t *data = span(rom, start, width * ((top + height + 7) / 8));
        if (!data)
            return false;
        *bitmap = (RteBitmap){data, width, height, top, attr & 31};
        return true;
    }
    return false;
}

/* Resolve the two PC-relative LDRs in NME_HS_LOOKUP_SYMBOL. The first
 * indexes the ID map, the second selects a 12-byte descriptor. */
static uint32_t literal(RteRom rom, uint32_t at)
{
    uint64_t pool = ((uint64_t)at + 4) & ~UINT64_C(3);
    const uint8_t *p = span(rom, pool + 4 * rom.data[at + 1], 4);
    if (!p || word(p) < rom.base)
        return 0;
    return word(p) - rom.base;
}

enum { SYMBOLS = 75 };

static bool symbols(Rte2hjLcd *lcd, RteRom rom)
{
    for (uint32_t i = 0; (uint64_t)i + 46 <= rom.size; i += 2) {
        const uint8_t *p = rom.data + i;
        if (half(p) != 0xb510 || p[2] != 0x49 || half(p + 4) != 0x180a ||
            half(p + 6) != 0x7814 || half(p + 36) != 0x200c ||
            half(p + 38) != 0x4360 || p[40] != 0x49 ||
            half(p + 42) != 0x1808 || half(p + 44) != 0xbd10)
            continue;
        uint32_t map = literal(rom, i + 2), table = literal(rom, i + 40);
        if (!map || !table || !span(rom, map, SYMBOLS) || !span(rom, table, 12 * SYMBOLS))
            continue;
        lcd->map = map;
        lcd->table = table;
        return true;
    }
    return false;
}

bool rte_icon(Rte2hjLcd *lcd, RteRom rom, unsigned id, RteBitmap *bitmap)
{
    if (id >= SYMBOLS || (!lcd->table && !symbols(lcd, rom)))
        return false;
    const uint8_t *entry = span(rom, (uint64_t)lcd->map + id, 1);
    if (!entry || *entry >= SYMBOLS)
        return false;
    const uint8_t *d = span(rom, (uint64_t)lcd->table + 12 * *entry, 12);
    if (!d)
        return false;
    if (!*entry) {
        *bitmap = (RteBitmap){0};
        return true;
    }
    unsigned width = d[8], height = d[9];
    if (word(d) < rom.base || !width || !height)
        return false;
    const uint8_t *data = span(rom, word(d) - rom.base, width * ((height + 7) / 8));
    if (!data)
        return false;
    *bitmap = (RteBitmap){data, width, height, 0, 0};
    return true;
}
