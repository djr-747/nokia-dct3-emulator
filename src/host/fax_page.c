#include "host/fax_page.h"

#include <stdio.h>
#include <string.h>

/* ITU-T T.4 (07/2003), tables 2 and 3a. A leading one keeps each
 * codeword's length, including initial zeros. Indices 0..63 terminate
 * a run. Indices 64..90 add 64..1728 pixels before its terminator. */
static const uint16_t codes[2][91] = {
    {
        0x0135, 0x0047, 0x0017, 0x0018, 0x001b, 0x001c, 0x001e, 0x001f,  /* 0..7 */
        0x0033, 0x0034, 0x0027, 0x0028, 0x0048, 0x0043, 0x0074, 0x0075,  /* 8..15 */
        0x006a, 0x006b, 0x00a7, 0x008c, 0x0088, 0x0097, 0x0083, 0x0084,  /* 16..23 */
        0x00a8, 0x00ab, 0x0093, 0x00a4, 0x0098, 0x0102, 0x0103, 0x011a,  /* 24..31 */
        0x011b, 0x0112, 0x0113, 0x0114, 0x0115, 0x0116, 0x0117, 0x0128,  /* 32..39 */
        0x0129, 0x012a, 0x012b, 0x012c, 0x012d, 0x0104, 0x0105, 0x010a,  /* 40..47 */
        0x010b, 0x0152, 0x0153, 0x0154, 0x0155, 0x0124, 0x0125, 0x0158,  /* 48..55 */
        0x0159, 0x015a, 0x015b, 0x014a, 0x014b, 0x0132, 0x0133, 0x0134,  /* 56..63 */
        0x003b, 0x0032, 0x0057, 0x00b7, 0x0136, 0x0137, 0x0164, 0x0165,  /* 64..512 */
        0x0168, 0x0167, 0x02cc, 0x02cd, 0x02d2, 0x02d3, 0x02d4, 0x02d5,  /* 576..1024 */
        0x02d6, 0x02d7, 0x02d8, 0x02d9, 0x02da, 0x02db, 0x0298, 0x0299,  /* 1088..1536 */
        0x029a, 0x0058, 0x029b,  /* 1600..1728 */
    }, {
        0x0437, 0x000a, 0x0007, 0x0006, 0x000b, 0x0013, 0x0012, 0x0023,  /* 0..7 */
        0x0045, 0x0044, 0x0084, 0x0085, 0x0087, 0x0104, 0x0107, 0x0218,  /* 8..15 */
        0x0417, 0x0418, 0x0408, 0x0867, 0x0868, 0x086c, 0x0837, 0x0828,  /* 16..23 */
        0x0817, 0x0818, 0x10ca, 0x10cb, 0x10cc, 0x10cd, 0x1068, 0x1069,  /* 24..31 */
        0x106a, 0x106b, 0x10d2, 0x10d3, 0x10d4, 0x10d5, 0x10d6, 0x10d7,  /* 32..39 */
        0x106c, 0x106d, 0x10da, 0x10db, 0x1054, 0x1055, 0x1056, 0x1057,  /* 40..47 */
        0x1064, 0x1065, 0x1052, 0x1053, 0x1024, 0x1037, 0x1038, 0x1027,  /* 48..55 */
        0x1028, 0x1058, 0x1059, 0x102b, 0x102c, 0x105a, 0x1066, 0x1067,  /* 56..63 */
        0x040f, 0x10c8, 0x10c9, 0x105b, 0x1033, 0x1034, 0x1035, 0x206c,  /* 64..512 */
        0x206d, 0x204a, 0x204b, 0x204c, 0x204d, 0x2072, 0x2073, 0x2074,  /* 576..1024 */
        0x2075, 0x2076, 0x2077, 0x2052, 0x2053, 0x2054, 0x2055, 0x205a,  /* 1088..1536 */
        0x205b, 0x2064, 0x2065,  /* 1600..1728 */
    },
};

void fax_page_reset(FaxPage *page)
{
    memset(page, 0, sizeof *page);
    page->prefix = 1;
}

static void code_bit(FaxPage *page, unsigned bit)
{
    if (page->invalid)
        return;
    if (page->lines >= FAX_MAX_LINES || page->column == FAX_WIDTH) {
        page->invalid = true;
        return;
    }
    const unsigned code = 2u * page->prefix + bit;
    /* The longest make-up code in this profile has 13 bits. */
    if (code >= (2u << 13)) {
        page->invalid = true;
        return;
    }
    page->prefix = (uint16_t)code;
    for (unsigned i = 0; i < 91; ++i) {
        if (codes[page->black][i] != code)
            continue;
        page->prefix = 1;
        if (i >= 64) {
            if (page->makeup)
                page->invalid = true;
            page->makeup = (i - 63u) * 64u;
            return;
        }
        unsigned end = page->column + page->makeup + i;
        if (end > FAX_WIDTH) {
            page->invalid = true;
            return;
        }
        if (page->black) {
            for (unsigned x = page->column; x < end; ++x)
                page->rows[page->lines][x / 8u] |= (uint8_t)(0x80u >> (x % 8u));
        }
        page->column = end;
        page->makeup = 0;
        page->black = !page->black;
        return;
    }
}

bool fax_page_complete(const FaxPage *page)
{
    return page->lines && page->eols >= 6u && !page->invalid;
}

void fax_page_bit(FaxPage *page, unsigned bit)
{
    if (page->invalid || fax_page_complete(page))
        return;
    /* Defer zeros until the next one. A terminal code can end in
     * zeros immediately followed by fill and the 12-bit EOL. */
    if (!bit) {
        if (page->zeros < 24u)
            ++page->zeros;
        return;
    }
    unsigned zeros = page->zeros;
    page->zeros = 0;
    if (zeros >= 11u) {
        if (!page->started) {
            page->started = true;
            page->eols = 1;
            return;
        }
        if (page->eols) {
            if (page->eols < 6u)
                ++page->eols;
            return;
        }
        while (zeros-- > 11u && page->column < FAX_WIDTH)
            code_bit(page, 0);
        if (page->column != FAX_WIDTH || page->makeup || page->prefix != 1u) {
            page->invalid = true;
            return;
        }
        ++page->lines;
        page->column = 0;
        page->black = false;
        page->eols = 1;
    } else if (page->started) {
        page->eols = 0;
        while (zeros--)
            code_bit(page, 0);
        code_bit(page, 1);
    }
}

bool fax_page_save(const FaxPage *page, const char *path)
{
    if (!fax_page_complete(page) || !path || !*path)
        return false;
    FILE *out = fopen(path, "wbx");
    if (!out)
        return false;
    bool ok = fprintf(out, "P4\n%u %u\n", (unsigned)FAX_WIDTH, page->lines) > 0 &&
              fwrite(page->rows, sizeof page->rows[0], page->lines, out) == page->lines;
    return fclose(out) == 0 && ok;
}
