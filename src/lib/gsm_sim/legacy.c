/* Read-only migration of the two historical DCT3 save formats. Old session
 * data was ABI-dependent. Only the bounded file tree is portable media. */
#include "internal.h"

enum { SIGNATURE = 16, ENVELOPE = 20, DIR = 29, NODE = 13 };

static uint16_t word(const uint8_t *s, int big)
{
    return big ? (uint16_t)((s[0] << 8) | s[1]) : (uint16_t)((s[1] << 8) | s[0]);
}

static uint32_t number(const uint8_t *s, int big)
{
    return ((uint32_t)word(s + (big ? 0 : 2), big) << 16) |
        word(s + (big ? 2 : 0), big);
}

/* The old GSM profile is one MF and up to 255 sibling DFs. Reject more
 * complicated trees instead of flattening ambiguous names or dropping data. */
static int directory(SimMedia *m, const uint8_t *base, size_t n, int big, uint16_t df)
{
    if (n < DIR || base[9] || base[8] != (df == SIM_MF ? 1 : 3) ||
        word(base + 10, big) != df || n != number(base, big))
        return 0;
    size_t at = DIR;
    while (at < n) {
        const uint8_t *p = base + at;
        if (n - at < NODE)
            return 0;
        size_t len = number(p, big);
        uint16_t id = word(p + 10, big);
        if (len < NODE || len > n - at || number(p + 4, big) != at)
            return 0;
        if (p[8] == 3) {
            if (df != SIM_MF || (id >> 8) != 0x7F || sim_directory(m, id) ||
                !directory(m, p, len, big, id))
                return 0;
        } else {
            if (p[8] < 4 || p[8] > 6)
                return 0;
            unsigned kind = p[8] == 4 ? SIM_TRANSPARENT :
                            p[8] == 5 ? SIM_LINEAR : SIM_CYCLIC;
            unsigned header = NODE + (kind != SIM_TRANSPARENT);
            if (len <= header || !sim_add_file(m, df, id, (unsigned)len - header,
                kind, kind ? p[13] : 0, p[9], p + header))
                return 0;
        }
        at += len;
    }
    return at > DIR;
}

int sim_import_legacy(SimMedia *m, const uint8_t *p, size_t n)
{
    static const uint8_t signature[] =
        {0,'s','w','I','C','C',0x91,0xCC,'.','.','.','.','F','S'};
    if (n >= ENVELOPE && !memcmp(p, "D3SWSIM", 8)) {
        int big = p[8] == 0;
        uint32_t disk = number(p + 12, big);
        uint32_t runtime = number(p + 16, big);
        if (number(p + 8, big) != 1 || !runtime || disk > n - ENVELOPE ||
            runtime != n - ENVELOPE - disk)
            return 0;
        p += ENVELOPE;
        n = disk;
    }
    if (n < SIGNATURE + DIR || memcmp(p, signature, sizeof signature))
        return 0;
    int big = p[14] == 0x0F;
    if (word(p + 14, big) != 0x0FF0 || number(p + SIGNATURE + 4, big))
        return 0;
    sim_media_defaults(m);
    return directory(m, p + SIGNATURE, n - SIGNATURE, big, SIM_MF);
}
