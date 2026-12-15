/* TI SPRU172C and SPRU131G 4.2.2. Execute the saturation vectors
 * through the same bus and decoder used for normal instruction issue. */
#include <assert.h>
#include <stdio.h>
#include "c54.h"

static const struct vector {
    const char *name;
    uint16_t op, extension, t, x, y, mode;
    int64_t a, b, wide, saturated;
    unsigned words, dst_b;
} vectors[] = {
    { "ADD Smem", 0x0082, 0, 0, 1, 0, C54_SXM,
      0x7fffffff, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "SUB Smem B", 0x0982, 0, 0, 1, 0, C54_SXM,
      0, -0x80000000LL, -0x80000001LL, -0x80000000LL, 1, 1 },
    { "ADD TS", 0x0482, 0, 16, 1, 0, C54_SXM,
      0x7fffffff, 0, 0x8000ffffLL, 0x7fffffff, 1, 0 },
    { "SUB TS B", 0x0d82, 0, 16, 1, 0, C54_SXM,
      0, -0x80000000LL, -0x80010000LL, -0x80000000LL, 1, 1 },
    { "SUBS unsigned", 0x0a82, 0, 0, 0xffff, 0, C54_SXM,
      -0x80000000LL, 0, -0x8000ffffLL, -0x80000000LL, 1, 0 },
    { "SUBB borrow", 0x0e82, 0, 0, 0, 0, C54_SXM,
      -0x80000000LL, 0, -0x80000001LL, -0x80000000LL, 1, 0 },
    { "ADDC guard", 0x0682, 0, 0, 0, 0, C54_SXM,
      0x96000000LL, 0, 0x96000000LL, 0x7fffffff, 1, 0 },
    { "ADD Smem16", 0x3c82, 0, 0, 1, 0, C54_SXM,
      0x7fffffff, 0, 0x8000ffffLL, 0x7fffffff, 1, 0 },
    { "SUB Smem16", 0x4082, 0, 0, 1, 0, C54_SXM,
      -0x80000000LL, 0, -0x80010000LL, -0x80000000LL, 1, 0 },
    { "ADD Xmem shift", 0x9001, 0, 0, 1, 0, C54_SXM,
      0x7fffffff, 0, 0x80000001LL, 0x7fffffff, 1, 0 },
    { "SUB Xmem shift", 0x9301, 0, 0, 1, 0, C54_SXM,
      0, -0x80000000LL, -0x80000002LL, -0x80000000LL, 1, 1 },
    { "ADD immediate", 0xf000, 1, 0, 0, 0, C54_SXM,
      0x7fffffff, 0, 0x80000000LL, 0x7fffffff, 2, 0 },
    { "SUB immediate", 0xf010, 1, 0, 0, 0, C54_SXM,
      -0x80000000LL, 0, -0x80000001LL, -0x80000000LL, 2, 0 },
    { "ADD immediate16", 0xf060, 1, 0, 0, 0, C54_SXM,
      0x7fffffff, 0, 0x8000ffffLL, 0x7fffffff, 2, 0 },
    { "SUB immediate16", 0xf061, 1, 0, 0, 0, C54_SXM,
      -0x80000000LL, 0, -0x80010000LL, -0x80000000LL, 2, 0 },
    { "ADD ASM", 0xf680, 0, 0, 0, 0, C54_SXM | 1,
      0x7fffffff, 1, 0x80000001LL, 0x7fffffff, 1, 0 },
    { "SUB ASM", 0xf681, 0, 0, 0, 0, C54_SXM | 1,
      -0x80000000LL, 1, -0x80000002LL, -0x80000000LL, 1, 0 },
    { "ADD shifted guard", 0xf600, 0, 0, 0, 0, C54_SXM,
      0x96000000LL, 0, 0x96000000LL, 0x7fffffff, 1, 0 },
    { "LD ASM", 0xf582, 0, 0, 0, 0, C54_SXM | 1,
      0x40000000, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "LD shifted", 0xf541, 0, 0, 0, 0, C54_SXM,
      -0x40000001, 0, -0x80000002LL, -0x80000000LL, 1, 1 },
    { "NORM TS", 0xf58f, 0, 1, 0, 0, C54_SXM,
      0x40000000, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "MPY Smem", 0x2082, 0, 0x8000, 0x8000, 0, C54_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "MPYR Smem B", 0x2382, 0, 0x8000, 0x8000, 0, C54_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "MPYU Smem", 0x2482, 0, 0xffff, 0xffff, 0, 0,
      0, 0, 0xfffe0001LL, 0x7fffffff, 1, 0 },
    { "SQUR Smem", 0x2682, 0, 0, 0x8000, 0, C54_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "MAC Smem", 0x2882, 0, 1, 1, 0, 0,
      0x7fffffff, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "MACR rounding", 0x2a82, 0, 0, 0, 0, 0,
      0x7fff8000, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "MAS Smem B", 0x2d82, 0, 1, 1, 0, 0,
      0, -0x80000000LL, -0x80000001LL, -0x80000000LL, 1, 1 },
    { "MPY dual", 0xa401, 0, 0, 0x8000, 0x8000, C54_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "MAC dual cross", 0xb101, 0, 0, 1, 1, 0,
      0x7fffffff, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "MACR dual rounding", 0xb501, 0, 0, 0, 0, 0,
      0x7fff8000, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "MACSU dual", 0xa601, 0, 0, 1, 1, 0,
      0x7fffffff, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "MAS dual cross", 0xb901, 0, 0, 1, 1, 0,
      -0x80000000LL, 0, -0x80000001LL, -0x80000000LL, 1, 1 },
    { "LD parallel MAC", 0xa801, 0, 1, 0, 1, 0,
      0, 0x7fffffff, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "LD parallel MACR", 0xaa01, 0, 0, 0, 0, 0,
      0, 0x7fff8000, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "LD parallel MAS", 0xac01, 0, 1, 0, 1, 0,
      0, -0x80000000LL, -0x80000001LL, -0x80000000LL, 1, 1 },
    { "ST parallel MPY", 0xcc01, 0, 0x8000, 0x8000, 0, C54_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "ST parallel MAC", 0xd001, 0, 1, 1, 0, 0,
      0x7fffffff, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "ST parallel MAS", 0xd801, 0, 1, 1, 0, 0,
      -0x80000000LL, 0, -0x80000001LL, -0x80000000LL, 1, 0 },
    { "ST parallel MACR", 0xd401, 0, 0, 0, 0, 0,
      0x7fff8000, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "MPY immediate", 0xf066, 0x8000, 0x8000, 0, 0, C54_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 2, 0 },
    { "MPY immediate B", 0xf166, 0x8000, 0x8000, 0, 0, C54_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 2, 1 },
    { "MPY Smem immediate", 0x6282, 0x8000, 0, 0x8000, 0, C54_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 2, 0 },
    { "NEG minimum Q31", 0xf584, 0, 0, 0, 0, 0,
      -0x80000000LL, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "ABS guard input", 0xf585, 0, 0, 0, 0, 0,
      0x312345678LL, 0, 0x312345678LL, 0x7fffffff, 1, 1 },
    { "ABS minimum40", 0xf585, 0, 0, 0, 0, 0,
      -0x8000000000LL, 0, -0x8000000000LL, 0x7fffffff, 1, 1 },
    { "NEG minimum40", 0xf584, 0, 0, 0, 0, 0,
      -0x8000000000LL, 0, -0x8000000000LL, 0x7fffffff, 1, 1 },
    { "SQUR high A", 0xf58d, 0, 0, 0, 0, C54_FRCT,
      -0x80000000LL, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "SQDST square", 0xe201, 0, 0, 0, 0, 0,
      0x10000, 0x7fffffff, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "SQDST difference", 0xe201, 0, 0, 0x7fff, 0x8000, C54_SXM,
      0, 0, 0xffff0000LL, 0x7fffffff, 1, 0 },
    { "DADD scalar", 0x5082, 0, 0, 0, 1, C54_SXM,
      0x7fffffff, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "DSUB scalar", 0x5482, 0, 0, 0, 1, C54_SXM,
      -0x80000000LL, 0, -0x80000001LL, -0x80000000LL, 1, 0 },
    { "DRSUB scalar", 0x5882, 0, 0, 0, 0, C54_SXM,
      -0x80000000LL, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "DADST scalar", 0x5a82, 0, 1, 0x7fff, 0xffff, C54_SXM,
      0, 0, 0x80010000LL, 0x7fffffff, 1, 0 },
    { "DSUBT scalar", 0x5c82, 0, 1, 0x8000, 0, C54_SXM,
      0, 0, -0x80010001LL, -0x80000000LL, 1, 0 },
    { "MACP fractional product", 0x7882, 0x0400, 0, 0x8000, 0x8000, C54_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 2, 0 },
    { "MACD fractional product B", 0x7b82, 0x0400, 0, 0x8000, 0x8000, C54_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 2, 1 },
    { "MPYA Smem", 0x3182, 0, 0, 0x8000, 0, C54_FRCT,
      -0x80000000LL, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "MPYA T", 0xf58c, 0, 0x8000, 0, 0, C54_FRCT,
      -0x80000000LL, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "MACA Smem", 0x3582, 0, 0, 1, 0, 0,
      0x10000, 0x7fffffff, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "MASA Smem", 0x3382, 0, 0, 1, 0, 0,
      0x10000, -0x80000000LL, -0x80000001LL, -0x80000000LL, 1, 1 },
    { "SQURA Smem", 0x3882, 0, 0, 1, 0, 0,
      0x7fffffff, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "SQURS Smem B", 0x3b82, 0, 0, 1, 0, 0,
      0, -0x80000000LL, -0x80000001LL, -0x80000000LL, 1, 1 },
    { "ADD F2 immediate", 0xf200, 1, 0, 0, 0, C54_SXM,
      0, 0x7fffffff, 0x80000000LL, 0x7fffffff, 2, 0 },
    { "SUB F3 immediate", 0xf310, 1, 0, 0, 0, C54_SXM,
      0, -0x80000000LL, -0x80000001LL, -0x80000000LL, 2, 1 },
    { "ADD F2 immediate16", 0xf260, 1, 0, 0, 0, C54_SXM,
      0, 0x7fffffff, 0x8000ffffLL, 0x7fffffff, 2, 0 },
    { "ADD F1 immediate16", 0xf160, 1, 0, 0, 0, C54_SXM,
      0x7fffffff, 0, 0x8000ffffLL, 0x7fffffff, 2, 1 },
    { "SUB F3 immediate16", 0xf361, 1, 0, 0, 0, C54_SXM,
      0, -0x80000000LL, -0x80010000LL, -0x80000000LL, 2, 1 },
    { "ADD extended Smem", 0x6f82, 0x0c01, 0, 1, 0, C54_SXM,
      0x7fffffff, 0, 0x80000001LL, 0x7fffffff, 2, 0 },
    { "SUB extended Smem B", 0x6f82, 0x0f21, 0, 1, 0, C54_SXM,
      0, -0x80000000LL, -0x80000002LL, -0x80000000LL, 2, 1 },
};

static uint16_t code[0x401], x[256], y[256];
static const C54Bus bus = {
    .fetch = { code, 0x401, 0 }, .read = { [2] = x, [3] = y },
    .write = { [2] = x, [3] = y }
};

static C54 start(uint16_t op, uint16_t ext, uint16_t mode)
{
    code[0] = op;
    code[1] = ext;
    C54 c;
    c54_reset(&c, &bus, 0);
    c.st1 = mode;
    c.ar[2] = 0x200;
    c.ar[3] = 0x300;
    return c;
}

static void boundary(const struct vector *v, unsigned mode)
{
    uint16_t flags = C54_OVA | C54_OVB;
    C54 c = start(v->op, v->extension, v->mode | mode);
    x[0] = v->x;
    x[1] = y[0] = code[0x400] = v->y;
    c.acc[0] = v->a;
    c.acc[1] = v->b;
    c.t = v->t;
    c.st0 = v->dst_b ? C54_OVA : C54_OVB;
    int64_t want = mode ? v->saturated : v->wide;
    assert(c54_step(&c) == C54_STOP_DEADLINE);
    if (c.acc[v->dst_b] != want || (c.st0 & flags) != flags || c.pc != v->words) {
        fprintf(stderr, "%s mode=%x got=%lld expected=%lld st0=%04x pc=%04x\n",
                v->name, mode, (long long)c.acc[v->dst_b], (long long)want, c.st0, c.pc);
        assert(0);
    }
    /* Repeat with neutral operands. Clear any SUBB borrow, retain the
     * instruction selector in a two-word extended encoding. */
    c = start(v->op, (v->op >> 8) == 0x6f ? v->extension : 0, v->mode | mode);
    x[0] = x[1] = y[0] = code[0x400] = 0;
    c.st0 = flags | ((v->op & 0xfe00) == 0x0e00 ? C54_C : 0);
    assert(c54_step(&c) == C54_STOP_DEADLINE);
    assert(c.acc[v->dst_b] == 0 && (c.st0 & flags) == flags);
}

/* A word-by-word register restore must sign-extend the guard byte
 * before the next instruction observes the accumulator. */
static void restore(unsigned dst, unsigned mode)
{
    static const struct {
        uint16_t a_op, b_op, extension;
        int64_t want;
    } forms[] = {
        { 0x2882, 0x2982, 0, 0 },       /* MAC Smem */
        { 0xb001, 0xb301, 0, 0 },       /* MAC dual memory */
        { 0xa601, 0xa701, 0, 0 },       /* MACSU */
        { 0xd001, 0xd101, 0, 0 },       /* ST || MAC */
        { 0xf067, 0xf367, 1, 0 },       /* MAC immediate */
        { 0x6482, 0x6782, 1, 0 },       /* MAC Smem,immediate */
        { 0x7882, 0x7982, 0x400, 0 },   /* MACP */
        { 0xf49f, 0xf79f, 0, 0x7fff },  /* RND */
        { 0xf000, 0xf300, 1, 0 },       /* ADD immediate */
        { 0x0082, 0x0182, 0, 0 },       /* ADD Smem */
        { 0x9000, 0x9100, 0, 0 },       /* ADD Xmem,shift0 */
    };
    for (unsigned i = 0; i < sizeof forms / sizeof *forms; ++i) {
        C54 c = start(0x7708 + 3 * dst, 0xffff, mode);
        code[2] = 0x7709 + 3 * dst;
        code[3] = 0xffff;
        code[4] = 0x770a + 3 * dst;
        code[5] = 0xff;
        code[6] = dst ? forms[i].b_op : forms[i].a_op;
        code[7] = forms[i].extension;
        x[0] = y[0] = code[0x400] = c.t = 1;
        uint16_t ov = dst ? C54_OVA : C54_OVB;
        c.st0 = ov | C54_C;
        for (unsigned j = 0; j < 3; ++j)
            assert(c54_step(&c) == C54_STOP_DEADLINE);
        assert(c.acc[dst] == -1);
        assert(c54_step(&c) == C54_STOP_DEADLINE);
        assert(c.acc[dst] == forms[i].want);
        assert((c.st0 & (C54_OVA | C54_OVB)) == ov);
    }
}

static void flags_and_destination(unsigned dst)
{
    const int64_t value[] = { 0x7123456789LL, -0x7edcba988LL, 0x123456 };
    const int64_t limited[] = { INT32_MAX, INT32_MIN, 0x123456 };
    unsigned bit = dst << 8;
    unsigned flags = C54_C | C54_OVA | C54_OVB;
    for (unsigned i = 0; i < 3; ++i) {
        C54 c = start(0xf483 | bit, 0, 0); /* SAT */
        c.acc[dst] = value[i];
        c.st0 = flags;
        assert(c54_step(&c) == C54_STOP_DEADLINE);
        assert(c.acc[dst] == limited[i]);
        unsigned clear = i == 2 ? (dst ? C54_OVB : C54_OVA) : 0;
        assert(c.st0 == (flags & ~clear));
    }
    C54 c = start(0xf49f | bit, 0, C54_OVM); /* RND A,dst */
    c.acc[0] = INT32_MAX;
    c.st0 = C54_C;
    assert(c54_step(&c) == C54_STOP_DEADLINE);
    assert(c.acc[dst] == INT32_MAX && c.st0 == C54_C);

    c = start(0xf062 | bit, 0x1234, C54_SXM | C54_OVM); /* LD #lk,16,dst */
    c.acc[dst ^ 1] = 0x7654;
    c.st0 = C54_C;
    assert(c54_step(&c) == C54_STOP_DEADLINE);
    assert(c.acc[dst] == 0x12340000 && c.acc[dst ^ 1] == 0x7654);
    assert(c.st0 == C54_C && c.pc == 2);
}

int main(void)
{
    flags_and_destination(0);
    flags_and_destination(1);
    for (unsigned ovm = 0; ovm <= 1; ++ovm) {
        for (unsigned i = 0; i < sizeof vectors / sizeof *vectors; ++i)
            boundary(&vectors[i], ovm ? C54_OVM : 0);
        for (unsigned d = 0; d <= 1; ++d)
            restore(d, ovm ? C54_OVM : 0);
    }
    return 0;
}
