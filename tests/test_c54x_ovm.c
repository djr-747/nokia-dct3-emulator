/* Saturation boundaries from TI SPRU172C and SPRU131G 4.2.2.
 * Exercise actual opcode retirement, both OVM settings, destination routing,
 * guard-bit inputs, and flags. No firmware or audio-policy shortcuts. */
#include "calypso_c54x.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static unsigned checks, failures;

/* A context restore writes the guard byte through AG/BG. Its sign must
 * participate in subsequent arithmetic even when the C backing value was
 * a raw 40-bit field, as in an old snapshot or direct register restore. */
static void restored_guard_test(void)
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
    for (unsigned form = 0; form < sizeof forms / sizeof *forms; ++form) {
    for (unsigned dst = 0; dst < 2; ++dst) {
        for (unsigned ovm = 0; ovm < 2; ++ovm) {
            for (unsigned raw = 0; raw < 2; ++raw) {
                C54xState s;
                memset(&s, 0, sizeof s);
                s.pc = 0x100; s.ar[2] = 0x200; s.data[0x200] = 1; s.t = 1;
                s.ar[3] = 0x300; s.data[0x300] = 1; s.prog[0x400] = 1;
                s.st0 = ST0_C | (dst ? ST0_OVA : ST0_OVB);
                s.st1 = ovm ? ST1_OVM : 0;
                s.blob_loaded = s.running = true;
                if (!raw) {
                    s.prog[0x100] = 0x7708 + (dst ? 3 : 0); /* STM #ffff,AL/BL */
                    s.prog[0x101] = 0xffff;
                    s.prog[0x102] = 0x7709 + (dst ? 3 : 0); /* AH/BH */
                    s.prog[0x103] = 0xffff;
                    s.prog[0x104] = 0x770a + (dst ? 3 : 0); /* AG/BG */
                    s.prog[0x105] = 0xff;
                    s.prog[0x106] = dst ? forms[form].b_op : forms[form].a_op;
                    s.prog[0x107] = forms[form].extension;
                } else {
                    if (dst) s.b = 0xffffffffffLL; else s.a = 0xffffffffffLL;
                    s.prog[0x100] = dst ? forms[form].b_op : forms[form].a_op;
                    s.prog[0x101] = forms[form].extension;
                }
                unsigned n = raw ? 1 : 4;
                ++checks;
                if (c54x_run(&s, n) != n || (dst ? s.b : s.a) != forms[form].want ||
                    s.st0 != (ST0_C | (dst ? ST0_OVA : ST0_OVB))) {
                    ++failures;
                    fprintf(stderr, "restored guard op=%04x dst=%u OVM=%u raw=%u A=%lld B=%lld ST0=%04x\n",
                            forms[form].a_op, dst, ovm, raw, (long long)s.a, (long long)s.b, s.st0);
                }
            }
        }
    }
    }
}

static const struct vector {
    const char *name;
    uint16_t op, extension, t, x, y, mode;
    int64_t a, b, wide, saturated;
    unsigned words, dst_b;
} vectors[] = {
    { "ADD Smem", 0x0082, 0, 0, 1, 0, ST1_SXM,
      0x7fffffff, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "SUB Smem B", 0x0982, 0, 0, 1, 0, ST1_SXM,
      0, -0x80000000LL, -0x80000001LL, -0x80000000LL, 1, 1 },
    { "ADD TS", 0x0482, 0, 16, 1, 0, ST1_SXM,
      0x7fffffff, 0, 0x8000ffffLL, 0x7fffffff, 1, 0 },
    { "SUB TS B", 0x0d82, 0, 16, 1, 0, ST1_SXM,
      0, -0x80000000LL, -0x80010000LL, -0x80000000LL, 1, 1 },
    { "SUBS unsigned", 0x0a82, 0, 0, 0xffff, 0, ST1_SXM,
      -0x80000000LL, 0, -0x8000ffffLL, -0x80000000LL, 1, 0 },
    { "SUBB borrow", 0x0e82, 0, 0, 0, 0, ST1_SXM,
      -0x80000000LL, 0, -0x80000001LL, -0x80000000LL, 1, 0 },
    { "ADDC guard", 0x0682, 0, 0, 0, 0, ST1_SXM,
      0x96000000LL, 0, 0x96000000LL, 0x7fffffff, 1, 0 },
    { "ADD Smem16", 0x3c82, 0, 0, 1, 0, ST1_SXM,
      0x7fffffff, 0, 0x8000ffffLL, 0x7fffffff, 1, 0 },
    { "SUB Smem16", 0x4082, 0, 0, 1, 0, ST1_SXM,
      -0x80000000LL, 0, -0x80010000LL, -0x80000000LL, 1, 0 },
    { "ADD Xmem shift", 0x9001, 0, 0, 1, 0, ST1_SXM,
      0x7fffffff, 0, 0x80000001LL, 0x7fffffff, 1, 0 },
    { "SUB Xmem shift", 0x9301, 0, 0, 1, 0, ST1_SXM,
      0, -0x80000000LL, -0x80000002LL, -0x80000000LL, 1, 1 },
    { "ADD immediate", 0xf000, 1, 0, 0, 0, ST1_SXM,
      0x7fffffff, 0, 0x80000000LL, 0x7fffffff, 2, 0 },
    { "SUB immediate", 0xf010, 1, 0, 0, 0, ST1_SXM,
      -0x80000000LL, 0, -0x80000001LL, -0x80000000LL, 2, 0 },
    { "ADD immediate16", 0xf060, 1, 0, 0, 0, ST1_SXM,
      0x7fffffff, 0, 0x8000ffffLL, 0x7fffffff, 2, 0 },
    { "SUB immediate16", 0xf061, 1, 0, 0, 0, ST1_SXM,
      -0x80000000LL, 0, -0x80010000LL, -0x80000000LL, 2, 0 },
    { "ADD ASM", 0xf680, 0, 0, 0, 0, ST1_SXM | 1,
      0x7fffffff, 1, 0x80000001LL, 0x7fffffff, 1, 0 },
    { "SUB ASM", 0xf681, 0, 0, 0, 0, ST1_SXM | 1,
      -0x80000000LL, 1, -0x80000002LL, -0x80000000LL, 1, 0 },
    { "ADD shifted guard", 0xf600, 0, 0, 0, 0, ST1_SXM,
      0x96000000LL, 0, 0x96000000LL, 0x7fffffff, 1, 0 },
    { "LD ASM", 0xf582, 0, 0, 0, 0, ST1_SXM | 1,
      0x40000000, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "LD shifted", 0xf541, 0, 0, 0, 0, ST1_SXM,
      -0x40000001, 0, -0x80000002LL, -0x80000000LL, 1, 1 },
    { "NORM TS", 0xf58f, 0, 1, 0, 0, ST1_SXM,
      0x40000000, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "MPY Smem", 0x2082, 0, 0x8000, 0x8000, 0, ST1_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "MPYR Smem B", 0x2382, 0, 0x8000, 0x8000, 0, ST1_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "MPYU Smem", 0x2482, 0, 0xffff, 0xffff, 0, 0,
      0, 0, 0xfffe0001LL, 0x7fffffff, 1, 0 },
    { "SQUR Smem", 0x2682, 0, 0, 0x8000, 0, ST1_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "MAC Smem", 0x2882, 0, 1, 1, 0, 0,
      0x7fffffff, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "MACR rounding", 0x2a82, 0, 0, 0, 0, 0,
      0x7fff8000, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "MAS Smem B", 0x2d82, 0, 1, 1, 0, 0,
      0, -0x80000000LL, -0x80000001LL, -0x80000000LL, 1, 1 },
    { "MPY dual", 0xa401, 0, 0, 0x8000, 0x8000, ST1_FRCT,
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
    { "ST parallel MPY", 0xcc01, 0, 0x8000, 0x8000, 0, ST1_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "ST parallel MAC", 0xd001, 0, 1, 1, 0, 0,
      0x7fffffff, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "ST parallel MAS", 0xd801, 0, 1, 1, 0, 0,
      -0x80000000LL, 0, -0x80000001LL, -0x80000000LL, 1, 0 },
    { "ST parallel MACR", 0xd401, 0, 0, 0, 0, 0,
      0x7fff8000, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "MPY immediate", 0xf066, 0x8000, 0x8000, 0, 0, ST1_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 2, 0 },
    { "MPY immediate B", 0xf166, 0x8000, 0x8000, 0, 0, ST1_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 2, 1 },
    { "MPY Smem immediate", 0x6282, 0x8000, 0, 0x8000, 0, ST1_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 2, 0 },
    { "NEG minimum Q31", 0xf584, 0, 0, 0, 0, 0,
      -0x80000000LL, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "ABS guard input", 0xf585, 0, 0, 0, 0, 0,
      0x312345678LL, 0, 0x312345678LL, 0x7fffffff, 1, 1 },
    { "ABS minimum40", 0xf585, 0, 0, 0, 0, 0,
      -0x8000000000LL, 0, -0x8000000000LL, 0x7fffffff, 1, 1 },
    { "NEG minimum40", 0xf584, 0, 0, 0, 0, 0,
      -0x8000000000LL, 0, -0x8000000000LL, 0x7fffffff, 1, 1 },
    { "SQUR high A", 0xf58d, 0, 0, 0, 0, ST1_FRCT,
      -0x80000000LL, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "SQDST square", 0xe201, 0, 0, 0, 0, 0,
      0x10000, 0x7fffffff, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "SQDST difference", 0xe201, 0, 0, 0x7fff, 0x8000, ST1_SXM,
      0, 0, 0xffff0000LL, 0x7fffffff, 1, 0 },
    { "DADD scalar", 0x5082, 0, 0, 0, 1, ST1_SXM,
      0x7fffffff, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "DSUB scalar", 0x5482, 0, 0, 0, 1, ST1_SXM,
      -0x80000000LL, 0, -0x80000001LL, -0x80000000LL, 1, 0 },
    { "DRSUB scalar", 0x5882, 0, 0, 0, 0, ST1_SXM,
      -0x80000000LL, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "DADST scalar", 0x5a82, 0, 1, 0x7fff, 0xffff, ST1_SXM,
      0, 0, 0x80010000LL, 0x7fffffff, 1, 0 },
    { "DSUBT scalar", 0x5c82, 0, 1, 0x8000, 0, ST1_SXM,
      0, 0, -0x80010001LL, -0x80000000LL, 1, 0 },
    { "MACP fractional product", 0x7882, 0x0400, 0, 0x8000, 0x8000, ST1_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 2, 0 },
    { "MACD fractional product B", 0x7b82, 0x0400, 0, 0x8000, 0x8000, ST1_FRCT,
      0, 0, 0x80000000LL, 0x7fffffff, 2, 1 },
    { "MPYA Smem", 0x3182, 0, 0, 0x8000, 0, ST1_FRCT,
      -0x80000000LL, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "MPYA T", 0xf58c, 0, 0x8000, 0, 0, ST1_FRCT,
      -0x80000000LL, 0, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "MACA Smem", 0x3582, 0, 0, 1, 0, 0,
      0x10000, 0x7fffffff, 0x80000000LL, 0x7fffffff, 1, 1 },
    { "MASA Smem", 0x3382, 0, 0, 1, 0, 0,
      0x10000, -0x80000000LL, -0x80000001LL, -0x80000000LL, 1, 1 },
    { "SQURA Smem", 0x3882, 0, 0, 1, 0, 0,
      0x7fffffff, 0, 0x80000000LL, 0x7fffffff, 1, 0 },
    { "SQURS Smem B", 0x3b82, 0, 0, 1, 0, 0,
      0, -0x80000000LL, -0x80000001LL, -0x80000000LL, 1, 1 },
    { "ADD F2 immediate", 0xf200, 1, 0, 0, 0, ST1_SXM,
      0, 0x7fffffff, 0x80000000LL, 0x7fffffff, 2, 0 },
    { "SUB F3 immediate", 0xf310, 1, 0, 0, 0, ST1_SXM,
      0, -0x80000000LL, -0x80000001LL, -0x80000000LL, 2, 1 },
    { "ADD F2 immediate16", 0xf260, 1, 0, 0, 0, ST1_SXM,
      0, 0x7fffffff, 0x8000ffffLL, 0x7fffffff, 2, 0 },
    { "ADD F1 immediate16", 0xf160, 1, 0, 0, 0, ST1_SXM,
      0x7fffffff, 0, 0x8000ffffLL, 0x7fffffff, 2, 1 },
    { "SUB F3 immediate16", 0xf361, 1, 0, 0, 0, ST1_SXM,
      0, -0x80000000LL, -0x80010000LL, -0x80000000LL, 2, 1 },
    { "ADD extended Smem", 0x6f82, 0x0c01, 0, 1, 0, ST1_SXM,
      0x7fffffff, 0, 0x80000001LL, 0x7fffffff, 2, 0 },
    { "SUB extended Smem B", 0x6f82, 0x0f21, 0, 1, 0, ST1_SXM,
      0, -0x80000000LL, -0x80000002LL, -0x80000000LL, 2, 1 },
};

int main(void)
{
    restored_guard_test();
    for (unsigned i = 0; i < sizeof vectors / sizeof *vectors; ++i) {
        const struct vector *v = &vectors[i];
        for (unsigned ovm = 0; ovm != 2; ++ovm) {
            C54xState s;
            memset(&s, 0, sizeof s);
            s.pc = 0x0100;
            s.prog[s.pc] = v->op;
            s.prog[s.pc + 1] = v->extension;
            s.ar[2] = 0x0200; s.ar[3] = 0x0300;
            s.data[0x0200] = v->x; s.data[0x0300] = v->y;
            s.data[0x0201] = v->y; /* Lmem high:low pair */
            s.prog[0x0400] = v->y; /* MACP/MACD program coefficient */
            s.a = v->a; s.b = v->b; s.t = v->t;
            uint16_t ov = v->dst_b ? ST0_OVB : ST0_OVA;
            uint16_t other = v->dst_b ? ST0_OVA : ST0_OVB;
            s.st0 = other; /* preserve the other accumulator's sticky flag */
            s.st1 = v->mode | (ovm ? ST1_OVM : 0);
            s.blob_loaded = s.running = true;
            int retired = c54x_run(&s, 1);
            int64_t got = v->dst_b ? s.b : s.a;
            int64_t want = ovm ? v->saturated : v->wide;
            ++checks;
            if (retired != 1 || s.pc != 0x0100 + v->words || got != want ||
                (s.st0 & (ov | other)) != (ov | other)) {
                ++failures;
                fprintf(stderr, "%s OVM=%u got=%lld want=%lld ST0=%04x PC=%04x\n",
                        v->name, ovm, (long long)got, (long long)want, s.st0, s.pc);
            }
            /* Ordinary non-overflowing operations preserve sticky OV flags.
             * Keep each encoding, but use neutral operands and immediates. */
            memset(&s, 0, sizeof s);
            s.pc = 0x100; s.prog[0x100] = v->op;
            s.prog[0x101] = (v->op & 0xff00) == 0x6f00 ? v->extension : 0;
            s.ar[2] = 0x200; s.ar[3] = 0x300;
            s.st0 = ST0_OVA | ST0_OVB;
            if ((v->op & 0xfe00) == 0x0e00) s.st0 |= ST0_C; /* no SUBB borrow */
            s.st1 = v->mode | (ovm ? ST1_OVM : 0);
            s.blob_loaded = s.running = true;
            ++checks;
            if (c54x_run(&s, 1) != 1 || (v->dst_b ? s.b : s.a) != 0 ||
                (s.st0 & (ST0_OVA | ST0_OVB)) != (ST0_OVA | ST0_OVB)) {
                ++failures;
                fprintf(stderr, "%s neutral sticky OV failed OVM=%u ST0=%04x\n", v->name, ovm, s.st0);
            }
        }
    }
    /* RND has no documented OV/C output; SAT explicitly writes OV, even
     * clearing an old flag for an in-range value (SPRU172C 4-142,4-154). */
    for (unsigned dst = 0; dst != 2; ++dst) {
        C54xState s;
        memset(&s, 0, sizeof s);
        s.pc = 0x0100;
        s.prog[0x100] = 0xf49f | (dst << 8);
        s.a = 0x7fffffff; s.st1 = ST1_OVM; s.st0 = ST0_C;
        s.blob_loaded = s.running = true;
        ++checks;
        if (c54x_run(&s, 1) != 1 || (dst ? s.b : s.a) != 0x7fffffff || s.st0 != ST0_C)
            ++failures;
        const int64_t input[] = { 0x7123456789LL, -0x7edcba988LL, 0x123456 };
        const int64_t want[] = { 0x7fffffff, -0x80000000LL, 0x123456 };
        for (unsigned n = 0; n != 3; ++n) {
            s.pc = 0x0100; s.prog[0x100] = 0xf483 | (dst << 8);
            if (dst) s.b = input[n]; else s.a = input[n];
            s.st0 = ST0_C | ST0_OVA | ST0_OVB;
            uint16_t flag = dst ? ST0_OVB : ST0_OVA;
            ++checks;
            if (c54x_run(&s, 1) != 1 || (dst ? s.b : s.a) != want[n] ||
                !!(s.st0 & flag) != (n != 2) || !(s.st0 & ST0_C)) ++failures;
        }
        /* LD #lk,16 has only a destination field (bit8), unlike ADD/SUB.
         * In particular F162 must not inherit ADD's bit9 source selector. */
        s.pc = 0x100; s.prog[0x100] = 0xf062 | (dst << 8);
        s.prog[0x101] = 0x1234; s.a = 0x1111; s.b = 0x2222;
        s.st0 = ST0_C; s.st1 = ST1_SXM | ST1_OVM;
        ++checks;
        if (c54x_run(&s, 1) != 1 || s.pc != 0x102 ||
            (dst ? s.b : s.a) != 0x12340000 ||
            (dst ? s.a : s.b) != (dst ? 0x1111 : 0x2222) || s.st0 != ST0_C) {
            ++failures;
            fprintf(stderr, "LD immediate16 dst=%u A=%lld B=%lld\n", dst,
                    (long long)s.a, (long long)s.b);
        }
    }
    printf("C54x OVM: %u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}
