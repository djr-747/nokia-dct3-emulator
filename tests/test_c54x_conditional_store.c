/* TI SPRU172C 4-152, 4-165, 4-186: four distinct conditional-store sources.
 * Retire real instructions, with independent condition/source/address checks.
 * The ROM6 noise estimator uses SACCD A and STRCD in its level/root routines. */
#include "calypso_c54x.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static unsigned checks, failures;

static int condition(unsigned cc, int64_t a, int64_t b)
{
    int64_t v = (cc & 8) ? b : a;
    switch (cc & 7) {
    case 2: return v >= 0;
    case 3: return v < 0;
    case 4: return v != 0;
    case 5: return v == 0;
    case 6: return v > 0;
    case 7: return v <= 0;
    default: return 0;
    }
}

static void matrix(void)
{
    static const int64_t values[][2] = {
        { -0x23456789aLL, 0x3456789abLL }, { -1, 0 }, { 0, -0x23456789aLL },
        { 0, 0 }, { 0x3456789abLL, -1 }, { 1, 0x3456789abLL },
    };
    static const unsigned conditions[] = { 2, 3, 4, 5, 6, 7, 10, 11, 12, 13, 14, 15 };
    for (unsigned source = 0; source < 4; ++source) {
    for (unsigned ci = 0; ci < sizeof conditions / sizeof *conditions; ++ci) {
    for (unsigned vi = 0; vi < sizeof values / sizeof *values; ++vi) {
    for (unsigned mode = 0; mode < 4; ++mode) {
        C54xState s;
        memset(&s, 0, sizeof s);
        unsigned ar = 2 + (ci % 4), cc = conditions[ci];
        s.pc = 0x100; s.prog[0x100] = (uint16_t)(0x9c00 | (source << 8) |
            (mode << 6) | ((ar - 2) << 4) | cc);
        s.ar[ar] = 0x207; s.ar[0] = 2; s.bk = 8;
        s.a = values[vi][0]; s.b = values[vi][1]; s.t = 0x4321; s.brc = 0x7654;
        s.st0 = ST0_C | ST0_TC | ST0_OVA | ST0_OVB;
        s.st1 = ST1_SXM | ST1_OVM;
        s.data[0x207] = 0xa55a;
        s.blob_loaded = s.running = true;
        uint16_t selected = source == 0 ? s.t : source == 1 ? s.brc :
            (uint16_t)((uint64_t)(source == 2 ? s.a : s.b) >> 16);
        uint16_t want = condition(cc, s.a, s.b) ? selected : 0xa55a;
        uint16_t want_ar = mode == 1 ? 0x206 : mode == 2 ? 0x208 : mode == 3 ? 0x201 : 0x207;
        ++checks;
        if (c54x_run(&s, 1) != 1 || s.pc != 0x101 || s.data[0x207] != want ||
            s.ar[ar] != want_ar || s.a != values[vi][0] || s.b != values[vi][1] ||
            s.t != 0x4321 || s.brc != 0x7654 || s.st1 != (ST1_SXM | ST1_OVM) ||
            s.st0 != (ST0_C | ST0_TC | ST0_OVA | ST0_OVB)) {
            if (++failures <= 12)
                fprintf(stderr, "conditional store op=%04x got=%04x want=%04x AR%u=%04x want=%04x\n",
                        s.prog[0x100], s.data[0x207], want, ar, s.ar[ar], want_ar);
        }
    }
    }
    }
    }
}

static void shifted_sources(void)
{
    /* Source B is deliberately different. ASM is a signed 5-bit field.
     * OVM must not clip an accumulator store, nor shift T or BRC stores. */
    static const struct { int shift; uint16_t a, b; } vectors[] = {
        { -16, 0x0002, 0xfffd }, { -1, 0x1a2b, 0xd4c3 },
        { 0, 0x3456, 0xa987 }, { 1, 0x68ac, 0x530e }, { 15, 0x3c4d, 0x8eca },
    };
    for (unsigned i = 0; i < sizeof vectors / sizeof *vectors; ++i) {
    for (unsigned source = 0; source < 4; ++source) {
    for (unsigned ovm = 0; ovm < 2; ++ovm) {
        C54xState s;
        memset(&s, 0, sizeof s);
        s.pc = 0x100; s.prog[0x100] = (uint16_t)(0x9c06 | (source << 8)); /* AGT */
        s.a = 0x23456789aLL; s.b = -0x25678e26bLL; s.t = 0x4321; s.brc = 0x7654;
        s.ar[2] = 0x200; s.st0 = ST0_TC | ST0_C;
        s.st1 = (vectors[i].shift & 31) | ST1_SXM | (ovm ? ST1_OVM : 0);
        uint16_t before_st1 = s.st1;
        s.blob_loaded = s.running = true;
        uint16_t want = source == 0 ? s.t : source == 1 ? s.brc :
            source == 2 ? vectors[i].a : vectors[i].b;
        ++checks;
        if (c54x_run(&s, 1) != 1 || s.data[0x200] != want ||
            s.st0 != (ST0_TC | ST0_C) || s.st1 != before_st1) {
            if (++failures <= 12)
                fprintf(stderr, "conditional store source=%u ASM=%d OVM=%u got=%04x want=%04x\n",
                        source, vectors[i].shift, ovm, s.data[0x200], want);
        }
    }
    }
    }
}

int main(void)
{
    matrix();
    shifted_sources();
    printf("c54x conditional stores: %u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}
