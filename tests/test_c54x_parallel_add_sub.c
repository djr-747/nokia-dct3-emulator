/* Parallel ST||ADD/SUB arithmetic and pre-store regressions.
 * Owns TI SPRU172C pp.4-177/4-185 vectors and accumulator/status routing.
 * Must not own firmware, RF service, DSP scheduling, or audio policy. */
#include "calypso_c54x.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

int c54x_parallel_add_sub_test(void)
{
    /* dst_ in both TI operations means the accumulator opposite dst.
     * The ADD example's A-after column has a one-nibble typo; the operation
     * and its B-after value agree on the original A as the addend.
     * Source: https://www.ti.com/lit/ug/spru172c/spru172c.pdf */
    static const struct {
        const char *name;
        uint16_t op, x, st1, y, want_y, want_x, want_store, want_flags;
        int64_t a, b, want_a, want_b;
    } cases[] = {
        { "TI ST||ADD", 0xc1f1, 0x8001, ST1_SXM | 1, 0x0200, 0x0200,
          0x0302, 0x0842, ST0_C | ST0_OVB,
          -0x7bdef000LL, 0x1111, -0x7bdef000LL, -0xfbddf000LL },
        { "TI ST||SUB", 0xc5f5, 0x8001, ST1_SXM | 1, 0x01ff, 0x01fe,
          0x0302, 0x0842, 0,
          -0x7bdf0000LL, 0x10000001, -0x7bdf0000LL, -0x04200000LL },
        { "ADD into stored A", 0xc089, 0x0033, 0, 0x0200, 0x0201,
          0x0301, 0x1111, 0,
          0x11110000, 0x22220000, 0x22550000, 0x22220000 },
        { "ADD into stored B", 0xc389, 0x0033, 0, 0x0200, 0x0201,
          0x0301, 0x2222, 0,
          0x11110000, 0x22220000, 0x11110000, 0x11440000 },
        { "SUB into stored A", 0xc489, 0x0033, 0, 0x0200, 0x0201,
          0x0301, 0x1111, 0,
          0x11110000, 0x22220000, -0x21ef0000, 0x22220000 },
        { "SUB into stored B", 0xc789, 0x0033, 0, 0x0200, 0x0201,
          0x0301, 0x2222, 0,
          0x11110000, 0x22220000, 0x11110000, -0x10de0000 },
        { "ADD positive OVM", 0xc089, 1, ST1_OVM, 0x0200, 0x0201,
          0x0301, 0x1111, ST0_OVA,
          0x11110000, 0x7fffffff, 0x7fffffff, 0x7fffffff },
        { "ADD negative OVM", 0xc089, 0xffff, ST1_OVM | ST1_SXM,
          0x0200, 0x0201, 0x0301, 0x1111, ST0_OVA | ST0_C,
          0x11110000, -0x80000000LL, -0x80000000LL, -0x80000000LL },
        { "SUB positive OVM", 0xc489, 0x7fff, ST1_OVM | ST1_SXM,
          0x0200, 0x0201, 0x0301, 0x1111, ST0_OVA,
          0x11110000, -0x80000000LL, 0x7fffffff, -0x80000000LL },
        { "SUB negative OVM", 0xc489, 0x8000, ST1_OVM | ST1_SXM,
          0x0200, 0x0201, 0x0301, 0x1111, ST0_OVA | ST0_C,
          0x11110000, 0x10000, -0x80000000LL, 0x10000 },
        { "ADD carry", 0xc089, 1, 0, 0x0200, 0x0201,
          0x0301, 0x1111, ST0_C,
          0x11110000, -1, 0xffff, -1 },
        { "SUB borrow", 0xc489, 1, 0, 0x0200, 0x0201,
          0x0301, 0x1111, 0,
          0x11110000, 0x10001, -1, 0x10001 },
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        C54xState s;
        unsigned xar = ((cases[i].op >> 4) & 3u) + 2u;
        memset(&s, 0, sizeof s);
        s.prog[0x0100] = cases[i].op;
        s.pc = 0x0100;
        s.ar[0] = 2;
        s.ar[xar] = 0x0300;
        s.ar[3] = cases[i].y;
        s.bk = 8;
        s.a = cases[i].a;
        s.b = cases[i].b;
        s.st0 = ST0_TC | ST0_C;
        s.st1 = cases[i].st1;
        s.data[0x0300] = cases[i].x;
        s.blob_loaded = true;
        s.running = true;
        if (c54x_run(&s, 1) != 1 || s.pc != 0x0101 ||
            s.a != cases[i].want_a || s.b != cases[i].want_b ||
            s.data[cases[i].y] != cases[i].want_store ||
            s.ar[3] != cases[i].want_y || s.ar[xar] != cases[i].want_x ||
            (s.st0 & (ST0_TC | ST0_C | ST0_OVA | ST0_OVB)) !=
                (ST0_TC | cases[i].want_flags)) {
            fprintf(stderr, "%s: A=%010llx B=%010llx store=%04x "
                    "ARx=%04x AR3=%04x ST0=%04x\n", cases[i].name,
                    (unsigned long long)(s.a & 0xffffffffffLL),
                    (unsigned long long)(s.b & 0xffffffffffLL),
                    s.data[cases[i].y], s.ar[xar], s.ar[3], s.st0);
            return 1;
        }
    }
    return 0;
}
