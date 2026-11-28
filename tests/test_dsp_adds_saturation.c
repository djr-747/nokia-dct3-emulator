/* TI SPRU172C 4-10: ADDS zero-extends Smem, honours OVM, and updates C/OV.
 * ROM6's spectral synthesis uses ADDS after LD Smem,TS to round and clamp
 * a wide intermediate before STH. Test the ISA without any handset state. */
#include "calypso_c54x.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static unsigned checks, failures;

static void check_add(int dst_b, int sxm, int ovm, int64_t before,
                       uint16_t memory, int carry_in, int64_t want,
                       int carry_out, int overflow, const char *label)
{
    C54xState s;
    uint16_t selected_ov = dst_b ? ST0_OVB : ST0_OVA;
    uint16_t other_ov = dst_b ? ST0_OVA : ST0_OVB;
    memset(&s, 0, sizeof s);
    s.pc = 0x0100;
    s.prog[s.pc] = (uint16_t)(0x0285u | (dst_b ? 0x0100u : 0u));
    s.ar[5] = 0x0200;
    s.data[0x0200] = memory;
    s.a = dst_b ? 0x13579 : before;
    s.b = dst_b ? before : 0x2468;
    s.st0 = (uint16_t)(other_ov | (carry_in ? ST0_C : 0));
    s.st1 = (uint16_t)((sxm ? ST1_SXM : 0) | (ovm ? ST1_OVM : 0));
    s.blob_loaded = s.running = true;
    int retired = c54x_run(&s, 1);
    int64_t got = dst_b ? s.b : s.a;
    ++checks;
    if (retired != 1 || s.pc != 0x0101 || got != want ||
        !!(s.st0 & ST0_C) != carry_out ||
        !!(s.st0 & selected_ov) != overflow || !(s.st0 & other_ov) ||
        (dst_b ? s.a != 0x13579 : s.b != 0x2468)) {
        ++failures;
        fprintf(stderr, "ADDS %s dst=%c SXM=%d OVM=%d got=%lld want=%lld C=%u OV=%u\n",
                label, dst_b ? 'B' : 'A', sxm, ovm,
                (long long)got, (long long)want,
                !!(s.st0 & ST0_C), !!(s.st0 & selected_ov));
    }
}

static void check_rounding_sequence(int16_t input, uint16_t want)
{
    C54xState s;
    memset(&s, 0, sizeof s);
    s.pc = 0x0100;
    s.prog[0x0100] = 0x14b2; /* LD *AR2+0,TS,A */
    s.prog[0x0101] = 0x0242; /* ADDS DP+42,A */
    s.prog[0x0102] = 0x8293; /* STH A,*AR3+ */
    s.ar[0] = 2;
    s.ar[2] = 0x0200;
    s.ar[3] = 0x0300;
    s.t = 23;
    s.st0 = 0x0062; /* DP+42 addresses 0x3142. */
    s.st1 = ST1_SXM | ST1_OVM;
    s.data[0x0200] = (uint16_t)input;
    s.data[0x3142] = 0x8000;
    s.blob_loaded = s.running = true;
    ++checks;
    if (c54x_run(&s, 3) != 3 || s.pc != 0x0103 ||
        s.data[0x0300] != want || s.ar[2] != 0x0202 ||
        s.ar[3] != 0x0301) {
        ++failures;
        fprintf(stderr, "ADDS rounding input=%d output=%04x want=%04x\n",
                input, s.data[0x0300], want);
    }
}

int main(void)
{
    for (int dst = 0; dst < 2; ++dst) {
        for (int sxm = 0; sxm < 2; ++sxm) {
            check_add(dst, sxm, 0, 3, 0xf006, 1, 0xf009, 0, 0,
                      "TI unsigned example");
            check_add(dst, sxm, 0, -1, 1, 0, 0, 1, 0, "bit32 carry");
            check_add(dst, sxm, 1, 0x7fffffffLL, 1, 1,
                      0x7fffffffLL, 0, 1, "positive saturation");
            check_add(dst, sxm, 0, 0x7fffffffLL, 1, 1,
                      0x80000000LL, 0, 1, "wide overflow retained");
            check_add(dst, sxm, 1, 0x0096000000LL, 0x8000, 1,
                      0x7fffffffLL, 0, 1, "positive guard bits");
            check_add(dst, sxm, 1, -0x0096000000LL, 0x8000, 1,
                      -0x80000000LL, 0, 1, "negative guard bits");
            check_add(dst, sxm, 1, -0x80000000LL, 0xffff, 1,
                      -0x7fff0001LL, 0, 0, "unsigned negative accumulator");
        }
    }
    check_rounding_sequence(300, 0x7fff);
    check_rounding_sequence(-300, 0x8000);
    check_rounding_sequence(127, 0x3f80);
    check_rounding_sequence(-127, 0xc080);
    printf("ADDS saturation: %u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}
