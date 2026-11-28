/* Speech-path C54x arithmetic regressions.
 *
 * Owns focused executable cases derived from the resident GSM-FR decoder and
 * TI SPRU172C. Must not own RF, BTS, codec scheduling, or host-audio policy.
 */
#include "calypso_c54x.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* SPRU172C's scalar MAC/MAS family uses bit 10 for add/subtract, bit 9 for
 * result rounding, and bit 8 for the destination accumulator.  MACR at
 * resident PC 0x8497 is in the GSM-FR synthesis loop, so a family mask that
 * aliases 0x2Axx to subtracting MAC corrupts every decoded speech frame even
 * though channel decoding and CRC acceptance remain valid. */
static int scalar_mac_mas_family_test(void)
{
    static const struct {
        uint16_t op;
        int64_t want_a;
        int64_t want_b;
        const char *name;
    } cases[] = {
        { 0x2885u, 0x00019000LL, 0x00018000LL, "MAC A" },
        { 0x2985u, 0x00018000LL, 0x00019000LL, "MAC B" },
        { 0x2a85u, 0x00020000LL, 0x00018000LL, "MACR A" },
        { 0x2b85u, 0x00018000LL, 0x00020000LL, "MACR B" },
        { 0x2c85u, 0x00017000LL, 0x00018000LL, "MAS A" },
        { 0x2d85u, 0x00018000LL, 0x00017000LL, "MAS B" },
        { 0x2e85u, 0x00010000LL, 0x00018000LL, "MASR A" },
        { 0x2f85u, 0x00018000LL, 0x00010000LL, "MASR B" },
    };

    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        C54xState s;

        memset(&s, 0, sizeof s);
        s.prog[0x0100u] = cases[i].op;
        s.pc = 0x0100u;
        s.ar[5] = 0x0200u;
        s.data[0x0200u] = 1u;
        s.t = 0x1000u;
        s.a = 0x00018000LL;
        s.b = 0x00018000LL;
        s.blob_loaded = true;
        s.running = true;
        if (c54x_run(&s, 1) != 1 || s.pc != 0x0101u ||
            s.a != cases[i].want_a || s.b != cases[i].want_b) {
            fprintf(stderr,
                    "%s scalar-family mismatch pc=%04x A=%010llx B=%010llx\n",
                    cases[i].name, (uint16_t)s.pc,
                    (unsigned long long)(s.a & 0xffffffffffLL),
                    (unsigned long long)(s.b & 0xffffffffffLL));
            return 1;
        }
    }
    return 0;
}

/* The GSM-FR decoder sets OVM before its first dual-memory ADD at PC 0x8482.
 * Signed 32-bit overflow must latch the destination overflow flag and clamp
 * the accumulator instead of preserving a guard-bit result outside Q31. */
static int dual_add_sub_ovm_test(void)
{
    static const struct {
        uint16_t op;
        uint16_t x;
        uint16_t y;
        uint16_t st1;
        int64_t want_a;
        int64_t want_b;
        uint16_t want_ov;
        const char *name;
    } cases[] = {
        { 0xa001u, 0x7fffu, 0x7fffu, ST1_OVM,
          0x7fffffffLL, 0x2222, ST0_OVA, "dual ADD positive overflow" },
        { 0xa101u, 0x8000u, 0x8000u, ST1_OVM | ST1_SXM,
          0x1111, -0x80000000LL, ST0_OVB, "dual ADD negative overflow" },
        { 0xa201u, 0x7fffu, 0x8000u, ST1_OVM | ST1_SXM,
          0x7fffffffLL, 0x2222, ST0_OVA, "dual SUB positive overflow" },
        { 0xa301u, 0x8000u, 0x7fffu, ST1_OVM | ST1_SXM,
          0x1111, -0x80000000LL, ST0_OVB, "dual SUB negative overflow" },
    };

    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        C54xState s;

        memset(&s, 0, sizeof s);
        s.prog[0x0100u] = cases[i].op;
        s.pc = 0x0100u;
        s.ar[2] = 0x0200u;
        s.ar[3] = 0x0201u;
        s.data[0x0200u] = cases[i].x;
        s.data[0x0201u] = cases[i].y;
        s.a = 0x1111;
        s.b = 0x2222;
        s.st1 = cases[i].st1;
        s.blob_loaded = true;
        s.running = true;
        if (c54x_run(&s, 1) != 1 || s.pc != 0x0101u ||
            s.a != cases[i].want_a || s.b != cases[i].want_b ||
            (s.st0 & cases[i].want_ov) == 0u) {
            fprintf(stderr,
                    "%s mismatch pc=%04x A=%010llx B=%010llx ST0=%04x\n",
                    cases[i].name, (uint16_t)s.pc,
                    (unsigned long long)(s.a & 0xffffffffffLL),
                    (unsigned long long)(s.b & 0xffffffffffLL), s.st0);
            return 1;
        }
    }
    return 0;
}

/* Parallel ST stores the selected accumulator's ASM-shifted high word.  The
 * GSM-FR RPE reconstruction executes CB2C at PC 0x8504 after loading a
 * frame-dependent ASM; dropping that shift corrupts every 40-sample
 * subframe before long-term and short-term synthesis. */
static int parallel_store_asm_test(void)
{
    C54xState s;

    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0xcb2cu; /* ST B,*AR2+0% || LD *AR4,B */
    s.pc = 0x0100u;
    s.ar[0] = 1u;
    s.ar[2] = 0x0200u;
    s.ar[4] = 0x0300u;
    s.bk = 8u;
    s.data[0x0300u] = 0x7777u;
    s.b = 0x00012345LL;
    s.st1 = 1u; /* ASM=+1 */
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 || s.pc != 0x0101u ||
        s.data[0x0200u] != 0x0002u || s.ar[2] != 0x0201u ||
        s.b != 0x77770000LL) {
        fprintf(stderr,
                "parallel ST ASM mismatch pc=%04x data=%04x AR2=%04x B=%010llx\n",
                (uint16_t)s.pc, s.data[0x0200u], s.ar[2],
                (unsigned long long)(s.b & 0xffffffffffLL));
        return 1;
    }
    return 0;
}

/* SPRU172C's ST||MACR and ST||MASR forms round the complete accumulator
 * result, then clear bits 15:0.  Rounding the product before the add/subtract
 * is observably different and corrupts the ROM6 traffic filter accumulator:
 * resident 0xDD99 is ST A,*AR3+ || MASR *AR3+,B, whose B result is later
 * stored by resident 0xD2FD.  Use TI's published worked values so this cannot
 * regress into a decoder-specific self-consistency test. */
static int parallel_store_macr_masr_rounding_test(void)
{
    static const struct {
        uint16_t op;
        int64_t want_b;
        uint16_t want_ar4;
        uint16_t want_ar5;
        const char *name;
    } cases[] = {
        { 0xd536u,  0x00010d0000LL, 0x01ffu, 0x0300u, "ST||MACR" },
        { 0xddbau, -0x00010c0000LL, 0x0201u, 0x0301u, "ST||MASR" },
    };

    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        C54xState s;

        memset(&s, 0, sizeof s);
        s.prog[0x0100u] = cases[i].op;
        s.pc = 0x0100u;
        s.ar[4] = 0x0200u;
        s.ar[5] = 0x0300u;
        s.data[0x0300u] = 0x4321u;
        s.a = 0x00111111LL;
        s.b = 0x00001111LL;
        s.t = 0x0400u;
        s.st1 = 5u; /* ASM=5, FRCT=0. */
        s.blob_loaded = true;
        s.running = true;
        if (c54x_run(&s, 1) != 1 || s.pc != 0x0101u ||
            s.data[0x0200u] != 0x0222u ||
            s.ar[4] != cases[i].want_ar4 || s.ar[5] != cases[i].want_ar5 ||
            s.b != cases[i].want_b) {
            fprintf(stderr,
                    "%s rounding mismatch pc=%04x data=%04x AR4=%04x "
                    "AR5=%04x B=%010llx\n",
                    cases[i].name, (uint16_t)s.pc, s.data[0x0200u],
                    s.ar[4], s.ar[5],
                    (unsigned long long)(s.b & 0xffffffffffLL));
            return 1;
        }
    }
    return 0;
}

/* MVDD is E500/FF00. F6F6 is not a dual-memory move in TI's catalog; it was
 * observed after the 3310 answer boundary and used to copy AR7's word through
 * AR6 while decrementing both pointers. Unknown words must not fabricate
 * memory traffic or auxiliary-register updates. */
static int unknown_f6_word_has_no_mvdd_effect_test(void)
{
    C54xState s;

    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0xf6f6u;
    s.pc = 0x0100u;
    s.ar[6] = 0x0200u;
    s.ar[7] = 0x0300u;
    s.data[0x0200u] = 0x1111u;
    s.data[0x0300u] = 0x2222u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) != 1 || s.pc != 0x0101u ||
        s.ar[6] != 0x0200u || s.ar[7] != 0x0300u ||
        s.data[0x0200u] != 0x1111u || s.data[0x0300u] != 0x2222u) {
        fprintf(stderr,
                "unknown F6F6 fabricated MVDD effect pc=%04x AR6=%04x "
                "AR7=%04x d200=%04x d300=%04x\n",
                (uint16_t)s.pc, s.ar[6], s.ar[7], s.data[0x0200u],
                s.data[0x0300u]);
        return 1;
    }
    return 0;
}

/* The resident GSM-FR synthesis loop leaves OVM set while executing the
 * register ADD/SUB-with-shift forms at PCs 0x8484 and 0x8499.  Their results
 * must latch the destination overflow bit and clamp at the signed Q31 limit. */
static int accumulator_shift_add_sub_ovm_test(void)
{
    static const struct {
        uint16_t op;
        int64_t a;
        int64_t b;
        int64_t want_a;
        const char *name;
    } cases[] = {
        { 0xf621u,  0x007fffffffLL, -1,          0x007fffffffLL,
          "SUB shifted positive overflow" },
        { 0xf621u, -0x0080000000LL,  1,         -0x0080000000LL,
          "SUB shifted negative overflow" },
        { 0xf400u,  0x0040000000LL,  0,          0x007fffffffLL,
          "ADD shifted positive overflow" },
        { 0xf400u, -0x0040000001LL,  0,         -0x0080000000LL,
          "ADD shifted negative overflow" },
    };

    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        C54xState s;

        memset(&s, 0, sizeof s);
        s.prog[0x0100u] = cases[i].op;
        s.pc = 0x0100u;
        s.a = cases[i].a;
        s.b = cases[i].b;
        s.st1 = ST1_OVM;
        s.blob_loaded = true;
        s.running = true;
        if (c54x_run(&s, 1) != 1 || s.pc != 0x0101u ||
            s.a != cases[i].want_a || (s.st0 & ST0_OVA) == 0u) {
            fprintf(stderr,
                    "%s mismatch pc=%04x A=%010llx ST0=%04x\n",
                    cases[i].name, (uint16_t)s.pc,
                    (unsigned long long)(s.a & 0xffffffffffLL), s.st0);
            return 1;
        }
    }
    return 0;
}

/* SPRU307A's LD src[,SHIFT][,dst] encoding makes F640 LD B,0,A.
 * The zero shift copies the full signed 40-bit accumulator in one word. */
static int accumulator_load_b_zero_a_test(void)
{
    static const struct {
        int64_t b;
        int64_t want_a;
    } cases[] = {
        { 0x003027acLL,  0x003027acLL },
        { 0x8000000000LL, -0x8000000000LL },
    };

    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        C54xState s;

        memset(&s, 0, sizeof s);
        s.prog[0x0100u] = 0xf640u;
        s.pc = 0x0100u;
        s.a = 0x0012345678LL;
        s.b = cases[i].b;
        s.blob_loaded = true;
        s.running = true;
        if (c54x_run(&s, 1) != 1 || s.pc != 0x0101u ||
            s.a != cases[i].want_a || s.b != cases[i].b) {
            fprintf(stderr,
                    "LD B,0,A mismatch pc=%04x A=%010llx B=%010llx\n",
                    (uint16_t)s.pc,
                    (unsigned long long)(s.a & 0xffffffffffLL),
                    (unsigned long long)(s.b & 0xffffffffffLL));
            return 1;
        }
    }
    return 0;
}

/* SPRU172C 4-87/4-89 + tic54x-opc: 0x78xx-0x79xx is MACP and 0x7Axx-0x7Bxx is
 * MACD (both 2 words: opcode + pmad; +1 for long Smem), NOT 1-word STH.
 * The 0x7800 STH catch-all misdecodes MACD 0x7BD7 (STH B,*AR7+%) and fabricates
 * a store of B-high to the Smem address: with stale AR7=0 that is MMR_IMR=0,
 * parking the core in IDLE forever (3310 MT TCH-era stall, reason 104). */
static int macd_macp_pmad_decode_test(void)
{
    /* Case A: exact field repro — MACD *AR7+%, pmad, B with stale AR7=0. */
    {
        C54xState s;

        memset(&s, 0, sizeof s);
        s.prog[0x0100u] = 0x7BD7u;   /* MACD Smem=0xD7 (*AR7+0% circ), src=B */
        s.prog[0x0101u] = 0x0200u;   /* pmad */
        s.prog[0x0200u] = 0x1234u;   /* coefficient */
        /* Stale AR7=0: Smem read hits MMR_IMR, so Xmem is 0x53FF exactly as
         * real silicon would read it — the regression is the STORE, not the
         * read. B = 0x53FF * 0x1234 = 0x5F8FDCC. The delay move targets
         * address 1 = MMR_IFR (write-1-to-clear swallows it, same as
         * silicon), so data[1] RAM stays 0x0066. */
        s.data[0x0000u] = 0x0055u;
        s.data[0x0001u] = 0x0066u;   /* delay-move target sentinel */
        s.ar[7] = 0x0000u;           /* stale pointer, as in the field stall */
        s.b = 0LL;
        s.imr = 0x53FFu;
        s.pc = 0x0100u;
        s.blob_loaded = true;
        s.running = true;
        if (c54x_run(&s, 1) != 1 || s.pc != 0x0102u) {
            fprintf(stderr,
                    "MACD length mismatch pc=%04x (want 0102)\n",
                    (uint16_t)s.pc);
            return 1;
        }
        if (s.imr != 0x53FFu) {
            fprintf(stderr, "MACD fabricated MMR store imr=%04x\n", s.imr);
            return 1;
        }
        if (s.b != 0x5F8FDCCLL || s.t != 0x53FFu) {
            fprintf(stderr,
                    "MACD accumulate mismatch B=%010llx T=%04x (want B=5F8FDCC T=53FF)\n",
                    (unsigned long long)(s.b & 0xffffffffffLL), s.t);
            return 1;
        }
        if (s.data[0x0001u] != 0x0066u || s.ar[7] != 0x0001u ||
            s.data[0x0000u] != 0x0055u || s.par != 0x0200u) {
            fprintf(stderr,
                    "MACD delay-move mismatch d0=%04x d1=%04x ar7=%04x par=%04x\n",
                    s.data[0x0000u], s.data[0x0001u], s.ar[7], s.par);
            return 1;
        }
    }
    /* Case A2: clean pointer — textbook MACD semantics. */
    {
        C54xState s;

        memset(&s, 0, sizeof s);
        s.prog[0x0100u] = 0x7BD7u;   /* MACD *AR7+0% circ, src=B */
        s.prog[0x0101u] = 0x0200u;   /* pmad */
        s.prog[0x0200u] = 0x1234u;
        s.data[0x0200u] = 0x0055u;
        s.data[0x0201u] = 0x0066u;
        s.ar[7] = 0x0200u;
        s.b = 0LL;
        s.imr = 0x53FFu;
        s.pc = 0x0100u;
        s.blob_loaded = true;
        s.running = true;
        if (c54x_run(&s, 1) != 1 || s.pc != 0x0102u || s.imr != 0x53FFu) {
            fprintf(stderr, "MACD clean length/store mismatch pc=%04x imr=%04x\n",
                    (uint16_t)s.pc, s.imr);
            return 1;
        }
        if (s.b != 0x60B44LL || s.t != 0x0055u ||
            s.data[0x0201u] != 0x0055u || s.ar[7] != 0x0201u ||
            s.par != 0x0200u) {
            fprintf(stderr,
                    "MACD clean mismatch B=%010llx T=%04x d201=%04x ar7=%04x par=%04x\n",
                    (unsigned long long)(s.b & 0xffffffffffLL), s.t,
                    s.data[0x0201u], s.ar[7], s.par);
            return 1;
        }
    }
    /* Case B: MACP direct form has no delay move and leaves data alone. */
    {
        C54xState s;

        memset(&s, 0, sizeof s);
        s.prog[0x0100u] = 0x7905u;   /* MACP Smem=dma 0x05 direct, src=B */
        s.prog[0x0101u] = 0x0200u;   /* pmad */
        s.prog[0x0200u] = 0x1234u;
        s.data[0x0105u] = 0x0055u;
        s.data[0x0106u] = 0x0066u;   /* must stay untouched (no D move) */
        s.st0 = 0x0002u;             /* DP=2 -> Smem addr 0x105 */
        s.b = 0x770000LL;
        s.imr = 0x53FFu;
        s.pc = 0x0100u;
        s.blob_loaded = true;
        s.running = true;
        if (c54x_run(&s, 1) != 1 || s.pc != 0x0102u || s.imr != 0x53FFu) {
            fprintf(stderr, "MACP length/store mismatch pc=%04x imr=%04x\n",
                    (uint16_t)s.pc, s.imr);
            return 1;
        }
        if (s.b != 0x7D0B44LL || s.t != 0x0055u ||
            s.data[0x0106u] != 0x0066u || s.par != 0x0200u) {
            fprintf(stderr,
                    "MACP mismatch B=%010llx T=%04x d106=%04x par=%04x\n",
                    (unsigned long long)(s.b & 0xffffffffffLL), s.t,
                    s.data[0x0106u], s.par);
            return 1;
        }
    }
    return 0;
}

int c54x_parallel_add_sub_test(void);

int c54x_speech_arithmetic_test(void)
{
    if (c54x_parallel_add_sub_test() != 0)
        return 1;
    if (scalar_mac_mas_family_test() != 0)
        return 1;
    if (macd_macp_pmad_decode_test() != 0)
        return 1;
    if (dual_add_sub_ovm_test() != 0)
        return 1;
    if (parallel_store_asm_test() != 0)
        return 1;
    if (parallel_store_macr_masr_rounding_test() != 0)
        return 1;
    if (unknown_f6_word_has_no_mvdd_effect_test() != 0)
        return 1;
    if (accumulator_shift_add_sub_ovm_test() != 0)
        return 1;
    return accumulator_load_b_zero_a_test();
}
