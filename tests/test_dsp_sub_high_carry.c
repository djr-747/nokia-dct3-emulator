/* Focused ROM6 regression for SUB Smem,16 carry semantics.
 * TI SPRU172C p.4-188 and SPRU131G Table 4-1 define this syntax to clear C
 * only when the 32-bit ALU subtraction borrows; otherwise C is preserved.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "calypso_c54x.h"

#define TEST_PC  UINT16_C(0xE700)
#define DATA_PC  UINT16_C(0x0200)
#define NOP      UINT16_C(0xF495)

typedef struct sub_result {
    int64_t a;
    int64_t b;
    uint16_t st0;
} SubResult;

static unsigned g_pass;
static unsigned g_fail;

#define CHECK(label, condition) do { \
    if (condition) { \
        g_pass++; \
    } else { \
        g_fail++; \
        printf("  FAIL %s\n", label); \
    } \
} while (0)

static SubResult
run_sub(uint16_t opcode, int64_t a, int64_t b, uint16_t smem, int carry)
{
    C54xState *s = c54x_init();
    SubResult result;

    if (s == NULL) {
        printf("  FATAL: c54x_init returned NULL\n");
        exit(2);
    }
    c54x_reset(s);
    s->prog[TEST_PC] = opcode;
    s->prog[(uint16_t)(TEST_PC + 1u)] = NOP;
    s->ar[6] = DATA_PC;
    s->data[DATA_PC] = smem;
    s->a = a;
    s->b = b;
    s->st1 |= ST1_SXM;
    if (carry)
        s->st0 |= ST0_C;
    else
        s->st0 &= (uint16_t)~ST0_C;
    c54x_set_initial_pc(s, TEST_PC);
    c54x_run(s, 1);

    result.a = s->a;
    result.b = s->b;
    result.st0 = s->st0;
    free(s);
    return result;
}

static void
check_result(const char *name, SubResult result,
             int64_t want_a, int64_t want_b, int want_c)
{
    char label[112];
    (void)snprintf(label, sizeof label, "%s accumulator result", name);
    CHECK(label, result.a == want_a && result.b == want_b);
    (void)snprintf(label, sizeof label, "%s carry", name);
    CHECK(label, !!(result.st0 & ST0_C) == want_c);
}

int
main(void)
{
    unsigned form;

    /* Red-first vector: 0x41CE is SUB *AR6,16,A,B.  A=0x10000 minus
     * (2<<16) borrows at bit 32, so C=1 must be cleared and B=-0x10000. */
    check_result("41CE positive borrow C1",
                 run_sub(UINT16_C(0x41CE), INT64_C(0x10000),
                         INT64_C(0x2468), UINT16_C(2), 1),
                 INT64_C(0x10000), -INT64_C(0x10000), 0);

    /* The same no-borrow result preserves either incoming C value. */
    check_result("41CE no borrow C0",
                 run_sub(UINT16_C(0x41CE), INT64_C(0x30000),
                         INT64_C(0x2468), UINT16_C(2), 0),
                 INT64_C(0x30000), INT64_C(0x10000), 0);
    check_result("41CE no borrow C1",
                 run_sub(UINT16_C(0x41CE), INT64_C(0x30000),
                         INT64_C(0x2468), UINT16_C(2), 1),
                 INT64_C(0x30000), INT64_C(0x10000), 1);

    /* Cover all SRC/DST combinations in opcode forms 0x40..0x43. */
    for (form = 0; form < 4; form++) {
        int src_b = (int)(form >> 1);
        int dst_b = (int)(form & 1u);
        uint16_t opcode = (uint16_t)(UINT16_C(0x40CE) +
                                     (uint16_t)(form << 8));
        int64_t a = src_b ? INT64_C(0x13579) : INT64_C(0x10000);
        int64_t b = src_b ? INT64_C(0x10000) : INT64_C(0x2468);
        int64_t expected_a = dst_b ? a : -INT64_C(0x10000);
        int64_t expected_b = dst_b ? -INT64_C(0x10000) : b;
        char label[64];

        (void)snprintf(label, sizeof label, "%04X borrow C1",
                       (unsigned)opcode);
        check_result(label, run_sub(opcode, a, b, UINT16_C(2), 1),
                     expected_a, expected_b, 0);

        a = src_b ? INT64_C(0x13579) : INT64_C(0x30000);
        b = src_b ? INT64_C(0x30000) : INT64_C(0x2468);
        expected_a = dst_b ? a : INT64_C(0x10000);
        expected_b = dst_b ? INT64_C(0x10000) : b;
        (void)snprintf(label, sizeof label, "%04X no borrow C1",
                       (unsigned)opcode);
        check_result(label, run_sub(opcode, a, b, UINT16_C(2), 1),
                     expected_a, expected_b, 1);
    }

    /* Equality is no borrow; the shifted negative Smem uses reset SXM=1. */
    check_result("41CE equal operands",
                 run_sub(UINT16_C(0x41CE), INT64_C(0x20000),
                         INT64_C(0x2468), UINT16_C(2), 1),
                 INT64_C(0x20000), 0, 1);
    check_result("41CE signed negative Smem",
                 run_sub(UINT16_C(0x41CE), 0, INT64_C(0x2468),
                         UINT16_C(0xFFFF), 1),
                 0, INT64_C(0x10000), 0);

    /* Carry is the bit-32 ALU borrow, not a comparison of the full 40-bit A.
     * Guard bit 32 is set, but the low 32-bit source still borrows. */
    check_result("41CE bit32 borrow with guard bit",
                 run_sub(UINT16_C(0x41CE), INT64_C(0x100000000),
                         INT64_C(0x2468), UINT16_C(2), 1),
                 INT64_C(0x100000000), INT64_C(0xFFFE0000), 0);

    printf("dsp sub-high-carry: %u passed, %u failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
