#include "gsm/l1/gsm_agch.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static const GsmAgchAssignment canonical_assignment = {
    .tn = 1,
    .subslot = 0,
    .tsc = 5,
    .arfcn = 1,
};

static void test_request_reference_and_exact_vector(void)
{
    static const uint8_t expected[GSM_AGCH_L2_BYTES] = {
        0x2d, 0x06, 0x3f, 0x00, 0x41, 0xa0, 0x01, 0x00,
        0x2a, 0x79, 0x00, 0x00,
        0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b,
    };
    uint8_t l2[GSM_AGCH_L2_BYTES];

    assert(gsm_agch_request_reference(0x1df5u) == 0x2a79u);
    assert(gsm_agch_request_reference(42432u) ==
           gsm_agch_request_reference(0u));
    assert(gsm_agch_build_immediate_assignment(0x00, 0x1df5u,
                                               &canonical_assignment, l2) ==
           GSM_AGCH_OK);
    assert(!memcmp(l2, expected, sizeof expected));

    /* RA is an air payload field; changing it must not fit or alter the
     * frozen channel allocation/request reference. */
    assert(gsm_agch_build_immediate_assignment(0xa5, 0x1df5u,
                                               &canonical_assignment, l2) ==
           GSM_AGCH_OK);
    assert(l2[7] == 0xa5 && l2[4] == 0x41 && l2[5] == 0xa0 && l2[6] == 1);
    assert(l2[8] == 0x2a && l2[9] == 0x79);
}

static void test_assignment_validation(void)
{
    GsmAgchAssignment bad = canonical_assignment;
    uint8_t l2[GSM_AGCH_L2_BYTES];

    bad.tn = 8;
    assert(gsm_agch_build_immediate_assignment(0, 0, &bad, l2) ==
           GSM_AGCH_BAD_ASSIGNMENT);
    bad = canonical_assignment; bad.subslot = 8;
    assert(gsm_agch_build_immediate_assignment(0, 0, &bad, l2) ==
           GSM_AGCH_BAD_ASSIGNMENT);
    bad = canonical_assignment; bad.tsc = 8;
    assert(gsm_agch_build_immediate_assignment(0, 0, &bad, l2) ==
           GSM_AGCH_BAD_ASSIGNMENT);
    bad = canonical_assignment; bad.arfcn = 0;
    assert(gsm_agch_build_immediate_assignment(0, 0, &bad, l2) ==
           GSM_AGCH_BAD_ASSIGNMENT);
    bad = canonical_assignment; bad.arfcn = 1024;
    assert(gsm_agch_build_immediate_assignment(0, 0, &bad, l2) ==
           GSM_AGCH_BAD_ASSIGNMENT);
    bad = canonical_assignment; bad.tn = 0;
    assert(gsm_agch_build_immediate_assignment(0, 0, &bad, l2) ==
           GSM_AGCH_BAD_ASSIGNMENT);
    bad = canonical_assignment; bad.subslot = 1;
    assert(gsm_agch_build_immediate_assignment(0, 0, &bad, l2) ==
           GSM_AGCH_BAD_ASSIGNMENT);
    bad = canonical_assignment; bad.tsc = 4;
    assert(gsm_agch_build_immediate_assignment(0, 0, &bad, l2) ==
           GSM_AGCH_BAD_ASSIGNMENT);
    bad = canonical_assignment; bad.arfcn = 2;
    assert(gsm_agch_build_immediate_assignment(0, 0, &bad, l2) ==
           GSM_AGCH_BAD_ASSIGNMENT);
    assert(gsm_agch_assignment_is_canonical(&canonical_assignment));
    assert(!gsm_agch_assignment_is_canonical(&bad));
    assert(gsm_agch_build_immediate_assignment(0, 0, NULL, l2) ==
           GSM_AGCH_BAD_ARGUMENT);
    assert(gsm_agch_build_immediate_assignment(0, 0, &canonical_assignment,
                                               NULL) == GSM_AGCH_BAD_ARGUMENT);
}

static void test_next_block_calendar(void)
{
    uint32_t fn;
    unsigned index;
    const uint32_t mf_base = 51u * 160u;

    assert(gsm_agch_next_ccch_block(0x1df5u, &fn, &index) == GSM_AGCH_OK);
    assert(fn == 0x1df8u && index == 3u);
    for (unsigned i = 0; i < GSM_AGCH_CCCH_BLOCKS; i++) {
        uint32_t after = mf_base + gsm_agch_ccch_block_starts[i];
        assert(gsm_agch_next_ccch_block(after, &fn, &index) == GSM_AGCH_OK);
        if (i + 1u < GSM_AGCH_CCCH_BLOCKS) {
            assert(fn == mf_base + gsm_agch_ccch_block_starts[i + 1u]);
            assert(index == i + 1u);
        } else {
            assert(fn == mf_base + 51u + gsm_agch_ccch_block_starts[0]);
            assert(index == 0u);
        }
    }
    assert(gsm_agch_next_ccch_block(mf_base + 50u, &fn, &index) == GSM_AGCH_OK);
    assert(fn == mf_base + 51u + 6u && index == 0u);
}

static void test_assignment_on_cell(void)
{
    /* Cell-relative grant: the frozen slot shape on the installed lab
     * carrier. Pre-fix the 600-lab grant was rejected (strict ARFCN-1
     * rule); post-fix it encodes the carrier while off-cell and
     * off-shape assignments still fail. */
    GsmAgchAssignment cell600 = {
        .tn = 1, .subslot = 0, .tsc = 5, .arfcn = 600,
    };
    uint8_t l2[GSM_AGCH_L2_BYTES];

    assert(gsm_agch_build_immediate_assignment_on_cell(0x0d, 4705u,
            &cell600, 600u, l2) == GSM_AGCH_OK);
    assert(l2[0] == 0x2d && l2[4] == 0x41);
    assert(l2[5] == (uint8_t)((5u << 5) | ((600u >> 8) & 0x1fu)));
    assert(l2[6] == (uint8_t)600u);
    /* Legacy carrier behaves exactly as the strict builder. */
    assert(gsm_agch_build_immediate_assignment_on_cell(0x00, 0x1df5u,
            &canonical_assignment, 1u, l2) == GSM_AGCH_OK);
    assert(l2[5] == 0xa0 && l2[6] == 1);
    /* Off-cell channel, off-shape slots, bad cells, nulls: rejected. */
    assert(gsm_agch_build_immediate_assignment_on_cell(0, 0,
            &cell600, 1u, l2) == GSM_AGCH_BAD_ASSIGNMENT);
    assert(gsm_agch_build_immediate_assignment_on_cell(0, 0,
            &canonical_assignment, 600u, l2) == GSM_AGCH_BAD_ASSIGNMENT);
    cell600.tn = 0;
    assert(gsm_agch_build_immediate_assignment_on_cell(0, 0,
            &cell600, 600u, l2) == GSM_AGCH_BAD_ASSIGNMENT);
    cell600.tn = 1; cell600.arfcn = 0;
    assert(gsm_agch_build_immediate_assignment_on_cell(0, 0,
            &cell600, 600u, l2) == GSM_AGCH_BAD_ASSIGNMENT);
    assert(gsm_agch_build_immediate_assignment_on_cell(0, 0,
            &cell600, 0u, l2) == GSM_AGCH_BAD_ASSIGNMENT);
    assert(gsm_agch_build_immediate_assignment_on_cell(0, 0, NULL, 600u,
            l2) == GSM_AGCH_BAD_ARGUMENT);
    assert(gsm_agch_build_immediate_assignment_on_cell(0, 0, &cell600,
            600u, NULL) == GSM_AGCH_BAD_ARGUMENT);
    /* The strict builder is untouched: arfcn 600 still fails there. */
    cell600.arfcn = 600;
    assert(gsm_agch_build_immediate_assignment(0, 0, &cell600, l2) ==
           GSM_AGCH_BAD_ASSIGNMENT);
}

int main(void)
{
    test_request_reference_and_exact_vector();
    test_assignment_validation();
    test_assignment_on_cell();
    test_next_block_calendar();
    puts("gsm_agch: Immediate Assignment/AGCH helpers PASS");
    return 0;
}
