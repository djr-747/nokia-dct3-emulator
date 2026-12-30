#include "gsm/l1/gsm_rach.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void hard_to_soft(const uint8_t hard[GSM_RACH_BURST_BITS],
                         int8_t soft[GSM_RACH_BURST_BITS])
{
    for (unsigned i = 0; i < GSM_RACH_BURST_BITS; i++)
        soft[i] = (hard[i] & 1u) ? -127 : 127;
}

static void test_layout_and_known_vector(void)
{
    static const uint8_t expected_extended_tail[GSM_RACH_EXT_TAIL_BITS] = {
        0,0,1,1,1,0,1,0,
    };
    static const uint8_t expected_sync[GSM_RACH_SYNC_BITS] = {
        0,1,0,0,1,0,1,1, 0,1,1,1,1,1,1,1,
        1,0,0,1,1,0,0,1, 1,0,1,0,1,0,1,0,
        0,0,1,1,1,1,0,0, 0,
    };
    static const uint8_t expected_code[GSM_RACH_CODE_BITS] = {
        0,0,1,1,0,1,1,1, 0,1,1,0,0,0,0,1,
        0,0,1,0,0,0,1,0, 0,0,0,1,1,0,1,1,
        0,0,1,1,
    };
    uint8_t burst[GSM_RACH_BURST_BITS];

    gsm_rach_encode(0x5A, 0x05, burst);
    assert(!memcmp(burst, expected_extended_tail,
                   GSM_RACH_EXT_TAIL_BITS));
    assert(!memcmp(gsm_rach_sync_sequence, expected_sync,
                   GSM_RACH_SYNC_BITS));
    assert(!memcmp(burst + GSM_RACH_SYNC_OFFSET, expected_sync,
                   GSM_RACH_SYNC_BITS));
    assert(!memcmp(burst + GSM_RACH_CODE_OFFSET, expected_code,
                   GSM_RACH_CODE_BITS));
    for (unsigned i = GSM_RACH_TAIL_OFFSET; i < GSM_RACH_ACTIVE_BITS; i++)
        assert(burst[i] == 0);
    for (unsigned i = GSM_RACH_ACTIVE_BITS; i < GSM_RACH_BURST_BITS; i++)
        assert(burst[i] == 0);
}

static void test_extended_tail_is_structural_only(void)
{
    uint8_t burst[GSM_RACH_BURST_BITS];
    uint8_t decoded = 0;
    unsigned sync_errors = 99, bit_errors = 99;

    gsm_rach_encode(0x5A, 0x05, burst);
    /* The decoder intentionally validates sync/CRC but does not consume or
     * validate the eight-bit extended tail.  Keep that boundary explicit so
     * a future test cannot overclaim tail-error detection. */
    burst[2] ^= 1u;
    assert(gsm_rach_decode(burst, 0x05, &decoded,
                           &sync_errors, &bit_errors) ==
           GSM_RACH_DECODE_OK);
    assert(decoded == 0x5A && sync_errors == 0 && bit_errors == 0);
}

static void test_round_trip_and_soft_path(void)
{
    static const uint8_t ras[] = {0x00, 0x01, 0x5A, 0xA5, 0xFF};
    static const uint8_t bsics[] = {0x00, 0x05, 0x2A, 0x15, 0x3F};

    for (unsigned i = 0; i < sizeof ras; i++) {
        uint8_t burst[GSM_RACH_BURST_BITS];
        int8_t soft[GSM_RACH_BURST_BITS];
        uint8_t decoded = 0;
        unsigned sync_errors = 99, bit_errors = 99;

        gsm_rach_encode(ras[i], bsics[i], burst);
        assert(gsm_rach_decode(burst, bsics[i], &decoded,
                               &sync_errors, &bit_errors) ==
               GSM_RACH_DECODE_OK);
        assert(decoded == ras[i]);
        assert(sync_errors == 0 && bit_errors == 0);

        hard_to_soft(burst, soft);
        decoded = 0;
        assert(gsm_rach_decode_soft(soft, bsics[i], &decoded,
                                    &sync_errors, &bit_errors) ==
               GSM_RACH_DECODE_OK);
        assert(decoded == ras[i]);
        assert(sync_errors == 0 && bit_errors == 0);

        // One erasure and one weak wrong sign amid full-range samples.
        for (unsigned j = GSM_RACH_CODE_OFFSET; j < GSM_RACH_TAIL_OFFSET; ++j)
            soft[j] = burst[j] ? INT8_MIN : INT8_MAX;
        soft[GSM_RACH_CODE_OFFSET + 3u] = 0;
        soft[GSM_RACH_CODE_OFFSET + 17u] = burst[GSM_RACH_CODE_OFFSET + 17u] ? 1 : -1;
        assert(gsm_rach_decode_soft(soft, bsics[i], &decoded,
                                    &sync_errors, &bit_errors) == GSM_RACH_DECODE_OK);
        assert(decoded == ras[i] && sync_errors == 0u);
    }
}

static void test_viterbi_bit_errors(void)
{
    uint8_t burst[GSM_RACH_BURST_BITS];
    uint8_t decoded = 0;
    unsigned sync_errors = 0, bit_errors = 0;

    gsm_rach_encode(0xC3, 0x19, burst);
    /* The terminated code corrects these separated hard decisions. */
    burst[GSM_RACH_CODE_OFFSET + 3] ^= 1;
    burst[GSM_RACH_CODE_OFFSET + 17] ^= 1;
    assert(gsm_rach_decode(burst, 0x19, &decoded,
                           &sync_errors, &bit_errors) ==
           GSM_RACH_DECODE_OK);
    assert(decoded == 0xC3);
    assert(sync_errors == 0 && bit_errors == 2);
}

static void test_sync_and_bsic_rejection(void)
{
    uint8_t burst[GSM_RACH_BURST_BITS];
    uint8_t decoded = 0;
    unsigned sync_errors = 0, bit_errors = 0;

    gsm_rach_encode(0x37, 0x12, burst);
    burst[GSM_RACH_SYNC_OFFSET] ^= 1;
    assert(gsm_rach_decode(burst, 0x12, &decoded,
                           &sync_errors, &bit_errors) ==
           GSM_RACH_DECODE_OK);
    assert(decoded == 0x37 && sync_errors == 1 && bit_errors == 0);

    gsm_rach_encode(0x37, 0x12, burst);
    assert(gsm_rach_decode(burst, 0x13, &decoded,
                           &sync_errors, &bit_errors) ==
           GSM_RACH_DECODE_BAD_CRC);

    gsm_rach_encode(0x37, 0x12, burst);
    for (unsigned i = 0; i < GSM_RACH_SYNC_MAX_ERRORS + 1u; i++)
        burst[GSM_RACH_SYNC_OFFSET + i] ^= 1;
    assert(gsm_rach_decode(burst, 0x12, &decoded,
                           &sync_errors, &bit_errors) ==
           GSM_RACH_DECODE_BAD_SYNC);
    assert(sync_errors == GSM_RACH_SYNC_MAX_ERRORS + 1u);
}

int main(void)
{
    test_layout_and_known_vector();
    test_extended_tail_is_structural_only();
    test_round_trip_and_soft_path();
    test_viterbi_bit_errors();
    test_sync_and_bsic_rejection();
    puts("gsm_rach: regular access-burst codec PASS");
    return 0;
}
