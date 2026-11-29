#include "gsm/l1/gsm_pch.h"

#include <limits.h>
#include <string.h>

const uint8_t GSM_PCH_CCCH_BLOCK_STARTS[GSM_PCH_CCCH_BLOCKS] = {
    6, 12, 16, 22, 26, 32, 36, 42, 46
};

int gsm_pch_encode_mobid_imsi(const char *imsi, uint8_t mobid[8])
{
    size_t nd, i;

    if (!imsi || !mobid)
        return 0;
    nd = strlen(imsi);
    if (nd < 5u || nd > 15u)
        return 0;
    if (imsi[0] < '0' || imsi[0] > '9')
        return 0;
    memset(mobid, 0xff, 8u);
    /* Octet 1: odd/even indicator (bit 8), identity type IMSI = 001
     * (bits 3-1), first digit in the high nibble. */
    mobid[0] = (uint8_t)(((unsigned)(imsi[0] - '0') << 4) |
                         ((nd & 1u) ? 0x09u : 0x01u));
    for (i = 1; i < nd; ++i) {
        uint8_t digit;
        size_t bi;

        if (imsi[i] < '0' || imsi[i] > '9')
            return 0;
        digit = (uint8_t)(imsi[i] - '0');
        bi = (i + 1u) / 2u;
        if (bi >= 8u)
            return 0;
        if (i & 1u)
            mobid[bi] = (uint8_t)((mobid[bi] & 0xf0u) | digit);
        else
            mobid[bi] = (uint8_t)((mobid[bi] & 0x0fu) | (digit << 4));
    }
    return 1;
}

int gsm_pch_build_page_type1(const uint8_t mobid[8],
                             uint8_t l2[GSM_PCH_L2_BYTES])
{
    static const uint8_t head[5] = { 0x31, 0x06, 0x21, 0x10, 0x08 };

    if (!mobid || !l2)
        return 0;
    memcpy(l2, head, sizeof(head));
    memcpy(l2 + 5, mobid, 8u);
    memset(l2 + 13, 0x2b, GSM_PCH_L2_BYTES - 13);
    return 1;
}

unsigned gsm_pch_group_from_imsi(const char *imsi, unsigned mss, unsigned reserved)
{
    size_t nd, i;
    unsigned last_three = 0;

    if (!imsi || mss < 2u || mss > 9u || reserved > 7u)
        return UINT_MAX;
    nd = strlen(imsi);
    if (nd < 5u || nd > 15u)
        return UINT_MAX;
    for (i = (nd > 3u) ? nd - 3u : 0u; i < nd; ++i) {
        if (imsi[i] < '0' || imsi[i] > '9')
            return UINT_MAX;
        last_three = last_three * 10u + (unsigned)(imsi[i] - '0');
    }
    return last_three % ((GSM_PCH_CCCH_BLOCKS - reserved) * mss);
}

uint32_t gsm_pch_next_page_frame(uint32_t now_fn, unsigned mss,
                                 unsigned phase, unsigned block)
{
    uint64_t mf, fn;

    if (!mss || mss > 9u || block >= GSM_PCH_CCCH_BLOCKS || phase >= mss)
        return now_fn;
    mf = (uint64_t)(now_fn / 51u);
    {
        unsigned rem = (unsigned)(mf % mss);

        if (rem != phase)
            mf += (phase + mss - rem) % mss;
    }
    fn = mf * 51ull + GSM_PCH_CCCH_BLOCK_STARTS[block];
    while (fn <= (uint64_t)now_fn) {
        mf += mss;
        fn = mf * 51ull + GSM_PCH_CCCH_BLOCK_STARTS[block];
    }
    return (uint32_t)fn;
}
