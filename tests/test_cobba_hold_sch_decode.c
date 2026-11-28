#include "gsm/l1/gsm_dl.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* SCH decode pre-verification (byte-exact offline acceptance).
 *
 * The production gsm_sch_burst() bytes for the hunt's SCHPROV frame
 * numbers must decode under an INDEPENDENT textbook GSM 05.03 receiver
 * (structure + hard-decision Viterbi + polynomial long-division CRC +
 * FN/BSIC round-trip). The Viterbi and the long division are implemented
 * here from the spec, not copied from production, so agreement is a real
 * cross-check. Convention pinned: the 10 parity bits are the INVERTED
 * CRC remainder (g(D)=D^10+D^8+D^6+D^5+D^4+D^2+1), so the transmitted
 * 35-bit codeword divides with remainder 0x3FF. If the peer ever shows a
 * non-inverted convention, this test fails loudly and both sides flip.
 */

/* GSM 05.02 section 5.2.5 extended training sequence (independent literal). */
static const uint8_t kSchEts[64] = {
    1,0,1,1,1,0,0,1,0,1,1,0,0,0,1,0,0,0,0,0,0,1,0,0,0,0,0,0,1,1,1,1,
    0,0,1,0,1,1,0,1,0,1,0,0,0,1,0,1,0,1,1,1,0,1,1,0,0,0,0,1,1,0,1,1
};

/* Textbook bitwise polynomial long division of the 35-bit SCH codeword by
 * g(D) = D^10+D^8+D^6+D^5+D^4+D^2+1. Independent algorithm from the LFSR
 * in production sch_parity(): verifies the transmitted convention (the
 * repo pins inverted parity, hence remainder 0x3FF), not just LFSR
 * self-consistency. */
static unsigned sch_codeword_remainder(const uint8_t u[35])
{
    /* Work MSB-first: bit[0] is the highest-degree coefficient. */
    unsigned rem = 0u;
    unsigned k;

    /* MSB-first over the 35 transmitted bits; the register then holds
     * the syndrome directly (no flush: the codeword already carries the
     * parity it is being checked against). */
    for (k = 0u; k < 35u; k++) {
        unsigned top;
        rem = (rem << 1) | (u[k] & 1u);
        top = (rem >> 10) & 1u;
        rem &= 0x3FFu;
        if (top)
            rem ^= 0x175u;
    }
    return rem & 0x3FFu;
}

/* Independent hard-decision Viterbi for the 05.03 K=5 rate-1/2 code
 * (G0=D^4+D^3+1, G1=D^4+D^3+D+1), traceback from the flushed zero state.
 * ~40 lines of textbook ACS; shares no code with production. */
static void sch_viterbi(const uint8_t c[78], uint8_t u[39])
{
    enum { NS = 16, N = 39 };
    static int path[N + 1][NS];
    static long metric[NS], nmetric[NS];
    const long NEG = -1000000L;
    int state, bit, k;

    for (state = 0; state < NS; state++)
        metric[state] = NEG;
    metric[0] = 0;
    for (k = 0; k < N; k++) {
        int c0r = (int)c[2 * k], c1r = (int)c[2 * k + 1];
        for (state = 0; state < NS; state++)
            nmetric[state] = NEG;
        for (state = 0; state < NS; state++) {
            unsigned s;
            int c0e, c1e, bm, ns;
            if (metric[state] == NEG)
                continue;
            for (bit = 0; bit < 2; bit++) {
                long m;
                s = (unsigned)(((state << 1) | bit) & 0x1F);
                c0e = (int)(((s >> 4) ^ (s >> 3) ^ s) & 1u);
                c1e = (int)(((s >> 4) ^ (s >> 3) ^ (s >> 1) ^ s) & 1u);
                bm = (c0e == c0r) + (c1e == c1r);
                ns = (int)(((state << 1) | bit) & 0x0F);
                m = metric[state] + bm;
                if (m > nmetric[ns]) {
                    nmetric[ns] = m;
                    path[k + 1][ns] = state;
                }
            }
        }
        for (state = 0; state < NS; state++)
            metric[state] = nmetric[state];
    }
    {
        int st = 0;
        for (k = N; k > 0; k--) {
            int pst = path[k][st];
            u[k - 1] = (uint8_t)(st & 1);
            st = pst;
        }
    }
}

static uint32_t sch_fn_from_info(const uint8_t u[25])
{
    uint8_t packed[4] = { 0, 0, 0, 0 };
    uint32_t t1, t2, t3p, t3, k;
    unsigned i;

    for (i = 0u; i < 25u; i++)
        packed[i >> 3] |= (uint8_t)((u[i] & 1u) << (i & 7u));
    t1 = (((uint32_t)packed[0] & 0x03u) << 9) |
         ((uint32_t)packed[1] << 1) |
         ((uint32_t)packed[2] >> 7);
    t2 = ((uint32_t)packed[2] >> 2) & 0x1Fu;
    t3p = (((uint32_t)packed[2] & 0x03u) << 1) |
          ((uint32_t)packed[3] & 0x01u);
    assert(t3p <= 4u);
    t3 = t3p * 10u + 1u;
    for (k = 0u; k < 1326u; k++) {
        if (k % 26u == t2 && k % 51u == t3)
            return t1 * 1326u + k;
    }
    assert(0 && "unreachable FN");
    return 0xFFFFFFFFu;
}

static void check_sch_decode_one(uint32_t fn, unsigned bsic)
{
    uint8_t bits[148], coded[78], u[39], info[25];
    unsigned i;

    gsm_sch_burst(fn, bsic, bits);

    /* Structure: 3-bit tails + 64-bit ETS at the canonical offsets. */
    for (i = 0u; i < 3u; i++) {
        assert(bits[i] == 0u);
        assert(bits[145u + i] == 0u);
    }
    assert(memcmp(bits + 42u, kSchEts, 64u) == 0);

    /* Coded halves feed the independent Viterbi. */
    memcpy(coded, bits + 3u, 39u);
    memcpy(coded + 39u, bits + 106u, 39u);
    sch_viterbi(coded, u);

    /* Tail flush + CRC convention + FN/BSIC round-trip. */
    assert(u[35u] == 0u && u[36u] == 0u && u[37u] == 0u && u[38u] == 0u);
    assert(sch_codeword_remainder(u) == 0x3FFu);
    memcpy(info, u, 25u);
    assert(sch_fn_from_info(info) == fn);
    {
        uint8_t packed0 = 0u;
        for (i = 0u; i < 8u; i++)
            packed0 |= (uint8_t)((info[i] & 1u) << i);
        assert(((packed0 >> 2) & 0x3Fu) == (bsic & 0x3Fu));
    }
}

static void check_sch_decode(void)
{
    /* The exact SCHPROV frame numbers from the P44 hunt capture, plus a
     * T3=11 multiframe position and a second BSIC for generality. */
    static const uint32_t kFns[] = {
        511u, 562u, 613u, 664u, 715u, 766u, 817u, 868u, 919u, 970u,
        1021u, 1072u, 1123u, 521u
    };
    unsigned i;

    for (i = 0u; i < sizeof(kFns) / sizeof(kFns[0]); i++) {
        check_sch_decode_one(kFns[i], 5u);
        if (i < 3u)
            check_sch_decode_one(kFns[i], 0x21u);
    }

    /* The checker has teeth: a single flipped codeword bit must break
     * the remainder pin. */
    {
        uint8_t bits[148], coded[78], u[39];
        gsm_sch_burst(511u, 5u, bits);
        memcpy(coded, bits + 3u, 39u);
        memcpy(coded + 39u, bits + 106u, 39u);
        sch_viterbi(coded, u);
        assert(sch_codeword_remainder(u) == 0x3FFu);
        u[7] ^= 1u;
        assert(sch_codeword_remainder(u) != 0x3FFu);
    }

    printf("sch bytes decode: %u FNs x Viterbi+CRC+FN/BSIC pinned\n",
           (unsigned)(sizeof(kFns) / sizeof(kFns[0])));
}

int main(void)
{
    check_sch_decode();
    return 0;
}
