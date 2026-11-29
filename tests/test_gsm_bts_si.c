// Centralized SI L2 builders (refactor Phase 7.4, part 1: builders only).
//
// Pins the exact 23-octet payloads the native path emits today for two
// cell snapshots: the 5110 lab cell (ARFCN 1, PLMN 001-01) and a non-lab
// DCS1800 cell (ARFCN 586: bitmap-0 bit 74, ATT off). Vectors hand-derived
// from the native template+fill sequence; consumer migration (which will
// run these same vectors through the emulator LCD gates) follows.

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_si.h"

static void lab_cell(GsmBtsConfig *cfg) {
    gsm_bts_lab_cell_defaults(cfg);
    cfg->plmn[0] = 0x00u;
    cfg->plmn[1] = 0xF1u;
    cfg->plmn[2] = 0x10u;
    cfg->cid = 0x0001u;
    cfg->lac = 0x0001u;
}

static void other_cell(GsmBtsConfig *cfg) {
    memset(cfg, 0, sizeof *cfg);
    cfg->plmn[0] = 0x12u;
    cfg->plmn[1] = 0x34u;
    cfg->plmn[2] = 0x56u;
    cfg->cid = 0x1234u;
    cfg->lac = 0x5678u;
    cfg->arfcn = 586u;
    cfg->bsic = 0u;
    cfg->ccch_conf = 1u;
    cfg->att = 0u;
    cfg->cell_options = 0x07u;
    cfg->ncc_permitted = 0xE0u;
    cfg->rach[0] = 0xAAu;
    cfg->rach[1] = 0xBBu;
    cfg->rach[2] = 0xCCu;
}

static void expect(const uint8_t *got, const uint8_t *want) {
    assert(memcmp(got, want, GSM_BTS_SI_L2_BYTES) == 0);
}

static void test_cbch(void) {
    static const uint8_t si4[23] = {
        0x41, 0x06, 0x1C, 0x12, 0x34, 0x56, 0x56, 0x78,
        0x00, 0x00, 0xAA, 0xBB, 0xCC, 0x64, 0x53, 0xA2,
        0x4A, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B
    };
    static const uint8_t block_type[4] = {0x20, 0x21, 0x22, 0x33};
    static const uint8_t header[6] = {0xC0, 0x00, 0x00, 0x32, 0x01, 0x11};
    static const char label[] = "retro-phone";
    GsmBtsConfig cfg;
    uint8_t out[23];
    uint8_t blocks[4][23];
    uint8_t page[88];

    other_cell(&cfg);
    cfg.bsic = 0x2Du;
    gsm_bts_si4_cbch_l2(&cfg, out);
    expect(out, si4);

    lab_cell(&cfg);
    gsm_bts_si3_native_l2(&cfg, out);
    assert(out[10] == 0x48u && out[11] == 0u && out[12] == 0u);
    cfg.bs_ag_blks_res = 3u;
    cfg.bs_pa_mfrms = 5u;
    cfg.ccch_conf = 2u;
    cfg.t3212 = 9u;
    gsm_bts_si3_native_l2(&cfg, out);
    assert(out[10] == 0x5Au && out[11] == 3u && out[12] == 9u);

    gsm_bts_cbch_cell_info_l2(blocks);
    for (unsigned i = 0; i < 4u; i++) {
        assert(blocks[i][0] == block_type[i]);
        memcpy(page + 22u * i, blocks[i] + 1, 22u);
    }
    assert(memcmp(page, header, sizeof header) == 0);
    for (unsigned i = 0; i < 93u; i++) {
        unsigned septet = 0;
        for (unsigned b = 0; b < 7u; b++) {
            unsigned bit = i * 7u + b;
            septet |= ((page[6u + bit / 8u] >> (bit % 8u)) & 1u) << b;
        }
        assert(septet == (i < sizeof label - 1u ? (unsigned)label[i] : 0x0Du));
    }
    assert((page[87] & 0xF8u) == 0u);

    /* Pin both ends of every burst quartet over two BCCH cycles. */
    for (unsigned fn = 0; fn < 816u; fn++) {
        for (unsigned tn = 0; tn < 8u; tn++) {
            unsigned block, burst;
            unsigned phase = fn % 408u;
            unsigned frame = phase % 51u;
            int expected = tn == 3u && phase < 204u && frame >= 8u && frame <= 11u;
            assert(gsm_bts_cbch_burst(fn, tn, &block, &burst) == expected);
            if (expected) {
                assert(block == phase / 51u);
                assert(burst == frame - 8u);
            }
        }
    }
}

int main(void) {
    GsmBtsConfig cfg;
    uint8_t out[GSM_BTS_SI_L2_BYTES];

    lab_cell(&cfg);
    {
        static const uint8_t si1[23] = {
            0x55, 0x06, 0x19,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
            0x00, 0x00, 0x00, 0x2B
        };
        static const uint8_t si2[23] = {
            0x59, 0x06, 0x1A,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0xFF, 0x00, 0x00, 0x00
        };
        static const uint8_t si3[23] = {
            0x49, 0x06, 0x1B, 0x00, 0x01, 0x00, 0xF1, 0x10,
            0x00, 0x01, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x2B, 0x2B, 0x2B, 0x2B
        };
        static const uint8_t si4[23] = {
            0x31, 0x06, 0x1C, 0x00, 0xF1, 0x10, 0x00, 0x01,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x2B, 0x2B, 0x2B,
            0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B
        };
        static const uint8_t si5[23] = {
            0x00, 0x00, 0x03, 0x03, 0x06, 0x1D, 0x2B, 0x2B,
            0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
            0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B
        };
        static const uint8_t si6[23] = {
            0x00, 0x00, 0x03, 0x03, 0x06, 0x1E, 0x00, 0x01,
            0x00, 0xF1, 0x10, 0x00, 0x01, 0x00, 0x00, 0x2B,
            0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B
        };
        gsm_bts_si1_l2(&cfg, out); expect(out, si1);
        gsm_bts_si2_l2(&cfg, out); expect(out, si2);
        gsm_bts_si3_l2(&cfg, out); expect(out, si3);
        gsm_bts_si4_l2(&cfg, out); expect(out, si4);
        gsm_bts_si5_l2(&cfg, out); expect(out, si5);
        gsm_bts_si6_l2(&cfg, out); expect(out, si6);
    }

    other_cell(&cfg);
    {
        static const uint8_t si1[23] = {
            0x55, 0x06, 0x19,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0xAA, 0xBB, 0xCC, 0x2B
        };
        static const uint8_t si3[23] = {
            0x49, 0x06, 0x1B, 0x12, 0x34, 0x12, 0x34, 0x56,
            0x56, 0x78, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00,
            0xAA, 0xBB, 0xCC, 0x2B, 0x2B, 0x2B, 0x2B
        };
        static const uint8_t si5[23] = {
            0x00, 0x00, 0x03, 0x03, 0x06, 0x1D, 0x2B, 0x2B,
            0x2B, 0x2B, 0x2B, 0x2B, 0x2F, 0x2B, 0x2B, 0x2B,
            0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B
        };
        static const uint8_t si6[23] = {
            0x00, 0x00, 0x03, 0x03, 0x06, 0x1E, 0x12, 0x34,
            0x12, 0x34, 0x56, 0x56, 0x78, 0x07, 0xE0, 0x2B,
            0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B
        };
        gsm_bts_si1_l2(&cfg, out); expect(out, si1);
        gsm_bts_si3_l2(&cfg, out); expect(out, si3);
        gsm_bts_si5_l2(&cfg, out); expect(out, si5);
        gsm_bts_si6_l2(&cfg, out); expect(out, si6);
    }

    /* BCCH-Norm schedule + NULL safety. */
    {
        static const unsigned want[8] = { 0, 1, 2, 3, 1, 1, 2, 3 };
        unsigned tc;
        for (tc = 0; tc < 8u; tc++)
            assert(gsm_bts_si_bcch_tc(tc) == want[tc]);
        gsm_bts_si1_l2(0, out);
        gsm_bts_si1_l2(&cfg, 0);
    }

    test_cbch();
    printf("gsm_bts_si: OK\n");
    return 0;
}
