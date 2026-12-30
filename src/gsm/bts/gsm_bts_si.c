#include "gsm/bts/gsm_bts_si.h"

#include <string.h>

static void si_arfcn_bit(const GsmBtsConfig *cfg, uint8_t *base, unsigned top) {
    unsigned n;
    if (cfg->arfcn >= 1u && cfg->arfcn <= 124u) {
        n = (unsigned)cfg->arfcn - 1u;
    } else if (cfg->arfcn >= 512u && cfg->arfcn <= 639u) {
        // DCS1800 bitmap-0 covers ARFCN 512..639 (GSM 04.08 10.5.2.1b);
        // higher carriers need extension formats the lab cell never uses.
        n = (unsigned)cfg->arfcn - 512u;
    } else {
        return;
    }
    base[top - n / 8u] |= (uint8_t)(1u << (n % 8u));
}

void gsm_bts_si1_l2(const GsmBtsConfig *cfg, uint8_t out[GSM_BTS_SI_L2_BYTES]) {
    static const uint8_t tpl[GSM_BTS_SI_L2_BYTES] = {
        0x55, 0x06, 0x19,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x00, 0x00, 0x2B
    };
    if (!cfg || !out)
        return;
    memcpy(out, tpl, sizeof tpl);
    memset(out + 3, 0, 16);
    si_arfcn_bit(cfg, out, 18u);
    memcpy(out + 19, cfg->rach, 3);
}

void gsm_bts_si2_l2(const GsmBtsConfig *cfg, uint8_t out[GSM_BTS_SI_L2_BYTES]) {
    static const uint8_t tpl[GSM_BTS_SI_L2_BYTES] = {
        0x59, 0x06, 0x1A,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xFF, 0x00, 0x00, 0x00
    };
    if (!cfg || !out)
        return;
    memcpy(out, tpl, sizeof tpl);
    memcpy(out + GSM_BTS_SI2_RACH_OFFSET, cfg->rach, 3);
}

void gsm_bts_si3_l2(const GsmBtsConfig *cfg, uint8_t out[GSM_BTS_SI_L2_BYTES]) {
    static const uint8_t tpl[GSM_BTS_SI_L2_BYTES] = {
        0x49, 0x06, 0x1B, 0x00, 0x01, 0x00, 0x00, 0x00,
        0x00, 0x01, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x2B, 0x2B, 0x2B, 0x2B
    };
    if (!cfg || !out)
        return;
    memcpy(out, tpl, sizeof tpl);
    out[3] = (uint8_t)(cfg->cid >> 8);
    out[4] = (uint8_t)cfg->cid;
    memcpy(out + 5, cfg->plmn, 3);
    out[8] = (uint8_t)(cfg->lac >> 8);
    out[9] = (uint8_t)cfg->lac;
    out[10] = (uint8_t)(cfg->att ? 0x40u : 0u);
    out[11] = cfg->ccch_conf;
    memcpy(out + 16, cfg->rach, 3);
}

unsigned gsm_bts_paging_multiframes(const GsmBtsConfig *cfg) {
    unsigned mss = cfg->bs_pa_mfrms;
    return mss < 2u ? 2u : (mss > 9u ? 9u : mss);
}

void gsm_bts_si3_native_l2(const GsmBtsConfig *cfg, uint8_t out[GSM_BTS_SI_L2_BYTES]) {
    if (!cfg || !out)
        return;
    gsm_bts_si3_l2(cfg, out);
    /* TS 44.018 §10.5.2.11: three value octets, starting with ATT. */
    out[10] |= (uint8_t)(((cfg->bs_ag_blks_res & 7u) << 3) | (cfg->ccch_conf & 7u));
    out[11] = (uint8_t)(gsm_bts_paging_multiframes(cfg) - 2u);
    out[12] = cfg->t3212;
}

void gsm_bts_si4_l2(const GsmBtsConfig *cfg, uint8_t out[GSM_BTS_SI_L2_BYTES]) {
    static const uint8_t tpl[GSM_BTS_SI_L2_BYTES] = {
        0x31, 0x06, 0x1C, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B
    };
    if (!cfg || !out)
        return;
    memcpy(out, tpl, sizeof tpl);
    memcpy(out + 3, cfg->plmn, 3);
    out[6] = (uint8_t)(cfg->lac >> 8);
    out[7] = (uint8_t)cfg->lac;
    memcpy(out + 10, cfg->rach, 3);
}

void gsm_bts_si4_cbch_l2(const GsmBtsConfig *cfg, uint8_t out[GSM_BTS_SI_L2_BYTES]) {
    if (!cfg || !out)
        return;
    gsm_bts_si4_l2(cfg, out);
    /* TS 44.018 §9.1.36: four additional counted octets, non-hopping
     * CBCH(SDCCH/8) on subchannel 2, using the serving carrier and BCC. */
    out[0] += 4u << 2;
    out[13] = 0x64u;
    out[14] = (uint8_t)((10u << 3) | GSM_BTS_CBCH_TN);
    out[15] = (uint8_t)(((cfg->bsic & 7u) << 5) | ((cfg->arfcn >> 8) & 3u));
    out[16] = (uint8_t)cfg->arfcn;
}

int gsm_bts_cbch_burst(uint32_t fn, unsigned tn, unsigned *block, unsigned *burst) {
    /* TS 45.002 §6.5.4 and table 3. TB=4..7 belongs to the extended CBCH. */
    unsigned tb = (fn / 51u) % 8u;
    unsigned t3 = fn % 51u;
    if (tn != GSM_BTS_CBCH_TN || tb >= GSM_BTS_CBCH_BLOCKS || t3 < 8u || t3 > 11u)
        return 0;
    if (block)
        *block = tb;
    if (burst)
        *burst = t3 - 8u;
    return 1;
}

void gsm_bts_cbch_cell_info_l2(uint8_t out[GSM_BTS_CBCH_BLOCKS][GSM_BTS_SI_L2_BYTES]) {
    static const char label[] = "retro-phone";
    enum { block_payload = 22, header_bytes = 6, text_septets = 93 };
    /* Cell-wide serial 0xc000, message ID 50, English GSM-7, page 1/1. */
    uint8_t page[GSM_BTS_CBCH_BLOCKS * block_payload] = {0xC0u, 0u, 0u, 50u, 1u, 0x11u};
    uint8_t *text = page + header_bytes;

    /* TS 23.038 CB packing. These letters and the hyphen use their
     * ASCII values in the GSM default alphabet. Pad with CR septets. */
    for (unsigned i = 0; i < text_septets; i++) {
        unsigned value = i < sizeof label - 1u ? (uint8_t)label[i] : 0x0Du;
        unsigned byte = i * 7u / 8u;
        unsigned shift = i * 7u % 8u;
        text[byte] |= (uint8_t)(value << shift);
        if (shift >= 2u)
            text[byte + 1u] |= (uint8_t)(value >> (8u - shift));
    }
    for (unsigned i = 0; i < GSM_BTS_CBCH_BLOCKS; i++) {
        /* TS 44.012 §3.3.1: LPD = 01, LB set only on the last block. */
        out[i][0] = (uint8_t)(0x20u | i | (i == GSM_BTS_CBCH_BLOCKS - 1u ? 0x10u : 0u));
        memcpy(out[i] + 1, page + i * block_payload, block_payload);
    }
}

void gsm_bts_si5_l2(const GsmBtsConfig *cfg, uint8_t out[GSM_BTS_SI_L2_BYTES]) {
    if (!cfg || !out)
        return;
    memset(out, 0x2Bu, GSM_BTS_SI_L2_BYTES);
    out[0] = 0x00u;
    out[1] = 0x00u;
    out[2] = 0x03u;
    out[3] = 0x03u;
    out[4] = 0x06u;
    out[5] = 0x1Du;
    si_arfcn_bit(cfg, out, 21u);
}

void gsm_bts_si6_l2(const GsmBtsConfig *cfg, uint8_t out[GSM_BTS_SI_L2_BYTES]) {
    if (!cfg || !out)
        return;
    memset(out, 0x2Bu, GSM_BTS_SI_L2_BYTES);
    out[0] = 0x00u;
    out[1] = 0x00u;
    out[2] = 0x03u;
    out[3] = 0x03u;
    out[4] = 0x06u;
    out[5] = 0x1Eu;
    out[6] = (uint8_t)(cfg->cid >> 8);
    out[7] = (uint8_t)cfg->cid;
    memcpy(out + 8, cfg->plmn, 3);
    out[11] = (uint8_t)(cfg->lac >> 8);
    out[12] = (uint8_t)cfg->lac;
    out[13] = cfg->cell_options;
    out[14] = cfg->ncc_permitted;
}

unsigned gsm_bts_si_bcch_tc(unsigned tc) {
    static const uint8_t by_tc[8] = { 0, 1, 2, 3, 1, 1, 2, 3 };
    return by_tc[tc & 7u];
}
