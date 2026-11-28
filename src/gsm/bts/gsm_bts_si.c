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
    memcpy(out + 20, cfg->rach, 3);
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
