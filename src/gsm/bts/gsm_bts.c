#include "gsm/bts/gsm_bts.h"

#include <string.h>

void gsm_bts_init(GsmBtsState *st) {
    if (!st)
        return;
    memset(st, 0, sizeof *st);
}

int gsm_bts_install(GsmBtsState *st, const GsmBtsConfig *cfg) {
    if (!st || !cfg)
        return -1;
    if (st->frozen && memcmp(&st->cfg, cfg, sizeof *cfg) != 0)
        return -1;
    if (st->frozen)
        return 0;
    memcpy(&st->cfg, cfg, sizeof *cfg);
    if (st->epoch < UINT32_MAX)
        st->epoch++;
    st->frozen = 1;
    return 0;
}

uint32_t gsm_bts_epoch(const GsmBtsState *st) {
    return st ? st->epoch : 0u;
}

int gsm_bts_reconfigure(GsmBtsState *st, const GsmBtsConfig *cfg) {
    if (!st || !cfg)
        return -1;
    memcpy(&st->cfg, cfg, sizeof *cfg);
    if (st->epoch < UINT32_MAX)
        st->epoch++;
    st->frozen = 1;
    return 0;
}

int gsm_bts_frozen(const GsmBtsState *st) {
    return st ? st->frozen != 0 : 0;
}

int gsm_bts_event_current(const GsmBtsState *st, uint32_t event_epoch) {
    if (!st || !st->frozen || event_epoch == 0u)
        return 0;
    return event_epoch == st->epoch;
}

void gsm_bts_lab_cell_defaults(GsmBtsConfig *cfg) {
    if (!cfg)
        return;
    memset(cfg, 0, sizeof *cfg);
    cfg->lac = 0x0001u;
    cfg->cid = 0x0001u;
    cfg->arfcn = 1u;
    cfg->bsic = 5u;
    cfg->ccch_conf = 0u;
    cfg->bs_ag_blks_res = 1u;
    cfg->bs_pa_mfrms = 2u;
    cfg->t3212 = 0u;
    cfg->att = 1u;
    cfg->rach[0] = 0x00u;
    cfg->rach[1] = 0x00u;
    cfg->rach[2] = 0x00u;
}
