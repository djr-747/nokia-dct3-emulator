// BTS identity/state characterization (refactor Phase 7.1).
//
// Pins the new single-owner types: immutable config snapshots, epoch
// generation on install, freeze rejects differing configs, identical
// reinstalls are idempotent, and the 5110 lab-cell defaults carry the
// serving-cell values the native fixture installs today (mad2.c).

#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"

int main(void) {
    GsmBtsState st;
    GsmBtsConfig cfg, other;

    gsm_bts_init(&st);
    assert(gsm_bts_epoch(&st) == 0u);
    assert(gsm_bts_frozen(&st) == 0);
    assert(gsm_bts_epoch(0) == 0u);
    assert(gsm_bts_frozen(0) == 0);
    assert(gsm_bts_install(0, &cfg) != 0);
    assert(gsm_bts_install(&st, 0) != 0);

    gsm_bts_lab_cell_defaults(&cfg);
    assert(cfg.lac == 0x0001u);
    assert(cfg.cid == 0x0001u);
    assert(cfg.arfcn == 1u);
    assert(cfg.bsic == 5u);
    assert(cfg.ccch_conf == 0u);
    assert(cfg.bs_ag_blks_res == 1u);
    assert(cfg.bs_pa_mfrms == 2u);
    assert(cfg.t3212 == 0u);
    assert(cfg.att == 1u);
    assert(cfg.plmn[0] == 0u && cfg.plmn[1] == 0u && cfg.plmn[2] == 0u);

    assert(gsm_bts_install(&st, &cfg) == 0);
    assert(gsm_bts_epoch(&st) == 1u);
    assert(gsm_bts_frozen(&st) != 0);
    assert(memcmp(&st.cfg, &cfg, sizeof cfg) == 0);

    /* Identical reinstall: accepted, no epoch bump. */
    assert(gsm_bts_install(&st, &cfg) == 0);
    assert(gsm_bts_epoch(&st) == 1u);

    /* Differing config once frozen: rejected, state untouched. */
    memcpy(&other, &cfg, sizeof other);
    other.arfcn = 586u;
    assert(gsm_bts_install(&st, &other) != 0);
    assert(gsm_bts_epoch(&st) == 1u);
    assert(st.cfg.arfcn == 1u);

    /* Fresh state accepts anything (unfrozen). */
    gsm_bts_init(&st);
    assert(gsm_bts_install(&st, &other) == 0);
    assert(gsm_bts_epoch(&st) == 1u);
    assert(st.cfg.arfcn == 586u);

    /* Stale-event invalidation: only the live generation is current. */
    assert(gsm_bts_event_current(&st, 1u) != 0);
    assert(gsm_bts_event_current(&st, 0u) == 0);
    assert(gsm_bts_event_current(&st, 2u) == 0);
    assert(gsm_bts_event_current(0, 1u) == 0);
    gsm_bts_init(&st);
    assert(gsm_bts_event_current(&st, 1u) == 0);

    printf("gsm_bts: OK\n");
    return 0;
}
