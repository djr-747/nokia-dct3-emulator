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
#include "gsm/radio/clocks.h"

static void test_cipher_cutover(void)
{
    GsmBtsState st;
    GsmBtsConfig cfg;
    const uint8_t kc[8] = {1, 2, 3, 4, 5, 6, 7, 8};

    gsm_bts_init(&st);
    gsm_bts_lab_cell_defaults(&cfg);
    assert(gsm_bts_install(&st, &cfg) == 0);
    st.assignment_generation = 3;
    assert(!gsm_bts_cipher_arm(&st, 2, 200, kc));
    assert(gsm_bts_cipher_arm(&st, 3, 200, kc));
    assert(!gsm_bts_cipher_key(&st, 3, 199, 1));
    assert(memcmp(gsm_bts_cipher_key(&st, 3, 200, 1), kc, sizeof kc) == 0);
    assert(!gsm_bts_cipher_key(&st, 3, 201, 0));
    assert(!gsm_bts_cipher_enable_downlink(&st, 3, 199));
    assert(gsm_bts_cipher_enable_downlink(&st, 3, 205));
    assert(!gsm_bts_cipher_enable_downlink(&st, 3, 206));
    assert(!gsm_bts_cipher_key(&st, 3, 204, 0));
    assert(memcmp(gsm_bts_cipher_key(&st, 3, 205, 0), kc, sizeof kc) == 0);
    assert(!gsm_bts_cipher_key(&st, 2, 205, 0));
    st.traffic_assignment = (GsmBtsTrafficAssignmentState){
        .pub = {
            .pending = 1, .cfg_epoch = st.epoch,
            .serving_assignment_generation = 3,
            .block_end_qs = 220u * GSM_QS_PER_FRAME + 1u,
        },
        .target_generation = 5,
        .target.valid = 1,
    };
    assert(!gsm_bts_cipher_key(&st, 5, 221, 1));
    st.traffic_assignment.pub.physically_delivered = 1;
    assert(!gsm_bts_cipher_key(&st, 5, 220, 1));
    assert(!gsm_bts_cipher_key(&st, 6, 221, 0));
    assert(memcmp(gsm_bts_cipher_key(&st, 5, 221, 1), kc, sizeof kc) == 0);
    assert(memcmp(gsm_bts_cipher_key(&st, 5, 221, 0), kc, sizeof kc) == 0);
    st.assignment_generation = 5;
    gsm_bts_cipher_rebind(&st, 2, 5);
    assert(!gsm_bts_cipher_key(&st, 5, 222, 0));
    gsm_bts_cipher_rebind(&st, 3, 5);
    assert(memcmp(gsm_bts_cipher_key(&st, 5, 222, 0), kc, sizeof kc) == 0);
    assert(!gsm_bts_cipher_key(&st, 3, 222, 0));
    assert(gsm_bts_reconfigure(&st, &cfg) == 0);
    assert(!gsm_bts_cipher_key(&st, 5, 222, 0));
}

int main(void) {
    GsmBtsState st;
    GsmBtsConfig cfg, other;

    gsm_bts_init(&st);
    assert(gsm_bts_epoch(&st) == 0u);
    assert(gsm_bts_frozen(&st) == 0);
    assert(!gsm_bts_cbch_enabled(&st));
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
    assert(gsm_bts_cbch_enabled(&st));
    st.cbch_disabled = 1;
    assert(!gsm_bts_cbch_enabled(&st));
    st.cbch_disabled = 0;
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

    test_cipher_cutover();
    printf("gsm_bts: OK\n");
    return 0;
}
