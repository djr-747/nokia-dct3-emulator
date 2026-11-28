#include "mad2/cobba.h"
#include "gsm/bts/gsm_bts.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Config ownership (refactor Phase 9.5e): the installed serving-cell
 * snapshot lives ONLY in the nested BTS runtime (st->bts.cfg/epoch/
 * frozen). Install, frozen-identical reinstall, reconfigure, and
 * frozen-differing reject all behave on the BTS generation discipline;
 * events stamped with the live epoch are current, older ones stale.
 * The config was never serialized, so no snapshot bytes are involved. */

static CobbaRfState g_state;

static CobbaRfBtsConfig cfg(void)
{
    CobbaRfBtsConfig c;
    memset(&c, 0, sizeof c);
    c.plmn[0] = 0x13; c.plmn[1] = 0x00; c.plmn[2] = 0x62;
    c.lac = 1; c.cid = 1; c.arfcn = 1; c.bsic = 5;
    return c;
}

static void test_release_preserves_handset_config(void)
{
    static CobbaRfState state;

    /* Immediate release, deferred FACCH completion, deferred MO cleanup,
     * and deferred MO abort all retire only the network allocation. */
    for (unsigned mode = 0; mode < 4u; ++mode) {
        CobbaRfBtsConfig cell = cfg();
        CobbaRfNativeChannelConfig tune = {0};
        CobbaRfNativeChannelState before = {0}, after = {0};
        GsmBtsRxAssignment assignment = {0};
        cobba_rf_state_init(&state);
        CobbaRfOwner owner = cobba_rf_owner_from_state(&state);
        cobba_rf_install_bts_config(&owner, &cell);
        state.bts_on = state.bts_locked = 1;
        tune.logical_channel = 0xC1u;
        tune.channel_type = 1u;
        tune.tn = 1u;
        tune.arfcn = 1u;
        assert(cobba_rf_native_channel_configure(&owner, &tune));
        assignment.valid = assignment.locked = assignment.config_frozen = 1u;
        assignment.channel_type = 1u;
        assignment.tn = 1u;
        assignment.tsc = assignment.bsic = 5u;
        assignment.arfcn = 1u;
        assignment.config_epoch = state.bts.epoch;
        cobba_rf_bts_rx_assignment_install(&owner, &assignment);
        assert(state.radio.rx_assignment.valid);
        cobba_rf_native_channel_state(&state.radio, &before);
        assert(before.valid);
        uint32_t generation = state.bts.assignment_generation;
        state.bts.disc.seq = 1u;
        state.bts.disc.cfg_epoch = state.bts.epoch;
        state.bts.disc.assignment_generation = generation;
        state.bts.disc.arfcn = 1u;
        state.bts.disc.bsic = state.bts.disc.tsc = 5u;
        state.bts.disc.tn = 1u;
        state.bts.disc.air_pending = 1u;
        state.bts.disc.block_slot_end_qs = 100u;
        if (mode >= 2u) {
            state.bts.release.await_disc = GSM_BTS_RELEASE_DISC_DEFERRED_MO;
            state.bts.release.disc_ack_valid = 1u;
        }
        if (mode == 1u) {
            state.bts.facch_dl.valid = state.bts.facch_dl.pub.pending = 1u;
            rf_disc_service(&state.bts, &state.radio, &state.observer,
                             state.bts_on, state.bts_locked, 99u, 100u, 1);
            assert(state.radio.rx_assignment.valid);
            state.bts.facch_dl.valid = state.bts.facch_dl.pub.pending = 0u;
            rf_disc_teardown_fire_deferred(&state.bts, &state.radio,
                                           &state.observer, state.bts_on,
                                           state.bts_locked, 0u);
        } else if (mode == 3u) {
            rf_ua_mo_disc_deferred_abort(&state.bts, &state.radio, &state.observer);
        } else {
            rf_disc_service(&state.bts, &state.radio, &state.observer,
                             state.bts_on, state.bts_locked, 99u, 100u, 1);
        }
        assert(!state.radio.rx_assignment.valid);
        assert(state.bts.assignment_generation == generation + 1u);
        cobba_rf_native_channel_state(&state.radio, &after);
        assert(!memcmp(&before, &after, sizeof before));

        /* Only an actual handset configuration changes its retained view. */
        tune.logical_channel = 0x60u;
        tune.channel_type = tune.tn = 0u;
        assert(cobba_rf_native_channel_configure(&owner, &tune));
        cobba_rf_native_channel_state(&state.radio, &after);
        assert(!after.valid && after.logical_channel == 0x60u);
        assert(after.generation == before.generation + 1u);
    }
}

int main(void)
{
    CobbaRfBtsConfig c = cfg();
    CobbaRfBtsConfig c2;
    GsmBtsConfig snap;

    cobba_rf_state_init(&g_state);
    assert(gsm_bts_epoch(&g_state.bts) == 0u);
    assert(!gsm_bts_frozen(&g_state.bts));

    /* First install publishes epoch 1 with the normalized snapshot. */
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_state));
    cobba_rf_install_bts_config(&cobba_owner, &c);
    assert(gsm_bts_epoch(&g_state.bts) == 1u);
    assert(gsm_bts_frozen(&g_state.bts));
    assert(g_state.bts.cfg.lac == 1u);
    assert(g_state.bts.cfg.agch_assignment_valid == 1u);
    assert(gsm_bts_event_current(&g_state.bts, 1u));
    cobba_rf_bts_config_snapshot(&g_state.bts, &snap);
    assert(memcmp(&snap, &g_state.bts.cfg, sizeof snap) == 0);

    /* Frozen-identical reinstall bumps no counter. */
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_state));
    cobba_rf_install_bts_config(&cobba_owner2, &c);
    assert(gsm_bts_epoch(&g_state.bts) == 1u);

    /* Reconfigure advances the generation; the old epoch goes stale. */
    c2 = c;
    c2.lac = 2;
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_state));
    cobba_rf_reconfigure_bts(&cobba_owner3, &c2);
    assert(gsm_bts_epoch(&g_state.bts) == 2u);
    assert(g_state.bts.cfg.lac == 2u);
    assert(gsm_bts_event_current(&g_state.bts, 2u));
    assert(!gsm_bts_event_current(&g_state.bts, 1u));

    /* Frozen-differing install is rejected: generation and bytes stay. */
    c2.lac = 3;
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_state));
    cobba_rf_install_bts_config(&cobba_owner4, &c2);
    assert(gsm_bts_epoch(&g_state.bts) == 2u);
    assert(g_state.bts.cfg.lac == 2u);

    /* Lab-cell override (dual-band models whose scan plan skips ARFCN 1):
     * carrier and Immediate-Assignment channel move together, so the SDCCH
     * identity gate (assign == carrier) stays coherent.  The edge stamps
     * the blessed carrier in the config (machine_cobba_install reads
     * BTS_ARFCN); validation accepts the frozen tuple riding it. */
    {
        CobbaRfState st2;
        CobbaRfBtsConfig c11 = cfg();
        c11.arfcn = 11;
        c11.agch_assignment_valid = 1;
        c11.agch_tn = 1;
        c11.agch_subslot = 0;
        c11.agch_tsc = 5;
        c11.agch_arfcn = 11;
        c11.lab_carrier_override = 11;
        cobba_rf_state_init(&st2);
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(st2));
        cobba_rf_install_bts_config(&cobba_owner5, &c11);
        assert(gsm_bts_frozen(&st2.bts));
        assert(st2.bts.cfg.arfcn == 11u);
        assert(st2.bts.cfg.agch_arfcn == 11u);
    }

    /* DCS1800 lab carrier (single-band 1800 handsets): the widened parser
     * accepts the full 10-bit ARFCN space, and the install carries 600 on
     * both the cell and the assignment. */
    {
        assert(gsm_bts_parse_carrier_override("600") == 600);
        assert(gsm_bts_parse_carrier_override("11") == 11);
        assert(gsm_bts_parse_carrier_override(NULL) == -1);
        assert(gsm_bts_parse_carrier_override("") == -1);
        assert(gsm_bts_parse_carrier_override("0") == -1);
        assert(gsm_bts_parse_carrier_override("1024") == -1);
        CobbaRfState st3;
        CobbaRfBtsConfig c600 = cfg();
        c600.arfcn = 600;
        c600.agch_assignment_valid = 1;
        c600.agch_tn = 1;
        c600.agch_subslot = 0;
        c600.agch_tsc = 5;
        c600.agch_arfcn = 600;
        c600.lab_carrier_override = 600;
        cobba_rf_state_init(&st3);
        CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(st3));
        cobba_rf_install_bts_config(&cobba_owner6, &c600);
        assert(gsm_bts_frozen(&st3.bts));
        assert(st3.bts.cfg.arfcn == 600u);
        assert(st3.bts.cfg.agch_arfcn == 600u);
    }

    test_release_preserves_handset_config();
    puts("bts_config_ownership: PASS");
    return 0;
}
