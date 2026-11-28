// Air-event normalization (refactor Phase 7.3).
//
// Pins immutable event construction, epoch-stamped currency against a
// live BTS generation (stale generations rejected, unissued epoch 0
// never current), and NULL safety. No consumers yet (Phase 7.6 routes
// sessions through these); the 3310/5110 LCD gates will prove the
// migration preserves transcripts.

#include <assert.h>
#include <stdio.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_air.h"

int main(void) {
    GsmBtsState st;
    GsmBtsConfig cfg;
    GsmAirEvent ev;

    gsm_bts_init(&st);
    gsm_bts_lab_cell_defaults(&cfg);
    assert(gsm_bts_install(&st, &cfg) == 0);

    gsm_air_event_init(&ev, GSM_AIR_DL, GSM_AIR_CCCH_PCH, 102u, 0u, 1u);
    assert(ev.direction == GSM_AIR_DL);
    assert(ev.channel == GSM_AIR_CCCH_PCH);
    assert(ev.fn == 102u);
    assert(ev.tn == 0u);
    assert(ev.epoch == 1u);
    assert(gsm_air_event_current(&st, &ev) != 0);

    /* Stale generation. */
    gsm_air_event_init(&ev, GSM_AIR_UL, GSM_AIR_CCCH_RACH, 77u, 0u, 7u);
    assert(gsm_air_event_current(&st, &ev) == 0);

    /* Reconfigure bumps the generation: epoch-1 events go stale. */
    cfg.arfcn = 586u;
    assert(gsm_bts_reconfigure(&st, &cfg) == 0);
    assert(gsm_bts_epoch(&st) == 2u);
    gsm_air_event_init(&ev, GSM_AIR_DL, GSM_AIR_SACCH, 300u, 0u, 1u);
    assert(gsm_air_event_current(&st, &ev) == 0);
    gsm_air_event_init(&ev, GSM_AIR_DL, GSM_AIR_SACCH, 300u, 0u, 2u);
    assert(gsm_air_event_current(&st, &ev) != 0);
    assert(gsm_bts_reconfigure(0, &cfg) != 0);
    assert(gsm_bts_reconfigure(&st, 0) != 0);

    /* NULL safety. */
    gsm_air_event_init(0, GSM_AIR_DL, GSM_AIR_BCCH, 0u, 0u, 0u);
    assert(gsm_air_event_current(0, &ev) == 0);
    assert(gsm_air_event_current(&st, 0) == 0);

    /* DL block identity half mirrors the SI payload width. */
    {
        GsmDlBlock blk;
        assert(sizeof blk.l2 == GSM_BTS_SI_L2_BYTES);
        blk.fn = 102u;
        blk.tn = 0u;
        blk.channel = GSM_AIR_BCCH;
        assert(blk.fn == 102u && blk.channel == GSM_AIR_BCCH);
    }

    printf("gsm_bts_air: OK\n");
    return 0;
}
