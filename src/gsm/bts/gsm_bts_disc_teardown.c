/* Deferred DISC/FACCH teardown boundary for BTS service transactions. */

#include "gsm_bts_disc_teardown.h"
#include "gsm/radio/radio_ports.h"

#include <stddef.h>

/* Deferred DISC teardown across an in-flight serving FACCH UA
 * (dual-responder race: one UL DISC arms both the port-path DISC and the
 * FACCH UA, and the port completion can land mid-UA-block).  The teardown
 * the DISC completion would run immediately is recorded here instead and
 * fired when OUR UA completes (BTS-TIMELINE publish in the service
 * path above) or dies (rf_facch_dl_invalidate).  The token lives with the
 * BTS ledger so machines cannot share teardown state and snapshot/reset
 * boundaries retain the real transaction. */

static int rf_disc_teardown_facch_in_flight(const GsmBtsState *bts)
{
    const GsmBtsFacchDlState *s = &bts->facch_dl;

    /* Target-channel completions publish through the explicit target seam,
     * which carries no deferred hook; a target block is never OUR UA, so
     * only a serving in-flight block defers the teardown. */
    if (!s->valid || (!s->pub.pending && !s->pub.air_pending))
        return 0;
    return !(s->pub.source == COBBA_RF_FACCH_DL_SOURCE_UA &&
             (s->pub.provenance & COBBA_RF_FACCH_DL_TARGET_FLAG) != 0u);
}

void rf_disc_mo_deferred_teardown(GsmBtsState *bts,
                                          CobbaRadio *radio,
                                          CobbaObserverState *obs,
                                          int bts_on, int bts_locked,
                                          uint64_t now_s,
                                          int preserve_history)
{
    if (!rf_ua_mo_disc_deferred(bts))
        return;
    /* Retire the receiver tuple held by the legacy deferred-MO token before
     * dropping that one-shot token. */
    rf_bts_assignment_invalidate_state(bts, radio, NULL, obs,
                                       bts_on, bts_locked, now_s, 0, 0);
    rf_ua_mo_disc_deferred_cleanup(bts, radio, preserve_history);
}

void rf_disc_complete_teardown(GsmBtsState *bts, CobbaRadio *radio,
                                      CobbaObserverState *obs, int bts_on,
                                      int bts_locked, uint64_t now_s)
{
    /* Dual-responder race (5110 call-2): the UL DISC also armed a serving
     * FACCH UA, and this completion lands mid-UA-block.  A real BTS has one
     * responder and never tears down mid-UA, so defer the invalidate until
     * OUR UA completes or dies instead of zeroing the assignment under it. */
    if (rf_disc_teardown_facch_in_flight(bts)) {
        bts->disc.deferred_teardown_seq = bts->disc.seq;
        return;
    }
    /* The completed network UA is the physical release boundary in the
     * port-only path.  Do not wait for an MDI/op02 side channel to clear the
     * BTS-owned assignment.  Preserve the old deferred-MO cleanup if that
     * one-shot token is present in a legacy transaction. */
    if (rf_ua_mo_disc_deferred(bts)) {
        rf_disc_mo_deferred_teardown(bts, radio, obs, bts_on, bts_locked,
                                     now_s, 1);
    } else {
        rf_bts_assignment_invalidate_state(bts, radio, NULL, obs,
                                           bts_on, bts_locked, now_s, 0, 0);
        /* The handset's retained configuration has its own lifetime. */
    }
}

void rf_disc_teardown_fire_deferred(GsmBtsState *bts, CobbaRadio *radio,
                                    CobbaObserverState *obs, int bts_on,
                                    int bts_locked, uint64_t now_s)
{
    int deferred_mo;

    if (!bts->disc.deferred_teardown_seq)
        return;
    /* Stale token (ledger wiped or superseded since deferral): drop it. */
    if (bts->disc.seq != bts->disc.deferred_teardown_seq ||
        !bts->disc.delivered) {
        bts->disc.deferred_teardown_seq = 0u;
        return;
    }
    bts->disc.deferred_teardown_seq = 0u;
    deferred_mo = rf_ua_mo_disc_deferred(bts);
    /* An overlapping clear already retired the assignment; without the
     * one-shot MO token there is nothing left to tear down. */
    if (!deferred_mo && !radio->rx_assignment.valid)
        return;
    /* The FACCH UA this teardown waited for is now complete or gone; run
     * the same teardown the DISC completion deferred. */
    if (deferred_mo) {
        rf_disc_mo_deferred_teardown(bts, radio, obs, bts_on, bts_locked,
                                     now_s, 1);
    } else {
        rf_bts_assignment_invalidate_state(bts, radio, NULL, obs,
                                           bts_on, bts_locked, now_s, 0, 0);
    }
}
