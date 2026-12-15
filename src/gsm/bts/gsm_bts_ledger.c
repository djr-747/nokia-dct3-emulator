/* BTS session ledger emitters (refactor Phase 9.11c).
 * Read-only copies of session state extracted verbatim from the mad2
 * sources. Declarations live in the mad2 RF header transitionally.
 * is a later slice with its own tests. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_agch.h"
#include "gsm/bts/gsm_bts_codec_frame.h"
#include "gsm/bts/gsm_bts_disc.h"
#include "gsm/bts/gsm_bts_facch_dl.h"
#include "gsm/bts/gsm_bts_lu_accept.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/bts/gsm_bts_rach.h"
#include "gsm/bts/gsm_bts_release.h"
#include "gsm/bts/gsm_bts_rx_assignment.h"
#include "gsm/bts/gsm_bts_traffic_svc.h"
#include "gsm/bts/gsm_bts_ua.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_ports.h"

void cobba_rf_rach_ledger(CobbaRfOwner *o, GsmBtsRach *out)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (out)
        memcpy(out, &bts->rach, sizeof *out);
}

void cobba_rf_agch_ledger(CobbaRfOwner *o, GsmBtsAgch *out)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (out)
        memcpy(out, &bts->agch, sizeof *out);
}

void cobba_rf_ua_ledger(CobbaRfOwner *o, GsmBtsUa *out)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (out)
        memcpy(out, &bts->ua, sizeof *out);
}

void cobba_rf_facch_dl_ledger(CobbaRfOwner *o, GsmBtsFacchDl *out)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (out)
        *out = bts->facch_dl.pub;
}

void cobba_rf_lu_accept_ledger(CobbaRfOwner *o, GsmBtsLuAccept *out)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (out)
        memcpy(out, &bts->lu_accept, sizeof *out);
}

void cobba_rf_release_ledger(CobbaRfOwner *o, GsmBtsRelease *out)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (out)
        memcpy(out, &bts->release, sizeof *out);
}

/* Registration-ledger snapshot shape (perf: Callgrind showed this snapshot
 * at ~28% of a 20M-step boot — the LU/release/DISC burst-bit arrays are
 * ~2KB of every 2.4KB snapshot and NO consumer reads them). Only the
 * reactive prefix of each record is copied (everything before the L2
 * array, which starts the air-image tail); the L2/burst tails are neither
 * copied nor zeroed (the memset covered them and cost ~300 iterations per
 * snapshot for bytes no consumer reads — Callgrind showed the clone at
 * ~735 iterations/step). Copy coverage must stay in sync with the
 * consumers:
 *  - every field of snapshot_fingerprint() in
 *    src/harness/provenance/registration_bts_observer.c (observer stage
 *    machine + trace delta),
 *  - the extra fields of ledgers_cleared_after_disc() there (emitted /
 *    wave_valid / native_config_epoch on release+DISC, deferred teardown —
 *    the DISC token lives AFTER its burst array and is copied explicitly),
 *  - the whole cell (observer identity, served-cell evidence,
 *    cell_matches, latch_completion).
 * The _Static_asserts below fail the build on any record layout change so
 * a new field forces a conscious snapshot review. If you start reading an
 * L2/burst array from the ledger, add it to the copy list. */
_Static_assert(sizeof(GsmBtsLuAccept) == 744u,
               "registration snapshot: lu layout changed, review prefix");
_Static_assert(sizeof(GsmBtsRelease) == 768u,
               "registration snapshot: release layout changed, review prefix");
_Static_assert(sizeof(GsmBtsDisc) == 752u,
               "registration snapshot: disc layout changed, review prefix");

void cobba_rf_registration_ledger(const CobbaRfOwner *o,
                                  GsmBtsRegistrationLedger *out)
{
    const GsmBtsState *bts;
    const CobbaRadio *radio;
    unsigned bts_on;
    unsigned bts_locked;

    if (!out)
        return;
    if (!o || !o->bts) {
        memset(out, 0, sizeof *out);
        return;
    }

    /* This seam deliberately avoids rf_lazy()/service calls: taking the
     * snapshot must not initialize, advance, or otherwise mutate the RF. */
    bts = o->bts;
    radio = o->radio;
    bts_on = (o->bts_on && *o->bts_on) ? 1u : 0u;
    bts_locked = (o->bts_locked && *o->bts_locked) ? 1u : 0u;
    memcpy(&out->cell, &bts->cfg, sizeof out->cell);
    out->config_epoch = bts->epoch;
    out->bts_timeline = bts_on;
    out->bts_locked = bts_locked;
    out->bts_cfg_frozen = bts->frozen ? 1u : 0u;
    out->master_cycle = bts->clock.cycle;
    out->master_qs = bts->clock.qs;
    out->emitted_qs = o->bts_emit_qs ? *o->bts_emit_qs : 0u;
    out->bts_phase_qs = o->bts_phase_qs ? *o->bts_phase_qs : 0u;
    if (radio)
        memcpy(&out->assignment, &radio->rx_assignment,
               sizeof out->assignment);
    else
        memset(&out->assignment, 0, sizeof out->assignment);
    memcpy(&out->lu_accept, &bts->lu_accept,
           __builtin_offsetof(GsmBtsLuAccept, l2));
    memcpy(&out->release, &bts->release,
           __builtin_offsetof(GsmBtsRelease, l2));
    memcpy(&out->disc, &bts->disc, __builtin_offsetof(GsmBtsDisc, l2));
    out->disc.deferred_teardown_seq = bts->disc.deferred_teardown_seq;
}

void cobba_rf_disc_ledger(CobbaRfOwner *o, GsmBtsDisc *out)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (out)
        memcpy(out, &bts->disc, sizeof *out);
}

static int rf_bts_tch_assignment_active(const GsmBtsState *bts,
                                        const GsmBtsRxAssignment *a,
                                        int bts_on, int bts_locked)
{
    return bts && a && bts_on && bts_locked && bts->frozen &&
           a->valid && a->locked && a->config_frozen &&
           a->generation != 0u &&
           a->generation == bts->assignment_generation &&
           a->config_epoch != 0u && a->config_epoch == bts->epoch &&
           a->source_seq != 0u && a->transaction_seq != 0u &&
           a->channel_type == 1u && a->subslot == 0u && a->tn < 8u &&
           a->tsc < 8u && a->arfcn != 0u && a->arfcn <= 1023u &&
           a->bsic < 64u;
}

void cobba_rf_traffic_service_note(CobbaRfOwner *o)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    int bts_locked = *o->bts_locked;
    const GsmBtsRxAssignment *a = &radio->rx_assignment;

    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    /* P03 is the observed hardware service edge. Bind it to the active
     * frozen BTS TCH/F assignment; handset descriptor state is not RF identity. */
    if (!bts_on || !rf_bts_tch_assignment_active(bts, a, *bts_on,
                                                  bts_locked))
        return;
    bts->traffic_svc.seq++;
    rf_p1_generation_bump(radio);
    bts->traffic_svc.assignment_generation = a->generation;
    bts->traffic_svc.arfcn = a->arfcn;
    bts->traffic_svc.bsic = a->bsic;
    bts->traffic_svc.channel_type = a->channel_type;
    bts->traffic_svc.tn = a->tn;
    bts->traffic_svc.subslot = a->subslot;
    bts->traffic_svc.tsc = a->tsc;
}

void cobba_rf_traffic_svc_ledger(CobbaRfOwner *o, GsmBtsTrafficSvc *out)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (out)
        memcpy(out, &bts->traffic_svc, sizeof *out);
}

void cobba_rf_codec_frame_note(CobbaRfOwner *o, uint64_t deadline)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    int bts_locked = *o->bts_locked;
    const GsmBtsRxAssignment *a = &radio->rx_assignment;

    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (!deadline || !bts_on ||
        !rf_bts_tch_assignment_active(bts, a, *bts_on, bts_locked))
        return;
    ++bts->codec_frame.seq;
    if (!bts->codec_frame.seq)
        ++bts->codec_frame.seq;
    rf_p1_generation_bump(radio);
    bts->codec_frame.deadline = deadline;
    bts->codec_frame.assignment_generation = a->generation;
    bts->codec_frame.config_epoch = a->config_epoch;
    bts->codec_frame.native_config_epoch = a->native_config_epoch;
    bts->codec_frame.arfcn = a->arfcn;
    bts->codec_frame.bsic = a->bsic;
    bts->codec_frame.channel_type = a->channel_type;
    bts->codec_frame.tn = a->tn;
    bts->codec_frame.subslot = a->subslot;
    bts->codec_frame.tsc = a->tsc;
    bts->codec_frame.serial_rx_enabled = 1u;
}

void cobba_rf_codec_frame_ledger(CobbaRfOwner *o, GsmBtsCodecFrame *out)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (out)
        memcpy(out, &bts->codec_frame, sizeof *out);
}
