/* BTS config (refactor Phase 9.11q).
 * Normalize, copy, and install. Cross-file helpers use local transitional
 * declarations plus gsm/radio/radio_ports.h and harness/rf_trace.h for
 * diagnostics. */

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_agch.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_owner.h"
#include "gsm/radio/radio_ports.h"
#include "harness/rf_trace.h"

/* Cross-file helpers arrive via gsm/radio/radio_ports.h above. */

/* Lab-cell carrier override for models whose scan plan skips the frozen
 * ARFCN-1 allocation (6150 tunes 11..134, never 1..10; the NSK-3/NSK-1
 * single-band 1800 handsets never tune GSM 900 at all). BTS_ARFCN=<n>
 * moves the BCCH carrier AND the Immediate-Assignment channel together, so
 * the downlink identity gates (assign == carrier) stay coherent. Unset or
 * outside the 10-bit ARFCN space (1..1023) means "no override" (-1): the
 * frozen native allocation is untouched. */
/* Pure BTS_ARFCN value parser for the application edge (machine_init and
 * friends): NULL/empty/out-of-band means "no override" (-1).  The
 * environment lookup itself lives at the edge — this package never
 * touches the environment. */
int gsm_bts_parse_carrier_override(const char *v)
{
    char *end = NULL;
    long a;
    if (!v || !*v)
        return -1;
    a = strtol(v, &end, 0);
    if (end == v || *end != '\0' || a < 1L || a > 1023L)
        return -1;
    return (int)a;
}

static int rf_bts_config_normalize(const CobbaRfBtsConfig *config,
                                   CobbaRfBtsConfig *normalized)
{
    GsmAgchAssignment assignment;

    if (!config || !normalized)
        return 0;
    *normalized = *config;

    if (!normalized->agch_assignment_valid) {
        /* A zeroed legacy fixture means "use the one frozen native
         * allocation".  Nonzero fields with the valid bit clear are not a
         * second implicit configuration; reject them instead of silently
         * replacing them. */
        if (normalized->agch_tn != 0u || normalized->agch_subslot != 0u ||
            normalized->agch_tsc != 0u || normalized->agch_arfcn != 0u)
            return 0;
        normalized->agch_assignment_valid = 1;
        normalized->agch_tn = GSM_AGCH_FIXED_TN;
        normalized->agch_subslot = GSM_AGCH_FIXED_SUBSLOT;
        normalized->agch_tsc = GSM_AGCH_FIXED_TSC;
        normalized->agch_arfcn = GSM_AGCH_FIXED_ARFCN;
    }

    assignment.tn = normalized->agch_tn;
    assignment.subslot = normalized->agch_subslot;
    assignment.tsc = normalized->agch_tsc;
    assignment.arfcn = normalized->agch_arfcn;
    if (gsm_agch_assignment_is_canonical(&assignment))
        return 1;
    /* The override keeps the frozen TN/subslot/TSC and moves only the RF
     * channel onto the edge-blessed lab carrier. Anything else stays
     * rejected. */
    {
        int carrier = (normalized->lab_carrier_override >= 1 &&
                       normalized->lab_carrier_override <= 1023)
                          ? normalized->lab_carrier_override : -1;
        if (carrier > 0 &&
            assignment.tn == GSM_AGCH_FIXED_TN &&
            assignment.subslot == GSM_AGCH_FIXED_SUBSLOT &&
            assignment.tsc == GSM_AGCH_FIXED_TSC &&
            assignment.arfcn == (uint16_t)carrier)
            return 1;
    }
    return 0;
}

int rf_bts_config_copy(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t emit_qs, int sync_pending, int release_resync, int *dirty, uint64_t *service_qs, int *valid, const CobbaRfBtsConfig *config) {
    CobbaRfBtsConfig normalized;

    if (!rf_bts_config_normalize(config, &normalized))
        return 0;
    rf_master_service_invalidate(dirty, service_qs, valid);
    /* Reconfiguration retires any deferred DISC teardown with the old BTS
     * generation; the token is state-owned and must not cross this boundary. */
    bts->disc.deferred_teardown_seq = 0u;
    /* BTS reconfiguration is a lifecycle boundary for the physical bridge:
     * invalidate the dedicated receiver assignment and every pending/air
     * event before publishing the replacement network snapshot. */
    CobbaRfOwner cobba_owner = { 0 };
    cobba_owner.bts = bts;
    cobba_owner.radio = radio;
    cobba_owner.handset = handset;
    cobba_owner.observer = obs;
    cobba_owner.bts_on = &(bts_on);
    cobba_owner.bts_locked = &(bts_locked);
    cobba_owner.bts_emit_qs = &(emit_qs);
    cobba_owner.ctsi_sync_pending = &(sync_pending);
    cobba_owner.ctsi_release_resync = &(release_resync);
    cobba_rf_bts_rx_assignment_clear(&cobba_owner);
    if (bts->rach.pending || bts->rach.air_pending) {
        bts->rach.pending = 0;
        bts->rach.air_pending = 0;
        bts->rach.config_invalidated_count++;
    }
    bts->scan_rach_arfcn = 0;
    if (bts->page.pending || bts->page.air_pending) {
        bts->page.pending = 0;
        bts->page.air_pending = 0;
        bts->page.invalid_count++;
    }
    if (bts->lu_accept.pending || bts->lu_accept.air_pending) {
        bts->lu_accept.pending = 0;
        bts->lu_accept.air_pending = 0;
        bts->lu_accept.invalidated_count++;
    }
    if (bts->release.pending || bts->release.air_pending) {
        bts->release.pending = 0;
        bts->release.air_pending = 0;
        bts->release.invalidated_count++;
    }
    if (bts->disc.pending || bts->disc.air_pending) {
        bts->disc.pending = 0;
        bts->disc.air_pending = 0;
        bts->disc.invalidated_count++;
    }
    rf_agch_invalidate(bts, radio, handset, obs, bts_on, bts_locked, emit_qs, sync_pending, release_resync, 1u);
    /* Single owner (Phase 9.5e): the normalized snapshot lives in the
     * nested BTS runtime. gsm_bts_reconfigure accepts unconditionally with
     * a saturating bump; the install wrapper's frozen-identical early
     * return reaches no counter. (The legacy counter wrapped to 1
     * after 2^32 installs; the BTS counter saturates instead. The old
     * wrap path was unreachable in practice and had no gate coverage.) */
    {
        GsmBtsConfig bts_cfg;
        typedef char bts_config_layout_check
            [(sizeof bts_cfg == sizeof normalized) ? 1 : -1];
        (void)sizeof(bts_config_layout_check);
        memcpy(&bts_cfg, &normalized, sizeof bts_cfg);
        gsm_bts_reconfigure(bts, &bts_cfg);
    }
    ++bts->rach_epoch;
    if (bts->rach_epoch == 0)
        bts->rach_epoch = 1;
    /* The common-control filler is also burst/BSIC encoded, so an explicit
     * network reconfiguration must invalidate it along with the SI cache. */
    radio->ccch_ready = 0;
    return 1;
}

int cobba_rf_install_scan_cell(CobbaRfOwner *o, const CobbaRfBtsConfig *config, int dbm)
{
    CobbaRfBtsConfig normalized;
    if (!o || !o->bts || !o->radio || !o->bts->frozen ||
        (o->bts->rach.air_pending && o->bts->scan_rach_arfcn) ||
        !rf_bts_config_normalize(config, &normalized) || !normalized.arfcn ||
        normalized.arfcn > 1023u || normalized.arfcn == o->bts->cfg.arfcn ||
        normalized.bsic > 63u || normalized.agch_arfcn != normalized.arfcn || dbm < -130 || dbm > 0)
        return 0;
    memcpy(&o->bts->scan_cell, &normalized, sizeof o->bts->scan_cell);
    if (!o->radio->cells_explicit) {
        o->radio->cell_arfcn[1] = normalized.arfcn;
        o->radio->cell_dbm[1] = dbm;
        o->radio->ncells = 2;
    }
    return 1;
}

int rf_bts_select_rach_cell(CobbaRfOwner *o, uint16_t arfcn)
{
    GsmBtsState *bts = o->bts;
    if (arfcn != bts->scan_cell.arfcn ||
        bts->rach.emitted_bsic != bts->scan_cell.bsic ||
        !*o->bts_on || o->radio->rx_assignment.valid)
        return 0;

    /* Both local cells share a clock. A decoded RACH selects the other
     * broadcaster even when the receiver is making a short measurement
     * between bursts. Carry only a current SCH map for that carrier. */
    CobbaRadio *radio = o->radio;
    CobbaRfRetuneAnchor *a = &radio->retune_anchor;
    const bool measuring = cobba_rf_retune_matches(bts, radio, *o->bts_on, *o->bts_phase_qs, arfcn);
    const bool continuous = *o->bts_locked && (o->handset->synth_arfcn == arfcn || measuring) &&
        cobba_rf_timing_map_current(bts, radio, *o->bts_on, *o->bts_phase_qs);
    const GsmBtsConfig previous = bts->cfg;
    CobbaRfBtsConfig next;
    memcpy(&next, &bts->scan_cell, sizeof next);
    if (!rf_bts_config_copy(bts, o->radio, o->handset, o->observer,
                            *o->bts_on, *o->bts_locked, *o->bts_emit_qs,
                            *o->ctsi_sync_pending, *o->ctsi_release_resync,
                            o->rf_master_service_dirty, o->rf_master_service_qs,
                            o->rf_master_service_valid, &next))
        return 0;

    if (continuous) {
        radio->timing_map.bts_epoch = bts->epoch;
        if (measuring)
            a->bts_epoch = bts->epoch;
    }
    bts->scan_cell = previous;
    bts->rach.request_cfg_epoch = bts->epoch;
    rf_trace_bts_config_reconfigure(bts->cfg.plmn, bts->cfg.lac, bts->cfg.cid,
                                    bts->cfg.arfcn, bts->cfg.bsic);
    return 1;
}

void cobba_rf_install_bts_config(CobbaRfOwner *o, const CobbaRfBtsConfig *config) {
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    int bts_locked = *o->bts_locked;
    uint64_t bts_emit_qs = *o->bts_emit_qs;
    int ctsi_sync_pending = *o->ctsi_sync_pending;
    int ctsi_release_resync = *o->ctsi_release_resync;
    int *master_dirty = o->rf_master_service_dirty;
    uint64_t *master_qs = o->rf_master_service_qs;
    int *master_valid = o->rf_master_service_valid;
    CobbaRfBtsConfig normalized;

    rf_lazy(o);
    if (!config)
        return;
    if (!rf_bts_config_normalize(config, &normalized)) {
        rf_trace_bts_config_rejected(GSM_AGCH_FIXED_TN,
                                     GSM_AGCH_FIXED_SUBSLOT,
                                     GSM_AGCH_FIXED_TSC,
                                     GSM_AGCH_FIXED_ARFCN);
        return;
    }
    if (bts->frozen) {
        if (memcmp(&bts->cfg, &normalized, sizeof bts->cfg) != 0)
            rf_trace_bts_config_frozen_reject();
        return;
    }
    if (!rf_bts_config_copy(bts, radio, handset, obs, *bts_on, bts_locked, bts_emit_qs, ctsi_sync_pending, ctsi_release_resync, master_dirty, master_qs, master_valid, config))
        return;
    rf_trace_bts_config_install(bts->cfg.plmn, bts->cfg.lac, bts->cfg.cid,
                                bts->cfg.arfcn, bts->cfg.bsic,
                                bts->cfg.ccch_conf, bts->cfg.att,
                                bts->cfg.rach, bts->cfg.agch_tn,
                                bts->cfg.agch_subslot, bts->cfg.agch_tsc,
                                bts->cfg.agch_arfcn);
}

/* Phase 9.8y: set_rx (BTS-owned since 9.11q). */

void cobba_rf_set_rx_enabled(CobbaRfOwner *o, int enabled)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    uint64_t bts_emit_qs = *o->bts_emit_qs;
    int ctsi_sync_pending = *o->ctsi_sync_pending;
    int ctsi_release_resync = *o->ctsi_release_resync;
    rf_lazy(o);
    int was = handset->rx_enabled;
    int next = enabled ? 1 : 0;
    if (!next)
        handset->source_seeded = 0;
    if (next && !handset->rx_enabled && obs->fifoprov_on &&
        !obs->fifoprov_mode2 && !obs->fifoprov_xcch &&
        !obs->fifoprov_armed) {
        /* One bounded first-window ledger.  The bridge-side trace already
         * has the DSP mode/descriptor; this layer records the exact queued
         * source interval without consulting or retiming the BTS clock. */
        obs->fifo_trace_frame = 0u;
        obs->fifo_trace_total = 736u;
        obs->fifo_trace_left = 736u;
        obs->fifo_trace_index = 0u;
        obs->fifoprov_armed = 1;
        rf_trace_fifoprov_arm(obs->fifo_trace_total, handset->fifo_count,
                              handset->fifo_clocked ? 1u : 0u, radio->fn,
                              radio->last_sched_pos);
    }
    handset->rx_enabled = next;
    if (next != was)
        rf_reentrytrace(bts, radio, handset, obs, bts_emit_qs, ctsi_sync_pending, ctsi_release_resync, next ? "rx-arm" : "rx-disarm");
}

/* Phase 9.8y: snapshot (BTS-owned since 9.11q). */

void cobba_rf_bts_config_snapshot(const GsmBtsState *bts, GsmBtsConfig *out) {
    const GsmBtsConfig *in = &bts->cfg;
    out->lac = in->lac;
    out->cid = in->cid;
    out->arfcn = in->arfcn;
    out->bsic = in->bsic;
    out->ccch_conf = in->ccch_conf;
    out->bs_ag_blks_res = in->bs_ag_blks_res;
    out->bs_pa_mfrms = in->bs_pa_mfrms;
    out->t3212 = in->t3212;
    out->att = in->att;
    out->cell_options = in->cell_options;
    out->cell_sel_par[0] = in->cell_sel_par[0];
    out->cell_sel_par[1] = in->cell_sel_par[1];
    out->ncc_permitted = in->ncc_permitted;
    memcpy(out->plmn, in->plmn, sizeof out->plmn);
    memcpy(out->rach, in->rach, sizeof out->rach);
    out->agch_assignment_valid = in->agch_assignment_valid;
    out->agch_tn = in->agch_tn;
    out->agch_subslot = in->agch_subslot;
    out->agch_tsc = in->agch_tsc;
    out->agch_arfcn = in->agch_arfcn;
}

/* Phase 9.8y: observer-env-refresh (BTS-owned since 9.11q; observer role moves in Phase 11). */

void rf_observer_env_refresh(CobbaHandset *handset, CobbaObserverState *obs, int *log_on)
{
    if (log_on)
        *log_on = obs->observer_cfg.log_on;
    handset->xcchmap_on = obs->observer_cfg.xcchmap_on;
    obs->servetrace_on = obs->observer_cfg.servetrace_on;
    obs->servetrace_lo = obs->observer_cfg.servetrace_lo;
    obs->servetrace_hi = obs->observer_cfg.servetrace_hi;
    obs->servetrace_n = 0u;
    obs->reentrytrace_on = obs->observer_cfg.reentrytrace_on;
    obs->reentrytrace_n = 0u;
    memcpy(obs->reentrytrace_lo, obs->observer_cfg.reentrytrace_lo,
           sizeof obs->reentrytrace_lo);
    memcpy(obs->reentrytrace_hi, obs->observer_cfg.reentrytrace_hi,
           sizeof obs->reentrytrace_hi);
}
