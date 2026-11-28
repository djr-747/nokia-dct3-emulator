/* COBBA BTS-clock sync (refactor Phase 9B-4).
 * CTSI/air-cursor advance + skip-side sync advance, FCCH sync, detector
 * sync, air-cursor refresh, and last-frame/pos readers — moved from
 * gsm/radio/gsm_radio_sync.c (which cannot take the aggregate state
 * header under gsmpurity) and narrowed from field bundles to
 * CobbaRfState*. Helpers owned elsewhere (rf_lazy, tx-bridge reset,
 * rf_trace_*, gsm_ts0_sched) stay linked via the port headers below. */

#include <stdint.h>

#include "mad2/cobba.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_ports.h"
#include "harness/rf_trace.h"

void cobba_rf_sync_advance(CobbaRfOwner *o, uint32_t quarter_symbols) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    /* In independent-BTS mode the handset's timing estimate belongs to the
     * CTSI mapping, not to the network clock.  The source is derived from the
     * master cycle and has a fixed BTS phase for this zero-drift baseline. */
    if (rf->handset.synclen > 0)
        rf->radio.acquisition.fcch_len = rf->handset.synclen;
    if (rf->bts_on)
        return;
    rf->radio.sync_advance = quarter_symbols;
    if (rf->log_on)
        rf_trace_sync_advance(quarter_symbols, rf->radio.nreads,
                              rf->radio.acquisition.fcch_len);
}

void cobba_rf_sync_fcch(CobbaRfOwner *o, uint32_t quarter_symbols_until_burst) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    /*
     * The confirmation table starts on the frame-30 FCCH: its following gaps are
     * 10,11,10,10,10,10,11 frames, exactly the sequence block03 schedules.  Put
     * that burst at the firmware's recovered timing reference instead of applying
     * a run-specific absolute displacement to the free-running air clock.
     */
    const uint32_t mf_reads = 51u * (uint32_t)rf->radio.acquisition.rpf;
    const uint32_t frame30 = 30u * (uint32_t)rf->radio.acquisition.rpf;
    uint32_t future = (rf->radio.nreads + quarter_symbols_until_burst) % mf_reads;
    uint32_t advance = (frame30 + mf_reads - future) % mf_reads;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    cobba_rf_sync_advance(&cobba_owner, advance);
}

void cobba_rf_detector_sync(CobbaRfOwner *o, uint16_t now_block, uint16_t target_block) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    if (rf->radio.acquisition.detector_synced)
        return;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    if (rf->handset.syncadv_set)
        cobba_rf_sync_advance(&cobba_owner, (uint32_t)rf->handset.syncadv);
    /* Detection synchronizes the handset's local counters to an external air
     * clock; it cannot move that air clock.  The former default rewrote the
     * synthesized schedule at this point and severed a valid FCCH sequence.
     * Keep the explicit override as a diagnostic, but production only latches
     * the resident event.  Preserve the detector's block result for the CTSI
     * mapping ledger instead of discarding it; no absolute BTS FN is inferred
     * here. */
    rf->radio.acquisition.detector_now_block = now_block;
    rf->radio.acquisition.detector_target_block = target_block;
    rf->radio.acquisition.detector_air_qs = rf->bts_on
                         ? rf->bts.clock.qs + (uint64_t)rf->bts_phase_qs
                         : (uint64_t)rf->radio.nreads + rf->radio.sync_advance;
    rf->radio.acquisition.detector_local_qs = rf->bts.clock.qs;
    rf->radio.acquisition.detector_local_cycle = rf->bts.clock.cycle;
    if (rf->radio.acquisition.last_fcch_valid) {
        rf->radio.acquisition.fcch_reference_qs = rf->radio.acquisition.last_fcch_qs;
        rf->radio.acquisition.fcch_reference_valid = 1;
    }
    rf->radio.acquisition.detector_synced = 1;
    /* FCCH detector acceptance is a rare state transition, not a sample-path
     * event.  Keep one bounded record in the existing pair trace so a long
     * free-run can tell us whether the resident DSP actually handed timing to
     * the bridge before the first SCH window. */
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(rf);
    if (rf->observer.fcchpairtrace_on)
        rf_trace_detector_sync(
                (unsigned)now_block, (unsigned)target_block,
                cobba_rf_time(&cobba_owner2), cobba_rf_last_frame(&cobba_owner2), cobba_rf_last_pos(&cobba_owner2),
                (unsigned long long)rf->radio.acquisition.fcch_reference_qs,
                rf->radio.acquisition.fcch_reference_valid, rf->bts_on,
                (unsigned long long)rf->bts.clock.qs,
                (unsigned long long)rf->radio.acquisition.detector_air_qs,
                (unsigned long long)rf->radio.acquisition.detector_local_qs,
                (unsigned long long)rf->bts_emit_qs,
                (unsigned long long)rf->radio.acquisition.detector_local_cycle,
                (unsigned long long)(rf->radio.acquisition.detector_local_cycle % 12u),
                (unsigned long long)rf->radio.acquisition.last_fcch_qs,
                (unsigned long long)rf->radio.acquisition.fcch_reference_qs);
}

void rf_refresh_air_cursor(GsmBtsState *bts, CobbaRadio *radio,
                           int bts_on, uint32_t bts_phase_qs)
{
    uint64_t sched_read64 = bts_on
                          ? bts->clock.qs + (uint64_t)bts_phase_qs
                          : (uint64_t)radio->nreads + radio->sync_advance;
    uint64_t rpf = (uint64_t)(unsigned)radio->acquisition.rpf;
    radio->fn = (uint32_t)(sched_read64 / rpf);
    radio->last_sched_pos = (uint32_t)(sched_read64 % rpf);
    radio->last_burst = gsm_ts0_sched(radio->fn % 51u);
    /* Compatibility snapshot only: in BTS mode nreads is derived from master
     * time and is not the source cursor advanced by DSP reads or receive arms. */
    if (bts_on)
        radio->nreads = (uint32_t)sched_read64;
}

uint32_t cobba_rf_last_frame(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    if (rf->bts_on) rf_refresh_air_cursor(&rf->bts, &rf->radio, rf->bts_on, rf->bts_phase_qs);
    return rf->radio.fn;
}

uint32_t cobba_rf_last_pos(CobbaRfOwner *o) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    if (rf->bts_on) rf_refresh_air_cursor(&rf->bts, &rf->radio, rf->bts_on, rf->bts_phase_qs);
    return rf->radio.last_sched_pos;
}

/* Phase 9.8u: advance folded from the mad2 sources. */

void cobba_rf_advance(CobbaRfOwner *o, uint32_t quarter_symbols) {
    CobbaRfState *rf = o->state;
    rf_lazy(&rf->bts, &rf->radio, &rf->handset, &rf->observer, &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle, &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg);
    if (rf->bts_on) {
        /* CTSI expiry is a local timer event.  The independent BTS clock has
         * already advanced from cobba_rf_master_cycle(st); do not reconcile or
         * skip its phase after the fact. */
        rf->radio.interval_reads = 0;
        rf_refresh_air_cursor(&rf->bts, &rf->radio, rf->bts_on, rf->bts_phase_qs);
        return;
    }
    /* The FCCH hunt stimulus is still calibrated against its block-read clock.
     * Reconcile off-air CTSI intervals only after the real post-SCH xCCH command
     * arms normal-burst reception; applying both clocks during hunt double-counts
     * its deliberately sparse reads. */
    if (rf->radio.on && rf->radio.acquisition.fcch_on && rf->radio.acquisition.xcch_on) {
        uint32_t old_fn = rf->radio.nreads / (uint32_t)rf->radio.acquisition.rpf;
        /*
         * One RF sample read represents one quarter-symbol, but not every enabled
         * receiver mode reads continuously.  In RSSI/search modes the DSP may consume
         * only one short block during a full-frame hardware interval.  Reconcile those
         * reads against elapsed air time at the next frame tick; merely testing the
         * radio stream-enable bit made GSM time stall whenever a sparse reader left the
         * stream enabled.
         */
        uint32_t unread = quarter_symbols > rf->radio.interval_reads
                        ? quarter_symbols - rf->radio.interval_reads : 0u;
        rf->radio.nreads += unread;
        rf->radio.interval_reads = 0;
        rf_refresh_air_cursor(&rf->bts, &rf->radio, rf->bts_on, rf->bts_phase_qs);
        uint32_t new_fn = rf->radio.nreads / (uint32_t)rf->radio.acquisition.rpf;
        if (rf->log_on) {
            for (uint32_t fn = old_fn + 1u; fn <= new_fn && rf->nlog < 4096; fn++) {
                char bt = gsm_ts0_sched(fn % 51u);
                (rf->nlog)++;
                rf_trace_rx_off_frame(fn, bt,
                                      fn * (uint32_t)rf->radio.acquisition.rpf);
            }
        }
    }
}
