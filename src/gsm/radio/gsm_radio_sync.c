/* Radio air sync + alignment (refactor Phase 9.11h).
 * Sync advance, detector sync/synced, acquisition reset, FCCH/SCH
 * capture QS, master cycle, frame-at-lead, SCH align, next-xCCH align,
 * and frame align. Diagnostics print through harness/rf_trace.h, so
 * this file performs no console output of its own. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/radio/gsm_radio_tch_audio.h"
#include "harness/rf_trace.h"

int cobba_rf_timing_map_current(const GsmBtsState *bts,
                                const CobbaRadio *radio, int bts_on,
                                uint32_t bts_phase_qs)
{
    return bts && radio && bts_on && bts->frozen && bts->epoch != 0u &&
           radio->timing_map.valid &&
           radio->timing_map.bts_source == (uint8_t)(bts_on != 0) &&
           radio->timing_map.bts_epoch == bts->epoch &&
           radio->timing_map.phase_qs == bts_phase_qs &&
           radio->timing_map.rpf != 0u &&
           radio->timing_map.rpf == (uint32_t)radio->acquisition.rpf;
}

int cobba_rf_serving_timing_map_current(
    const GsmBtsState *bts, const CobbaRadio *radio,
    const CobbaHandset *handset, int bts_on, uint32_t bts_phase_qs,
    uint16_t sample_arfcn)
{
    return cobba_rf_timing_map_current(bts, radio, bts_on, bts_phase_qs) &&
           handset && bts->cfg.arfcn != 0u && bts->cfg.arfcn <= 1023u &&
           handset->synth_arfcn == bts->cfg.arfcn &&
           sample_arfcn == bts->cfg.arfcn;
}

/* A TCH bind on the camped cell inherits serving sync.  The MS never loses
 * the carrier on an intra-cell SDCCH->TCH hop (GSM 05.08: dedicated-mode sync
 * is held via the traffic itself, not via a fresh serving-cell SCH
 * acquisition), so when the stored anchor still describes the live
 * cell/epoch/phase, only the decayed flags are restored. During a
 * measurement on another carrier the check waits for a serving retune.
 * A stale binding or changed timing requires a fresh acquisition. */
void cobba_rf_dedicated_sync_inherit(CobbaRfOwner *o)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    if (!bts || !radio || !handset || !o->bts_on || !o->bts_phase_qs ||
        !o->bts_locked)
        return;
    const GsmBtsRxAssignment *a = &radio->rx_assignment;
    if (!a->valid || !a->locked || !a->config_frozen ||
        a->channel_type != 1u || a->subslot != 0u)
        return;
    if (!*o->bts_on || !bts->frozen || bts->epoch == 0u)
        return;
    /* A delayed return must still belong to the same receiver
     * that bound the delivered Assignment Command. */
    const GsmBtsTrafficAssignment *bind = &bts->traffic_assignment.pub;
    if (!a->generation || a->generation != bts->assignment_generation ||
        a->config_epoch != bts->epoch || !radio->native_channel.valid ||
        !a->native_config_epoch || a->native_config_epoch != radio->native_channel.generation ||
        !bind->history_valid || bind->cfg_epoch != bts->epoch ||
        bind->bound_assignment_generation != a->generation ||
        bind->bound_native_config_epoch != a->native_config_epoch)
        return;
    /* A sentinel synth (UNTUNED/NO_MATCH) is untracked, not away: the DSP
     * demonstrably decodes on-cell while it stands, and the per-sample
     * arfcn/tn/tsc match remains the precise serve guard.  Only a concrete
     * different carrier proves a genuine excursion still in progress. */
    if (a->arfcn == 0u || a->arfcn > 1023u || a->arfcn != bts->cfg.arfcn ||
        (handset->synth_arfcn <= 1023u &&
         handset->synth_arfcn != bts->cfg.arfcn))
        return;
    if (*o->bts_locked && radio->timing_map.valid)
        return;
    /* The anchor content must still be the live one; only flags decayed. */
    if (radio->timing_map.bts_source == 0u ||
        radio->timing_map.bts_epoch != bts->epoch ||
        radio->timing_map.phase_qs != *o->bts_phase_qs ||
        radio->timing_map.rpf == 0u ||
        radio->timing_map.rpf != (uint32_t)(unsigned)radio->acquisition.rpf)
        return;
    *o->bts_locked = 1;
    radio->timing_map.valid = 1u;
}

/* Cross-file helpers arrive via gsm/radio/radio_ports.h above. */
int cobba_rf_detector_synced(CobbaRfOwner *o) {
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
    return radio->acquisition.detector_synced;
}

static void rf_reset_acquisition_tx(CobbaRfOwner *o)
{
    GsmBtsState *bts = o->bts;
    const GsmBtsLuAccept *lu = &bts->lu_accept;
    const GsmBtsRelease *release = &bts->release;
    const GsmBtsDisc *disc = &bts->disc;
    /* A same-cell idle retune retires the RF transport. The completed
     * registration still belongs to the current cell and assignment history. */
    const int keep = !o->radio->rx_assignment.valid &&
        lu->delivered && lu->history_valid && !lu->pending && !lu->air_pending &&
        lu->cfg_epoch == bts->epoch && lu->assignment_generation &&
        release->delivered && release->history_valid && release->ack_valid &&
        !release->pending && !release->air_pending && !release->await_disc &&
        release->cfg_epoch == lu->cfg_epoch && release->disc_ack_valid &&
        release->assignment_generation == lu->assignment_generation &&
        disc->delivered && disc->history_valid && !disc->pending && !disc->air_pending &&
        disc->cfg_epoch == lu->cfg_epoch && !disc->deferred_teardown_seq &&
        disc->assignment_generation == lu->assignment_generation &&
        disc->release_ack_source_seq && disc->release_ack_source_seq == release->disc_ack_source_seq;
    if (!keep) {
        cobba_rf_tx_bridge_reset(o);
        return;
    }
    GsmBtsRelease saved_release = *release;
    GsmBtsDisc saved_disc = *disc;
    cobba_rf_tx_bridge_reset(o);
    saved_release.wave_valid = 0;
    saved_disc.wave_valid = 0;
    bts->release = saved_release;
    bts->disc = saved_disc;
}

void cobba_rf_reset_acquisition(CobbaRfOwner *o)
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
    int *bts_locked = o->bts_locked;
    uint64_t bts_emit_qs = *o->bts_emit_qs;
    int *ctsi_sync_pending = o->ctsi_sync_pending;
    int ctsi_release_resync = *o->ctsi_release_resync;
    int *master_dirty = o->rf_master_service_dirty;
    uint64_t *master_qs = o->rf_master_service_qs;
    int *master_valid = o->rf_master_service_valid;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    rf_master_service_invalidate(master_dirty, master_qs, master_valid);
    rf_reentrytrace(bts, radio, handset, obs, bts_emit_qs, *ctsi_sync_pending, ctsi_release_resync, "acquisition-reset");
    /* A replacement acquisition invalidates the native dedicated-channel
     * epoch and any local physical-lane schedule, but leaves the independent
     * BTS/master clock untouched. */
    CobbaRfOwner cobba_owner = *o;
    cobba_owner.bts = bts;
    cobba_owner.radio = radio;
    cobba_owner.handset = handset;
    cobba_owner.observer = obs;
    cobba_owner.bts_on = bts_on;
    cobba_owner.bts_locked = bts_locked;
    cobba_owner.bts_emit_qs = &(bts_emit_qs);
    cobba_owner.ctsi_sync_pending = ctsi_sync_pending;
    cobba_owner.ctsi_release_resync = &(ctsi_release_resync);
    rf_reset_acquisition_tx(&cobba_owner);
    /* Keep the monotonic BTS/master clock and FIFO transport history intact;
     * this is only the handset acquisition lifecycle.  A stale lock must
     * never be inherited: the dedicated-channel samplers below match on it
     * and serve zero-content images for F/S frames, so the hunt reads
     * guards and parks.  Capture arming, settled gain, and pending CTSI
     * rephase survive a retune; the SCH handoff re-establishes the lock. */
    radio->acquisition.detector_synced = 0;
    /* A tuner retune starts a fresh active detector/counter lifetime but
     * retains any confirmed physical FCCH lattice as holdover.  Global
     * acquisition/source resets remain the detector owner's boundary. */
    gsm_radio_fcch_tune_reset(
        &radio->acquisition, bts->clock.cycle,
        *bts_on ? bts->clock.qs + (uint64_t)*bts_phase_qs
                : (uint64_t)radio->nreads + radio->sync_advance);
    *bts_locked = 0;
    /* The SCH timing map is the same acquisition-lifecycle state as the
     * lock: only the validated SCH handoff builds it, so a fresh
     * acquisition must not inherit it.  A retained map would keep the
     * FACCH/SACCH downlink service running as-if locked while the P04
     * latch serves UNLOCKED, and would present the stale handset-to-BTS
     * anchor as current.  The handoff rebuilds both on re-acquire. */
    radio->timing_map.valid = 0u;
    radio->acquisition.xcch_on = 0;
    radio->acquisition.xcch_pending = 0;
    radio->acquisition.xcch_next = 0;
    radio->acquisition.last_fcch_valid = 0;
    radio->acquisition.fcch_reference_valid = 0;
    radio->acquisition.fcch_reference_qs = 0;
    radio->acquisition.detector_now_block = 0;
    radio->acquisition.detector_target_block = 0;
    radio->acquisition.detector_air_qs = 0;
    radio->acquisition.detector_local_qs = 0;
    radio->acquisition.detector_local_cycle = 0;
    handset->source_seeded = 0;
    radio->capture_valid = 0;
    radio->capture_active = 0;
    radio->capture_count = 0;
    radio->capture_cursor = 0;
    handset->capture_shifted_drain = 0;
    radio->capture_epoch = 0;
    radio->capture_epoch_counter = 0;
    radio->capture_frame = 0u;
    radio->capture_armed_air_qs = 0u;
    radio->capture_armed_epoch = 0u;
    radio->capture_armed_valid = 0u;
    radio->capture_coast_armed_epoch = 0u;
    radio->capture_block_generation = 0;
    radio->capture_setup_arm_generation = 0;
    radio->capture_setup_pending = 0;
    radio->capture_token_valid = 0;
    radio->capture_replay = 0;
    rf_capture_pipeline_clear_previous(radio);
    radio->capture_release_anchor = 0;
    /* Receiver acquisition does not reset the independent BTS service
     * timeline, already emitted uplink air, or queued network replies.
     * Network reconfiguration/full lifetime reset own their retirement. */
    ++bts->rach_epoch;
    if (bts->rach_epoch == 0)
        bts->rach_epoch = 1;
    /* An unemitted legacy handset request still belongs to this local
     * acquisition. Once emitted, its BTS receive boundary is independent. */
    if (bts->rach.pending) {
        bts->rach.pending = 0;
        bts->rach.missed_lock_count++;
    }
}


/* The bridge owns an enabled RF clock. Both page and contention
 * acknowledgement wait for the first burst. Keep ordinary service on
 * the crossing itself, throughout transmission and on loss of lock. */
static bool rf_control_quiet(const GsmBtsState *bts, const CobbaRadio *radio,
                             int bts_locked, uint64_t end)
{
    if (gsm_bts_rach_other_service_quiet(bts))
        return true;
    if (bts->rach.pending || bts->rach.air_pending || bts->page.air_pending ||
        bts->ua.air_pending || bts->lu_accept.pending || bts->lu_accept.air_pending ||
        bts->release.pending || bts->release.air_pending || bts->disc.pending ||
        bts->disc.air_pending || bts->agch.pending || bts->agch.air_pending)
        return false;
    if (bts->page.pending)
        return !bts->ua.pending && bts->page.cfg_epoch == bts->epoch &&
               end < bts->page.block_start_qs && cobba_rf_rach_lock_valid(bts, 1, bts_locked);
    const GsmBtsUa *ua = &bts->ua;
    return ua->pending && end < ua->block_start_qs && bts->frozen && bts->cfg.bsic <= 0x3fu &&
           ua->cfg_epoch == bts->epoch &&
           rf_service_assignment_matches(bts, &radio->rx_assignment, ua->cfg_epoch,
                                         ua->assignment_generation, ua->arfcn, ua->bsic,
                                         ua->tn, ua->subslot, ua->tsc);
}

bool rf_can_advance_quiet_frame(const GsmBtsState *bts, const CobbaRadio *radio,
                                int bts_locked, uint32_t phase_qs, uint64_t rtc)
{
    const uint64_t start = bts->clock.qs + phase_qs;
    const uint64_t end = gsm_bts_clock_qs_for_cycle(rtc) + phase_qs;
    /* The ordinary RF master owns FISH publication at frame crossing. */
    if (rtc < bts->clock.cycle || radio->acquisition.rpf != 5000 ||
        start / 5000u != end / 5000u || !rf_control_quiet(bts, radio, bts_locked, end))
        return false;
    if (bts->facch_dl.valid && (bts->facch_dl.pub.pending || bts->facch_dl.pub.air_pending) &&
        (!cobba_rf_timing_map_current(bts, radio, 1, phase_qs) ||
         !rf_facch_dl_quiet_through(bts, radio, bts_locked, end)))
        return false;
    const GsmBtsSdcchDlState *sdcch = &bts->sdcch_dl;
    if (sdcch->valid && ((sdcch->have_qs && end < sdcch->last_qs) ||
                         (sdcch->air && end >= sdcch->end_qs) ||
                         (!sdcch->air && sdcch->pub.pending && end >= sdcch->start_qs)))
        return false;
    const GsmBtsSacchDlState *sacch = &bts->sacch_dl;
    return !sacch->valid ||
           (cobba_rf_timing_map_current(bts, radio, 1, phase_qs) &&
            rf_sacch_dl_assignment_current(bts, radio) &&
            (!sacch->pub.pending || end < sacch->pub.block_start_qs) &&
            (!sacch->pub.air_pending || end < sacch->pub.capture_deadline_qs));
}

void rf_advance_quiet_frame(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                            uint32_t phase_qs, uint64_t *master_qs, uint64_t rtc)
{
    if (gsm_bts_clock_advance(&bts->clock, rtc)) {
        rf_refresh_air_cursor(bts, radio, 1, phase_qs);
        if (bts->sdcch_dl.valid) {
            bts->sdcch_dl.last_qs = bts->clock.qs + phase_qs;
            bts->sdcch_dl.have_qs = 1;
        }
        *master_qs = bts->clock.qs;
    }
    radio->scheduler.last_receive_cycle = rtc;
    radio->scheduler.last_service_cycle = rtc;
    obs->rach_prev_service_s = bts->clock.qs + phase_qs;
    obs->rach_prev_service_valid = 1;
}

static void rf_master_cycle(CobbaRfOwner *owner, GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *log_on, int bts_locked, int *master_dirty, uint64_t *master_qs, int *master_valid, uint64_t cycle, unsigned *master_count) {
    int moved;
    int timing_map_valid;

    if (!*bts_on)
        return;
    (void)bts_locked; /* acquisition is not the BTS air-clock validity gate */
    timing_map_valid = cobba_rf_timing_map_current(
        bts, radio, *bts_on, *bts_phase_qs);
    /* Time kernel owned by gsm/bts: monotonic advance, same-QS suppression.
     * A dirty service flag still forces the timeline work below. */
    if (cycle < bts->clock.cycle)
        return;
    uint64_t previous_qs = bts->clock.qs;
    moved = gsm_bts_clock_advance(&bts->clock, cycle);
    uint64_t clock_now_qs = bts->clock.qs;

    /* RF service has quarter-symbol granularity.  Calls from the ARM hot path
     * commonly arrive several times during the same 12-cycle interval; keep
     * the full-resolution master_cycle above for provenance, but only repeat
     * the timeline work when the quarter-symbol advances.  Queue APIs normally
     * build strictly-future intervals, but retain a dirty bit for the bounded
     * leading-idle case and chained FACCH staging so a newly published edge is
     * serviced once even when it shares the current quarter-symbol. */
    if (*master_valid && !*master_dirty &&
        !moved)
        return;

    rf_refresh_air_cursor(bts, radio, *bts_on, *bts_phase_qs);
    rf_sdcch_dl_service(bts, bts->clock.qs + (uint64_t)*bts_phase_qs);
    rf_facch_dl_service(bts, radio, obs, *bts_on, timing_map_valid, bts->clock.qs + (uint64_t)*bts_phase_qs);
    rf_sacch_dl_service(bts, radio, obs, *bts_on, timing_map_valid, bts->clock.qs + (uint64_t)*bts_phase_qs);
    /* Fixed downlink speech can be prepared before its first scheduled slot.
     * Echo still takes the next decoded uplink frame when one is available. */
    if (timing_map_valid && !radio->legacy_rf_rx_window &&
        radio->tch_audio.bound && radio->tch_audio.connected &&
        radio->tch_audio.mode == GSM_RADIO_TCH_AUDIO_FISH &&
        radio->last_sched_pos < clock_now_qs - previous_qs) {
        const GsmBtsRxAssignment *assignment = &radio->rx_assignment;
        unsigned mod26 = radio->fn % 26u;
        unsigned ordinal = mod26 < 12u ? mod26 : mod26 - 1u;
        if (mod26 != 12u && mod26 != 25u && (ordinal & 3u) == 0u &&
            assignment->valid && assignment->locked && assignment->config_frozen &&
            assignment->channel_type == 1u && assignment->subslot == 0u &&
            assignment->tn != 0u && assignment->tn < 8u &&
            assignment->config_epoch == bts->epoch &&
            assignment->generation == bts->assignment_generation &&
            radio->last_sched_pos < (unsigned)assignment->tn * RF_SLOT_QS)
            (void)cobba_rf_tchfill_advance(owner, radio->fn);
    }
    *master_dirty = 0;
#ifdef COBBA_RF_TEST_HOOKS
    if (master_count) ++*master_count;
#else
    (void)master_count;
#endif
    *master_qs = clock_now_qs;
    *master_valid = 1;
}

void cobba_rf_master_cycle_after_init(CobbaRfOwner *o, uint64_t cycle, unsigned *master_count)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *log_on = o->log_on;
    int bts_locked = *o->bts_locked;
    int *master_dirty = o->rf_master_service_dirty;
    uint64_t *master_qs = o->rf_master_service_qs;
    int *master_valid = o->rf_master_service_valid;
    rf_master_cycle(o, bts, radio, handset, obs, bts_on, bts_phase_qs, log_on,
                    bts_locked, master_dirty, master_qs, master_valid,
                    cycle, master_count);
}

void cobba_rf_master_cycle(CobbaRfOwner *o, uint64_t cycle, unsigned *master_count)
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
    int *master_dirty = o->rf_master_service_dirty;
    uint64_t *master_qs = o->rf_master_service_qs;
    int *master_valid = o->rf_master_service_valid;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle,
            ctsi_bcch_sch, log_on, lcg);
    rf_master_cycle(o, bts, radio, handset, obs, bts_on, bts_phase_qs, log_on,
                    bts_locked, master_dirty, master_qs, master_valid,
                    cycle, master_count);
}

#ifdef COBBA_RF_TEST_HOOKS
unsigned cobba_rf_test_master_service_count(unsigned count)
{
    return count;
}
#endif

static void cobba_rf_align_frame_at_lead(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, unsigned frame51, int32_t lead);
void cobba_rf_align_frame(CobbaRfOwner *o, unsigned frame51);
void cobba_rf_align_sch(CobbaRfOwner *o) {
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
    int *bts_locked = o->bts_locked;
    int *ctsi_sync_pending = o->ctsi_sync_pending;
    uint32_t *bts_lock_fn = o->bts_lock_fn;
    uint64_t *bts_lock_read = o->bts_lock_read;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    /* A newly acquired, validated SCH records the current handset-to-BTS
     * mapping. Acquisition-only retunes retain the map until that handoff;
     * ordinary SCH retries while already locked keep the existing anchor. */
    /* Treat the validated SCH handoff as the model's post-acquisition analog
     * gain boundary.  Set this before any eligible p04 capture can call
     * rf_generate_sample(st); it must not be inferred from descriptor/payload
     * state inside the sample path.  The exact PLUSSA/radio control register
     * represented by this state remains unresolved. */
    radio->acquisition.agc_settled = 1;
    radio->acquisition.sch_capture_armed = 1;
    if (*bts_on) {
        int map_current = cobba_rf_timing_map_current(
            bts, radio, *bts_on, *bts_phase_qs);
        int acquired = !*bts_locked;

        if (!*bts_locked) {
            *bts_locked = 1;
            if (obs->fifocursortrace_on)
                obs->fifocursortrace_n = 0;
            /* FCCH/SCH acquisition changes the handset's local CTSI epoch,
             * not the network clock.  Leave the request pending until the
             * bridge has a live local frame-tick deadline to correct. */
            *ctsi_sync_pending = 1;
        }
        /* Retain the anchor across acquisition-only loss, but refresh it when
         * a later validated SCH actually reacquires the handset. */
        if (acquired || !map_current) {
            *bts_lock_read = bts->clock.qs + *bts_phase_qs;
            *bts_lock_fn = radio->fn;
            radio->timing_map.valid = 0u;
            if (bts->frozen && bts->epoch != 0u &&
                radio->acquisition.rpf > 0) {
                radio->timing_map.bts_epoch = bts->epoch;
                radio->timing_map.phase_qs = *bts_phase_qs;
                radio->timing_map.rpf =
                    (uint32_t)(unsigned)radio->acquisition.rpf;
                radio->timing_map.bts_source = (uint8_t)(*bts_on != 0);
                radio->timing_map.valid = 1u;
            }
        }
        if ((acquired || !map_current) && *log_on)
            rf_trace_mapping_lock((unsigned long long)bts->clock.qs,
                                  (unsigned long long)*bts_lock_read,
                                  *bts_lock_fn, *bts_phase_qs);
        return;
    }
    CobbaRfOwner cobba_owner = *o;
    cobba_owner.bts = bts;
    cobba_owner.radio = radio;
    cobba_owner.handset = handset;
    cobba_owner.observer = obs;
    cobba_owner.bts_on = bts_on;
    cobba_owner.bts_phase_qs = bts_phase_qs;
    cobba_owner.ctsi_oracle = ctsi_oracle;
    cobba_owner.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner.log_on = log_on;
    cobba_owner.lcg = lcg;
    cobba_rf_align_frame(&cobba_owner, 1u);
}
int cobba_rf_ctsi_sync_pending(CobbaRfOwner *o) {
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
    int ctsi_sync_pending = *o->ctsi_sync_pending;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    return *bts_on && ctsi_sync_pending;
}
int cobba_rf_ctsi_release_resync(CobbaRfOwner *o) {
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
    int ctsi_release_resync = *o->ctsi_release_resync;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    return *bts_on && ctsi_release_resync;
}
unsigned cobba_rf_ctsi_sch_edge_qs(CobbaRfOwner *o) {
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
    return handset->ctsi_sch_edge_qs;
}
void cobba_rf_ctsi_sync_consume(CobbaRfOwner *o) {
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
    int *ctsi_sync_pending = o->ctsi_sync_pending;
    int *ctsi_release_resync = o->ctsi_release_resync;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    *ctsi_sync_pending = 0;
    *ctsi_release_resync = 0;
}
void cobba_rf_ctsi_ts0_return_arm(CobbaRfOwner *o, int on_cell_return) {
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
    int *bts_locked = o->bts_locked;
    int *ctsi_sync_pending = o->ctsi_sync_pending;
    int *ctsi_release_resync = o->ctsi_release_resync;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    /* The TS0-return detector is observation-default only: arming is opt-in
     * under the same knob as the release-seam serve anchor.  A return dwell
     * back onto the modeled cell re-arms TS0 acquisition on real hardware,
     * so exactly that case bypasses the opt-in.  The seam sync applied
     * delta_qs=1 at the return (the frame deadline is already aligned
     * there), so the default model must stay canonical. */
    if (!on_cell_return && !radio->release_anchor_enabled)
        return;
    /* The off-channel reset cleared bts_locked and only the SCH handoff may
     * re-establish it: a stale lock must never be inherited, and the
     * surviving lock fn/read mapping may describe a long-gone frame after a
     * scan excursion.  Reasserting the lock here revived publishes on that
     * stale mapping and drifted 5110/6110 standby; the return arm promises
     * rephase only, and the hunt + SCH handoff own the re-lock. */
    (void)bts_locked;
    *ctsi_sync_pending = 1;
    *ctsi_release_resync = 1;
}
int cobba_rf_next_sch_capture_qs(CobbaRfOwner *o, uint64_t from_air_qs, uint64_t *target_air_qs) {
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
    if (!*bts_on || !target_air_qs || !radio->acquisition.rpf)
        return 0;
    const uint64_t rpf = (uint64_t)(unsigned)radio->acquisition.rpf;
    const uint64_t event_pos = (uint64_t)handset->ctsi_sch_edge_qs;
    uint64_t fn = from_air_qs / rpf;
    /* The configured CTSI edge is a local deadline, not necessarily the
     * observed air position after timer/INT0 block latency.  Choose strictly
     * after the predicted local deadline so a correction never reuses an
     * already-passed burst. */
    for (unsigned n = 0; n <= 51u; n++, fn++) {
        if (gsm_ts0_sched((unsigned)(fn % 51u)) != 'S')
            continue;
        uint64_t candidate = fn * rpf + event_pos;
        if (candidate > from_air_qs) {
            *target_air_qs = candidate;
            return 1;
        }
    }
    return 0;
}

int cobba_rf_fcch_relative_sch_capture_qs(CobbaRfOwner *o, uint64_t from_air_qs, uint64_t *target_air_qs) {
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
    if (!*bts_on || !target_air_qs || !radio->acquisition.rpf ||
        !radio->acquisition.fcch_reference_valid)
        return 0;

    /* An FCCH burst is followed by SCH one GSM frame later.  The configured
     * edge is the local CTSI deadline; fixed interrupt/block latency presents
     * the later air position to the resident (edge 32 leads the successful
     * S/102 first-block observation by that latency).  Start from the observed
     * FCCH edge, then walk whole 51-frame
     * multiframes until the edge is in the future of the local deadline.  This
     * is a relative elapsed-time calculation; unlike the A/B oracle above it
     * never asks gsm_ts0_sched() which absolute FN carries an S burst. */
    const uint64_t rpf = (uint64_t)(unsigned)radio->acquisition.rpf;
    const uint64_t mf = 51u * rpf;
    const uint64_t sch_edge = (uint64_t)handset->ctsi_sch_edge_qs;
    uint64_t candidate;
    if (*ctsi_bcch_sch) {
        /* A/B only.  The handset cannot know this absolute T3 anchor until
         * SCH has been decoded; using it here is intentionally an oracle-like
         * discriminator for the post-SCH xCCH hypothesis, never a production
         * BTS/CTSI correction. */
        uint64_t fn = radio->acquisition.fcch_reference_qs / rpf;
        do {
            ++fn;
        } while ((fn % 51u) != 1u || fn * rpf + sch_edge <= from_air_qs);
        candidate = fn * rpf + sch_edge;
    } else {
        candidate = radio->acquisition.fcch_reference_qs + rpf + sch_edge;
        if (candidate <= from_air_qs) {
            uint64_t elapsed = from_air_qs - candidate;
            candidate += (elapsed / mf + 1u) * mf;
        }
    }
    *target_air_qs = candidate;
    return 1;
}

int cobba_rf_ctsi_bcch_sch_enabled(CobbaRfOwner *o) {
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
    return *bts_on && *ctsi_bcch_sch;
}

int cobba_rf_ctsi_oracle_enabled(CobbaRfOwner *o) {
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
    return *bts_on && *ctsi_oracle;
}
void cobba_rf_set_bcch_fn(CobbaRfOwner *o, uint32_t fn) {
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
    uint32_t *nlog = o->nlog;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    radio->bcch_fn = fn;
    radio->bcch_fn_valid = 1;
    if (*bts_on && bts_locked && *log_on &&
        fn != radio->fn && *nlog < 4096) {
        (*nlog)++;
        rf_trace_rx_request(fn, radio->fn);
    }
    if (handset->xcchmap_on && rf_bcch_trace_window_contains(obs, radio->fn))
        rf_trace_xcchmap(fn, (unsigned)((fn / 51u) & 7u), radio->fn);
}
void cobba_rf_arm_xcch(CobbaRfOwner *o) {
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
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    radio->acquisition.xcch_pending = 1;
    radio->acquisition.xcch_next = 0;
    if (*bts_on && bts_locked)
        radio->acquisition.xcch_on = 1;
}
int cobba_rf_xcch_pending(CobbaRfOwner *o) {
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
    return radio->acquisition.xcch_pending;
}
int cobba_rf_xcch_active(CobbaRfOwner *o) {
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
    return radio->acquisition.xcch_on;
}
void cobba_rf_align_next_xcch(CobbaRfOwner *o) {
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
    if (!radio->acquisition.xcch_pending)
        return;
    unsigned frame51 = 2u + (unsigned)radio->acquisition.xcch_next;
    if (frame51 > 5u) {
        radio->acquisition.xcch_pending = 0;
        return;
    }
    if (*bts_on) {
        /* The BTS already transmitted this frame on the immutable schedule.
         * Consume the handset's four-burst receive arm without moving air. */
        radio->acquisition.xcch_on = 1;
        radio->acquisition.xcch_next++;
        if (radio->acquisition.xcch_next >= 4)
            radio->acquisition.xcch_pending = 0;
        return;
    }
    /* A control-channel codeword is four independently armed normal-burst
     * windows.  Until CTSI's slot-delta table is represented exactly, bind
     * those observed capture boundaries to the corresponding air frames.
     * The samples remain the real encoded/modulated bursts and the DSP still
     * owns every equalization/FEC/report decision. */
    CobbaRfOwner cobba_owner = *o;
    cobba_owner.bts = bts;
    cobba_owner.radio = radio;
    cobba_owner.handset = handset;
    cobba_owner.observer = obs;
    cobba_owner.bts_on = bts_on;
    cobba_owner.bts_phase_qs = bts_phase_qs;
    cobba_owner.ctsi_oracle = ctsi_oracle;
    cobba_owner.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner.log_on = log_on;
    cobba_owner.lcg = lcg;
    cobba_rf_align_frame(&cobba_owner, frame51);
    radio->acquisition.xcch_next++;
    if (radio->acquisition.xcch_next >= 4)
        radio->acquisition.xcch_pending = 0;
}
static void cobba_rf_align_frame_at_lead(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, unsigned frame51, int32_t lead) {
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (*bts_on) {
        if (*log_on)
            rf_trace_rx_arm(frame51, radio->fn);
        return;
    }
    if (frame51 == 2u) {
        radio->acquisition.xcch_on = 1;
    }
    if (frame51 == 1u) {
        if (handset->schleadstep_set)
            lead += (int32_t)radio->sch_sweep_n++ * (int32_t)handset->schleadstep;
    }
    const uint32_t mf_reads = 51u * (uint32_t)radio->acquisition.rpf;
    int64_t target = (int64_t)(frame51 % 51u) * (int64_t)radio->acquisition.rpf -
                     (int64_t)lead;
    target %= (int64_t)mf_reads;
    if (target < 0) target += mf_reads;
    const uint32_t sch_start =
        (uint32_t)target;
    uint32_t scheduled = (radio->nreads + radio->sync_advance) % mf_reads;
    uint32_t delta = (sch_start + mf_reads - scheduled) % mf_reads;
    radio->sync_advance = (radio->sync_advance + delta) % mf_reads;
    if (obs->fifotrace_on && frame51 >= 2u && frame51 <= 5u) {
        obs->fifo_trace_frame = frame51;
        obs->fifo_trace_total = 672u;
        obs->fifo_trace_left = 672u;
        rf_trace_fifotrace_arm(frame51, radio->nreads, scheduled, delta,
                             radio->sync_advance, handset->fifo_count,
                             handset->fifo_underruns, handset->fifo_dropped);
    }
    if (*log_on || obs->fcchpairtrace_on)
        rf_trace_rx_align(frame51, radio->nreads, scheduled, lead, delta,
                          radio->sync_advance);
}
void cobba_rf_align_frame(CobbaRfOwner *o, unsigned frame51) {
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
    int32_t lead = 0;
    if (frame51 == 1u) {
        if (handset->schlead_set) lead = (int32_t)handset->schlead;
    } else if (handset->bcchlead_set) {
        lead = (int32_t)handset->bcchlead;
    }
    /* Diagnostic sweep: exercise a different pre-burst margin on each of the
     * four xCCH captures in one expensive firmware run. */
    if (frame51 >= 2u && frame51 <= 5u && handset->bcchleadstep_set)
        lead += (int32_t)(frame51 - 2u) * (int32_t)handset->bcchleadstep;
    cobba_rf_align_frame_at_lead(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg, frame51, lead);
}
void cobba_rf_inject_fcch(CobbaRfOwner *o, uint32_t quarter_symbols,
                          uint32_t struct_at) {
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
    unsigned *phase = o->phase;
    unsigned *parity = o->parity;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    radio->forced_fcch = quarter_symbols;
    radio->forced_struct = struct_at;
    radio->forced_reads = 0u;
    *phase = 0;
    *parity = 0;
}
char cobba_rf_last_burst(CobbaRfOwner *o) {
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
    if (*bts_on) rf_refresh_air_cursor(bts, radio, *bts_on, *bts_phase_qs);
    return radio->last_burst;
}



/* Phase 9.9b: master-service-mark-dirty folded from the mad2 sources. */

void rf_master_service_mark_dirty(int *dirty)
{
    if (dirty)
        *dirty = 1;
}

/* Phase 9.9b: master-service-invalidate folded from the mad2 sources. */

void rf_master_service_invalidate(int *dirty, uint64_t *service_qs, int *valid)
{
    if (service_qs)
        *service_qs = 0u;
    if (valid)
        *valid = 0;
    if (dirty)
        *dirty = 1;
}

/* Phase 9.9c: bcch-trace-window folded from the mad2 sources. */

int rf_bcch_trace_window_contains(const CobbaObserverState *ob, uint32_t fn)
{
    return !ob->observer_cfg.bcch_trace_window_on ||
           (fn >= ob->observer_cfg.bcch_trace_window_lo &&
            fn <= ob->observer_cfg.bcch_trace_window_hi);
}
