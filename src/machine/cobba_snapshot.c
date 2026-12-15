/* Whole-RF-state snapshot serializer.
 * Field-ordered raw serialization of every mutable file-scope RF/BTS static.
 * Const tables and the env-derived rf_lazy function pointer are excluded:
 * they are re-derived identically in a fresh process with the same firmware
 * and environment. Bump COBBA_RF_SNAPSHOT_VERSION whenever this table or any
 * field's type changes. The prior single-cell schema omits the aligned
 * scan-cell slot at the end of the BTS state. */

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "mad2/cobba.h"

/* ---- Whole-RF-state snapshot (whole-machine resume support) ---- */
#define COBBA_RF_SNAPSHOT_VERSION 38u
#define COBBA_RF_SNAPSHOT_SINGLE_CELL 37u

#define COBBA_RF_SNAPSHOT_FIELDS(X) \
    X((*st).radio.sacch_wave) X((*st).radio.sacch_wave_valid) X((*st).radio.sacch_wave_fn) \
    X((*st).radio.sacch_wave_epoch) X((*st).radio.sacch_wave_kind) \
    X((*st).radio.sacch_wave_generation) \
    X((*st).radio.native_channel) \
    X((*st).radio.rx_assignment) X((*st).bts.assignment_generation) \
    X((*st).bts.agch.staged_assignment) X((*st).bts.agch.staged_valid) \
    X((*st).radio.scheduler) X((*st).radio.target.scheduler) \
    X((*st).radio.air) X((*st).radio.air_count) \
    X((*st).radio.ul) X((*st).radio.ul_initialized) \
    X((*st).radio.p1_ul_queue) X((*st).radio.p1_stream) \
    X((*st).observer.tx_trace_init) X((*st).observer.tx_trace_on) X((*st).observer.tx_trace_left) \
    X((*st).observer.tx_trace_seq) \
    X((*st).observer.tx_callback_seen) X((*st).observer.tx_callback_reported) \
    X((*st).observer.tx_first_callback_addr) X((*st).observer.tx_first_callback_stage) \
    X((*st).observer.tx_first_callback_generation) \
    X((*st).radio.lanes) \
    X((*st).radio.target.lanes) X((*st).radio.target.schedule) \
    X((*st).radio.target_facch_rx) X((*st).radio.target_decoded) \
    X((*st).radio.target_decoded_target) X((*st).radio.target_decoded_valid) \
    X((*st).radio.ccch_ready) \
    X((*st).radio.agch_wave) X((*st).radio.agch_history_wave) \
    X((*st).radio.ua_wave) X((*st).radio.ua_history_wave) \
    X((*st).radio.agch_wave_valid) X((*st).radio.agch_history_valid) \
    X((*st).radio.ua_wave_valid) X((*st).radio.ua_history_valid) \
    X((*st).bts.lu_accept) \
    X((*st).radio.ua_history_fn) X((*st).radio.ua_history_start_qs) \
    X((*st).radio.ua_history_end_qs) X((*st).radio.ua_history_epoch) \
    X((*st).radio.ua_history_generation) X((*st).radio.ua_history_native_epoch) \
    X((*st).radio.lu_wave) X((*st).radio.lu_history_wave) \
    X((*st).radio.lu_wave_valid) X((*st).radio.lu_history_valid) \
    X((*st).radio.lu_history_fn) X((*st).radio.lu_history_start_qs) \
    X((*st).radio.lu_history_end_qs) X((*st).radio.lu_history_epoch) \
    X((*st).radio.lu_history_generation) X((*st).radio.lu_history_native_epoch) \
    X((*st).radio.lu_trace_burst_mask) \
    X((*st).bts.release) X((*st).bts.disc) \
    X((*st).radio.release_wave) X((*st).radio.release_history_wave) \
    X((*st).radio.release_wave_valid) X((*st).radio.release_history_valid) \
    X((*st).radio.release_history_fn) X((*st).radio.release_history_start_qs) \
    X((*st).radio.release_history_end_qs) X((*st).radio.release_history_epoch) \
    X((*st).radio.release_history_generation) X((*st).radio.release_history_native_epoch) \
    X((*st).radio.release_trace_burst_mask) \
    X((*st).radio.disc_wave) X((*st).radio.disc_history_wave) \
    X((*st).radio.disc_wave_valid) X((*st).radio.disc_history_valid) \
    X((*st).radio.disc_history_fn) X((*st).radio.disc_history_start_qs) \
    X((*st).radio.disc_history_end_qs) X((*st).radio.disc_history_epoch) \
    X((*st).radio.disc_history_generation) X((*st).radio.disc_history_native_epoch) \
    X((*st).radio.disc_trace_burst_mask) \
    X((*st).radio.acquisition.physical_consumption) \
    X((*st).radio.agch_history_fn) X((*st).radio.agch_history_epoch) \
    X((*st).radio.ccch_wave) X((*st).radio.ccch_fs_wave) \
    X((*st).radio.dummy_wave) X((*st).radio.dummy_epoch) \
    X((*st).bts.page) X((*st).radio.page_wave) X((*st).radio.page_wave_valid) \
    X((*st).radio.page_history_wave) X((*st).radio.page_history_valid) \
    X((*st).radio.page_history_fn) X((*st).radio.page_history_epoch) \
    X((*st).radio.page_trace_burst_mask) \
    X((*st).radio.native_channel_ext) \
    X((*st).bts.sdcch_dl) X((*st).bts.sdcch_dl.last_qs) \
    X((*st).bts.sdcch_dl.have_qs) \
    X((*st).bts.traffic_assignment) \
    X((*st).radio.facch_rx) X((*st).observer.ul_observer_pending) \
    X((*st).observer.ul_observer_block) X((*st).bts.facch_dl) \
    X((*st).observer.synth_provenance) \
    X((*st).radio.traffic) X((*st).radio.sacch_rx) \
    X((*st).bts.traffic_svc) \
    X((*st).bts.sacch_dl) \
    X((*st).radio.facch_overlap_collect) \
    X((*st).radio.facch_overlap_schedule) \
    X((*st).radio.facch_overlap_rx) \
    X((*st).radio.capture_block_phase) \
    X((*st).radio.assigned_idle_wave) X((*st).radio.assigned_idle_epoch) \
    X((*st).radio.assigned_idle_tsc) X((*st).radio.assigned_idle_cipher_frame) \
    X((*st).radio.assigned_idle_cipher_generation)

uint32_t cobba_rf_snapshot_version(void)
{
    return COBBA_RF_SNAPSHOT_VERSION;
}

size_t cobba_rf_snapshot_size(void)
{

    /* The raw prefix is followed by the original field-ordered sections. */
    const CobbaRfState *st = 0;
    (void)st;
    size_t n = sizeof *st;
#define COBBA_SNAP_SZ(f) n += sizeof(f);
    COBBA_RF_SNAPSHOT_FIELDS(COBBA_SNAP_SZ)
#undef COBBA_SNAP_SZ
    return n;
}

size_t cobba_rf_snapshot_scan_cell_bytes(void)
{
    return sizeof(GsmBtsState) - offsetof(GsmBtsState, scan_cell);
}

int cobba_rf_snapshot_accepts(uint32_t version, size_t len)
{
    const size_t current = cobba_rf_snapshot_size();
    return (version == COBBA_RF_SNAPSHOT_VERSION && len == current) ||
           (version == COBBA_RF_SNAPSHOT_SINGLE_CELL &&
            len == current - cobba_rf_snapshot_scan_cell_bytes());
}

int cobba_rf_snapshot_save(CobbaRfState *st, void *buf, size_t len)
{
    if (!st || !buf || len < cobba_rf_snapshot_size())
        return -1;
    memcpy(buf, st, sizeof *st);
    size_t off = sizeof *st;
#define COBBA_SNAP_WR(f) \
    memcpy((uint8_t *)buf + off, &(f), sizeof(f)); off += sizeof(f);
    COBBA_RF_SNAPSHOT_FIELDS(COBBA_SNAP_WR)
#undef COBBA_SNAP_WR
    /* Production link port: transport endpoints live outside serialized
     * state, so the image carries NULL rather than a host pointer.  The
     * whole-struct prefix copies the live pointer; normalize exactly those
     * bytes here (offset via the live struct, so no new raw aggregate
     * reference enters the debt count).  Load keeps its defensive detach
     * for older images. */
    memset((uint8_t *)buf + (size_t)((const uint8_t *)&st->bts.link_port -
                                     (const uint8_t *)st),
           0, sizeof st->bts.link_port);
    memset((uint8_t *)buf + (size_t)((const uint8_t *)&st->radio.tch_audio.fish_frames -
                                     (const uint8_t *)st),
           0, sizeof st->radio.tch_audio.fish_frames);
    return (int)off;
}

bool cobba_rf_snapshot_peer_audio_matches(const CobbaRfOwner *owner,
                                           const void *buf, size_t len,
                                           unsigned frame_count)
{
    if (!owner || !owner->state || !owner->radio ||
        !buf || len != cobba_rf_snapshot_size() || !frame_count)
        return false;
    const GsmRadioTchAudioState *audio = &owner->radio->tch_audio;
    const size_t offset = (const uint8_t *)audio - (const uint8_t *)owner->state;
    GsmRadioTchAudioState saved;
    memcpy(&saved, (const uint8_t *)buf + offset, sizeof saved);
    return saved.bound == 1u && saved.fish_frame_count == frame_count;
}

int cobba_rf_snapshot_load(CobbaRfState *st, const void *buf, size_t len,
                         bool have_local_peer)
{
    const size_t current = cobba_rf_snapshot_size();
    const size_t gap = cobba_rf_snapshot_scan_cell_bytes();
    if (!st || !buf || (len != current && len != current - gap))
        return -1;
    size_t off = sizeof *st;
    if (len == current) {
        memcpy(st, buf, sizeof *st);
    } else {
        uint8_t *dst = (uint8_t *)st;
        const size_t start = (uint8_t *)&st->bts.scan_cell - dst;
        memcpy(dst, buf, start);
        memset(dst + start, 0, gap);
        memcpy(dst + start + gap, (const uint8_t *)buf + start,
               sizeof *st - start - gap);
        off -= gap;
    }
#define COBBA_SNAP_RD(f) \
    memcpy(&(f), (const uint8_t *)buf + off, sizeof(f)); off += sizeof(f);
    COBBA_RF_SNAPSHOT_FIELDS(COBBA_SNAP_RD)
#undef COBBA_SNAP_RD
    if (off != len)
        return -1;
    /* Production link port: transport endpoints live outside serialized
     * state, so a restore detaches the port (queue contents never entered
     * the snapshot).  The composition owner rebinds explicitly; stale
     * media is fenced by the endpoint's media sync generation. */
    st->bts.link_port = NULL;
    st->radio.tch_audio.fish_frames = NULL;
    if (!have_local_peer) {
        /* These radio queues belong to the native protocol coordinator. */
        memset(&st->bts.facch_dl_staged, 0, sizeof st->bts.facch_dl_staged);
        st->bts.facch_dl_staged_promoted = 0u;
        rf_tx_speech_transient_reset(&st->bts, &st->radio);
    }
    st->observer.tx_trace_init = 0;
    /* UNFAITHFULL: admitted offline input does not require receiver initialization;
     * restoring it must preserve the same radio/RX flags as direct use. */
    CobbaRfOwner owner = cobba_rf_owner_from_state(st);
    if (!cobba_rf_diagnostic_window_pending(&owner))
        rf_lazy(&st->bts, &st->radio, &st->handset, &st->observer, &st->bts_on, &st->bts_phase_qs, &st->ctsi_oracle, &st->ctsi_bcch_sch, &st->log_on, &st->lcg);
    rf_observer_env_refresh(&st->handset, &st->observer, &st->log_on);
    /* The quarter-symbol cursor is execution-only and not serialized.  A
     * successful restore must service once before allowing same-qs skips. */
    rf_master_service_invalidate(&st->rf_master_service_dirty, &st->rf_master_service_qs, &st->rf_master_service_valid);
    if (!have_local_peer)
        rf_p1_generation_bump(&st->radio);
    return 0;
}
