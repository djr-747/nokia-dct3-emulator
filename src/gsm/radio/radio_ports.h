#ifndef GSM_RADIO_PORTS_H
#define GSM_RADIO_PORTS_H
/* Package-private narrowed ports (refactor Phase 9.11c): helpers owned by
 * translation units that have not relocated yet. Each declaration rides
 * along to its owner's package when that file moves; nothing new enters
 * the mad2 RF header from here. */
#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_traffic_assignment.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_owner.h"

static inline void rf_cipher_downlink(const GsmBtsState *bts,
                                       uint32_t generation, uint64_t frame,
                                       uint8_t burst[148])
{
    const uint8_t *kc = gsm_bts_cipher_key(bts, generation, frame, 0);
    if (kc)
        gsm_a5_1_normal_burst(burst, kc, (uint32_t)(frame % GSM_FN_MODULUS),
                               GSM_A5_DOWNLINK);
}

/* FACCH provenance bit retained in GsmBtsFacchDl::provenance.  The low
 * provenance value remains the legacy UA producer; this bit marks a queued
 * UA whose assignment is the validated pending TCH target. */
#define COBBA_RF_FACCH_DL_TARGET_FLAG 0x80u

/* FACCH provenance of the final channel-release UA (the last L2 handshake
 * of a released call).  Shared seam value: the harness adapter queues the
 * release UA with this provenance, and the BTS retires the dedicated
 * native tune when its delivery completes. */
#define COBBA_RF_FACCH_DL_PROVENANCE_RELEASE_UA 0x55u

// Forward-declared: sync/clock readers take the owning aggregate (Phase 9B).
// This port header cannot include the aggregate state header — callers pass
// the state they already hold.
#ifndef COBBA_RF_STATE_TYPEDEF
#define COBBA_RF_STATE_TYPEDEF
typedef struct CobbaRfState CobbaRfState;
#endif
#ifndef COBBA_RF_OWNER_TYPEDEF
#define COBBA_RF_OWNER_TYPEDEF
typedef struct CobbaRfOwner CobbaRfOwner;
#endif
typedef struct GsmRfRachServiceContext GsmRfRachServiceContext;
#ifndef COBBA_RF_SAMPLE_OBSERVER_CONTEXT_TYPEDEF
#define COBBA_RF_SAMPLE_OBSERVER_CONTEXT_TYPEDEF
typedef struct CobbaRfSampleObserverContext CobbaRfSampleObserverContext;
#endif

void rf_lazy(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset,
             CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs,
             int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg);
void rf_refresh_air_cursor(GsmBtsState *bts, CobbaRadio *radio,
                           int bts_on, uint32_t bts_phase_qs);
void rf_p1_generation_bump(CobbaRadio *radio);
void rf_capture_block_phase_reset(CobbaRadio *radio);
void rf_master_service_invalidate(int *dirty, uint64_t *service_qs, int *valid);
void rf_master_service_mark_dirty(int *dirty);
uint32_t cobba_rf_time(CobbaRfOwner *o);
uint32_t cobba_rf_last_frame(CobbaRfOwner *o);
uint32_t cobba_rf_last_pos(CobbaRfOwner *o);
void cobba_rf_tx_bridge_reset(CobbaRfOwner *o);
void cobba_rf_bts_rx_assignment_clear(CobbaRfOwner *o);

/* RF acquisition and clock service.  These are the typed radio-package
 * boundary for GSM callers; the hardware implementation remains behind the
 * owner view and is not included by GSM translation units. */
int cobba_rf_detector_synced(CobbaRfOwner *o);
void cobba_rf_reset_acquisition(CobbaRfOwner *o);
/* Same-cell dedicated continuity: a TCH bind on the camped cell inherits the
 * still-intact serving anchor (lock + timing-map flag).  No fresh SCH
 * acquisition re-runs in dedicated mode on the same cell, so without this the
 * whole TCH-era downlink family stays dark after an excursion clears the host
 * flags while the DSP keeps decoding.  Fail-closed on drifted anchors. */
void cobba_rf_dedicated_sync_inherit(CobbaRfOwner *o);
void cobba_rf_master_cycle_after_init(CobbaRfOwner *o, uint64_t cycle,
                                      unsigned *master_count);
void cobba_rf_master_cycle(CobbaRfOwner *o, uint64_t cycle,
                           unsigned *master_count);
#ifdef COBBA_RF_TEST_HOOKS
unsigned cobba_rf_test_master_service_count(unsigned count);
#endif
void cobba_rf_set_rx_enabled(CobbaRfOwner *o, int enabled);
int cobba_rf_bts_timeline(CobbaRfOwner *o);
void cobba_rf_set_bcch_fn(CobbaRfOwner *o, uint32_t fn);
void cobba_rf_arm_xcch(CobbaRfOwner *o);
int cobba_rf_xcch_pending(CobbaRfOwner *o);
int cobba_rf_xcch_active(CobbaRfOwner *o);
void cobba_rf_align_next_xcch(CobbaRfOwner *o);
void cobba_rf_align_frame(CobbaRfOwner *o, unsigned frame51);
void cobba_rf_inject_fcch(CobbaRfOwner *o, uint32_t quarter_symbols,
                          uint32_t struct_at);
char cobba_rf_last_burst(CobbaRfOwner *o);
int cobba_rf_ctsi_sync_pending(CobbaRfOwner *o);
int cobba_rf_ctsi_release_resync(CobbaRfOwner *o);
void cobba_rf_ctsi_sync_consume(CobbaRfOwner *o);
void cobba_rf_ctsi_ts0_return_arm(CobbaRfOwner *o, int on_cell_return);
unsigned cobba_rf_ctsi_sch_edge_qs(CobbaRfOwner *o);
int cobba_rf_next_sch_capture_qs(CobbaRfOwner *o, uint64_t from_air_qs,
                                 uint64_t *target_air_qs);
int cobba_rf_fcch_relative_sch_capture_qs(CobbaRfOwner *o,
                                          uint64_t from_air_qs,
                                          uint64_t *target_air_qs);
int cobba_rf_ctsi_oracle_enabled(CobbaRfOwner *o);
int cobba_rf_ctsi_bcch_sch_enabled(CobbaRfOwner *o);
int cobba_rf_tx_lanes_ready(CobbaRadio *radio, uint16_t words[COBBA_RF_TX_LANE_WORDS]);
int cobba_rf_tx_lanes_pop(CobbaRadio *radio, CobbaObserverState *obs, CobbaRfTxLaneRecord *record);
int cobba_rf_tx_lanes_publish_coded_xcch(
    CobbaRfOwner *owner,
    const uint8_t lanes[COBBA_RF_TX_LANES][114], uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint32_t native_config_epoch, uint64_t host_cycle);
int cobba_rf_tx_lanes_publish_coded_xcch_stamped(
    CobbaRfOwner *owner,
    const uint8_t lanes[COBBA_RF_TX_LANES][114], uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint32_t native_config_epoch,
    const CobbaRfTxCandidateStamp *stamp);
int rf_tx_candidate_stamp_origin(const CobbaRfTxCandidateStamp *stamp,
                                 uint32_t *origin);
int rf_tx_deadline_from_local_stamp(
    const CobbaRfTxLaneRecord *record,
    const GsmBtsRxAssignment *assignment,
    const CobbaRfTxTiming *timing, uint64_t *deadline);
/* Parallel pending-TCH FACCH publications.  The queue is independent from
 * the legacy SDCCH lane queue; its records retain the BTS target stamp. */
int cobba_rf_tx_target_lanes_ready(CobbaRadio *radio);
int cobba_rf_tx_target_lanes_pop(CobbaRadio *radio, CobbaObserverState *obs,
                                 CobbaRfTxLaneRecord *record);
void rf_tx_target_clear(CobbaRadio *radio);
int rf_tx_target_refresh(GsmBtsState *bts, CobbaRadio *radio,
                         const GsmBtsRxAssignment *serving);
int rf_tx_target_collect_commit(GsmBtsState *bts, CobbaRadio *radio,
                                CobbaObserverState *obs,
                                uint16_t ready_mask);
const GsmBtsRxAssignment *rf_tx_active_assignment(
    const GsmBtsState *bts, const CobbaRadio *radio);
int rf_tx_target_p39_data_write(GsmBtsState *bts, CobbaRadio *radio,
                                CobbaObserverState *obs, uint16_t addr,
                                uint16_t new_val);
void rf_tx_target_p39_arm(CobbaRadio *radio);
int rf_tx_target_record_assignment(
    GsmBtsState *bts, CobbaRadio *radio,
    const CobbaRfTxLaneRecord *record, GsmBtsRxAssignment *target,
    unsigned *reason);
int rf_tx_target_schedule_identity(CobbaRadio *radio,
                                   const CobbaRfTxLaneRecord *record,
                                   CobbaRfTxLogicalBlock **out);
void rf_tx_target_schedule_commit(CobbaRfTxLogicalBlock *block,
                                  const CobbaRfTxLaneRecord *record);
void rf_tx_target_complete(
    GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset,
    CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs,
    int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg,
    int bts_locked, int *master_dirty, const CobbaRfTxAirEvent *event,
    const CobbaRfTxReceiverState *receiver, CobbaRfTxScheduler *scheduler);

/* TX-service cluster (Phase 9B-18): enqueue/record/reset lanes owned by the
 * gsm radio package; the hub service below consumes them transitionally. */
int rf_tx_air_enqueue(GsmBtsState *bts, CobbaRadio *radio,
                      CobbaObserverState *obs, const CobbaRfTxPending *pending);
int rf_tx_target_scheduler_pending(const CobbaRadio *radio);
void rf_tx_lanes_invalidate(GsmBtsState *bts, CobbaRadio *radio,
                            CobbaObserverState *obs, unsigned reason);
void rf_tx_air_reset(CobbaRadio *radio);
void rf_tx_stats_refresh_pending(CobbaRadio *radio);
void rf_tx_trace_event(CobbaRadio *radio, CobbaObserverState *obs,
                       unsigned event, uint64_t generation,
                       unsigned lane, unsigned reason,
                       uint64_t cycle, uint64_t value);
void rf_tx_trace_coded_drop(CobbaRadio *radio, CobbaObserverState *obs,
                            const CobbaRfTxCodedDrop *drop);

/* Typed semantic event for the mobile-originated target FACCH decision.  The
 * radio owns the decision point and snapshots these values; the harness owns
 * the optional MO_TCH_DIAG policy and its text representation. */
typedef struct CobbaRfTxTargetUaDecision {
    uint32_t block_fn;
    unsigned kind;
    unsigned sapi;
    int sabm_ok;
    int receiver_ok;
    int ua_queued;
    unsigned target_generation;
    uint16_t arfcn;
    unsigned tn;
    unsigned tsc;
    uint32_t cfg_epoch;
    uint64_t source_seq;
    unsigned ua_result_reason;
    uint8_t l2[3];
} CobbaRfTxTargetUaDecision;

void rf_tx_trace_target_ua_decision(
    const CobbaRfTxTargetUaDecision *decision);

/* Typed semantic event for a TX schedule lattice decision.  The scheduler
 * owns the decision point and snapshots these values; the harness owns the
 * optional DSP54_TX_TIMING_TRACE policy and its text representation. */
typedef struct CobbaRfTxScheduleTiming {
    uint64_t generation;
    unsigned lane;
    unsigned steal_mask;
    uint64_t now_cycle;
    uint64_t deadline_cycle;
    uint64_t frame_next;
    uint32_t frame_phase_qs;
    uint64_t frame_period_cycles;
    uint32_t cycles_per_qs;
    uint64_t timing_generation;
    uint64_t anchor_generation;
} CobbaRfTxScheduleTiming;

void rf_tx_trace_schedule_timing(
    const CobbaRfTxScheduleTiming *timing);
int rf_tx_schedule_record(GsmBtsState *bts, CobbaRadio *radio,
                          CobbaObserverState *obs,
                          const CobbaRfTxLaneRecord *record,
                          const CobbaRfTxTiming *timing);
/* Explicit UNFAITHFULL diagnostic path for a validated 4x114 coded xCCH
 * block. It uses the current serving assignment and ordinary timed-air/BTS
 * receive path; it does not impersonate a native 12-word P39 record. */
int rf_tx_schedule_diagnostic_xcch(
    GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
    const uint8_t lanes[4][114], uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint64_t host_cycle, const CobbaRfTxTiming *timing);
/* Explicit UNFAITHFULL diagnostic clock: network phase as a handset TX
 * reference. Read-only; never substitutes for canonical local timing. */
int rf_tx_diagnostic_bts_reference_timing(
    const CobbaRfOwner *owner, uint64_t expected_master_cycle,
    CobbaRfTxTiming *out);
int rf_tx_schedule_reject(GsmBtsState *bts, CobbaRadio *radio,
                          CobbaObserverState *obs,
                          const CobbaRfTxLaneRecord *record,
                          unsigned reason);
int rf_tx_timing_valid(const CobbaRfTxTiming *timing);
int rf_tx_receiver_snapshot(GsmBtsState *bts, CobbaRadio *radio,
    CobbaHandset *handset, CobbaObserverState *obs, int *bts_on,
    uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch,
    int *log_on, uint32_t *lcg, CobbaRfTxReceiverState *out);

/* Native/assignment cluster (Phase 9B-19): capture-pipeline, assignment
 * invalidate/clear/bind/match, SDCCH/UA invalidate, TX-scheduler reset,
 * and P1 UL-queue reset lanes owned across the gsm packages. */
void rf_capture_pipeline_clear_previous(CobbaRadio *radio);
uint64_t rf_bts_assignment_invalidate_state(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t emit_qs, int sync_pending, int release_resync);
void rf_agch_pending_assignment_clear(GsmBtsState *bts);
void rf_traffic_assignment_bound(GsmBtsTrafficAssignmentState *s,
    const GsmBtsRxAssignment *serving);
void rf_sdcch_dl_invalidate(GsmBtsState *bts);
void rf_ua_invalidate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, unsigned count);
int rf_ua_mo_disc_deferred(const GsmBtsState *bts);
void rf_ua_mo_disc_deferred_cleanup(GsmBtsState *bts, CobbaRadio *radio,
                                    int preserve_history);
void rf_ua_mo_disc_deferred_abort(GsmBtsState *bts, CobbaRadio *radio,
                                  CobbaObserverState *obs);
/* Native op02 invalidation clears every response lane except an already
 * admitted MO DISC whose release token and immutable air tuple are still
 * current.  Generic reconfigure/reset callers continue to use the ordinary
 * invalidation above. */
int rf_ua_mo_disc_hold_valid(const GsmBtsState *bts, const CobbaRadio *radio);
void rf_ua_invalidate_op02(GsmBtsState *bts, CobbaRadio *radio,
                           CobbaObserverState *obs, unsigned count);
void rf_native_channel_invalidate(CobbaRadio *radio);
int rf_native_channel_idle_configured(const CobbaRadio *radio);
int rf_tx_service_assignment_snapshot(
    const struct GsmBtsState *bts, const struct CobbaRadio *radio,
    CobbaRfTxAssignmentSnapshot *snapshot);

/* Validate a target P39 record against the immutable serving snapshot and
 * derive the target receiver tuple without mutating radio->rx_assignment. */
int rf_tx_target_receiver_state(
    struct GsmBtsState *bts, const struct CobbaRadio *radio,
    const CobbaRfTxLaneRecord *record,
    const struct CobbaRfTxReceiverState *serving_receiver,
    struct CobbaRfTxReceiverState *target_receiver,
    struct GsmBtsRxAssignment *target_assignment);

void rf_tx_scheduler_reset(GsmBtsState *bts, CobbaRadio *radio,
                           CobbaObserverState *obs, int invalidate_config);
int rf_traffic_assignment_match(GsmBtsTrafficAssignmentState *s,
                                const GsmBtsRxAssignment *serving,
                                uint32_t bts_epoch,
                                uint8_t logical_channel,
                                uint8_t channel_type, uint8_t tn,
                                uint16_t arfcn,
                                uint32_t native_config_epoch,
                                GsmBtsRxAssignment *out,
                                unsigned *reason);
void rf_p1_ul_queue_reset(CobbaRadio *radio);

/* Uplink-enqueue/trace cluster (Phase 9B-20): UA/LU/release/disc/P1
 * enqueue lanes plus TX overlap/trace observers owned across the gsm
 * radio and bts packages. */
int rf_ua_enqueue(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, const int *bts_locked, int *master_dirty, const GsmUlBlock *decoded);
int rf_ua_enqueue_target_facch(GsmBtsState *bts, CobbaRadio *radio,
                               CobbaHandset *handset, CobbaObserverState *obs,
                               int *bts_on, uint32_t *bts_phase_qs,
                               int *ctsi_oracle, int *ctsi_bcch_sch,
                               int *log_on, uint32_t *lcg,
                               const int *bts_locked, int *master_dirty,
                               const GsmUlBlock *decoded,
                               const GsmBtsRxAssignment *assignment,
                               const CobbaRfTxTargetStamp *cookie);
int rf_lu_accept_enqueue(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, uint32_t bts_phase_qs, const GsmUlBlock *decoded);
int rf_release_enqueue(CobbaRfOwner *owner, const GsmUlBlock *decoded);
int rf_release_ack_admit(GsmBtsState *bts, CobbaRadio *radio,
                         CobbaObserverState *obs, int bts_on,
                         const GsmUlBlock *decoded);
/* Arm the existing DISC admission ledger from a physically completed
 * mobile-originated Channel Release.  `observed` is the immutable P1 FACCH
 * completion tuple; the helper accepts no model-only or synthetic frame. */
int rf_mo_channel_release_admit(GsmBtsState *bts,
                                const GsmBtsFacchDl *observed);
int rf_disc_enqueue(GsmBtsState *bts, CobbaRadio *radio,
                    CobbaHandset *handset, CobbaObserverState *obs,
                    int bts_on, uint32_t bts_phase_qs,
                    const GsmUlBlock *decoded);
int rf_p1_ul_enqueue(CobbaRadio *radio, const GsmUlBlock *block,
                     const GsmBtsRxAssignment *a);
int rf_tx_overlap_identity(const CobbaRfTxLaneRecord *record,
                           uint64_t *successor_generation,
                           unsigned *successor_lane);
void rf_tx_trace_decoded_block(CobbaRadio *radio, CobbaObserverState *obs,
                               const GsmUlBlock *block,
                               unsigned lane, uint64_t cycle);
void rf_tx_trace_snapshot_reject(CobbaRadio *radio, CobbaObserverState *obs,
                                 unsigned reason,
                                 uint64_t generation,
                                 uint64_t cycle, uint64_t value);
void rf_tx_trace_tch_f96_frame(CobbaRadio *radio, CobbaObserverState *obs);
void rf_tx_trace_tch_fs_frame(CobbaRadio *radio, CobbaObserverState *obs,
                              const GsmBtsTchFsUlFrame *frame,
                              uint64_t cycle);
void rf_tx_trace_tch_fs_reject(CobbaRadio *radio, CobbaObserverState *obs,
    const CobbaRfTchFsRxGroup *previous,
    const CobbaRfTchFsRxGroup *current, int result,
    const GsmTchFsDecodeStats *decode, uint64_t cycle);
int rf_ua_trace_take(CobbaObserverState *ob);
const char *rf_ua_result_name(unsigned r);

/* Sync/service cluster (Phase 9B-22): BCCH trace window, re-entry trace,
 * and AGCH/SDCCH/FACCH/SACCH downlink service lanes owned across the gsm
 * bts and radio packages. */
int rf_bcch_trace_window_contains(const CobbaObserverState *ob, uint32_t fn);
void rf_reentrytrace(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, uint64_t emit_qs, int sync_pending, int release_resync, const char *event);
void rf_agch_invalidate(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t emit_qs, int sync_pending, int release_resync, unsigned count);
void rf_sdcch_dl_service(GsmBtsState *bts, uint64_t now_qs);
void rf_facch_dl_service(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t now_qs);
void rf_facch_dl_service_ctx(const GsmRfRachServiceContext *ctx,
                             uint64_t now_qs);
int rf_facch_dl_target_cookie_valid(
    const GsmBtsState *bts, const GsmBtsRxAssignment *assignment,
    const CobbaRfTxTargetStamp *cookie);
int rf_facch_dl_target_service(
    GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
    int bts_on, int bts_locked, uint64_t now_qs,
    const GsmBtsRxAssignment *assignment,
    const CobbaRfTxTargetStamp *cookie);
int rf_bts_facch_dl_target_sample(
    GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
    int bts_on, int bts_locked, uint64_t air_qs, uint32_t fn,
    uint32_t pos, uint16_t arfcn, int16_t *direct_sample,
    const GsmBtsRxAssignment *assignment,
    const CobbaRfTxTargetStamp *cookie);
int cobba_rf_bts_queue_facch_dl_assignment(CobbaRfOwner *o, const CobbaRfFacchDlRequest *request, const GsmBtsRxAssignment *assignment, const CobbaRfTxTargetStamp *cookie);
void rf_sacch_dl_service(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t now_qs);

/* Channel-activate/drop/sampler cluster (Phase 9B-23): UA/LU/release/disc
 * activate + drop-pending lanes, FACCH staged service, UA vector hash,
 * assigned-idle init, SACCH prepare, AGCH parse/trace/link lanes, and SCH
 * provenance correlation owned across the gsm bts package. */
int rf_ua_activate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                   uint64_t air_qs, const char *source);
int rf_lu_accept_activate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                          uint64_t air_qs, const char *source);
int rf_release_activate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                        uint64_t air_qs, const char *source);
int rf_disc_activate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                     uint64_t air_qs, const char *source);
void rf_ua_drop_pending(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                        const char *reason, uint64_t prev_s,
                        uint64_t now_s);
void rf_lu_accept_drop_pending(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                               const char *reason, uint64_t prev_s,
                               uint64_t now_s);
void rf_release_drop_pending(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                             const char *reason, uint64_t prev_s,
                             uint64_t now_s);
void rf_disc_drop_pending(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                          const char *reason, uint64_t prev_s,
                          uint64_t now_s);
void rf_facch_dl_staged_service(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t now_qs);
uint32_t rf_ua_vector_hash_words(const int16_t wave[4][336][2],
                                 unsigned burst);
int rf_bts_assigned_idle_sample(GsmBtsState *bts, CobbaRadio *radio,
                                CobbaHandset *handset, int bts_on,
                                uint32_t fn, uint32_t pos, uint16_t arfcn,
                                int16_t *direct_sample);
void rf_bts_sacch_prepare(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, uint32_t block_fn, unsigned kind);
void rf_traffic_assignment_invalidate(GsmBtsTrafficAssignmentState *s);
int rf_agch_activate_pending_assignment(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs);
int rf_agch_same_event(GsmBtsState *bts, uint64_t source_seq, uint8_t ra,
                       uint32_t rach_fn, uint8_t bsic);
void rf_agch_trace_l2(GsmBtsState *bts, CobbaObserverState *obs, const char *kind);
int rf_agch_trace_take(CobbaObserverState *ob);
int rf_bts_parse_ia(GsmBtsState *bts, const uint8_t *l2, unsigned length, uint8_t bsic,
                    GsmBtsRxAssignment *assignment);
int rf_dedicated_link_established(GsmBtsState *bts, CobbaRadio *radio);
void rf_disc_invalidate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                        unsigned count);
void rf_facch_dl_invalidate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, unsigned count);
int rf_facch_dl_publish_complete(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, GsmBtsFacchDlState *s,
                                        uint64_t now_qs, const char *owner);
int rf_facch_dl_state_assignment_ok(const GsmBtsRxAssignment *a,
        const CobbaRfNativeChannel *native, int lock_valid,
        const GsmBtsFacchDlState *s);
void rf_lu_accept_invalidate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                             unsigned count);
void rf_release_invalidate(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                           unsigned count);
void rf_sch_provenance_correlate(GsmBtsState *bts, CobbaObserverState *obs, int bts_locked, uint32_t bts_phase_qs,
                                        uint32_t bts_lock_fn, uint64_t bts_lock_read, const char *event, uint32_t event_fn,
                                        uint32_t event_pos, uint64_t event_qs,
                                        uint32_t block_fn);

/* Passive physical-uplink emission ledger.  Recording and observation must
 * not mutate the immutable BTS clock or alter scheduler admission. */
void rf_tx_emission_note(CobbaRadio *radio, uint64_t start_cycle,
                         uint64_t end_cycle, uint8_t lane,
                         uint8_t steal_mask);
int cobba_rf_tx_emission_after(const CobbaRadio *radio,
                               uint64_t after_sequence,
                               CobbaRfTxEmission *out);

/* Service/validity cluster (Phase 9B-24): assignment-validity predicates,
 * UA air target, AGCH/page/UA/LU/release/disc services, RACH trace take,
 * SACCH-DL invalidate, and traffic-assignment queue/delivered lanes owned
 * across the gsm bts and radio packages. */
int rf_sabm_assignment_valid(const GsmBtsState *bts, const CobbaRadio *radio,
                             int bts_on, const GsmUlBlock *decoded);
int rf_release_assignment_valid(GsmBtsState *bts, CobbaRadio *radio,
                                int bts_on, const GsmUlBlock *decoded);
int rf_disc_assignment_valid(GsmBtsState *bts, CobbaRadio *radio,
                             int bts_on, const GsmUlBlock *decoded);
int rf_ua_target_air_qs(CobbaRadio *radio, uint32_t uplink_fn, uint32_t downlink_fn,
                        uint8_t tn, uint64_t now_s,
                        uint32_t leading_idle_qs,
                        uint64_t *target_qs);
void rf_agch_service(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t emit_qs, int sync_pending, int release_resync, uint64_t prev_s, uint64_t now_s, int have_prev);
void rf_agch_service_ctx(const GsmRfRachServiceContext *ctx,
                         uint64_t prev_s, uint64_t now_s, int have_prev);
void rf_page_service(GsmBtsState *bts, CobbaRadio *radio, int bts_on, int bts_locked, uint64_t prev_s, uint64_t now_s, int have_prev);
void rf_ua_service(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, uint64_t prev_s, uint64_t now_s, int have_prev);
void rf_lu_accept_service(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, uint64_t prev_s, uint64_t now_s,
                          int have_prev);
void rf_release_service(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, uint64_t prev_s, uint64_t now_s,
                        int have_prev);
void rf_disc_service(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t prev_s, uint64_t now_s,
                     int have_prev);
/* Deferred DISC teardown across an in-flight serving FACCH UA (owned by
 * gsm_bts_svc.c): fires the recorded teardown when OUR UA completes
 * (BTS-TIMELINE publish) or dies (FACCH invalidate). */
void rf_disc_teardown_fire_deferred(GsmBtsState *bts, CobbaRadio *radio,
                                    CobbaObserverState *obs, int bts_on,
                                    int bts_locked, uint64_t now_s);
int rf_rach_trace_take(CobbaObserverState *ob);
void rf_sacch_dl_invalidate(GsmBtsState *bts, unsigned count);
void rf_traffic_assignment_queue(GsmBtsTrafficAssignmentState *s,
    const GsmBtsRxAssignment *serving,
    const CobbaRfSdcchDlRequest *request, uint64_t start_qs,
    uint64_t end_qs);
void rf_traffic_assignment_delivered(GsmBtsTrafficAssignmentState *s,
    const GsmBtsSdcchDlState *downlink);
int rf_agch_enqueue(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, int bts_locked,
                    uint32_t bts_phase_qs, uint32_t bts_lock_fn, uint64_t bts_lock_read, uint64_t source_seq, uint8_t ra,
                    uint32_t rach_fn, uint32_t request_ref_fn,
                    uint8_t bsic);

/* Hub/capture sampler cluster (Phase 9B-25): the hub air-sample entry,
 * continuous-carrier sampler, SACCH consume source, capture-image save,
 * and serial-lane reader owned by the hub and capture files. */
uint16_t rf_generate_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, int *bts_locked, uint64_t *bts_emit_qs, int *ctsi_sync_pending, int ctsi_release_resync, uint32_t bts_lock_fn, uint64_t bts_lock_read, int *master_dirty, uint64_t *master_qs, int *master_valid, uint32_t *transport_seq, uint32_t *transport_last_seq, uint32_t *lastch, unsigned *phase, unsigned *parity, unsigned *nlog, uint16_t cell_arfcn, char *sample_lane, CobbaRfSampleObserverContext *producer_context);
int rf_bts_continuous_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, uint32_t fn, uint32_t pos,
    int16_t *direct_sample);
int rf_bts_ua_sample(GsmBtsState *bts, CobbaRadio *radio,
    CobbaObserverState *obs, int bts_on,
    uint64_t air_qs, uint32_t fn, uint32_t pos, uint16_t arfcn,
    int16_t *direct_sample);
int rf_bts_lu_accept_sample(GsmBtsState *bts, CobbaRadio *radio,
    CobbaObserverState *obs, int bts_on,
    uint64_t air_qs, uint32_t fn, uint32_t pos, uint16_t arfcn,
    int16_t *direct_sample);
int rf_bts_release_sample(GsmBtsState *bts, CobbaRadio *radio,
    CobbaObserverState *obs, int bts_on,
    uint64_t air_qs, uint32_t fn, uint32_t pos, uint16_t arfcn,
    int16_t *direct_sample);
int rf_bts_disc_sample(GsmBtsState *bts, CobbaRadio *radio,
    CobbaObserverState *obs, int bts_on,
    uint64_t air_qs, uint32_t fn, uint32_t pos, uint16_t arfcn,
    int16_t *direct_sample);
void rf_sacch_dl_consume_source(GsmBtsState *bts, CobbaObserverState *obs,
    uint64_t source_qs, char source_burst);
void rf_capture_image_save_current(const CobbaRadio *radio,
    uint32_t fifo_block_generation, CobbaRfCaptureImage *dst);
/* A previous bank that is still flagged new while no readout owns it and no
 * receiver assignment can consume it would be double-counted by the DSP
 * slot ISR (one count per presented bank per completion).  A single capture
 * buffer overwrites unread data, so retire it: exactly one new bank per
 * completion.  Narrow scope: assigned-channel block assembly and the
 * swapped/draining paths never observe a retired bank. */
int cobba_rf_previous_stale_unread(const CobbaRadio *radio);
void cobba_rf_retire_previous(CobbaRadio *radio);
char rf_serial_lane(CobbaRadio *radio, unsigned component);

#endif
