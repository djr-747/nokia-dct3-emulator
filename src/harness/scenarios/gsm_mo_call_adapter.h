#ifndef MAD2_GSM_MO_CALL_ADAPTER_H
#define MAD2_GSM_MO_CALL_ADAPTER_H

#include <stdint.h>

#include "mad2/cobba.h"
#include "gsm/l3/gsm_mo_call.h"
#include "harness/d2m_observe.h"

#define GSM_MO_CALL_CHANNEL_RELEASE_PROVENANCE GSM_BTS_MO_CHANNEL_RELEASE_PROVENANCE

/* Pending downlink kinds.  Values 1..5 ride the SDCCH setup path;
 * 6..15 ride the FACCH; 16..19 are the pre-answer network-teardown
 * twins on the SDCCH (each shares one stored L3 result with its FACCH
 * twin because only one bearer is ever pending). */
enum {
    PENDING_SDCCH_CIPHER = 1,
    PENDING_SDCCH_RR_ACK = 2,
    PENDING_SDCCH_PROCEEDING = 3,
    PENDING_SDCCH_ALERTING = 4,
    PENDING_SDCCH_ASSIGNMENT = 5,
    PENDING_SDCCH_NETWORK_DISCONNECT = 16,
    PENDING_SDCCH_NETWORK_RELEASE_COMPLETE = 17,
    PENDING_SDCCH_NETWORK_CHANNEL_RELEASE = 18,
    PENDING_SDCCH_NETWORK_UA = 19,
    /* Handset-initiated RELEASE on the setup bearer (pre-answer
     * clearing): the SDCCH twin of PENDING_FACCH_RELEASE; both share
     * the one release_result slot. */
    PENDING_SDCCH_RELEASE = 20,
    /* Handset-leg CHANNEL RELEASE on the setup bearer: the SDCCH twin
     * of PENDING_FACCH_CHANNEL_RELEASE, sharing its result slot. */
    PENDING_SDCCH_CHANNEL_RELEASE = 21,
    PENDING_FACCH_CONNECT = 6,
    PENDING_FACCH_OTHER = 7
};

/* Observer-only adapter for a mobile-originated call.  It consumes the
 * generic COBBA P1 stream and owns no RF clock or guest state. */
typedef struct GsmMoPendingDl {
    uint8_t pending;
    uint8_t kind;                 /* 1 = SDCCH, 2 = FACCH */
    uint8_t provenance;           /* immutable queued FACCH producer */
    uint64_t source_sequence;
    uint32_t block_fn;
    uint32_t delivery_fn;
    unsigned delivered_floor;
    uint8_t l2[GSM_MO_CALL_FRAME_BYTES];
} GsmMoPendingDl;

/* A native D2M UA can cross the observer boundary before the corresponding
 * BTS/P1 markers.  Keep the complete immutable report, including its
 * producer identity and frozen tuple, until the P1 evidence makes the join
 * decidable.  There is one slot per logical phase (initial SDCCH 0x80 and
 * traffic FACCH 0xB0); a report is never replayed across those phases. */
typedef struct GsmMoPendingNativeUa {
    uint8_t pending;
    NativeD2mReport report;
} GsmMoPendingNativeUa;

typedef struct GsmMoCallP1Adapter {
    GsmMoCall call;
    /* Owned RF/BTS runtime (refactor Phase 6 flip): set once by the
     * harness/machine owner after declaration; preserved across init.
     * All ledger/queue observations route through this instance. */
    CobbaRfState *rf;
    CobbaRfOwner sacch_owner; /* View of rf, refreshed when the owner changes. */
    uint8_t armed;
    uint8_t rach_seen;
    uint8_t agch_seen;
    uint8_t assigned;
    uint8_t assignment_delivered;
    uint8_t sabm_seen;
    uint8_t bts_ua_seen;
    uint8_t native_ua_seen;
    uint8_t native_ua_pending;
    uint8_t traffic_assigned;
    uint8_t traffic_sabm_seen;
    uint8_t traffic_sabm_retry_seen;
    uint8_t traffic_bts_ua_seen;
    uint8_t traffic_native_ua_seen;
    uint8_t traffic_native_ua_pending;
    GsmMoPendingNativeUa native_ua_pending_report;
    GsmMoPendingNativeUa traffic_native_ua_pending_report;
    uint8_t connect_delivered;
    uint8_t connect_rr_delivered;
    uint8_t connect_ack_seen;
    /* Handset N(R) from the admitted CONNECT ACK uplink: the phone's
     * acknowledged downlink slot, hence our next transmit N(S). Latched
     * with connect_ack_seen; applied at ACTIVE promotion. */
    uint8_t connect_ack_nr;
    uint8_t active;
    uint8_t codec_valid; /* Observation only; never a call-service gate. */
    uint8_t alerting_delivered;
    unsigned traffic_svc_after_connect;
    uint16_t alert_dwell_frames;
    /* Expected SETUP digits, re-applied to the L3 call on every rearm.
     * Empty means the L3 default (12345). */
    char expected_called_number[21];

    /* Frozen physical assignment identity. */
    uint32_t assignment_generation;
    uint32_t config_epoch;
    uint32_t native_config_epoch;
    uint16_t arfcn;
    uint8_t bsic, channel_type, tn, subslot, tsc;
    uint8_t assignment_valid, config_valid, native_config_valid;
    uint8_t arfcn_valid, bsic_valid, channel_type_valid;
    uint8_t tn_valid, subslot_valid, tsc_valid;

    uint32_t alerting_block_fn, alerting_delivery_fn, dwell_target_fn;
    uint32_t assignment_block_fn, assignment_delivery_fn;
    uint32_t sabm_block_fn, bts_ua_block_fn;
    uint32_t traffic_sabm_block_fn, traffic_bts_ua_block_fn;
    /* Pre-retry SABM anchor, latched once by the first TCH SABM retry.  A
     * BTS UA already queued against the original SABM stays acceptable
     * after the rebind binds the live anchor to the retry.  Valid iff
     * traffic_sabm_retry_seen. */
    uint32_t traffic_sabm_first_block_fn;
    uint32_t native_ua_fn, traffic_native_ua_fn;
    uint8_t sabm_l2[GSM_MO_CALL_FRAME_BYTES];
    uint8_t traffic_sabm_l2[GSM_MO_CALL_FRAME_BYTES];
    uint8_t native_ua_l2[GSM_MO_CALL_FRAME_BYTES];
    uint8_t traffic_native_ua_l2[GSM_MO_CALL_FRAME_BYTES];

    GsmMoCallResult sabm_result;
    uint8_t sabm_result_pending;
    /* Ciphering is not admitted to the pure FSM until the queued SDCCH
     * block's physical delivery marker returns. */
    GsmMoCallResult cipher_result;
    uint8_t cipher_result_pending;
    GsmMoCallResult rr_result;
    uint8_t rr_result_pending;
    GsmMoCallResult traffic_sabm_result;
    uint8_t traffic_sabm_result_pending;
    GsmMoCallResult connect_ack_result;
    uint8_t connect_ack_result_pending;
    uint8_t connect_rr_result_pending;
    GsmMoCallResult assignment_result;
    uint8_t assignment_result_pending;
    /* Teardown responses remain retained until their exact FACCH completion
     * event crosses the P1 observer boundary. */
    GsmMoCallResult release_result;
    GsmMoCallResult channel_release_result;
    GsmMoCallResult ua_result;
    GsmMoCallResult network_disconnect_result;
    GsmMoCallResult network_release_complete_result;
    GsmMoCallResult network_channel_release_result;
    /* Service disconnect attribution: sticky direction markers.  Local is
     * set when this side originates clearing (network clear/channel
     * release); remote is set when the handset's DISCONNECT is observed.
     * Cleared at call start; read by the peer to attribute the release. */
    uint8_t link_clear_local;
    uint8_t link_clear_remote;
    /* Internet-owned legs only: the handset leaves the channel on
     * Channel Release without a DISC, so the chained duplicate's
     * delivery closes the DISC wait proactively.  Native legs keep
     * the handset's own DISC/UA exchange (and its resync). */
    uint8_t proactive_dup_close;
    uint8_t release_result_pending;
    uint8_t channel_release_result_pending;
    uint8_t ua_result_pending;
    uint8_t network_disconnect_result_pending;
    uint8_t network_release_complete_result_pending;
    uint8_t network_channel_release_result_pending;
    GsmMoCallResult retry_result;
    uint8_t retry_valid, retry_kind, retry_provenance;
    uint32_t retry_uplink_fn;
    /* Proactive Channel Release retransmit: queued when the first copy's
     * delivery completes, for a handset whose DSP missed the first copy
     * while exiting voice.  Holds the retransmit's queue source sequence
     * (0 = none outstanding); consumed when its delivery arrives. */
    uint64_t channel_release_dup_source;
    uint32_t network_channel_anchor_fn;
    GsmMoPendingDl pending;
    uint64_t next_tx_source_sequence;
    uint64_t last_tx_source_sequence;
    uint8_t last_tx_provenance;
    uint64_t last_sequence;
    uint64_t native_last_sequence;
    uint64_t codec_frame_floor;
    uint32_t codec_native_epoch;
    uint8_t tchfill_on;
    uint8_t sacch_stream_on;
    uint32_t sacch_anchor_block_fn;
    uint64_t sacch_anchor_source_seq;
    /* Floors survive a completed call so stale epochs cannot be reused by
     * the next physical assignment. */
    uint32_t retired_assignment_generation;
    uint32_t retired_native_config_epoch;
    /* BTS-owned release admission/transmission/quiet guards. Expiry ends
     * local work; it never fabricates transmission or handset evidence. */
    uint64_t release_guard_since_cycle;
    uint8_t release_guard_phase;
    uint8_t cc_guard_phase;
    uint8_t cc_release_retries;
    uint64_t cc_guard_since_cycle;
} GsmMoCallP1Adapter;

void gsm_mo_call_p1_init(GsmMoCallP1Adapter *adapter,
                         unsigned alert_dwell_frames);
/* Expected SETUP digits for this adapter (default 12345).  Stored on the
 * adapter so every rearm re-applies it to the fresh L3 call.  Only valid
 * while the L3 call is READY. */
int gsm_mo_call_p1_configure_called_number(GsmMoCallP1Adapter *adapter,
                                           const char *digits);
int gsm_mo_call_p1_arm(GsmMoCallP1Adapter *adapter);
int gsm_mo_call_p1_service_from_cobba(GsmMoCallP1Adapter *adapter,
                                      unsigned budget);
int gsm_mo_call_p1_service_native(GsmMoCallP1Adapter *adapter,
                                  const NativeD2mReport *report);
int gsm_mo_call_p1_service_from_native(GsmMoCallP1Adapter *adapter,
                                       const NativeD2mReport *report);

/* Backend answer policy: hold the automatic network CONNECT (MANUAL) or
 * leave the legacy automatic answer in place (AUTO_KEEP).  The hold is set
 * before assignment completes; gsm_mo_call_p1_emit_held_connect releases
 * the withheld CONNECT once the service answers with the remote endpoint's
 * real progress.  Under MANUAL the automatic ALERTING is held the same
 * way: gsm_mo_call_p1_emit_held_alerting releases it once the service
 * admits remote ringing, and the hold still guards the later CONNECT.
 * Both take effect at existing control boundaries only. */
int gsm_mo_call_p1_set_answer_hold(GsmMoCallP1Adapter *adapter, int on);
int gsm_mo_call_p1_emit_held_alerting(GsmMoCallP1Adapter *adapter,
                                      uint32_t uplink_fn);
int gsm_mo_call_p1_emit_held_connect(GsmMoCallP1Adapter *adapter,
                                     uint32_t uplink_fn);
/* Release-in-flight queries for the service's idempotent releases. */
int gsm_mo_call_p1_alerting_release_in_flight(
    const GsmMoCallP1Adapter *adapter);
/* True once the service's remote answer has left the adapter: the held
 * CONNECT is queued, delivered, or armed for transport retry. */
int gsm_mo_call_p1_connect_release_in_flight(
    const GsmMoCallP1Adapter *adapter);
/* Start a network-initiated normal clear: from ACTIVE over FACCH, or
 * pre-answer (proceeding ack, alerting dwell, assignment wait) over
 * FACCH once the traffic link exists, SDCCH otherwise.  uplink_fn
 * anchors the queued opportunity; the clear advances only after exact
 * delivery, and a queue rejection preserves everything for the next
 * boundary. */
int gsm_mo_call_p1_start_network_clear(GsmMoCallP1Adapter *adapter,
                                       uint32_t uplink_fn);
/* RR-only network teardown from ACTIVE: queue CHANNEL RELEASE without a CC
 * DISCONNECT (for a peer that cannot clear itself). Same delivery gating;
 * the release completes via the LAPDm UA exchange or the quiet-guard. */
int gsm_mo_call_p1_start_network_channel_release(GsmMoCallP1Adapter *adapter,
                                                 uint32_t uplink_fn);

/* Re-arm only after physical teardown, native channel invalidation, and
 * BTS-visible registration have all been observed. bts_registered is
 * sampled by the caller from the BTS registration ledger
 * (gsm_bts_registration_lu_current) — never from handset MMI bytes, which
 * a real BTS cannot see. */
int gsm_mo_call_p1_rearm(GsmMoCallP1Adapter *adapter,
                         int bts_registered);

/* Return whether all external teardown/rearm gates currently permit a new
 * call.  This is an observer-only predicate: it never mutates the adapter. */
int gsm_mo_call_p1_can_rearm(const GsmMoCallP1Adapter *adapter,
                             int bts_registered);

/* Test/alternate-host seam: consume one supplied P1 event. */
int gsm_mo_call_p1_service_event(GsmMoCallP1Adapter *adapter,
                                 const CobbaRfP1Event *event);
int gsm_mo_call_p1_target_from_event(const CobbaRfP1Event *event,
                                     GsmMoCallTarget *target);
/* Shared receiver-retire port (defined alongside the MT retire so no new
 * weak seam is introduced): clears the dead dedicated tuple at RELEASED
 * when generation/epoch still match. */
void gsm_call_p1_receiver_retire(CobbaRfOwner *o,
                                 uint32_t assignment_generation,
                                 uint32_t config_epoch);
int gsm_mo_call_p1_target_event_valid(const GsmMoCallP1Adapter *adapter,
                                      const CobbaRfP1Event *event,
                                      GsmMoCallTarget *target);
int gsm_mo_call_p1_target_sabm_retry(GsmMoCallP1Adapter *adapter,
                                      const CobbaRfP1Event *event);
int gsm_mo_call_p1_target_promote(GsmMoCallP1Adapter *adapter,
                                  const GsmMoCallResult *result,
                                  const GsmMoCallTarget *target);
int gsm_mo_call_p1_target_promote_physical(
    GsmMoCallP1Adapter *adapter, const GsmMoCallTarget *target);

/* Advance physical delivery/retry/ACTIVE housekeeping without consuming the
 * shared P1 stream.  Native live-peer callers use this once per platform
 * slice when no new P1 event is available. */
int gsm_mo_call_p1_service_tick(GsmMoCallP1Adapter *adapter);

int gsm_mo_call_rf_admit_channel_release(GsmMoCallP1Adapter *adapter,
                                         const CobbaRfP1Event *event,
                                         uint64_t source_sequence);
int gsm_mo_call_rf_can_admit_channel_release(
    const GsmMoCallP1Adapter *adapter, const CobbaRfP1Event *event,
    uint64_t source_sequence);

const char *gsm_mo_call_p1_state_name(const GsmMoCallP1Adapter *adapter);

#endif
