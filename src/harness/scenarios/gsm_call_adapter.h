#ifndef MAD2_GSM_CALL_ADAPTER_H
#define MAD2_GSM_CALL_ADAPTER_H

#include <stddef.h>
#include <stdint.h>
#include "gsm/l3/gsm_call.h"
#include "gsm/l3/gsm_mt_call.h"
#include "gsm/l1/gsm_ul.h"
#include "harness/d2m_observe.h"
#include "mad2/cobba.h"
#include "harness/scenarios/gsm_call_caller_id.h"

enum {
    GSM_MT_RELEASE_GUARD_NONE = 0,
    GSM_MT_RELEASE_GUARD_QUIET,
    GSM_MT_RELEASE_GUARD_ADMISSION,
    GSM_MT_RELEASE_GUARD_TRANSMIT
};

/* P1 is deliberately an evidence adapter, not another radio model.  A host
 * supplies one already-decoded physical ledger item at a time. */
typedef enum {
    GSM_CALL_P1_EVIDENCE_PAGE = 1,
    GSM_CALL_P1_EVIDENCE_RACH,
    GSM_CALL_P1_EVIDENCE_AGCH,
    GSM_CALL_P1_EVIDENCE_ASSIGNMENT,
    GSM_CALL_P1_EVIDENCE_UL,
    GSM_CALL_P1_EVIDENCE_UA,
    GSM_CALL_P1_EVIDENCE_NATIVE_UA,
    GSM_CALL_P1_EVIDENCE_FACCH_DL,
    /* Generic continuing traffic-channel RF block service marker. */
    GSM_CALL_P1_EVIDENCE_TRAFFIC_SVC,
    /* Completed dedicated-mode DL SACCH serving block. */
    GSM_CALL_P1_EVIDENCE_SACCH_DL
} GsmCallP1EvidenceType;

typedef struct {
    GsmCallP1EvidenceType type;
    uint64_t sequence;
    uint8_t valid;
    /* Assignment identity is copied from the frozen COBBA receiver ledger. */
    uint32_t assignment_generation;
    uint32_t config_epoch;
    uint32_t native_config_epoch;
    /* Presence bits are required: zero is a valid encoded ARFCN/BSIC. */
    uint8_t assignment_valid, config_valid, native_config_valid;
    uint16_t arfcn;
    uint8_t bsic, channel_type, tn, subslot, tsc;
    uint8_t arfcn_valid, bsic_valid, channel_type_valid;
    uint8_t tn_valid, subslot_valid, tsc_valid;
    /* Physical ledger timing/provenance.  `block_fn` is the first frame of
     * the four-burst block; `delivery_fn` is the final burst frame where the
     * BTS ledger exposes a delivered marker. */
    uint32_t target_generation;
    uint64_t source_seq, transaction_seq;
    uint32_t block_fn, delivery_fn;
    uint64_t timing_qs;
    GsmUlBlock ul;
} GsmCallP1Evidence;

typedef int (*GsmCallP1NextEvidence)(void *opaque, GsmCallP1Evidence *out);

/* One immutable network FACCH request retained until the transport publishes
 * delivery of that exact source sequence, block and L2 payload. */
typedef struct {
    uint8_t pending;
    uint64_t source_sequence;
    uint32_t block_fn;
    unsigned delivered_floor; /* SDCCH counter before this admitted request. */
    uint8_t l2[GSM_MT_CALL_FRAME_BYTES];
} GsmCallPendingFacch;

/* Lab network policy durations in milliseconds of BTS air time. The no-answer
 * duration remains abbreviated for bounded scenarios; it is not a claim about
 * a deployed network's T301. Override via GSM_MT_T301_MS/GSM_MT_REPAGE_MS.
 * Zero/unset/invalid selects the default. Legacy *_STEPS values, when no *_MS
 * value is supplied, convert once at three 13 MHz cycles per historical tick. */
#define GSM_CALL_P1_T301_MS_DEFAULT 37000u
#define GSM_CALL_P1_REPAGE_MS_DEFAULT 11500u

typedef struct {
    /* Owned RF/BTS runtime (refactor Phase 6 flip): set once by the
     * harness/machine owner after declaration; preserved across init.
     * All ledger/queue observations route through this instance. */
    CobbaRfState *rf;
    GsmCall call;
    GsmMtCall mt_call;
    /* Absolute BTS master-cycle deadline, zero when disarmed. It runs while
     * unanswered in WAIT_CONNECT/ALERTING and originates DISCONNECT cause 19.
     * Rejected transport admission retains the expired deadline for retry. */
    uint64_t t301_deadline_cycle;
    /* Absolute BTS master-cycle deadline for a repeated page on RACH silence.
     * Queuing a copy rearms the period without replacing the transaction. */
    uint64_t repage_deadline_cycle;
    char imsi[16];
    /* Optional caller identity encoded into the network SETUP.  When empty,
     * retain the historical default builder payload. */
    uint8_t setup_info[GSM_MT_CALL_SETUP_INFO_MAX];
    uint8_t setup_info_len;
    uint8_t provisioned;
    uint8_t got_agch;
    uint8_t assigned;
    uint32_t assignment_generation, config_epoch, native_config_epoch;
    uint8_t assignment_valid, config_valid, native_config_valid;
    uint16_t arfcn;
    uint8_t bsic, channel_type, tn, subslot, tsc;
    uint8_t arfcn_valid, bsic_valid, channel_type_valid;
    uint8_t tn_valid, subslot_valid, tsc_valid;
    CobbaRfTxTargetStamp target_cookie;
    uint32_t target_generation;
    uint64_t last_sequence;
    uint64_t native_last_sequence;
    uint8_t sabm_seen;
    uint8_t bts_ua_seen;
    uint8_t native_ua_seen;
    /* A valid native UA may be published before the BTS UA ledger marker.
     * Keep one immutable, assignment-bound observation until that marker
     * arrives; this is evidence storage, not another protocol queue. */
    uint8_t native_ua_pending;
    uint64_t native_ua_pending_sequence;
    uint32_t native_ua_pending_fn;
    uint32_t native_ua_pending_assignment_generation;
    uint32_t native_ua_pending_config_epoch;
    uint32_t native_ua_pending_native_config_epoch;
    uint16_t native_ua_pending_arfcn;
    uint8_t native_ua_pending_bsic;
    uint8_t native_ua_pending_channel_type;
    uint8_t native_ua_pending_tn;
    uint8_t native_ua_pending_subslot;
    uint8_t native_ua_pending_tsc;
    uint8_t native_ua_pending_l2[GSM_MT_CALL_FRAME_BYTES];
    uint8_t setup_queue_attempted;
    uint8_t setup_queued;
    uint64_t sabm_sequence;
    uint64_t bts_ua_sequence;
    uint32_t sabm_block_fn;
    uint32_t bts_ua_block_fn;
    uint32_t bts_ua_delivery_fn;
    uint32_t native_ua_fn;
    uint8_t native_ua_l2[GSM_MT_CALL_FRAME_BYTES];
    uint8_t sabm_l2[GSM_MT_CALL_FRAME_BYTES];
    /* The immediately superseded traffic SABM.  FACCH decode latency can
     * deliver a second SABM decode in-stream before the BTS UA marker that
     * answers the first; the BTS may already have committed that UA to air.
     * Retain one generation so the predated UA can still close the join.
     * Exactness is unchanged: a UA must still match one physically observed
     * SABM's FACCH opportunity, epochs, and channel. */
    uint8_t prev_sabm_valid;
    uint32_t prev_sabm_block_fn;
    uint8_t prev_sabm_l2[GSM_MT_CALL_FRAME_BYTES];
    /* Exact queued CONNECT ACK identity retained until the physical FACCH
     * delivery event proves that same immutable request reached the DSP. */
    GsmCallPendingFacch connect_ack;
    /* Exact network RELEASE queued in response to a physically decoded
     * handset DISCONNECT.  It remains pending until the generic FACCH ledger
     * publishes delivery of this same immutable request. */
    GsmCallPendingFacch release;
    /* Service disconnect attribution: sticky direction markers.  Local is
     * set when this side originates clearing (T301 expiry); remote is set
     * when the handset's DISCONNECT is observed.  Cleared at call start;
     * read by the peer to attribute the completed release. */
    uint8_t link_clear_local;
    uint8_t link_clear_remote;
    /* Decoded handset ALERTING: raised only on the ALERTING-consuming
     * transition (WAIT_ALERTING into cipher/assignment), never inferred
     * from downstream states.  Cleared at call start; read by the peer
     * for the service alerting notify. */
    uint8_t link_alerting_observed;
    /* Exact RR Channel Release queued after handset RELEASE COMPLETE. */
    GsmCallPendingFacch channel_release;
    /* Exact empty UA queued in response to the handset's post-release DISC.
     * Both bearers admit its physical transmission only on a matching BTS
     * marker; a local release timeout makes no transmission claim. */
    GsmCallPendingFacch release_ua;
    /* Continuing traffic-service markers after the handset's physical
     * CONNECT, joined to the same frozen tuple.  They may overlap the
     * network ACK, but TCH readiness is admitted only after ACK delivery. */
    unsigned tch_svc_after_connect;
    /* Sequence barrier over the generic codec-frame ledger.  It is armed
     * only upon physical TCH admission, so alerting-tone frames from the same
     * native traffic epoch cannot establish active voice. */
    uint8_t codec_voice_armed;
    uint64_t codec_frame_floor;
    uint32_t codec_voice_native_epoch;
    /* Stateful BTS serving-stream maintenance: enabled once the CONNECT
     * ACKNOWLEDGE delivery completed, anchored to the last decoded traffic
     * uplink block. */
    uint8_t sacch_stream_on;
    uint32_t sacch_anchor_block_fn;
    uint64_t sacch_anchor_source_seq;
    uint32_t sacch_last_filled_anchor;
    /* UL evidence diagnostics: total UL evidence seen vs tuple-accepted.
     * Inert counters for the host heartbeat; no protocol input. */
    uint64_t ul_evidence_total;
    uint64_t ul_evidence_accepted;
    uint64_t next_tx_source_sequence;
    uint64_t last_tx_source_sequence;
    uint8_t last_tx_provenance;
    /* Last COBBA producer publication generation serviced by the adapter.
     * Process-local optimization state; reset/re-arm clears the validity bit. */
    uint64_t cobba_generation_seen;
    uint8_t cobba_generation_valid;
    GsmCallP1NextEvidence next;
    void *next_opaque;
    /* Borrowed addresses for the RF instance; no copied dynamic state.
     * Process-local, reset with the adapter, rebound when rf changes. */
    CobbaRfOwner sacch_owner;
    uint64_t release_guard_since_cycle;
    uint8_t release_guard_phase;
    uint8_t cc_guard_phase;
    uint8_t cc_release_retries;
    uint64_t cc_guard_since_cycle;
} GsmCallP1Adapter;

void gsm_call_p1_init(GsmCallP1Adapter *adapter,
                      GsmCallP1NextEvidence next, void *opaque);
int gsm_call_p1_provision(GsmCallP1Adapter *adapter, const char *imsi);
/* Set the caller digits for the next MT SETUP.  The value is copied and
 * encoded before the page is queued; no caller-owned storage is retained. */
int gsm_call_p1_set_caller_number(GsmCallP1Adapter *adapter,
                                  const char *number);
/* Re-arm a completed P1 transaction for a fresh page.  This is deliberately
 * fail-closed: only a fully released protocol endpoint with no pending/air
 * BTS downlink ledgers and SACCH disabled may be re-armed.  Callback/opaque
 * identity and the monotonic TX source-sequence provenance survive re-arm. */
int gsm_call_p1_rearm(GsmCallP1Adapter *adapter);
/* Shared transport quiescence check used by the physical retry helper. */
int gsm_call_p1_rearm_ledgers_clear(const GsmCallP1Adapter *adapter);
/* Retry one page which was physically delivered while an older dedicated
 * link was still retiring.  The caller must prove the RF assignment/native
 * channel has since become idle; this function only resets the protocol
 * transaction, preserves observer cursors/caller data, and queues one fresh
 * page.  It accepts only the pre-RACH state, so a real handset response can
 * never be overwritten by the retry. */
int gsm_call_p1_retry_page(GsmCallP1Adapter *adapter);
/* Originate network CC DISCONNECT cause 16 for the resting call at the
 * poll control boundary (remote withdraw/CLEAR on the internet leg).
 * The L3 prepare owns the state gate (every established transaction
 * state); the bearer follows the assignment (FACCH on TCH, SDCCH
 * while setup runs there).  Returns nonzero when the DISCONNECT left
 * the adapter; the existing handset-RELEASE tail closes the leg.
 * Refuses (returning 0, state untouched) with no transaction, once
 * gone, or while another clearing owns the teardown states. */
int gsm_call_p1_start_network_clear(GsmCallP1Adapter *adapter);
/* Explicit, out-of-tick host service. Returns number of accepted evidence
 * items, or a negative value for a bad argument. Invalid evidence is
 * consumed and ignored (fail closed). */
int gsm_call_p1_service(GsmCallP1Adapter *adapter, unsigned budget);
/* Clock/retry service for a push consumer that has no pending evidence.
 * Does not call next; ordinary callback consumers must use service above,
 * even when their callback returns zero (it can still change RF state). */
int gsm_call_p1_service_tick(GsmCallP1Adapter *adapter);
/* Poll the COBBA ledger only after the caller has completed its DSP/RF slice. */
int gsm_call_p1_service_from_cobba(GsmCallP1Adapter *adapter, unsigned budget);

/* Consume exactly one neutral MCU-drained native D2M observation.  This API
 * owns no RF timing and never treats a BTS/COBBA UA completion marker as a
 * handset receipt.  Returns 1 only for a strict, causal native UA; malformed,
 * stale, duplicate, or not-yet-drained reports return 0. */
int gsm_call_p1_service_native(GsmCallP1Adapter *adapter,
                               const NativeD2mReport *report);
/* Naming alias used by host frontends which drain the observer explicitly. */
int gsm_call_p1_service_from_native(GsmCallP1Adapter *adapter,
                                    const NativeD2mReport *report);

int gsm_call_p1_from_event(const CobbaRfP1Event *event, GsmCallP1Evidence *out);
int gsm_call_p1_target_admit(GsmCallP1Adapter *a, const GsmCallP1Evidence *e);
int gsm_call_p1_target_matches(const GsmCallP1Adapter *a, const GsmCallP1Evidence *e);
int gsm_call_p1_target_pending(const GsmCallP1Adapter *a);
int gsm_call_p1_target_promote(GsmCallP1Adapter *a);
int gsm_call_p1_assignment_evidence_valid(const GsmCallP1Evidence *e);
void gsm_call_p1_assignment_store(GsmCallP1Adapter *a, const GsmCallP1Evidence *e);
void gsm_call_p1_assignment_retire(GsmCallP1Adapter *a);

#endif
