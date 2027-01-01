#ifndef MAD2_GSM_LIVE_PEER_H
#define MAD2_GSM_LIVE_PEER_H

/* Model-neutral native network-peer coordinator.
 *
 * This layer owns request selection and observer provenance only.  The four
 * protocol adapters remain the source of all LAPDm/CC/MM/SMS transitions and
 * all downlink queue admission.  Callers feed it immutable P1/native records
 * after the DSP/RF slice; no UI, keypad, screen, or firmware state is read. */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gsm/l3/gsm_sms.h"
#include "gsm/bts/gsm_link_endpoint.h"
#include "harness/d2m_observe.h"
#include "harness/scenarios/gsm_call_adapter.h"
#include "harness/scenarios/gsm_mo_call_adapter.h"
#include "harness/scenarios/gsm_mo_sms_adapter.h"
#include "harness/scenarios/gsm_mt_sms_adapter.h"
#include "harness/scenarios/gsm_live_peer_sms_state.h"
#include "harness/scenarios/gsm_live_peer_ss.h"
#include "harness/scenarios/gsm_live_peer_wait.h"
#include "gsm/radio/radio.h"

#define GSM_LIVE_PEER_NUMBER_MAX 20u
#define GSM_LIVE_PEER_MO_PRELUDE_MAX 4u

typedef enum {
    GSM_LIVE_PEER_AUDIO_FISH = 0,
    GSM_LIVE_PEER_AUDIO_ECHO = 1,
    /* Explicit network source mode (values track the radio edge modes:
     * the coordinator passes the mode straight through on connect). */
    GSM_LIVE_PEER_AUDIO_NET = 2
} GsmLivePeerAudioMode;

typedef enum {
    GSM_LIVE_PEER_READY = 0,
    GSM_LIVE_PEER_MT_CALL,
    GSM_LIVE_PEER_MT_SMS,
    GSM_LIVE_PEER_MO_CALL,
    GSM_LIVE_PEER_MO_SMS,
    GSM_LIVE_PEER_MO_SMS_LOOPBACK,
    GSM_LIVE_PEER_SS,
    GSM_LIVE_PEER_FAILED
} GsmLivePeerState;

/* Coarse UI progress is derived only from adapter queue/delivery ledgers and
 * decoded handset evidence.  WAITING is deliberate when a finer phase is not
 * represented by an observed record. */
typedef enum {
    GSM_LIVE_PEER_PROGRESS_IDLE = 0,
    GSM_LIVE_PEER_PROGRESS_QUEUED,
    GSM_LIVE_PEER_PROGRESS_ON_AIR,
    GSM_LIVE_PEER_PROGRESS_HANDSET_RESPONSE,
    GSM_LIVE_PEER_PROGRESS_COMPLETE,
    GSM_LIVE_PEER_PROGRESS_FAILED,
    GSM_LIVE_PEER_PROGRESS_WAITING,
    GSM_LIVE_PEER_PROGRESS_ACTIVE
} GsmLivePeerProgress;

typedef enum {
    GSM_LIVE_PEER_REASON_NONE = 0,
    GSM_LIVE_PEER_REASON_BAD_ARGUMENT,
    GSM_LIVE_PEER_REASON_NO_RF,
    GSM_LIVE_PEER_REASON_BUSY,
    GSM_LIVE_PEER_REASON_NOT_ARMED,
    GSM_LIVE_PEER_REASON_STALE_P1,
    GSM_LIVE_PEER_REASON_STALE_NATIVE,
    GSM_LIVE_PEER_REASON_STALE_SOURCE,
    GSM_LIVE_PEER_REASON_ASSIGNMENT_FLOOR,
    GSM_LIVE_PEER_REASON_CONFIG_EPOCH,
    GSM_LIVE_PEER_REASON_NATIVE_EPOCH,
    GSM_LIVE_PEER_REASON_UNSUPPORTED_PAYLOAD,
    GSM_LIVE_PEER_REASON_ADAPTER_REJECTED,
    GSM_LIVE_PEER_REASON_PROTOCOL_FAILED,
    GSM_LIVE_PEER_REASON_PHYSICAL_INCOMPLETE,
    GSM_LIVE_PEER_REASON_MT_CLEAR_UNAVAILABLE,
    GSM_LIVE_PEER_REASON_SERVICE_REJECTED
} GsmLivePeerReason;

/* Narrow live-peer port.  The opaque owner keeps legacy adapter callbacks
 * source-compatible while all audio/lifecycle access uses typed sub-state
 * pointers.  The composition edge is responsible for constructing it. */
typedef struct {
    void *opaque_owner;
    GsmBtsState *bts;
    CobbaRadio *radio;
    CobbaHandset *handset;
    CobbaObserverState *observer;
    int *bts_on;
    uint32_t *bts_phase_qs;
    int *ctsi_oracle;
    int *ctsi_bcch_sch;
    int *log_on;
    uint32_t *lcg;
} GsmLivePeerRadioPort;

typedef struct {
    const GsmLivePeerRadioPort *ports;
    const char *imsi;
    const char *smsc;
    const uint8_t *fish_frames;
    unsigned fish_frame_count;
    unsigned mo_call_alert_dwell_frames;
} GsmLivePeerConfig;

typedef struct {
    const char *caller_number;
} GsmLivePeerMtCallRequest;

/* `septets` contains GSM-7 protocol values (one value per byte), matching
 * GsmSmsSubmit.ud.  The coordinator copies it before returning. */
typedef struct {
    const char *sender;
    const char *smsc;
    const uint8_t *septets;
    size_t septet_count;
    uint8_t cp_ti;
    uint8_t cp_data_normative_iei;
    uint8_t rp_mr;
    uint8_t scts[7];
} GsmLivePeerMtSmsRequest;

typedef struct {
    GsmLivePeerState state;
    GsmLivePeerReason reason;
    GsmLivePeerProgress progress;
    GsmLivePeerAudioMode audio_mode;
    uint8_t initialized;
    uint8_t mo_call_armed;
    uint8_t mo_call_active;
    uint8_t mo_sms_active;
    uint8_t request_pending;
    uint8_t protocol_complete;
    uint8_t physical_complete;
    uint8_t payload_valid;
    uint8_t loopback_pending;
    uint8_t mt_call_clear_available;
    uint64_t p1_sequence;
    uint64_t native_sequence;
    uint64_t source_floor;
    uint32_t assignment_floor;
    uint32_t config_epoch_floor;
    uint32_t native_config_epoch_floor;
    uint32_t active_assignment_generation;
    uint32_t active_config_epoch;
    uint32_t active_native_config_epoch;
    const char *state_name;
    const char *reason_name;
    const char *progress_name;
    const char *mt_call_clear_name;
    const char *audio_mode_name;
    char caller_number[GSM_LIVE_PEER_NUMBER_MAX + 2u];
    char sms_sender[GSM_LIVE_PEER_NUMBER_MAX + 2u];
    char mo_sms_recipient[GSM_LIVE_PEER_NUMBER_MAX + 2u];
    size_t mo_sms_text_len;
} GsmLivePeerStatus;

typedef enum {
    GSM_LIVE_PEER_MO_NONE = 0,
    GSM_LIVE_PEER_MO_CALL_OWNER,
    GSM_LIVE_PEER_MO_SMS_OWNER
} GsmLivePeerMoOwner;

/* Bounded pending-terminal wait: how many undelivered call-end records
 * the coordinator retains while the control queue stays full.  Two
 * covers the transient (one draining, one spare); a third ending call
 * cannot exist because admission is deferred while the wait is full. */
#define GSM_LIVE_PEER_TERMINAL_QUEUE 2u

typedef struct GsmLivePeer {
    GsmLivePeerRadioPort ports;
    char imsi[GSM_LIVE_PEER_IMSI_MAX + 1u];
    char smsc[GSM_LIVE_PEER_NUMBER_MAX + 2u];
    const uint8_t *fish_frames;
    unsigned fish_frame_count;
    unsigned mo_call_alert_dwell_frames;
    GsmLivePeerAudioMode audio_mode;
    uint8_t audio_bound;
    uint8_t audio_connected;
    uint8_t audio_bound_mode;
    GsmLivePeerState state;
    GsmLivePeerReason reason;
    GsmLivePeerProgress progress;
    uint8_t initialized;

    /* Observer floors are process-local consumption state.  They advance for
     * every newer physical record, including malformed records, so a rejected
     * report cannot be replayed into a later transaction. */
    uint64_t p1_sequence;
    uint64_t native_sequence;
    uint64_t uplink_source_floor[GSM_UL_SOURCE_COUNT];
    uint32_t uplink_assignment_generation;
    uint32_t assignment_floor;
    uint32_t config_epoch_floor;
    uint32_t native_config_epoch_floor;
    uint32_t active_assignment_generation;
    uint32_t active_config_epoch;
    uint32_t active_native_config_epoch;
    /* Starting watermark for network transmissions queued by the adapters. */
    uint64_t source_floor;

    GsmLivePeerMoOwner mo_owner;
    /* Production service interface for external call/SMS decisions.  All
     * NULL (the memset default) preserves the legacy local-only behavior.
     * Adapters remain the GSM state owners; a decision never injects
     * signalling or reads private firmware state. */
    GsmLinkServiceOps service_ops;
    /* Peer-owned production endpoint storage.  Lives outside the serialized
     * machine state; attach it to the BTS with gsm_live_peer_link_bind.
     * Snapshot restore detaches the port; the owner rebinds explicitly. */
    GsmLinkEndpoint link_endpoint;
    GsmLivePeerSmsState sms_link;
    /* Service notification progress: edge-triggered once per milestone per
     * call (ORIGINATE/ALERTING/CONNECTED bits below).  was_in_call tracks
     * the voice-call span (was_mo: which leg) for the terminal disconnect
     * notify.  Memset-zero init; the poll path maintains all three. */
    uint8_t link_was_in_call;
    uint8_t link_was_mo;
    uint8_t link_notify_mask;
    /* Immutable pending terminal records, drained FIFO before any live
     * edge.  They survive rearm and new-call starts (only a successful
     * enqueue+notify advances the wait), so a terminal event queued
     * behind a full control queue is never overwritten by the next
     * call's attribution.  Live edges wait behind them, preserving
     * record order. */
    uint8_t link_terminal_head;
    uint8_t link_terminal_count;
    uint8_t link_terminal_leg_is_mo[GSM_LIVE_PEER_TERMINAL_QUEUE];
    uint8_t link_terminal_origin[GSM_LIVE_PEER_TERMINAL_QUEUE];
    uint8_t link_terminal_cause[GSM_LIVE_PEER_TERMINAL_QUEUE];
    GsmLinkCtrlRecord link_terminal_record[GSM_LIVE_PEER_TERMINAL_QUEUE];
    /* Internet-leg intake state, maintained by gsm_live_peer_link_poll
     * (see gsm_live_peer_link.h).  The MT offer holds a peer-initiated
     * voice call while the service decides; echo bitmasks record the
     * milestones the relay actually echoed (the MO hold release reads
     * the MO bits); refused counts routed-SMS rejections the agent
     * reported back.  Memset-zero init. */
    uint8_t link_mt_offer_pending;
    uint8_t link_mt_offer_request[16];
    /* Set when an internet PAGE started the real MT adapter (as
     * opposed to a radio page or a held bare-endpoint offer).  The
     * intake uses it to release the adapter on remote withdraw or
     * clear; finish_mt_call clears it.  Memset-zero init. */
    uint8_t link_mt_link_owned;
    /* Intake-to-poll handoffs (see gsm_live_peer_link.h): the intake
     * only records; progress() acts at the poll boundary where the
     * full adapter machinery is linked.  Memset-zero init. */
    uint8_t link_mt_adapter_wanted;
    uint8_t link_mt_release_wanted;
    /* Retained busy-out (see link_mt_adapter_wanted): the poll
     * boundary flushes the CLEAR at the endpoint and clears this
     * only on delivery, retrying every poll until the control
     * queue accepts it. */
    uint8_t link_mt_busy_out_wanted;
    uint8_t link_mt_busy_cause;
    /* Set when the relay echoes progress on our MO leg: only a
     * relay-routed MO call carries those echoes, so this marks the
     * internet MO leg the way link_mt_link_owned marks the MT one.
     * finish_mo_call clears it; start_mo_owner clears it for the
     * next transaction.  Memset-zero init. */
    uint8_t link_mo_link_owned;
    uint8_t link_mo_echo_bits;
    uint8_t link_mt_echo_bits;
    uint64_t link_sms_refused;
    uint8_t link_sms_refused_op[16];
    CobbaRfP1Event mo_prelude[GSM_LIVE_PEER_MO_PRELUDE_MAX];
    unsigned mo_prelude_count;

    GsmCallP1Adapter mt_call;
    /* A page retry is armed only when the request began on a live dedicated
     * RF assignment.  The floors prove a later assignment/native teardown;
     * one retry is allowed after that physical idle boundary. */
    uint8_t mt_call_retry_armed;
    uint8_t mt_call_page_retry_count;
    uint32_t mt_call_assignment_generation_floor;
    uint32_t mt_call_native_generation_floor;
    GsmMtSmsAdapter mt_sms;
    GsmMoCallP1Adapter mo_call;
    GsmLiveServices ss;
    GsmMoSmsAdapter mo_sms;
    uint8_t call_evidence_pending;
    GsmCallP1Evidence call_evidence;

    char caller_number[GSM_LIVE_PEER_NUMBER_MAX + 2u];
    char mt_sms_sender[GSM_LIVE_PEER_NUMBER_MAX + 2u];
    uint8_t mt_sms_originator_raw[1u + GSM_SMS_MAX_ADDRESS_BYTES];
    uint8_t mt_sms_originator_raw_len;
    uint8_t mt_sms_use_raw_originator;
    char mt_sms_smsc[GSM_LIVE_PEER_NUMBER_MAX + 2u];
    uint8_t mt_sms_text[GSM_SMS_MAX_SEPTETS];
    size_t mt_sms_text_len;
    uint8_t mt_sms_scts[7];
    uint8_t mt_sms_cp_ti;
    uint8_t mt_sms_cp_data_normative_iei;
    uint8_t mt_sms_rp_mr;

    /* Loopback snapshot is copied from the completed MO SUBMIT before the
     * MT adapter is initialized. */
    uint8_t loopback_originator_raw[1u + GSM_SMS_MAX_ADDRESS_BYTES];
    uint8_t loopback_originator_raw_len;
    uint8_t loopback_text[GSM_SMS_MAX_SEPTETS];
    size_t loopback_text_len;
    char loopback_smsc[GSM_LIVE_PEER_NUMBER_MAX + 2u];
} GsmLivePeer;

int gsm_live_peer_init(GsmLivePeer *peer, const GsmLivePeerConfig *config);
int gsm_live_peer_set_audio_mode(GsmLivePeer *peer, GsmLivePeerAudioMode mode);
/* Reattach the existing source after a volatile radio reset. */
int gsm_live_peer_rebind_audio(GsmLivePeer *peer);
int gsm_live_peer_request_mt_call(GsmLivePeer *peer,
                                  const GsmLivePeerMtCallRequest *request);
int gsm_live_peer_request_mt_sms(GsmLivePeer *peer,
                                 const GsmLivePeerMtSmsRequest *request);

/* Feed exactly one immutable, already-drained observer record.  The return
 * value is 1 when the active protocol consumed it, 0 when it was consumed by
 * the coordinator but rejected/irrelevant, and -1 for a bad argument. */
int gsm_live_peer_service_p1(GsmLivePeer *peer, const CobbaRfP1Event *event);
int gsm_live_peer_service_native(GsmLivePeer *peer, const NativeD2mReport *report);

/* Retry queue admission and inspect adapter ledgers after a DSP/RF slice. */
int gsm_live_peer_poll(GsmLivePeer *peer, unsigned budget);

void gsm_live_peer_status(const GsmLivePeer *peer, GsmLivePeerStatus *status);
int gsm_live_peer_mo_prelude_pending(const GsmLivePeer *peer);
GsmLivePeerState gsm_live_peer_state(const GsmLivePeer *peer);
int gsm_live_peer_request_mt_call_clear(GsmLivePeer *peer);
/* Service-side remote ringing for a MANUAL-policy MO call: admits remote
 * progress and queues the withheld network ALERTING.  The hold stays
 * set for the later CONNECT. */
int gsm_live_peer_service_remote_ringing(GsmLivePeer *peer,
                                         uint32_t uplink_fn);
/* Service-side remote answer for a MANUAL-policy MO call: releases the
 * answer hold and queues the withheld network CONNECT. */
int gsm_live_peer_service_remote_answer(GsmLivePeer *peer,
                                        uint32_t uplink_fn);
const char *gsm_live_peer_state_name(GsmLivePeerState state);
const char *gsm_live_peer_reason_name(GsmLivePeerReason reason);
const char *gsm_live_peer_progress_name(GsmLivePeerProgress progress);
const char *gsm_live_peer_audio_mode_name(GsmLivePeerAudioMode mode);

/* Install (or, with NULL ops, clear) the production service interface.  A
 * peer with no callbacks keeps the legacy local-only admission path. */
static inline int gsm_live_peer_set_service_ops(GsmLivePeer *peer,
                                                const GsmLinkServiceOps *ops)
{
    if (!peer)
        return 0;
    if (ops) {
        peer->service_ops = *ops;
    } else {
        peer->service_ops.decide_mt_call = NULL;
        peer->service_ops.decide_mt_sms = NULL;
        peer->service_ops.notify_mo_originate = NULL;
        peer->service_ops.notify_mt_alerting = NULL;
        peer->service_ops.notify_connected = NULL;
        peer->service_ops.notify_disconnected = NULL;
        peer->service_ops.notify_network_clear = NULL;
        peer->service_ops.ctx = NULL;
    }
    return 1;
}

/* Internet-owned legs always use the network source. Keep the binding and
 * quiet-poll predicates on the same policy, independent of local fill choice. */
static inline GsmLivePeerAudioMode gsm_live_peer_effective_audio_mode(const GsmLivePeer *peer)
{
    return (peer->link_mt_link_owned || peer->link_mo_link_owned)
               ? GSM_LIVE_PEER_AUDIO_NET : peer->audio_mode;
}

/* Attach the peer-owned endpoint to its BTS (resetting the queues) or
 * detach it.  Binding is explicit and requires the same quiescence as the
 * endpoint reset; after a snapshot restore the owner rebinds. */
static inline int gsm_live_peer_link_bind(GsmLivePeer *peer, int enabled)
{
    if (!peer || !peer->ports.bts)
        return 0;
    gsm_link_endpoint_reset(&peer->link_endpoint);
    (void)gsm_link_endpoint_set_playout_delay(
        &peer->link_endpoint, GSM_LINK_DL_PLAYOUT_DELAY_GROUPS);
    gsm_link_endpoint_set_enabled(&peer->link_endpoint, enabled);
    peer->ports.bts->link_port = &peer->link_endpoint;
    return 1;
}

static inline int gsm_live_peer_link_unbind(GsmLivePeer *peer)
{
    if (!peer)
        return 0;
    if (peer->ports.bts &&
        peer->ports.bts->link_port == &peer->link_endpoint)
        peer->ports.bts->link_port = NULL;
    return 1;
}

/* Admit-by-default routing consults, for the request paths in
 * gsm_live_peer.c.  A missing callback admits (legacy behavior). */
static inline GsmLinkDecision gsm_live_peer_service_decide_mt_call(
    const GsmLivePeer *peer, const char *caller_number)
{
    if (!peer || !peer->service_ops.decide_mt_call || !caller_number)
        return GSM_LINK_DECISION_ADMIT;
    return peer->service_ops.decide_mt_call(peer->service_ops.ctx,
                                            caller_number);
}

static inline GsmLinkDecision gsm_live_peer_service_decide_mt_sms(
    const GsmLivePeer *peer, const char *sender, unsigned septet_count)
{
    if (!peer || !peer->service_ops.decide_mt_sms || !sender)
        return GSM_LINK_DECISION_ADMIT;
    return peer->service_ops.decide_mt_sms(peer->service_ops.ctx, sender,
                                          septet_count);
}

/* A service interface is present when any callback is installed.  Policy
 * alone routes nothing. */
static inline int gsm_live_peer_service_present(const GsmLivePeer *peer)
{
    if (!peer)
        return 0;
    return peer->service_ops.decide_mt_call != NULL ||
           peer->service_ops.decide_mt_sms != NULL ||
           peer->service_ops.notify_mo_originate != NULL ||
           peer->service_ops.notify_mt_alerting != NULL ||
           peer->service_ops.notify_connected != NULL ||
           peer->service_ops.notify_disconnected != NULL;
}

enum {
    GSM_LINK_NOTIFY_ORIGINATE = 1u << 0,
    GSM_LINK_NOTIFY_ALERTING = 1u << 1,
    GSM_LINK_NOTIFY_CONNECTED = 1u << 2
};

/* Decoded handset ALERTING on the MT leg: the adapter raises its sticky
 * observation only on the ALERTING-consuming transition (WAIT_ALERTING
 * into cipher/assignment), never by inferring from downstream states.  A
 * pre-alerting user reject diverts to release instead and leaves it
 * clear. */
static inline int gsm_live_peer_mt_alerting_observed(const GsmLivePeer *peer)
{
    if (!peer)
        return 0;
    return peer->mt_call.link_alerting_observed != 0u;
}

/* Observed dialed digits on the MO leg: GsmMoCall.called_number is written
 * only when a valid decoded SETUP commits, so a nonzero first digit means
 * the handset's SETUP was seen (not the configured expectation). */
static inline int gsm_live_peer_mo_originated(const GsmLivePeer *peer,
                                              const char **digits_out)
{
    if (!peer || peer->mo_call.call.called_number[0] == '\0')
        return 0;
    if (digits_out)
        *digits_out = peer->mo_call.call.called_number;
    return 1;
}

/* Null-safe service event emits.  Reasons and digits follow the observed
 * protocol facts; adapters stay the state owners. */
static inline void gsm_live_peer_notify_mo_originate(const GsmLivePeer *peer,
                                                     const char *destination)
{
    if (!peer || !peer->service_ops.notify_mo_originate || !destination)
        return;
    peer->service_ops.notify_mo_originate(peer->service_ops.ctx,
                                          destination);
}

static inline void gsm_live_peer_notify_mt_alerting(const GsmLivePeer *peer)
{
    if (!peer || !peer->service_ops.notify_mt_alerting)
        return;
    peer->service_ops.notify_mt_alerting(peer->service_ops.ctx);
}

static inline void gsm_live_peer_notify_connected(const GsmLivePeer *peer)
{
    if (!peer || !peer->service_ops.notify_connected)
        return;
    peer->service_ops.notify_connected(peer->service_ops.ctx);
}

static inline void gsm_live_peer_notify_disconnected(const GsmLivePeer *peer,
                                                     int leg_is_mo,
                                                     int origin,
                                                     int gsm_cause)
{
    if (!peer || !peer->service_ops.notify_disconnected)
        return;
    peer->service_ops.notify_disconnected(peer->service_ops.ctx, leg_is_mo,
                                          origin, gsm_cause);
}

/* Terminal attribution from the sticky direction markers, split for the
 * service boundary.  The leg names the clearing endpoint on this peer
 * (1 = MO, 0 = MT); the origin names who drove clearing in the
 * network-function perspective (HANDSET here is the internal
 * REMOTE_CLEAR: this peer's handset hung up); the GSM cause travels
 * separately (the MT clear_cause when the exchange carried one). */
static inline void gsm_live_peer_link_disconnect_parts(
    const GsmLivePeer *peer, int *leg_is_mo, int *origin, int *gsm_cause)
{
    int mo = peer && peer->link_was_mo;
    int o = GSM_LINK_CLEAR_ORIGIN_UNKNOWN;
    int c = 0;

    if (peer) {
        if (mo) {
            if (peer->mo_call.link_clear_local) {
                o = GSM_LINK_CLEAR_ORIGIN_NETWORK;
            } else if (peer->mo_call.link_clear_remote) {
                /* The MO validator only admits cause-16 DISCONNECT
                 * bytes, so the match itself is the cause observation. */
                o = GSM_LINK_CLEAR_ORIGIN_HANDSET;
                c = 16;
            }
        } else {
            if (peer->mt_call.link_clear_local) {
                o = GSM_LINK_CLEAR_ORIGIN_TIMEOUT;
            } else if (peer->mt_call.link_clear_remote) {
                o = GSM_LINK_CLEAR_ORIGIN_HANDSET;
            }
            if (peer->mt_call.mt_call.clear_cause_valid)
                c = (int)peer->mt_call.mt_call.clear_cause;
        }
    }
    if (leg_is_mo)
        *leg_is_mo = mo;
    if (origin)
        *origin = o;
    if (gsm_cause)
        *gsm_cause = c;
}

#endif
