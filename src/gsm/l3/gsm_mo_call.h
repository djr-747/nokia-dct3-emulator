#ifndef MAD2_GSM_MO_CALL_H
#define MAD2_GSM_MO_CALL_H

#include <stddef.h>
#include <stdint.h>
#include "gsm/l3/gsm_call_timeout.h"

/* LAPDm blocks exchanged by the native SAPI-0 endpoint. */
#define GSM_MO_CALL_FRAME_BYTES 23u
#define GSM_MO_CALL_LAPDM_INFO_BYTES (GSM_MO_CALL_FRAME_BYTES - 3u)
#define GSM_MO_CALL_SETUP_MAX_BYTES 256u
#define GSM_MO_CALL_CSD_BEARER_BYTES 7u
#define GSM_MO_CALL_FILL 0x2Bu

typedef enum {
    GSM_MO_CALL_READY = 0,
    GSM_MO_CALL_WAIT_CIPHER_COMMAND,
    GSM_MO_CALL_WAIT_CIPHER_COMPLETE,
    GSM_MO_CALL_WAIT_SETUP,
    GSM_MO_CALL_WAIT_PROCEEDING_ACK,
    GSM_MO_CALL_WAIT_ALERTING_DWELL,
    GSM_MO_CALL_WAIT_ASSIGNMENT,
    GSM_MO_CALL_WAIT_CONNECT_ACK,
    GSM_MO_CALL_ACTIVE,
    GSM_MO_CALL_WAIT_NETWORK_DISCONNECT_DELIVERY,
    GSM_MO_CALL_WAIT_NETWORK_RELEASE,
    GSM_MO_CALL_WAIT_NETWORK_RELEASE_COMPLETE_DELIVERY,
    GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE,
    GSM_MO_CALL_WAIT_NETWORK_CHANNEL_RELEASE_DELIVERY,
    /* Teardown is split at every network delivery boundary.  A decoded
     * handset frame only prepares the next network block; the corresponding
     * admit_physical_delivery() call is what crosses that boundary. */
    GSM_MO_CALL_WAIT_RELEASE_DELIVERY,
    GSM_MO_CALL_WAIT_RELEASE_COMPLETE,
    GSM_MO_CALL_WAIT_CHANNEL_RELEASE_DELIVERY,
    GSM_MO_CALL_WAIT_DISC,
    GSM_MO_CALL_WAIT_UA_DELIVERY,
    GSM_MO_CALL_RELEASED,
    GSM_MO_CALL_FAILED
} GsmMoCallState;

typedef enum {
    GSM_MO_CALL_REASON_NONE = 0,
    GSM_MO_CALL_REASON_BAD_ARGUMENT,
    GSM_MO_CALL_REASON_BAD_ADDRESS,
    GSM_MO_CALL_REASON_BAD_CONTROL,
    GSM_MO_CALL_REASON_BAD_LENGTH,
    GSM_MO_CALL_REASON_BAD_MESSAGE,
    GSM_MO_CALL_REASON_BAD_SEQUENCE,
    GSM_MO_CALL_REASON_DUPLICATE,
    GSM_MO_CALL_REASON_OUT_OF_ORDER
} GsmMoCallReason;

/* RR Ciphering Mode Setting values.  A5/0 is the laboratory BTS default;
 * A5/1 remains an explicit opt-in for a future authenticated/Kc-backed path. */
typedef enum {
    GSM_MO_CALL_CIPHER_A5_0 = 0,
    GSM_MO_CALL_CIPHER_A5_1 = 1
} GsmMoCallCipherAlgorithm;

typedef enum {
    GSM_MO_CALL_DELIVERY_NONE = 0,
    GSM_MO_CALL_DELIVERY_RELEASE,
    GSM_MO_CALL_DELIVERY_CHANNEL_RELEASE,
    GSM_MO_CALL_DELIVERY_UA,
    GSM_MO_CALL_DELIVERY_NETWORK_DISCONNECT,
    GSM_MO_CALL_DELIVERY_NETWORK_RELEASE_COMPLETE,
    GSM_MO_CALL_DELIVERY_NETWORK_CHANNEL_RELEASE,
    /* Steady-state LAPDm RR ack for an in-sequence uplink I-frame whose
     * L3 content needs no CC action (live DTMF during voice).  Keeps the
     * handset V(A) moving so a queued DISCONNECT is not wedged behind an
     * unacked frame; same-channel transmit-and-forget, no state change. */
    GSM_MO_CALL_DELIVERY_RR_ACK
} GsmMoCallDelivery;

/* Identity copied from the BTS-owned, physically delivered TCH/F target.
 * This is deliberately a protocol-only copy of the RF target stamp: the MO
 * FSM never discovers it from MDI/MDISND or from a screen/L2 verdict. */
typedef struct {
    uint8_t valid;
    uint8_t channel_type;
    uint8_t tn;
    uint8_t subslot;
    uint8_t tsc;
    uint8_t bsic;
    uint8_t logical_channel;
    uint16_t arfcn;
    /* Distinct BTS-owned provisional identity for this delivered target;
     * serving_generation remains the native RF collector generation. */
    uint32_t target_generation;
    uint32_t serving_generation;
    uint32_t serving_config_epoch;
    uint32_t native_config_epoch;
    uint64_t source_seq;
    uint64_t transaction_seq;
} GsmMoCallTarget;

typedef enum {
    GSM_MO_CALL_TARGET_STAGE_NONE = 0,
    GSM_MO_CALL_TARGET_STAGE_ASSIGNMENT,
    GSM_MO_CALL_TARGET_STAGE_SABM,
    GSM_MO_CALL_TARGET_STAGE_UA,
    GSM_MO_CALL_TARGET_STAGE_COMPLETE
} GsmMoCallTargetStage;

typedef enum {
    GSM_MO_CALL_TARGET_ACTION_NONE = 0,
    GSM_MO_CALL_TARGET_ACTION_SABM,
    GSM_MO_CALL_TARGET_ACTION_ASSIGNMENT_COMPLETE
} GsmMoCallTargetAction;

typedef struct {
    GsmMoCallState before;
    GsmMoCallState after;
    unsigned source_sequence;
    GsmMoCallReason reason;
    uint8_t outbound_valid;
    uint8_t rebase_traffic;
    uint8_t called_number_valid;
    uint8_t called_number_len;
    uint8_t cc_ti_pd_valid;
    uint8_t cc_mobile_ti_pd;
    uint8_t delivery;
    uint8_t supervisory;
    /* Target actions are emitted only by the cookie-aware helpers below.
     * `target_promote` is a request to the caller to promote its live RF
     * receiver after exact Assignment Complete evidence; it is not a state
     * verdict by itself. */
    uint8_t target_action;
    uint8_t target_promote;
    GsmMoCallTarget target;
    char called_number[21];
    uint8_t csd_bearer[GSM_MO_CALL_CSD_BEARER_BYTES];
    uint8_t setup_segment_len;
    uint8_t setup_segment[GSM_MO_CALL_LAPDM_INFO_BYTES];
    uint8_t outbound[GSM_MO_CALL_FRAME_BYTES];
} GsmMoCallResult;

typedef struct {
    GsmMoCallState state;
    unsigned source_sequence;
    uint8_t tx_ns;
    uint8_t rx_ns;
    uint8_t timeout_disconnect_cause;
    uint8_t timeout_release_cause;
    uint8_t release_acknowledged;
    GsmMoCallReason reason;
    uint16_t tch_arfcn;
    uint8_t tch_tsc;
    uint8_t tch_tn;
    uint8_t tch_valid;
    uint8_t traffic_link_admitted;
    uint8_t alerting_dwell_admitted;
    /* Backend answer policy: when set, assignment completion admits the
     * traffic link but withholds the network CONNECT until the service
     * releases the hold (gsm_mo_call_emit_held_connect).  An Internet call
     * waits for the remote endpoint's real progress instead of answering
     * automatically; AUTO_KEEP leaves this clear (legacy behavior). */
    uint8_t answer_hold;
    uint8_t cc_ti_pd_valid;
    uint8_t cc_mobile_ti_pd;
    uint8_t cipher_algorithm;
    uint8_t pending_delivery;
    unsigned pending_delivery_sequence;
    GsmMoCallTarget target;
    uint8_t target_stage;
    char called_number[21];
    uint8_t csd_bearer[GSM_MO_CALL_CSD_BEARER_BYTES];
    uint16_t setup_len;
    uint8_t setup[GSM_MO_CALL_SETUP_MAX_BYTES];
    /* Empty accepts any valid dialed number. Scenario callers may restrict
     * SETUP to these digits before starting a call. */
    char expected_called_number[21];
} GsmMoCall;

#define GSM_MO_CALL_DEFAULT_CALLED_NUMBER "12345"

void gsm_mo_call_init(GsmMoCall *call);
int gsm_mo_call_configure_called_number(GsmMoCall *call,
                                        const char *digits);
int gsm_mo_call_configure_tch(GsmMoCall *call, uint16_t arfcn,
                              uint8_t tsc, uint8_t tn);
/* Select the BTS ciphering policy before the call starts.  A5/0 is the
 * zero-initialized default and keeps all subsequent air blocks clear. */
int gsm_mo_call_configure_ciphering(GsmMoCall *call,
                                     GsmMoCallCipherAlgorithm algorithm);

/* Pure builders.  Builders never mutate call state; the corresponding
 * prepare/commit operation is what reserves a sequence number. */

/* Two-octet network-originated CC info: the network side inverts the TI
 * flag (04.08 10.2) of the mobile-allocated TI/PD octet and appends the
 * message type. Stateless so HLE adapters can encode the same bytes as
 * the state-gated frame builders without owning the flag rule. */
void gsm_mo_call_network_info(uint8_t out[2], uint8_t mobile_ti_pd,
                              uint8_t type);
int gsm_mo_call_build_ua(
    const uint8_t sabm[GSM_MO_CALL_FRAME_BYTES],
    uint8_t frame[GSM_MO_CALL_FRAME_BYTES]);
int gsm_mo_call_build_ciphering_command(const GsmMoCall *call,
                                        uint8_t frame[GSM_MO_CALL_FRAME_BYTES]);
int gsm_mo_call_build_call_proceeding(const GsmMoCall *call,
                                      uint8_t frame[GSM_MO_CALL_FRAME_BYTES]);
int gsm_mo_call_build_alerting(const GsmMoCall *call,
                               uint8_t frame[GSM_MO_CALL_FRAME_BYTES]);
int gsm_mo_call_build_assignment(const GsmMoCall *call,
                                 uint8_t frame[GSM_MO_CALL_FRAME_BYTES]);
int gsm_mo_call_build_connect(const GsmMoCall *call,
                              uint8_t frame[GSM_MO_CALL_FRAME_BYTES]);
/* Emit the withheld network ALERTING after remote-progress admission.
 * Pure uplink-free companion to the PROCEEDING-acknowledgement path:
 * requires the held WAIT_PROCEEDING_ACK state.  The hold stays set: it
 * still guards the later CONNECT. */
int gsm_mo_call_prepare_held_alerting(GsmMoCall *call,
                                      GsmMoCallResult *result);
/* Emit the withheld network CONNECT after an answer-hold release.  Pure
 * uplink-free companion to the assignment-complete path: requires the held
 * WAIT_ASSIGNMENT state with an admitted traffic link and a clear hold.
 * The adapter queues and commits the result exactly like a prepared uplink
 * outcome. */
int gsm_mo_call_prepare_held_connect(GsmMoCall *call,
                                     GsmMoCallResult *result);
int gsm_mo_call_build_network_disconnect(const GsmMoCall *call,
                                         uint8_t frame[GSM_MO_CALL_FRAME_BYTES]);
int gsm_mo_call_build_network_channel_release(const GsmMoCall *call,
                                              uint8_t frame[GSM_MO_CALL_FRAME_BYTES]);

/* Admit the initial SABM/CM SERVICE REQUEST, prepare the ciphering command,
 * and prepare the later RR Assignment Command.  Prepare is side-effect free;
 * commit is called only after the physical endpoint accepts the output. */
int gsm_mo_call_prepare(const GsmMoCall *call,
                        const uint8_t uplink[GSM_MO_CALL_FRAME_BYTES],
                        GsmMoCallResult *result);
int gsm_mo_call_prepare_ciphering(const GsmMoCall *call,
                                  GsmMoCallResult *result);
int gsm_mo_call_prepare_assignment(const GsmMoCall *call,
                                   GsmMoCallResult *result);
int gsm_mo_call_prepare_network_disconnect(const GsmMoCall *call,
                                           GsmMoCallResult *result);
/* Pre-answer variant: same DISCONNECT once SETUP fixed the transaction
 * identity but before ACTIVE (proceeding ack, alerting dwell, or
 * assignment wait).  The existing tail closes the leg from
 * WAIT_NETWORK_DISCONNECT_DELIVERY onward. */
int gsm_mo_call_prepare_network_disconnect_early(const GsmMoCall *call,
                                                 GsmMoCallResult *result);
int gsm_mo_call_prepare_network_channel_release(const GsmMoCall *call,
                                                GsmMoCallResult *result);
/* RR-only teardown from ACTIVE: releases the dedicated channel without a
 * CC DISCONNECT (the CC-deaf peer never sees it). Used when the handset
 * cannot clear itself; the LAPDm UA exchange or the quiet-guard completes
 * the release afterwards. */
int gsm_mo_call_prepare_network_channel_release_from_active(
    const GsmMoCall *call, GsmMoCallResult *result);
/* Proactive UA after the Channel Release duplicate delivers (see above).
 * Same bytes/sequence as the DISC-answered UA, without the uplink. */
int gsm_mo_call_prepare_proactive_ua(GsmMoCall *call,
                                     GsmMoCallResult *result);
int gsm_mo_call_commit(GsmMoCall *call, const GsmMoCallResult *result);
int gsm_mo_call_step(GsmMoCall *call,
                     const uint8_t uplink[GSM_MO_CALL_FRAME_BYTES],
                     GsmMoCallResult *result);

/* The network adapter calls this only after the physical alerting dwell has
 * elapsed.  It exposes the timer boundary without putting wall-clock logic
 * in this deterministic protocol module. */
int gsm_mo_call_admit_alerting_dwell(GsmMoCall *call);

/* Convenience for adapters that have already physically delivered the empty
 * traffic-link SABM/UA exchange.  The generic prepare path also admits SABM
 * transactionally and is preferred when a UA must be queued. */
int gsm_mo_call_admit_traffic_link(GsmMoCall *call,
                                   const uint8_t sabm[GSM_MO_CALL_FRAME_BYTES]);

/* Target-TCH handover is a separate evidence chain.  Assignment only records
 * the immutable BTS cookie; a real target SABM, its explicit target UA, and
 * exact Assignment Complete must arrive in that order. */
int gsm_mo_call_target_valid(const GsmMoCallTarget *target);
int gsm_mo_call_target_matches(const GsmMoCall *call,
                               const GsmMoCallTarget *target);
int gsm_mo_call_admit_target_assignment(
    GsmMoCall *call, const GsmMoCallTarget *target);
int gsm_mo_call_admit_target_sabm(GsmMoCall *call,
                                  const GsmMoCallTarget *target);
int gsm_mo_call_admit_target_ua(GsmMoCall *call,
                                const GsmMoCallTarget *target);
int gsm_mo_call_prepare_target_sabm(
    const GsmMoCall *call,
    const uint8_t uplink[GSM_MO_CALL_FRAME_BYTES],
    const GsmMoCallTarget *target, GsmMoCallResult *result);
int gsm_mo_call_prepare_target_assignment_complete(
    const GsmMoCall *call,
    const uint8_t uplink[GSM_MO_CALL_FRAME_BYTES],
    const GsmMoCallTarget *target, GsmMoCallResult *result);
/* Uplinks on the promoted bearer while the network CONNECT waits for the
 * service's remote answer (answer hold with target_stage COMPLETE).  Pure
 * like the other prepare entry points; commit is called only after the
 * physical endpoint accepts any queued output. */
int gsm_mo_call_prepare_target_held_uplink(
    const GsmMoCall *call,
    const uint8_t uplink[GSM_MO_CALL_FRAME_BYTES],
    const GsmMoCallTarget *target, GsmMoCallResult *result);
/* The caller invokes this only after the native receiver promotion itself
 * succeeds.  Passing the prepared result ties the promotion request to the
 * exact decoded Assignment Complete block. */
int gsm_mo_call_admit_target_promotion(
    GsmMoCall *call, const GsmMoCallResult *result,
    const GsmMoCallTarget *target);
int gsm_mo_call_target_result_valid(const GsmMoCall *call,
                                    const GsmMoCallResult *result);
int gsm_mo_call_invalidate_target(GsmMoCall *call);

/* Cross a teardown boundary only after the exact queued network block was
 * physically delivered.  source_sequence is the immutable queue token from
 * the corresponding prepare result; stale, replayed, or wrong-kind tokens
 * are rejected without changing state. */
int gsm_mo_call_admit_physical_delivery(GsmMoCall *call,
                                        GsmMoCallDelivery delivery,
                                        unsigned source_sequence);
int gsm_mo_call_admit_release_delivery(GsmMoCall *call,
                                       unsigned source_sequence);
int gsm_mo_call_admit_channel_release_delivery(GsmMoCall *call,
                                               unsigned source_sequence);
/* Network-side guard-time release from WCRD.  CHANNEL RELEASE is a UI
 * frame with no L2 acknowledgement in reality: a real network
 * deactivates on guard-timer after airing it, never on an ack.  The
 * scheduler calls this only after the CH-REL DL aired and the guard
 * elapsed with no contrary uplink evidence; it crosses WCRD->RELEASED
 * without requiring self-consume delivery.  Fail-closed elsewhere.
 * Like the alerting dwell, the timer lives outside this deterministic
 * protocol module. */
int gsm_mo_call_admit_channel_release_guard(GsmMoCall *call);
/* Quiet-guard release from WAIT_DISC.  After a channel release the peer
 * may drop the link without the final LAPDm DISC/UA exchange; if the
 * uplink has been silent for the guard period the release is complete.
 * Any contrary uplink evidence restarts the guard, so a live UA exchange
 * always wins. Fail-closed elsewhere. Like WCRD, the timer lives outside
 * this deterministic protocol module. */
int gsm_mo_call_admit_disc_quiet_guard(GsmMoCall *call);
/* Quiet-guard release from WAIT_UA_DELIVERY.  The UA answer has no L2
 * confirmation in reality, and the post-voice downlink observation may
 * never report its airing; after the UA airs and the uplink stays quiet
 * for the guard period the release is complete.  A DISC repost commits
 * (re-airs the UA with a fresh token) and restarts the guard, so a live
 * handset always wins. Fail-closed elsewhere. */
int gsm_mo_call_admit_ua_guard(GsmMoCall *call);
/* The owning BTS has exhausted a release admission/transmission/quiet
 * timer. Retire that local connection; no received/delivered frame or new
 * source sequence is invented. Fail closed outside the release tail. */
int gsm_mo_call_admit_release_timeout(GsmMoCall *call);
int gsm_mo_call_admit_ua_delivery(GsmMoCall *call,
                                  unsigned source_sequence);

const char *gsm_mo_call_reason_name(GsmMoCallReason reason);
const char *gsm_mo_call_state_name(GsmMoCallState state);

/* Link acknowledgement with no CC transition. The adapter must preserve
 * its bearer and commit the result only after matching physical delivery. */
int gsm_mo_call_result_is_link_ack(const GsmMoCall *call,
                                  const GsmMoCallResult *result);

/* Network timeout prepare/commit never consumes a mobile receive slot.
 * Commit revalidates the exact prepared action after transport admission. */
int gsm_mo_call_prepare_timeout(const GsmMoCall *call, GsmCallTimeout timeout,
                            GsmMoCallResult *result);
int gsm_mo_call_commit_timeout(GsmMoCall *call, GsmCallTimeout timeout,
                           const GsmMoCallResult *result);
/* Bounded local radio deactivation if the network cannot transmit its
 * timeout action. Distinct from a physical or handset acknowledgement. */
int gsm_mo_call_admit_cc_radio_timeout(GsmMoCall *call);

#endif
