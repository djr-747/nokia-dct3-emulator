#ifndef MAD2_GSM_MO_SMS_ADAPTER_H
#define MAD2_GSM_MO_SMS_ADAPTER_H

#include <stdint.h>

#include "mad2/cobba.h"
#include "gsm/l3/gsm_mo_sms.h"
#include "harness/d2m_observe.h"

/* Physical, event-fed network side of a mobile-originated SMS.  The adapter
 * observes the immutable P1 stream and never manufactures a handset event;
 * in particular arm() only establishes the consumer baseline. */
enum gsm_mo_sms_adapter_state {
    GSM_MO_SMS_ADAPTER_WAIT_RACH = 0,
    GSM_MO_SMS_ADAPTER_WAIT_AGCH,
    GSM_MO_SMS_ADAPTER_WAIT_ASSIGNMENT,
    GSM_MO_SMS_ADAPTER_WAIT_SAPI0_SABM,
    GSM_MO_SMS_ADAPTER_WAIT_SAPI0_UA,
    GSM_MO_SMS_ADAPTER_WAIT_CIPHER_DELIVERY,
    GSM_MO_SMS_ADAPTER_WAIT_CIPHER_COMPLETE,
    GSM_MO_SMS_ADAPTER_WAIT_RR_DELIVERY,
    GSM_MO_SMS_ADAPTER_WAIT_SAPI3_SABM,
    GSM_MO_SMS_ADAPTER_ESTABLISHED,
    GSM_MO_SMS_ADAPTER_TX_READY,
    GSM_MO_SMS_ADAPTER_WAIT_TX_DELIVERY,
    GSM_MO_SMS_ADAPTER_WAIT_UL,
    GSM_MO_SMS_ADAPTER_RELEASE_TX_READY,
    GSM_MO_SMS_ADAPTER_WAIT_RELEASE_DELIVERY,
    GSM_MO_SMS_ADAPTER_WAIT_RELEASE_ACK,
    GSM_MO_SMS_ADAPTER_WAIT_DISC,
    GSM_MO_SMS_ADAPTER_DISC_UA_TX_READY,
    GSM_MO_SMS_ADAPTER_WAIT_DISC_UA_DELIVERY,
    GSM_MO_SMS_ADAPTER_COMPLETE,
    GSM_MO_SMS_ADAPTER_FAILED,
    GSM_MO_SMS_ADAPTER_ABORT_ACK_TX_READY,
    GSM_MO_SMS_ADAPTER_WAIT_ABORT_ACK_DELIVERY
};

enum gsm_mo_sms_adapter_pending_kind {
    GSM_MO_SMS_ADAPTER_PENDING_NONE = 0,
    GSM_MO_SMS_ADAPTER_PENDING_CIPHER,
    GSM_MO_SMS_ADAPTER_PENDING_RR,
    GSM_MO_SMS_ADAPTER_PENDING_SAPI3_UA,
    GSM_MO_SMS_ADAPTER_PENDING_SMS,
    GSM_MO_SMS_ADAPTER_PENDING_RELEASE,
    GSM_MO_SMS_ADAPTER_PENDING_DISC_UA,
    GSM_MO_SMS_ADAPTER_PENDING_ABORT_ACK
};

/* Lower numeric value supersedes a narrower in-flight release. */
enum gsm_mo_sms_adapter_cancel_kind {
    GSM_MO_SMS_CANCEL_NONE = 0,
    GSM_MO_SMS_CANCEL_SAPI0_DISC,
    GSM_MO_SMS_CANCEL_SAPI3_DISC,
    GSM_MO_SMS_CANCEL_CP_ERROR,
    GSM_MO_SMS_CANCEL_TIMER
};

typedef struct GsmMoSmsAdapterPending {
    uint8_t pending;
    uint8_t kind;
    uint8_t provenance;
    uint8_t reserved;
    uint64_t source_seq;
    uint32_t block_fn;
    unsigned delivered_floor;
    unsigned missed_floor, invalidated_floor;
    uint8_t l2[GSM_UA_L2_BYTES];
    GsmMoSmsTx pure_tx;
    uint8_t pure_tx_valid;
} GsmMoSmsAdapterPending;

typedef struct GsmMoSmsAdapter {
    GsmMoSms sms;
    /* Owned RF/BTS runtime (refactor Phase 6 flip): set once by the
     * harness/machine owner after declaration; preserved across init.
     * All ledger/queue observations route through this instance. */
    CobbaRfState *rf;
    enum gsm_mo_sms_adapter_state state;
    GsmMoSmsAdapterPending pending;
    uint8_t armed;
    uint8_t rach_seen, agch_seen, assigned;
    uint8_t sapi0_sabm_seen, contention_ua_seen, native_ua_seen;
    uint8_t cipher_complete_seen, sapi0_rr_delivered;
    uint8_t sapi3_sabm_seen, link_established;
    uint8_t protocol_complete, physical_complete;
    /* A physical route can end without an RP result. Never promote this to
     * protocol_complete, even if the service later confirms acceptance. */
    uint8_t cancelled, cancel_kind, cancel_generation, cancel_rr_control;
    uint64_t transaction_deadline_cycle, rp_deadline_cycle;
    uint64_t release_deadline_cycle;
    uint64_t cancel_admission_deadline_cycle;

    uint32_t assignment_generation, config_epoch, native_config_epoch;
    uint16_t arfcn;
    uint8_t bsic, channel_type, tn, subslot, tsc;
    uint8_t assignment_valid, config_valid, native_config_valid;
    uint8_t arfcn_valid, bsic_valid, channel_type_valid;
    uint8_t tn_valid, subslot_valid, tsc_valid;

    uint64_t last_sequence, native_last_sequence;
    uint64_t native_pending_sequence;
    NativeD2mReport native_pending_report;
    uint8_t native_pending;
    /* Queue-admission token, split from the retained evidence above (W1):
     * set when native_ua_join exactly matches, consumed when queue_cipher
     * admits the cipher to the physical queue. Admission itself stays
     * protocol-only (state + contention_ua_seen); the token is the proof
     * that an exact native UA backed this cipher, reserved for exact-match
     * verdict consumers (W2). native_pending + report stay retained as
     * re-verifiable join evidence instead of being consumed here. */
    uint8_t cipher_token;

    /* arm() normally advances the P1 UA cursor past the current ledger
     * sequence.  A SABM can already have queued that sequence while the
     * consumer is being armed, though.  Retain only that still-undelivered
     * candidate until the matching SABM is observed; this is host-side
     * cursor bookkeeping and carries no protocol verdict. */
    uint8_t arm_ua_restore_valid;
    uint64_t arm_ua_restore_cursor, arm_ua_restore_sequence;
    uint64_t arm_ua_restore_source_seq;
    uint32_t arm_ua_restore_uplink_block_fn;
    uint32_t arm_ua_restore_block_fn, arm_ua_restore_delivery_fn;
    uint32_t arm_ua_restore_assignment_generation;
    uint32_t arm_ua_restore_config_epoch;
    uint32_t arm_ua_restore_native_config_epoch;
    uint16_t arm_ua_restore_arfcn;
    uint8_t arm_ua_restore_bsic, arm_ua_restore_tn;
    uint8_t arm_ua_restore_subslot, arm_ua_restore_tsc;

    uint32_t sabm_block_fn, contention_ua_block_fn, contention_ua_delivery_fn;
    uint32_t cipher_block_fn, rr_block_fn, sapi3_sabm_block_fn, sapi3_ua_block_fn;
    uint32_t cipher_complete_anchor_fn;
    uint8_t cipher_rr_ready;
    uint32_t expected_ul_fn;
    uint8_t expected_ul_valid;
    uint64_t ul_floor_sequence;
    /* TX-misalignment tripwire: right shape, wrong frame. First
     * expectation/observation pair plus total count; surfaced on the
     * fail path so the next stall names its offset outright. */
    uint32_t ul_fn_mismatch_expected, ul_fn_mismatch_observed;
    uint64_t ul_fn_mismatch_seq;
    unsigned ul_fn_mismatch_count;
    uint32_t tx_anchor_fn;
    uint8_t tx_anchor_after;
    uint8_t tx_ready;
    uint8_t tx_live_anchor; /* Re-evaluate a deferred service reply until admitted. */
    uint64_t next_tx_source_sequence;
    uint64_t last_tx_source_sequence;
    uint8_t last_tx_provenance;

    uint8_t sapi0_tx_ns, sapi0_rx_nr;
    uint32_t release_block_fn, release_ack_block_fn, disc_block_fn;
    uint8_t release_ack_seen, disc_seen;
    uint8_t contention_ua_l2[GSM_UA_L2_BYTES];
    uint8_t sapi0_sabm_l2[GSM_UA_L2_BYTES];
    uint8_t release_l2[GSM_UA_L2_BYTES];
    uint8_t disc_ua_l2[GSM_UA_L2_BYTES];
} GsmMoSmsAdapter;

int gsm_mo_sms_adapter_init(GsmMoSmsAdapter *adapter);
/* Pure framing/CM-SERVICE/identity validation for BTS access arbitration. */
int gsm_mo_sms_adapter_service_sabm_valid(const uint8_t *l2);
int gsm_mo_sms_adapter_init_config(GsmMoSmsAdapter *adapter,
                                   const GsmMoSmsConfig *config);
int gsm_mo_sms_adapter_hold_result(GsmMoSmsAdapter *adapter);
/* Owner-side service result; anchor the delayed RP reply on the live BTS
 * clock, since the original handset uplink may now be far in the past. */
int gsm_mo_sms_adapter_resolve_result(GsmMoSmsAdapter *adapter,
    enum gsm_mo_sms_outcome outcome, uint8_t cause, uint32_t air_fn);
int gsm_mo_sms_adapter_arm(GsmMoSmsAdapter *adapter);
int gsm_mo_sms_adapter_poll(GsmMoSmsAdapter *adapter);
int gsm_mo_sms_adapter_service_event(GsmMoSmsAdapter *adapter,
                                     const CobbaRfP1Event *event);
int gsm_mo_sms_adapter_service_native(GsmMoSmsAdapter *adapter,
                                      const NativeD2mReport *report);
int gsm_mo_sms_adapter_service_from_native(GsmMoSmsAdapter *adapter,
                                           const NativeD2mReport *report);
const char *gsm_mo_sms_adapter_state_name(
    enum gsm_mo_sms_adapter_state state);
int gsm_mo_sms_adapter_established(const GsmMoSmsAdapter *adapter);
int gsm_mo_sms_adapter_protocol_complete(const GsmMoSmsAdapter *adapter);
int gsm_mo_sms_adapter_physical_complete(const GsmMoSmsAdapter *adapter);

#endif
