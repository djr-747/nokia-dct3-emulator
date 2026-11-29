#ifndef MAD2_GSM_MT_SMS_ADAPTER_H
#define MAD2_GSM_MT_SMS_ADAPTER_H

#include <stdint.h>

#include "mad2/cobba.h"
#include "gsm/l3/gsm_mt_sms.h"
#include "harness/d2m_observe.h"

/* Event-fed MT-SMS radio/link prelude.  This object is deliberately an
 * observer of the P1 stream: callers drain the single-consumer stream and
 * pass each immutable event to service_event(). */
enum gsm_mt_sms_adapter_state {
    GSM_MT_SMS_ADAPTER_WAIT_PAGE = 0,
    GSM_MT_SMS_ADAPTER_WAIT_RACH,
    GSM_MT_SMS_ADAPTER_WAIT_AGCH,
    GSM_MT_SMS_ADAPTER_WAIT_ASSIGNMENT,
    GSM_MT_SMS_ADAPTER_WAIT_PAGING_RESPONSE,
    GSM_MT_SMS_ADAPTER_WAIT_UA,
    GSM_MT_SMS_ADAPTER_WAIT_CIPHER_DELIVERY,
    GSM_MT_SMS_ADAPTER_WAIT_CIPHER_COMPLETE,
    GSM_MT_SMS_ADAPTER_WAIT_RR_DELIVERY,
    GSM_MT_SMS_ADAPTER_WAIT_SAPI3_SABM_DELIVERY,
    GSM_MT_SMS_ADAPTER_WAIT_SAPI3_UA,
    GSM_MT_SMS_ADAPTER_ESTABLISHED,
    GSM_MT_SMS_ADAPTER_SMS_TX_READY,
    GSM_MT_SMS_ADAPTER_SMS_WAIT_I_DELIVERY,
    GSM_MT_SMS_ADAPTER_SMS_WAIT_I_ACK,
    GSM_MT_SMS_ADAPTER_SMS_WAIT_CP_ACK,
    GSM_MT_SMS_ADAPTER_SMS_WAIT_RP_ACK,
    GSM_MT_SMS_ADAPTER_SMS_WAIT_RR_DELIVERY,
    GSM_MT_SMS_ADAPTER_SMS_WAIT_CP_ACK_DELIVERY,
    GSM_MT_SMS_ADAPTER_SMS_WAIT_FINAL_RR,
    /* The CP/RP exchange is not the physical transaction boundary.  SMS
     * completion queues the SAPI-0 RR Channel Release and owns the following
     * handset RR/DISC + BTS UA handshake. */
    GSM_MT_SMS_ADAPTER_SMS_RELEASE_TX_READY,
    GSM_MT_SMS_ADAPTER_SMS_WAIT_RELEASE_DELIVERY,
    GSM_MT_SMS_ADAPTER_SMS_WAIT_RELEASE_ACK,
    GSM_MT_SMS_ADAPTER_SMS_WAIT_DISC,
    GSM_MT_SMS_ADAPTER_SMS_DISC_UA_TX_READY,
    GSM_MT_SMS_ADAPTER_SMS_WAIT_DISC_UA_DELIVERY,
    GSM_MT_SMS_ADAPTER_SMS_COMPLETE,
    GSM_MT_SMS_ADAPTER_FAILED,
    GSM_MT_SMS_ADAPTER_ABORT_ACK_TX_READY,
    GSM_MT_SMS_ADAPTER_WAIT_ABORT_ACK_DELIVERY
};

enum gsm_mt_sms_adapter_pending_kind {
    GSM_MT_SMS_ADAPTER_PENDING_NONE = 0,
    GSM_MT_SMS_ADAPTER_PENDING_CIPHER,
    GSM_MT_SMS_ADAPTER_PENDING_RR,
    GSM_MT_SMS_ADAPTER_PENDING_SAPI3_SABM,
    /* SAPI3 SABM T200 retransmission: same air bytes, no L3 re-commit. */
    GSM_MT_SMS_ADAPTER_PENDING_SAPI3_SABM_RETRY,
    GSM_MT_SMS_ADAPTER_PENDING_SMS_I,
    /* Unacked SAPI3 I-frame T200 re-air with P=1, no L3 re-commit. */
    GSM_MT_SMS_ADAPTER_PENDING_SMS_I_RETRY,
    GSM_MT_SMS_ADAPTER_PENDING_SMS_RR,
    GSM_MT_SMS_ADAPTER_PENDING_SMS_CP_ACK,
    GSM_MT_SMS_ADAPTER_PENDING_RELEASE,
    GSM_MT_SMS_ADAPTER_PENDING_DISC_UA,
    GSM_MT_SMS_ADAPTER_PENDING_ABORT_ACK
};

typedef struct GsmMtSmsAdapterPending {
    uint8_t pending;
    uint8_t kind;
    uint64_t source_seq;
    uint32_t block_fn;
    unsigned delivered_floor;
    unsigned invalidated_floor, missed_floor;
    uint8_t provenance;
    uint8_t cancel_generation;
    uint8_t l2[GSM_UA_L2_BYTES];
} GsmMtSmsAdapterPending;

/* Host composition supplies monotonic time; expiry never reads handset RAM.
 * Return 0 when a valid time cannot be obtained (fails closed). */
typedef int (*GsmMtSmsReadMonotonic)(void *, uint64_t *);
enum gsm_mt_sms_abort_reason {
    GSM_MT_SMS_ABORT_NONE = 0,
    GSM_MT_SMS_ABORT_EXPIRED,
    GSM_MT_SMS_ABORT_TIMEOUT,
    GSM_MT_SMS_ABORT_RETIRED,
    GSM_MT_SMS_ABORT_HANDSET,
    GSM_MT_SMS_ABORT_MO_ACCESS
};
enum gsm_mt_sms_cancel_kind {
    GSM_MT_SMS_CANCEL_NONE=0,
    GSM_MT_SMS_CANCEL_SAPI0_DISC,
    GSM_MT_SMS_CANCEL_SAPI3_DISC,
    GSM_MT_SMS_CANCEL_CP_ERROR
};

typedef struct GsmMtSmsAdapter {
    GsmMtSms sms;
    /* Owned RF/BTS runtime (refactor Phase 6 flip): set once by the
     * harness/machine owner after declaration; preserved across init.
     * All ledger/queue observations route through this instance. */
    CobbaRfState *rf;
    enum gsm_mt_sms_adapter_state state;
    GsmMtSmsAdapterPending pending;
    uint8_t started;
    uint8_t aborting, abort_reason, payload_started;
    uint8_t cancel_kind, cancel_generation, cancel_acked_generation, cancel_rr_control;
    GsmMtSmsReadMonotonic read_monotonic;
    void *clock_ctx;
    uint64_t deadline_mono_ms, transaction_deadline_cycle;
    uint64_t abort_deadline_cycle, access_deadline_cycle;
    uint64_t page_sequence;
    uint32_t page_epoch, page_emitted_floor;
    /* Retained arm identity. A real BTS re-pages every paging cycle until
     * RACH; the adapter re-arms this subscriber after each unanswered page
     * delivery while still waiting for RACH. Empty until arm succeeds. */
    char page_imsi[16];
    uint8_t page_seen, rach_seen, agch_seen, assigned;
    uint8_t paging_response_seen;
    uint8_t contention_ua_delivered, contention_native_seen;
    uint8_t cipher_complete_seen, rr_delivered, sapi3_sabm_delivered;
    /* Network policy: unciphered SMS by default; a configured ciphering
     * exchange still waits for the handset's CIPHER COMPLETE. */
    uint8_t no_cipher;
    uint8_t cipher_complete_pending;
    uint8_t cipher_complete_final;
    uint32_t cipher_complete_anchor_fn;
    uint64_t cipher_complete_source_seq;
    uint8_t sapi3_tx_pending;
    GsmMtSmsTx sapi3_tx;
    /* T200-style SAPI3 SABM retransmission count (N200 cap) and latest
     * air frame for the 200-frame silence gate. */
    unsigned sapi3_sabm_retries;
    uint32_t sapi3_sabm_air_fn;
    /* Host-step anchor for the step-counted retry drive (WCRD pattern):
     * P1 events stop when the uplink goes quiet, so the scheduler re-asks
     * on steps, not frames. */
    uint64_t sapi3_retry_last_step;
    uint8_t sms_tx_pending;
    GsmMtSmsTx sms_tx;
    uint64_t last_sequence, native_last_sequence;
    uint64_t native_pending_sequence;
    NativeD2mReport native_pending_report;
    uint8_t native_pending;
    uint64_t paging_response_source_seq;
    uint32_t paging_response_block_fn;
    uint32_t contention_ua_block_fn;
    uint32_t contention_ua_delivery_fn;
    uint32_t cipher_block_fn;
    uint32_t rr_block_fn;
    uint32_t sapi3_sabm_block_fn;
    uint32_t sapi3_ua_ul_block_fn;
    uint64_t sapi3_sabm_delivery_sequence;
    uint32_t assignment_generation, config_epoch, native_config_epoch;
    uint16_t arfcn;
    uint8_t bsic, channel_type, tn, subslot, tsc;
    uint8_t assignment_valid, config_valid, native_config_valid;
    uint8_t arfcn_valid, bsic_valid, channel_type_valid;
    uint8_t tn_valid, subslot_valid, tsc_valid;
    uint64_t next_tx_source_sequence, last_tx_source_sequence;
    uint8_t last_tx_provenance;
    uint32_t sms_anchor_fn, sms_expected_ul_fn;
    uint8_t sms_anchor_after, sms_expected_ul_valid;
    uint64_t sms_ul_floor_event_seq;
    /* Last accepted handset UL block: the phone answers on its own
     * 51-grid (last UL + 51k), not only on the DL+17 expectation. */
    uint32_t sms_last_ul_fn;
    /* Unacked-I T200 re-air deadline on the monotonic BTS air clock. */
    uint32_t sms_i_air_fn;
    unsigned sms_i_retries;
    uint64_t sms_i_retry_qs;
    uint64_t sms_i_retry_last_step;
    /* T3109 deadline on the monotonic 13 MHz BTS clock. */
    uint64_t release_deadline_cycle;
    /* SAPI-0 LAPDm sequence at the release seam.  These are the next
     * network N(S)/handset N(R) values, retained from the physical SAPI-0
     * exchange rather than inferred from SAPI-3 SMS state. */
    uint8_t sapi0_tx_ns, sapi0_rx_nr;
    uint32_t release_block_fn, release_ack_ul_block_fn;
    uint32_t disc_ul_block_fn, disc_ua_block_fn;
    uint8_t release_ack_seen, disc_seen;
    /* TX-misalignment tripwire: right shape, wrong frame. First
     * expectation/observation pair plus total count; surfaced on the
     * fail path so the next stall names its offset outright. */
    uint32_t ul_fn_mismatch_expected, ul_fn_mismatch_observed;
    uint64_t ul_fn_mismatch_seq;
    unsigned ul_fn_mismatch_count;
    uint8_t link_established, transaction_complete;
    /* A page delivered while an older dedicated assignment is retiring may
     * be retried once after the same observed idle RF boundary used by the
     * MT call adapter.  These are coordinator-owned admission facts; the
     * SMS payload and event/native cursors remain untouched by a retry. */
    uint8_t page_retry_armed, page_retry_count;
    uint32_t page_retry_assignment_generation_floor;
    uint32_t page_retry_native_generation_floor;
    uint8_t paging_response_l2[GSM_UA_L2_BYTES];
    uint8_t contention_ua_l2[GSM_UA_L2_BYTES];
    uint8_t rr_l2[GSM_UA_L2_BYTES];
    uint8_t sapi3_sabm_l2[GSM_UA_L2_BYTES];
    uint8_t release_l2[GSM_UA_L2_BYTES];
    uint8_t disc_ua_l2[GSM_UA_L2_BYTES];
} GsmMtSmsAdapter;

/* `cfg` is consumed and encoded by gsm_mt_sms_init; no caller-owned address
 * or user-data storage is retained by the adapter. */
int gsm_mt_sms_adapter_init(GsmMtSmsAdapter *adapter,
                            const GsmMtSmsConfig *cfg);
int gsm_mt_sms_adapter_init_tpdu(GsmMtSmsAdapter *adapter,
    const GsmMtSmsConfig *cfg, const uint8_t *tpdu, size_t tpdu_len);
/* Bind after construction and before arm. The Internet delivery budget is
 * checked at admission and immediately before first payload queue admission. */
int gsm_mt_sms_adapter_set_deadline(GsmMtSmsAdapter *, uint64_t deadline_ms,
    GsmMtSmsReadMonotonic, void *ctx);
int gsm_mt_sms_adapter_arm(GsmMtSmsAdapter *adapter, const char *imsi);
/* The caller proved a causal MO CM-SERVICE on the current BTS assignment.
 * Yield only an unanswered page with no own signalling frame admitted. An
 * in-flight page must drain first. Never clear the shared MO radio bearer. */
int gsm_mt_sms_adapter_yield_unanswered(GsmMtSmsAdapter *adapter);
/* Requeue one fresh page from the pre-RACH state after a caller-proven RF
 * teardown.  This baselines observation only; it never drains or replays P1
 * or native events. */
int gsm_mt_sms_adapter_retry_page(GsmMtSmsAdapter *adapter,
                                  const char *imsi);
int gsm_mt_sms_adapter_poll(GsmMtSmsAdapter *adapter);
/* Select unciphered operation (default) or an explicit CMC exchange. */
void gsm_mt_sms_adapter_set_no_cipher(GsmMtSmsAdapter *adapter, int on);
/* Host-stepped unacked-I T200 re-air (WCRD pattern): the scheduler calls
 * this every step with its own counter. Anchors on first call, re-airs
 * the stored I-frame on the step gap, caps at 5. Returns 1 when a retry
 * queued. */
int gsm_mt_sms_adapter_retry_sms_i(GsmMtSmsAdapter *a, uint64_t steps);
/* Host-stepped SAPI3 SABM retry drive (WCRD pattern); the scheduler calls
 * this every step with its own counter. Anchors on first call, re-airs on
 * the step gap, caps at 5. Returns 1 when a retry queued. */
int gsm_mt_sms_adapter_retry_sapi3(GsmMtSmsAdapter *a, uint64_t steps);
int gsm_mt_sms_adapter_service_event(GsmMtSmsAdapter *adapter,
                                     const CobbaRfP1Event *event);
int gsm_mt_sms_adapter_service_native(GsmMtSmsAdapter *adapter,
                                      const NativeD2mReport *report);
int gsm_mt_sms_adapter_service_from_native(GsmMtSmsAdapter *adapter,
                                           const NativeD2mReport *report);
const char *gsm_mt_sms_adapter_state_name(
    enum gsm_mt_sms_adapter_state state);
int gsm_mt_sms_adapter_established(const GsmMtSmsAdapter *adapter);
int gsm_mt_sms_adapter_complete(const GsmMtSmsAdapter *adapter);

#endif
