/* Deterministic native mobile-originated SMS transaction over LAPDm SAPI 3. */
#ifndef MAD2_GSM_MO_SMS_H
#define MAD2_GSM_MO_SMS_H

#include <stddef.h>
#include <stdint.h>

#include "gsm/l3/gsm_sms.h"

#define GSM_MO_SMS_L2_BYTES 23u
#define GSM_MO_SMS_MAX_CP_BYTES GSM_SMS_LAPDM_REASSEMBLY_MAX

enum gsm_mo_sms_state {
    GSM_MO_SMS_WAIT_SABM = 0,
    GSM_MO_SMS_SEND_UA,
    GSM_MO_SMS_WAIT_I,
    GSM_MO_SMS_SEND_RR,
    GSM_MO_SMS_SEND_CP_ACK,
    GSM_MO_SMS_WAIT_CP_ACK_RR,
    GSM_MO_SMS_SEND_RP_ACK,
    GSM_MO_SMS_WAIT_RP_ACK_RR,
    GSM_MO_SMS_WAIT_FINAL_CP_ACK,
    GSM_MO_SMS_SEND_FINAL_RR,
    GSM_MO_SMS_COMPLETE,
    GSM_MO_SMS_FAILED
};

enum gsm_mo_sms_frame_kind {
    GSM_MO_SMS_FRAME_NONE = 0,
    GSM_MO_SMS_FRAME_SABM,
    GSM_MO_SMS_FRAME_UA,
    GSM_MO_SMS_FRAME_I,
    GSM_MO_SMS_FRAME_RR
};

enum gsm_mo_sms_outcome {
    GSM_MO_SMS_OUTCOME_SUCCESS = 0,
    GSM_MO_SMS_OUTCOME_RP_ERROR = 1
};

enum gsm_mo_sms_payload_kind {
    GSM_MO_SMS_SUBMIT = 0,
    GSM_MO_SMS_MEMORY_AVAILABLE
};

typedef struct GsmMoSmsConfig {
    enum gsm_mo_sms_outcome outcome;
    /* Seven-bit GSM RP-Cause (bit 8 is spare zero), only for RP-ERROR. */
    uint8_t rp_error_cause;
} GsmMoSmsConfig;

typedef struct GsmMoSms {
    enum gsm_mo_sms_state state;
    uint32_t generation;
    uint8_t tx_ns;
    uint8_t rx_next;
    uint8_t cp_ti;
    uint8_t rp_mr;
    enum gsm_mo_sms_outcome outcome;
    uint8_t rp_error_cause;
    uint8_t payload_valid;
    uint8_t payload_kind; /* enum gsm_mo_sms_payload_kind, fits existing padding. */
    /* External SMSC decision: CP/LAPDm acknowledgements remain runnable,
     * while RP-ACK/RP-ERROR waits for a durable service result. */
    uint8_t result_pending;
    uint8_t rr_final; /* A received I-command's P bit requires F in its RR. */
    size_t cp_len;
    uint8_t cp[GSM_MO_SMS_MAX_CP_BYTES];
    GsmSmsLapdmReassembler reassembler;
    GsmSmsRpData rp;
    GsmSmsSubmit submit;
} GsmMoSms;

typedef struct GsmMoSmsTx {
    uint32_t generation;
    enum gsm_mo_sms_state state;
    enum gsm_mo_sms_frame_kind kind;
    uint8_t frame[GSM_MO_SMS_L2_BYTES];
} GsmMoSmsTx;

typedef struct GsmMoSmsRx {
    uint32_t generation;
    enum gsm_mo_sms_state state;
    enum gsm_mo_sms_frame_kind kind;
    uint8_t address;
    uint8_t ns;
    uint8_t nr;
    uint8_t more;
    uint8_t info_len;
    uint8_t info[GSM_SMS_LAPDM_PAYLOAD_MAX];
    uint8_t frame[GSM_MO_SMS_L2_BYTES];
} GsmMoSmsRx;

int gsm_mo_sms_init(GsmMoSms *sms);
int gsm_mo_sms_init_config(GsmMoSms *sms, const GsmMoSmsConfig *config);
/* Select before any air input. The coordinator correlates the eventual
 * result with its durable operation ID before calling resolve_result. */
int gsm_mo_sms_hold_result(GsmMoSms *sms);
/* Apply only at the RP reply boundary; earlier results must be retained by
 * the owner. Rejects a second decision and does not invalidate queued CP TX. */
int gsm_mo_sms_resolve_result(GsmMoSms *sms,
                             enum gsm_mo_sms_outcome outcome, uint8_t cause);
const char *gsm_mo_sms_state_name(enum gsm_mo_sms_state state);
int gsm_mo_sms_done(const GsmMoSms *sms);
int gsm_mo_sms_success(const GsmMoSms *sms);
enum gsm_mo_sms_outcome gsm_mo_sms_get_outcome(const GsmMoSms *sms);
int gsm_mo_sms_prepare_tx(const GsmMoSms *sms, GsmMoSmsTx *tx);
int gsm_mo_sms_commit_tx(GsmMoSms *sms, const GsmMoSmsTx *tx);
int gsm_mo_sms_prepare_rx(const GsmMoSms *sms,
                          const uint8_t frame[GSM_MO_SMS_L2_BYTES],
                          GsmMoSmsRx *rx);
int gsm_mo_sms_commit_rx(GsmMoSms *sms, const GsmMoSmsRx *rx);

#endif
