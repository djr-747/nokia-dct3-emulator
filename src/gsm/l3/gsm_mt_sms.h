/* Deterministic native mobile-terminated SMS transaction over LAPDm SAPI 3. */
#ifndef MAD2_GSM_MT_SMS_H
#define MAD2_GSM_MT_SMS_H

#include <stddef.h>
#include <stdint.h>

#include "gsm/l3/gsm_sms.h"

#define GSM_MT_SMS_L2_BYTES 23u
#define GSM_MT_SMS_MAX_CP_BYTES (4u + GSM_SMS_MAX_RPDU_BYTES)

typedef struct GsmMtSmsAddress {
    const char *digits;              /* optional numeric form, '+' accepted */
    uint8_t toa;                     /* 0 means infer 0x91 for '+' else 0x81 */
    const uint8_t *raw;              /* optional [TOA, semi-octets...] form */
    uint8_t raw_len;
} GsmMtSmsAddress;

typedef struct GsmMtSmsConfig {
    GsmMtSmsAddress originator;
    GsmMtSmsAddress smsc;
    /* Network-originated CP transaction identifier, 0..6.  The handset's
     * response is required to carry the opposite TI flag (`cp_ti ^ 8`). */
    uint8_t cp_ti;
    /* Normative CP-User-Data IEI (0x01) envelope selector.  The physical
     * NSE-1 peer uses the compact form; non-zero is a controlled standards A/B. */
    uint8_t cp_data_normative_iei;
    uint8_t rp_mr;
    uint8_t scts[7];
    const uint8_t *septets;
    size_t septet_count;
} GsmMtSmsConfig;

enum gsm_mt_sms_state {
    GSM_MT_SMS_IDLE = 0,
    GSM_MT_SMS_WAIT_UA,
    GSM_MT_SMS_SEND_I,
    GSM_MT_SMS_WAIT_I_ACK,
    GSM_MT_SMS_WAIT_CP_ACK,
    GSM_MT_SMS_WAIT_RP_ACK,
    GSM_MT_SMS_SEND_RR,
    GSM_MT_SMS_SEND_CP_ACK,
    GSM_MT_SMS_WAIT_FINAL_RR,
    GSM_MT_SMS_COMPLETE,
    GSM_MT_SMS_FAILED
};

enum gsm_mt_sms_frame_kind {
    GSM_MT_SMS_FRAME_NONE = 0,
    GSM_MT_SMS_FRAME_SABM,
    GSM_MT_SMS_FRAME_UA,
    GSM_MT_SMS_FRAME_I,
    GSM_MT_SMS_FRAME_RR
};

enum gsm_mt_sms_rr_stage {
    GSM_MT_SMS_RR_STAGE_NONE = 0,
    GSM_MT_SMS_RR_STAGE_CP_ACK = 1,
    GSM_MT_SMS_RR_STAGE_RP_ACK = 2,
    GSM_MT_SMS_RR_STAGE_RP_ERROR = 3,
    GSM_MT_SMS_RR_STAGE_RP_SEGMENT = 4
};

typedef struct GsmMtSms {
    enum gsm_mt_sms_state state;
    uint32_t generation;
    uint8_t tx_ns;
    uint8_t tx_next;
    uint8_t rx_next;
    uint8_t cp_ti;
    uint8_t cp_data_normative_iei;
    uint8_t rr_stage;
    uint8_t rp_mr;
    /* Seven-bit RP cause. rr_stage distinguishes RP-ERROR cause zero from
     * RP-ACK; bit 8 is zero (TS 24.011 Figure 8.8). Fits prior padding. */
    uint8_t rp_error_cause;
    uint8_t rp_diagnostic_present, rp_diagnostic;
    GsmSmsRpUserData rp_user_data;
    /* Bounded CP reassembly for handset RP results. Partial LAPDm segments
     * earn RR acknowledgement but carry no positive/negative RP verdict. */
    size_t rp_rx_len;
    uint8_t rp_rx[GSM_MT_SMS_MAX_CP_BYTES];
    size_t tx_offset;
    size_t cp_len;
    uint8_t cp[GSM_MT_SMS_MAX_CP_BYTES];
} GsmMtSms;

typedef struct GsmMtSmsTx {
    uint32_t generation;
    enum gsm_mt_sms_state state;
    enum gsm_mt_sms_frame_kind kind;
    uint8_t frame[GSM_MT_SMS_L2_BYTES];
} GsmMtSmsTx;

typedef struct GsmMtSmsRx {
    uint32_t generation;
    enum gsm_mt_sms_state state;
    enum gsm_mt_sms_frame_kind kind;
    uint8_t address;
    uint8_t ns;
    uint8_t nr;
    uint8_t more;
    uint8_t info_len;
    uint8_t info[GSM_SMS_LAPDM_PAYLOAD_MAX];
    uint8_t frame[GSM_MT_SMS_L2_BYTES];
} GsmMtSmsRx;

/* Populate the SMS-DELIVER originator from the common numeric/raw address. */
int gsm_mt_sms_deliver_set_originator(GsmSmsDeliver *deliver,
                                      const GsmMtSmsAddress *originator);
int gsm_mt_sms_init(GsmMtSms *sms, const GsmMtSmsConfig *cfg);
/* Raw validated SMS-DELIVER from the SMSC. Only cfg's SMSC address and
 * CP/RP identifiers are used; originator, PID, DCS, SCTS and UDH remain
 * exactly as supplied in the TPDU. No caller-owned storage is retained. */
int gsm_mt_sms_init_tpdu(GsmMtSms *sms, const GsmMtSmsConfig *cfg,
                         const uint8_t *tpdu, size_t tpdu_len);
const char *gsm_mt_sms_state_name(enum gsm_mt_sms_state state);
int gsm_mt_sms_done(const GsmMtSms *sms);
int gsm_mt_sms_handset_acked(const GsmMtSms *sms);
int gsm_mt_sms_handset_error(const GsmMtSms *sms, uint8_t *cause);

/* Prepare is observational.  It never changes the transaction.  Commit
 * accepts only the exact generation/state-bound token produced for the
 * current endpoint, so queue rejection and malformed/stale evidence remain
 * retryable without advancing LAPDm or CP/RP state. */
int gsm_mt_sms_prepare_tx(const GsmMtSms *sms, GsmMtSmsTx *tx);
int gsm_mt_sms_commit_tx(GsmMtSms *sms, const GsmMtSmsTx *tx);
int gsm_mt_sms_prepare_rx(const GsmMtSms *sms,
                          const uint8_t frame[GSM_MT_SMS_L2_BYTES],
                          GsmMtSmsRx *rx);
int gsm_mt_sms_commit_rx(GsmMtSms *sms, const GsmMtSmsRx *rx);

#endif
