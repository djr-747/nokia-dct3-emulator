// GSM SMS protocol codecs (GSM 04.11 / 03.40).
//
// This module deliberately stops at the protocol boundary.  It does not know
// about RF scheduling, LAPDm state, the SIM, or firmware-owned buffers.
// SMS TPDU user data is represented unpacked: GSM-7 as septet values,
// 8-bit and UCS2 as raw octets (`ud_len` counts data units excluding any
// header).  Supported DCS values include 0x00 (GSM-7), 0x04 (8-bit) and 0x08
// (UCS2) and 0xf0–0xf7 (message class); a present user-data header is retained verbatim in `udh`
// (UDHL octet included) and `udh_len` counts its octets (0 when UDHI is
// clear).  Concatenation and other UDH information elements ride through
// opaquely: structure is validated, semantics belong to the handset.
// Packing and unpacking is provided explicitly so callers can choose
// their own alphabet presentation layer.
#ifndef MAD2_GSM_SMS_H
#define MAD2_GSM_SMS_H

#include <stddef.h>
#include <stdint.h>

#define GSM_SMS_MAX_ADDRESS_BYTES 20u
#define GSM_SMS_MAX_SEPTETS       160u
#define GSM_SMS_MAX_TPDU_BYTES    176u
#define GSM_SMS_MAX_UDH_BYTES     140u
#define GSM_SMS_MAX_UD_BYTES      140u
#define GSM_SMS_MAX_RPDU_BYTES    248u
#define GSM_SMS_MAX_RP_ADDRESS_BYTES 11u
#define GSM_SMS_MAX_RP_USER_DATA_BYTES 232u
#define GSM_SMS_LAPDM_PAYLOAD_MAX 20u
#define GSM_SMS_LAPDM_REASSEMBLY_MAX 512u

enum gsm_sms_result {
    GSM_SMS_OK = 0,
    GSM_SMS_INCOMPLETE = 1,
    GSM_SMS_BAD_ARGUMENT = -1,
    GSM_SMS_TRUNCATED = -2,
    GSM_SMS_INVALID = -3,
    GSM_SMS_TOO_LARGE = -4,
    GSM_SMS_UNSUPPORTED = -5,
};

/* GSM 04.11 CP-DATA/CP-ACK.  `ti` is the four-bit transaction identifier;
 * the three-bit value 7 is reserved, so both 7 and 15 are rejected
 * (TS 24.011 section 9.2.2), independently of the direction flag.
 * the codec emits the normal SMS protocol discriminator 0x09.  The legacy
 * entry point emits the compact NSE-1/ROM6 form: PD, MT, RPDU length, RPDU
 * (there is no CP-User-Data IEI octet). */
int gsm_sms_cp_data_encode(uint8_t ti, const uint8_t *rpdu, size_t rpdu_len,
                           uint8_t *out, size_t out_cap, size_t *out_len);
/* Variant used for controlled interop A/B tests.  When `user_data_iei` is
 * non-zero, emit the normative CP-User-Data IEI envelope:
 *   PD/MT, IEI=0x01, length, RPDU.
 * The compact entry point above remains unchanged. */
int gsm_sms_cp_data_encode_ex(uint8_t ti, const uint8_t *rpdu, size_t rpdu_len,
                              uint8_t user_data_iei, uint8_t *out,
                              size_t out_cap, size_t *out_len);
int gsm_sms_cp_data_decode(const uint8_t *in, size_t in_len, uint8_t *ti,
                           uint8_t *rpdu, size_t rpdu_cap, size_t *rpdu_len);
int gsm_sms_cp_data_decode_ex(const uint8_t *in, size_t in_len, uint8_t *ti,
                              uint8_t *rpdu, size_t rpdu_cap, size_t *rpdu_len,
                              uint8_t *user_data_iei);
int gsm_sms_cp_ack_encode(uint8_t ti, uint8_t out[2], size_t *out_len);
int gsm_sms_cp_ack_decode(const uint8_t *in, size_t in_len, uint8_t *ti);

/* GSM 04.11 RP-DATA.  Address lengths count the raw RP address octets
 * following each length octet (including TON/NPI); no address interpretation
 * is performed here.  MTI 0x01 (MT) requires OA 2..11 and an empty DA; MTI
 * 0x00 (MO) requires DA 2..11 and an empty OA.  RP user data is mandatory. */
typedef struct GsmSmsRpData {
    uint8_t mti;
    uint8_t mr;
    uint8_t da_len;
    uint8_t da[GSM_SMS_MAX_RP_ADDRESS_BYTES];
    uint8_t oa_len;
    uint8_t oa[GSM_SMS_MAX_RP_ADDRESS_BYTES];
    uint8_t ud_len;
    uint8_t ud[GSM_SMS_MAX_RP_USER_DATA_BYTES];
} GsmSmsRpData;

int gsm_sms_rp_data_encode(const GsmSmsRpData *rp, uint8_t *out,
                           size_t out_cap, size_t *out_len);
int gsm_sms_rp_data_decode(const uint8_t *in, size_t in_len,
                           GsmSmsRpData *rp);

#define GSM_SMS_RP_RESULT_UD_MAX 232u
/* Optional RP-User Data TLV (TS 24.011 tables 7.7/7.8). Retain the
 * original diagnostic TPDU; presence distinguishes an empty TLV. */
typedef struct GsmSmsRpUserData {
    uint8_t present, len;
    uint8_t data[GSM_SMS_RP_RESULT_UD_MAX];
} GsmSmsRpUserData;

/* GSM 04.11 RP-ACK: MTI 0x02 for MS-to-network, 0x03 for network-to-MS;
 * mandatory RP-MTI/RP-MR followed by optional RP-User Data. */
typedef struct GsmSmsRpAck {
    uint8_t mti;
    uint8_t mr;
    GsmSmsRpUserData user_data;
} GsmSmsRpAck;

int gsm_sms_rp_ack_encode(const GsmSmsRpAck *ack, uint8_t *out,
                          size_t out_cap, size_t *out_len);
int gsm_sms_rp_ack_decode(const uint8_t *in, size_t in_len,
                          GsmSmsRpAck *ack);

/* GSM 04.11 RP-ERROR.  MTI is direction-coded: 0x04 for MS-to-network and
 * 0x05 for network-to-MS. RP-Cause LV contains a seven-bit cause (bit 8
 * zero) and optional diagnostic octet; optional RP-User Data follows. */
typedef struct GsmSmsRpError {
    uint8_t mti;
    uint8_t mr;
    uint8_t cause;
    uint8_t diagnostic_present, diagnostic;
    GsmSmsRpUserData user_data;
} GsmSmsRpError;

int gsm_sms_rp_error_encode(const GsmSmsRpError *error, uint8_t *out,
                            size_t out_cap, size_t *out_len);
int gsm_sms_rp_error_decode(const uint8_t *in, size_t in_len,
                            GsmSmsRpError *error);

/* GSM 03.40 SMS-DELIVER TPDU (SCA is deliberately not part of this codec).
 * OA is retained in its packed semi-octet form.  `ud` holds unpacked
 * user data (septets for GSM-7, raw octets for 8-bit/UCS2) and
 * `ud_len` counts data units excluding any header; `udh` retains a
 * present header verbatim (UDHL octet included).  DCS is restricted to
 * 0x00, 0x04 and 0x08. */
typedef struct GsmSmsDeliver {
    uint8_t first_octet;
    uint8_t oa_digits;
    uint8_t oa_toa;
    uint8_t oa_len;
    uint8_t oa[GSM_SMS_MAX_ADDRESS_BYTES];
    uint8_t pid;
    uint8_t dcs;
    uint8_t scts[7];
    uint8_t ud_len;
    uint8_t ud[GSM_SMS_MAX_SEPTETS];
    uint8_t udh_len;
    uint8_t udh[GSM_SMS_MAX_UDH_BYTES];
} GsmSmsDeliver;

int gsm_sms_deliver_encode(const GsmSmsDeliver *sms, uint8_t *out,
                           size_t out_cap, size_t *out_len);
int gsm_sms_deliver_decode(const uint8_t *in, size_t in_len,
                           GsmSmsDeliver *sms);

/* TS23.040 SMS-STATUS-REPORT. RA refers to the original SMS destination,
 * not the handset receiving this report. Optional data uses the same layout
 * as DELIVER/SUBMIT. Reserved TP-ST values are retained for the handset. */
typedef struct GsmSmsStatusReport {
    uint8_t first_octet, message_ref;
    uint8_t ra_digits, ra_toa, ra_len;
    uint8_t ra[GSM_SMS_MAX_ADDRESS_BYTES];
    uint8_t scts[7], discharge[7], status;
    uint8_t pi_present, has_pid, has_dcs, has_ud;
    uint8_t pid, dcs, ud_len, udh_len;
    uint8_t ud[GSM_SMS_MAX_SEPTETS], udh[GSM_SMS_MAX_UDH_BYTES];
} GsmSmsStatusReport;

int gsm_sms_status_report_encode(const GsmSmsStatusReport *, uint8_t *out,
                                 size_t capacity, size_t *length);
int gsm_sms_status_report_decode(const uint8_t *, size_t length,
                                 GsmSmsStatusReport *);
/* Validate either supported MT TPDU without translating its original bytes. */
int gsm_sms_mt_tpdu_validate(const uint8_t *, size_t length);

/* GSM 03.40 SMS-SUBMIT TPDU (SCA is deliberately not part of this codec).
 * `da` is retained in packed semi-octet form.  `ud` holds unpacked
 * user data (septets for GSM-7, raw octets for 8-bit/UCS2) and
 * `ud_len` counts data units excluding any header; `udh` retains a
 * present header verbatim (UDHL octet included).  MTI=01 with either
 * no validity period (VPF=00) or the one-octet relative validity
 * period (VPF=10); enhanced and absolute validity periods are
 * unsupported. Supports 0x00, 0x04, 0x08 and the 0xf0–0xf7 class group. */
typedef struct GsmSmsSubmit {
    uint8_t first_octet;
    uint8_t message_ref;
    uint8_t da_digits;
    uint8_t da_toa;
    uint8_t da_len;
    uint8_t da[GSM_SMS_MAX_ADDRESS_BYTES];
    uint8_t pid;
    uint8_t dcs;
    uint8_t validity_period;
    uint8_t ud_len;
    uint8_t ud[GSM_SMS_MAX_SEPTETS];
    uint8_t udh_len;
    uint8_t udh[GSM_SMS_MAX_UDH_BYTES];
} GsmSmsSubmit;

/* Format a numeric TP-DA with a leading '+' for international numbers.
 * The output includes a terminator and remains untouched on failure. */
int gsm_sms_submit_destination(const GsmSmsSubmit *sms, char *out, size_t out_cap);
int gsm_sms_submit_encode(const GsmSmsSubmit *sms, uint8_t *out,
                          size_t out_cap, size_t *out_len);
int gsm_sms_submit_decode(const uint8_t *in, size_t in_len,
                          GsmSmsSubmit *sms);

/* Pack/unpack GSM 7-bit septets (TS 03.38 default alphabet values).  These
 * routines intentionally do not translate Unicode or ASCII; values 0..127
 * are protocol values and ESC (0x1b) is preserved as-is. */
int gsm_sms_gsm7_pack(const uint8_t *septets, size_t count, uint8_t *out,
                     size_t out_cap, size_t *out_len);
int gsm_sms_gsm7_unpack(const uint8_t *packed, size_t packed_len,
                        size_t septet_count, uint8_t *septets,
                        size_t septet_cap);

/* Generic LAPDm information-field partitioning.  The helper intentionally
 * does not manufacture address/control octets: callers supply those and set
 * the LAPDm M bit according to `more`. */
int gsm_sms_lapdm_segment(const uint8_t *payload, size_t payload_len,
                          size_t offset, uint8_t out[GSM_SMS_LAPDM_PAYLOAD_MAX],
                          size_t *segment_len, uint8_t *more);

typedef struct GsmSmsLapdmReassembler {
    uint8_t data[GSM_SMS_LAPDM_REASSEMBLY_MAX];
    size_t len;
} GsmSmsLapdmReassembler;

void gsm_sms_lapdm_reassembler_init(GsmSmsLapdmReassembler *r);
/* Append one LAPDm information field.  Returns GSM_SMS_INCOMPLETE while the
 * M bit (`more`) is set.  On the final segment, copies the complete payload to
 * `out`, resets the reassembler, and returns GSM_SMS_OK. */
int gsm_sms_lapdm_reassemble(GsmSmsLapdmReassembler *r, const uint8_t *segment,
                             size_t segment_len, uint8_t more, uint8_t *out,
                             size_t out_cap, size_t *out_len);

#endif
