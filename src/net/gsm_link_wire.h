/* Internet handset link — typed wire schema (client side).
 *
 * This is the contract from in
 * C form: length-prefixed JSON envelopes with strict validation, the
 * fixed 40-byte datagram header, operation/call/media generation rules,
 * and GSM cause mappings.  Pure parsing and building only: no sockets,
 * no threads, no machine state, no crypto (see gsm_link_crypto.h for
 * CSPRNG bytes and the AUTH proof).
 *
 * Validation is fail-closed: overlong records, invalid UTF-8, duplicate
 * keys, excessive nesting, wrong types, unknown message types and
 * unknown capabilities are all rejected before anything acts on them.
 */
#ifndef GSM_LINK_WIRE_H
#define GSM_LINK_WIRE_H

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Framing and structural bounds (wire schema sections 1 and 8). */
#define GSM_LINK_WIRE_MAX_RECORD 4096u
#define GSM_LINK_WIRE_MAX_DEPTH 8u
#define GSM_LINK_WIRE_MAX_STRING 1024u
#define GSM_LINK_WIRE_MAX_DESTINATION 24u
#define GSM_LINK_WIRE_MAX_ID_TEXT 128u
#define GSM_LINK_WIRE_MAX_GENERATION_TEXT 20u
#define GSM_LINK_WIRE_SMS_TPDU_MAX 320u
#define GSM_LINK_WIRE_DATAGRAM_HEADER 40u
#define GSM_LINK_WIRE_DATAGRAM_MAX 73u
#define GSM_LINK_WIRE_FRAME_RATE_MAX 100u
#define GSM_LINK_WIRE_EPOCH_ZERO 0u

/* Message types the client implements (wire schema section 4).
 * SMS_*, WAKE_* and SUSPEND_* shapes parse for controlled rejection but
 * are never advertised and never drive behavior. */
typedef enum GsmLinkWireType {
    GSM_LINK_WIRE_UNKNOWN = 0,
    GSM_LINK_WIRE_HELLO,
    GSM_LINK_WIRE_ENROLL,
    GSM_LINK_WIRE_AUTH,
    GSM_LINK_WIRE_WELCOME,
    GSM_LINK_WIRE_REGISTER,
    GSM_LINK_WIRE_REGISTERED,
    GSM_LINK_WIRE_PRESENCE,
    GSM_LINK_WIRE_CALL_ORIGINATE,
    GSM_LINK_WIRE_CALL_STATUS,
    GSM_LINK_WIRE_CALL_CLEAR,
    GSM_LINK_WIRE_PAGE,
    GSM_LINK_WIRE_PAGE_CANCEL,
    GSM_LINK_WIRE_SMS_SUBMIT,
    GSM_LINK_WIRE_SMS_ACCEPTED,
    GSM_LINK_WIRE_SMS_FETCH,
    GSM_LINK_WIRE_SMS_RESULT,
    GSM_LINK_WIRE_SMS_QUERY,
    GSM_LINK_WIRE_SMS_MEMORY_AVAILABLE,
    GSM_LINK_WIRE_ERROR
} GsmLinkWireType;

/* Bounded wire reason codes. */
typedef enum GsmLinkWireCode {
    GSM_LINK_WIRE_OK = 0,
    GSM_LINK_WIRE_BUSY,
    GSM_LINK_WIRE_UNAVAILABLE,
    GSM_LINK_WIRE_UNSUPPORTED,
    GSM_LINK_WIRE_RATE_LIMITED,
    GSM_LINK_WIRE_STALE_GENERATION,
    GSM_LINK_WIRE_TEMPORARY_FAILURE,
    GSM_LINK_WIRE_UNAUTHORIZED,
    GSM_LINK_WIRE_PROTOCOL_ERROR,
    GSM_LINK_WIRE_NORMAL,
    GSM_LINK_WIRE_NO_ANSWER
} GsmLinkWireCode;

/* Capabilities the client may advertise (voice + media-fr only). */
typedef enum GsmLinkWireCapability {
    GSM_LINK_WIRE_CAP_VOICE = 1u << 0,
    GSM_LINK_WIRE_CAP_MEDIA_FR = 1u << 1,
    GSM_LINK_WIRE_CAP_SMS = 1u << 2,
    GSM_LINK_WIRE_CAP_SLEEP = 1u << 3
} GsmLinkWireCapability;

/* Client-advertised capability set for this work piece.  SMS stays
 * out until genuine handset delivery and durable relay acceptance
 * land; the codec/relay/agent paths exist and are fixture-tested,
 * but nothing advertises or polls for them. */
#define GSM_LINK_WIRE_CLIENT_CAPABILITIES \
    ((unsigned)(GSM_LINK_WIRE_CAP_VOICE | GSM_LINK_WIRE_CAP_MEDIA_FR))

/* Call progress (CALL_STATUS). */
typedef enum GsmLinkWireProgress {
    GSM_LINK_WIRE_PROGRESS_NONE = 0,
    GSM_LINK_WIRE_PROGRESS_RINGING,
    GSM_LINK_WIRE_PROGRESS_CONNECTED
} GsmLinkWireProgress;

/* Clearing origin at the boundary (matches the service notify split). */
typedef enum GsmLinkWireOrigin {
    GSM_LINK_WIRE_ORIGIN_UNKNOWN = 0,
    GSM_LINK_WIRE_ORIGIN_HANDSET = 1,
    GSM_LINK_WIRE_ORIGIN_NETWORK = 2,
    GSM_LINK_WIRE_ORIGIN_TIMEOUT = 4
} GsmLinkWireOrigin;

/* Presence status (PRESENCE heartbeat). */
typedef enum GsmLinkWirePresence {
    GSM_LINK_WIRE_PRESENCE_UNKNOWN = 0,
    GSM_LINK_WIRE_PRESENCE_REGISTERED,
    GSM_LINK_WIRE_PRESENCE_CONNECTED,
    GSM_LINK_WIRE_PRESENCE_UNAVAILABLE
} GsmLinkWirePresence;

/* SMS delivery outcome (SMS_RESULT body; validated shape only). */
typedef enum GsmLinkWireSmsOutcome {
    GSM_LINK_WIRE_SMS_UNKNOWN = 0,
    GSM_LINK_WIRE_SMS_OUTCOME_ACCEPTED,
    GSM_LINK_WIRE_SMS_WAITING,
    GSM_LINK_WIRE_SMS_DELIVERING,
    GSM_LINK_WIRE_SMS_HANDSET_ACKED,
    GSM_LINK_WIRE_SMS_FAILED,
    GSM_LINK_WIRE_SMS_EXPIRED,
    GSM_LINK_WIRE_SMS_DEFERRED,
    GSM_LINK_WIRE_SMS_UNCERTAIN
} GsmLinkWireSmsOutcome;

/* Datagram kinds (wire schema section 5). */
typedef enum GsmLinkWireFrameKind {
    GSM_LINK_WIRE_FRAME_RESERVED = 0,
    GSM_LINK_WIRE_FRAME_SPEECH = 1,
    GSM_LINK_WIRE_FRAME_SID = 2,
    GSM_LINK_WIRE_FRAME_ERASURE = 3,
    GSM_LINK_WIRE_FRAME_NO_DATA = 4
} GsmLinkWireFrameKind;

/* Datagram direction. */
typedef enum GsmLinkWireDirection {
    GSM_LINK_WIRE_DIR_UPLINK = 0,
    GSM_LINK_WIRE_DIR_DOWNLINK = 1
} GsmLinkWireDirection;

/* One parsed reliable message.  Fixed-size fields only; strings are
 * NUL-terminated and length-checked on parse. */
typedef struct GsmLinkWireMsg {
    GsmLinkWireType type;
    char op_id[33];
    int has_op_id;
    uint64_t session_generation;
    uint64_t machine_epoch;
    union {
        struct { /* HELLO */
            unsigned versions[8];
            unsigned version_count;
            unsigned capabilities;
        } hello;
        struct { /* ENROLL */
            char invitation[257];
        } enroll;
        struct { /* AUTH */
            char credential_id[129];
            char proof_b64[45];
        } auth;
        struct { /* WELCOME */
            char device_id[129];
            char extension[33];
            uint64_t session_generation;
            uint32_t lease_seconds;
            unsigned capabilities_granted;
        } welcome;
        struct { /* REGISTER */
            uint64_t machine_epoch;
            unsigned services;
        } reg;
        struct { /* REGISTERED */
            uint64_t session_generation;
            uint32_t lease_seconds;
            unsigned services_granted;
        } registered;
        struct { /* PRESENCE */
            GsmLinkWirePresence status;
            uint64_t machine_epoch;
        } presence;
        struct { /* CALL_ORIGINATE */
            char destination[GSM_LINK_WIRE_MAX_DESTINATION + 1u];
        } originate;
        struct { /* CALL_STATUS */
            char call_id[33];
            GsmLinkWireProgress progress;
        } status;
        struct { /* CALL_CLEAR */
            char call_id[33];
            GsmLinkWireOrigin origin;
            unsigned gsm_cause;
        } clear;
        struct { /* PAGE (voice only) */
            char call_id[33];
            char request_id[33];
            uint64_t for_session;
            uint64_t expiry;
            uint64_t min_machine_generation;
        } page;
        struct { /* PAGE_CANCEL */
            char request_id[33];
            GsmLinkWireCode reason;
        } page_cancel;
        struct { /* SMS_SUBMIT (client to relay; relay stores) */
            char tpdu_b64[432];
        } sms_submit;
        /* SMS_ACCEPTED carries no body fields (op_id suffices). */
        struct { /* SMS_FETCH (recipient status poll by cursor) */
            uint64_t cursor;
        } sms_fetch;
        struct { /* SMS_RESULT (relay answer / recipient ack report).
                        * has_tpdu marks a content-carrying RESULT (relay
                        * FETCH hit): tpdu_b64 holds the DELIVER TPDU,
                        * op_id echoes the relay record op for the later
                        * ack, and cursor names the record seq so the
                        * recipient advances past it.  A RESULT without
                        * content is a status poll answer (submit
                        * acceptance is SMS_ACCEPTED). */
            GsmLinkWireSmsOutcome outcome;
            int has_tpdu;
            char tpdu_b64[432];
            int has_cursor;
            uint64_t cursor;
            /* Durable SMS service: recipient results name the precise
             * delivery attempt. confirmed=1 is a committed server result,
             * never a recipient assertion. Expiry is UTC milliseconds. */
            int has_attempt;
            char attempt_id[33];
            int confirmed;
            int has_expires;
            uint64_t expires_utc_ms;
            int has_remaining;
            uint64_t remaining_ms; /* Server budget at FETCH; client subtracts full request RTT. */
            int has_fetch;
            char fetch_id[33]; /* Content replies correlate their request separately from message ID. */
            int has_rp_cause;
            unsigned rp_cause;
        } sms_result;
        struct { /* ERROR */
            int has_op_id;
            GsmLinkWireCode code;
            int retry;
        } error;
    } body;
} GsmLinkWireMsg;

/* One parsed datagram.  The payload aliases the caller's frame. */
typedef struct GsmLinkWireDatagram {
    GsmLinkWireFrameKind kind;
    GsmLinkWireDirection direction;
    uint32_t media_epoch;
    uint8_t call_id[16];
    uint64_t sender_session;
    uint32_t sequence;
    uint32_t timestamp;
    const uint8_t *payload;
    unsigned payload_len;
} GsmLinkWireDatagram;

/* Parse one length-prefixed record: frame[0..frame_len) holds the
 * 4-byte big-endian length plus exactly that many JSON bytes.
 * Returns 1 on success with *msg filled, 0 on any rejection
 * (overlong, short, invalid JSON/UTF-8, dup keys, deep nesting,
 * unknown type, mistyped or out-of-range fields, unadvertised
 * capability use).  Never partially fills *msg on failure. */
int gsm_link_wire_parse(const uint8_t *frame, unsigned frame_len,
                        GsmLinkWireMsg *msg);

/* Build one length-prefixed record into out (at least
 * GSM_LINK_WIRE_MAX_RECORD + 4 bytes).  Returns the total byte count,
 * or 0 when the message is invalid or would not fit. Client requests and
 * relay SMS answers are validated, including the empty-body memory notice.
 * SMS negotiation requires an explicitly enabled durable service. Wake and
 * suspend shapes remain unimplemented and unadvertised. */
unsigned gsm_link_wire_build(const GsmLinkWireMsg *msg, uint8_t *out,
                             unsigned out_len);

/* Pack one datagram header (+ optional 33-byte payload for kind 1)
 * into out (at least GSM_LINK_WIRE_DATAGRAM_MAX bytes).  Returns the
 * total byte count, or 0 when the fields violate section 5 (bad kind,
 * direction, zero media epoch or call id, payload length mismatch). */
unsigned gsm_link_wire_pack_datagram(const GsmLinkWireDatagram *dg,
                                     uint8_t *out, unsigned out_len);

/* Unpack and validate one datagram frame.  Returns 1 with *dg filled
 * (payload aliases frame), 0 on any rejection. */
int gsm_link_wire_unpack_datagram(const uint8_t *frame, unsigned frame_len,
                                  GsmLinkWireDatagram *dg);

/* Generation helpers.  op_id_hex and call_id_hex take 16 random bytes
 * and render 32 lowercase hex chars plus NUL.  decimal_u64 parses a
 * decimal generation string strictly (digits only, at most 20 chars,
 * in range); render_decimal_u64 formats one. */
void gsm_link_wire_op_id(const uint8_t random16[16], char out_hex[33]);
void gsm_link_wire_call_id(const uint8_t random16[16], char out_hex[33]);
/* Strict base64 decode (relay TPDU handling): decoded byte count, or
 * -1 on invalid input or overflow. */
int gsm_link_wire_base64_decode(const char *text, uint8_t *out,
                                unsigned out_cap);
/* Standard-alphabet base64 encode with padding: NUL-terminated chars
 * written excluding the NUL, or -1 when in_len is out of range or the
 * output does not fit.  Round-trips through the strict decoder. */
int gsm_link_wire_base64_encode(const uint8_t *in, size_t in_len,
                                char *out, size_t out_cap);
int gsm_link_wire_parse_decimal_u64(const char *text, uint64_t *value);
void gsm_link_wire_render_decimal_u64(uint64_t value, char out[21]);

/* GSM cause mapping (wire schema section 7).  Local observation to
 * wire (origin stays separate from the GSM cause); returns 1 and fills
 * *wire_origin (a GsmLinkWireOrigin value) with the mapped GSM cause.
 * Unknown inputs map to unknown/0 and return 0. */
int gsm_link_wire_origin_from_local(int local_origin, unsigned gsm_cause,
                                    int *wire_origin, unsigned *wire_cause);
/* Wire reason back to the local clearing the handset must run.
 * Returns the GSM cause byte to clear with (16/17/19, else 16 for
 * normal-equivalent); unknown inputs map to normal clearing. */
unsigned gsm_link_wire_cause_to_local(int wire_origin, unsigned wire_cause);

/* Wire code <-> reason string ("busy", "stale-generation", ...).
 * Returns NULL for unknown codes. */
const char *gsm_link_wire_code_name(GsmLinkWireCode code);
int gsm_link_wire_code_from_name(const char *name, size_t len,
                                 GsmLinkWireCode *code);

/* Message type <-> type string ("CALL_ORIGINATE", ...). */
const char *gsm_link_wire_type_name(GsmLinkWireType type);
int gsm_link_wire_type_from_name(const char *name, size_t len,
                                 GsmLinkWireType *type);

#ifdef __cplusplus
}
#endif

#endif /* GSM_LINK_WIRE_H */
