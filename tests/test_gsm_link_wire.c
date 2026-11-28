/* Internet handset link wire-codec tests (client side).
 *
 * Contract: (typed wire schema,
 * sections 1-8).  No sockets, no emulator state: pure parse/build/pack
 * round-trips plus every rejection class the schema requires (overlong
 * records, duplicate keys, invalid UTF-8, depth cap, wrong types, unknown
 * types/capabilities, generation ranges, datagram rejects) and the
 * section-7 GSM cause table in both directions.
 *
 * NOTE: src/net/gsm_link_wire.h once declared GSM_LINK_WIRE_SMS_ACCEPTED
 * in both GsmLinkWireType and GsmLinkWireSmsOutcome; the outcome
 * enumerator is now GSM_LINK_WIRE_SMS_OUTCOME_ACCEPTED while the message
 * type keeps GSM_LINK_WIRE_SMS_ACCEPTED. The accepted-outcome assertion
 * below compares against the numeric value 1 so it does not depend on
 * the replacement spelling.
 */

#include "net/gsm_link_wire.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static const char T_OP[] = "0123456789abcdef0123456789abcdef";
static const char T_CALL[] = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
static const char T_REQ[] = "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb";
/* Base64 of 32 zero bytes: decodes to exactly 32 bytes (HMAC-SHA256). */
static const char T_PROOF[] =
    "AAAAAAAAAA" "AAAAAAAAAA" "AAAAAAAAAA" "AAAAAAAAAAAAA" "=";

/* Prefix one JSON document with its BE32 length. */
static unsigned frame_json(const char *json, uint8_t *out)
{
    size_t n = strlen(json);
    assert(n >= 1u && n <= GSM_LINK_WIRE_MAX_RECORD);
    out[0] = (uint8_t)((n >> 24) & 0xFFu);
    out[1] = (uint8_t)((n >> 16) & 0xFFu);
    out[2] = (uint8_t)((n >> 8) & 0xFFu);
    out[3] = (uint8_t)(n & 0xFFu);
    memcpy(out + 4u, json, n);
    return (unsigned)(4u + n);
}

static char ENV_BUF[4600];
/* Build a full envelope document.  op may be NULL to omit op_id
 * (legal only for ERROR). */
static const char *envelope(const char *type, const char *op,
                            const char *sess, const char *epoch,
                            const char *body)
{
    ENV_BUF[0] = '\0';
    strcat(ENV_BUF, "{\"v\":1,\"type\":\"");
    strcat(ENV_BUF, type);
    strcat(ENV_BUF, "\"");
    if (op) {
        strcat(ENV_BUF, ",\"op_id\":\"");
        strcat(ENV_BUF, op);
        strcat(ENV_BUF, "\"");
    }
    strcat(ENV_BUF, ",\"session_generation\":\"");
    strcat(ENV_BUF, sess);
    strcat(ENV_BUF, "\",\"machine_epoch\":\"");
    strcat(ENV_BUF, epoch);
    strcat(ENV_BUF, "\",\"body\":");
    strcat(ENV_BUF, body);
    strcat(ENV_BUF, "}");
    assert(strlen(ENV_BUF) <= GSM_LINK_WIRE_MAX_RECORD);
    return ENV_BUF;
}

static int parse_doc(const char *json, GsmLinkWireMsg *msg)
{
    static uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 4u];
    return gsm_link_wire_parse(frame, frame_json(json, frame), msg);
}

static void must_reject(const char *json)
{
    GsmLinkWireMsg msg;
    assert(!parse_doc(json, &msg));
}

static void must_reject_body(const char *type, const char *body)
{
    must_reject(envelope(type, T_OP, "42", "7", body));
}

static void roundtrip(const GsmLinkWireMsg *in, GsmLinkWireMsg *out)
{
    static uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 4u];
    unsigned n = gsm_link_wire_build(in, frame, sizeof frame);
    assert(n > 4u);
    assert(gsm_link_wire_parse(frame, n, out));
}

static void base_msg(GsmLinkWireMsg *m, GsmLinkWireType t)
{
    memset(m, 0, sizeof *m);
    m->type = t;
    m->has_op_id = 1;
    memcpy(m->op_id, T_OP, sizeof m->op_id);
    m->session_generation = 42u;
    m->machine_epoch = 7u;
}

/* ---- id / generation helpers -------------------------------------- */

static void test_helpers(void)
{
    uint8_t rnd[16];
    char hex[33];
    uint64_t v;
    char dec[21];
    unsigned i;

    assert(strlen(T_OP) == 32u);
    assert(strlen(T_CALL) == 32u);
    assert(strlen(T_REQ) == 32u);
    assert(strlen(T_PROOF) == 44u);

    for (i = 0u; i < 16u; ++i)
        rnd[i] = (uint8_t)i;
    gsm_link_wire_op_id(rnd, hex);
    assert(strcmp(hex, "000102030405060708090a0b0c0d0e0f") == 0);
    gsm_link_wire_call_id(rnd, hex);
    assert(strcmp(hex, "000102030405060708090a0b0c0d0e0f") == 0);

    assert(gsm_link_wire_parse_decimal_u64("0", &v) && v == 0u);
    assert(gsm_link_wire_parse_decimal_u64("42", &v) && v == 42u);
    assert(gsm_link_wire_parse_decimal_u64("18446744073709551615", &v) &&
           v == UINT64_MAX);
    assert(!gsm_link_wire_parse_decimal_u64("", &v));
    assert(!gsm_link_wire_parse_decimal_u64("18446744073709551616", &v));
    assert(!gsm_link_wire_parse_decimal_u64("123456789012345678901", &v));
    assert(!gsm_link_wire_parse_decimal_u64("12a", &v));
    assert(!gsm_link_wire_parse_decimal_u64("-1", &v));
    assert(!gsm_link_wire_parse_decimal_u64(" 1", &v));
    assert(!gsm_link_wire_parse_decimal_u64("42", NULL));
    assert(!gsm_link_wire_parse_decimal_u64(NULL, &v));

    gsm_link_wire_render_decimal_u64(0u, dec);
    assert(strcmp(dec, "0") == 0);
    gsm_link_wire_render_decimal_u64(42u, dec);
    assert(strcmp(dec, "42") == 0);
    gsm_link_wire_render_decimal_u64(UINT64_MAX, dec);
    assert(strcmp(dec, "18446744073709551615") == 0);
    assert(gsm_link_wire_parse_decimal_u64(dec, &v) && v == UINT64_MAX);

    puts("wire: id/generation helpers ok");
}

/* ---- type / code name tables (both directions) -------------------- */

static void test_name_tables(void)
{
    static const char *const types[] = {
        "HELLO", "ENROLL", "AUTH", "WELCOME", "REGISTER", "REGISTERED",
        "PRESENCE", "CALL_ORIGINATE", "CALL_STATUS", "CALL_CLEAR", "PAGE",
        "PAGE_CANCEL", "SMS_SUBMIT", "SMS_ACCEPTED", "SMS_FETCH",
        "SMS_RESULT", "SMS_QUERY", "SMS_MEMORY_AVAILABLE", "ERROR"
    };
    static const char *const codes[] = {
        "ok", "busy", "unavailable", "unsupported", "rate-limited",
        "stale-generation", "temporary-failure", "unauthorized",
        "protocol-error", "normal", "no-answer"
    };
    unsigned i;

    assert(sizeof types / sizeof types[0] == 19u);
    for (i = 0u; i < sizeof types / sizeof types[0]; ++i) {
        GsmLinkWireType t = GSM_LINK_WIRE_UNKNOWN;
        assert(gsm_link_wire_type_from_name(types[i], strlen(types[i]), &t));
        assert(t == (GsmLinkWireType)(i + 1u));
        assert(strcmp(gsm_link_wire_type_name(t), types[i]) == 0);
    }
    assert(gsm_link_wire_type_name(GSM_LINK_WIRE_UNKNOWN) == NULL);
    assert(!gsm_link_wire_type_from_name("CALL_HOLD", 9u,
                                         &(GsmLinkWireType){ 0 }));
    assert(!gsm_link_wire_type_from_name("hello", 5u,
                                         &(GsmLinkWireType){ 0 }));
    assert(!gsm_link_wire_type_from_name(NULL, 0u,
                                         &(GsmLinkWireType){ 0 }));

    assert(sizeof codes / sizeof codes[0] == 11u);
    for (i = 0u; i < 11u; ++i) {
        GsmLinkWireCode c = (GsmLinkWireCode)99;
        assert(gsm_link_wire_code_from_name(codes[i], strlen(codes[i]), &c));
        assert(c == (GsmLinkWireCode)i);
        assert(strcmp(gsm_link_wire_code_name(c), codes[i]) == 0);
    }
    assert(gsm_link_wire_code_name((GsmLinkWireCode)99) == NULL);
    assert(!gsm_link_wire_code_from_name("offline", 7u,
                                         &(GsmLinkWireCode){ 0 }));
    assert(!gsm_link_wire_code_from_name(NULL, 0u,
                                         &(GsmLinkWireCode){ 0 }));

    puts("wire: type/code tables ok");
}

/* ---- round-trips for every buildable message type ----------------- */

static void test_roundtrips(void)
{
    GsmLinkWireMsg in, out;

    /* HELLO */
    base_msg(&in, GSM_LINK_WIRE_HELLO);
    in.body.hello.versions[0] = 1u;
    in.body.hello.version_count = 1u;
    in.body.hello.capabilities =
        (unsigned)(GSM_LINK_WIRE_CAP_VOICE | GSM_LINK_WIRE_CAP_MEDIA_FR);
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_HELLO);
    assert(out.body.hello.version_count == 1u);
    assert(out.body.hello.versions[0] == 1u);
    assert(out.body.hello.capabilities == in.body.hello.capabilities);

    /* ENROLL */
    base_msg(&in, GSM_LINK_WIRE_ENROLL);
    strcpy(in.body.enroll.invitation, "invite-abc.01");
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_ENROLL);
    assert(strcmp(out.body.enroll.invitation, "invite-abc.01") == 0);

    /* AUTH */
    base_msg(&in, GSM_LINK_WIRE_AUTH);
    strcpy(in.body.auth.credential_id, "cred-01");
    strcpy(in.body.auth.proof_b64, T_PROOF);
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_AUTH);
    assert(strcmp(out.body.auth.credential_id, "cred-01") == 0);
    assert(strcmp(out.body.auth.proof_b64, T_PROOF) == 0);

    /* WELCOME */
    base_msg(&in, GSM_LINK_WIRE_WELCOME);
    strcpy(in.body.welcome.device_id, "dev-01");
    strcpy(in.body.welcome.extension, "7001");
    in.body.welcome.session_generation = 9u;
    in.body.welcome.lease_seconds = 90u;
    in.body.welcome.capabilities_granted = (unsigned)GSM_LINK_WIRE_CAP_VOICE;
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_WELCOME);
    assert(strcmp(out.body.welcome.device_id, "dev-01") == 0);
    assert(strcmp(out.body.welcome.extension, "7001") == 0);
    assert(out.body.welcome.session_generation == 9u);
    assert(out.body.welcome.lease_seconds == 90u);
    assert(out.body.welcome.capabilities_granted ==
           (unsigned)GSM_LINK_WIRE_CAP_VOICE);

    /* REGISTER */
    base_msg(&in, GSM_LINK_WIRE_REGISTER);
    in.body.reg.machine_epoch = 5u;
    in.body.reg.services = (unsigned)GSM_LINK_WIRE_CAP_VOICE;
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_REGISTER);
    assert(out.body.reg.machine_epoch == 5u);
    assert(out.body.reg.services == (unsigned)GSM_LINK_WIRE_CAP_VOICE);

    /* REGISTERED */
    base_msg(&in, GSM_LINK_WIRE_REGISTERED);
    in.body.registered.session_generation = 9u;
    in.body.registered.lease_seconds = 90u;
    in.body.registered.services_granted =
        (unsigned)GSM_LINK_WIRE_CAP_VOICE;
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_REGISTERED);
    assert(out.body.registered.session_generation == 9u);
    assert(out.body.registered.lease_seconds == 90u);
    assert(out.body.registered.services_granted ==
           (unsigned)GSM_LINK_WIRE_CAP_VOICE);

    /* PRESENCE */
    base_msg(&in, GSM_LINK_WIRE_PRESENCE);
    in.body.presence.status = GSM_LINK_WIRE_PRESENCE_CONNECTED;
    in.body.presence.machine_epoch = 6u;
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_PRESENCE);
    assert(out.body.presence.status == GSM_LINK_WIRE_PRESENCE_CONNECTED);
    assert(out.body.presence.machine_epoch == 6u);

    /* CALL_ORIGINATE (24-digit boundary destination). */
    base_msg(&in, GSM_LINK_WIRE_CALL_ORIGINATE);
    strcpy(in.body.originate.destination, "123456789012345678901234");
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_CALL_ORIGINATE);
    assert(strcmp(out.body.originate.destination,
                  "123456789012345678901234") == 0);

    /* CALL_STATUS (both progress values). */
    base_msg(&in, GSM_LINK_WIRE_CALL_STATUS);
    memcpy(in.body.status.call_id, T_CALL, sizeof in.body.status.call_id);
    in.body.status.progress = GSM_LINK_WIRE_PROGRESS_RINGING;
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_CALL_STATUS);
    assert(strcmp(out.body.status.call_id, T_CALL) == 0);
    assert(out.body.status.progress == GSM_LINK_WIRE_PROGRESS_RINGING);
    in.body.status.progress = GSM_LINK_WIRE_PROGRESS_CONNECTED;
    roundtrip(&in, &out);
    assert(out.body.status.progress == GSM_LINK_WIRE_PROGRESS_CONNECTED);

    /* CALL_CLEAR */
    base_msg(&in, GSM_LINK_WIRE_CALL_CLEAR);
    memcpy(in.body.clear.call_id, T_CALL, sizeof in.body.clear.call_id);
    in.body.clear.origin = GSM_LINK_WIRE_ORIGIN_HANDSET;
    in.body.clear.gsm_cause = 17u;
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_CALL_CLEAR);
    assert(strcmp(out.body.clear.call_id, T_CALL) == 0);
    assert(out.body.clear.origin == GSM_LINK_WIRE_ORIGIN_HANDSET);
    assert(out.body.clear.gsm_cause == 17u);

    /* PAGE (build always emits the 6-key voice form). */
    base_msg(&in, GSM_LINK_WIRE_PAGE);
    memcpy(in.body.page.call_id, T_CALL, sizeof in.body.page.call_id);
    memcpy(in.body.page.request_id, T_REQ, sizeof in.body.page.request_id);
    in.body.page.for_session = 11u;
    in.body.page.expiry = 99u;
    in.body.page.min_machine_generation = 3u;
    {
        static uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 4u];
        unsigned n = gsm_link_wire_build(&in, frame, sizeof frame);
        assert(n > 4u);
        assert(strstr((const char *)(frame + 4u),
                      "\"service\":\"voice\"") != NULL);
        assert(gsm_link_wire_parse(frame, n, &out));
    }
    assert(out.type == GSM_LINK_WIRE_PAGE);
    assert(strcmp(out.body.page.call_id, T_CALL) == 0);
    assert(strcmp(out.body.page.request_id, T_REQ) == 0);
    assert(out.body.page.for_session == 11u);
    assert(out.body.page.expiry == 99u);
    assert(out.body.page.min_machine_generation == 3u);

    /* PAGE_CANCEL */
    base_msg(&in, GSM_LINK_WIRE_PAGE_CANCEL);
    memcpy(in.body.page_cancel.request_id, T_REQ,
           sizeof in.body.page_cancel.request_id);
    in.body.page_cancel.reason = GSM_LINK_WIRE_UNAVAILABLE;
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_PAGE_CANCEL);
    assert(strcmp(out.body.page_cancel.request_id, T_REQ) == 0);
    assert(out.body.page_cancel.reason == GSM_LINK_WIRE_UNAVAILABLE);

    /* ERROR with op_id. */
    base_msg(&in, GSM_LINK_WIRE_ERROR);
    in.body.error.has_op_id = 1;
    in.body.error.code = GSM_LINK_WIRE_UNSUPPORTED;
    in.body.error.retry = 1;
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_ERROR);
    assert(out.has_op_id && strcmp(out.op_id, T_OP) == 0);
    assert(out.body.error.has_op_id);
    assert(out.body.error.code == GSM_LINK_WIRE_UNSUPPORTED);
    assert(out.body.error.retry == 1);

    /* ERROR without op_id (the only envelope that may omit it). */
    base_msg(&in, GSM_LINK_WIRE_ERROR);
    in.has_op_id = 0;
    in.body.error.has_op_id = 0;
    in.body.error.code = GSM_LINK_WIRE_PROTOCOL_ERROR;
    in.body.error.retry = 0;
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_ERROR);
    assert(!out.has_op_id && !out.body.error.has_op_id);
    assert(out.body.error.code == GSM_LINK_WIRE_PROTOCOL_ERROR);
    assert(out.body.error.retry == 0);

    /* Zero generations ride the envelope before WELCOME. */
    base_msg(&in, GSM_LINK_WIRE_CALL_ORIGINATE);
    strcpy(in.body.originate.destination, "700002");
    in.session_generation = 0u;
    in.machine_epoch = 0u;
    roundtrip(&in, &out);
    assert(out.session_generation == 0u && out.machine_epoch == 0u);

    puts("wire: message round-trips ok");
}

/* ---- SMS shapes: routed SMS is implemented, so the agent stages
 * SUBMIT/FETCH and both sides build them; the relay's ACCEPTED and
 * content-carrying RESULT answers build and round-trip ------------- */

static void test_sms_shapes(void)
{
    GsmLinkWireMsg in, out;
    static uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 4u];

    /* SUBMIT parses (1-byte TPDU) and builds (agent stages it). */
    assert(parse_doc(envelope("SMS_SUBMIT", T_OP, "42", "7",
                              "{\"tpdu_base64\":\"YQ==\"}"), &out));
    assert(out.type == GSM_LINK_WIRE_SMS_SUBMIT);
    assert(strcmp(out.body.sms_submit.tpdu_b64, "YQ==") == 0);
    base_msg(&in, GSM_LINK_WIRE_SMS_SUBMIT);
    strcpy(in.body.sms_submit.tpdu_b64, "YQ==");
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_SMS_SUBMIT);
    assert(strcmp(out.body.sms_submit.tpdu_b64, "YQ==") == 0);

    /* ACCEPTED carries no body fields; the envelope op_id suffices.
     * The relay builds it; the client never does. */
    assert(parse_doc(envelope("SMS_ACCEPTED", T_OP, "42", "7", "{}"), &out));
    assert(out.type == GSM_LINK_WIRE_SMS_ACCEPTED);
    assert(out.has_op_id);
    must_reject(envelope("SMS_ACCEPTED", T_OP, "42", "7",
                         "{\"unexpected\":1}"));
    base_msg(&in, GSM_LINK_WIRE_SMS_ACCEPTED);
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_SMS_ACCEPTED);
    assert(out.has_op_id);

    /* FETCH cursor is a decimal-u64 string like every other u64. */
    assert(parse_doc(envelope("SMS_FETCH", T_OP, "42", "7",
                              "{\"cursor\":\"18446744073709551615\"}"), &out));
    assert(out.type == GSM_LINK_WIRE_SMS_FETCH);
    assert(out.body.sms_fetch.cursor == UINT64_MAX);
    must_reject_body("SMS_FETCH", "{\"cursor\":7}");
    base_msg(&in, GSM_LINK_WIRE_SMS_FETCH);
    in.body.sms_fetch.cursor = 7u;
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_SMS_FETCH);
    assert(out.body.sms_fetch.cursor == 7u);

    /* RESULT outcomes; "accepted" is outcome value 1 (see header-fix
     * note: assert by value so this does not depend on the replacement
     * enumerator spelling). */
    assert(parse_doc(envelope("SMS_RESULT", T_OP, "42", "7",
                              "{\"outcome\":\"accepted\"}"), &out));
    assert(out.type == GSM_LINK_WIRE_SMS_RESULT);
    assert(out.body.sms_result.outcome == (GsmLinkWireSmsOutcome)1);
    assert(parse_doc(envelope("SMS_RESULT", T_OP, "42", "7",
                              "{\"outcome\":\"waiting\"}"), &out));
    assert(out.body.sms_result.outcome == GSM_LINK_WIRE_SMS_WAITING);
    assert(parse_doc(envelope("SMS_RESULT", T_OP, "42", "7",
                              "{\"outcome\":\"handset-acked\"}"), &out));
    assert(out.body.sms_result.outcome == GSM_LINK_WIRE_SMS_HANDSET_ACKED);
    must_reject_body("SMS_RESULT", "{\"outcome\":\"queued\"}");
    must_reject_body("SMS_RESULT", "{\"outcome\":1}");
    /* RESULT builds (relay answer) and round-trips every outcome; the
     * zero/unknown outcome never builds. */
    base_msg(&in, GSM_LINK_WIRE_SMS_RESULT);
    in.body.sms_result.outcome = GSM_LINK_WIRE_SMS_WAITING;
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_SMS_RESULT);
    assert(out.body.sms_result.outcome == GSM_LINK_WIRE_SMS_WAITING);
    base_msg(&in, GSM_LINK_WIRE_SMS_RESULT);
    in.body.sms_result.outcome = GSM_LINK_WIRE_SMS_HANDSET_ACKED;
    roundtrip(&in, &out);
    assert(out.body.sms_result.outcome == GSM_LINK_WIRE_SMS_HANDSET_ACKED);
    base_msg(&in, GSM_LINK_WIRE_SMS_RESULT);
    in.body.sms_result.outcome = GSM_LINK_WIRE_SMS_UNKNOWN;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);

    /* SMS TPDU bounds: empty and oversized payloads reject. */
    must_reject_body("SMS_SUBMIT", "{\"tpdu_base64\":\"\"}");
    must_reject_body("SMS_SUBMIT", "{\"tpdu_base64\":\"!!!\"}");
    must_reject_body("SMS_SUBMIT", "{\"tpdu_base64\":42}");

    /* RESULT content is optional: {outcome} or
     * {outcome,tpdu_base64,cursor}.  Content without a cursor rejects,
     * and vice versa. */
    assert(parse_doc(envelope("SMS_RESULT", T_OP, "42", "7",
                              "{\"outcome\":\"waiting\",\"tpdu_base64\":\"YQ==\",\"cursor\":\"5\"}"), &out));
    assert(out.type == GSM_LINK_WIRE_SMS_RESULT);
    assert(out.body.sms_result.outcome == GSM_LINK_WIRE_SMS_WAITING);
    assert(out.body.sms_result.has_tpdu);
    assert(strcmp(out.body.sms_result.tpdu_b64, "YQ==") == 0);
    assert(out.body.sms_result.has_cursor);
    assert(out.body.sms_result.cursor == 5u);
    must_reject_body("SMS_RESULT", "{\"outcome\":\"waiting\",\"tpdu_base64\":\"\"}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"waiting\",\"tpdu_base64\":\"!!!\"}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"waiting\",\"tpdu_base64\":42}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"waiting\",\"tpdu_base64\":\"YQ==\"}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"waiting\",\"cursor\":\"5\"}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"waiting\",\"tpdu_base64\":\"YQ==\",\"cursor\":5}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"waiting\",\"tpdu_base64\":\"YQ==\",\"cursor\":\"x\"}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"waiting\",\"extra\":1}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"waiting\",\"tpdu_base64\":\"YQ==\",\"cursor\":\"5\",\"extra\":1}");
    /* RESULT with content builds and round-trips; content without a
     * cursor, or an empty TPDU, never builds. */
    base_msg(&in, GSM_LINK_WIRE_SMS_RESULT);
    in.body.sms_result.outcome = GSM_LINK_WIRE_SMS_WAITING;
    in.body.sms_result.has_tpdu = 1;
    strcpy(in.body.sms_result.tpdu_b64, "YQ==");
    in.body.sms_result.has_cursor = 1;
    in.body.sms_result.cursor = 5u;
    roundtrip(&in, &out);
    assert(out.body.sms_result.has_tpdu);
    assert(strcmp(out.body.sms_result.tpdu_b64, "YQ==") == 0);
    assert(out.body.sms_result.has_cursor);
    assert(out.body.sms_result.cursor == 5u);
    base_msg(&in, GSM_LINK_WIRE_SMS_RESULT);
    in.body.sms_result.outcome = GSM_LINK_WIRE_SMS_WAITING;
    in.body.sms_result.has_tpdu = 1;
    strcpy(in.body.sms_result.tpdu_b64, "YQ==");
    in.body.sms_result.has_cursor = 0;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);
    base_msg(&in, GSM_LINK_WIRE_SMS_RESULT);
    in.body.sms_result.outcome = GSM_LINK_WIRE_SMS_WAITING;
    in.body.sms_result.has_tpdu = 1;
    in.body.sms_result.tpdu_b64[0] = '\0';
    in.body.sms_result.has_cursor = 1;
    in.body.sms_result.cursor = 5u;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);

    /* UNKNOWN never builds. */
    base_msg(&in, GSM_LINK_WIRE_UNKNOWN);
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);

    puts("wire: sms shapes ok");
}

/* ---- base64 encode: strict alphabet, padding, round-trip ---------- */

static void test_base64_encode(void)
{
    char text[440];
    uint8_t back[GSM_LINK_WIRE_SMS_TPDU_MAX];
    static const uint8_t one[] = { 0x41u };
    static const uint8_t two[] = { 0x41u, 0x42u };
    static const uint8_t three[] = { 0x41u, 0x42u, 0x43u };
    uint8_t max[GSM_LINK_WIRE_SMS_TPDU_MAX];
    unsigned i;

    assert(gsm_link_wire_base64_encode(one, sizeof one, text,
                                       sizeof text) == 4);
    assert(strcmp(text, "QQ==") == 0);
    assert(gsm_link_wire_base64_encode(two, sizeof two, text,
                                       sizeof text) == 4);
    assert(strcmp(text, "QUI=") == 0);
    assert(gsm_link_wire_base64_encode(three, sizeof three, text,
                                       sizeof text) == 4);
    assert(strcmp(text, "QUJD") == 0);
    /* Empty input, oversized input, and a too-small output reject. */
    assert(gsm_link_wire_base64_encode(one, 0u, text, sizeof text) < 0);
    assert(gsm_link_wire_base64_encode(max, sizeof max + 1u, text,
                                       sizeof text) < 0);
    assert(gsm_link_wire_base64_encode(three, sizeof three, text, 4u) < 0);
    /* Max-length input round-trips through the strict decoder. */
    for (i = 0u; i < sizeof max; i++)
        max[i] = (uint8_t)(i & 0xFFu);
    assert(gsm_link_wire_base64_encode(max, sizeof max, text,
                                       sizeof text) == 428);
    assert(gsm_link_wire_base64_decode(text, back, sizeof back) ==
           (int)sizeof max);
    assert(memcmp(back, max, sizeof max) == 0);

    puts("wire: base64 encode ok");
}

/* ---- framing rejects (schema section 1) --------------------------- */

static void test_framing(void)
{
    GsmLinkWireMsg msg;
    static uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 8u];
    static uint8_t tiny[3] = { 0u, 0u, 0u };
    static uint8_t zero[4] = { 0u, 0u, 0u, 0u };
    static uint8_t huge[4] = { 0u, 0u, 0x10u, 0x01u }; /* N = 4097 */
    unsigned n;
    size_t pad;

    /* Short prefix, zero length, overlong length. */
    assert(!gsm_link_wire_parse(tiny, sizeof tiny, &msg));
    assert(!gsm_link_wire_parse(zero, sizeof zero, &msg));
    frame[0] = huge[0];
    frame[1] = huge[1];
    frame[2] = huge[2];
    frame[3] = huge[3];
    memset(frame + 4u, 'x', 4097u);
    assert(!gsm_link_wire_parse(frame, 4u + 4097u, &msg));

    /* Byte count must equal the length prefix exactly. */
    n = frame_json(envelope("PRESENCE", T_OP, "42", "7",
                            "{\"status\":\"registered\","
                            "\"machine_epoch\":\"6\"}"), frame);
    assert(!gsm_link_wire_parse(frame, n - 1u, &msg));
    frame[n] = ' ';
    assert(!gsm_link_wire_parse(frame, n + 1u, &msg));

    /* Exactly 4096 bytes with trailing whitespace still parses ... */
    {
        static char big[4200];
        static uint8_t fr[4200];
        const char *doc = envelope("PRESENCE", T_OP, "42", "7",
                                   "{\"status\":\"registered\","
                                   "\"machine_epoch\":\"6\"}");
        size_t len = strlen(doc);
        assert(len < GSM_LINK_WIRE_MAX_RECORD);
        strcpy(big, doc);
        memset(big + len, ' ', GSM_LINK_WIRE_MAX_RECORD - len);
        big[GSM_LINK_WIRE_MAX_RECORD] = '\0';
        assert(strlen(big) == GSM_LINK_WIRE_MAX_RECORD);
        assert(gsm_link_wire_parse(fr, frame_json(big, fr), &msg));
        assert(msg.type == GSM_LINK_WIRE_PRESENCE);
        /* ... but one byte more is overlong. */
        big[GSM_LINK_WIRE_MAX_RECORD] = ' ';
        big[GSM_LINK_WIRE_MAX_RECORD + 1u] = '\0';
        assert(strlen(big) == GSM_LINK_WIRE_MAX_RECORD + 1u);
        pad = strlen(big);
        fr[0] = (uint8_t)((pad >> 24) & 0xFFu);
        fr[1] = (uint8_t)((pad >> 16) & 0xFFu);
        fr[2] = (uint8_t)((pad >> 8) & 0xFFu);
        fr[3] = (uint8_t)(pad & 0xFFu);
        memcpy(fr + 4u, big, pad);
        assert(!gsm_link_wire_parse(fr, (unsigned)(4u + pad), &msg));
    }

    /* Not an object, truncated JSON, trailing garbage. */
    must_reject("[]");
    must_reject("null");
    must_reject("{\"v\":1");
    {
        static char dirty[4600];
        const char *doc = envelope("PRESENCE", T_OP, "42", "7",
                                   "{\"status\":\"registered\","
                                   "\"machine_epoch\":\"6\"}");
        strcpy(dirty, doc);
        strcat(dirty, "{}");
        must_reject(dirty);
        strcpy(dirty, doc);
        strcat(dirty, " ");
        assert(parse_doc(dirty, &msg));
        assert(msg.type == GSM_LINK_WIRE_PRESENCE);
    }

    puts("wire: framing rejects ok");
}

/* ---- structural rejects: dup keys, UTF-8, depth ------------------- */

static void test_structural(void)
{
    /* Duplicate keys at the envelope, body, and nested levels. */
    must_reject("{\"v\":1,\"v\":1,\"type\":\"PRESENCE\",\"op_id\":\""
                "0123456789abcdef0123456789abcdef\","
                "\"session_generation\":\"42\",\"machine_epoch\":\"7\","
                "\"body\":{\"status\":\"registered\","
                "\"machine_epoch\":\"6\"}}");
    must_reject_body("CALL_ORIGINATE",
                     "{\"destination\":\"1\",\"destination\":\"2\"}");
    must_reject_body("HELLO", "{\"versions\":[1],\"versions\":[1],"
                              "\"alpn\":[\"dct3-link/1\"],"
                              "\"capabilities\":[\"voice\"]}");

    /* Invalid UTF-8: overlong forms and raw control bytes. */
    must_reject_body("CALL_ORIGINATE",
                     "{\"destination\":\"70\xc0\xaf" "02\"}");
    must_reject_body("CALL_ORIGINATE",
                     "{\"destination\":\"70\xe0\x80\xaf" "02\"}");
    must_reject_body("CALL_ORIGINATE",
                     "{\"destination\":\"70\n02\"}");

    /* Surrogate halves via escapes are never valid scalar values. */
    must_reject_body("CALL_ORIGINATE",
                     "{\"destination\":\"70\\uD80002\"}");
    must_reject_body("CALL_ORIGINATE",
                     "{\"destination\":\"70\\uDFFF02\"}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"\\uD83D\\uDE00\"}");

    /* Nesting past 8 levels rejects (12 arrays around the value). */
    must_reject_body("CALL_ORIGINATE",
                     "{\"destination\":[[[[[[[[[[[[\"700002\"]]]]]]]]]]]]}");

    puts("wire: structural rejects ok");
}

/* ---- envelope rejects (schema section 3) -------------------------- */

static void test_envelope(void)
{
    /* Unknown message type. */
    must_reject(envelope("CALL_HOLD", T_OP, "42", "7",
                         "{\"destination\":\"700002\"}"));
    must_reject(envelope("call_originate", T_OP, "42", "7",
                         "{\"destination\":\"700002\"}"));

    /* v must be the bare integer 1. */
    must_reject("{\"v\":0,\"type\":\"PRESENCE\",\"op_id\":\""
                "0123456789abcdef0123456789abcdef\","
                "\"session_generation\":\"42\",\"machine_epoch\":\"7\","
                "\"body\":{\"status\":\"registered\","
                "\"machine_epoch\":\"6\"}}");
    must_reject("{\"v\":2,\"type\":\"PRESENCE\",\"op_id\":\""
                "0123456789abcdef0123456789abcdef\","
                "\"session_generation\":\"42\",\"machine_epoch\":\"7\","
                "\"body\":{\"status\":\"registered\","
                "\"machine_epoch\":\"6\"}}");
    must_reject("{\"v\":\"1\",\"type\":\"PRESENCE\",\"op_id\":\""
                "0123456789abcdef0123456789abcdef\","
                "\"session_generation\":\"42\",\"machine_epoch\":\"7\","
                "\"body\":{\"status\":\"registered\","
                "\"machine_epoch\":\"6\"}}");
    must_reject("{\"v\":1,\"type\":7,\"op_id\":\""
                "0123456789abcdef0123456789abcdef\","
                "\"session_generation\":\"42\",\"machine_epoch\":\"7\","
                "\"body\":{\"status\":\"registered\","
                "\"machine_epoch\":\"6\"}}");

    /* op_id rides every non-ERROR envelope; only ERROR may omit it. */
    must_reject(envelope("CALL_ORIGINATE", NULL, "42", "7",
                         "{\"destination\":\"700002\"}"));
    {
        GsmLinkWireMsg msg;
        assert(parse_doc(envelope("ERROR", NULL, "42", "7",
                                  "{\"code\":\"busy\",\"retryable\":1}"),
                         &msg));
        assert(msg.type == GSM_LINK_WIRE_ERROR && !msg.has_op_id);
    }

    /* op_id shape: exactly 32 lowercase hex chars. */
    must_reject(envelope("PRESENCE", "0123456789abcdef0123456789abcde",
                         "42", "7",
                         "{\"status\":\"registered\","
                         "\"machine_epoch\":\"6\"}"));
    must_reject(envelope("PRESENCE", "0123456789abcdef0123456789abcdef0",
                         "42", "7",
                         "{\"status\":\"registered\","
                         "\"machine_epoch\":\"6\"}"));
    must_reject(envelope("PRESENCE", "0123456789ABCDEF0123456789ABCDEF",
                         "42", "7",
                         "{\"status\":\"registered\","
                         "\"machine_epoch\":\"6\"}"));
    must_reject(envelope("PRESENCE", "0123456789abcdef0123456789abcdeg",
                         "42", "7",
                         "{\"status\":\"registered\","
                         "\"machine_epoch\":\"6\"}"));

    /* Generations are decimal-u64 strings, never bare numbers. */
    must_reject("{\"v\":1,\"type\":\"PRESENCE\",\"op_id\":\""
                "0123456789abcdef0123456789abcdef\","
                "\"session_generation\":42,\"machine_epoch\":\"7\","
                "\"body\":{\"status\":\"registered\","
                "\"machine_epoch\":\"6\"}}");
    must_reject("{\"v\":1,\"type\":\"PRESENCE\",\"op_id\":\""
                "0123456789abcdef0123456789abcdef\","
                "\"session_generation\":\"42\",\"machine_epoch\":7,"
                "\"body\":{\"status\":\"registered\","
                "\"machine_epoch\":\"6\"}}");

    /* Exact key sets: extras and missing members both reject. */
    {
        static char extra[4600];
        const char *doc = envelope("PRESENCE", T_OP, "42", "7",
                                   "{\"status\":\"registered\","
                                   "\"machine_epoch\":\"6\"}");
        strcpy(extra, doc);
        extra[strlen(extra) - 1u] = '\0';
        strcat(extra, ",\"trace\":1}");
        must_reject(extra);
    }
    must_reject("{\"v\":1,\"type\":\"PRESENCE\",\"op_id\":\""
                "0123456789abcdef0123456789abcdef\","
                "\"session_generation\":\"42\",\"machine_epoch\":\"7\"}");
    must_reject("{\"type\":\"PRESENCE\",\"op_id\":\""
                "0123456789abcdef0123456789abcdef\","
                "\"session_generation\":\"42\",\"machine_epoch\":\"7\","
                "\"body\":{\"status\":\"registered\","
                "\"machine_epoch\":\"6\"}}");
    must_reject("{\"v\":1,\"type\":\"PRESENCE\",\"op_id\":\""
                "0123456789abcdef0123456789abcdef\","
                "\"session_generation\":\"42\",\"machine_epoch\":\"7\","
                "\"body\":[]}");
    must_reject_body("CALL_ORIGINATE",
                     "{\"destination\":\"700002\",\"extra\":1}");
    must_reject_body("CALL_ORIGINATE", "{}");

    puts("wire: envelope rejects ok");
}

/* ---- per-type field rejects (schema section 4) -------------------- */

static void test_fields(void)
{
    /* HELLO: versions shape, ALPN pinning, capability vocabulary. */
    {
        /* The parser tolerates an empty versions array (count 0);
         * the builder still refuses to emit it (see build rejects). */
        GsmLinkWireMsg out;
        assert(parse_doc(envelope("HELLO", T_OP, "42", "7",
                                  "{\"versions\":[],"
                                  "\"alpn\":[\"dct3-link/1\"],"
                                  "\"capabilities\":[\"voice\"]}"), &out));
        assert(out.type == GSM_LINK_WIRE_HELLO);
        assert(out.body.hello.version_count == 0u);
    }
    must_reject_body("HELLO", "{\"versions\":[1,2,3,4,5,6,7,8,9],"
                              "\"alpn\":[\"dct3-link/1\"],"
                              "\"capabilities\":[\"voice\"]}");
    must_reject_body("HELLO", "{\"versions\":[1000],"
                              "\"alpn\":[\"dct3-link/1\"],"
                              "\"capabilities\":[\"voice\"]}");
    must_reject_body("HELLO", "{\"versions\":[\"01\"],"
                              "\"alpn\":[\"dct3-link/1\"],"
                              "\"capabilities\":[\"voice\"]}");
    must_reject_body("HELLO", "{\"versions\":[-1],"
                              "\"alpn\":[\"dct3-link/1\"],"
                              "\"capabilities\":[\"voice\"]}");
    must_reject_body("HELLO", "{\"versions\":[1],"
                              "\"alpn\":[\"dct3-link/2\"],"
                              "\"capabilities\":[\"voice\"]}");
    must_reject_body("HELLO", "{\"versions\":[1],\"alpn\":[],"
                              "\"capabilities\":[\"voice\"]}");
    must_reject_body("HELLO", "{\"versions\":[1],"
                              "\"alpn\":[\"dct3-link/1\"],"
                              "\"capabilities\":[\"voice\",\"pager\"]}");
    must_reject_body("HELLO", "{\"versions\":[1],"
                              "\"alpn\":[\"dct3-link/1\"],"
                              "\"capabilities\":\"voice\"}");

    /* ENROLL / AUTH shapes and proof length. */
    must_reject_body("ENROLL", "{\"invitation\":\"\"}");
    must_reject_body("ENROLL", "{\"invitation\":\"has space\"}");
    must_reject_body("AUTH", "{\"credential_id\":\"cred-01\","
                             "\"proof\":\"YQ==\"}");
    must_reject_body("AUTH", "{\"credential_id\":\"cred-01\","
                             "\"proof\":\"!!!\"}");
    must_reject_body("AUTH", "{\"credential_id\":\"bad id\","
                             "\"proof\":\""
                             "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA="
                             "\"}");

    /* WELCOME bounds (session must be nonzero). */
    must_reject_body("WELCOME", "{\"device_id\":\"dev-01\","
                                "\"extension\":\"7001\","
                                "\"session_generation\":\"0\","
                                "\"lease_seconds\":90,"
                                "\"capabilities_granted\":[\"voice\"]}");
    must_reject_body("WELCOME", "{\"device_id\":\"dev-01\","
                                "\"extension\":\"\","
                                "\"session_generation\":\"9\","
                                "\"lease_seconds\":90,"
                                "\"capabilities_granted\":[\"voice\"]}");
    must_reject_body("WELCOME", "{\"device_id\":\"dev-01\","
                                "\"extension\":\"7001\","
                                "\"session_generation\":\"9\","
                                "\"lease_seconds\":0,"
                                "\"capabilities_granted\":[\"voice\"]}");
    must_reject_body("WELCOME", "{\"device_id\":\"dev-01\","
                                "\"extension\":\"7001\","
                                "\"session_generation\":\"9\","
                                "\"lease_seconds\":86401,"
                                "\"capabilities_granted\":[\"voice\"]}");
    must_reject_body("WELCOME", "{\"device_id\":\"dev-01\","
                                "\"extension\":\"7001\","
                                "\"session_generation\":\"9\","
                                "\"lease_seconds\":\"90\","
                                "\"capabilities_granted\":[\"voice\"]}");
    must_reject_body("WELCOME", "{\"device_id\":\"dev-01\","
                                "\"extension\":\"7001\","
                                "\"session_generation\":\"9\","
                                "\"lease_seconds\":90,"
                                "\"capabilities_granted\":[\"voice\","
                                "\"pager\"]}");

    /* REGISTERED mirrors the WELCOME generation/lease rules. */
    must_reject_body("REGISTERED", "{\"session_generation\":\"0\","
                                   "\"lease_seconds\":90,"
                                   "\"services_granted\":[\"voice\"]}");
    must_reject_body("REGISTERED", "{\"session_generation\":\"9\","
                                   "\"lease_seconds\":86401,"
                                   "\"services_granted\":[\"voice\"]}");

    /* PRESENCE status vocabulary. */
    must_reject_body("PRESENCE", "{\"status\":\"idle\","
                                 "\"machine_epoch\":\"6\"}");

    /* Call signalling shapes. */
    must_reject_body("CALL_ORIGINATE", "{\"destination\":\"\"}");
    must_reject_body("CALL_ORIGINATE",
                     "{\"destination\":\"1234567890123456789012345\"}");
    must_reject_body("CALL_ORIGINATE", "{\"destination\":\"+700002\"}");
    must_reject_body("CALL_ORIGINATE", "{\"destination\":700002}");
    must_reject_body("CALL_STATUS",
                     "{\"call_id\":\""
                     "0123456789abcdef0123456789abcdef\","
                     "\"progress\":\"held\"}");
    must_reject_body("CALL_STATUS",
                     "{\"call_id\":\"short\",\"progress\":\"ringing\"}");
    must_reject_body("CALL_CLEAR",
                     "{\"call_id\":\""
                     "0123456789abcdef0123456789abcdef\","
                     "\"origin\":\"radio\",\"gsm_cause\":16}");
    must_reject_body("CALL_CLEAR",
                     "{\"call_id\":\""
                     "0123456789abcdef0123456789abcdef\","
                     "\"origin\":\"handset\",\"gsm_cause\":18}");
    must_reject_body("CALL_CLEAR",
                     "{\"call_id\":\""
                     "0123456789abcdef0123456789abcdef\","
                     "\"origin\":\"handset\",\"gsm_cause\":\"16\"}");

    /* PAGE: tolerates service only when exactly voice; nothing else. */
    {
        GsmLinkWireMsg msg;
        char five[512];
        strcpy(five, "{\"call_id\":\""
                     "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\","
                     "\"request_id\":\""
                     "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb\","
                     "\"for_session\":\"11\",\"expiry\":\"99\","
                     "\"min_machine_generation\":\"3\"}");
        assert(parse_doc(envelope("PAGE", T_OP, "42", "7", five), &msg));
        assert(msg.type == GSM_LINK_WIRE_PAGE);
        assert(msg.body.page.for_session == 11u);
    }
    must_reject_body("PAGE", "{\"service\":\"sms\","
                             "\"call_id\":\""
                             "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\","
                             "\"request_id\":\""
                             "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb\","
                             "\"for_session\":\"11\",\"expiry\":\"99\","
                             "\"min_machine_generation\":\"3\"}");
    must_reject_body("PAGE", "{\"service\":\"voice\","
                             "\"call_id\":\""
                             "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\","
                             "\"request_id\":\""
                             "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb\","
                             "\"for_session\":\"11\",\"expiry\":99,"
                             "\"min_machine_generation\":\"3\"}");
    must_reject_body("PAGE_CANCEL",
                     "{\"request_id\":\"short\",\"reason\":\"busy\"}");
    must_reject_body("PAGE_CANCEL",
                     "{\"request_id\":\""
                     "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb\","
                     "\"reason\":\"bogus\"}");

    /* ERROR code vocabulary and retryable bit. */
    must_reject_body("ERROR",
                     "{\"code\":\"offline\",\"retryable\":0}");
    must_reject_body("ERROR", "{\"code\":\"busy\",\"retryable\":2}");
    must_reject_body("ERROR", "{\"code\":\"busy\",\"retryable\":\"1\"}");

    puts("wire: field rejects ok");
}

/* ---- generation ranges (schema sections 3 and 6) ------------------ */

static void test_generations(void)
{
    GsmLinkWireMsg msg;

    /* Full-range session values ride the envelope. */
    assert(parse_doc(envelope("CALL_ORIGINATE", T_OP,
                              "18446744073709551615", "7",
                              "{\"destination\":\"700002\"}"), &msg));
    assert(msg.session_generation == UINT64_MAX);
    assert(parse_doc(envelope("CALL_ORIGINATE", T_OP, "0", "0",
                              "{\"destination\":\"700002\"}"), &msg));
    assert(msg.session_generation == 0u && msg.machine_epoch == 0u);

    /* Out of range, overlong, empty, and non-digit generations. */
    must_reject(envelope("CALL_ORIGINATE", T_OP, "18446744073709551616",
                         "7", "{\"destination\":\"700002\"}"));
    must_reject(envelope("CALL_ORIGINATE", T_OP, "123456789012345678901",
                         "7", "{\"destination\":\"700002\"}"));
    must_reject(envelope("CALL_ORIGINATE", T_OP, "", "7",
                         "{\"destination\":\"700002\"}"));
    must_reject(envelope("CALL_ORIGINATE", T_OP, "4a", "7",
                         "{\"destination\":\"700002\"}"));
    /* Generation strings are plain decimal-u64: leading zeros are
     * tolerated here (unlike the bare-integer fields). */
    assert(parse_doc(envelope("CALL_ORIGINATE", T_OP, "42", "07",
                              "{\"destination\":\"700002\"}"), &msg));
    assert(msg.machine_epoch == 7u);
    must_reject_body("REGISTER",
                     "{\"machine_epoch\":\"18446744073709551616\","
                     "\"services\":[\"voice\"]}");
    must_reject_body("PRESENCE", "{\"status\":\"registered\","
                                 "\"machine_epoch\":\"\"}");

    puts("wire: generation ranges ok");
}

/* ---- datagrams (schema section 5) --------------------------------- */

static void datagram_roundtrip(GsmLinkWireFrameKind kind,
                               GsmLinkWireDirection dir,
                               unsigned payload_len)
{
    GsmLinkWireDatagram in, out;
    static uint8_t frame[GSM_LINK_WIRE_DATAGRAM_MAX];
    static uint8_t speech[33];
    unsigned i, n;

    for (i = 0u; i < 33u; ++i)
        speech[i] = (uint8_t)(i + 1u);
    memset(&in, 0, sizeof in);
    in.kind = kind;
    in.direction = dir;
    in.media_epoch = 5u;
    for (i = 0u; i < 16u; ++i)
        in.call_id[i] = (uint8_t)(i + 1u);
    in.sender_session = 42u;
    in.sequence = 7u;
    in.timestamp = 8000u;
    in.payload = speech;
    in.payload_len = payload_len;
    n = gsm_link_wire_pack_datagram(&in, frame, sizeof frame);
    assert(n == GSM_LINK_WIRE_DATAGRAM_HEADER + payload_len);
    assert(gsm_link_wire_unpack_datagram(frame, n, &out));
    assert(out.kind == kind);
    assert(out.direction == dir);
    assert(out.media_epoch == 5u);
    assert(memcmp(out.call_id, in.call_id, 16u) == 0);
    assert(out.sender_session == 42u);
    assert(out.sequence == 7u);
    assert(out.timestamp == 8000u);
    assert(out.payload_len == payload_len);
    assert(out.payload == frame + GSM_LINK_WIRE_DATAGRAM_HEADER);
    if (payload_len > 0u)
        assert(memcmp(out.payload, speech, payload_len) == 0);
}

static void test_datagrams(void)
{
    GsmLinkWireDatagram dg, out;
    static uint8_t frame[GSM_LINK_WIRE_DATAGRAM_MAX];
    static uint8_t speech[33];
    unsigned i, n;

    datagram_roundtrip(GSM_LINK_WIRE_FRAME_SPEECH, GSM_LINK_WIRE_DIR_UPLINK,
                       33u);
    datagram_roundtrip(GSM_LINK_WIRE_FRAME_SPEECH,
                       GSM_LINK_WIRE_DIR_DOWNLINK, 33u);
    datagram_roundtrip(GSM_LINK_WIRE_FRAME_SID, GSM_LINK_WIRE_DIR_UPLINK, 0u);
    datagram_roundtrip(GSM_LINK_WIRE_FRAME_ERASURE,
                       GSM_LINK_WIRE_DIR_DOWNLINK, 0u);
    datagram_roundtrip(GSM_LINK_WIRE_FRAME_NO_DATA,
                       GSM_LINK_WIRE_DIR_UPLINK, 0u);

    /* Unpack rejects: version, kind, direction, epoch, call id,
     * length, and payload-length agreement. */
    for (i = 0u; i < 16u; ++i)
        dg.call_id[i] = (uint8_t)(i + 1u);
    dg.kind = GSM_LINK_WIRE_FRAME_SPEECH;
    dg.direction = GSM_LINK_WIRE_DIR_UPLINK;
    dg.media_epoch = 5u;
    dg.sender_session = 42u;
    dg.sequence = 7u;
    dg.timestamp = 8000u;
    for (i = 0u; i < 33u; ++i)
        speech[i] = (uint8_t)i;
    dg.payload = speech;
    dg.payload_len = 33u;
    n = gsm_link_wire_pack_datagram(&dg, frame, sizeof frame);
    assert(n == GSM_LINK_WIRE_DATAGRAM_MAX);

    frame[0] = 2u;
    assert(!gsm_link_wire_unpack_datagram(frame, n, &out));
    frame[0] = 1u;
    frame[1] = 0u;
    assert(!gsm_link_wire_unpack_datagram(frame, n, &out));
    frame[1] = 5u;
    assert(!gsm_link_wire_unpack_datagram(frame, n, &out));
    frame[1] = 1u;
    frame[2] = 2u;
    assert(!gsm_link_wire_unpack_datagram(frame, n, &out));
    frame[2] = 0u;
    frame[3] = 0u;
    assert(!gsm_link_wire_unpack_datagram(frame, n, &out));
    frame[3] = 33u;
    assert(!gsm_link_wire_unpack_datagram(frame, 41u, &out));
    assert(!gsm_link_wire_unpack_datagram(frame, 0u, &out));
    frame[3] = 33u;
    assert(!gsm_link_wire_unpack_datagram(frame,
                                          GSM_LINK_WIRE_DATAGRAM_HEADER,
                                          &out));
    memset(frame + 8u, 0u, 16u);
    assert(!gsm_link_wire_unpack_datagram(frame, n, &out));
    frame[8] = 9u;
    frame[4] = frame[5] = frame[6] = frame[7] = 0u;
    assert(!gsm_link_wire_unpack_datagram(frame, n, &out));
    frame[4] = 0u;
    frame[5] = 0u;
    frame[6] = 0u;
    frame[7] = 5u;
    assert(gsm_link_wire_unpack_datagram(frame, n, &out));
    assert(!gsm_link_wire_unpack_datagram(NULL, n, &out));
    assert(!gsm_link_wire_unpack_datagram(frame, n, NULL));

    /* Pack rejects mirror the same rules. */
    dg.kind = GSM_LINK_WIRE_FRAME_RESERVED;
    assert(gsm_link_wire_pack_datagram(&dg, frame, sizeof frame) == 0u);
    dg.kind = (GsmLinkWireFrameKind)5;
    assert(gsm_link_wire_pack_datagram(&dg, frame, sizeof frame) == 0u);
    dg.kind = GSM_LINK_WIRE_FRAME_SPEECH;
    dg.direction = (GsmLinkWireDirection)2;
    assert(gsm_link_wire_pack_datagram(&dg, frame, sizeof frame) == 0u);
    dg.direction = GSM_LINK_WIRE_DIR_UPLINK;
    dg.media_epoch = 0u;
    assert(gsm_link_wire_pack_datagram(&dg, frame, sizeof frame) == 0u);
    dg.media_epoch = 5u;
    memset(dg.call_id, 0u, 16u);
    assert(gsm_link_wire_pack_datagram(&dg, frame, sizeof frame) == 0u);
    dg.call_id[0] = 1u;
    dg.payload_len = 0u;
    assert(gsm_link_wire_pack_datagram(&dg, frame, sizeof frame) == 0u);
    dg.payload = NULL;
    assert(gsm_link_wire_pack_datagram(&dg, frame, sizeof frame) == 0u);
    dg.payload = speech;
    dg.payload_len = 33u;
    dg.kind = GSM_LINK_WIRE_FRAME_SID;
    assert(gsm_link_wire_pack_datagram(&dg, frame, sizeof frame) == 0u);
    dg.kind = GSM_LINK_WIRE_FRAME_SPEECH;
    assert(gsm_link_wire_pack_datagram(&dg, frame, 72u) == 0u);
    assert(gsm_link_wire_pack_datagram(NULL, frame, sizeof frame) == 0u);
    assert(gsm_link_wire_pack_datagram(&dg, NULL, sizeof frame) == 0u);

    puts("wire: datagrams ok");
}

/* ---- GSM cause mapping, section 7, both directions ----------------- */

static void test_cause_mapping(void)
{
    int wo = -1;
    unsigned wc = 99u;

    /* Local observation to wire (origin stays separate from cause). */
    assert(gsm_link_wire_origin_from_local(1, 16u, &wo, &wc));
    assert(wo == GSM_LINK_WIRE_ORIGIN_HANDSET && wc == 16u);
    assert(gsm_link_wire_origin_from_local(1, 17u, &wo, &wc));
    assert(wo == GSM_LINK_WIRE_ORIGIN_HANDSET && wc == 17u);
    assert(!gsm_link_wire_origin_from_local(1, 0u, &wo, &wc));
    assert(wo == GSM_LINK_WIRE_ORIGIN_UNKNOWN && wc == 0u);
    assert(!gsm_link_wire_origin_from_local(1, 19u, &wo, &wc));

    assert(gsm_link_wire_origin_from_local(4, 19u, &wo, &wc));
    assert(wo == GSM_LINK_WIRE_ORIGIN_TIMEOUT && wc == 19u);
    assert(!gsm_link_wire_origin_from_local(4, 16u, &wo, &wc));

    assert(gsm_link_wire_origin_from_local(2, 0u, &wo, &wc));
    assert(wo == GSM_LINK_WIRE_ORIGIN_NETWORK && wc == 0u);
    assert(gsm_link_wire_origin_from_local(2, 16u, &wo, &wc));
    assert(wo == GSM_LINK_WIRE_ORIGIN_NETWORK && wc == 16u);
    assert(!gsm_link_wire_origin_from_local(2, 17u, &wo, &wc));

    assert(gsm_link_wire_origin_from_local(5, 0u, &wo, &wc));
    assert(wo == GSM_LINK_WIRE_ORIGIN_HANDSET && wc == 0u);
    assert(!gsm_link_wire_origin_from_local(5, 16u, &wo, &wc));

    assert(gsm_link_wire_origin_from_local(6, 0u, &wo, &wc));
    assert(wo == GSM_LINK_WIRE_ORIGIN_NETWORK && wc == 0u);
    assert(!gsm_link_wire_origin_from_local(6, 1u, &wo, &wc));

    assert(!gsm_link_wire_origin_from_local(0, 0u, &wo, &wc));
    assert(wo == GSM_LINK_WIRE_ORIGIN_UNKNOWN && wc == 0u);
    assert(!gsm_link_wire_origin_from_local(7, 0u, &wo, &wc));
    assert(!gsm_link_wire_origin_from_local(99, 16u, &wo, &wc));
    assert(!gsm_link_wire_origin_from_local(1, 16u, NULL, &wc));
    assert(!gsm_link_wire_origin_from_local(1, 16u, &wo, NULL));

    /* Wire reason back to the local clearing.  Total: only
     * handset+17 (busy) and timeout+19 (no answer) map away from
     * normal; everything else clears as normal (cause 16). */
    assert(gsm_link_wire_cause_to_local(GSM_LINK_WIRE_ORIGIN_HANDSET, 17u) ==
           17u);
    assert(gsm_link_wire_cause_to_local(GSM_LINK_WIRE_ORIGIN_TIMEOUT, 19u) ==
           19u);
    assert(gsm_link_wire_cause_to_local(GSM_LINK_WIRE_ORIGIN_HANDSET, 16u) ==
           16u);
    assert(gsm_link_wire_cause_to_local(GSM_LINK_WIRE_ORIGIN_HANDSET, 0u) ==
           16u);
    assert(gsm_link_wire_cause_to_local(GSM_LINK_WIRE_ORIGIN_NETWORK, 0u) ==
           16u);
    assert(gsm_link_wire_cause_to_local(GSM_LINK_WIRE_ORIGIN_NETWORK, 16u) ==
           16u);
    assert(gsm_link_wire_cause_to_local(GSM_LINK_WIRE_ORIGIN_TIMEOUT, 0u) ==
           16u);
    assert(gsm_link_wire_cause_to_local(GSM_LINK_WIRE_ORIGIN_UNKNOWN, 0u) ==
           16u);
    assert(gsm_link_wire_cause_to_local(GSM_LINK_WIRE_ORIGIN_HANDSET, 19u) ==
           16u);
    assert(gsm_link_wire_cause_to_local(99, 99u) == 16u);

    puts("wire: cause mapping ok");
}

/* ---- build-time bounds; capability policy belongs to each owner --- */

static void test_build_rejects(void)
{
    GsmLinkWireMsg in, out;
    static uint8_t frame[GSM_LINK_WIRE_MAX_RECORD + 4u];

    /* HELLO build requires versions and client-only capabilities. */
    base_msg(&in, GSM_LINK_WIRE_HELLO);
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);
    in.body.hello.versions[0] = 1u;
    in.body.hello.version_count = 1u;
    in.body.hello.capabilities =
        (unsigned)(GSM_LINK_WIRE_CAP_VOICE | GSM_LINK_WIRE_CAP_SMS);
    assert(gsm_link_wire_build(&in, frame, sizeof frame) > 4u);
    assert(!(GSM_LINK_WIRE_CLIENT_CAPABILITIES &
             (GSM_LINK_WIRE_CAP_SMS | GSM_LINK_WIRE_CAP_SLEEP)));
    in.body.hello.capabilities |= GSM_LINK_WIRE_CAP_SLEEP;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);
    in.body.hello.capabilities = (unsigned)GSM_LINK_WIRE_CAP_VOICE;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) > 4u);

    /* ... while the parser still accepts the wider known vocabulary. */
    {
        GsmLinkWireMsg out;
        assert(parse_doc(envelope("HELLO", T_OP, "42", "7",
                                  "{\"versions\":[1],"
                                  "\"alpn\":[\"dct3-link/1\"],"
                                  "\"capabilities\":[\"voice\",\"sms\"]}"),
                         &out));
        assert(out.body.hello.capabilities ==
               (unsigned)(GSM_LINK_WIRE_CAP_VOICE | GSM_LINK_WIRE_CAP_SMS));
    }

    /* REGISTER can negotiate SMS; media and sleep are not services. */
    base_msg(&in, GSM_LINK_WIRE_REGISTER);
    in.body.reg.machine_epoch = 5u;
    in.body.reg.services =
        (unsigned)(GSM_LINK_WIRE_CAP_VOICE | GSM_LINK_WIRE_CAP_MEDIA_FR);
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);
    in.body.reg.services = GSM_LINK_WIRE_CAP_VOICE | GSM_LINK_WIRE_CAP_SMS;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) > 4u);

    /* A durable delivery attempt is distinct from its confirmation. */
    base_msg(&in, GSM_LINK_WIRE_SMS_RESULT);
    in.body.sms_result.outcome = GSM_LINK_WIRE_SMS_DELIVERING;
    in.body.sms_result.has_tpdu = in.body.sms_result.has_cursor = 1;
    strcpy(in.body.sms_result.tpdu_b64, "YQ==");
    in.body.sms_result.cursor = 9u;
    in.body.sms_result.has_attempt = in.body.sms_result.has_expires = 1;
    strcpy(in.body.sms_result.attempt_id, T_OP);
    in.body.sms_result.expires_utc_ms = UINT64_C(1795800000000);
    in.body.sms_result.has_remaining = in.body.sms_result.has_fetch = 1;
    in.body.sms_result.remaining_ms = 60000u;
    strcpy(in.body.sms_result.fetch_id, T_OP);
    roundtrip(&in, &out);
    assert(out.body.sms_result.has_attempt && out.body.sms_result.has_expires);
    assert(!strcmp(out.body.sms_result.attempt_id, T_OP));
    assert(out.body.sms_result.expires_utc_ms == UINT64_C(1795800000000));
    assert(out.body.sms_result.has_remaining && out.body.sms_result.remaining_ms == 60000u);
    assert(out.body.sms_result.has_fetch && !strcmp(out.body.sms_result.fetch_id, T_OP));
    in.body.sms_result.confirmed = 1;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);
    base_msg(&in, GSM_LINK_WIRE_SMS_RESULT);
    in.body.sms_result.outcome = GSM_LINK_WIRE_SMS_HANDSET_ACKED;
    in.body.sms_result.has_attempt = in.body.sms_result.confirmed = 1;
    strcpy(in.body.sms_result.attempt_id, T_OP);
    in.body.sms_result.has_rp_cause = 1;
    roundtrip(&in, &out);
    assert(out.body.sms_result.confirmed && out.body.sms_result.has_rp_cause);
    assert(out.body.sms_result.rp_cause == 0u);
    in.body.sms_result.rp_cause = 22u;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);
    in.body.sms_result.outcome = GSM_LINK_WIRE_SMS_FAILED;
    in.body.sms_result.rp_cause = 128u;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);
    in.body.sms_result.rp_cause = 22u;
    roundtrip(&in, &out);
    in.body.sms_result.has_attempt = 0;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);
    must_reject_body("SMS_RESULT", "{\"outcome\":\"handset-acked\",\"confirmed\":1}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"failed\",\"rp_cause\":22}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"waiting\",\"remaining_ms\":\"60000\"}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"waiting\",\"fetch_id\":\"0123456789abcdef0123456789abcdef\"}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"handset-acked\",\"attempt_id\":\"0123456789abcdef0123456789abcdef\",\"rp_cause\":22}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"failed\",\"attempt_id\":\"0123456789abcdef0123456789abcdef\",\"rp_cause\":128}");
    must_reject_body("SMS_RESULT", "{\"outcome\":\"waiting\",\"attempt_id\":\"0123456789ABCDEF0123456789ABCDEF\"}");
    base_msg(&in, GSM_LINK_WIRE_SMS_QUERY);
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_SMS_QUERY);
    must_reject_body("SMS_QUERY", "{\"cursor\":\"1\"}");
    base_msg(&in, GSM_LINK_WIRE_SMS_MEMORY_AVAILABLE);
    roundtrip(&in, &out);
    assert(out.type == GSM_LINK_WIRE_SMS_MEMORY_AVAILABLE && !strcmp(out.op_id, in.op_id));
    must_reject_body("SMS_MEMORY_AVAILABLE", "{\"recipient\":\"device-b\"}");
    must_reject_body("SMS_MEMORY_AVAILABLE", "{\"tpdu_base64\":\"BgA=\"}");

    /* Field validity is enforced on build as well as parse. */
    base_msg(&in, GSM_LINK_WIRE_CALL_ORIGINATE);
    strcpy(in.body.originate.destination, "abc");
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);
    base_msg(&in, GSM_LINK_WIRE_CALL_STATUS);
    memcpy(in.body.status.call_id, T_CALL, sizeof in.body.status.call_id);
    in.body.status.progress = GSM_LINK_WIRE_PROGRESS_NONE;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);
    base_msg(&in, GSM_LINK_WIRE_CALL_CLEAR);
    memcpy(in.body.clear.call_id, T_CALL, sizeof in.body.clear.call_id);
    in.body.clear.origin = GSM_LINK_WIRE_ORIGIN_HANDSET;
    in.body.clear.gsm_cause = 18u;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);
    base_msg(&in, GSM_LINK_WIRE_ERROR);
    in.body.error.has_op_id = 1;
    in.body.error.code = GSM_LINK_WIRE_BUSY;
    in.body.error.retry = 2;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);

    /* Envelope validity: op_id mandatory except ERROR, hex-checked. */
    base_msg(&in, GSM_LINK_WIRE_PRESENCE);
    in.has_op_id = 0;
    in.body.presence.status = GSM_LINK_WIRE_PRESENCE_REGISTERED;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);
    base_msg(&in, GSM_LINK_WIRE_PRESENCE);
    memcpy(in.op_id, "0123456789ABCDEF0123456789ABCDEF", 33u);
    in.body.presence.status = GSM_LINK_WIRE_PRESENCE_REGISTERED;
    assert(gsm_link_wire_build(&in, frame, sizeof frame) == 0u);

    /* Degenerate build calls. */
    base_msg(&in, GSM_LINK_WIRE_PRESENCE);
    in.body.presence.status = GSM_LINK_WIRE_PRESENCE_REGISTERED;
    assert(gsm_link_wire_build(&in, frame, 4u) == 0u);
    assert(gsm_link_wire_build(NULL, frame, sizeof frame) == 0u);
    assert(gsm_link_wire_build(&in, NULL, sizeof frame) == 0u);
    assert(!gsm_link_wire_parse(NULL, 10u, &in));
    {
        GsmLinkWireMsg out;
        static uint8_t fr[8];
        assert(!gsm_link_wire_parse(fr, 0u, &out));
        assert(!gsm_link_wire_parse(fr, sizeof fr, NULL));
    }

    puts("wire: build rejects ok");
}

int main(void)
{
    test_helpers();
    test_name_tables();
    test_roundtrips();
    test_sms_shapes();
    test_base64_encode();
    test_framing();
    test_structural();
    test_envelope();
    test_fields();
    test_generations();
    test_datagrams();
    test_cause_mapping();
    test_build_rejects();
    puts("gsm_link_wire: ALL WIRE CHECKS PASSED");
    return 0;
}
