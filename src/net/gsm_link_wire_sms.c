/* SMS body codec; envelope/control/media stay in gsm_link_wire.c. */
#include "net/gsm_link_wire_internal.h"
#include <string.h>

static int parse_sms_outcome(const GsmLinkWireCursor *c, unsigned idx,
                             GsmLinkWireSmsOutcome *out)
{
    const char *p;
    size_t n;
    if (!gsm_link_wire_i_tok_span(c, idx, &p, &n) || c->toks[idx].type != JSMN_STRING)
        return 0;
    if (gsm_link_wire_i_streq_n("accepted", p, n)) {
        *out = GSM_LINK_WIRE_SMS_OUTCOME_ACCEPTED;
        return 1;
    }
    if (gsm_link_wire_i_streq_n("waiting", p, n)) {
        *out = GSM_LINK_WIRE_SMS_WAITING;
        return 1;
    }
    if (gsm_link_wire_i_streq_n("delivering", p, n)) {
        *out = GSM_LINK_WIRE_SMS_DELIVERING;
        return 1;
    }
    if (gsm_link_wire_i_streq_n("handset-acked", p, n)) {
        *out = GSM_LINK_WIRE_SMS_HANDSET_ACKED;
        return 1;
    }
    if (gsm_link_wire_i_streq_n("failed", p, n)) {
        *out = GSM_LINK_WIRE_SMS_FAILED;
        return 1;
    }
    if (gsm_link_wire_i_streq_n("expired", p, n)) {
        *out = GSM_LINK_WIRE_SMS_EXPIRED;
        return 1;
    }
    if (gsm_link_wire_i_streq_n("deferred", p, n)) {
        *out = GSM_LINK_WIRE_SMS_DEFERRED;
        return 1;
    }
    if (gsm_link_wire_i_streq_n("uncertain", p, n)) {
        *out = GSM_LINK_WIRE_SMS_UNCERTAIN;
        return 1;
    }
    return 0;
}

static int parse_body_sms_submit(const GsmLinkWireCursor *c, unsigned body,
                                 GsmLinkWireMsg *msg)
{
    static const char *keys[] = { "tpdu_base64" };
    int f;
    uint8_t decoded[GSM_LINK_WIRE_SMS_TPDU_MAX];
    int decoded_len;
    if (!gsm_link_wire_i_exact_keys(c, body, keys, 1u))
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "tpdu_base64", 11u);
    if (f < 0 || !gsm_link_wire_i_copy_string(c, (unsigned)f,
            msg->body.sms_submit.tpdu_b64, sizeof msg->body.sms_submit.tpdu_b64))
        return 0;
    decoded_len = gsm_link_wire_base64_decode(msg->body.sms_submit.tpdu_b64, decoded, sizeof decoded);
    if (decoded_len < 1 || decoded_len > (int)GSM_LINK_WIRE_SMS_TPDU_MAX)
        return 0;
    memset(decoded, 0, sizeof decoded);
    return 1;
}

static int parse_body_sms_accepted(const GsmLinkWireCursor *c, unsigned body,
                                   GsmLinkWireMsg *msg)
{
    (void)msg;
    if (!c || body >= c->count || c->toks[body].type != JSMN_OBJECT)
        return 0;
    /* SMS_ACCEPTED carries no body fields; the envelope op_id suffices. */
    return c->toks[body].size == 0;
}

static int parse_body_sms_fetch(const GsmLinkWireCursor *c, unsigned body,
                                GsmLinkWireMsg *msg)
{
    static const char *keys[] = { "cursor" };
    int f;
    if (!gsm_link_wire_i_exact_keys(c, body, keys, 1u))
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "cursor", 6u);
    if (f < 0 || !gsm_link_wire_i_parse_u64str(c, (unsigned)f, &msg->body.sms_fetch.cursor))
        return 0;
    return 1;
}

static int parse_body_sms_result(const GsmLinkWireCursor *c, unsigned body,
                                 GsmLinkWireMsg *msg)
{
    const char *keys[10] = {"outcome"};
    unsigned count = 1u;
    int f;
    uint8_t decoded[GSM_LINK_WIRE_SMS_TPDU_MAX];

    if (!c || body >= c->count || c->toks[body].type != JSMN_OBJECT)
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "outcome", 7u);
    if (f < 0 ||
        !parse_sms_outcome(c, (unsigned)f, &msg->body.sms_result.outcome))
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "tpdu_base64", 11u);
    if (f >= 0) {
        if (!gsm_link_wire_i_copy_string(c,(unsigned)f,msg->body.sms_result.tpdu_b64,
                sizeof msg->body.sms_result.tpdu_b64) ||
            gsm_link_wire_base64_decode(msg->body.sms_result.tpdu_b64,decoded,sizeof decoded) < 1) return 0;
        memset(decoded,0,sizeof decoded);
        keys[count++]="tpdu_base64";
        msg->body.sms_result.has_tpdu=1;
    }
    f = gsm_link_wire_i_obj_find(c, body, "cursor", 6u);
    if (f >= 0) {
        if (!gsm_link_wire_i_parse_u64str(c,(unsigned)f,&msg->body.sms_result.cursor)) return 0;
        keys[count++]="cursor"; msg->body.sms_result.has_cursor=1;
    }
    if (msg->body.sms_result.has_tpdu != msg->body.sms_result.has_cursor) return 0;
    f = gsm_link_wire_i_obj_find(c,body,"attempt_id",10u);
    if (f >= 0) {
        if (!gsm_link_wire_i_copy_hex32z(c,(unsigned)f,msg->body.sms_result.attempt_id)) return 0;
        keys[count++]="attempt_id"; msg->body.sms_result.has_attempt=1;
    }
    f = gsm_link_wire_i_obj_find(c,body,"confirmed",9u);
    if (f >= 0) {
        if (!gsm_link_wire_i_parse_retry01(c,(unsigned)f,&msg->body.sms_result.confirmed) ||
            msg->body.sms_result.confirmed != 1 || !msg->body.sms_result.has_attempt ||
            msg->body.sms_result.has_tpdu) return 0;
        keys[count++]="confirmed";
    }
    f = gsm_link_wire_i_obj_find(c,body,"expires_utc_ms",14u);
    if (f >= 0) {
        if (!gsm_link_wire_i_parse_u64str(c,(unsigned)f,&msg->body.sms_result.expires_utc_ms) ||
            !msg->body.sms_result.has_tpdu || !msg->body.sms_result.has_attempt) return 0;
        keys[count++]="expires_utc_ms"; msg->body.sms_result.has_expires=1;
    }
    f = gsm_link_wire_i_obj_find(c,body,"remaining_ms",12u);
    if (f>=0) {
        if (!gsm_link_wire_i_parse_u64str(c,(unsigned)f,&msg->body.sms_result.remaining_ms) ||
            !msg->body.sms_result.has_tpdu || !msg->body.sms_result.has_attempt ||
            !msg->body.sms_result.has_expires) return 0;
        keys[count++]="remaining_ms"; msg->body.sms_result.has_remaining=1;
    }
    f = gsm_link_wire_i_obj_find(c,body,"fetch_id",8u);
    if (f>=0) {
        if (!gsm_link_wire_i_copy_hex32z(c,(unsigned)f,msg->body.sms_result.fetch_id) ||
            !msg->body.sms_result.has_remaining) return 0;
        keys[count++]="fetch_id"; msg->body.sms_result.has_fetch=1;
    }
    f = gsm_link_wire_i_obj_find(c,body,"rp_cause",8u);
    if (f >= 0) {
        const char *p; size_t n; unsigned value=0u;
        if (!gsm_link_wire_i_tok_span(c,(unsigned)f,&p,&n) || c->toks[f].type != JSMN_PRIMITIVE ||
            !n || n>3u || (n>1u && p[0]=='0')) return 0;
        for (size_t i=0;i<n;++i) {
            if (p[i]<'0' || p[i]>'9') return 0;
            value=value*10u+(unsigned)(p[i]-'0');
        }
        if (value>127u || !msg->body.sms_result.has_attempt ||
            (msg->body.sms_result.outcome==GSM_LINK_WIRE_SMS_HANDSET_ACKED && value)) return 0;
        keys[count++]="rp_cause"; msg->body.sms_result.has_rp_cause=1;
        msg->body.sms_result.rp_cause=value;
    }
    return gsm_link_wire_i_exact_keys(c,body,keys,count);
}

/* Server-to-client SMS answers (built only by the relay). */
static const char *w_sms_outcome(GsmLinkWireSmsOutcome outcome)
{
    switch (outcome) {
    case GSM_LINK_WIRE_SMS_OUTCOME_ACCEPTED:
        return "accepted";
    case GSM_LINK_WIRE_SMS_WAITING:
        return "waiting";
    case GSM_LINK_WIRE_SMS_DELIVERING:
        return "delivering";
    case GSM_LINK_WIRE_SMS_HANDSET_ACKED:
        return "handset-acked";
    case GSM_LINK_WIRE_SMS_FAILED:
        return "failed";
    case GSM_LINK_WIRE_SMS_EXPIRED:
        return "expired";
    case GSM_LINK_WIRE_SMS_DEFERRED:
        return "deferred";
    case GSM_LINK_WIRE_SMS_UNCERTAIN:
        return "uncertain";
    default:
        return NULL;
    }
}

static int emit_body_sms_accepted(GsmLinkWireOut *w,
                                  const GsmLinkWireMsg *msg)
{
    (void)msg;
    /* No body fields; the envelope op_id suffices. */
    gsm_link_wire_i_w_puts(w, "{}");
    return w->ok;
}

static int emit_body_sms_submit(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    uint8_t decoded[GSM_LINK_WIRE_SMS_TPDU_MAX];
    if (gsm_link_wire_base64_decode(msg->body.sms_submit.tpdu_b64,decoded,sizeof decoded)<1)
        return 0;
    gsm_link_wire_i_w_puts(w, "{\"tpdu_base64\":");
    gsm_link_wire_i_w_str(w, msg->body.sms_submit.tpdu_b64);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

static int emit_body_sms_fetch(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    gsm_link_wire_i_w_putc(w, '{');
    gsm_link_wire_i_w_qu64(w, "cursor", msg->body.sms_fetch.cursor);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

static int emit_body_sms_result(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    const char *name = w_sms_outcome(msg->body.sms_result.outcome);
    uint8_t decoded[GSM_LINK_WIRE_SMS_TPDU_MAX];
    if (!name || msg->body.sms_result.has_tpdu!=msg->body.sms_result.has_cursor)
        return 0;
    gsm_link_wire_i_w_puts(w, "{\"outcome\":");
    gsm_link_wire_i_w_str(w, name);
    if (msg->body.sms_result.has_tpdu) {
        if (gsm_link_wire_base64_decode(msg->body.sms_result.tpdu_b64,decoded,sizeof decoded)<1)
            return 0;
        gsm_link_wire_i_w_puts(w, ",\"tpdu_base64\":");
        gsm_link_wire_i_w_str(w, msg->body.sms_result.tpdu_b64);
        gsm_link_wire_i_w_putc(w, ',');
        gsm_link_wire_i_w_qu64(w, "cursor", msg->body.sms_result.cursor);
    }
    if (msg->body.sms_result.has_attempt) {
        if (!gsm_link_wire_i_w_valid_hex32(msg->body.sms_result.attempt_id)) return 0;
        gsm_link_wire_i_w_putc(w,',');
        gsm_link_wire_i_w_qstr(w,"attempt_id",msg->body.sms_result.attempt_id);
    }
    if (msg->body.sms_result.confirmed) {
        if (msg->body.sms_result.confirmed != 1 || !msg->body.sms_result.has_attempt ||
            msg->body.sms_result.has_tpdu) return 0;
        gsm_link_wire_i_w_puts(w,",\"confirmed\":1");
    }
    if (msg->body.sms_result.has_expires) {
        if (!msg->body.sms_result.has_attempt || !msg->body.sms_result.has_tpdu) return 0;
        gsm_link_wire_i_w_putc(w,',');
        gsm_link_wire_i_w_qu64(w,"expires_utc_ms",msg->body.sms_result.expires_utc_ms);
    }
    if (msg->body.sms_result.has_remaining) {
        if (!msg->body.sms_result.has_tpdu || !msg->body.sms_result.has_attempt ||
            !msg->body.sms_result.has_expires) return 0;
        gsm_link_wire_i_w_putc(w,',');
        gsm_link_wire_i_w_qu64(w,"remaining_ms",msg->body.sms_result.remaining_ms);
    }
    if (msg->body.sms_result.has_rp_cause) {
        if (!msg->body.sms_result.has_attempt || msg->body.sms_result.rp_cause>127u ||
            (msg->body.sms_result.outcome==GSM_LINK_WIRE_SMS_HANDSET_ACKED && msg->body.sms_result.rp_cause)) return 0;
        gsm_link_wire_i_w_putc(w,',');
        gsm_link_wire_i_w_uint_field(w,"rp_cause",msg->body.sms_result.rp_cause);
    }
    if (msg->body.sms_result.has_fetch) {
        if (!msg->body.sms_result.has_remaining ||
            !gsm_link_wire_i_w_valid_hex32(msg->body.sms_result.fetch_id)) return 0;
        gsm_link_wire_i_w_putc(w,',');
        gsm_link_wire_i_w_qstr(w,"fetch_id",msg->body.sms_result.fetch_id);
    }
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}


int gsm_link_wire_sms_parse(const GsmLinkWireCursor *c, unsigned body, GsmLinkWireMsg *m)
{
    switch (m->type) {
    case GSM_LINK_WIRE_SMS_SUBMIT: return parse_body_sms_submit(c,body,m);
    case GSM_LINK_WIRE_SMS_ACCEPTED:
    case GSM_LINK_WIRE_SMS_QUERY: return parse_body_sms_accepted(c,body,m);
    case GSM_LINK_WIRE_SMS_MEMORY_AVAILABLE: return parse_body_sms_accepted(c,body,m);
    case GSM_LINK_WIRE_SMS_FETCH: return parse_body_sms_fetch(c,body,m);
    case GSM_LINK_WIRE_SMS_RESULT: return parse_body_sms_result(c,body,m);
    default: return 0;
    }
}
int gsm_link_wire_sms_emit(GsmLinkWireOut *w, const GsmLinkWireMsg *m)
{
    switch (m->type) {
    case GSM_LINK_WIRE_SMS_SUBMIT: return emit_body_sms_submit(w,m);
    case GSM_LINK_WIRE_SMS_ACCEPTED:
    case GSM_LINK_WIRE_SMS_QUERY: return emit_body_sms_accepted(w,m);
    case GSM_LINK_WIRE_SMS_MEMORY_AVAILABLE: return emit_body_sms_accepted(w,m);
    case GSM_LINK_WIRE_SMS_FETCH: return emit_body_sms_fetch(w,m);
    case GSM_LINK_WIRE_SMS_RESULT: return emit_body_sms_result(w,m);
    default: return 0;
    }
}
