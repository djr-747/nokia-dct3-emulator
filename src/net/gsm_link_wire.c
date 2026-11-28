/* Internet handset link — typed wire schema (client side).
 *
 * Strict, allocation-free parsing and building for the contract in
 *. The JSON layer uses the
 * vendored jsmn tokenizer; every structural rule the schema requires
 * (duplicate keys, depth cap, exact key sets, field types, sizes,
 * UTF-8, generation ranges) is enforced here on top of it.
 */

#include "net/gsm_link_wire.h"

#include <stdlib.h>
#include <string.h>

#include "jsmn.h"
#include "net/gsm_link_wire_internal.h"

/* ---- small bounded helpers ---------------------------------------- */

/* Exact match of a NUL-terminated literal against an n-byte span
 * inside a larger buffer (the byte after the span is ordinary JSON,
 * never NUL, so only the literal's own terminator decides). */
int gsm_link_wire_i_streq_n(const char *a, const char *b, size_t n)
{
    size_t i;
    for (i = 0u; i < n; ++i) {
        if (a[i] == '\0')
            return 0;
        if (a[i] != b[i])
            return 0;
    }
    return a[n] == '\0';
}

static int is_hex_lower(char c)
{
    return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
}

static int is_digit(char c)
{
    return c >= '0' && c <= '9';
}

/* Strict UTF-8: rejects overlong forms, surrogates, >U+10FFFF and bad
 * continuation bytes.  NUL bytes are rejected (JSON strings cannot
 * carry them unescaped, and our fields never want them). */
static int utf8_valid(const char *s, size_t n)
{
    size_t i = 0u;
    while (i < n) {
        unsigned char c = (unsigned char)s[i];
        unsigned need, lo, hi;
        uint32_t cp;
        if (c < 0x80u) {
            if (c < 0x20u)
                return 0;
            ++i;
            continue;
        }
        if (c < 0xC2u)
            return 0;
        if (c < 0xE0u) {
            need = 1u;
            lo = 0x80u;
            hi = 0xBFu;
            cp = (uint32_t)(c & 0x1Fu);
        } else if (c < 0xF0u) {
            need = 2u;
            lo = (c == 0xE0u) ? 0xA0u : 0x80u;
            hi = (c == 0xEDu) ? 0x9Fu : 0xBFu;
            cp = (uint32_t)(c & 0x0Fu);
        } else if (c < 0xF5u) {
            need = 3u;
            lo = (c == 0xF0u) ? 0x90u : 0x80u;
            hi = (c == 0xF4u) ? 0x8Fu : 0xBFu;
            cp = (uint32_t)(c & 0x07u);
        } else {
            return 0;
        }
        if (i + need >= n)
            return 0;
        for (unsigned k = 1u; k <= need; ++k) {
            unsigned char d = (unsigned char)s[i + k];
            if (k == 1u && (d < lo || d > hi))
                return 0;
            if (k > 1u && (d < 0x80u || d > 0xBFu))
                return 0;
            cp = (cp << 6) | (uint32_t)(d & 0x3Fu);
        }
        if (cp > 0x10FFFFu)
            return 0;
        i += 1u + need;
    }
    return 1;
}

/* Standard-alphabet base64 validation (strict padding).  Decodes into
 * out (at most out_len bytes); returns the decoded length, or -1. */
static int base64_valid_decode(const char *s, size_t n, uint8_t *out,
                               unsigned out_len)
{
    static const signed char table[256] = {
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,62,-1,-1,-1,63,
        52,53,54,55,56,57,58,59,60,61,-1,-1,-1, 0,-1,-1,
        -1, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9,10,11,12,13,14,
        15,16,17,18,19,20,21,22,23,24,25,-1,-1,-1,-1,-1,
        -1,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,
        41,42,43,44,45,46,47,48,49,50,51,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1
    };
    unsigned out_at = 0u;
    size_t i = 0u;
    if (n == 0u || (n % 4u) != 0u)
        return -1;
    while (i < n) {
        unsigned v = 0u;
        int pad = 0;
        for (unsigned k = 0u; k < 4u; ++k) {
            unsigned char c = (unsigned char)s[i + k];
            if (c == '=') {
                ++pad;
                v <<= 6;
                continue;
            }
            if (pad > 0 || table[c] < 0)
                return -1;
            v = (v << 6) | (unsigned)table[c];
        }
        if (pad > 2 || (i + 4u < n && pad > 0))
            return -1;
        if (out_at + (unsigned)(3 - pad) > out_len)
            return -1;
        out[out_at++] = (uint8_t)((v >> 16) & 0xFFu);
        if (pad < 2)
            out[out_at++] = (uint8_t)((v >> 8) & 0xFFu);
        if (pad < 1)
            out[out_at++] = (uint8_t)(v & 0xFFu);
        i += 4u;
    }
    return (int)out_at;
}

/* Strict base64 decode for relay-side TPDU handling: returns the
 * decoded byte count, or -1 on any invalid character, padding or
 * overflow (same rules the SUBMIT parser enforces). */
int gsm_link_wire_base64_decode(const char *text, uint8_t *out,
                                unsigned out_cap)
{
    size_t n;

    if (!text || !out)
        return -1;
    n = strlen(text);
    if (n == 0u || n > 4u * ((unsigned)GSM_LINK_WIRE_SMS_TPDU_MAX + 2u) / 3u)
        return -1;
    return base64_valid_decode(text, n, out, out_cap);
}

/* Standard-alphabet base64 encode with padding.  Returns the
 * character count excluding the NUL, or -1 when the input length is
 * out of range (empty or above the SMS TPDU max) or the output,
 * including its NUL, does not fit. */
int gsm_link_wire_base64_encode(const uint8_t *in, size_t in_len,
                                char *out, size_t out_cap)
{
    static const char digits[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t need;
    size_t i, o;

    if (!in || !out || in_len < 1u || in_len > GSM_LINK_WIRE_SMS_TPDU_MAX)
        return -1;
    need = 4u * ((in_len + 2u) / 3u);
    if (need + 1u > out_cap)
        return -1;
    o = 0u;
    for (i = 0u; i < in_len; i += 3u) {
        unsigned a = in[i];
        unsigned b = (i + 1u < in_len) ? in[i + 1u] : 0u;
        unsigned c = (i + 2u < in_len) ? in[i + 2u] : 0u;
        unsigned rem = (unsigned)(in_len - i);

        out[o++] = digits[a >> 2];
        out[o++] = digits[((a & 3u) << 4) | (b >> 4)];
        out[o++] = (rem > 1u) ? digits[((b & 15u) << 2) | (c >> 6)] : '=';
        out[o++] = (rem > 2u) ? digits[c & 63u] : '=';
    }
    out[o] = '\0';
    return (int)o;
}

void gsm_link_wire_op_id(const uint8_t random16[16], char out_hex[33])
{
    static const char digits[] = "0123456789abcdef";
    for (unsigned i = 0u; i < 16u; ++i) {
        out_hex[2u * i] = digits[(random16[i] >> 4) & 0xFu];
        out_hex[2u * i + 1u] = digits[random16[i] & 0xFu];
    }
    out_hex[32] = '\0';
}

void gsm_link_wire_call_id(const uint8_t random16[16], char out_hex[33])
{
    gsm_link_wire_op_id(random16, out_hex);
}

int gsm_link_wire_parse_decimal_u64(const char *text, uint64_t *value)
{
    size_t n, i;
    uint64_t v = 0u;
    if (!text || !value)
        return 0;
    n = strlen(text);
    if (n == 0u || n > 20u)
        return 0;
    for (i = 0u; i < n; ++i) {
        unsigned d;
        if (!is_digit(text[i]))
            return 0;
        d = (unsigned)(text[i] - '0');
        if (v > (UINT64_MAX - d) / 10u)
            return 0;
        v = v * 10u + d;
    }
    *value = v;
    return 1;
}

void gsm_link_wire_render_decimal_u64(uint64_t value, char out[21])
{
    char tmp[21];
    unsigned n = 0u;
    if (value == 0u) {
        out[0] = '0';
        out[1] = '\0';
        return;
    }
    while (value > 0u && n < 20u) {
        tmp[n++] = (char)('0' + (value % 10u));
        value /= 10u;
    }
    for (unsigned i = 0u; i < n; ++i)
        out[i] = tmp[n - 1u - i];
    out[n] = '\0';
}

/* ---- strict JSON walk over jsmn tokens ---------------------------- */

#define GSM_LINK_WIRE_MAX_TOKENS 256u

/* Token span as (ptr,len) with UTF-8 already validated by the caller
 * for strings. */
int gsm_link_wire_i_tok_span(const GsmLinkWireCursor *c, unsigned idx,
                    const char **ptr, size_t *len)
{
    const jsmntok_t *t;
    if (!c || idx >= c->count || !ptr || !len)
        return 0;
    t = &c->toks[idx];
    if (t->start < 0 || t->end < t->start)
        return 0;
    *ptr = c->js + t->start;
    *len = (size_t)(t->end - t->start);
    return 1;
}

/* Object member lookup with duplicate detection: returns the value
 * token index, or -1 when the key is absent.  Fails closed (returns
 * -2) on duplicates or malformed structure.  Keys must be valid
 * UTF-8 (checked by the caller for the whole document up front). */
int gsm_link_wire_i_obj_find(const GsmLinkWireCursor *c, unsigned obj,
                    const char *key, size_t key_len)
{
    const jsmntok_t *t;
    unsigned i, at, found = 0u, found_at = 0u;
    if (!c || obj >= c->count || c->toks[obj].type != JSMN_OBJECT)
        return -2;
    t = c->toks;
    at = obj + 1u;
    for (i = 0u; i < (unsigned)t[obj].size; ++i) {
        const char *kp;
        size_t kl;
        unsigned v;
        if (at + 1u >= c->count || t[at].type != JSMN_STRING)
            return -2;
        kp = c->js + t[at].start;
        kl = (size_t)(t[at].end - t[at].start);
        v = at + 1u;
        /* Skip the whole value subtree to find the next key: a
         * container owns its children recursively. */
        {
            unsigned k = v;
            unsigned want = 1u;
            while (want > 0u) {
                if (k >= c->count)
                    return -2;
                --want;
                if (t[k].type == JSMN_OBJECT || t[k].type == JSMN_ARRAY)
                    want += (unsigned)t[k].size * (t[k].type == JSMN_OBJECT ? 2u : 1u);
                ++k;
            }
            at = k;
        }
        if (kl == key_len && memcmp(kp, key, kl) == 0) {
            if (found)
                return -2;
            found = 1u;
            found_at = v;
        }
    }
    return found ? (int)found_at : -1;
}

/* JSON escape sanity on a raw string span: jsmn already guarantees
 * well-formed escapes, so only surrogate halves (\uD800-\uDFFF) are
 * rejected here — they are never valid Unicode scalar values on this
 * wire (schema section 1 lists surrogates as must-reject). */
static int escapes_valid(const char *s, size_t n)
{
    size_t i = 0u;
    while (i < n) {
        unsigned v = 0u;
        if (s[i] != '\\') {
            ++i;
            continue;
        }
        if (i + 1u >= n || s[i + 1u] != 'u' || i + 5u >= n)
            return 1;
        for (unsigned k = 0u; k < 4u; ++k) {
            char h = s[i + 2u + k];
            v <<= 4;
            if (h >= '0' && h <= '9')
                v |= (unsigned)(h - '0');
            else if (h >= 'a' && h <= 'f')
                v |= (unsigned)(h - 'a' + 10);
            else if (h >= 'A' && h <= 'F')
                v |= (unsigned)(h - 'A' + 10);
            else
                return 0;
        }
        if (v >= 0xD800u && v <= 0xDFFFu)
            return 0;
        i += 6u;
    }
    return 1;
}

/* Validate every string token in the document is valid UTF-8 with no
 * surrogate escapes. */
static int document_strings_valid(const GsmLinkWireCursor *c)
{
    for (unsigned i = 0u; i < c->count; ++i) {
        if (c->toks[i].type == JSMN_STRING) {
            const char *p = c->js + c->toks[i].start;
            size_t n = (size_t)(c->toks[i].end - c->toks[i].start);
            if (!utf8_valid(p, n))
                return 0;
            if (!escapes_valid(p, n))
                return 0;
        }
    }
    return 1;
}

/* Compute nesting depth; fails when it exceeds the cap. */
static int depth_ok(const GsmLinkWireCursor *c, unsigned idx,
                    unsigned depth)
{
    const jsmntok_t *t;
    unsigned at, i;
    if (depth > GSM_LINK_WIRE_MAX_DEPTH)
        return 0;
    if (idx >= c->count)
        return 0;
    t = &c->toks[idx];
    if (t->type != JSMN_OBJECT && t->type != JSMN_ARRAY)
        return 1;
    at = idx + 1u;
    for (i = 0u; i < (unsigned)(t->type == JSMN_OBJECT ? t->size * 2u : (unsigned)t->size); ++i) {
        /* Keys are leaves; recurse into values and elements. */
        int is_key = (t->type == JSMN_OBJECT) && ((i % 2u) == 0u);
        if (!is_key) {
            if (!depth_ok(c, at, depth + (c->toks[at].type == JSMN_OBJECT || c->toks[at].type == JSMN_ARRAY ? 1u : 0u)))
                return 0;
        }
        /* Advance past this token's subtree. */
        {
            unsigned k = at, want = 1u;
            while (want > 0u) {
                if (k >= c->count)
                    return 0;
                --want;
                if (c->toks[k].type == JSMN_OBJECT)
                    want += (unsigned)c->toks[k].size * 2u;
                else if (c->toks[k].type == JSMN_ARRAY)
                    want += (unsigned)c->toks[k].size;
                ++k;
            }
            at = k;
        }
    }
    return 1;
}

/* Copy a string token into buf (NUL-terminated); fails when too long
 * or when the token is not a string. */
int gsm_link_wire_i_copy_string(const GsmLinkWireCursor *c, unsigned idx, char *buf,
                       unsigned buf_len)
{
    const char *p;
    size_t n;
    if (!gsm_link_wire_i_tok_span(c, idx, &p, &n))
        return 0;
    if (c->toks[idx].type != JSMN_STRING || n + 1u > buf_len)
        return 0;
    memcpy(buf, p, n);
    buf[n] = '\0';
    return 1;
}

/* Parse a decimal-uint64 string token into *value. */
int gsm_link_wire_i_parse_u64str(const GsmLinkWireCursor *c, unsigned idx,
                        uint64_t *value)
{
    char tmp[21];
    if (!gsm_link_wire_i_copy_string(c, idx, tmp, sizeof tmp))
        return 0;
    return gsm_link_wire_parse_decimal_u64(tmp, value);
}

/* Check a token is the JSON integer v (no leading zeros, in range). */
static int is_json_int(const GsmLinkWireCursor *c, unsigned idx, int v)
{
    const char *p;
    size_t n;
    char tmp[16];
    if (!gsm_link_wire_i_tok_span(c, idx, &p, &n))
        return 0;
    if (c->toks[idx].type != JSMN_PRIMITIVE || n == 0u || n > 4u)
        return 0;
    for (size_t i = 0u; i < n; ++i) {
        if (i == 0u ? (p[i] != '-' && !is_digit(p[i])) : !is_digit(p[i]))
            return 0;
    }
    if (n > 1u && p[0] == '0')
        return 0;
    if (n > 1u && p[0] == '-' && p[1] == '0')
        return 0;
    memcpy(tmp, p, n);
    tmp[n] = '\0';
    return atoi(tmp) == v;
}

/* Check a 32-lowercase-hex-char token and copy it (without NUL). */
static int copy_hex32(const GsmLinkWireCursor *c, unsigned idx,
                      char out32[32])
{
    const char *p;
    size_t n;
    if (!gsm_link_wire_i_tok_span(c, idx, &p, &n) || n != 32u)
        return 0;
    if (c->toks[idx].type != JSMN_STRING)
        return 0;
    for (size_t i = 0u; i < 32u; ++i) {
        if (!is_hex_lower(p[i]))
            return 0;
        out32[i] = p[i];
    }
    return 1;
}

/* ---- name tables ------------------------------------------------ */

const char *gsm_link_wire_type_name(GsmLinkWireType type)
{
    switch (type) {
    case GSM_LINK_WIRE_HELLO: return "HELLO";
    case GSM_LINK_WIRE_ENROLL: return "ENROLL";
    case GSM_LINK_WIRE_AUTH: return "AUTH";
    case GSM_LINK_WIRE_WELCOME: return "WELCOME";
    case GSM_LINK_WIRE_REGISTER: return "REGISTER";
    case GSM_LINK_WIRE_REGISTERED: return "REGISTERED";
    case GSM_LINK_WIRE_PRESENCE: return "PRESENCE";
    case GSM_LINK_WIRE_CALL_ORIGINATE: return "CALL_ORIGINATE";
    case GSM_LINK_WIRE_CALL_STATUS: return "CALL_STATUS";
    case GSM_LINK_WIRE_CALL_CLEAR: return "CALL_CLEAR";
    case GSM_LINK_WIRE_PAGE: return "PAGE";
    case GSM_LINK_WIRE_PAGE_CANCEL: return "PAGE_CANCEL";
    case GSM_LINK_WIRE_SMS_SUBMIT: return "SMS_SUBMIT";
    case GSM_LINK_WIRE_SMS_ACCEPTED: return "SMS_ACCEPTED";
    case GSM_LINK_WIRE_SMS_FETCH: return "SMS_FETCH";
    case GSM_LINK_WIRE_SMS_RESULT: return "SMS_RESULT";
    case GSM_LINK_WIRE_SMS_QUERY: return "SMS_QUERY";
    case GSM_LINK_WIRE_SMS_MEMORY_AVAILABLE: return "SMS_MEMORY_AVAILABLE";
    case GSM_LINK_WIRE_ERROR: return "ERROR";
    default: break;
    }
    return NULL;
}

int gsm_link_wire_type_from_name(const char *name, size_t len,
                                 GsmLinkWireType *type)
{
    static const struct { const char *name; GsmLinkWireType type; } table[] = {
        { "HELLO", GSM_LINK_WIRE_HELLO },
        { "ENROLL", GSM_LINK_WIRE_ENROLL },
        { "AUTH", GSM_LINK_WIRE_AUTH },
        { "WELCOME", GSM_LINK_WIRE_WELCOME },
        { "REGISTER", GSM_LINK_WIRE_REGISTER },
        { "REGISTERED", GSM_LINK_WIRE_REGISTERED },
        { "PRESENCE", GSM_LINK_WIRE_PRESENCE },
        { "CALL_ORIGINATE", GSM_LINK_WIRE_CALL_ORIGINATE },
        { "CALL_STATUS", GSM_LINK_WIRE_CALL_STATUS },
        { "CALL_CLEAR", GSM_LINK_WIRE_CALL_CLEAR },
        { "PAGE", GSM_LINK_WIRE_PAGE },
        { "PAGE_CANCEL", GSM_LINK_WIRE_PAGE_CANCEL },
        { "SMS_SUBMIT", GSM_LINK_WIRE_SMS_SUBMIT },
        { "SMS_ACCEPTED", GSM_LINK_WIRE_SMS_ACCEPTED },
        { "SMS_FETCH", GSM_LINK_WIRE_SMS_FETCH },
        { "SMS_RESULT", GSM_LINK_WIRE_SMS_RESULT },
        { "SMS_QUERY", GSM_LINK_WIRE_SMS_QUERY },
        { "SMS_MEMORY_AVAILABLE", GSM_LINK_WIRE_SMS_MEMORY_AVAILABLE },
        { "ERROR", GSM_LINK_WIRE_ERROR },
    };
    if (!name || !type)
        return 0;
    for (unsigned i = 0u; i < sizeof table / sizeof table[0]; ++i) {
        if (gsm_link_wire_i_streq_n(table[i].name, name, len)) {
            *type = table[i].type;
            return 1;
        }
    }
    return 0;
}

const char *gsm_link_wire_code_name(GsmLinkWireCode code)
{
    switch (code) {
    case GSM_LINK_WIRE_OK: return "ok";
    case GSM_LINK_WIRE_BUSY: return "busy";
    case GSM_LINK_WIRE_UNAVAILABLE: return "unavailable";
    case GSM_LINK_WIRE_UNSUPPORTED: return "unsupported";
    case GSM_LINK_WIRE_RATE_LIMITED: return "rate-limited";
    case GSM_LINK_WIRE_STALE_GENERATION: return "stale-generation";
    case GSM_LINK_WIRE_TEMPORARY_FAILURE: return "temporary-failure";
    case GSM_LINK_WIRE_UNAUTHORIZED: return "unauthorized";
    case GSM_LINK_WIRE_PROTOCOL_ERROR: return "protocol-error";
    case GSM_LINK_WIRE_NORMAL: return "normal";
    case GSM_LINK_WIRE_NO_ANSWER: return "no-answer";
    default: break;
    }
    return NULL;
}

int gsm_link_wire_code_from_name(const char *name, size_t len,
                                 GsmLinkWireCode *code)
{
    static const struct { const char *name; GsmLinkWireCode code; } table[] = {
        { "ok", GSM_LINK_WIRE_OK },
        { "busy", GSM_LINK_WIRE_BUSY },
        { "unavailable", GSM_LINK_WIRE_UNAVAILABLE },
        { "unsupported", GSM_LINK_WIRE_UNSUPPORTED },
        { "rate-limited", GSM_LINK_WIRE_RATE_LIMITED },
        { "stale-generation", GSM_LINK_WIRE_STALE_GENERATION },
        { "temporary-failure", GSM_LINK_WIRE_TEMPORARY_FAILURE },
        { "unauthorized", GSM_LINK_WIRE_UNAUTHORIZED },
        { "protocol-error", GSM_LINK_WIRE_PROTOCOL_ERROR },
        { "normal", GSM_LINK_WIRE_NORMAL },
        { "no-answer", GSM_LINK_WIRE_NO_ANSWER },
    };
    if (!name || !code)
        return 0;
    for (unsigned i = 0u; i < sizeof table / sizeof table[0]; ++i) {
        if (gsm_link_wire_i_streq_n(table[i].name, name, len)) {
            *code = table[i].code;
            return 1;
        }
    }
    return 0;
}

static int parse_progress(const GsmLinkWireCursor *c, unsigned idx,
                          GsmLinkWireProgress *out)
{
    const char *p;
    size_t n;
    if (!gsm_link_wire_i_tok_span(c, idx, &p, &n) || c->toks[idx].type != JSMN_STRING)
        return 0;
    if (gsm_link_wire_i_streq_n("ringing", p, n)) {
        *out = GSM_LINK_WIRE_PROGRESS_RINGING;
        return 1;
    }
    if (gsm_link_wire_i_streq_n("connected", p, n)) {
        *out = GSM_LINK_WIRE_PROGRESS_CONNECTED;
        return 1;
    }
    return 0;
}

static int parse_origin(const GsmLinkWireCursor *c, unsigned idx,
                        GsmLinkWireOrigin *out)
{
    const char *p;
    size_t n;
    if (!gsm_link_wire_i_tok_span(c, idx, &p, &n) || c->toks[idx].type != JSMN_STRING)
        return 0;
    if (gsm_link_wire_i_streq_n("unknown", p, n)) {
        *out = GSM_LINK_WIRE_ORIGIN_UNKNOWN;
        return 1;
    }
    if (gsm_link_wire_i_streq_n("handset", p, n)) {
        *out = GSM_LINK_WIRE_ORIGIN_HANDSET;
        return 1;
    }
    if (gsm_link_wire_i_streq_n("network", p, n)) {
        *out = GSM_LINK_WIRE_ORIGIN_NETWORK;
        return 1;
    }
    if (gsm_link_wire_i_streq_n("timeout", p, n)) {
        *out = GSM_LINK_WIRE_ORIGIN_TIMEOUT;
        return 1;
    }
    return 0;
}

static int parse_presence(const GsmLinkWireCursor *c, unsigned idx,
                          GsmLinkWirePresence *out)
{
    const char *p;
    size_t n;
    if (!gsm_link_wire_i_tok_span(c, idx, &p, &n) || c->toks[idx].type != JSMN_STRING)
        return 0;
    if (gsm_link_wire_i_streq_n("registered", p, n)) {
        *out = GSM_LINK_WIRE_PRESENCE_REGISTERED;
        return 1;
    }
    if (gsm_link_wire_i_streq_n("connected", p, n)) {
        *out = GSM_LINK_WIRE_PRESENCE_CONNECTED;
        return 1;
    }
    if (gsm_link_wire_i_streq_n("unavailable", p, n)) {
        *out = GSM_LINK_WIRE_PRESENCE_UNAVAILABLE;
        return 1;
    }
    return 0;
}

/* Parse a capabilities array into a bitmask.  Unknown strings fail:
 * the client must reject unadvertised capabilities explicitly. */
static int parse_capabilities(const GsmLinkWireCursor *c, unsigned idx,
                              unsigned *out)
{
    const jsmntok_t *t;
    unsigned at, i, bits = 0u;
    if (!c || idx >= c->count)
        return 0;
    t = &c->toks[idx];
    if (t->type != JSMN_ARRAY)
        return 0;
    at = idx + 1u;
    for (i = 0u; i < (unsigned)t->size; ++i) {
        const char *p;
        size_t n;
        if (at >= c->count || c->toks[at].type != JSMN_STRING)
            return 0;
        p = c->js + c->toks[at].start;
        n = (size_t)(c->toks[at].end - c->toks[at].start);
        if (gsm_link_wire_i_streq_n("voice", p, n))
            bits |= GSM_LINK_WIRE_CAP_VOICE;
        else if (gsm_link_wire_i_streq_n("media-fr", p, n))
            bits |= GSM_LINK_WIRE_CAP_MEDIA_FR;
        else if (gsm_link_wire_i_streq_n("sms", p, n))
            bits |= GSM_LINK_WIRE_CAP_SMS;
        else if (gsm_link_wire_i_streq_n("sleep", p, n))
            bits |= GSM_LINK_WIRE_CAP_SLEEP;
        else
            return 0;
        ++at;
    }
    *out = bits;
    return 1;
}

/* Parse a versions array of small non-negative integers. */
static int parse_versions(const GsmLinkWireCursor *c, unsigned idx,
                          unsigned *out, unsigned *count)
{
    const jsmntok_t *t;
    unsigned at, i, n = 0u;
    if (!c || idx >= c->count || !out || !count)
        return 0;
    t = &c->toks[idx];
    if (t->type != JSMN_ARRAY || (unsigned)t->size > 8u)
        return 0;
    at = idx + 1u;
    for (i = 0u; i < (unsigned)t->size; ++i) {
        /* Small non-negative integers, no leading zeros. */
        const char *p;
        size_t len;
        char tmp[16];
        if (!gsm_link_wire_i_tok_span(c, at, &p, &len) ||
            c->toks[at].type != JSMN_PRIMITIVE || len == 0u || len > 3u)
            return 0;
        for (size_t k = 0u; k < len; ++k) {
            if (!is_digit(p[k]))
                return 0;
        }
        if (len > 1u && p[0] == '0')
            return 0;
        memcpy(tmp, p, len);
        tmp[len] = '\0';
        out[n++] = (unsigned)atoi(tmp);
        ++at;
    }
    *count = n;
    return 1;
}

/* Validate a bounded identifier charset [A-Za-z0-9._-]. */
static int valid_id_chars(const char *s, size_t n, size_t max_len)
{
    size_t i;
    if (n == 0u || n > max_len)
        return 0;
    for (i = 0u; i < n; ++i) {
        char ch = s[i];
        int ok = (ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') ||
                 (ch >= '0' && ch <= '9') || ch == '.' || ch == '_' ||
                 ch == '-';
        if (!ok)
            return 0;
    }
    return 1;
}

/* Validate a destination: 1-24 ASCII digits. */
static int valid_destination(const char *s, size_t n)
{
    size_t i;
    if (n == 0u || n > GSM_LINK_WIRE_MAX_DESTINATION)
        return 0;
    for (i = 0u; i < n; ++i) {
        if (!is_digit(s[i]))
            return 0;
    }
    return 1;
}

/* Require exactly the listed top-level keys (no extras, no dups —
 * duplicates already fail in gsm_link_wire_i_obj_find). */
int gsm_link_wire_i_exact_keys(const GsmLinkWireCursor *c, unsigned obj,
                      const char *const *keys, unsigned nkeys)
{
    const jsmntok_t *t;
    unsigned i;
    if (!c || obj >= c->count || c->toks[obj].type != JSMN_OBJECT)
        return 0;
    t = &c->toks[obj];
    if ((unsigned)t->size != nkeys)
        return 0;
    for (i = 0u; i < nkeys; ++i) {
        if (gsm_link_wire_i_obj_find(c, obj, keys[i], strlen(keys[i])) < 0)
            return 0;
    }
    return 1;
}

/* ---- per-type body parsers (body object index, cursor, out) ------- */

static int parse_body_hello(const GsmLinkWireCursor *c, unsigned body,
                            GsmLinkWireMsg *msg)
{
    static const char *keys[] = { "versions", "alpn", "capabilities" };
    int f_versions, f_alpn, f_caps;
    const char *p;
    size_t n;
    if (!gsm_link_wire_i_exact_keys(c, body, keys, 3u))
        return 0;
    f_versions = gsm_link_wire_i_obj_find(c, body, "versions", 8u);
    f_alpn = gsm_link_wire_i_obj_find(c, body, "alpn", 4u);
    f_caps = gsm_link_wire_i_obj_find(c, body, "capabilities", 12u);
    if (f_versions < 0 ||
        !parse_versions(c, (unsigned)f_versions, msg->body.hello.versions,
                        &msg->body.hello.version_count))
        return 0;
    /* ALPN must list exactly ["dct3-link/1"]. */
    if (f_alpn < 0 || c->toks[f_alpn].type != JSMN_ARRAY ||
        c->toks[f_alpn].size != 1)
        return 0;
    if (!gsm_link_wire_i_tok_span(c, (unsigned)f_alpn + 1u, &p, &n) ||
        c->toks[(unsigned)f_alpn + 1u].type != JSMN_STRING ||
        !gsm_link_wire_i_streq_n("dct3-link/1", p, n))
        return 0;
    if (f_caps < 0 || !parse_capabilities(c, (unsigned)f_caps,
                                          &msg->body.hello.capabilities))
        return 0;
    return 1;
}

static int parse_body_enroll(const GsmLinkWireCursor *c, unsigned body,
                             GsmLinkWireMsg *msg)
{
    static const char *keys[] = { "invitation" };
    int f;
    const char *p;
    size_t n;
    if (!gsm_link_wire_i_exact_keys(c, body, keys, 1u))
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "invitation", 10u);
    if (f < 0 || !gsm_link_wire_i_tok_span(c, (unsigned)f, &p, &n) ||
        c->toks[f].type != JSMN_STRING ||
        !valid_id_chars(p, n, 256u))
        return 0;
    memcpy(msg->body.enroll.invitation, p, n);
    msg->body.enroll.invitation[n] = '\0';
    return 1;
}

static int parse_body_auth(const GsmLinkWireCursor *c, unsigned body,
                           GsmLinkWireMsg *msg)
{
    static const char *keys[] = { "credential_id", "proof" };
    int f_id, f_proof;
    const char *p;
    size_t n;
    uint8_t decoded[64];
    int decoded_len;
    if (!gsm_link_wire_i_exact_keys(c, body, keys, 2u))
        return 0;
    f_id = gsm_link_wire_i_obj_find(c, body, "credential_id", 13u);
    if (f_id < 0 || !gsm_link_wire_i_tok_span(c, (unsigned)f_id, &p, &n) ||
        c->toks[f_id].type != JSMN_STRING ||
        !valid_id_chars(p, n, GSM_LINK_WIRE_MAX_ID_TEXT))
        return 0;
    memcpy(msg->body.auth.credential_id, p, n);
    msg->body.auth.credential_id[n] = '\0';
    f_proof = gsm_link_wire_i_obj_find(c, body, "proof", 5u);
    if (f_proof < 0 || !gsm_link_wire_i_tok_span(c, (unsigned)f_proof, &p, &n) ||
        c->toks[f_proof].type != JSMN_STRING || n + 1u > sizeof msg->body.auth.proof_b64)
        return 0;
    memcpy(msg->body.auth.proof_b64, p, n);
    msg->body.auth.proof_b64[n] = '\0';
    /* Proof must decode to exactly 32 bytes (HMAC-SHA256). */
    decoded_len = base64_valid_decode(p, n, decoded, sizeof decoded);
    if (decoded_len != 32)
        return 0;
    memset(decoded, 0, sizeof decoded);
    return 1;
}

static int parse_body_welcome(const GsmLinkWireCursor *c, unsigned body,
                              GsmLinkWireMsg *msg)
{
    static const char *keys[] = { "device_id", "extension",
                                  "session_generation", "lease_seconds",
                                  "capabilities_granted" };
    int f;
    const char *p;
    size_t n;
    if (!gsm_link_wire_i_exact_keys(c, body, keys, 5u))
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "device_id", 9u);
    if (f < 0 || !gsm_link_wire_i_tok_span(c, (unsigned)f, &p, &n) ||
        c->toks[f].type != JSMN_STRING ||
        !valid_id_chars(p, n, GSM_LINK_WIRE_MAX_ID_TEXT))
        return 0;
    memcpy(msg->body.welcome.device_id, p, n);
    msg->body.welcome.device_id[n] = '\0';
    f = gsm_link_wire_i_obj_find(c, body, "extension", 9u);
    if (f < 0 || !gsm_link_wire_i_tok_span(c, (unsigned)f, &p, &n) ||
        c->toks[f].type != JSMN_STRING || n == 0u || n > 32u)
        return 0;
    memcpy(msg->body.welcome.extension, p, n);
    msg->body.welcome.extension[n] = '\0';
    f = gsm_link_wire_i_obj_find(c, body, "session_generation", 18u);
    if (f < 0 || !gsm_link_wire_i_parse_u64str(c, (unsigned)f, &msg->body.welcome.session_generation) ||
        msg->body.welcome.session_generation == 0u)
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "lease_seconds", 13u);
    {
        const char *lp;
        size_t ln;
        unsigned long v = 0u;
        if (f < 0 || !gsm_link_wire_i_tok_span(c, (unsigned)f, &lp, &ln) ||
            c->toks[f].type != JSMN_PRIMITIVE || ln == 0u || ln > 5u)
            return 0;
        for (size_t k = 0u; k < ln; ++k) {
            if (!is_digit(lp[k]))
                return 0;
            v = v * 10u + (unsigned)(lp[k] - '0');
        }
        if (ln > 1u && lp[0] == '0')
            return 0;
        if (v < 1u || v > 86400u)
            return 0;
        msg->body.welcome.lease_seconds = (uint32_t)v;
    }
    f = gsm_link_wire_i_obj_find(c, body, "capabilities_granted", 20u);
    if (f < 0 || !parse_capabilities(c, (unsigned)f,
                                     &msg->body.welcome.capabilities_granted))
        return 0;
    return 1;
}

/* Parse a lease_seconds body field: bare JSON integer 1..86400, no
 * leading zeros (same shape the WELCOME parser enforces inline). */
static int parse_lease_seconds(const GsmLinkWireCursor *c, unsigned idx,
                               uint32_t *out)
{
    const char *p;
    size_t n;
    unsigned long v = 0u;
    if (!gsm_link_wire_i_tok_span(c, idx, &p, &n) ||
        c->toks[idx].type != JSMN_PRIMITIVE || n == 0u || n > 5u)
        return 0;
    for (size_t k = 0u; k < n; ++k) {
        if (!is_digit(p[k]))
            return 0;
        v = v * 10u + (unsigned)(p[k] - '0');
    }
    if (n > 1u && p[0] == '0')
        return 0;
    if (v < 1u || v > 86400u)
        return 0;
    *out = (uint32_t)v;
    return 1;
}

/* Parse a CALL_CLEAR gsm_cause: bare JSON integer in {0, 16, 17, 19}. */
static int parse_gsm_cause(const GsmLinkWireCursor *c, unsigned idx,
                           unsigned *out)
{
    const char *p;
    size_t n;
    unsigned v = 0u;
    if (!gsm_link_wire_i_tok_span(c, idx, &p, &n) ||
        c->toks[idx].type != JSMN_PRIMITIVE || n == 0u || n > 2u)
        return 0;
    for (size_t k = 0u; k < n; ++k) {
        if (!is_digit(p[k]))
            return 0;
        v = v * 10u + (unsigned)(p[k] - '0');
    }
    if (n > 1u && p[0] == '0')
        return 0;
    if (v != 0u && v != 16u && v != 17u && v != 19u)
        return 0;
    *out = v;
    return 1;
}

/* Parse an ERROR retryable: bare JSON integer exactly 0 or 1. */
int gsm_link_wire_i_parse_retry01(const GsmLinkWireCursor *c, unsigned idx, int *out)
{
    const char *p;
    size_t n;
    if (!gsm_link_wire_i_tok_span(c, idx, &p, &n) ||
        c->toks[idx].type != JSMN_PRIMITIVE || n != 1u)
        return 0;
    if (p[0] != '0' && p[0] != '1')
        return 0;
    *out = (p[0] == '1');
    return 1;
}

/* Copy a 32-lowercase-hex-char token with NUL termination. */
int gsm_link_wire_i_copy_hex32z(const GsmLinkWireCursor *c, unsigned idx,
                       char out32[33])
{
    if (!copy_hex32(c, idx, out32))
        return 0;
    out32[32] = '\0';
    return 1;
}

static int parse_body_register(const GsmLinkWireCursor *c, unsigned body,
                               GsmLinkWireMsg *msg)
{
    static const char *keys[] = { "machine_epoch", "services" };
    int f_epoch, f_services;
    if (!gsm_link_wire_i_exact_keys(c, body, keys, 2u))
        return 0;
    f_epoch = gsm_link_wire_i_obj_find(c, body, "machine_epoch", 13u);
    if (f_epoch < 0 ||
        !gsm_link_wire_i_parse_u64str(c, (unsigned)f_epoch, &msg->body.reg.machine_epoch))
        return 0;
    f_services = gsm_link_wire_i_obj_find(c, body, "services", 8u);
    if (f_services < 0 ||
        !parse_capabilities(c, (unsigned)f_services,
                            &msg->body.reg.services))
        return 0;
    return 1;
}

static int parse_body_registered(const GsmLinkWireCursor *c, unsigned body,
                                 GsmLinkWireMsg *msg)
{
    static const char *keys[] = { "session_generation", "lease_seconds",
                                  "services_granted" };
    int f;
    if (!gsm_link_wire_i_exact_keys(c, body, keys, 3u))
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "session_generation", 18u);
    if (f < 0 ||
        !gsm_link_wire_i_parse_u64str(c, (unsigned)f,
                      &msg->body.registered.session_generation) ||
        msg->body.registered.session_generation == 0u)
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "lease_seconds", 13u);
    if (f < 0 ||
        !parse_lease_seconds(c, (unsigned)f,
                             &msg->body.registered.lease_seconds))
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "services_granted", 16u);
    if (f < 0 || !parse_capabilities(c, (unsigned)f,
                                     &msg->body.registered.services_granted))
        return 0;
    return 1;
}

static int parse_body_presence(const GsmLinkWireCursor *c, unsigned body,
                               GsmLinkWireMsg *msg)
{
    static const char *keys[] = { "status", "machine_epoch" };
    int f_status, f_epoch;
    if (!gsm_link_wire_i_exact_keys(c, body, keys, 2u))
        return 0;
    f_status = gsm_link_wire_i_obj_find(c, body, "status", 6u);
    if (f_status < 0 ||
        !parse_presence(c, (unsigned)f_status, &msg->body.presence.status))
        return 0;
    f_epoch = gsm_link_wire_i_obj_find(c, body, "machine_epoch", 13u);
    if (f_epoch < 0 ||
        !gsm_link_wire_i_parse_u64str(c, (unsigned)f_epoch, &msg->body.presence.machine_epoch))
        return 0;
    return 1;
}

static int parse_body_originate(const GsmLinkWireCursor *c, unsigned body,
                                GsmLinkWireMsg *msg)
{
    static const char *keys[] = { "destination" };
    int f;
    const char *p;
    size_t n;
    if (!gsm_link_wire_i_exact_keys(c, body, keys, 1u))
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "destination", 11u);
    if (f < 0 || !gsm_link_wire_i_tok_span(c, (unsigned)f, &p, &n) ||
        c->toks[f].type != JSMN_STRING || !valid_destination(p, n))
        return 0;
    memcpy(msg->body.originate.destination, p, n);
    msg->body.originate.destination[n] = '\0';
    return 1;
}

static int parse_body_status(const GsmLinkWireCursor *c, unsigned body,
                             GsmLinkWireMsg *msg)
{
    static const char *keys[] = { "call_id", "progress" };
    int f_id, f_progress;
    if (!gsm_link_wire_i_exact_keys(c, body, keys, 2u))
        return 0;
    f_id = gsm_link_wire_i_obj_find(c, body, "call_id", 7u);
    if (f_id < 0 ||
        !gsm_link_wire_i_copy_hex32z(c, (unsigned)f_id, msg->body.status.call_id))
        return 0;
    f_progress = gsm_link_wire_i_obj_find(c, body, "progress", 8u);
    if (f_progress < 0 ||
        !parse_progress(c, (unsigned)f_progress,
                        &msg->body.status.progress))
        return 0;
    return 1;
}

static int parse_body_clear(const GsmLinkWireCursor *c, unsigned body,
                            GsmLinkWireMsg *msg)
{
    static const char *keys[] = { "call_id", "origin", "gsm_cause" };
    int f_id, f_origin, f_cause;
    if (!gsm_link_wire_i_exact_keys(c, body, keys, 3u))
        return 0;
    f_id = gsm_link_wire_i_obj_find(c, body, "call_id", 7u);
    if (f_id < 0 ||
        !gsm_link_wire_i_copy_hex32z(c, (unsigned)f_id, msg->body.clear.call_id))
        return 0;
    f_origin = gsm_link_wire_i_obj_find(c, body, "origin", 6u);
    if (f_origin < 0 ||
        !parse_origin(c, (unsigned)f_origin, &msg->body.clear.origin))
        return 0;
    f_cause = gsm_link_wire_i_obj_find(c, body, "gsm_cause", 9u);
    if (f_cause < 0 ||
        !parse_gsm_cause(c, (unsigned)f_cause, &msg->body.clear.gsm_cause))
        return 0;
    return 1;
}

static int parse_body_page(const GsmLinkWireCursor *c, unsigned body,
                           GsmLinkWireMsg *msg)
{
    /* Voice-only page: the five stored fields are required.  A
     * "service" member is tolerated when present but must read exactly
     * "voice"; anything else (including any other extra key) rejects. */
    static const char *keys[] = { "call_id", "request_id", "for_session",
                                  "expiry", "min_machine_generation" };
    const jsmntok_t *t;
    int f;
    unsigned i;
    if (!c || body >= c->count || c->toks[body].type != JSMN_OBJECT)
        return 0;
    t = &c->toks[body];
    if ((unsigned)t->size != 5u && (unsigned)t->size != 6u)
        return 0;
    for (i = 0u; i < 5u; ++i) {
        if (gsm_link_wire_i_obj_find(c, body, keys[i], strlen(keys[i])) < 0)
            return 0;
    }
    f = gsm_link_wire_i_obj_find(c, body, "service", 7u);
    if ((unsigned)t->size == 6u) {
        const char *p;
        size_t n;
        if (f < 0 || !gsm_link_wire_i_tok_span(c, (unsigned)f, &p, &n) ||
            c->toks[f].type != JSMN_STRING || !gsm_link_wire_i_streq_n("voice", p, n))
            return 0;
    } else if (f != -1) {
        return 0;
    }
    f = gsm_link_wire_i_obj_find(c, body, "call_id", 7u);
    if (f < 0 || !gsm_link_wire_i_copy_hex32z(c, (unsigned)f, msg->body.page.call_id))
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "request_id", 10u);
    if (f < 0 || !gsm_link_wire_i_copy_hex32z(c, (unsigned)f, msg->body.page.request_id))
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "for_session", 11u);
    if (f < 0 ||
        !gsm_link_wire_i_parse_u64str(c, (unsigned)f, &msg->body.page.for_session))
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "expiry", 6u);
    if (f < 0 || !gsm_link_wire_i_parse_u64str(c, (unsigned)f, &msg->body.page.expiry))
        return 0;
    f = gsm_link_wire_i_obj_find(c, body, "min_machine_generation", 22u);
    if (f < 0 ||
        !gsm_link_wire_i_parse_u64str(c, (unsigned)f, &msg->body.page.min_machine_generation))
        return 0;
    return 1;
}

static int parse_body_page_cancel(const GsmLinkWireCursor *c, unsigned body,
                                  GsmLinkWireMsg *msg)
{
    static const char *keys[] = { "request_id", "reason" };
    int f_id, f_reason;
    const char *p;
    size_t n;
    if (!gsm_link_wire_i_exact_keys(c, body, keys, 2u))
        return 0;
    f_id = gsm_link_wire_i_obj_find(c, body, "request_id", 10u);
    if (f_id < 0 ||
        !gsm_link_wire_i_copy_hex32z(c, (unsigned)f_id, msg->body.page_cancel.request_id))
        return 0;
    f_reason = gsm_link_wire_i_obj_find(c, body, "reason", 6u);
    if (f_reason < 0 || !gsm_link_wire_i_tok_span(c, (unsigned)f_reason, &p, &n) ||
        c->toks[f_reason].type != JSMN_STRING ||
        !gsm_link_wire_code_from_name(p, n, &msg->body.page_cancel.reason))
        return 0;
    return 1;
}

static int parse_body_error(const GsmLinkWireCursor *c, unsigned body,
                            GsmLinkWireMsg *msg)
{
    static const char *keys[] = { "code", "retryable" };
    int f_code, f_retry;
    const char *p;
    size_t n;
    if (!gsm_link_wire_i_exact_keys(c, body, keys, 2u))
        return 0;
    f_code = gsm_link_wire_i_obj_find(c, body, "code", 4u);
    if (f_code < 0 || !gsm_link_wire_i_tok_span(c, (unsigned)f_code, &p, &n) ||
        c->toks[f_code].type != JSMN_STRING ||
        !gsm_link_wire_code_from_name(p, n, &msg->body.error.code))
        return 0;
    f_retry = gsm_link_wire_i_obj_find(c, body, "retryable", 9u);
    if (f_retry < 0 ||
        !gsm_link_wire_i_parse_retry01(c, (unsigned)f_retry, &msg->body.error.retry))
        return 0;
    return 1;
}

/* ---- envelope parse ------------------------------------------------- */

int gsm_link_wire_parse(const uint8_t *frame, unsigned frame_len,
                        GsmLinkWireMsg *msg)
{
    uint32_t n;
    const char *js;
    jsmn_parser parser;
    jsmntok_t toks[GSM_LINK_WIRE_MAX_TOKENS];
    int rc, i;
    GsmLinkWireCursor cur;
    GsmLinkWireMsg tmp;
    int f_v, f_type, f_op, f_sess, f_epoch, f_body;
    const char *p;
    size_t len;
    int ok = 0;

    if (!frame || !msg)
        return 0;
    if (frame_len < 4u)
        return 0;
    n = ((uint32_t)frame[0] << 24) | ((uint32_t)frame[1] << 16) |
        ((uint32_t)frame[2] << 8) | (uint32_t)frame[3];
    if (n == 0u || n > GSM_LINK_WIRE_MAX_RECORD)
        return 0;
    if (frame_len != 4u + n)
        return 0;
    js = (const char *)(frame + 4);

    jsmn_init(&parser);
    rc = jsmn_parse(&parser, js, n, toks, GSM_LINK_WIRE_MAX_TOKENS);
    if (rc < 1 || toks[0].type != JSMN_OBJECT)
        return 0;
    /* No trailing bytes past the root object except JSON whitespace. */
    if (toks[0].end < 0 || (uint32_t)toks[0].end > n)
        return 0;
    for (i = toks[0].end; i < (int)n; ++i) {
        if (js[i] != ' ' && js[i] != '\t' && js[i] != '\r' && js[i] != '\n')
            return 0;
    }

    cur.js = js;
    cur.toks = toks;
    cur.count = (unsigned)rc;
    if (!document_strings_valid(&cur))
        return 0;
    if (!depth_ok(&cur, 0u, 0u))
        return 0;

    memset(&tmp, 0, sizeof tmp);

    f_v = gsm_link_wire_i_obj_find(&cur, 0u, "v", 1u);
    f_type = gsm_link_wire_i_obj_find(&cur, 0u, "type", 4u);
    f_op = gsm_link_wire_i_obj_find(&cur, 0u, "op_id", 5u);
    f_sess = gsm_link_wire_i_obj_find(&cur, 0u, "session_generation", 18u);
    f_epoch = gsm_link_wire_i_obj_find(&cur, 0u, "machine_epoch", 13u);
    f_body = gsm_link_wire_i_obj_find(&cur, 0u, "body", 4u);
    if (f_v < 0 || f_type < 0 || f_sess < 0 || f_epoch < 0 || f_body < 0)
        return 0;
    if (!is_json_int(&cur, (unsigned)f_v, 1))
        return 0;
    if (!gsm_link_wire_i_tok_span(&cur, (unsigned)f_type, &p, &len) ||
        cur.toks[f_type].type != JSMN_STRING ||
        !gsm_link_wire_type_from_name(p, len, &tmp.type) ||
        tmp.type == GSM_LINK_WIRE_UNKNOWN)
        return 0;
    /* op_id rides the envelope for every type; ERROR alone may omit it
     * when the offending record never parsed far enough to carry one. */
    if (f_op >= 0) {
        if (cur.toks[0].size != 6 || !gsm_link_wire_i_copy_hex32z(&cur, (unsigned)f_op,
                                                  tmp.op_id))
            return 0;
        tmp.has_op_id = 1;
    } else {
        if (f_op == -2 || tmp.type != GSM_LINK_WIRE_ERROR ||
            cur.toks[0].size != 5)
            return 0;
    }
    if (!gsm_link_wire_i_parse_u64str(&cur, (unsigned)f_sess, &tmp.session_generation))
        return 0;
    if (!gsm_link_wire_i_parse_u64str(&cur, (unsigned)f_epoch, &tmp.machine_epoch))
        return 0;
    if (cur.toks[f_body].type != JSMN_OBJECT)
        return 0;

    switch (tmp.type) {
    case GSM_LINK_WIRE_HELLO:
        ok = parse_body_hello(&cur, (unsigned)f_body, &tmp);
        break;
    case GSM_LINK_WIRE_ENROLL:
        ok = parse_body_enroll(&cur, (unsigned)f_body, &tmp);
        break;
    case GSM_LINK_WIRE_AUTH:
        ok = parse_body_auth(&cur, (unsigned)f_body, &tmp);
        break;
    case GSM_LINK_WIRE_WELCOME:
        ok = parse_body_welcome(&cur, (unsigned)f_body, &tmp);
        break;
    case GSM_LINK_WIRE_REGISTER:
        ok = parse_body_register(&cur, (unsigned)f_body, &tmp);
        break;
    case GSM_LINK_WIRE_REGISTERED:
        ok = parse_body_registered(&cur, (unsigned)f_body, &tmp);
        break;
    case GSM_LINK_WIRE_PRESENCE:
        ok = parse_body_presence(&cur, (unsigned)f_body, &tmp);
        break;
    case GSM_LINK_WIRE_CALL_ORIGINATE:
        ok = parse_body_originate(&cur, (unsigned)f_body, &tmp);
        break;
    case GSM_LINK_WIRE_CALL_STATUS:
        ok = parse_body_status(&cur, (unsigned)f_body, &tmp);
        break;
    case GSM_LINK_WIRE_CALL_CLEAR:
        ok = parse_body_clear(&cur, (unsigned)f_body, &tmp);
        break;
    case GSM_LINK_WIRE_PAGE:
        ok = parse_body_page(&cur, (unsigned)f_body, &tmp);
        break;
    case GSM_LINK_WIRE_PAGE_CANCEL:
        ok = parse_body_page_cancel(&cur, (unsigned)f_body, &tmp);
        break;
    case GSM_LINK_WIRE_SMS_SUBMIT:
    case GSM_LINK_WIRE_SMS_ACCEPTED:
    case GSM_LINK_WIRE_SMS_FETCH:
    case GSM_LINK_WIRE_SMS_RESULT:
    case GSM_LINK_WIRE_SMS_QUERY:
    case GSM_LINK_WIRE_SMS_MEMORY_AVAILABLE:
        ok = gsm_link_wire_sms_parse(&cur, (unsigned)f_body, &tmp);
        break;
    case GSM_LINK_WIRE_ERROR:
        ok = parse_body_error(&cur, (unsigned)f_body, &tmp);
        tmp.body.error.has_op_id = tmp.has_op_id;
        break;
    default:
        ok = 0;
        break;
    }
    if (!ok)
        return 0;
    *msg = tmp;
    return 1;
}

/* ---- record build --------------------------------------------------- */

void gsm_link_wire_i_w_putc(GsmLinkWireOut *w, char c)
{
    if (w->len + 1u >= w->cap) {
        w->ok = 0;
        return;
    }
    w->buf[w->len++] = c;
}

static void w_putn(GsmLinkWireOut *w, const char *s, size_t n)
{
    if (n > w->cap || w->len + n >= w->cap) {
        w->ok = 0;
        return;
    }
    memcpy(w->buf + w->len, s, n);
    w->len += (unsigned)n;
}

void gsm_link_wire_i_w_puts(GsmLinkWireOut *w, const char *s)
{
    w_putn(w, s, strlen(s));
}

/* Emit a pre-validated string (charset already checked by the caller,
 * so no JSON escaping is ever needed on this wire). */
void gsm_link_wire_i_w_str(GsmLinkWireOut *w, const char *s)
{
    gsm_link_wire_i_w_putc(w, '"');
    gsm_link_wire_i_w_puts(w, s);
    gsm_link_wire_i_w_putc(w, '"');
}

static void w_uint(GsmLinkWireOut *w, uint64_t v)
{
    char tmp[21];
    unsigned n = 0u;
    if (v == 0u) {
        gsm_link_wire_i_w_putc(w, '0');
        return;
    }
    while (v > 0u && n < sizeof tmp) {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (n > 0u)
        gsm_link_wire_i_w_putc(w, tmp[--n]);
}

/* All callers validate the value is a safe literal first. */
void gsm_link_wire_i_w_qstr(GsmLinkWireOut *w, const char *key, const char *val)
{
    gsm_link_wire_i_w_str(w, key);
    gsm_link_wire_i_w_putc(w, ':');
    gsm_link_wire_i_w_str(w, val);
}

void gsm_link_wire_i_w_qu64(GsmLinkWireOut *w, const char *key, uint64_t v)
{
    char dec[21];
    gsm_link_wire_i_w_str(w, key);
    gsm_link_wire_i_w_putc(w, ':');
    gsm_link_wire_render_decimal_u64(v, dec);
    gsm_link_wire_i_w_str(w, dec);
}

void gsm_link_wire_i_w_uint_field(GsmLinkWireOut *w, const char *key, uint64_t v)
{
    gsm_link_wire_i_w_str(w, key);
    gsm_link_wire_i_w_putc(w, ':');
    w_uint(w, v);
}

static void w_caps(GsmLinkWireOut *w, unsigned bits)
{
    int first = 1;
    gsm_link_wire_i_w_putc(w, '[');
    if (bits & GSM_LINK_WIRE_CAP_VOICE) {
        gsm_link_wire_i_w_str(w, "voice");
        first = 0;
    }
    if (bits & GSM_LINK_WIRE_CAP_MEDIA_FR) {
        if (!first)
            gsm_link_wire_i_w_putc(w, ',');
        gsm_link_wire_i_w_str(w, "media-fr");
        first = 0;
    }
    if (bits & GSM_LINK_WIRE_CAP_SMS) {
        if (!first)
            gsm_link_wire_i_w_putc(w, ',');
        gsm_link_wire_i_w_str(w, "sms");
        first = 0;
    }
    if (bits & GSM_LINK_WIRE_CAP_SLEEP) {
        if (!first)
            gsm_link_wire_i_w_putc(w, ',');
        gsm_link_wire_i_w_str(w, "sleep");
    }
    gsm_link_wire_i_w_putc(w, ']');
}

#define GSM_LINK_WIRE_ALL_CAPS \
    ((unsigned)(GSM_LINK_WIRE_CAP_VOICE | GSM_LINK_WIRE_CAP_MEDIA_FR | \
                GSM_LINK_WIRE_CAP_SMS | GSM_LINK_WIRE_CAP_SLEEP))

/* Only known capability bits may be emitted. */
static int w_valid_caps(unsigned bits)
{
    return (bits & ~GSM_LINK_WIRE_ALL_CAPS) == 0u;
}

/* 32-char lowercase hex plus NUL. */
int gsm_link_wire_i_w_valid_hex32(const char *s)
{
    size_t i;
    if (!s)
        return 0;
    for (i = 0u; i < 32u; ++i) {
        if (!is_hex_lower(s[i]))
            return 0;
    }
    return s[32] == '\0';
}

static int emit_body_hello(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    unsigned i;
    if (msg->body.hello.version_count == 0u ||
        msg->body.hello.version_count > 8u)
        return 0;
    for (i = 0u; i < msg->body.hello.version_count; ++i) {
        if (msg->body.hello.versions[i] > 999u)
            return 0;
    }
    if (!w_valid_caps(msg->body.hello.capabilities) ||
        (msg->body.hello.capabilities & ~(GSM_LINK_WIRE_CLIENT_CAPABILITIES | GSM_LINK_WIRE_CAP_SMS)) != 0u)
        return 0;
    gsm_link_wire_i_w_puts(w, "{\"versions\":[");
    for (i = 0u; i < msg->body.hello.version_count; ++i) {
        if (i > 0u)
            gsm_link_wire_i_w_putc(w, ',');
        w_uint(w, msg->body.hello.versions[i]);
    }
    gsm_link_wire_i_w_puts(w, "],\"alpn\":[\"dct3-link/1\"],\"capabilities\":");
    w_caps(w, msg->body.hello.capabilities);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

static int emit_body_enroll(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    if (!valid_id_chars(msg->body.enroll.invitation,
                        strlen(msg->body.enroll.invitation), 256u))
        return 0;
    gsm_link_wire_i_w_puts(w, "{\"invitation\":");
    gsm_link_wire_i_w_str(w, msg->body.enroll.invitation);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

static int emit_body_auth(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    size_t n;
    uint8_t decoded[64];
    if (!valid_id_chars(msg->body.auth.credential_id,
                        strlen(msg->body.auth.credential_id),
                        GSM_LINK_WIRE_MAX_ID_TEXT))
        return 0;
    n = strlen(msg->body.auth.proof_b64);
    if (n == 0u || n + 1u > sizeof msg->body.auth.proof_b64)
        return 0;
    if (base64_valid_decode(msg->body.auth.proof_b64, n, decoded,
                            sizeof decoded) != 32)
        return 0;
    memset(decoded, 0, sizeof decoded);
    gsm_link_wire_i_w_puts(w, "{\"credential_id\":");
    gsm_link_wire_i_w_str(w, msg->body.auth.credential_id);
    gsm_link_wire_i_w_puts(w, ",\"proof\":");
    gsm_link_wire_i_w_str(w, msg->body.auth.proof_b64);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

static int emit_body_welcome(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    size_t n;
    if (!valid_id_chars(msg->body.welcome.device_id,
                        strlen(msg->body.welcome.device_id),
                        GSM_LINK_WIRE_MAX_ID_TEXT))
        return 0;
    n = strlen(msg->body.welcome.extension);
    if (n == 0u || n > 32u)
        return 0;
    if (msg->body.welcome.session_generation == 0u)
        return 0;
    if (msg->body.welcome.lease_seconds < 1u ||
        msg->body.welcome.lease_seconds > 86400u)
        return 0;
    if (!w_valid_caps(msg->body.welcome.capabilities_granted))
        return 0;
    gsm_link_wire_i_w_putc(w, '{');
    gsm_link_wire_i_w_qstr(w, "device_id", msg->body.welcome.device_id);
    gsm_link_wire_i_w_putc(w, ',');
    gsm_link_wire_i_w_qstr(w, "extension", msg->body.welcome.extension);
    gsm_link_wire_i_w_putc(w, ',');
    gsm_link_wire_i_w_qu64(w, "session_generation", msg->body.welcome.session_generation);
    gsm_link_wire_i_w_putc(w, ',');
    gsm_link_wire_i_w_uint_field(w, "lease_seconds", msg->body.welcome.lease_seconds);
    gsm_link_wire_i_w_puts(w, ",\"capabilities_granted\":");
    w_caps(w, msg->body.welcome.capabilities_granted);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

static int emit_body_register(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    /* The production client still chooses its advertised capabilities.
     * The codec also serves ordinary SMS-capable protocol peers. */
    if (!(msg->body.reg.services & GSM_LINK_WIRE_CAP_VOICE) ||
        (msg->body.reg.services & ~(GSM_LINK_WIRE_CAP_VOICE | GSM_LINK_WIRE_CAP_SMS)))
        return 0;
    gsm_link_wire_i_w_putc(w, '{');
    gsm_link_wire_i_w_qu64(w, "machine_epoch", msg->body.reg.machine_epoch);
    gsm_link_wire_i_w_puts(w, ",\"services\":");
    w_caps(w, msg->body.reg.services);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

static int emit_body_registered(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    if (msg->body.registered.session_generation == 0u)
        return 0;
    if (msg->body.registered.lease_seconds < 1u ||
        msg->body.registered.lease_seconds > 86400u)
        return 0;
    if (!w_valid_caps(msg->body.registered.services_granted))
        return 0;
    gsm_link_wire_i_w_putc(w, '{');
    gsm_link_wire_i_w_qu64(w, "session_generation",
           msg->body.registered.session_generation);
    gsm_link_wire_i_w_putc(w, ',');
    gsm_link_wire_i_w_uint_field(w, "lease_seconds", msg->body.registered.lease_seconds);
    gsm_link_wire_i_w_puts(w, ",\"services_granted\":");
    w_caps(w, msg->body.registered.services_granted);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

static const char *presence_name(GsmLinkWirePresence p)
{
    switch (p) {
    case GSM_LINK_WIRE_PRESENCE_REGISTERED: return "registered";
    case GSM_LINK_WIRE_PRESENCE_CONNECTED: return "connected";
    case GSM_LINK_WIRE_PRESENCE_UNAVAILABLE: return "unavailable";
    default: break;
    }
    return NULL;
}

static int emit_body_presence(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    const char *name = presence_name(msg->body.presence.status);
    if (!name)
        return 0;
    gsm_link_wire_i_w_puts(w, "{\"status\":");
    gsm_link_wire_i_w_str(w, name);
    gsm_link_wire_i_w_putc(w, ',');
    gsm_link_wire_i_w_qu64(w, "machine_epoch", msg->body.presence.machine_epoch);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

static int emit_body_originate(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    if (!valid_destination(msg->body.originate.destination,
                           strlen(msg->body.originate.destination)))
        return 0;
    gsm_link_wire_i_w_puts(w, "{\"destination\":");
    gsm_link_wire_i_w_str(w, msg->body.originate.destination);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

static const char *progress_name(GsmLinkWireProgress p)
{
    switch (p) {
    case GSM_LINK_WIRE_PROGRESS_RINGING: return "ringing";
    case GSM_LINK_WIRE_PROGRESS_CONNECTED: return "connected";
    default: break;
    }
    return NULL;
}

static int emit_body_status(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    const char *name = progress_name(msg->body.status.progress);
    if (!gsm_link_wire_i_w_valid_hex32(msg->body.status.call_id) || !name)
        return 0;
    gsm_link_wire_i_w_puts(w, "{\"call_id\":");
    gsm_link_wire_i_w_str(w, msg->body.status.call_id);
    gsm_link_wire_i_w_puts(w, ",\"progress\":");
    gsm_link_wire_i_w_str(w, name);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

static const char *origin_name(GsmLinkWireOrigin o)
{
    switch (o) {
    case GSM_LINK_WIRE_ORIGIN_HANDSET: return "handset";
    case GSM_LINK_WIRE_ORIGIN_NETWORK: return "network";
    case GSM_LINK_WIRE_ORIGIN_TIMEOUT: return "timeout";
    case GSM_LINK_WIRE_ORIGIN_UNKNOWN: return "unknown";
    default: break;
    }
    return NULL;
}

static int emit_body_clear(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    const char *name = origin_name(msg->body.clear.origin);
    unsigned cause = msg->body.clear.gsm_cause;
    if (!gsm_link_wire_i_w_valid_hex32(msg->body.clear.call_id) || !name)
        return 0;
    if (cause != 0u && cause != 16u && cause != 17u && cause != 19u)
        return 0;
    gsm_link_wire_i_w_puts(w, "{\"call_id\":");
    gsm_link_wire_i_w_str(w, msg->body.clear.call_id);
    gsm_link_wire_i_w_puts(w, ",\"origin\":");
    gsm_link_wire_i_w_str(w, name);
    gsm_link_wire_i_w_puts(w, ",\"gsm_cause\":");
    w_uint(w, cause);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

static int emit_body_page(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    if (!gsm_link_wire_i_w_valid_hex32(msg->body.page.call_id) ||
        !gsm_link_wire_i_w_valid_hex32(msg->body.page.request_id))
        return 0;
    gsm_link_wire_i_w_puts(w, "{\"service\":\"voice\",\"call_id\":");
    gsm_link_wire_i_w_str(w, msg->body.page.call_id);
    gsm_link_wire_i_w_puts(w, ",\"request_id\":");
    gsm_link_wire_i_w_str(w, msg->body.page.request_id);
    gsm_link_wire_i_w_putc(w, ',');
    gsm_link_wire_i_w_qu64(w, "for_session", msg->body.page.for_session);
    gsm_link_wire_i_w_putc(w, ',');
    gsm_link_wire_i_w_qu64(w, "expiry", msg->body.page.expiry);
    gsm_link_wire_i_w_putc(w, ',');
    gsm_link_wire_i_w_qu64(w, "min_machine_generation",
           msg->body.page.min_machine_generation);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

static int emit_body_page_cancel(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    const char *name = gsm_link_wire_code_name(msg->body.page_cancel.reason);
    if (!gsm_link_wire_i_w_valid_hex32(msg->body.page_cancel.request_id) || !name)
        return 0;
    gsm_link_wire_i_w_puts(w, "{\"request_id\":");
    gsm_link_wire_i_w_str(w, msg->body.page_cancel.request_id);
    gsm_link_wire_i_w_puts(w, ",\"reason\":");
    gsm_link_wire_i_w_str(w, name);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

static int emit_body_error(GsmLinkWireOut *w, const GsmLinkWireMsg *msg)
{
    const char *name = gsm_link_wire_code_name(msg->body.error.code);
    if (!name)
        return 0;
    if (msg->body.error.retry != 0 && msg->body.error.retry != 1)
        return 0;
    gsm_link_wire_i_w_puts(w, "{\"code\":");
    gsm_link_wire_i_w_str(w, name);
    gsm_link_wire_i_w_puts(w, ",\"retryable\":");
    w_uint(w, (uint64_t)msg->body.error.retry);
    gsm_link_wire_i_w_putc(w, '}');
    return w->ok;
}

unsigned gsm_link_wire_build(const GsmLinkWireMsg *msg, uint8_t *out,
                             unsigned out_len)
{
    char tmp[GSM_LINK_WIRE_MAX_RECORD];
    GsmLinkWireOut w;
    const char *type_name;
    int ok = 0;
    uint32_t n;

    if (!msg || !out)
        return 0;
    type_name = gsm_link_wire_type_name(msg->type);
    if (!type_name)
        return 0;
    /* Direction is enforced by the sender's dispatcher (the agent
     * stages SUBMIT/FETCH and consumes ACCEPTED/RESULT; the relay
     * does the reverse), not by the shared builder: routed SMS is
     * implemented on both sides.  The client sends no WAKE/SUSPEND. */
    switch (msg->type) {
    case GSM_LINK_WIRE_UNKNOWN:
        return 0;
    default:
        break;
    }
    /* op_id is mandatory on the envelope for every type except ERROR,
     * which may omit it when the record never parsed far enough. */
    if (msg->type != GSM_LINK_WIRE_ERROR && !msg->has_op_id)
        return 0;
    if (msg->has_op_id && !gsm_link_wire_i_w_valid_hex32(msg->op_id))
        return 0;

    w.buf = tmp;
    w.cap = sizeof tmp;
    w.len = 0u;
    w.ok = 1;

    gsm_link_wire_i_w_puts(&w, "{\"v\":1,\"type\":");
    gsm_link_wire_i_w_str(&w, type_name);
    if (msg->has_op_id) {
        gsm_link_wire_i_w_puts(&w, ",\"op_id\":");
        gsm_link_wire_i_w_str(&w, msg->op_id);
    }
    gsm_link_wire_i_w_putc(&w, ',');
    gsm_link_wire_i_w_qu64(&w, "session_generation", msg->session_generation);
    gsm_link_wire_i_w_putc(&w, ',');
    gsm_link_wire_i_w_qu64(&w, "machine_epoch", msg->machine_epoch);
    gsm_link_wire_i_w_puts(&w, ",\"body\":");

    switch (msg->type) {
    case GSM_LINK_WIRE_HELLO:
        ok = emit_body_hello(&w, msg);
        break;
    case GSM_LINK_WIRE_ENROLL:
        ok = emit_body_enroll(&w, msg);
        break;
    case GSM_LINK_WIRE_AUTH:
        ok = emit_body_auth(&w, msg);
        break;
    case GSM_LINK_WIRE_WELCOME:
        ok = emit_body_welcome(&w, msg);
        break;
    case GSM_LINK_WIRE_REGISTER:
        ok = emit_body_register(&w, msg);
        break;
    case GSM_LINK_WIRE_REGISTERED:
        ok = emit_body_registered(&w, msg);
        break;
    case GSM_LINK_WIRE_PRESENCE:
        ok = emit_body_presence(&w, msg);
        break;
    case GSM_LINK_WIRE_CALL_ORIGINATE:
        ok = emit_body_originate(&w, msg);
        break;
    case GSM_LINK_WIRE_CALL_STATUS:
        ok = emit_body_status(&w, msg);
        break;
    case GSM_LINK_WIRE_CALL_CLEAR:
        ok = emit_body_clear(&w, msg);
        break;
    case GSM_LINK_WIRE_PAGE:
        ok = emit_body_page(&w, msg);
        break;
    case GSM_LINK_WIRE_PAGE_CANCEL:
        ok = emit_body_page_cancel(&w, msg);
        break;
    case GSM_LINK_WIRE_SMS_SUBMIT:
    case GSM_LINK_WIRE_SMS_ACCEPTED:
    case GSM_LINK_WIRE_SMS_FETCH:
    case GSM_LINK_WIRE_SMS_RESULT:
    case GSM_LINK_WIRE_SMS_QUERY:
    case GSM_LINK_WIRE_SMS_MEMORY_AVAILABLE:
        ok = gsm_link_wire_sms_emit(&w, msg);
        break;
    case GSM_LINK_WIRE_ERROR:
        ok = emit_body_error(&w, msg);
        break;
    default:
        ok = 0;
        break;
    }
    /* Close the envelope object opened before the body. */
    gsm_link_wire_i_w_putc(&w, '}');
    if (!ok || !w.ok || w.len == 0u || w.len > GSM_LINK_WIRE_MAX_RECORD)
        return 0;
    n = w.len;
    if (out_len < 4u + n)
        return 0;
    out[0] = (uint8_t)((n >> 24) & 0xFFu);
    out[1] = (uint8_t)((n >> 16) & 0xFFu);
    out[2] = (uint8_t)((n >> 8) & 0xFFu);
    out[3] = (uint8_t)(n & 0xFFu);
    memcpy(out + 4u, tmp, n);
    return 4u + n;
}

/* ---- datagrams (wire schema section 5) ------------------------------ */

static void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)((v >> 24) & 0xFFu);
    p[1] = (uint8_t)((v >> 16) & 0xFFu);
    p[2] = (uint8_t)((v >> 8) & 0xFFu);
    p[3] = (uint8_t)(v & 0xFFu);
}

static uint32_t get_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static void put_be64(uint8_t *p, uint64_t v)
{
    put_be32(p, (uint32_t)(v >> 32));
    put_be32(p + 4u, (uint32_t)(v & 0xFFFFFFFFu));
}

static uint64_t get_be64(const uint8_t *p)
{
    return ((uint64_t)get_be32(p) << 32) | (uint64_t)get_be32(p + 4u);
}

static int call_id_nonzero(const uint8_t id[16])
{
    unsigned i;
    for (i = 0u; i < 16u; ++i) {
        if (id[i] != 0u)
            return 1;
    }
    return 0;
}

unsigned gsm_link_wire_pack_datagram(const GsmLinkWireDatagram *dg,
                                     uint8_t *out, unsigned out_len)
{
    unsigned total;
    if (!dg || !out)
        return 0;
    /* Kind 0 is reserved; only 1..4 encode.  Direction is 0/1. */
    if (dg->kind < GSM_LINK_WIRE_FRAME_SPEECH ||
        dg->kind > GSM_LINK_WIRE_FRAME_NO_DATA)
        return 0;
    if (dg->direction != GSM_LINK_WIRE_DIR_UPLINK &&
        dg->direction != GSM_LINK_WIRE_DIR_DOWNLINK)
        return 0;
    if (dg->media_epoch == 0u)
        return 0;
    if (!call_id_nonzero(dg->call_id))
        return 0;
    if (dg->kind == GSM_LINK_WIRE_FRAME_SPEECH) {
        if (dg->payload_len != 33u || !dg->payload)
            return 0;
        total = GSM_LINK_WIRE_DATAGRAM_HEADER + 33u;
    } else {
        if (dg->payload_len != 0u)
            return 0;
        total = GSM_LINK_WIRE_DATAGRAM_HEADER;
    }
    if (out_len < total || total > GSM_LINK_WIRE_DATAGRAM_MAX)
        return 0;
    out[0] = 1u;
    out[1] = (uint8_t)dg->kind;
    out[2] = (uint8_t)dg->direction;
    out[3] = (uint8_t)(total - GSM_LINK_WIRE_DATAGRAM_HEADER);
    put_be32(out + 4u, dg->media_epoch);
    memcpy(out + 8u, dg->call_id, 16u);
    put_be64(out + 24u, dg->sender_session);
    put_be32(out + 32u, dg->sequence);
    put_be32(out + 36u, dg->timestamp);
    if (total > GSM_LINK_WIRE_DATAGRAM_HEADER)
        memcpy(out + GSM_LINK_WIRE_DATAGRAM_HEADER, dg->payload, 33u);
    return total;
}

int gsm_link_wire_unpack_datagram(const uint8_t *frame, unsigned frame_len,
                                  GsmLinkWireDatagram *dg)
{
    GsmLinkWireDatagram tmp;
    unsigned expect_payload;
    if (!frame || !dg)
        return 0;
    /* Exactly 40 or 73 bytes; anything else is rejected before the radio. */
    if (frame_len != GSM_LINK_WIRE_DATAGRAM_HEADER &&
        frame_len != GSM_LINK_WIRE_DATAGRAM_MAX)
        return 0;
    if (frame[0] != 1u)
        return 0;
    memset(&tmp, 0, sizeof tmp);
    switch (frame[1]) {
    case GSM_LINK_WIRE_FRAME_SPEECH:
    case GSM_LINK_WIRE_FRAME_SID:
    case GSM_LINK_WIRE_FRAME_ERASURE:
    case GSM_LINK_WIRE_FRAME_NO_DATA:
        tmp.kind = (GsmLinkWireFrameKind)frame[1];
        break;
    default:
        return 0;
    }
    if (frame[2] != GSM_LINK_WIRE_DIR_UPLINK &&
        frame[2] != GSM_LINK_WIRE_DIR_DOWNLINK)
        return 0;
    tmp.direction = (GsmLinkWireDirection)frame[2];
    /* Codec payload length: 33 for kind 1, 0 otherwise; the length byte
     * must agree with both the kind and the total frame length. */
    expect_payload = (tmp.kind == GSM_LINK_WIRE_FRAME_SPEECH) ? 33u : 0u;
    if (frame[3] != expect_payload ||
        frame_len != GSM_LINK_WIRE_DATAGRAM_HEADER + expect_payload)
        return 0;
    tmp.media_epoch = get_be32(frame + 4u);
    if (tmp.media_epoch == 0u)
        return 0;
    memcpy(tmp.call_id, frame + 8u, 16u);
    if (!call_id_nonzero(tmp.call_id))
        return 0;
    tmp.sender_session = get_be64(frame + 24u);
    tmp.sequence = get_be32(frame + 32u);
    tmp.timestamp = get_be32(frame + 36u);
    tmp.payload = frame + GSM_LINK_WIRE_DATAGRAM_HEADER;
    tmp.payload_len = expect_payload;
    *dg = tmp;
    return 1;
}

/* ---- GSM cause mapping (wire schema section 7) ---------------------- */

/* Local observation domain for origin_from_local: the service-boundary
 * clear origins (GsmLinkClearOrigin values: unknown 0, handset 1,
 * network 2, timeout 4) plus the two internal disconnect attributions
 * the worker reports through notify_disconnected (link-loss 5,
 * server-refused 6).  The header takes a plain int; these constants
 * pin the accepted domain. */
enum {
    LOCAL_ORIGIN_UNKNOWN = 0,
    LOCAL_ORIGIN_HANDSET = 1,
    LOCAL_ORIGIN_NETWORK = 2,
    LOCAL_ORIGIN_TIMEOUT = 4,
    LOCAL_ORIGIN_LINK_LOSS = 5,
    LOCAL_ORIGIN_SERVER_REFUSED = 6
};

int gsm_link_wire_origin_from_local(int local_origin, unsigned gsm_cause,
                                    int *wire_origin, unsigned *wire_cause)
{
    int wo = GSM_LINK_WIRE_ORIGIN_UNKNOWN;
    unsigned wc = 0u;
    int ok = 0;
    if (!wire_origin || !wire_cause)
        return 0;
    switch (local_origin) {
    case LOCAL_ORIGIN_HANDSET:
        /* Remote clear: normal clearing, or user busy on 17. */
        if (gsm_cause == 16u || gsm_cause == 17u) {
            wo = GSM_LINK_WIRE_ORIGIN_HANDSET;
            wc = gsm_cause;
            ok = 1;
        }
        break;
    case LOCAL_ORIGIN_TIMEOUT:
        /* No-answer timer: cause 19 only. */
        if (gsm_cause == 19u) {
            wo = GSM_LINK_WIRE_ORIGIN_TIMEOUT;
            wc = 19u;
            ok = 1;
        }
        break;
    case LOCAL_ORIGIN_NETWORK:
        /* Local side cleared: the cause passes through untouched. */
        if (gsm_cause == 0u || gsm_cause == 16u) {
            wo = GSM_LINK_WIRE_ORIGIN_NETWORK;
            wc = gsm_cause;
            ok = 1;
        }
        break;
    case LOCAL_ORIGIN_LINK_LOSS:
        /* Treat as remote clear without attribution. */
        if (gsm_cause == 0u) {
            wo = GSM_LINK_WIRE_ORIGIN_HANDSET;
            wc = 0u;
            ok = 1;
        }
        break;
    case LOCAL_ORIGIN_SERVER_REFUSED:
        /* Refused/rejected request, reported as a network clear. */
        if (gsm_cause == 0u) {
            wo = GSM_LINK_WIRE_ORIGIN_NETWORK;
            wc = 0u;
            ok = 1;
        }
        break;
    default:
        break;
    }
    *wire_origin = wo;
    *wire_cause = wc;
    return ok;
}

unsigned gsm_link_wire_cause_to_local(int wire_origin, unsigned wire_cause)
{
    /* Total on the client side: handset+17 clears busy, timeout+19
     * clears no-answer, and every other wire reason — including plain
     * network clears and unattributed terminal notifies — clears as
     * normal (cause 16). */
    if (wire_origin == GSM_LINK_WIRE_ORIGIN_HANDSET && wire_cause == 17u)
        return 17u;
    if (wire_origin == GSM_LINK_WIRE_ORIGIN_TIMEOUT && wire_cause == 19u)
        return 19u;
    return 16u;
}
