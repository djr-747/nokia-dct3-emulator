/* Call-independent supplementary services on the local switch.
 * GSM 04.80 REGISTER + Facility, GSM 04.82 CF, GSM 04.83 CW.
 * The radio layer owns LAPDm segmentation, MM and acknowledgement. */
#include "gsm/l3/gsm_ss.h"

#include <string.h>

enum { REGISTER = 10, ERASE, ACTIVATE, DEACTIVATE, INTERROGATE };
enum { CF_ALL = 0x20, CFU = 0x21, CF_COND = 0x28, CFB, CFNRY, CFNRC, CW = 0x41 };
enum { A = 1, R = 2, P = 4, Q = 8 }; /* MAP SS-Status */
enum { NO_BEARER = 10, NO_TELE = 11, ILLEGAL = 16, MISSING = 35, INVALID = 36 };
enum { BEARER = 0x82, TELE = 0x83, ALL = (1u << GSM_SS_GROUPS) - 1u };

static const uint8_t basic[GSM_SS_GROUPS][2] = {
    {TELE, 0x10}, {TELE, 0x60}, {BEARER, 0x10}
};

typedef struct {
    const uint8_t *bytes;
    unsigned length;
} Field;

/* The supported arguments are all short-form, definite-length BER.
 * Consume only complete fields and enforce each parent boundary. */
static int take(Field *in, uint8_t tag, Field *value)
{
    if (in->length < 2 || in->bytes[0] != tag)
        return 0;
    unsigned size = in->bytes[1];
    if (size >= 128 || size > in->length - 2)
        return 0;
    *value = (Field){in->bytes + 2, size};
    in->bytes += 2 + size;
    in->length -= 2 + size;
    return 1;
}

static int octet(Field *in, uint8_t tag, uint8_t *value)
{
    Field f;
    if (!take(in, tag, &f) || f.length != 1)
        return 0;
    *value = f.bytes[0];
    return 1;
}

static unsigned groups(uint8_t tag, uint8_t code)
{
    if (tag == BEARER) {
        switch (code) {
        case 0: case 0x10: case 0x16: case 0x50: case 0x60:
            return 1u << GSM_SS_ASYNC;
        default: return 0;
        }
    }
    switch (code) {
    case 0: case 0x80: return (1u << GSM_SS_SPEECH) | (1u << GSM_SS_FAX);
    case 0x10: case 0x11: return 1u << GSM_SS_SPEECH;
    case 0x60: case 0x61: case 0x62: case 0x70: return 1u << GSM_SS_FAX;
    default: return 0;
    }
}

/* Keep the address as received so an interrogation preserves TON/NPI,
 * leading zeroes and the filler nibble on odd digit counts. */
static int valid_number(Field f)
{
    if (f.length < 2 || f.length > 9 || !(f.bytes[0] & 0x80) ||
        (f.bytes[0] & 0x70) == 0x70)
        return 0;
    for (unsigned i = 1; i < f.length; i++) {
        unsigned hi = f.bytes[i] >> 4;
        if ((f.bytes[i] & 15) > 9 || (hi > 9 && !(hi == 15 && i + 1 == f.length)))
            return 0;
    }
    return 1;
}

int gsm_ss_destination(const GsmSsSubscriber *s, unsigned group,
                       unsigned condition, char number[18])
{
    if (!number)
        return 0;
    number[0] = 0;
    if (!s || group >= GSM_SS_GROUPS || condition >= GSM_SS_CONDITIONS)
        return 0;
    const GsmSsForward *f = &s->forward[GSM_SS_ALWAYS][group];
    if (!f->active)
        f = &s->forward[condition][group];
    if (!f->active || !valid_number((Field){f->number, f->length}))
        return 0;
    if ((f->number[0] & 0x70) == 0x10)
        *number++ = '+';
    for (unsigned i = 1; i < f->length; i++) {
        *number++ = '0' + (f->number[i] & 15);
        if ((f->number[i] >> 4) != 15)
            *number++ = '0' + (f->number[i] >> 4);
    }
    *number = 0;
    return 1;
}

typedef struct {
    unsigned mask;
    unsigned condition;
    uint8_t seconds;
    Field number;
} Request;

static int parse_args(GsmSsResult *r, Field arg, Request *q)
{
    if (!octet(&arg, 4, &r->service))
        return MISSING;
    q->mask = ALL;
    if (arg.length && (*arg.bytes == BEARER || *arg.bytes == TELE)) {
        uint8_t tag = *arg.bytes, code;
        if (!octet(&arg, tag, &code))
            return INVALID;
        q->mask = groups(tag, code);
        if (!q->mask)
            return tag == TELE ? NO_TELE : NO_BEARER;
    }
    switch (r->service) {
    case CW:
        if (r->operation == REGISTER || r->operation == ERASE)
            return ILLEGAL;
        break;
    case CF_ALL: case CF_COND:
        if (r->operation != ERASE && r->operation != DEACTIVATE)
            return ILLEGAL;
        q->condition = r->service == CF_ALL ? GSM_SS_ALWAYS : GSM_SS_BUSY;
        break;
    case CFU: q->condition = GSM_SS_ALWAYS; break;
    case CFB: q->condition = GSM_SS_BUSY; break;
    case CFNRY: q->condition = GSM_SS_NO_REPLY; break;
    case CFNRC: q->condition = GSM_SS_UNREACHABLE; break;
    default: return ILLEGAL;
    }
    if (r->operation == REGISTER) {
        if (!take(&arg, 0x84, &q->number))
            return MISSING;
        if (!valid_number(q->number))
            return INVALID;
        if (arg.length && r->service == CFNRY) {
            if (!octet(&arg, 0x85, &q->seconds) || q->seconds < 5 ||
                q->seconds > 30 || q->seconds % 5)
                return INVALID;
        }
    }
    return arg.length ? INVALID : 0;
}

static int apply(GsmSsResult *r, const Request *q)
{
    if (r->operation == INTERROGATE)
        return 0;
    GsmSsSubscriber *s = &r->subscriber;
    if (r->service == CW) {
        if (r->operation == ACTIVATE)
            s->waiting |= q->mask;
        else
            s->waiting &= ~q->mask;
        return 0;
    }
    unsigned end = r->service == CF_ALL || r->service == CF_COND ?
                   GSM_SS_CONDITIONS : q->condition + 1;
    int changed = 0;
    for (unsigned i = q->condition; i < end; ++i) {
        for (unsigned g = 0; g < GSM_SS_GROUPS; ++g) {
            if (!(q->mask & (1u << g)))
                continue;
            GsmSsForward *f = &s->forward[i][g];
            switch (r->operation) {
            case REGISTER:
                memset(f->number, 0, sizeof f->number);
                f->length = q->number.length;
                memcpy(f->number, q->number.bytes, f->length);
                if (i == GSM_SS_NO_REPLY)
                    f->seconds = q->seconds ? q->seconds : (f->seconds ? f->seconds : 20);
                f->active = 1;
                break;
            case ERASE: *f = (GsmSsForward){0}; break;
            case ACTIVATE:
                if (!f->length)
                    continue;
                f->active = 1;
                break;
            case DEACTIVATE: f->active = 0; break;
            }
            changed = 1;
        }
    }
    return changed ? 0 : ILLEGAL;
}

/* Emit the definite lengths inside-out. The largest result has three
 * forwarding features of <= 22 octets each, plus 23 octets of framing. */
static uint8_t *start(GsmSsResult *r, uint8_t tag)
{
    r->l3[r->length++] = tag;
    return &r->l3[r->length++];
}

static void finish(GsmSsResult *r, uint8_t *size)
{
    *size = (uint8_t)(&r->l3[r->length] - size - 1);
}

static void put(GsmSsResult *r, uint8_t tag, uint8_t value)
{
    uint8_t *size = start(r, tag);
    r->l3[r->length++] = value;
    *size = 1;
}

static void waiting_result(GsmSsResult *r, const Request *q)
{
    unsigned active = q->mask & r->subscriber.waiting;
    int query = r->operation == INTERROGATE;
    if (query && !active) {
        put(r, 0x80, P);
        return;
    }
    uint8_t *data = NULL;
    if (!query) {
        data = start(r, 0xa3); /* ss-Data */
        put(r, 4, CW);
        put(r, 0x84, P | (active ? A : 0));
    }
    uint8_t *list = start(r, query ? 0xa2 : 0x30);
    for (unsigned g = 0; g < GSM_SS_GROUPS; ++g)
        if ((query ? active : q->mask) & (1u << g))
            put(r, basic[g][0], basic[g][1]);
    finish(r, list);
    if (data)
        finish(r, data);
}

static void forwarding_result(GsmSsResult *r, const Request *q)
{
    unsigned i = q->condition;
    const GsmSsForward *group = r->subscriber.forward[i];
    int query = r->operation == INTERROGATE;
    unsigned registered = 0;
    for (unsigned g = 0; g < GSM_SS_GROUPS; ++g)
        if (group[g].length)
            registered |= 1u << g;
    if (query && !(registered & q->mask)) {
        put(r, 0x80, P);
        return;
    }
    uint8_t *data = NULL;
    if (!query) {
        data = start(r, 0xa0); /* forwardingInfo */
        put(r, 4, r->service);
    }
    uint8_t *list = start(r, query ? 0xa3 : 0x30);
    for (unsigned g = 0; g < GSM_SS_GROUPS; ++g) {
        if (!(q->mask & (1u << g)))
            continue;
        const GsmSsForward *f = &group[g];
        uint8_t *feature = start(r, 0x30);
        put(r, basic[g][0], basic[g][1]);
        unsigned status = P | (f->length ? R : 0) | (f->active ? A : 0);
        if (i != GSM_SS_ALWAYS && f->active && r->subscriber.forward[GSM_SS_ALWAYS][g].active)
            status |= Q;
        put(r, 0x84, status);
        if (f->length) {
            uint8_t *size = start(r, 0x85);
            memcpy(&r->l3[r->length], f->number, f->length);
            r->length += f->length;
            finish(r, size);
            if (i == GSM_SS_NO_REPLY)
                put(r, 0x87, f->seconds);
        }
        finish(r, feature);
    }
    finish(r, list);
    if (data)
        finish(r, data);
}

int gsm_ss_register(const GsmSsSubscriber *current, const uint8_t *l3,
                    unsigned length, GsmSsResult *r)
{
    if (!current || !l3 || !r || length < 4 || (l3[0] & 0x8f) != 0x0b ||
        l3[0] == 0x7b || (l3[1] & 0xbf) != 0x3b)
        return 0;
    Field message = {l3 + 2, length - 2}, facility, invoke, args;
    uint8_t id, op, version;
    if (!take(&message, 0x1c, &facility) ||
        (message.length && !octet(&message, 0x7f, &version)) || message.length ||
        !take(&facility, 0xa1, &invoke) || facility.length ||
        !octet(&invoke, 2, &id) || !octet(&invoke, 2, &op))
        return 0;
    for (unsigned i = 0; i < GSM_SS_CONDITIONS; ++i)
        for (unsigned g = 0; g < GSM_SS_GROUPS; ++g)
            if (current->forward[i][g].length > sizeof current->forward[i][g].number)
                return 0;
    *r = (GsmSsResult){.subscriber = *current, .operation = op};
    Request q = {0};
    int unknown = op < REGISTER || op > INTERROGATE;
    if (unknown)
        r->error = ILLEGAL;
    else if (!take(&invoke, 0x30, &args) || invoke.length)
        r->error = INVALID;
    else
        r->error = parse_args(r, args, &q);
    if (!r->error)
        r->error = apply(r, &q);

    r->l3[r->length++] = l3[0] ^ 0x80;
    r->l3[r->length++] = 0x2a; /* RELEASE COMPLETE */
    uint8_t *ie = start(r, 0x1c);
    uint8_t *component = start(r, unknown ? 0xa4 : (r->error ? 0xa3 : 0xa2));
    put(r, 2, id);
    if (unknown) {
        put(r, 0x81, 1); /* Reject, invoke problem: unrecognized operation */
    } else if (r->error) {
        put(r, 2, r->error);
    } else {
        uint8_t *result = start(r, 0x30);
        put(r, 2, op);
        if (r->service == CW)
            waiting_result(r, &q);
        else
            forwarding_result(r, &q);
        finish(r, result);
    }
    finish(r, component);
    finish(r, ie);
    return 1;
}
