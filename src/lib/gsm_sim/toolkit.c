/* GSM 11.14 Release 1999, clauses 5–8 and 12–13. Offline card services.
 * All user interaction goes through the terminal, including cancellation. */
#include "internal.h"
#include <stdio.h>

enum {
    TONE = 0x20, TEXT = 0x21, INPUT = 0x23, CHOOSE = 0x24, MENU = 0x25,
    BAD_DATA = 0x6A80, BAD_PARAMS = 0x6B00, BAD_LENGTH = 0x6700,
    BUSY = 0x9300, NO_COMMAND = 0x9400
};

typedef struct {
    const uint8_t *p;
    unsigned n;
} Slice;

static int take(Slice *rest, unsigned tag, int simple, Slice *field)
{
    const uint8_t *p = rest->p;
    if (rest->n < 2 || (simple ? p[0] & 0x7F : p[0]) != tag)
        return 0;
    unsigned head = 2, n = p[1];
    if (n == 0x81 && rest->n >= 3 && p[2] >= 128) {
        head = 3;
        n = p[2];
    } else if (n > 127)
        return 0;
    if (n + head > rest->n)
        return 0;
    *field = (Slice){p + head, n};
    rest->p += head + n;
    rest->n -= head + n;
    return 1;
}

static int devices(Slice *data, unsigned source)
{
    Slice field;
    return take(data, 2, 1, &field) && field.n == 2 &&
        field.p[0] == source && field.p[1] == 0x81;
}

static int compatible(const SimCard *c)
{
    const SimSession *s = &c->session;
    return c->media.application && s->terminal_len >= 4 &&
        (s->terminal[0] & 8) && (s->terminal[2] & 1) && (s->terminal[3] & 0x20);
}

int sim_toolkit_valid(const SimCard *c)
{
    const SimToolkit *t = &c->session.toolkit;
    if (t->installed > 1 || t->fetched > 1 ||
        ((t->number || t->installed || t->length) && !compatible(c)))
        return 0;
    if (!t->length)
        return !t->fetched;
    const uint8_t *v = t->command;
    if (t->length < 11 || t->length > sizeof t->command ||
        v[0] != 0xD0 || v[1] != t->length - 2 || v[2] != 0x81 || v[3] != 3 ||
        !t->number || v[4] != t->number || v[7] != 0x82 || v[8] != 2 || v[9] != 0x81)
        return 0;
    switch (v[5]) {
    case MENU: return !t->installed;
    case TEXT: case CHOOSE: case INPUT: case TONE: return t->installed;
    default: return 0;
    }
}

static void begin(SimToolkit *t, uint8_t command, uint8_t qualifier, uint8_t device)
{
    if (!++t->number)
        t->number = 1;
    const uint8_t head[] = {0xD0,9,0x81,3,t->number,command,qualifier,0x82,2,0x81,device};
    t->length = sizeof head;
    t->fetched = 0;
    memcpy(t->command, head, sizeof head);
}

/* Our app generates short-form lengths only. Do not send partial objects. */
static void field(SimToolkit *t, uint8_t tag, int prefix, const void *value, size_t n)
{
    size_t size = n + (prefix >= 0);
    if (!t->length || t->length + 2 + size > sizeof t->command) {
        t->length = 0;
        return;
    }
    t->command[t->length++] = tag;
    t->command[t->length++] = (uint8_t)size;
    if (prefix >= 0)
        t->command[t->length++] = (uint8_t)prefix;
    memcpy(t->command + t->length, value, n);
    t->length += (uint8_t)n;
    t->command[1] = t->length - 2;
}

static void label(SimToolkit *t, int id, const char *str)
{
    field(t, id ? 0x8F : 0x85, id ? id : -1, str, strlen(str));
}

static void display(SimToolkit *t, const char *str)
{
    begin(t, TEXT, 0x80, 2); /* Wait for the user to dismiss the message. */
    field(t, 0x8D, 4, str, strlen(str));
}

static void install(SimCard *c)
{
    SimSession *s = &c->session;
    SimToolkit *t = &s->toolkit;
    begin(t, MENU, 0, 0x82);
    label(t, 0, c->media.application == SIM_PROFILE_OPTUS ? "Optus" : "Telstra");
    label(t, 1, "About this SIM");
    label(t, 2, "SIM memory");
    if (s->terminal[2] & 4)
        label(t, 3, "Find contact");
    if (s->terminal[2] & 16)
        label(t, 4, "Play tone");
}

static void usage(SimCard *c, unsigned which)
{
    const SimFile *f = sim_find(&c->media, SIM_TELECOM, which == 1 ? 0x6F3A : 0x6F3C);
    SimToolkit *t = &c->session.toolkit;
    if (!f || !f->record_size || f->invalid) {
        display(t, "File unavailable");
        return;
    }
    unsigned count = f->size / f->record_size, used = 0;
    for (unsigned i = 0; i < count; ++i) {
        const uint8_t *r = c->media.bytes + f->offset + i * f->record_size;
        if (which == 2)
            used += r[0] & 1;
        else
            for (unsigned k = 0; k < f->record_size; ++k)
                if (r[k] != 0xFF) {
                    ++used;
                    break;
                }
    }
    char text[48];
    snprintf(text, sizeof text, "%s: %u/%u used", which == 1 ? "Contacts" : "SMS", used, count);
    display(t, text);
}

static int find_contact(SimCard *c, Slice text)
{
    if (text.n < 2 || text.n > 3 || text.p[0] != 4)
        return 0;
    unsigned n = 0;
    for (unsigned i = 1; i < text.n; ++i) {
        if (text.p[i] < '0' || text.p[i] > '9')
            return 0;
        n = 10 * n + text.p[i] - '0';
    }
    SimToolkit *t = &c->session.toolkit;
    const SimFile *f = sim_find(&c->media, SIM_TELECOM, 0x6F3A);
    if (!n || !f || f->invalid || f->record_size < 14 || n * f->record_size > f->size) {
        display(t, "Invalid location");
        return 1;
    }
    const uint8_t *name = c->media.bytes + f->offset + (n - 1) * f->record_size;
    unsigned length = 0;
    while (length + 14 < f->record_size && length < 64 && name[length] != 0xFF)
        ++length;
    if (!length)
        display(t, "No name stored");
    else if (name[0] >= 0x80)
        display(t, "See phone book");
    else {
        begin(t, TEXT, 0x80, 2);
        field(t, 0x8D, 4, name, length);
    }
    return 1;
}

static uint16_t select_item(SimCard *c, Slice data)
{
    SimSession *s = &c->session;
    SimToolkit *t = &s->toolkit;
    Slice menu, id;
    if (t->length)
        return BUSY;
    if (!t->installed || !take(&data, 0xD3, 0, &menu) || data.n ||
        !devices(&menu, 1) || !take(&menu, 0x10, 1, &id) || id.n != 1 || menu.n)
        return BAD_DATA;
    if (c->media.codes[0].enabled && !(s->verified & 1))
        return 0x9804;
    switch (id.p[0]) {
    case 1:
        display(t, c->media.application == SIM_PROFILE_OPTUS ?
            "Optus Australia\n505 02\nTest SIM" : "Telstra Australia\n505 01\nTest SIM");
        break;
    case 2:
        if (s->terminal[3] & 1) {
            begin(t, CHOOSE, 0, 0x82);
            label(t, 0, "SIM memory");
            label(t, 1, "Contacts");
            label(t, 2, "Text messages");
        } else
            usage(c, 1);
        break;
    case 3:
        if (!(s->terminal[2] & 4))
            return BAD_DATA;
        begin(t, INPUT, 0, 0x82);
        field(t, 0x8D, 4, "Location (1-50)", 15);
        field(t, 0x91, -1, (uint8_t[]){1,2}, 2);
        break;
    case 4:
        if (!(s->terminal[2] & 16))
            return BAD_DATA;
        begin(t, TONE, 0, 3);
        label(t, 0, "Play tone");
        field(t, 0x8E, -1, (uint8_t[]){0x10}, 1);
        field(t, 0x84, -1, (uint8_t[]){1,1}, 2);
        break;
    default: return BAD_DATA;
    }
    return t->length ? SIM_OK : 0x6F00;
}

static uint16_t respond(SimCard *c, Slice data)
{
    SimToolkit *t = &c->session.toolkit;
    Slice details, result, answer;
    if (!t->length || !t->fetched)
        return NO_COMMAND;
    if (!take(&data, 1, 1, &details) || details.n != 3 ||
        memcmp(details.p, t->command + 4, 3) || !devices(&data, 0x82) ||
        !take(&data, 3, 1, &result) || !result.n)
        return BAD_DATA;
    unsigned command = details.p[1];
    int success = result.p[0] < 0x10;
    if (success && (command == INPUT || command == CHOOSE)) {
        if (!take(&data, command == INPUT ? 0x0D : 0x10, 1, &answer) || data.n)
            return BAD_DATA;
        if (c->media.codes[0].enabled && !(c->session.verified & 1))
            return 0x9804;
        if (command == INPUT) {
            if (!find_contact(c, answer))
                return BAD_DATA;
        } else {
            if (answer.n != 1 || (answer.p[0] != 1 && answer.p[0] != 2))
                return BAD_DATA;
            usage(c, answer.p[0]);
        }
        return SIM_OK;
    }
    if (data.n)
        return BAD_DATA;
    if (command == MENU)
        t->installed = (uint8_t)success;
    t->length = t->fetched = 0;
    return SIM_OK;
}

uint16_t sim_toolkit_command(SimCard *c, const uint8_t *cmd, uint8_t *out, unsigned *len)
{
    SimSession *s = &c->session;
    SimToolkit *t = &s->toolkit;
    if (cmd[2] || cmd[3])
        return BAD_PARAMS;
    Slice data = {cmd + 5, cmd[4]};
    switch (cmd[1]) {
    case 0x10:
        if (t->length)
            return BUSY;
        *t = (SimToolkit){0};
        memcpy(s->terminal, data.p, data.n);
        s->terminal_len = (uint8_t)data.n;
        if (compatible(c))
            install(c);
        return SIM_OK;
    case 0x12:
        if (!t->length || t->fetched)
            return NO_COMMAND;
        if (cmd[4] != t->length)
            return BAD_LENGTH;
        memcpy(out, t->command, t->length);
        *len = t->length;
        t->fetched = 1;
        return SIM_OK;
    case 0x14: return respond(c, data);
    case 0xC2: return select_item(c, data);
    default: return 0x6D00;
    }
}
