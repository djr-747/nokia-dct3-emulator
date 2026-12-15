/* Portable media and in-memory continuation. No native structs on the wire. */
#include "internal.h"

enum { HEADER = 16, VERSION = 1, CODE_SIZE = 19, FILE_SIZE = 9,
       FIXED_MEDIA = CODE_SIZE * 2 + 16 + 1 + 2, FIXED_STATE = 8 + 4 + 14 + 4 };
_Static_assert(HEADER + FIXED_MEDIA + SIM_MAX_FILES * FILE_SIZE + SIM_STORAGE +
               FIXED_STATE + 3 * 255 + 128 <= SIM_IMAGE_MAX, "SIM image bound");
static const uint8_t magic[] = {'D','3','S','I','M',0};

static void put16(uint8_t *p, unsigned v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v)
{
    put16(p, v);
    put16(p + 2, v >> 16);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t get32(const uint8_t *p)
{
    return get16(p) | ((uint32_t)get16(p + 2) << 16);
}

/* Adler-32 detects accidental corruption. No authenticity is implied. */
static uint32_t checksum(const uint8_t *p, size_t n)
{
    uint32_t a = 1, b = 0;
    while (n) {
        size_t block = n > 5552 ? 5552 : n;
        n -= block;
        while (block--) {
            a += *p++;
            b += a;
        }
        a %= 65521;
        b %= 65521;
    }
    return a | (b << 16);
}

size_t sim_image_size(const SimCard *card)
{
    if (!card || !card->media.count || card->media.count > SIM_MAX_FILES ||
        card->media.used > SIM_STORAGE)
        return 0;
    return HEADER + FIXED_MEDIA + FILE_SIZE * card->media.count + card->media.used;
}

size_t sim_snapshot_size(const SimCard *card)
{
    size_t n = sim_image_size(card);
    return n && card->session.toolkit.length <= sizeof card->session.toolkit.command
        ? n + FIXED_STATE + card->session.pending_len +
        card->session.terminal_len + card->session.toolkit.length + card->update.len : 0;
}

static uint8_t *write_session(const SimCard *c, uint8_t *p)
{
    const SimSession *s = &c->session;
    const SimUpdate *u = &c->update;
    put16(p, s->df);
    put16(p + 2, s->ef);
    p[4] = s->record;
    p[5] = (uint8_t)(s->verified | s->first << 7);
    p[6] = s->pending_len;
    p[7] = s->terminal_len;
    put32(p + 8, c->writes);
    put32(p + 12, u->serial);
    put16(p + 16, u->df);
    put16(p + 18, u->fid);
    memcpy(p + 20, u->header, 4);
    p[24] = u->record;
    p[25] = u->len;
    p[26] = s->toolkit.number;
    p[27] = s->toolkit.installed;
    p[28] = s->toolkit.fetched;
    p[29] = s->toolkit.length;
    p += FIXED_STATE;
    memcpy(p, s->pending, s->pending_len);
    p += s->pending_len;
    memcpy(p, s->terminal, s->terminal_len);
    p += s->terminal_len;
    memcpy(p, u->data, u->len);
    p += u->len;
    memcpy(p, s->toolkit.command, s->toolkit.length);
    return p + s->toolkit.length;
}

static size_t encode(const SimCard *c, uint8_t *out, size_t capacity, int snapshot)
{
    size_t n = snapshot ? sim_snapshot_size(c) : sim_image_size(c);
    if (!out || !n || capacity < n)
        return 0;
    const SimMedia *m = &c->media;
    memcpy(out, magic, sizeof magic);
    out[6] = VERSION;
    out[7] = (uint8_t)snapshot;
    put32(out + 8, (uint32_t)n);
    uint8_t *p = out + HEADER;
    memcpy(p, m->key, 16);
    p += 16;
    for (unsigned i = 0; i < 2; ++i, p += CODE_SIZE) {
        const SimCode *code = &m->codes[i];
        memcpy(p, code->pin, 8);
        memcpy(p + 8, code->puk, 8);
        p[16] = code->tries;
        p[17] = code->puk_tries;
        p[18] = code->enabled;
    }
    *p++ = m->application;
    put16(p, m->count);
    p += 2;
    for (unsigned i = 0; i < m->count; ++i) {
        const SimFile *f = &m->files[i];
        if ((unsigned)f->offset + f->size > m->used ||
            (size_t)(p - out) + FILE_SIZE + f->size > n)
            return 0;
        put16(p, f->df);
        put16(p + 2, f->fid);
        put16(p + 4, f->size);
        p[6] = f->structure;
        p[7] = f->record_size;
        p[8] = f->invalid;
        p += FILE_SIZE;
        memcpy(p, m->bytes + f->offset, f->size);
        p += f->size;
    }
    if ((size_t)(p - out) != sim_image_size(c))
        return 0;
    if (snapshot)
        p = write_session(c, p);
    put32(out + 12, checksum(out + HEADER, n - HEADER));
    return (size_t)(p - out);
}

size_t sim_save(const SimCard *card, uint8_t *out, size_t capacity)
{
    return encode(card, out, capacity, 0);
}

size_t sim_snapshot_save(const SimCard *card, uint8_t *out, size_t capacity)
{
    return encode(card, out, capacity, 1);
}

static int read_session(SimCard *c, const uint8_t *p, size_t n)
{
    if (n < FIXED_STATE || p[29] > sizeof c->session.toolkit.command ||
        n != (size_t)FIXED_STATE + p[6] + p[7] + p[25] + p[29])
        return 0;
    SimSession *s = &c->session;
    SimUpdate *u = &c->update;
    s->df = get16(p);
    s->ef = get16(p + 2);
    s->record = p[4];
    s->first = p[5] >> 7;
    s->verified = p[5] & 0x7F;
    s->pending_len = p[6];
    s->terminal_len = p[7];
    c->writes = get32(p + 8);
    u->serial = get32(p + 12);
    u->df = get16(p + 16);
    u->fid = get16(p + 18);
    memcpy(u->header, p + 20, 4);
    u->record = p[24];
    u->len = p[25];
    s->toolkit.number = p[26];
    s->toolkit.installed = p[27];
    s->toolkit.fetched = p[28];
    s->toolkit.length = p[29];
    const SimFile *f = sim_find(&c->media, s->df, s->ef);
    if ((s->first && (s->df != SIM_MF || s->ef || s->pending_len || s->terminal_len || s->verified)) ||
        !sim_directory(&c->media, s->df) || (s->ef && !f) || s->verified > 3 ||
        (s->record && (!f || !f->record_size || s->record * f->record_size > f->size)))
        return 0;
    for (unsigned i = 0; i < 2; ++i)
        if ((s->verified & (1u << i)) && !c->media.codes[i].tries)
            return 0;
    if (u->len) {
        f = sim_find(&c->media, u->df, u->fid);
        if (!f || u->header[0] != 0xA0)
            return 0;
        if (f->record_size) {
            if (u->header[1] != 0xDC || u->len != f->record_size ||
                !u->record || u->record * f->record_size > f->size)
                return 0;
        } else if (u->header[1] != 0xD6 || u->record ||
                   (u->header[2] << 8) + u->header[3] + u->len > f->size)
            return 0;
    } else if (u->serial || u->record || u->df || u->fid || get32(u->header))
        return 0;
    p += FIXED_STATE;
    memcpy(s->pending, p, s->pending_len);
    p += s->pending_len;
    memcpy(s->terminal, p, s->terminal_len);
    p += s->terminal_len;
    memcpy(u->data, p, u->len);
    memcpy(s->toolkit.command, p + u->len, s->toolkit.length);
    return sim_toolkit_valid(c);
}

static int read_image(SimCard *c, const uint8_t *data, size_t size, int snapshot)
{
    if (size < HEADER + FIXED_MEDIA || size > SIM_IMAGE_MAX ||
        memcmp(data, magic, sizeof magic) || data[6] != VERSION ||
        data[7] != snapshot || get32(data + 8) != size ||
        checksum(data + HEADER, size - HEADER) != get32(data + 12))
        return 0;
    const uint8_t *p = data + HEADER, *end = data + size;
    SimMedia *m = &c->media;
    memcpy(m->key, p, 16);
    p += 16;
    for (unsigned i = 0; i < 2; ++i, p += CODE_SIZE) {
        SimCode *code = &m->codes[i];
        memcpy(code->pin, p, 8);
        memcpy(code->puk, p + 8, 8);
        code->tries = p[16];
        code->puk_tries = p[17];
        code->enabled = p[18];
        if (!sim_code_valid(code->pin, 4) || !sim_code_valid(code->puk, 8) ||
            code->tries > 3 || code->puk_tries > 10 || code->enabled > 1)
            return 0;
    }
    m->application = *p++;
    if (m->application > SIM_PROFILE_OPTUS)
        return 0;
    unsigned count = get16(p);
    if (count > SIM_MAX_FILES)
        return 0;
    p += 2;
    uint32_t last = 0;
    for (unsigned i = 0; i < count; ++i) {
        if (end - p < FILE_SIZE)
            return 0;
        uint16_t df = get16(p), fid = get16(p + 2), n = get16(p + 4);
        uint32_t id = ((uint32_t)df << 16) | fid;
        if (id <= last || end - p < FILE_SIZE + n ||
            !sim_add_file(m, df, fid, n, p[6], p[7], p[8], p + FILE_SIZE))
            return 0;
        last = id;
        p += FILE_SIZE + n;
    }
    return snapshot ? read_session(c, p, (size_t)(end - p)) : p == end;
}

static int decode(SimCard *card, const uint8_t *data, size_t size, int snapshot)
{
    if (!card || !data || size < HEADER || size > SIM_IMPORT_MAX)
        return 0;
    SimCard candidate = {0};
    sim_reset(&candidate);
    if (snapshot || !memcmp(data, magic, sizeof magic)) {
        if (!read_image(&candidate, data, size, snapshot))
            return 0;
    } else if (!sim_import_legacy(&candidate.media, data, size))
        return 0;
    const SimFile *id = sim_find(&candidate.media, SIM_MF, 0x2FE2);
    const SimFile *imsi = sim_find(&candidate.media, SIM_GSM, 0x6F07);
    if (!id || id->record_size || id->size != 10 ||
        !imsi || imsi->record_size || imsi->size != 9 ||
        !sim_decode_imsi(candidate.media.bytes + imsi->offset, imsi->size, NULL))
        return 0;
    *card = candidate;
    return 1;
}

int sim_load(SimCard *card, const uint8_t *data, size_t size)
{
    return decode(card, data, size, 0);
}

int sim_snapshot_restore(SimCard *card, const uint8_t *data, size_t size)
{
    return decode(card, data, size, 1);
}
