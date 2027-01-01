/* GSM 11.11 / TS 51.011 sections 8 and 9. T=0 framing belongs to the reader.
 * The status word is appended exactly once after the command has finished. */
#include "internal.h"

enum {
    LENGTH = 0x6700, PARAM = 0x6B00, UNKNOWN_INS = 0x6D00, UNKNOWN_CLASS = 0x6E00,
    NO_FILE = 0x9400, RANGE = 0x9402, NOT_FOUND = 0x9404, WRONG_FILE = 0x9408,
    DENIED = 0x9804, CHV_STATE = 0x9808, INVALIDATED = 0x9810, BLOCKED = 0x9840,
    OVERFLOW = 0x9850, SEQUENCE = 0x6F00
};

static uint16_t pending(SimSession *s, uint8_t n)
{
    s->pending_len = n;
    return (uint16_t)(0x9F00u | n);
}

static void directory_info(const SimMedia *m, uint16_t df, uint8_t *r)
{
    unsigned children = 0, files = 0;
    for (unsigned i = 0; i < m->count; ++i) {
        uint16_t parent = m->files[i].df;
        if (parent == df)
            ++files;
        else if (df == SIM_MF && (!i || m->files[i-1].df != parent))
            ++children;
    }
    memset(r, 0, 23);
    r[2] = r[3] = 0xFF;
    r[4] = (uint8_t)(df >> 8);
    r[5] = (uint8_t)df;
    r[6] = df == SIM_MF ? 1 : 2;
    r[12] = 10;
    r[13] = m->codes[0].enabled ? 0x32 : 0xB2;
    r[14] = (uint8_t)children;
    r[15] = (uint8_t)files;
    r[16] = 4;
    for (unsigned i = 0; i < 2; ++i) {
        r[18 + i*2] = 0x80 | m->codes[i].tries;
        r[19 + i*2] = 0x80 | m->codes[i].puk_tries;
    }
}

/* TS 51.011 9.3, 10.3 and 10.5. The three SELECT bytes also drive
 * enforcement. ADM is reserved for offline profile provisioning.
 * The test subscription allows CHV1 on optional cost-meter updates. */
typedef struct { uint8_t rw, increase, lifecycle; } Conditions;

static Conditions conditions(uint16_t fid)
{
    switch (fid) {
    case 0x2FE2: return (Conditions){0x0F,0,0x44}; /* ICCID */
    case 0x6F05: return (Conditions){0x01,0,0x44}; /* language */
    case 0x6F07: return (Conditions){0x14,0,0x14}; /* IMSI */
    case 0x6F46: case 0x6FAD: case 0x6FAE:
        return (Conditions){0x04,0,0x44};
    case 0x6F39: return (Conditions){0x11,0x10,0x44};
    case 0x6F3A: return (Conditions){0x11,0,0x22}; /* ADN */
    case 0x6F3B: case 0x6F4B: return (Conditions){0x12,0,0x44};
    case 0x6F44: return (Conditions){0x11,0xF0,0x44};
    case 0x6F7E: return (Conditions){0x11,0,0x14}; /* LOCI */
    case 0x6F20: case 0x6F30: case 0x6F37: case 0x6F3C: case 0x6F3D:
    case 0x6F40: case 0x6F41: case 0x6F42: case 0x6F43: case 0x6F45:
    case 0x6F47: case 0x6F4A: case 0x6F74: case 0x6F7B: case 0x6FB5:
    case 0x6FB6: case 0x6FB7:
        return (Conditions){0x11,0,0x44};
    default: return (Conditions){0x14,0,0x44};
    }
}

static int permitted(const SimCard *c, const SimFile *f, unsigned ins)
{
    Conditions access = conditions(f->fid);
    unsigned need;
    switch (ins) {
    case 0x04: need = access.lifecycle & 15; break;
    case 0x44: need = access.lifecycle >> 4; break;
    case 0x32: need = access.increase >> 4; break;
    case 0xD6: case 0xDC: need = access.rw & 15; break;
    default: need = access.rw >> 4; break;
    }
    if (!need) return 1;
    if (need > 2) return 0;
    return !c->media.codes[need - 1].enabled || (c->session.verified & (1u << (need - 1)));
}

static uint16_t select_id(SimCard *c, uint16_t id)
{
    SimSession *s = &c->session;
    uint8_t *r = s->pending;
    if (id == SIM_MF || (id >> 8) == 0x7F) {
        if (!sim_directory(&c->media, id))
            return NOT_FOUND;
        s->df = id;
        s->ef = 0;
        s->record = 0;
        directory_info(&c->media, id, r);
        return pending(s, 23);
    }
    const SimFile *f = sim_find(&c->media, s->df, id);
    if (!f)
        return NOT_FOUND;
    s->ef = id;
    s->record = f->structure == SIM_CYCLIC ? 1 : 0;
    memset(r, 0, 15);
    r[2] = (uint8_t)(f->size >> 8);
    r[3] = (uint8_t)f->size;
    r[4] = (uint8_t)(id >> 8);
    r[5] = (uint8_t)id;
    r[6] = 4;
    r[7] = f->structure == SIM_CYCLIC && id == 0x6F39 ? 0x40 : 0;
    Conditions access = conditions(id);
    r[8] = access.rw;
    r[9] = access.increase;
    r[10] = access.lifecycle;
    r[11] = !f->invalid;
    r[12] = 2;
    r[13] = f->structure;
    r[14] = f->record_size;
    return pending(s, 15);
}

static uint16_t chv(SimCard *c, const uint8_t *cmd)
{
    unsigned ins = cmd[1], ref = cmd[3];
    if (cmd[2] || (ref != 2 && ref != (ins == 0x2C ? 0u : 1u)) ||
        ((ins == 0x26 || ins == 0x28) && ref != 1))
        return PARAM;
    unsigned i = ref == 2;
    SimCode *p = &c->media.codes[i];
    int unblock = ins == 0x2C;
    int new_pin = unblock || ins == 0x24;
    if (cmd[4] != (new_pin ? 16 : 8))
        return LENGTH;
    if ((!unblock && ins != 0x28 && !p->enabled) || (ins == 0x28 && p->enabled))
        return CHV_STATE;
    uint8_t *tries = unblock ? &p->puk_tries : &p->tries;
    if (!*tries)
        return BLOCKED;
    if (new_pin && !sim_code_valid(cmd + 13, 4))
        return PARAM;
    if (memcmp(unblock ? p->puk : p->pin, cmd + 5, 8)) {
        /* GSM 11.11 §8.13 leaves CHV status alone on a bad PUK. */
        if (!unblock)
            c->session.verified &= (uint8_t)~(1u << i);
        ++c->writes;
        return --*tries ? DENIED : BLOCKED;
    }
    if (ins != 0x20 || p->tries != 3)
        ++c->writes;
    p->tries = 3;
    if (unblock)
        p->puk_tries = 10;
    if (new_pin)
        memcpy(p->pin, cmd + 13, 8);
    if (ins == 0x26 || ins == 0x28 || unblock)
        p->enabled = ins != 0x26;
    c->session.verified |= (uint8_t)(1u << i);
    return SIM_OK;
}

/* The first logical record of a cyclic EF is always the most recent one.
 * Shifting on the much rarer update keeps reads and media export contiguous. */
static void rotate(uint8_t *data, const SimFile *f)
{
    memmove(data + f->record_size, data, f->size - f->record_size);
}

static void update(SimCard *c, const uint8_t *cmd, uint8_t *dst, uint8_t record)
{
    SimUpdate *u = &c->update;
    ++c->writes;
    ++u->serial;
    u->df = c->session.df;
    u->fid = c->session.ef;
    memcpy(u->header, cmd, 4);
    u->record = record;
    u->len = cmd[4];
    memcpy(u->data, cmd + 5, u->len);
    memcpy(dst, u->data, u->len);
}

static uint16_t record_io(SimCard *c, const SimFile *f, uint8_t *data,
                          const uint8_t *cmd, uint8_t *out, unsigned *len)
{
    unsigned mode = cmd[3], count = f->size / f->record_size;
    unsigned rec = c->session.record;
    if (mode == 4) {
        if (cmd[2])
            rec = cmd[2];
    } else if (mode == 2) {
        rec = rec == count && f->structure == SIM_CYCLIC ? 1 : rec + 1;
    } else if (mode == 3) {
        rec = !rec || (rec == 1 && f->structure == SIM_CYCLIC) ? count : rec - 1;
    } else {
        return PARAM;
    }
    if (cmd[4] != f->record_size)
        return LENGTH;
    if (!rec || rec > count)
        return RANGE;
    if (cmd[1] == 0xDC && f->structure == SIM_CYCLIC) {
        if (mode != 3)
            return PARAM;
        rotate(data, f);
        rec = 1;
    }
    /* TS 100 977 §§8.5–8.6. Absolute and current operations leave
     * the pointer unchanged, including when it is still undefined. */
    if (mode != 4)
        c->session.record = (uint8_t)rec;
    data += (rec - 1) * f->record_size;
    if (cmd[1] == 0xDC)
        update(c, cmd, data, (uint8_t)rec);
    else {
        *len = f->record_size;
        memcpy(out, data, *len);
    }
    return SIM_OK;
}

static uint16_t seek_record(SimSession *s, const SimFile *f, const uint8_t *data,
                            const uint8_t *cmd)
{
    unsigned mode = cmd[3];
    if (cmd[2] || mode & ~0x13u)
        return PARAM;
    if (!cmd[4] || cmd[4] > f->record_size)
        return LENGTH;
    int count = f->size / f->record_size;
    int step = (mode & 1) ? -1 : 1;
    int first = step < 0 ? count : 1;
    if ((mode & 2) && s->record)
        first = s->record + step;
    for (int i = first; i >= 1 && i <= count; i += step) {
        if (memcmp(data + (i - 1) * f->record_size, cmd + 5, cmd[4]))
            continue;
        s->record = (uint8_t)i;
        if (!(mode & 0x10))
            return SIM_OK;
        s->pending[0] = (uint8_t)i;
        return pending(s, 1);
    }
    return NOT_FOUND;
}

static unsigned be24(const uint8_t *p)
{
    return ((unsigned)p[0] << 16) | ((unsigned)p[1] << 8) | p[2];
}

static uint16_t file_io(SimCard *c, const uint8_t *cmd, uint8_t *out, unsigned *len)
{
    SimSession *s = &c->session;
    const SimFile *f = sim_find(&c->media, s->df, s->ef);
    if (!f)
        return NO_FILE;
    if (!permitted(c, f, cmd[1]))
        return DENIED;
    uint8_t *data = c->media.bytes + f->offset;
    if (cmd[1] == 0x04 || cmd[1] == 0x44) {
        if (cmd[2] || cmd[3])
            return PARAM;
        if (cmd[4])
            return LENGTH;
        uint8_t invalid = cmd[1] == 0x04;
        if (invalid == f->invalid)
            return INVALIDATED;
        c->media.files[f - c->media.files].invalid = invalid;
        ++c->writes;
        return SIM_OK;
    }
    if (f->invalid)
        return INVALIDATED;
    switch (cmd[1]) {
    case 0xB0: case 0xD6: {
        if (f->structure != SIM_TRANSPARENT)
            return WRONG_FILE;
        if (cmd[2] & 0x80)
            return PARAM;
        unsigned off = ((unsigned)cmd[2] << 8) | cmd[3];
        unsigned n = cmd[4] ? cmd[4] : 256;
        if (off + n > f->size)
            return RANGE;
        if (cmd[1] == 0xD6)
            update(c, cmd, data + off, 0);
        else {
            *len = n;
            memcpy(out, data + off, n);
        }
        return SIM_OK;
    }
    case 0xB2: case 0xDC:
        return f->record_size ? record_io(c, f, data, cmd, out, len) : WRONG_FILE;
    case 0xA2:
        return f->structure == SIM_LINEAR ? seek_record(s, f, data, cmd) : WRONG_FILE;
    case 0x32: {
        if (f->structure != SIM_CYCLIC || f->record_size != 3 || f->fid != 0x6F39)
            return WRONG_FILE;
        if (cmd[2] || cmd[3])
            return PARAM;
        if (cmd[4] != 3)
            return LENGTH;
        unsigned sum = be24(data) + be24(cmd + 5);
        if (sum > 0xFFFFFF)
            return OVERFLOW;
        rotate(data, f);
        data[0] = (uint8_t)(sum >> 16);
        data[1] = (uint8_t)(sum >> 8);
        data[2] = (uint8_t)sum;
        s->record = 1;
        memcpy(s->pending, data, 3);
        memcpy(s->pending + 3, cmd + 5, 3);
        ++c->writes;
        return pending(s, 6);
    }
    default: return UNKNOWN_INS;
    }
}

int sim_command_takes_data(uint8_t ins)
{
    switch (ins) {
    case 0x10: case 0x14: case 0xC2:                       /* Toolkit */
    case 0x20: case 0x24: case 0x26: case 0x28: case 0x2C: /* CHV */
    case 0xA4: case 0xA2: case 0xD6: case 0xDC: case 0x32: /* files */
    case 0x88:                                             /* A3/A8 */
        return 1;
    default:
        return 0;
    }
}

/* GSM 11.11 §10.2.7 and §11.5.1. With fixed dialling enabled, invalidate
 * IMSI and LOCI once per session. The phone rehabilitates both files.
 * Use the first command because the host also resets unpowered cards
 * and a live snapshot must retain the phone's progress. */
static void start_fixed_dialling(SimCard *c)
{
    SimMedia *m = &c->media;
    const SimFile *adn = sim_find(m, SIM_TELECOM, 0x6F3A);
    for (unsigned i = 0; i < m->count; ++i) {
        SimFile *f = &m->files[i];
        if (f->df != SIM_GSM && f->df != SIM_DCS1800)
            continue;
        if (f->invalid || (f->fid != 0x6F07 && f->fid != 0x6F7E))
            continue;
        const SimFile *sst = sim_find(m, f->df, 0x6F38);
        if (!sst || sst->structure != SIM_TRANSPARENT)
            continue;
        uint8_t services = m->bytes[sst->offset];
        if ((services & 0x30) != 0x30)  /* service 3: FDN */
            continue;
        if ((services & 0x0C) == 0x0C && adn && !adn->invalid)
            continue;                  /* service 2: ordinary dialling */
        f->invalid = 1;
        ++c->writes;
    }
}

static uint16_t execute(SimCard *c, const uint8_t *cmd, size_t n, uint8_t *out,
                        unsigned *len)
{
    SimSession *s = &c->session;
    if (n < 5 || n > 260)
        return LENGTH;
    unsigned ins = cmd[1], p3 = cmd[4];
    /* GSM 11.11 §9.2.18. A response belongs only to the next command,
     * even if the terminal reads just a prefix. The implicit MF selection
     * at activation is the one exception to a preceding 9Fxx. */
    unsigned available = s->pending_len;
    if (s->first) {
        start_fixed_dialling(c);
        if (ins == 0xC0) {
            directory_info(&c->media, SIM_MF, s->pending);
            available = 23;
        }
        s->first = 0;
    }
    s->pending_len = 0;
    if (cmd[0] != 0xA0)
        return UNKNOWN_CLASS;
    int input = sim_command_takes_data((uint8_t)ins);
    if (input ? (!p3 || n != 5 + p3) : n != 5)
        return LENGTH;
    switch (ins) {
    case 0xA4:
        if (cmd[2] || cmd[3])
            return PARAM;
        return p3 == 2 ? select_id(c, (uint16_t)((cmd[5] << 8) | cmd[6])) : LENGTH;
    case 0xC0:
        if (cmd[2] || cmd[3])
            return PARAM;
        if (!available)
            return SEQUENCE;
        if (!p3 || p3 > available)
            return LENGTH;
        *len = p3;
        memcpy(out, s->pending, p3);
        return SIM_OK;
    case 0xFA: /* Phase 1 SLEEP compatibility, 9.2.17 */
        return cmd[2] || cmd[3] ? PARAM : p3 ? LENGTH : SIM_OK;
    case 0xF2:
        if (cmd[2] || cmd[3])
            return PARAM;
        if (!p3 || p3 > 23)
            return LENGTH | 23;  /* STATUS and DF SELECT share a 23-byte FCI */
        *len = p3;
        directory_info(&c->media, s->df, out);
        return SIM_OK;
    case 0x10: case 0x12: case 0x14: case 0xC2:
        return sim_toolkit_command(c, cmd, out, len);
    case 0x20: case 0x24: case 0x26: case 0x28: case 0x2C:
        return chv(c, cmd);
    case 0xB0: case 0xB2: case 0xDC: case 0xD6: case 0xA2: case 0x32:
    case 0x04: case 0x44: case 0x88:
        break;
    default:
        return UNKNOWN_INS;
    }
    if (ins == 0x88) {
        if (c->media.codes[0].enabled && !(s->verified & 1))
            return DENIED;
        if (cmd[2] || cmd[3])
            return PARAM;
        if (p3 != 16)
            return LENGTH;
        /* GSM 09.91 §5.1. Older DCS terminals select the GSM application
         * through DF_DCS1800. Both directories use the same card key. */
        if (s->df != SIM_GSM && s->df != SIM_DCS1800)
            return DENIED;
        sim_auth_vector(c->media.key, cmd + 5, s->pending);
        return pending(s, 12);
    }
    return file_io(c, cmd, out, len);
}

int sim_transceive(SimCard *card, const uint8_t *cmd, size_t n,
                   uint8_t *out, size_t capacity)
{
    if (!card || !cmd || !out || capacity < SIM_RESPONSE_MAX)
        return -1;
    unsigned len = 0;
    uint16_t status = execute(card, cmd, n, out, &len);
    const SimToolkit *tk = &card->session.toolkit;
    if (status == SIM_OK && tk->length && !tk->fetched)
        status = (uint16_t)(0x9100 | tk->length);
    out[len] = (uint8_t)(status >> 8);
    out[len + 1] = (uint8_t)status;
    return (int)len + 2;
}
