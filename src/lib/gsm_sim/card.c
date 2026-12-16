/* A caller-owned GSM card. One bounded directory index serves all profiles. */
#include "internal.h"

static unsigned lower_bound(const SimMedia *m, uint16_t df, uint16_t fid)
{
    unsigned lo = 0, hi = m->count;
    while (lo < hi) {
        unsigned mid = lo + (hi - lo) / 2;
        const SimFile *f = &m->files[mid];
        if (f->df < df || (f->df == df && f->fid < fid))
            lo = mid + 1;
        else
            hi = mid;
    }
    return lo;
}

const SimFile *sim_find(const SimMedia *m, uint16_t df, uint16_t fid)
{
    unsigned i = lower_bound(m, df, fid);
    if (i == m->count || m->files[i].df != df || m->files[i].fid != fid)
        return NULL;
    return m->files + i;
}

int sim_directory(const SimMedia *m, uint16_t df)
{
    unsigned i = lower_bound(m, df, 0);
    return df == SIM_MF || (i < m->count && m->files[i].df == df);
}

int sim_add_file(SimMedia *m, uint16_t df, uint16_t fid, unsigned size,
                 unsigned kind, unsigned width, unsigned invalid, const uint8_t *data)
{
    if (m->count == SIM_MAX_FILES || !size || size > SIM_STORAGE - (unsigned)m->used ||
        (df != SIM_MF && (df >> 8) != 0x7F) ||
        (fid >> 8) != (df == SIM_MF ? 0x2F : 0x6F) || invalid > 1)
        return 0;
    if (kind == SIM_TRANSPARENT) {
        if (width != 0)
            return 0;
    } else if ((kind != SIM_LINEAR && kind != SIM_CYCLIC) || !width ||
               width > 255 || size % width || size / width > 255) {
        return 0;
    }
    /* Portable images are already in directory order. Append those
     * entries directly and search only when importing an unordered tree
     * or inserting optional files into an existing profile. */
    unsigned i = m->count;
    if (i) {
        const SimFile *last = &m->files[i - 1];
        if (last->df > df || (last->df == df && last->fid >= fid))
            i = lower_bound(m, df, fid);
    }
    SimFile *f = &m->files[i];
    if (i < m->count && f->df == df && f->fid == fid)
        return 0;
    if (i != m->count)
        memmove(f + 1, f, (m->count - i) * sizeof *f);
    *f = (SimFile){df, fid, m->used, (uint16_t)size, (uint8_t)kind,
                   (uint8_t)width, (uint8_t)invalid};
    if (data)
        memcpy(m->bytes + m->used, data, size);
    else
        memset(m->bytes + m->used, 0xFF, size);
    m->used += (uint16_t)size;
    ++m->count;
    return 1;
}

const uint8_t *sim_file_data(const SimCard *card, uint16_t df, uint16_t fid, size_t *size)
{
    const SimFile *f = card ? sim_find(&card->media, df, fid) : NULL;
    if (size)
        *size = f ? f->size : 0;
    return f ? card->media.bytes + f->offset : NULL;
}

int sim_decode_imsi(const uint8_t *ef, size_t n, char out[16])
{
    /* EF_IMSI carries a GSM mobile identity. The first digit is in
     * the high nibble of byte 2. All following pairs are low-first. */
    if (!ef || n < 2 || ef[0] < 4 || ef[0] > 8 || ef[0] >= n ||
        (ef[1] & 7) != 1 || (ef[1] >> 4) > 9)
        return 0;
    unsigned odd = (ef[1] >> 3) & 1;
    if (!odd && (ef[ef[0]] >> 4) != 15)
        return 0;
    char digits[16] = {0};
    digits[0] = (char)('0' + (ef[1] >> 4));
    unsigned length = 2 * ef[0] - 2 + odd;
    for (unsigned i = 1; i < length; ++i) {
        unsigned byte = ef[2 + (i - 1) / 2];
        unsigned d = (i & 1) ? byte & 15 : byte >> 4;
        if (d > 9)
            return 0;
        digits[i] = (char)('0' + d);
    }
    if (out)
        memcpy(out, digits, sizeof digits);
    return 1;
}

int sim_set_binary(SimCard *card, uint16_t df, uint16_t fid, const uint8_t *data, size_t n)
{
    const SimFile *f = card ? sim_find(&card->media, df, fid) : NULL;
    if (!f || !data || f->structure != SIM_TRANSPARENT || n != f->size ||
        (df == SIM_GSM && fid == 0x6F07 && !sim_decode_imsi(data, n, NULL)))
        return 0;
    uint8_t *dst = card->media.bytes + f->offset;
    if (memcmp(dst, data, n)) {
        memmove(dst, data, n);
        ++card->writes;
    }
    return 1;
}

int sim_code_valid(const uint8_t *digits, unsigned minimum)
{
    unsigned i = 0;
    while (i < 8 && digits[i] >= '0' && digits[i] <= '9')
        ++i;
    if (i < minimum)
        return 0;
    while (i < 8)
        if (digits[i++] != 0xFF)
            return 0;
    return 1;
}

static int set_digits(uint8_t *out, const char *s, unsigned minimum)
{
    size_t n = strlen(s);
    if (n > 8)
        return 0;
    memset(out, 0xFF, 8);
    memcpy(out, s, n);
    return sim_code_valid(out, minimum);
}

int sim_set_code(SimCard *card, unsigned index, const char *pin,
                 const char *puk, int enabled)
{
    if (!card || index > 1)
        return 0;
    SimCode code = card->media.codes[index];
    if (pin) {
        if (!set_digits(code.pin, pin, 4))
            return 0;
        code.tries = 3;
    }
    if (puk) {
        if (!set_digits(code.puk, puk, 8))
            return 0;
        code.puk_tries = 10;
    }
    code.enabled = !!enabled;
    if (memcmp(&code, &card->media.codes[index], sizeof code)) {
        card->media.codes[index] = code;
        card->session.verified &= (uint8_t)~(1u << index);
        ++card->writes;
    }
    return 1;
}

void sim_set_test_key(SimCard *card, const uint8_t key[16])
{
    if (card && key && memcmp(card->media.key, key, 16)) {
        memcpy(card->media.key, key, 16);
        ++card->writes;
    }
}

void sim_reset(SimCard *card)
{
    if (card)
        card->session = (SimSession){.df = SIM_MF, .first = 1};
}

void sim_begin_epoch(SimCard *card)
{
    if (card) {
        card->update = (SimUpdate){0};
        card->writes = 0;
    }
}

void sim_destroy(SimCard *card)
{
    if (!card)
        return;
    volatile unsigned char *p = (volatile unsigned char *)card;
    for (size_t i = 0; i < sizeof *card; ++i)
        p[i] = 0;
}

void sim_media_defaults(SimMedia *m)
{
    memset(m, 0, sizeof *m);
    /* Provision the same offline subscriber as the handset lab network.
     * No host reset or reattachment ever replaces a loaded card's key. */
    static const uint8_t test_key[16] = {
        0x71,0x30,0x66,0xDF,0x13,0x91,0x1B,0x59,
        0x39,0x17,0xB2,0x4D,0xE2,0xA8,0x29,0x36,
    };
    memcpy(m->key, test_key, sizeof m->key);
    for (unsigned i = 0; i < 2; ++i) {
        SimCode *code = &m->codes[i];
        set_digits(code->pin, i ? "5678" : "1234", 4);
        set_digits(code->puk, i ? "87654321" : "12345678", 8);
        code->enabled = (uint8_t)i;
        code->tries = 3;
        code->puk_tries = 10;
    }
}

/* File geometry of the project's Australian Phase 2 test subscription.
 * Only actual media differs between the generic, Telstra and Optus cards.
 * All identities are for the offline emulator network. */
typedef struct {
    uint16_t fid, size;
    uint8_t width, kind;
} Layout;

static const Layout telecom[] = {
    {0x6F3A,1500,30,SIM_LINEAR}, {0x6F3B,60,30,SIM_LINEAR},
    {0x6F3C,2640,176,SIM_LINEAR}, {0x6F3D,42,14,SIM_LINEAR},
    {0x6F40,30,30,SIM_LINEAR}, {0x6F42,88,44,SIM_LINEAR},
    {0x6F43,2,0,0}, {0x6F44,90,30,SIM_CYCLIC},
    {0x6F47,60,30,SIM_LINEAR}, {0x6F49,60,30,SIM_LINEAR},
    {0x6F4A,26,13,SIM_LINEAR}, {0x6F4B,26,13,SIM_LINEAR},
    {0x6F4C,26,13,SIM_LINEAR}
};

static const Layout application[] = {
    {0x6F05,4,0,0}, {0x6F07,9,0,0}, {0x6F14,20,0,0}, {0x6F20,9,0,0},
    {0x6F30,3,0,0}, {0x6F31,1,0,0}, {0x6F37,3,0,0}, {0x6F38,14,0,0},
    {0x6F39,9,3,SIM_CYCLIC}, {0x6F3E,4,0,0}, {0x6F3F,4,0,0},
    {0x6F41,5,0,0}, {0x6F45,10,0,0}, {0x6F46,17,0,0}, {0x6F48,20,0,0},
    {0x6F74,16,0,0}, {0x6F78,2,0,0}, {0x6F7B,12,0,0}, {0x6F7E,11,0,0},
    {0x6FAD,4,0,0}, {0x6FAE,1,0,0}, {0x6FB5,2,0,0}, {0x6FB6,1,0,0},
    {0x6FB7,80,16,SIM_LINEAR}
};

static const Layout extra[] = {
    {0x6F13,1,0,0}, {0x6F91,1,0,0}, {0x6F92,1,0,0}, {0x6F93,1,0,0},
    {0x6F95,29,0,0}, {0x6F96,29,0,0}, {0x6F98,22,0,0}, {0x6F9B,37,0,0},
    {0x6F9F,1,0,0}
};

static int populate(SimMedia *m, uint16_t df, const Layout *files, size_t count,
                    SimProfile profile, unsigned sms_records)
{
    const uint8_t operator_id = profile == SIM_PROFILE_OPTUS ? 0x20 : 0x10;
    const uint8_t plmn[] = {0x05, 0xF5, operator_id};
    static const uint8_t services[] = {0xCF,0x3C,0xFF,0xFF,0x3F,0,0x0C,
                                       0x0C,0x30,0x0C,0,0,0,0xC0};
    static const uint8_t smsc[] = {6,0x91,0x21,0x43,0x65,0x87,0x09};
    for (size_t i = 0; i < count; ++i) {
        const Layout *f = &files[i];
        unsigned size = f->fid == 0x6F3C ? sms_records * f->width : f->size;
        uint8_t *b = m->bytes + m->used;
        if (!sim_add_file(m, df, f->fid, size, f->kind, f->width, 0, NULL))
            return 0;
        switch (f->fid) {
        case 0x6F05: b[0] = 1; break;
        case 0x6F07:
            memcpy(b, (uint8_t[]){8,0x59,0x50,operator_id,0,0,0,0,operator_id}, 9);
            break;
        case 0x6F20: case 0x6F37: case 0x6F39: case 0x6F74:
        case 0x6FB5: case 0x6FB6: memset(b, 0, f->size); break;
        case 0x6F30: memcpy(b, plmn, sizeof plmn); break;
        case 0x6F31: b[0] = 5; break;
        case 0x6F38:
            memcpy(b, services, sizeof services);
            if (profile != SIM_PROFILE_DEFAULT)
                b[7] |= 3; /* service 29 allocated and active */
            break;
        case 0x6F3C:
            for (unsigned j = 0; j < size; j += f->width)
                b[j] = 0; /* free SMS slot */
            break;
        case 0x6F41: b[3] = b[4] = 0; break;
        case 0x6F42: b[16] = 0xFD; memcpy(b + 29, smsc, sizeof smsc); break;
        case 0x6F43: b[0] = 4; break;
        case 0x6F46:
            if (profile != SIM_PROFILE_DEFAULT) {
                const char *name = profile == SIM_PROFILE_OPTUS ? "Optus" : "Telstra";
                b[0] = 0;
                memcpy(b + 1, name, strlen(name));
            }
            break;
        case 0x6F78: b[0] = 0; b[1] = 1; break;
        case 0x6F7E: memcpy(b + 4, plmn, 3); b[8] = 0xFE; b[9] = 0; b[10] = 1; break;
        case 0x6FAD: b[0] = 0; b[3] = 2; break;
        case 0x6FAE: b[0] = profile == SIM_PROFILE_DEFAULT ? 2 : 3; break;
        case 0x6FB7:
            for (unsigned j = f->width - 1; j < f->size; j += f->width)
                b[j] = 0;
            break;
        }
    }
    return 1;
}

int sim_init(SimCard *card, SimProfile profile)
{
    return sim_init_with_sms_records(card, profile, SIM_SMS_RECORDS);
}

int sim_init_with_sms_records(SimCard *card, SimProfile profile, unsigned records)
{
    if (!card || (unsigned)profile > SIM_PROFILE_OPTUS ||
        !records || records > SIM_SMS_RECORDS)
        return 0;
    SimMedia *m = &card->media;
    sim_media_defaults(m);
    m->application = (uint8_t)profile;
    sim_begin_epoch(card);
    sim_reset(card);
    uint8_t serial[] = {0x98,0x99,0x99,0x90,0,0,0,0,0,0xF1};
    if (profile != SIM_PROFILE_DEFAULT) {
        /* Separate 19-digit offline ICCIDs including their Luhn check digits. */
        serial[1] = 0x16;
        serial[2] = serial[8] = profile == SIM_PROFILE_OPTUS ? 0x20 : 0x10;
        serial[3] = 0;
        serial[9] = profile == SIM_PROFILE_OPTUS ? 0xF7 : 0xF1;
    }
#define POPULATE(df, array) populate(m, df, array, sizeof(array)/sizeof(*(array)), profile, records)
    return sim_add_file(m, SIM_MF, 0x2FE2, sizeof serial, SIM_TRANSPARENT, 0, 0, serial)
        && POPULATE(SIM_TELECOM, telecom)
        && POPULATE(SIM_GSM, application)
        && POPULATE(SIM_DCS1800, application)
        && POPULATE(0x7F40, application)
        && POPULATE(0x7F40, extra);
#undef POPULATE
}

/* Changing the home network invalidates the last registration and cipher
 * context. Keep the subscriber suffix, authentication key, PINs and all
 * TELECOM files. A carrier-specific toolkit belongs to its old operator. */
static int change_home(SimCard *card, uint16_t df, const uint8_t plmn[3])
{
    size_t n;
    const uint8_t *saved = sim_file_data(card, df, 0x6F07, &n);
    if (n != 9 || !sim_decode_imsi(saved, n, NULL)) return 0;
    uint8_t imsi[9];
    memcpy(imsi, saved, n);
    imsi[1] = (uint8_t)((plmn[0] << 4) | (imsi[1] & 15));
    imsi[2] = (uint8_t)((plmn[1] << 4) | (plmn[0] >> 4));
    imsi[3] = plmn[2];
    if (!sim_set_binary(card, df, 0x6F07, imsi, sizeof imsi)) return 0;

    for (unsigned i = 0; i < card->media.count; ++i) {
        const SimFile *file = &card->media.files[i];
        if (file->df != df || file->structure != SIM_TRANSPARENT) continue;
        uint8_t *b = card->media.bytes + file->offset;
        switch (file->fid) {
        case 0x6F20: /* Kc and CKSN */
            if (file->size != 9) return 0;
            memset(b, 0xff, 8);
            b[8] = 7;
            break;
        case 0x6F30: /* preferred PLMNs */
            if (file->size < 3) return 0;
            memset(b, 0xff, file->size);
            memcpy(b, plmn, 3);
            break;
        case 0x6F38: if (file->size >= 8) b[7] &= 0xfc; break; /* toolkit */
        case 0x6F7B: memset(b, 0xff, file->size); break; /* forbidden PLMNs */
        case 0x6F7E: /* LOCI, not updated */
            if (file->size != 11) return 0;
            memset(b, 0xff, 8);
            memcpy(b + 4, plmn, 3);
            b[8] = 0xfe;
            b[9] = 0;
            b[10] = 1;
            break;
        case 0x6FAD: if (file->size >= 4) b[3] = 2; break; /* MNC length */
        case 0x6FAE: if (file->size) b[0] = 2; break; /* phase */
        }
    }
    return 1;
}

size_t sim_save_network(const SimCard *card, const uint8_t plmn[3], const uint8_t spn[17],
                        uint8_t *out, size_t capacity)
{
    if (!card || !spn || !out || !sim_image_size(card)) return 0;
    if (plmn && ((plmn[0] & 15) > 9 || (plmn[0] >> 4) > 9 ||
                 (plmn[1] & 15) > 9 || (plmn[1] >> 4) != 15 ||
                 (plmn[2] & 15) > 9 || (plmn[2] >> 4) > 9)) return 0;
    SimCard copy = *card;
    if (plmn) copy.media.application = SIM_PROFILE_DEFAULT;
    const uint16_t dirs[] = {SIM_GSM, SIM_DCS1800, 0x7F40};
    for (unsigned i = 0; i < sizeof dirs / sizeof *dirs; ++i) {
        uint16_t df = dirs[i];
        if (df != SIM_GSM && !sim_find(&copy.media, df, 0x6F07)) continue;
        if (plmn && !change_home(&copy, df, plmn)) return 0;
        if ((df == SIM_GSM || sim_find(&copy.media, df, 0x6F46)) &&
            !sim_set_binary(&copy, df, 0x6F46, spn, 17)) return 0;
    }
    return sim_save(&copy, out, capacity);
}
