/* Standalone C11. No handset or host card store is linked. */
#include "gsm_sim.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

enum { MF = 0x3F00, GSM = 0x7F20, DCS = 0x7F21, TEL = 0x7F10,
       ADN = 0x6F3A, SMS = 0x6F3C, IMSI = 0x6F07, LOCI = 0x6F7E, ACM = 0x6F39 };
static uint8_t out[SIM_RESPONSE_MAX];
static int nout;

static unsigned tx(SimCard *c, const uint8_t *cmd, size_t n)
{
    /* Run each command twice. The first card continues uninterrupted.
     * The second starts at a freshly decoded checkpoint. Compare both
     * wire output and the entire resulting canonical card state. */
    SimCard resumed;
    uint8_t a[SIM_IMAGE_MAX], b[SIM_IMAGE_MAX], replay[SIM_RESPONSE_MAX];
    size_t size = sim_snapshot_save(c, a, sizeof a);
    assert(size && sim_snapshot_restore(&resumed, a, size));
    int nresp = sim_transceive(c, cmd, n, out, sizeof out);
    assert(nresp >= 2 && (unsigned)nresp <= sizeof out);
    assert(sim_transceive(&resumed, cmd, n, replay, sizeof replay) == nresp);
    assert(!memcmp(out, replay, (size_t)nresp));
    size = sim_snapshot_save(c, a, sizeof a);
    assert(size && sim_snapshot_save(&resumed, b, sizeof b) == size);
    assert(!memcmp(a, b, size));
    nout = nresp - 2;
    return (unsigned)(out[nout] * 256 + out[nout+1]);
}

#define APDU(c, ...) tx(c, (uint8_t[]){0xA0,__VA_ARGS__}, sizeof((uint8_t[]){0xA0,__VA_ARGS__}))
#define CHECK(c, sw, ...) assert(APDU(c, __VA_ARGS__) == (sw))

static void select_file(SimCard *c, unsigned id)
{
    unsigned n = id == MF || id >> 8 == 0x7F ? 23 : 15;
    CHECK(c, 0x9F00 + n, 0xA4,0,0,2,id >> 8,id);
    CHECK(c, 0x9000, 0xC0,0,0,n);
    assert((unsigned)nout == n && (unsigned)(256 * out[4] + out[5]) == id);
}

static void checkpoint(SimCard *c)
{
    uint8_t a[SIM_IMAGE_MAX], b[SIM_IMAGE_MAX];
    size_t n = sim_snapshot_save(c, a, sizeof a);
    assert(n != 0 && n == sim_snapshot_size(c));
    assert(!sim_snapshot_save(c, b, n-1));
    assert(!sim_load(c, a, n));
    sim_destroy(c);
    assert(sim_snapshot_restore(c, a, n));
    assert(sim_snapshot_save(c, b, n) == n && !memcmp(a, b, n));
}

static void reload(SimCard *c)
{
    uint8_t a[SIM_IMAGE_MAX], b[SIM_IMAGE_MAX];
    size_t n = sim_save(c, a, sizeof a);
    assert(n && n == sim_image_size(c) && n < sim_snapshot_size(c));
    assert(!sim_save(c, b, n-1));
    assert(!sim_snapshot_restore(c, a, n));
    sim_destroy(c);
    assert(sim_load(c, a, n));
    assert(sim_save(c, b, n) == n && !memcmp(a, b, n));
    assert(c->session.df == MF && !c->session.ef && !c->session.verified);
    assert(!c->session.pending_len && !c->session.terminal_len && !c->session.toolkit.length);
    assert(!c->writes && !c->update.serial);
}

static void identity(void)
{
    uint8_t even[] = {8,0x51,0x50,0x10,0,0,0,0,0xF1};
    char digits[16];
    assert(sim_decode_imsi(even, sizeof even, digits));
    assert(!strcmp(digits, "50501000000001"));
    even[8] = 0x01;
    assert(!sim_decode_imsi(even, sizeof even, digits));
    assert(!strcmp(digits, "50501000000001"));
    even[1] = 0x59;
    assert(!sim_decode_imsi(even, sizeof even - 1, digits));
    assert(sim_decode_imsi(even, sizeof even, digits));
    assert(!strcmp(digits, "505010000000010"));
    even[2] = 0xF0;
    assert(!sim_decode_imsi(even, sizeof even, digits));
    SimCard card;
    assert(sim_init(&card, SIM_PROFILE_OPTUS));
    assert(!sim_set_binary(&card, GSM, IMSI, even, sizeof even));
    assert(!card.writes);
}

static void profiles(void)
{
    SimCard a, b;
    assert(!sim_init(NULL, SIM_PROFILE_DEFAULT) && !sim_init(&a, (SimProfile)3));
    assert(sim_init(&a, SIM_PROFILE_TELSTRA) && sim_init(&b, SIM_PROFILE_OPTUS));
    for (unsigned i = 0; i < 2; ++i) {
        SimCard *c = i ? &b : &a;
        assert(c->media.count == 95);
        const uint8_t *plmn = sim_file_data(c, GSM, 0x6F30, NULL);
        assert(plmn && plmn[0] == 5 && plmn[1] == 0xF5 && plmn[2] == (i + 1) * 16);
        assert(!memcmp(sim_file_data(c, GSM, LOCI, NULL) + 4, plmn, 3));
        assert(sim_file_data(c, GSM, IMSI, NULL)[3] == plmn[2]);
        char digits[16];
        assert(sim_decode_imsi(sim_file_data(c, GSM, IMSI, NULL), 9, digits));
        assert(!strcmp(digits, i ? "505020000000002" : "505010000000001"));
        assert(!memcmp(sim_file_data(c, GSM, 0x6F46, NULL) + 1,
                       i ? "Optus" : "Telstra", i ? 5 : 7));
        const uint8_t *id = sim_file_data(c, MF, 0x2FE2, NULL);
        unsigned sum = 0;
        for (unsigned j = 0; j < 19; ++j) {
            unsigned digit = (id[j/2] >> (j%2 * 4)) & 15;
            assert(digit <= 9);
            if (j%2)
                digit *= 2;
            sum += digit / 10 + digit % 10;
        }
        assert(sum % 10 == 0 && id[9] >> 4 == 15);
        reload(c);
    }
    assert(memcmp(sim_file_data(&a, MF, 0x2FE2, NULL), sim_file_data(&b, MF, 0x2FE2, NULL), 10));
    select_file(&a, GSM);
    select_file(&a, LOCI);
    CHECK(&a, 0x9000, 0xD6,0,7,2,0x12,0x34);
    assert(a.update.serial == 1 && a.update.df == GSM && a.update.fid == LOCI);
    assert(a.update.header[1] == 0xD6 && a.update.header[3] == 7 && a.update.len == 2);
    assert(sim_file_data(&a, DCS, LOCI, NULL)[7] == 0xFF);
    assert(sim_file_data(&b, GSM, LOCI, NULL)[7] == 0xFF);
    checkpoint(&a);
    CHECK(&a, 0x9000, 0xB0,0,7,2);
    assert(out[0] == 0x12 && out[1] == 0x34);
    reload(&a);
    assert(sim_file_data(&a, GSM, LOCI, NULL)[8] == 0x34);
    assert(!sim_set_binary(&a, GSM, LOCI, out, 2));
    assert(sim_set_binary(&a, GSM, LOCI, sim_file_data(&b, GSM, LOCI, NULL), 11));
    assert(!a.update.serial && a.writes == 1);
    sim_begin_epoch(&a);
    assert(!a.update.serial && !a.writes);
}

static void files(void)
{
    SimCard card, *c = &card;
    assert(sim_init(c, SIM_PROFILE_DEFAULT));
    checkpoint(c);
    CHECK(c, 0x9000, 0xC0,0,0,23);
    assert(out[4] == 0x3F && out[5] == 0 && out[14] == 4);
    CHECK(c, 0x6F00, 0xC0,0,0,23);  /* implicit selection only once */
    CHECK(c, 0x6717, 0xF2,0,0,24);
    CHECK(c, 0x6717, 0xF2,0,0,0);
    CHECK(c, 0x9000, 0xF2,0,0,22);
    assert(nout == 22 && out[4] == 0x3F);
    CHECK(c, 0x9000, 0xFA,0,0,0);
    CHECK(c, 0x9400, 0xB0,0,0,1);
    CHECK(c, 0x9404, 0xA4,0,0,2,0x6F,7);
    select_file(c, GSM);
    select_file(c, IMSI);
    CHECK(c, 0x9408, 0xB2,1,4,9);
    CHECK(c, 0x9402, 0xB0,0,9,1);
    CHECK(c, 0x9804, 0xD6,0,8,1,1);
    CHECK(c, 0x9404, 0xA4,0,0,2,0x6F,0x3A);
    assert(c->session.ef == IMSI && !c->writes);
    CHECK(c, 0x9804, 4,0,0,0);
    select_file(c, LOCI);
    CHECK(c, 0x9402, 0xD6,0,10,2,1,2);
    select_file(c, TEL);
    select_file(c, ADN);
    CHECK(c, 0x9804, 4,0,0,0);
    CHECK(c, 0x9000, 0x20,0,2,8,'5','6','7','8',255,255,255,255);
    CHECK(c, 0x9000, 4,0,0,0);
    CHECK(c, 0x9810, 0xB0,0,0,9);
    reload(c);
    select_file(c, TEL);
    select_file(c, ADN);
    assert(!out[11]);
    CHECK(c, 0x9804, 0x44,0,0,0);
    CHECK(c, 0x9000, 0x20,0,2,8,'5','6','7','8',255,255,255,255);
    CHECK(c, 0x9000, 0x44,0,0,0);
    CHECK(c, 0x9000, 0xB2,1,4,30);
    select_file(c, TEL);
    for (unsigned i = 0; i < 2; ++i) {
        unsigned size = i ? 176 : 30;
        select_file(c, i ? SMS : ADN);
        assert(out[13] == SIM_LINEAR && out[14] == size);
        CHECK(c, 0x9408, 0xB0,0,0,1);
        CHECK(c, 0x6700, 0xB2,1,4,1);
        uint8_t write[181] = {0xA0,0xDC,2,4,size};
        for (unsigned j = 0; j < size; ++j)
            write[j+5] = (uint8_t)(i + j * 37 + 2);
        assert(tx(c, write, size + 5) == 0x9000);
        assert(c->update.record == 2 && c->update.len == size);
        assert(!memcmp(c->update.data, write+5, size));
        checkpoint(c);
        assert(!c->session.record);
        CHECK(c, 0x9402, 0xB2,0,4,size);
        CHECK(c, 0x9000, 0xB2,2,4,size);
        assert(!memcmp(out, write+5, size));
        assert(!c->session.record);
        /* GSM 11.11 §§9.2.5–6. Older phones leave P1 nonzero in relative modes. */
        CHECK(c, 0x9000, 0xB2,47,2,size);
        assert(c->session.record == 1);
        CHECK(c, 0x9000, 0xB2,0,2,size);
        assert(c->session.record == 2);
        checkpoint(c);
        CHECK(c, 0x9000, 0xB2,1,4,size);
        assert(c->session.record == 2);
        CHECK(c, 0x9000, 0xB2,0,4,size);
        assert(!memcmp(out, write+5, size));
        CHECK(c, 0x9000, 0xB2,0,3,size);
        CHECK(c, 0x9402, 0xB2,0,3,size);
        assert(c->session.record == 1);
        CHECK(c, 0x9F01, 0xA2,0,0x12,2,write[5],write[6]);
        checkpoint(c);
        CHECK(c, 0x9000, 0xC0,0,0,1);
        assert(out[0] == 2);
        CHECK(c, 0x9404, 0xA2,0,2,2,write[5],write[6]);
        assert(c->session.record == 2);
    }
    reload(c);
    select_file(c, TEL);
    select_file(c, SMS);
    CHECK(c, 0x9000, 0xB2,2,4,176);
    assert(out[0] == 3 && out[175] == (uint8_t)(3 + 175*37));
    select_file(c, ADN);
    CHECK(c, 0x9000, 0xB2,2,4,30);
    assert(out[0] == 2);
    select_file(c, GSM);
    select_file(c, ACM);
    assert(out[13] == SIM_CYCLIC && out[7] == 0x40);
    CHECK(c, 0x9F06, 0x32,0,0,3,0,1,2);
    CHECK(c, 0x9000, 0xC0,0,0,6);
    assert(!memcmp(out, (uint8_t[]){0,1,2,0,1,2}, 6));
    CHECK(c, 0x9850, 0x32,0,0,3,255,255,255);
    CHECK(c, 0x9000, 0xDC,0,3,3,9,8,7);
    reload(c);
    select_file(c, GSM);
    select_file(c, ACM);
    CHECK(c, 0x9000, 0xB2,0,4,3);
    assert(out[0] == 9 && out[2] == 7);
    CHECK(c, 0x9000, 0xB2,0,2,3);
    assert(out[1] == 1 && out[2] == 2);
    CHECK(c, 0x9000, 0xB2,3,4,3);
    assert(c->session.record == 2);
    CHECK(c, 0x9000, 0xB2,0,2,3);
    assert(c->session.record == 3);
    CHECK(c, 0x9000, 0xB2,0,2,3);
    assert(c->session.record == 1 && out[0] == 9);
}

#define ONE '1','2','3','4',255,255,255,255
#define TWO '5','6','7','8',255,255,255,255
#define PUK '1','2','3','4','5','6','7','8'

/* GSM 11.11 §10.2.7, §11.5.1. Service 3 permits fixed dialling.
 * With service 2 available, the invalidation flag on EF_ADN selects it. */
static void fixed_dialling(void)
{
    SimCard card, *c = &card;
    uint8_t sst[14];
    size_t n;
    assert(sim_init(c, SIM_PROFILE_DEFAULT));
    const uint8_t *data = sim_file_data(c, GSM, 0x6F38, &n);
    assert(data && n == sizeof sst);
    memcpy(sst, data, n);
    sst[0] |= 0x10;                /* allocated but inactive in DCS */
    assert(sim_set_binary(c, DCS, 0x6F38, sst, n));
    sst[0] |= 0x20;
    assert(sim_set_binary(c, GSM, 0x6F38, sst, n));
    reload(c);
    select_file(c, GSM);
    select_file(c, IMSI);
    assert(out[11] && !c->writes);  /* allocated, still off */
    select_file(c, TEL);
    select_file(c, ADN);
    CHECK(c, 0x9000, 0x20,0,2,8,TWO);
    CHECK(c, 0x9000, 0x04,0,0,0);
    assert(sim_set_code(c, 0, "1234", NULL, 1));
    reload(c);
    CHECK(c, 0x9000, 0xC0,0,0,23);  /* activation via implicit MF */
    select_file(c, GSM);
    select_file(c, IMSI);
    assert(!out[11] && c->writes == 2 && !c->update.serial);
    CHECK(c, 0x9804, 0x44,0,0,0);
    CHECK(c, 0x9000, 0x20,0,1,8,ONE);
    CHECK(c, 0x9810, 0xB0,0,0,9);
    CHECK(c, 0x9000, 0x44,0,0,0);
    CHECK(c, 0x9000, 0xB0,0,0,9);
    checkpoint(c);
    select_file(c, LOCI);
    assert(!out[11]);
    CHECK(c, 0x9000, 0x44,0,0,0);
    select_file(c, IMSI);
    assert(out[11]);                /* no second invalidation */
    select_file(c, DCS);
    select_file(c, LOCI);
    assert(out[11]);                /* no active service 3 here */
    sim_reset(c);
    select_file(c, GSM);
    CHECK(c, 0x9000, 0x20,0,1,8,ONE);
    select_file(c, LOCI);
    assert(!out[11]);
    CHECK(c, 0x9000, 0x44,0,0,0);
    select_file(c, IMSI);
    assert(!out[11]);
    CHECK(c, 0x9000, 0x44,0,0,0);
    select_file(c, TEL);
    select_file(c, ADN);
    CHECK(c, 0x9804, 0x44,0,0,0);
    CHECK(c, 0x9000, 0x20,0,2,8,TWO);
    CHECK(c, 0x9000, 0x44,0,0,0);
    reload(c);
    select_file(c, GSM);
    select_file(c, LOCI);
    assert(out[11] && !c->writes);
    sst[0] &= (uint8_t)~0x0C;       /* no service 2: FDN always on */
    assert(sim_set_binary(c, GSM, 0x6F38, sst, n));
    reload(c);
    select_file(c, GSM);
    select_file(c, IMSI);
    assert(!out[11] && c->writes == 2);
}

static void verification(void)
{
    SimCard card, *c = &card;
    assert(sim_init(c, SIM_PROFILE_DEFAULT));
    assert(!sim_set_code(c, 0, "12", NULL, 1));
    assert(!sim_set_code(c, 1, "123x", NULL, 1));
    assert(!sim_set_code(c, 1, NULL, "", 1));
    CHECK(c, 0x9808, 0x20,0,1,8,ONE);
    CHECK(c, 0x9000, 0x28,0,1,8,ONE);
    sim_reset(c);
    select_file(c, GSM);
    assert(!(out[13] & 0x80));
    select_file(c, IMSI);
    CHECK(c, 0x9804, 0xB0,0,0,9);
    CHECK(c, 0x9000, 0x20,0,2,8,TWO);
    CHECK(c, 0x9804, 0xB0,0,0,9);
    CHECK(c, 0x9804, 0x20,0,1,8,TWO);
    checkpoint(c);
    assert(c->session.verified == 2 && c->media.codes[0].tries == 2);
    CHECK(c, 0x9804, 0x20,0,1,8,TWO);
    reload(c);
    CHECK(c, 0x9840, 0x20,0,1,8,TWO);
    CHECK(c, 0x9840, 0x20,0,1,8,ONE);
    CHECK(c, 0x9804, 0x2C,0,0,16,TWO,ONE);
    reload(c);
    select_file(c, MF);
    assert(out[18] == 0x80 && out[19] == 0x89);
    CHECK(c, 0x9000, 0x2C,0,0,16,PUK,TWO);
    sim_reset(c);
    CHECK(c, 0x9000, 0x20,0,1,8,TWO);
    select_file(c, GSM);
    select_file(c, IMSI);
    checkpoint(c);
    CHECK(c, 0x9000, 0xB0,0,0,9);
    CHECK(c, 0x9804, 0x2C,0,0,16,TWO,ONE);
    assert((c->session.verified & 1) && c->media.codes[0].tries == 3 &&
           c->media.codes[0].puk_tries == 9);
    CHECK(c, 0x9000, 0x2C,0,0,16,PUK,TWO);
    CHECK(c, 0x9000, 0x24,0,1,16,TWO,ONE);
    reload(c);
    CHECK(c, 0x9000, 0x26,0,1,8,ONE);
    reload(c);
    assert(!c->media.codes[0].enabled && c->media.codes[0].puk_tries == 10);
    assert(sim_set_code(c, 0, "0000", "00000000", 1));
    for (unsigned i = 0; i < 3; ++i)
        CHECK(c, i == 2 ? 0x9840 : 0x9804, 0x20,0,1,8,TWO);
    for (unsigned i = 0; i < 10; ++i)
        CHECK(c, i == 9 ? 0x9840 : 0x9804, 0x2C,0,0,16,PUK,ONE);
    reload(c);
    CHECK(c, 0x9840, 0x2C,0,0,16,'0','0','0','0','0','0','0','0',ONE);
}

static void fetch(SimCard *c, unsigned command, unsigned sw)
{
    assert((sw >> 8) == 0x91);
    unsigned n = sw & 255;
    checkpoint(c);
    CHECK(c, 0x6700, 0x12,0,0,n-1);
    CHECK(c, 0x9000, 0x12,0,0,n);
    assert((unsigned)nout == n && out[0] == 0xD0 && out[5] == command);
    assert(out[4] == c->session.toolkit.number && out[1] == n - 2);
    checkpoint(c);
}

static unsigned answer(SimCard *c, unsigned result, const uint8_t *extra, unsigned n)
{
    uint8_t cmd[50] = {0xA0,0x14,0,0,12+n,0x81,3,0,0,0,0x82,2,0x82,0x81,0x83,1,result};
    memcpy(cmd + 7, c->session.toolkit.command + 4, 3);
    if (n)
        memcpy(cmd + 17, extra, n);
    return tx(c, cmd, 17 + n);
}

#define CHOICE(c, id) APDU(c, 0xC2,0,0,9,0xD3,7,0x82,2,1,0x81,0x90,1,id)

static void toolkit(SimProfile profile)
{
    SimCard card, *c = &card;
    assert(sim_init(c, profile));
    assert(sim_file_data(c, GSM, 0x6FAE, NULL)[0] == 3);
    assert((sim_file_data(c, GSM, 0x6F38, NULL)[7] & 3) == 3);
    CHECK(c, 0x9000, 0x10,0,0,4,9,1,0,0x20); /* no display support */
    CHECK(c, 0x9400, 0x12,0,0,1);
    assert(CHOICE(c, 1) == 0x6A80);
    select_file(c, TEL);
    select_file(c, ADN);
    uint8_t r[35] = {0xA0,0xDC,1,4,30,'D','C','T','3'};
    memset(r + 9, 0xFF, 26);
    assert(tx(c, r, sizeof r) == 0x9000);
    reload(c);
    select_file(c, GSM);
    CHECK(c, 0x9F0F, 0xA4,0,0,2,0x6F,7);
    fetch(c, 0x25, APDU(c, 0x10,0,0,4,9,1,0x15,0x21));
    assert(!memcmp(out + 13, profile == SIM_PROFILE_OPTUS ? "Optus" : "Telstra",
                   profile == SIM_PROFILE_OPTUS ? 5 : 7));
    CHECK(c, 0x6A80, 0x14,0,0,1,0);
    assert(answer(c, 0, NULL, 0) == 0x9000);
    assert(c->session.toolkit.installed);
    CHECK(c, 0x6F00, 0xC0,0,0,15); /* TERMINAL PROFILE interrupted SELECT */
    assert(c->session.ef == IMSI);
    CHECK(c, 0x6A80, 0xC2,0,0,3,0xD3,0x81,0xFF);
    assert(CHOICE(c, 9) == 0x6A80);
    fetch(c, 0x21, CHOICE(c, 1));
    assert(CHOICE(c, 1) == 0x9300);
    assert(answer(c, 0x10, NULL, 0) == 0x9000);
    fetch(c, 0x24, CHOICE(c, 2));
    fetch(c, 0x21, answer(c, 0, (uint8_t[]){0x90,1,1}, 3));
    assert(!memcmp(out + 14, "Contacts: 1/50", 14));
    assert(answer(c, 0, NULL, 0) == 0x9000);
    fetch(c, 0x23, CHOICE(c, 3));
    fetch(c, 0x21, answer(c, 0, (uint8_t[]){0x8D,2,4,'1'}, 4));
    assert(!memcmp(out + 14, "DCT3", 4));
    assert(answer(c, 0, NULL, 0) == 0x9000);
    fetch(c, 0x20, CHOICE(c, 4));
    assert(answer(c, 0, NULL, 0) == 0x9000);
    assert(c->session.df == GSM && c->session.ef == IMSI && c->writes == 0);
    sim_reset(c);
    fetch(c, 0x25, APDU(c, 0x10,0,0,4,9,1,1,0x20));
    assert(answer(c, 0x30, NULL, 0) == 0x9000);
    assert(!c->session.toolkit.installed);
}

static void authentication(void)
{
    SimCard c;
    uint8_t key[16], challenge[16], vector[12], response[12];
    assert(sim_init(&c, SIM_PROFILE_TELSTRA));
    for (unsigned i = 0; i < 16; ++i) challenge[i] = (uint8_t)i;
    sim_auth_vector(c.media.key, challenge, vector);
    memset(key, 0xFF, 15);
    key[15] = 7;
    sim_set_test_key(&c, key);
    reload(&c);
    CHECK(&c, 0x9804, 0x88,0,0,16,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15);
    select_file(&c, GSM);
    CHECK(&c, 0x9F0C, 0x88,0,0,16,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15);
    checkpoint(&c);
    CHECK(&c, 0x9000, 0xC0,0,0,4);
    uint8_t prefix[4];
    memcpy(prefix, out, sizeof prefix);
    checkpoint(&c);
    CHECK(&c, 0x6F00, 0xC0,0,0,8);
    CHECK(&c, 0x9F0C, 0x88,0,0,16,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15);
    CHECK(&c, 0x9000, 0xC0,0,0,12);
    memcpy(response, out, sizeof response);
    assert(!memcmp(prefix, response, sizeof prefix));
    const uint8_t expected[] = {0xE6,0xF6,4,0xC9,0x2A,0x93,0x6F,0x75,0x50,0x91,0x28,0};
    assert(!memcmp(response, expected, 12));
    assert(memcmp(vector, response, 12));

    /* An older DCS handset selects DF_DCS1800 for the GSM application.
     * Use the same card key and a selected child EF, including a reset and
     * a pending response restored across a checkpoint. */
    assert(sim_set_code(&c, 0, "1234", NULL, 1));
    reload(&c);
    select_file(&c, DCS);
    CHECK(&c, 0x9804, 0x88,0,0,16,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15);
    CHECK(&c, 0x9000, 0x20,0,1,8,ONE);
    select_file(&c, LOCI);
    CHECK(&c, 0x9F0C, 0x88,0,0,16,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15);
    checkpoint(&c);
    CHECK(&c, 0x9000, 0xC0,0,0,12);
    assert(nout == 12 && !memcmp(expected, out, 12));
    assert(c.session.df == DCS && c.session.ef == LOCI);
    select_file(&c, TEL);
    CHECK(&c, 0x9804, 0x88,0,0,16,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15);
    select_file(&c, 0x7F40);
    CHECK(&c, 0x9804, 0x88,0,0,16,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15);
}

static void malformed(void)
{
    SimCard c, before;
    assert(sim_init(&c, SIM_PROFILE_DEFAULT));
    uint8_t image[SIM_IMAGE_MAX];
    size_t n = sim_save(&c, image, sizeof image);
    before = c;
    for (size_t i = 0; i < n; i += 13)
        assert(!sim_load(&c, image, i));
    for (size_t i = 0; i < n; i += 7) {
        image[i] ^= 1;
        assert(!sim_load(&c, image, n));
        image[i] ^= 1;
    }
    assert(!memcmp(&before, &c, sizeof c));
    assert(sim_transceive(&c, image, 5, out, 257) == -1);
    assert(tx(&c, image, 4) == 0x6700);
    CHECK(&c, 0x9F17, 0xA4,0,0,2,0x3F,0);
    assert(tx(&c, image, 5) == 0x6E00);
    CHECK(&c, 0x6F00, 0xC0,0,0,23); /* even a rejected class breaks the pair */
    CHECK(&c, 0x6700, 0xD6,0,0,2,0);
    CHECK(&c, 0x6700, 0xD6,0,0,0);
    CHECK(&c, 0x6D00, 0xFF,0,0,0);
    CHECK(&c, 0x6B00, 0xA4,1,0,2,0x3F,0);
    CHECK(&c, 0x6F00, 0xC0,0,0,1);
    CHECK(&c, 0x6700, 0x88,0,0,1,0);
    sim_destroy(&c);
    assert(!sim_image_size(&c));
}

static void sms_capacity(void)
{
    SimCard standard, small;
    assert(sim_init(&standard, SIM_PROFILE_DEFAULT));
    assert(!sim_init_with_sms_records(&small, SIM_PROFILE_DEFAULT, 0));
    assert(!sim_init_with_sms_records(&small, SIM_PROFILE_DEFAULT, SIM_SMS_RECORDS + 1));
    assert(sim_init_with_sms_records(&small, SIM_PROFILE_DEFAULT, 2));
    reload(&small);
    assert(small.media.count == standard.media.count);
    for (unsigned i = 0; i < standard.media.count; i++) {
        const SimFile *f = &standard.media.files[i];
        size_t n = 0;
        const uint8_t *data = sim_file_data(&small, f->df, f->fid, &n);
        assert(data && n == (f->fid == 0x6F3C ? 352 : f->size));
        assert(!memcmp(data, standard.media.bytes + f->offset, n));
        if (f->fid == 0x6F3C)
            for (size_t j = 0; j < n; j++) assert(data[j] == (j % 176 ? 255 : 0));
    }
}

static void network_copy(void)
{
    SimCard source, copy;
    uint8_t before[SIM_IMAGE_MAX], saved[SIM_IMAGE_MAX], after[SIM_IMAGE_MAX];
    const uint8_t plmn[] = {0x02, 0xf8, 0x10};
    uint8_t spn[17];
    memset(spn, 0xff, sizeof spn);
    memcpy(spn, "\0Test", 5);
    assert(sim_init_with_sms_records(&source, SIM_PROFILE_OPTUS, 2));
    select_file(&source, TEL);
    for (unsigned i = 0; i < 2; ++i) {
        select_file(&source, i ? SMS : ADN);
        uint8_t record[181] = {0xa0,0xdc,1,4,i ? 176 : 30,1,2,3,4};
        assert(tx(&source, record, record[4] + 5u) == 0x9000);
    }
    size_t n = sim_snapshot_save(&source, before, sizeof before);
    assert(n && !sim_save_network(&source, plmn, spn, saved, 1));
    assert(!sim_save_network(&source, (uint8_t[]){0, 0xf0, 0xaa}, spn, saved, sizeof saved));
    size_t size = sim_save_network(&source, plmn, spn, saved, sizeof saved);
    assert(size && sim_load(&copy, saved, size));
    assert(copy.media.application == SIM_PROFILE_DEFAULT);
    assert(!memcmp(source.media.key, copy.media.key, sizeof copy.media.key));
    assert(!memcmp(source.media.codes, copy.media.codes, sizeof copy.media.codes));
    for (unsigned i = 0; i < source.media.count; i++) {
        const SimFile *f = &source.media.files[i];
        size_t len;
        const uint8_t *b = sim_file_data(&copy, f->df, f->fid, &len);
        assert(b && len == f->size);
        if (f->df == TEL || f->df == MF)
            assert(!memcmp(b, source.media.bytes + f->offset, len));
        if (f->fid == IMSI) {
            char digits[16];
            assert(sim_decode_imsi(b, len, digits) && !strncmp(digits, "20801", 5));
            assert(!memcmp(b + 4, source.media.bytes + f->offset + 4, len - 4));
        }
        if (f->fid == LOCI) assert(!memcmp(b + 4, plmn, 3) && b[10] == 1);
        if (f->fid == 0x6F20) assert(b[8] == 7);
        if (f->fid == 0x6F46) assert(!memcmp(b, spn, 17));
    }
    size = sim_save_network(&source, NULL, spn, saved, sizeof saved);
    assert(size && sim_load(&copy, saved, size));
    assert(copy.media.application == SIM_PROFILE_OPTUS);
    assert(!memcmp(sim_file_data(&copy, GSM, IMSI, NULL), sim_file_data(&source, GSM, IMSI, NULL), 9));
    assert(sim_snapshot_save(&source, after, sizeof after) == n && !memcmp(before, after, n));
}

int main(void)
{
    network_copy();
    sms_capacity();
    identity();
    profiles();
    files();
    verification();
    fixed_dialling();
    authentication();
    toolkit(SIM_PROFILE_TELSTRA);
    toolkit(SIM_PROFILE_OPTUS);
    malformed();
    printf("GSM SIM standalone tests passed (instance %zu bytes)\n", sizeof(SimCard));
    return 0;
}
