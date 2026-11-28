// ROM6 identity preparation against the curated 2100 store-A geometry.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "services/rom6_identity.h"

#define IMG_LEN 0x200000u
#define EE_OFF 0x1F0000u
#define EE_LEN 0x010000u
#define FRAME_OFF (EE_OFF + 0xC000u)
#define PAYLOAD_OFF (FRAME_OFF + 0x26u)

static const uint8_t FRAME[0x26] = {
    0xF0,0xF0,0xFF,0xF8,0x00,0x01,0x45,0x45,0x50,0x52,0x4F,0x4D,0x00,0x00,0x00,0xCA,
    0xFF,0xFF,0x00,0x01,0x00,0x00,0x00,0xC8,0x00,0x03,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0x00,0x78,0x48,0x00,0x00,0x00,
};

static const uint8_t MSID_3310[13] = {
    0x83,0xFE,0x93,0xA2,0x8E,0x7F,0x04,0x0B,0xE2,0x4A,0x9B,0xD4,0xA5
};
static const uint8_t TGT_IMEI[12] = {
    0xCB,0x51,0xC1,0x1A,0x8C,0x7B,0x06,0x06,0xC0,0x1A,0xD0,0xEE
};
static const uint8_t TGT_FAID[12] = {
    0x33,0x45,0x23,0x8F,0xB6,0x29,0x90,0x94,0x74,0xFA,0x15,0x84
};
static const uint8_t TGT_LOCK1[12] = {
    0xC7,0x5E,0xAD,0x62,0x18,0x2C,0x2C,0x6D,0x25,0xDA,0xCE,0x20
};
static const uint8_t TGT_LOCK2[12] = {
    0xF2,0x6E,0xC6,0xEF,0xB7,0x8E,0x2F,0x2C,0x27,0x86,0x9E,0x2C
};
static const uint8_t TGT_BCD[7] = { 0x35,0x01,0x04,0x20,0x95,0x32,0x46 };
static const uint8_t TGT_COBBA[4] = { 0x00,0xE5,0x44,0xE7 };
static const uint8_t TGT_MSID[13] = {
    0x83,0x8B,0xAF,0x09,0x99,0xA2,0x6D,0x28,0xEC,0xA1,0xEE,0x19,0x8B
};

static void mkcfg(Rom6IdentityConfig* cfg) {
    memset(cfg, 0, sizeof *cfg);
    cfg->key_lo = ROM6_ID_KEY_LO_DEFAULT;
    cfg->key_hi = ROM6_ID_KEY_HI_DEFAULT;
    cfg->dsp_key[0] = 0x00;
    cfg->dsp_key[1] = 0x16;
    cfg->dsp_key[2] = 0x00;
    cfg->dsp_key[3] = 0x10;
}

static void init_storea(uint8_t* img) {
    uint8_t* frame = img + FRAME_OFF;
    memset(img, 0xFF, IMG_LEN);
    memcpy(frame, FRAME, sizeof FRAME);
    frame[0x22] = 0x13;
    frame[0x23] = 0x90;
    frame[0x26 + 0x04A2] = 0x00;
    frame[0x26 + 0x04A3] = 0x08;
    memcpy(frame + 0x26 + 0x04A4, "\x52\xF0\x31", 3);
    img[EE_OFF - 4] = 0x12;
    img[EE_OFF - 3] = 0x34;
    img[EE_OFF - 2] = 0x56;
    img[EE_OFF - 1] = 0x78;
}

static void test_first_bake_journals_arfcn_and_is_idempotent(void) {
    uint8_t* img = (uint8_t*)malloc(IMG_LEN);
    uint8_t* before = (uint8_t*)malloc(IMG_LEN);
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    const size_t joff = PAYLOAD_OFF + 0x1390;
    assert(img && before);
    init_storea(img);
    mkcfg(&cfg);
    assert(rom6_identity_prepare(img, IMG_LEN, EE_OFF, EE_LEN, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_BAKED);
    // Short journal entry: length=2, check8=A4, logical=04A2, value=FFFF.
    assert(img[joff + 0] == 0x08 && img[joff + 1] == 0xA4);
    assert(img[joff + 2] == 0x04 && img[joff + 3] == 0xA2);
    assert(img[joff + 4] == 0xFF && img[joff + 5] == 0xFF);
    assert(img[PAYLOAD_OFF + 0x04A2] == 0x00);
    assert(img[PAYLOAD_OFF + 0x04A3] == 0x08);
    assert(!memcmp(img + PAYLOAD_OFF + 0x04A4, "\x52\xF0\x31", 3));

    memcpy(before, img, IMG_LEN);
    assert(rom6_identity_prepare(img, IMG_LEN, EE_OFF, EE_LEN, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_CONSISTENT);
    assert(!memcmp(before, img, IMG_LEN));
    free(before);
    free(img);
    puts("[rom6id-2100] first bake journals 0503=FFFF with valid check8; repeat is byte-identical");
}

static void test_corrupt_check8_does_not_mask_flat_seed(void) {
    uint8_t* img = (uint8_t*)malloc(IMG_LEN);
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    const size_t joff = PAYLOAD_OFF + 0x1390;
    assert(img);
    init_storea(img);
    // A framed but checksum-invalid 0503=FFFF entry is ignored. The flat value
    // remains ARFCN 8, so bake appends a new, valid virgin entry.
    img[joff + 0] = 0x08;
    img[joff + 1] = 0x00;
    img[joff + 2] = 0x04;
    img[joff + 3] = 0xA2;
    img[joff + 4] = 0xFF;
    img[joff + 5] = 0xFF;
    mkcfg(&cfg);
    assert(rom6_identity_prepare(img, IMG_LEN, EE_OFF, EE_LEN, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_BAKED);
    assert(img[joff + 1] == 0x00); // original corrupt record is preserved
    assert(img[joff + 6] == 0x08 && img[joff + 7] == 0xA4);
    assert(img[joff + 8] == 0x04 && img[joff + 9] == 0xA2);
    assert(img[joff + 10] == 0xFF && img[joff + 11] == 0xFF);
    free(img);
    puts("[rom6id-2100] corrupt check8 ignored; valid journal entry appended");
}

static void test_coherent_image_is_preserved(void) {
    uint8_t* img = (uint8_t*)malloc(IMG_LEN);
    uint8_t* before = (uint8_t*)malloc(IMG_LEN);
    uint8_t* payload;
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    assert(img && before);
    init_storea(img);
    payload = img + PAYLOAD_OFF;
    memcpy(payload + ROM6_ID_OFF_IMEI, TGT_IMEI, sizeof TGT_IMEI);
    memcpy(payload + ROM6_ID_OFF_BCD, TGT_BCD, sizeof TGT_BCD);
    payload[ROM6_ID_OFF_BCD + 7] = 0xFF;
    memcpy(payload + ROM6_ID_OFF_FAID, TGT_FAID, sizeof TGT_FAID);
    memcpy(payload + ROM6_ID_OFF_LOCK1, TGT_LOCK1, sizeof TGT_LOCK1);
    memcpy(payload + ROM6_ID_OFF_LOCK2, TGT_LOCK2, sizeof TGT_LOCK2);
    mkcfg(&cfg);
    memcpy(cfg.dsp_key, TGT_COBBA, sizeof TGT_COBBA);
    memcpy(before, img, IMG_LEN);
    assert(rom6_identity_prepare(img, IMG_LEN, EE_OFF, EE_LEN, TGT_MSID,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_CONSISTENT);
    assert(!memcmp(before, img, IMG_LEN));
    free(before);
    free(img);
    puts("[rom6id-2100] coherent records preserve flat 0503 and journal byte-for-byte");
}

static const uint8_t IMEI14_4901_BCD[8] =
    { 0x49,0x01,0x54,0x20,0x21,0x00,0x01,0xFF };

static void test_2100_seccksum_stale_journal_entry_is_completed(void) {
    uint8_t* img = (uint8_t*)malloc(IMG_LEN);
    uint8_t before[6];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    const size_t joff = PAYLOAD_OFF + 0x1390;
    assert(img);
    init_storea(img);
    memcpy(img + PAYLOAD_OFF + ROM6_ID_OFF_BCD, IMEI14_4901_BCD,
           sizeof IMEI14_4901_BCD);
    // Stale donor seccode-checksum cell: logical 0x066A len 2, value 0x030F.
    img[joff + 0] = 0x08;
    img[joff + 1] = 0x82;
    img[joff + 2] = 0x06;
    img[joff + 3] = 0x6A;
    img[joff + 4] = 0x03;
    img[joff + 5] = 0x0F;
    mkcfg(&cfg);
    assert(rom6_identity_prepare(img, IMG_LEN, EE_OFF, EE_LEN, MSID_3310,
                                 "49015420210001", &cfg, &rep) == ROM6_ID_BAKED);
    // Completed from the baked identity: sum16("490154202100014")+0x11=0x0302.
    assert(img[joff + 0] == 0x08 && img[joff + 1] == 0x75);
    assert(img[joff + 2] == 0x06 && img[joff + 3] == 0x6A);
    assert(img[joff + 4] == 0x03 && img[joff + 5] == 0x02);
    memcpy(before, img + joff, sizeof before);
    // Second run: already coherent, the cell is byte-identical.
    rom6_identity_prepare(img, IMG_LEN, EE_OFF, EE_LEN, MSID_3310,
                          "49015420210001", &cfg, &rep);
    assert(!memcmp(before, img + joff, sizeof before));
    free(img);
    puts("[rom6id-2100] stale seccode cell completed to 0x0302 and stable");
}

int main(void) {
    test_first_bake_journals_arfcn_and_is_idempotent();
    test_corrupt_check8_does_not_mask_flat_seed();
    test_coherent_image_is_preserved();
    test_2100_seccksum_stale_journal_entry_is_completed();
    return 0;
}
