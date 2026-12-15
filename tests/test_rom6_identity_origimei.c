// ROM6 OrigIMEI slot rule (v6): the provisioner repairs the OrigIMEI
// record at the profile's FFS mirror slot (5210: 0x15C, 8250: 0x13C) to the
// provisioned identity (block BCD when valid, profile fallback otherwise),
// XOR-0x65, so OrigIMEI/BCD/FAID/DSP share one source. A firmware byte-sum
// covers the record window [0x120,0x254) with expected bytes at +0x154 and
// a u16-BE field at +0x254 (8250 v6.02, live-proven); the fill reseals the
// field (field' = sum' - hi - lo) whenever the pre-write window verifies,
// else leaves it alone (5210/3310 windows do not verify). Slot 0 disables
// the rule. The fill + reseal run before the bake's reseal/ckdir/faid step.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "services/dct3_calcul.h"
#include "services/rom6_identity.h"

#define IMG_LEN 0x400000u
#define EE_OFF 0x380000u
#define EE_LEN 0x80000u
#define FRAME_OFF (EE_OFF + 0x60000u)
#define PAYLOAD_OFF (FRAME_OFF + 0x26u)
#define SLOT_OFF(slot) (PAYLOAD_OFF + (slot))
#define STORED_OFF(slot) (SLOT_OFF(slot) + 8u)

static const uint8_t FRAME[0x26] = {
    0xF0,0xF0,0xFF,0xF8,0x00,0x01,0x45,0x45,0x50,0x52,0x4F,0x4D,0x00,0x00,0x00,0xCA,
    0xFF,0xFF,0x00,0x01,0x00,0x00,0x00,0xC8,0x00,0x03,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0x00,0x78,0x48,0x00,0x00,0x00,
};

static const uint8_t MSID_5210[13] = {
    0x83,0xF2,0xF7,0xA1,0x7A,0x8D,0x00,0x62,0x77,0x77,0x40,0xC3,0x6B
};

static const uint8_t EXPECT_STORED[8] = {
    0x2C,0x64,0x31,0x45,0x37,0x75,0x64,0xEA
};

// Checksum window (firmware record-verification, see CSUM_* in
// rom6_identity.c): mirror offsets, flash-relative to the frame payload.
#define WINBASE (FRAME_OFF + 0x26u + 0x120u)
#define WINLEN 0x134u
#define WINEXP (WINBASE + 0x34u)
#define WINFIELD (WINBASE + 0x134u)

// Independent recompute of the firmware's D over a test window.
static uint16_t test_csum_D_at(const uint8_t* img, size_t winbase) {
    uint32_t sum = 0;
    size_t i;
    for (i = 0; i < WINLEN; ++i)
        sum += img[winbase + i];
    return (uint16_t)((sum - img[winbase + 0x34u] -
                       img[winbase + 0x35u]) & 0xFFFFu);
}

static uint16_t test_csum_field_at(const uint8_t* img, size_t winbase) {
    return (uint16_t)(((uint16_t)img[winbase + 0x134u] << 8) |
                       img[winbase + 0x135u]);
}

static void test_csum_write_field_at(uint8_t* img, size_t winbase,
                                     uint16_t d) {
    img[winbase + 0x134u] = (uint8_t)(d >> 8);
    img[winbase + 0x135u] = (uint8_t)(d & 0xFFu);
}

static uint16_t test_csum_D(const uint8_t* img) {
    return test_csum_D_at(img, WINBASE);
}

static uint16_t test_csum_field(const uint8_t* img) {
    return test_csum_field_at(img, WINBASE);
}

static void test_csum_write_field(uint8_t* img, uint16_t d) {
    test_csum_write_field_at(img, WINBASE, d);
}

static void mkcfg(Rom6IdentityConfig* cfg, uint32_t slot) {
    memset(cfg, 0, sizeof *cfg);
    cfg->key_lo = ROM6_ID_KEY_LO_DEFAULT;
    cfg->key_hi = ROM6_ID_KEY_HI_DEFAULT;
    cfg->origimei_slot = slot;
    cfg->dsp_key[0] = 0x00;
    cfg->dsp_key[1] = 0x16;
    cfg->dsp_key[2] = 0x00;
    cfg->dsp_key[3] = 0x10;
}

static void init_store(uint8_t* img) {
    uint8_t* frame = img + FRAME_OFF;
    memset(img, 0xFF, IMG_LEN);
    memcpy(frame, FRAME, sizeof FRAME);
    frame[0x22] = 0x70;
    frame[0x23] = 0x00;
    img[EE_OFF - 4] = 0x12;
    img[EE_OFF - 3] = 0x34;
    img[EE_OFF - 2] = 0x56;
    img[EE_OFF - 1] = 0x78;
}

static void test_origimei_virgin_bcd_fills_without_reseal(void) {
    // Virgin BCD: the slot fills from the profile fallback (shared source
    // with FAID/DSP), but the factory window (all FF) does NOT verify, so
    // the checksum field is left alone (5210/3310 shape: no check there).
    uint8_t* img = (uint8_t*)malloc(IMG_LEN);
    uint8_t* before = (uint8_t*)malloc(IMG_LEN);
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    assert(img && before);
    init_store(img);
    memcpy(before, img, IMG_LEN);
    mkcfg(&cfg, 0x15Cu);
    assert(calcul_luhn("49015420521001") == 8);
    assert(rom6_identity_prepare(img, IMG_LEN, EE_OFF, EE_LEN, MSID_5210,
                                 "49015420521001", &cfg, &rep) == ROM6_ID_BAKED);
    assert(!memcmp(img + STORED_OFF(0x15Cu), EXPECT_STORED, sizeof EXPECT_STORED));
    assert(img[WINFIELD] == 0xFF && img[WINFIELD + 1] == 0xFF);
    // A repeat provision over the now-matching record is byte-identical.
    memcpy(before, img, IMG_LEN);
    assert(rom6_identity_prepare(img, IMG_LEN, EE_OFF, EE_LEN, MSID_5210,
                                 "49015420521001", &cfg, &rep) == ROM6_ID_CONSISTENT);
    assert(!memcmp(img, before, IMG_LEN));
    free(img);
    free(before);
    puts("[rom6id-origimei] virgin fill from fallback, checksum field untouched; repeat identical");
}

static void test_origimei_bunk_slot_mirrors_bcd_and_reseals(void) {
    // Donor bunk (zeros/format bytes) over DONOR BCD (deliberately ≠ the
    // profile fallback), with a factory-consistent checksum window (expected
    // FF FF, field = D_factory): the slot must mirror the block's own BCD
    // and the field must be resealed to the post-write D (field' ==
    // independent recompute, field' != field). This is the 8250 shape that
    // registers: content + checksum coherent.
    uint8_t* img = (uint8_t*)malloc(IMG_LEN);
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    static const uint8_t bunk[8] = { 0x07,0x01,0x00,0x00,0x00,0x00,0x00,0x00 };
    static const uint8_t donor_bcd[7] = { 0x35,0x00,0x00,0x00,0x00,0x00,0x00 };
    static const char donor_digits[15] = "35000000000000";
    uint8_t expect[8];
    uint16_t df, dfresh;
    int d15, i;
    assert(img);
    init_store(img);
    memcpy(img + PAYLOAD_OFF + ROM6_ID_OFF_BCD, donor_bcd, sizeof donor_bcd);
    img[PAYLOAD_OFF + ROM6_ID_OFF_BCD + 7] = 0xFF;
    memcpy(img + STORED_OFF(0x15Cu), bunk, sizeof bunk);
    df = test_csum_D(img);
    test_csum_write_field(img, df);
    assert(test_csum_field(img) == df && df != 0);
    mkcfg(&cfg, 0x15Cu);
    assert(rom6_identity_prepare(img, IMG_LEN, EE_OFF, EE_LEN, MSID_5210,
                                 "49015420521001", &cfg, &rep) == ROM6_ID_BAKED);
    d15 = calcul_luhn(donor_digits);
    assert(d15 >= 0 && d15 <= 9);
    for (i = 0; i < 7; ++i)
        expect[i] = (uint8_t)(((donor_digits[2 * i] - '0') << 4 |
                               (donor_digits[2 * i + 1] - '0')) ^ 0x65);
    expect[7] = (uint8_t)(((uint8_t)d15 << 4) | 0x0Fu) ^ 0x65;
    assert(!memcmp(img + STORED_OFF(0x15Cu), expect, sizeof expect));
    assert(memcmp(img + STORED_OFF(0x15Cu), EXPECT_STORED, sizeof EXPECT_STORED));
    // The field follows the A8 write: independent recompute must match.
    dfresh = test_csum_D(img);
    assert(dfresh != 0 && dfresh != df);
    assert(test_csum_field(img) == dfresh);
    free(img);
    puts("[rom6id-origimei] bunk mirrors donor BCD and checksum field resealed");
}

static void test_origimei_consistent_path_fills_virgin_slot(void) {
    // A previously-baked (CONSISTENT) image with a virgin OrigIMEI slot:
    // the bake path never runs for it, so the fill must happen on the
    // consistent path too — keyed on the verified block BCD. This is the
    // persisted-EEPROM case (NokTool reads 6565... without it).
    uint8_t* img = (uint8_t*)malloc(IMG_LEN);
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    assert(img);
    init_store(img);
    // First provision with the rule disabled: bakes records, slot untouched.
    mkcfg(&cfg, 0);
    assert(rom6_identity_prepare(img, IMG_LEN, EE_OFF, EE_LEN, MSID_5210,
                                 "49015420521001", &cfg, &rep) == ROM6_ID_BAKED);
    assert(img[STORED_OFF(0x15Cu)] == 0xFF);
    // Second provision with the slot enabled: CONSISTENT + slot filled with
    // the verified (baked) digits.
    mkcfg(&cfg, 0x15Cu);
    assert(rom6_identity_prepare(img, IMG_LEN, EE_OFF, EE_LEN, MSID_5210,
                                 "49015420521001", &cfg, &rep) == ROM6_ID_CONSISTENT);
    assert(!memcmp(img + STORED_OFF(0x15Cu), EXPECT_STORED, sizeof EXPECT_STORED));
    free(img);
    puts("[rom6id-origimei] consistent path fills virgin slot with verified digits");
}

static void test_origimei_disabled_slot_is_ignored(void) {
    uint8_t* img = (uint8_t*)malloc(IMG_LEN);
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    assert(img);
    init_store(img);
    // Slot 0 (model without an RE'd slot): the rule must not fire.
    mkcfg(&cfg, 0);
    rom6_identity_prepare(img, IMG_LEN, EE_OFF, EE_LEN, MSID_5210,
                          "49015420521001", &cfg, &rep);
    assert(img[STORED_OFF(0x15Cu)] == 0xFF);
    free(img);
    puts("[rom6id-origimei] slot 0 leaves the record virgin");
}

// 8250 (NSM-3D) geometry: file-relative EEPROM window 0x1D0000/0x30000,
// record slot 0x13C.
#define IMG8250_LEN 0x200000u
#define EE8250_OFF 0x1D0000u
#define EE8250_LEN 0x30000u
#define FRAME8250_OFF (EE8250_OFF + 0x10000u)
#define STORED8250_OFF (FRAME8250_OFF + 0x26u + 0x13Cu + 8u)

#define WINBASE8250 (FRAME8250_OFF + 0x26u + 0x120u)

static void test_origimei_8250_slot_mirrors_bcd_and_reseals(void) {
    // 8250 geometry (file-relative EEPROM window 0x1D0000/0x30000, slot
    // 0x13C) with donor BCD and a factory-consistent window: bunk is
    // repaired to the BCD mirror and the field resealed (the live-proven
    // 8250 registration shape).
    uint8_t* img = (uint8_t*)malloc(IMG8250_LEN);
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    static const uint8_t bunk[8] = { 0x07,0x01,0x00,0x00,0x00,0x00,0x00,0x00 };
    static const uint8_t donor_bcd[7] = { 0x35,0x00,0x00,0x00,0x00,0x00,0x00 };
    static const char donor_digits[15] = "35000000000000";
    uint8_t expect[8];
    uint16_t df, dfresh;
    int d15, i;
    assert(img);
    memset(img, 0xFF, IMG8250_LEN);
    memcpy(img + FRAME8250_OFF, FRAME, sizeof FRAME);
    img[EE8250_OFF - 4] = 0x12;
    img[EE8250_OFF - 3] = 0x34;
    img[EE8250_OFF - 2] = 0x56;
    img[EE8250_OFF - 1] = 0x78;
    memcpy(img + FRAME8250_OFF + 0x26u + ROM6_ID_OFF_BCD, donor_bcd,
           sizeof donor_bcd);
    img[FRAME8250_OFF + 0x26u + ROM6_ID_OFF_BCD + 7] = 0xFF;
    memcpy(img + STORED8250_OFF, bunk, sizeof bunk);
    df = test_csum_D_at(img, WINBASE8250);
    test_csum_write_field_at(img, WINBASE8250, df);
    assert(test_csum_field_at(img, WINBASE8250) == df && df != 0);
    mkcfg(&cfg, 0x13Cu);
    assert(rom6_identity_prepare(img, IMG8250_LEN, EE8250_OFF, EE8250_LEN,
                                 MSID_5210, "49015420521001",
                                 &cfg, &rep) == ROM6_ID_BAKED);
    d15 = calcul_luhn(donor_digits);
    assert(d15 >= 0 && d15 <= 9);
    for (i = 0; i < 7; ++i)
        expect[i] = (uint8_t)(((donor_digits[2 * i] - '0') << 4 |
                               (donor_digits[2 * i + 1] - '0')) ^ 0x65);
    expect[7] = (uint8_t)((((uint8_t)d15 << 4) | 0x0Fu) ^ 0x65);
    assert(!memcmp(img + STORED8250_OFF, expect, sizeof expect));
    dfresh = test_csum_D_at(img, WINBASE8250);
    assert(dfresh != 0 && dfresh != df);
    assert(test_csum_field_at(img, WINBASE8250) == dfresh);
    free(img);
    puts("[rom6id-origimei] 8250 slot 0x13C mirrors donor BCD and reseals");
}

static uint8_t delta_check(unsigned off, const uint8_t *payload, size_t n) {
    unsigned value = (off >> 8) + (off & 255);
    while (n--) value += *payload++;
    return (uint8_t)value;
}

static int prepare_partition(uint8_t *img, uint32_t slot) {
    return rom6_identity_prepare_partition(img, IMG_LEN, 0, EE_OFF, EE_LEN,
        MSID_5210, "49015420521001", slot, 1, 0, NULL, NULL, NULL, NULL, NULL);
}

static void test_saved_identity_checksum(void) {
    uint8_t *img = malloc(IMG_LEN), *original = malloc(IMG_LEN);
    assert(img && original);
    init_store(img);
    test_csum_write_field(img, test_csum_D(img));
    // Earlier web builds baked the identity without filling the mirror.
    assert(prepare_partition(img, 0) == ROM6_ID_BAKED);
    assert(img[STORED_OFF(0x13c)] == 0xff);
    uint8_t *delta = img + PAYLOAD_OFF + 0x7000;
    uint8_t window[WINLEN + 2];
    memcpy(window, img+WINBASE, sizeof window);
    // The phone changed a byte in the covered window, then saved the new sum.
    window[0x161-0x120] = 0x12;
    delta[0] = 4; delta[2] = 1; delta[3] = 0x61; delta[4] = 0x12;
    delta[1] = delta_check(0x161, delta+4, 1);
    delta[6] = 8; delta[8] = 2; delta[9] = 0x54;
    uint16_t sum = test_csum_D_at(window, 0);
    delta[10] = (uint8_t)(sum>>8); delta[11] = (uint8_t)sum;
    delta[7] = delta_check(0x254, delta+10, 2);
    // Bad or full journal must not leave a newly inconsistent identity.
    delta[7] ^= 1;
    memcpy(original, img, IMG_LEN);
    assert(prepare_partition(img, 0x13c) == ROM6_ID_CONSISTENT);
    assert(!memcmp(original, img, IMG_LEN));
    delta[7] ^= 1;
    delta[29] = 0;
    memcpy(original, img, IMG_LEN);
    assert(prepare_partition(img, 0x13c) == ROM6_ID_CONSISTENT);
    assert(!memcmp(original, img, IMG_LEN));
    delta[29] = 0xff;
    memcpy(original, img, IMG_LEN);
    assert(prepare_partition(img, 0x13c) == ROM6_ID_CONSISTENT);
    assert(!memcmp(original, img, (size_t)(delta-img) + 12));
    assert(delta[12] == 32 && delta[14] == 1 && delta[15] == 0x44);
    assert(delta_check(0x144, delta+16, 8) == delta[13]);
    assert(!memcmp(delta+16, EXPECT_STORED, 8));
    memcpy(window+0x144-0x120, delta+16, 8);
    assert(delta[24] == 8 && delta[26] == 2 && delta[27] == 0x54);
    assert(delta_check(0x254, delta+28, 2) == delta[25]);
    assert(test_csum_D_at(window, 0) == (uint16_t)(delta[28]*256 + delta[29]));
    memcpy(original, img, IMG_LEN);
    assert(prepare_partition(img, 0x13c) == ROM6_ID_CONSISTENT);
    assert(!memcmp(original, img, IMG_LEN));
    free(img);
    free(original);
    puts("[rom6id-origimei] saved checksum and slot replay together, repeat identical");
}

int main(void) {
    test_origimei_virgin_bcd_fills_without_reseal();
    test_origimei_bunk_slot_mirrors_bcd_and_reseals();
    test_origimei_consistent_path_fills_virgin_slot();
    test_origimei_disabled_slot_is_ignored();
    test_origimei_8250_slot_mirrors_bcd_and_reseals();
    test_saved_identity_checksum();
    puts("rom6_identity OrigIMEI slot rule: PASS");
    return 0;
}
