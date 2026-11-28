// ROM6 pre-boot identity contract (services-only closure: no machine/DSP linkage).
//
// KAT vectors are embedded — no flash image needed:
//   target  = the Factory Reset 3310 NR1 v5.79 record block (file 0x1D0026),
//             TRUE COBBA 00e544e7, MSID 838baf0999a26d28eca1ee198b (crc 04e38338)
//   ref     = the published Calcul reference MSID -> COBBA 0013AB0F
// Covered: record decode interop with real records, single-key verify accept/
// reject (baker defaults MUST fail on the target), bounded search recovery,
// MSID mint, reg packing, and the preboot branches: CONSISTENT unlocked leaves
// the image byte-identical, including coherent SIMlock pairs;
// INCOHERENT bakes full
// defaults (valid records, unlocked pair incl. slots, seccode 12345) and
// re-verifies under the modeled key.
//
// The service is pure compute: every case below builds its Rom6IdentityConfig
// directly (no process environment), captures status lines through a buffer sink,
// and asserts the verdict on Rom6IdentityReport.

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "services/cobba_serial.h"
#include "services/rom6_identity.h"
#include "services/dct3_calcul.h"

// Factory Reset 3310 NR1 v5.79, file 0x1D0026 (xxd-measured, oracle-verified).
static const uint8_t TGT_IMEI[12] =
    { 0xCB,0x51,0xC1,0x1A,0x8C,0x7B,0x06,0x06,0xC0,0x1A,0xD0,0xEE };
static const uint8_t TGT_FAID[12] =
    { 0x33,0x45,0x23,0x8F,0xB6,0x29,0x90,0x94,0x74,0xFA,0x15,0x84 };
static const uint8_t TGT_LOCK1[12] =
    { 0xC7,0x5E,0xAD,0x62,0x18,0x2C,0x2C,0x6D,0x25,0xDA,0xCE,0x20 };
static const uint8_t TGT_LOCK2[12] =
    { 0xF2,0x6E,0xC6,0xEF,0xB7,0x8E,0x2F,0x2C,0x27,0x86,0x9E,0x2C };
static const uint8_t TGT_BCD[7] = { 0x35,0x01,0x04,0x20,0x95,0x32,0x46 };
static const uint8_t TGT_COBBA[4] = { 0x00,0xE5,0x44,0xE7 };
static const uint8_t TGT_MSID[13] =
    { 0x83,0x8B,0xAF,0x09,0x99,0xA2,0x6D,0x28,0xEC,0xA1,0xEE,0x19,0x8B };
static const uint8_t TGT_CRC[4] = { 0x04,0xE3,0x83,0x38 };
// 3310 profile pinned MSID (copied from src/models/3310/profile.c).
static const uint8_t MSID_3310[13] =
    { 0x83,0xFE,0x93,0xA2,0x8E,0x7F,0x04,0x0B,0xE2,0x4A,0x9B,0xD4,0xA5 };
// Published Calcul reference vector (tools/dct3_calcul.py self-test).
static const uint8_t REF_MSID[13] =
    { 0x83,0x77,0x3B,0x9E,0x4F,0x2F,0x29,0x48,0xF9,0xF1,0xF4,0xDF,0xCF };
static const uint8_t REF_COBBA[4] = { 0x00,0x13,0xAB,0x0F };
// Modeled DSP default key (COBBA_REG5/6 defaults 0x0160/0x0010).
static const uint8_t DFLT_KEY[4] = { 0x00,0x16,0x00,0x10 };

// Buffer sink: captures the status stream for exact-text assertions.
typedef struct { char buf[4096]; size_t len; } Sink;
static void sink_emit(void* ctx, const char* text) {
    Sink* s = (Sink*)ctx;
    size_t n = strlen(text);
    if (s->len + n < sizeof s->buf) {
        memcpy(s->buf + s->len, text, n + 1);
        s->len += n;
    }
}
static void mkcfg(Rom6IdentityConfig* c, Sink* s) {
    memset(c, 0, sizeof *c);
    c->key_lo = ROM6_ID_KEY_LO_DEFAULT;
    c->key_hi = ROM6_ID_KEY_HI_DEFAULT;
    memcpy(c->dsp_key, DFLT_KEY, 4);
    if (s) {
        memset(s, 0, sizeof *s);
        c->emit = sink_emit;
        c->emit_ctx = s;
    }
}

static void fill_target(Rom6IdentityBlock* blk) {
    memcpy(blk->imei, TGT_IMEI, 12);
    memcpy(blk->faid, TGT_FAID, 12);
    memcpy(blk->lock1, TGT_LOCK1, 12);
    memcpy(blk->lock2, TGT_LOCK2, 12);
    memcpy(blk->bcd, TGT_BCD, 7);
}

static void test_reference_vector(void) {
    uint8_t cob[4];
    assert(calcul_decode_msid(REF_MSID, NULL, cob, NULL));
    assert(!memcmp(cob, REF_COBBA, 4));
    printf("[rom6id] reference vector decodes to 0013AB0F\n");
}

static void test_decode_round_trip(void) {
    static const uint8_t plain[12] =
        { 0x79,0x29,0x49,0x01,0x54,0x20,0x33,0x10,0x01,0xFF,0x00,0x00 };
    uint8_t rec[12], back[12];
    assert(calcul_encode(plain, 0x83, CALCUL_MODE_IMEI, TGT_COBBA, rec));
    assert(calcul_decode(rec, 0x83, CALCUL_MODE_IMEI, TGT_COBBA, back));
    assert(!memcmp(back, plain, 12));
    assert(!calcul_decode(rec, 0x80, CALCUL_MODE_IMEI, TGT_COBBA, back));
    assert(!calcul_decode(rec, 0x83, 9, TGT_COBBA, back));
    printf("[rom6id] calcul_decode inverts calcul_encode\n");
}

static void test_verify_target(void) {
    Rom6IdentityBlock blk;
    Rom6VerifyOut v;
    fill_target(&blk);
    assert(rom6_identity_verify(&blk, 0x83, TGT_COBBA, &v));
    assert(v.strict && v.faid_ok);
    // Factory Reset's donor pair is the verified ROM6 unlocked oracle.
    assert(v.lock_ok);
    static const uint8_t want_imei[12] =
        { 0x79,0x29,0x35,0x01,0x04,0x20,0x95,0x32,0x46,0x00,0x00,0x00 };
    static const uint8_t want_faid[12] =
        { 0x13,0x29,0xE3,0xB1,0xEC,0xD6,0x1C,0x4E,0x00,0x00,0x00,0x00 };
    assert(!memcmp(v.imei_plain, want_imei, 12));
    assert(!memcmp(v.faid_plain, want_faid, 12));
    assert(!memcmp(v.lock1_plain, ROM6_ID_LOCK1_DEF, 12));
    assert(!memcmp(v.lock2_plain, ROM6_ID_LOCK2_DEF, 12));
    printf("[rom6id] target verifies under 00e544e7 (strict+FAID, p1 default)\n");
}

// Canonical round-trip oracle: the recovered key and algorithm must reproduce
// every donor ciphertext exactly.  This locks the ROM6 unlocked pair to the
// verified Factory Reset oracle rather than to generic Calcul defaults.
static void test_target_round_trip(void) {
    Rom6IdentityBlock blk;
    Rom6VerifyOut v;
    uint8_t enc[12];
    fill_target(&blk);
    assert(rom6_identity_verify(&blk, 0x83, TGT_COBBA, &v));
    assert(calcul_encode(v.imei_plain, 0x83, CALCUL_MODE_IMEI, TGT_COBBA, enc));
    assert(!memcmp(enc, TGT_IMEI, sizeof enc));
    assert(calcul_encode(v.faid_plain, 0x83, CALCUL_MODE_FLASH, TGT_COBBA, enc));
    assert(!memcmp(enc, TGT_FAID, sizeof enc));
    assert(calcul_encode(v.lock1_plain, 0x83, CALCUL_MODE_SIMLOCK, TGT_COBBA, enc));
    assert(!memcmp(enc, TGT_LOCK1, sizeof enc));
    assert(calcul_encode(v.lock2_plain, 0x83, CALCUL_MODE_SIMLOCK, TGT_COBBA, enc));
    assert(!memcmp(enc, TGT_LOCK2, sizeof enc));
    assert(!memcmp(blk.bcd, TGT_BCD, sizeof blk.bcd));
    printf("[rom6id] Factory Reset 3310 identity round-trip is byte-identical\n");
}

static void test_verify_defaults_fail(void) {
    static const uint8_t dflt[3][4] = {
        { 0x00,0x16,0x00,0x10 },   // modeled DSP default
        { 0x00,0x33,0x10,0x42 },   // 3310 synthesized baker key
        { 0x00,0x13,0xAB,0x0F },   // published reference
    };
    Rom6IdentityBlock blk;
    Rom6VerifyOut v;
    fill_target(&blk);
    for (int i = 0; i < 3; ++i) {
        assert(rom6_identity_verify(&blk, 0x83, dflt[i], &v));
        assert(!(v.strict && v.faid_ok));
    }
    printf("[rom6id] baker defaults fail single-key verify on target\n");
}

static void test_bounded_search(void) {
    Rom6IdentityBlock blk;
    uint32_t found = 0;
    uint64_t tested = 0;
    fill_target(&blk);
    assert(rom6_identity_search(&blk, 0x83, 0x00E54400u, 0x00E544FFu,
                                &found, &tested, NULL, NULL));
    assert(found == 0x00E544E7u);
    assert(tested == 0xE8u);   // linear order: 0x00..0xE7 inclusive
    assert(!rom6_identity_search(&blk, 0x83, 0x00E54500u, 0x00E545FFu,
                                 &found, NULL, NULL, NULL));
    printf("[rom6id] bounded search recovers 00e544e7 (miss range clean)\n");
}

static void test_mint_msid(void) {
    Rom6IdentityBlock blk;
    Rom6VerifyOut v;
    uint8_t msid[13], crc[4];
    fill_target(&blk);
    assert(rom6_identity_verify(&blk, 0x83, TGT_COBBA, &v));
    assert(rom6_identity_mint_msid(0x83, v.faid_plain, TGT_COBBA, msid, crc));
    assert(!memcmp(msid, TGT_MSID, 13));
    assert(!memcmp(crc, TGT_CRC, 4));
    printf("[rom6id] MSID mint matches oracle (crc 04e38338)\n");
}

static void test_cobba_regs(void) {
    uint16_t r5, r6;
    static const uint8_t dflt[4] = { 0x00,0x16,0x00,0x10 };
    rom6_cobba_regs(dflt, &r5, &r6);
    assert(r5 == 0x0160u && r6 == 0x0010u);   // modeled defaults round-trip
    rom6_cobba_regs(TGT_COBBA, &r5, &r6);
    assert(r5 == 0x0E54u && r6 == 0x04E7u);
    // Inverse check: the resident 1F0C/1F0D packing must recover the serial.
    assert((r5 >> 4) == 0x00E5u);
    assert((((r5 & 0xF) << 12) | r6) == 0x44E7u);
    printf("[rom6id] reg packing inverts the resident 1F0C/1F0D map\n");
}

static void check_identity_override_key(const uint8_t msid[13], int decoded,
                                        const uint8_t expected_key[4],
                                        uint16_t expected_reg5,
                                        uint16_t expected_reg6,
                                        int compare_pins) {
    uint8_t key[4];
    uint16_t reg5, reg6;
    assert(cobba_serial_resolve_msid(msid, key) == decoded);
    assert(!memcmp(key, expected_key, sizeof key));
    rom6_cobba_regs(key, &reg5, &reg6);
    assert(reg5 == expected_reg5 && reg6 == expected_reg6);
    if (compare_pins) {
        assert((cobba_reg_value(5) & 0x0FFFu) == reg5);
        assert((cobba_reg_value(6) & 0x0FFFu) == reg6);
    }
}

static void test_profile_identity_override_parity(void) {
    static const uint8_t msid_3410[13] = {
        0x83,0xA7,0x66,0x5A,0xC1,0x32,0x47,0xA2,0x64,0x8D,0x53,0x1C,0x82
    };
    static const uint8_t cobba_3410[4] = { 0x00,0x34,0x10,0x42 };
    static const uint8_t reg5_only[4] = { 0x00,0x23,0x40,0x10 };
    static const uint8_t reg6_only[4] = { 0x00,0x16,0x04,0x56 };
    static const uint8_t both[4] = { 0x00,0xAB,0xCD,0xEF };
    static const uint8_t explicit_defaults[4] = { 0x00,0x16,0x00,0x10 };

    unsetenv("DSP54_COBBA_REG5");
    unsetenv("DSP54_COBBA_REG6");
    check_identity_override_key(msid_3410, 1, cobba_3410, 0x0341, 0x0042, 0);

    setenv("DSP54_COBBA_REG5", "0x234", 1);
    check_identity_override_key(msid_3410, 0, reg5_only, 0x0234, 0x0010, 1);
    unsetenv("DSP54_COBBA_REG5");

    setenv("DSP54_COBBA_REG6", "0x456", 1);
    check_identity_override_key(msid_3410, 0, reg6_only, 0x0160, 0x0456, 1);

    setenv("DSP54_COBBA_REG5", "0xABC", 1);
    setenv("DSP54_COBBA_REG6", "0xDEF", 1);
    check_identity_override_key(msid_3410, 0, both, 0x0ABC, 0x0DEF, 1);

    setenv("DSP54_COBBA_REG5", "0x160", 1);
    setenv("DSP54_COBBA_REG6", "0x10", 1);
    check_identity_override_key(msid_3410, 0, explicit_defaults,
                                0x0160, 0x0010, 1);
    unsetenv("DSP54_COBBA_REG5");
    unsetenv("DSP54_COBBA_REG6");
    printf("[rom6id] profile MSID and explicit COBBA pins match HLE/C54x keys\n");
}

// Scratch image big enough for a block at 0x26 plus bounds checks.
#define IMG_LEN 0x100u
#define BLK_OFF 0x26u
static const uint8_t FRAME_26[0x26];

static void test_preboot_backend_neutral(void) {
    uint8_t img[IMG_LEN];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Sink s;
    memset(img, 0xFF, sizeof img);
    mkcfg(&cfg, &s);
    // There is deliberately no backend/mode field to toggle: the same pure
    // service input produces the bake regardless of which caller owns it.
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_BAKED);
    assert(rep.code == ROM6_ID_BAKED && rep.provision);
    assert(s.len > 0 && strstr(s.buf, "BAKED (virgin/incoherent)"));
    printf("[rom6id] backend-neutral preboot has no COSIM dependency\n");
}

static void test_preboot_consistent(void) {
    uint8_t img[IMG_LEN];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Sink s;
    memset(img, 0xFF, sizeof img);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_IMEI, TGT_IMEI, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_BCD, TGT_BCD, 7);
    img[BLK_OFF + ROM6_ID_OFF_BCD + 7] = 0xFF;
    memcpy(img + BLK_OFF + ROM6_ID_OFF_FAID, TGT_FAID, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_LOCK1, TGT_LOCK1, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_LOCK2, TGT_LOCK2, 12);
    uint8_t before[IMG_LEN];
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);
    cfg.key_lo = 0x00E54400u;   // bound the search for test speed
    cfg.key_hi = 0x00E544FFu;
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_CONSISTENT);
    // A coherent donor pair is preserved exactly; identity decoding provisions
    // only the DSP-side key.
    assert(rep.code == ROM6_ID_CONSISTENT && rep.provision);
    assert(!memcmp(rep.cobba, TGT_COBBA, 4));
    assert(rep.reg5 == 0x0E54u && rep.reg6 == 0x04E7u);
    assert(rep.tested == 0xE8u);
    assert(!memcmp(rep.msid, TGT_MSID, 13) && rep.have_msid);
    assert(!memcmp(before, img, sizeof img));
    // Exact status bytes the edge sink must carry (provision line is edge-owned).
    assert(strstr(s.buf, "[identity] CONSISTENT (decoded): COBBA 00E544E7  MSID "
                "838BAF0999A26D28ECA1EE198B  (crc 04E38338, free byte 00)\n"));
    assert(strstr(s.buf, "[identity] flash untouched (pure as provided)\n"));
    assert(!rep.locks_rewritten);
    printf("[rom6id] CONSISTENT decoded ROM6-unlocked: image byte-identical\n");
}

static void test_frontend_prepare_preserves_coherent_image(void) {
    uint8_t img[0x300];
    const size_t ee_off = 0x40;
    const size_t payload_off = 0x26;
    const size_t block_off = ee_off + payload_off;
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    memset(img, 0xFF, sizeof img);
    memcpy(img + ee_off, FRAME_26, sizeof FRAME_26);
    memcpy(img + block_off + ROM6_ID_OFF_IMEI, TGT_IMEI, 12);
    memcpy(img + block_off + ROM6_ID_OFF_BCD, TGT_BCD, 7);
    img[block_off + ROM6_ID_OFF_BCD + 7] = 0xFF;
    memcpy(img + block_off + ROM6_ID_OFF_FAID, TGT_FAID, 12);
    memcpy(img + block_off + ROM6_ID_OFF_LOCK1, TGT_LOCK1, 12);
    memcpy(img + block_off + ROM6_ID_OFF_LOCK2, TGT_LOCK2, 12);
    uint8_t before[sizeof img];
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, NULL);
    cfg.key_lo = 0x00E54400u;
    cfg.key_hi = 0x00E544FFu;
    assert(rom6_identity_prepare(img, sizeof img, ee_off,
                                 sizeof img - ee_off, TGT_MSID,
                                 "49015420331001", &cfg, &rep) ==
           ROM6_ID_CONSISTENT);
    assert(rep.code == ROM6_ID_CONSISTENT && rep.algo == TGT_MSID[0]);
    assert(!memcmp(before, img, sizeof img));

    uint8_t bad_msid[13];
    memcpy(bad_msid, TGT_MSID, sizeof bad_msid);
    bad_msid[0] = 0x80;
    assert(rom6_identity_prepare(img, sizeof img, ee_off,
                                 sizeof img - ee_off, bad_msid,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_ERROR);
    assert(rep.code == ROM6_ID_ERROR && !memcmp(before, img, sizeof img));
    printf("[rom6id] frontend locates from final EEPROM bytes and preserves coherent identity\n");
}

static void test_frontend_prepare_bakes_located_virgin_block(void) {
    uint8_t img[0x400];
    const size_t ee_off = 0x20;
    const size_t block_off = ee_off + 0x26;
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    memset(img, 0xFF, sizeof img);
    memcpy(img + ee_off, FRAME_26, sizeof FRAME_26);
    // Firmware trailer seed immediately precedes the loaded EEPROM partition.
    img[ee_off - 4] = 0x12; img[ee_off - 3] = 0x34;
    img[ee_off - 2] = 0x56; img[ee_off - 1] = 0x78;
    mkcfg(&cfg, NULL);
    assert(rom6_identity_prepare(img, sizeof img, ee_off,
                                 sizeof img - ee_off, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_BAKED);
    assert(rep.code == ROM6_ID_BAKED && rep.provision);
    Rom6IdentityBlock block;
    memcpy(block.imei, img + block_off + ROM6_ID_OFF_IMEI, 12);
    memcpy(block.bcd, img + block_off + ROM6_ID_OFF_BCD, 7);
    memcpy(block.faid, img + block_off + ROM6_ID_OFF_FAID, 12);
    memcpy(block.lock1, img + block_off + ROM6_ID_OFF_LOCK1, 12);
    memcpy(block.lock2, img + block_off + ROM6_ID_OFF_LOCK2, 12);
    Rom6VerifyOut verified;
    assert(rom6_identity_verify(&block, MSID_3310[0], rep.cobba, &verified));
    assert(verified.strict && verified.faid_ok);
    printf("[rom6id] frontend locates and bakes a virgin active block\n");
}

static void test_3330_trailer_seed_faid(void) {
    uint8_t img[0x400];
    const size_t ee_off = 0x40;
    const size_t block_off = ee_off + 0x26;
    static const uint8_t trailer[4] = { 0xE5,0x47,0xF1,0xAF };
    static const uint8_t want_faid_crc[4] = { 0xF2,0x8D,0x91,0x26 };
    static const uint8_t want_sub14[12] = {
        0x94,0x60,0x05,0x20,0x44,0x87,0xD5,0x5F,0xE2,0x34,0x04,0x8E };
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Rom6IdentityBlock block;
    Rom6VerifyOut verified;
    memset(img, 0xFF, sizeof img);
    memcpy(img + ee_off - sizeof trailer, trailer, sizeof trailer);
    memcpy(img + ee_off, FRAME_26, sizeof FRAME_26);
    mkcfg(&cfg, NULL);
    assert(rom6_identity_prepare(img, sizeof img, ee_off,
                                 sizeof img - ee_off, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_BAKED);
    memcpy(block.imei, img + block_off + ROM6_ID_OFF_IMEI, 12);
    memcpy(block.faid, img + block_off + ROM6_ID_OFF_FAID, 12);
    memcpy(block.lock1, img + block_off + ROM6_ID_OFF_LOCK1, 12);
    memcpy(block.lock2, img + block_off + ROM6_ID_OFF_LOCK2, 12);
    memcpy(block.bcd, img + block_off + ROM6_ID_OFF_BCD, 7);
    assert(rom6_identity_verify(&block, MSID_3310[0], rep.cobba, &verified));
    assert(verified.faid_ok);
    assert(!memcmp(verified.faid_plain, want_faid_crc, sizeof want_faid_crc));
    assert(!memcmp(block.faid, want_sub14, sizeof want_sub14));
    printf("[rom6id] 3330 trailer E547F1AF yields decoded FAID F28D9126\n");
}

static void test_frontend_bake_stays_inside_eeprom_partition(void) {
    uint8_t img[0x200];
    const size_t ee_off = 0x20;
    const size_t ee_len = 0x26 + ROM6_ID_BLOCK_LEN;
    const size_t canary_off = ee_off + ee_len;
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    memset(img, 0xFF, sizeof img);
    memcpy(img + ee_off, FRAME_26, sizeof FRAME_26);
    img[ee_off - 4] = 0x12; img[ee_off - 3] = 0x34;
    img[ee_off - 2] = 0x56; img[ee_off - 1] = 0x78;
    // This looks like a populated pair slot to an unbounded preboot bake:
    // it begins exactly where the identity block's first pair slot would be.
    memset(img + canary_off, 0xA5, 24);
    uint8_t canary[sizeof img];
    memcpy(canary, img + canary_off, sizeof img - canary_off);
    mkcfg(&cfg, NULL);
    assert(rom6_identity_prepare(img, sizeof img, ee_off, ee_len,
                                 MSID_3310, "49015420331001", &cfg,
                                 &rep) == ROM6_ID_BAKED);
    assert(rep.code == ROM6_ID_BAKED && rep.provision);
    assert(!memcmp(img + canary_off, canary, sizeof img - canary_off));
    printf("[rom6id] frontend bake keeps pair-slot writes inside EEPROM partition\n");
}

// Coherent AND unlocked under the modeled key: the image stays byte-identical.
static void test_preboot_coherent_untouched(void) {
    static const uint8_t bcd[7] = { 0x49,0x01,0x54,0x20,0x33,0x10,0x01 };
    static const uint8_t faid_plain[12] =
        { 0x04,0xE3,0x83,0x38,0xFB,0x1C,0x7C,0xC7,0x00,0x00,0x00,0x00 };
    uint8_t imei_plain[12];
    uint8_t img[IMG_LEN], before[IMG_LEN];
    uint8_t enc[12];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Sink s;
    memcpy(imei_plain, "\x79\x29", 2);
    memcpy(imei_plain + 2, bcd, 7);
    memset(imei_plain + 9, 0, 3);
    memset(img, 0, sizeof img);
    assert(calcul_encode(imei_plain, 0x83, CALCUL_MODE_IMEI, DFLT_KEY, enc));
    memcpy(img + BLK_OFF + ROM6_ID_OFF_IMEI, enc, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_BCD, bcd, 7);
    img[BLK_OFF + ROM6_ID_OFF_BCD + 7] = 0xFF;
    assert(calcul_encode(faid_plain, 0x83, CALCUL_MODE_FLASH, DFLT_KEY, enc));
    memcpy(img + BLK_OFF + ROM6_ID_OFF_FAID, enc, 12);
    assert(calcul_encode(ROM6_ID_LOCK1_DEF, 0x83, CALCUL_MODE_SIMLOCK,
                         DFLT_KEY, enc));
    memcpy(img + BLK_OFF + ROM6_ID_OFF_LOCK1, enc, 12);
    assert(calcul_encode(ROM6_ID_LOCK2_DEF, 0x83, CALCUL_MODE_SIMLOCK,
                         DFLT_KEY, enc));
    memcpy(img + BLK_OFF + ROM6_ID_OFF_LOCK2, enc, 12);
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);   // dsp_key = DFLT_KEY: modeled-key fast path
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_CONSISTENT);
    assert(!memcmp(before, img, sizeof img));
    assert(!strstr(s.buf, "coherent-but-locked"));
    assert(!rep.locks_rewritten);
    printf("[rom6id] CONSISTENT unlocked: image byte-identical\n");
}

static void test_preboot_consistent_fastpath(void) {
    uint8_t img[IMG_LEN];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Sink s;
    memset(img, 0xFF, sizeof img);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_IMEI, TGT_IMEI, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_BCD, TGT_BCD, 7);
    img[BLK_OFF + ROM6_ID_OFF_BCD + 7] = 0xFF;
    memcpy(img + BLK_OFF + ROM6_ID_OFF_FAID, TGT_FAID, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_LOCK1, TGT_LOCK1, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_LOCK2, TGT_LOCK2, 12);
    mkcfg(&cfg, &s);
    memcpy(cfg.dsp_key, TGT_COBBA, 4);
    cfg.have_user_regs = 1;   // DSP already matches: no search, pin kept
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_CONSISTENT);
    assert(!rep.provision && rep.tested == 0);
    assert(!memcmp(rep.cobba, TGT_COBBA, 4));
    assert(strstr(s.buf, "[identity] DSP regs already pinned to 00E544E7\n"));
    printf("[rom6id] CONSISTENT fast path: modeled key, no search\n");
}

static void test_preboot_baked(void) {
    uint8_t img[IMG_LEN];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    memset(img, 0xFF, sizeof img);   // virgin: erased block, erased BCD slot
    mkcfg(&cfg, NULL);
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_BAKED);
    // Baked under the modeled default key; the set re-verifies strict+FAID+locks.
    static const uint8_t key[4] = { 0x00,0x16,0x00,0x10 };
    Rom6IdentityBlock blk;
    Rom6VerifyOut v;
    memcpy(blk.imei, img + BLK_OFF + ROM6_ID_OFF_IMEI, 12);
    memcpy(blk.faid, img + BLK_OFF + ROM6_ID_OFF_FAID, 12);
    memcpy(blk.lock1, img + BLK_OFF + ROM6_ID_OFF_LOCK1, 12);
    memcpy(blk.lock2, img + BLK_OFF + ROM6_ID_OFF_LOCK2, 12);
    memcpy(blk.bcd, img + BLK_OFF + ROM6_ID_OFF_BCD, 7);
    assert(rom6_identity_verify(&blk, 0x83, key, &v));
    assert(v.strict && v.faid_ok && v.lock_ok);
    static const uint8_t want_bcd[7] = { 0x49,0x01,0x54,0x20,0x33,0x10,0x01 };
    assert(!memcmp(blk.bcd, want_bcd, 7));   // fallback digits baked to the slot
    assert(rep.provision && rep.reg5 == 0x0160u && rep.reg6 == 0x0010u);
    printf("[rom6id] BAKED: virgin -> coherent set under modeled key\n");
}

static void test_preboot_badrange(void) {
    uint8_t img[IMG_LEN];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Sink s;
    memset(img, 0xFF, sizeof img);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_IMEI, TGT_IMEI, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_BCD, TGT_BCD, 7);
    img[BLK_OFF + ROM6_ID_OFF_BCD + 7] = 0xFF;
    memcpy(img + BLK_OFF + ROM6_ID_OFF_FAID, TGT_FAID, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_LOCK1, TGT_LOCK1, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_LOCK2, TGT_LOCK2, 12);
    uint8_t before[IMG_LEN];
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);
    cfg.key_lo = 0x10u;   // inverted range: error, never a bake
    cfg.key_hi = 0x0Fu;
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_ERROR);
    assert(!memcmp(before, img, sizeof img));
    assert(rep.code == ROM6_ID_ERROR && !rep.provision);
    printf("[rom6id] bad key range errors without touching flash\n");
}

static void test_preboot_optout(void) {
    uint8_t img[IMG_LEN];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Sink s;
    memset(img, 0xFF, sizeof img);
    mkcfg(&cfg, &s);
    cfg.opt_out = 1;
    cfg.opt_out_value = "0";
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_NOOP);
    assert(rep.code == ROM6_ID_NOOP && !rep.provision);
    assert(!strcmp(s.buf, "[identity] disabled by ROM6_IDENTITY=0\n"));
    printf("[rom6id] ROM6_IDENTITY=0 opts out\n");
}

// Active-block frame words, measured off the Factory Reset 3310 dump
// (file 0x1D0000); byte-identical skeletons in FuBu v6.39 / 8210 / 8850 v5.31.
static const uint8_t FRAME_26[0x26] = {
    0xF0,0xF0,0xFF,0xF8,0x00,0x01,0x45,0x45,0x50,0x52,0x4F,0x4D,0x00,0x00,0x00,0xCA,
    0xFF,0xFF,0x00,0x01,0x00,0x00,0x00,0xC8,0x00,0x03,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0x00,0x78,0x48,0x00,0x00,0x00,
};

static void test_locate_active(void) {
    uint8_t part[0x100];
    uint32_t off = 0xDEADu;
    memset(part, 0xFF, sizeof part);
    memcpy(part, FRAME_26, sizeof FRAME_26);
    assert(rom6_identity_locate(part, sizeof part, &off));
    assert(off == 0x26u);
    printf("[rom6id] locate: active frame at 0 -> payload 0x26\n");
}

static void test_locate_offset(void) {
    uint8_t part[0x200];
    uint32_t off = 0;
    memset(part, 0xFF, sizeof part);
    memcpy(part + 0x100, FRAME_26, sizeof FRAME_26);   // FuBu-style: active higher
    assert(rom6_identity_locate(part, sizeof part, &off));
    assert(off == 0x126u);
    printf("[rom6id] locate: active frame at 0x100 -> payload 0x126\n");
}

static void test_locate_blank(void) {
    uint8_t part[0x100];
    uint32_t off = 0xDEADu;
    memset(part, 0xFF, sizeof part);
    part[0] = 0xF0; part[1] = 0xF0; part[2] = 0xFF; part[3] = 0xFE;  // inactive frame
    assert(!rom6_identity_locate(part, sizeof part, &off));
    assert(off == 0xDEADu);
    // Bare magic without the frame prefix is not an active block.
    memcpy(part + 0x40, "EEPROM", 6);
    assert(!rom6_identity_locate(part, sizeof part, &off));
    printf("[rom6id] locate: blank partition -> absent\n");
}

static void test_locate_truncated(void) {
    uint8_t part[0x26 + ROM6_ID_BLOCK_LEN - 1];   // frame present, payload cut off
    uint32_t off = 0;
    memset(part, 0xFF, sizeof part);
    memcpy(part, FRAME_26, sizeof FRAME_26);
    assert(!rom6_identity_locate(part, sizeof part, &off));
    assert(!rom6_identity_locate(NULL, 0x100, &off));
    printf("[rom6id] locate: truncated/NULL input -> absent\n");
}

// Security-code slot KATs: synthetic payload, store-A logical layout
// (code at 0x110, BE32 checksum at 0x11C over [0..0x11B]).
static void mksecpayload(uint8_t* img, size_t len, int corrupt_cksum, int non_bcd) {
    uint32_t sum = 0;
    size_t i;
    memset(img, 0, len);
    img[0x110] = 0x12; img[0x111] = 0x34; img[0x112] = 0x50;
    if (non_bcd) img[0x110] = 0xFA;
    for (i = 0; i < 0x11Cu; ++i) sum += img[i];
    if (corrupt_cksum) sum ^= 0xFFu;
    img[0x11C] = (uint8_t)(sum >> 24); img[0x11D] = (uint8_t)(sum >> 16);
    img[0x11E] = (uint8_t)(sum >> 8); img[0x11F] = (uint8_t)sum;
}

static void test_seccode_ok(void) {
    uint8_t img[0x120];
    char code[6];
    int cksum_ok = 0;
    mksecpayload(img, sizeof img, 0, 0);
    assert(rom6_identity_seccode(img, sizeof img, 0, code, &cksum_ok));
    assert(!strcmp(code, "12345") && cksum_ok);
    printf("[rom6id] seccode: 12345, checksum ok\n");
}

static void test_seccode_mismatch(void) {
    uint8_t img[0x120];
    char code[6];
    int cksum_ok = 1;
    mksecpayload(img, sizeof img, 1, 0);
    assert(rom6_identity_seccode(img, sizeof img, 0, code, &cksum_ok));
    assert(!strcmp(code, "12345") && !cksum_ok);   // digits still reported
    printf("[rom6id] seccode: digits reported despite checksum MISMATCH\n");
}

static void test_seccode_unreadable(void) {
    uint8_t img[0x120];
    char code[6] = { 0 };
    int cksum_ok = 0;
    mksecpayload(img, sizeof img, 0, 1);
    assert(!rom6_identity_seccode(img, sizeof img, 0, code, &cksum_ok));
    memset(img, 0xFF, sizeof img);   // virgin slot
    assert(!rom6_identity_seccode(img, sizeof img, 0, code, &cksum_ok));
    mksecpayload(img, sizeof img, 0, 0);
    assert(!rom6_identity_seccode(img, sizeof img - 1, 0, code, &cksum_ok));
    assert(!rom6_identity_seccode(NULL, sizeof img, 0, code, &cksum_ok));
    printf("[rom6id] seccode: non-BCD/virgin/short/NULL -> unreadable\n");
}

// A bake rewrites the identity bytes inside the checksummed body: the BE32
// must be resealed, and a preset security code must survive untouched.
static void test_preboot_baked_reseals(void) {
    uint8_t img[0x200];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    char code[6];
    int cksum_ok = 0;
    uint32_t sum = 0, stored;
    int i;
    memset(img, 0xFF, sizeof img);   // virgin records + virgin BCD slot
    img[BLK_OFF + 0x110] = 0x12; img[BLK_OFF + 0x111] = 0x34;
    img[BLK_OFF + 0x112] = 0x56;   // preset code 12345 (filler 6)
    mkcfg(&cfg, NULL);
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_BAKED);
    for (i = 0; i < 0x11C; ++i) sum += img[BLK_OFF + i];
    stored = ((uint32_t)img[BLK_OFF + 0x11C] << 24) |
             ((uint32_t)img[BLK_OFF + 0x11D] << 16) |
             ((uint32_t)img[BLK_OFF + 0x11E] << 8) |
             (uint32_t)img[BLK_OFF + 0x11F];
    assert((sum & 0xFFFFu) == stored);
    assert(rom6_identity_seccode(img, sizeof img, BLK_OFF, code, &cksum_ok));
    assert(!strcmp(code, "12345") && cksum_ok);
    assert(img[BLK_OFF + 0x110] == 0x12 && img[BLK_OFF + 0x111] == 0x34 &&
           img[BLK_OFF + 0x112] == 0x50);   // readable preset also reset
    printf("[rom6id] BAKED: code reset to default, checksum resealed\n");
}

// Encrypted-half read: bounds-checked copy of field 0x701 (logical 0x66C).
static void test_seccode_enc(void) {
    uint8_t img[0x674];
    uint8_t enc[8];
    static const uint8_t want[8] =
        { 0xD5,0x40,0x6F,0x0C,0x00,0x00,0x03,0x0D };
    memset(img, 0, sizeof img);
    memcpy(img + 0x66C, want, 8);
    assert(rom6_identity_seccode_enc(img, sizeof img, 0, enc));
    assert(!memcmp(enc, want, 8));
    assert(!rom6_identity_seccode_enc(img, sizeof img - 1, 0, enc));
    assert(!rom6_identity_seccode_enc(NULL, sizeof img, 0, enc));
    printf("[rom6id] seccode-enc: field 0x701 read, short/NULL rejected\n");
}

/* Bad slot on bake: non-BCD bytes reset to default 12345 (pre-fix: unreadable
 * and left in place), checksum resealed. */
static void test_preboot_baked_badcode_resets(void) {
    uint8_t img[0x200];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    char code[6];
    int cksum_ok = 0;
    memset(img, 0xFF, sizeof img);   /* virgin records + virgin BCD slot */
    img[BLK_OFF + 0x110] = 0xAB; img[BLK_OFF + 0x111] = 0xCD;
    img[BLK_OFF + 0x112] = 0xEF;   /* garbage, non-BCD */
    mkcfg(&cfg, NULL);
    assert(rom6_identity_seccode(img, sizeof img, BLK_OFF, code, NULL) == 0);
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_BAKED);
    assert(img[BLK_OFF + 0x110] == 0x12 && img[BLK_OFF + 0x111] == 0x34 &&
           img[BLK_OFF + 0x112] == 0x50);
    assert(rom6_identity_seccode(img, sizeof img, BLK_OFF, code, &cksum_ok));
    assert(!strcmp(code, "12345") && cksum_ok);
    printf("[rom6id] BAKED: bad code reset to 12345, checksum ok\n");
}
/* Donor preset on bake: an incoherent image has no trustworthy preset, so a
 * full-default bake resets the slot to 12345 (even a readable donor code)
 * and reseals the checksum around it. */
static void test_preboot_baked_preset_reset(void) {
    uint8_t img[0x200];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    char code[6];
    int cksum_ok = 0;
    memset(img, 0xFF, sizeof img);
    img[BLK_OFF + 0x110] = 0x62; img[BLK_OFF + 0x111] = 0x62;
    img[BLK_OFF + 0x112] = 0x80;   /* donor preset 62628 */
    mkcfg(&cfg, NULL);
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_BAKED);
    assert(img[BLK_OFF + 0x110] == 0x12 && img[BLK_OFF + 0x111] == 0x34 &&
           img[BLK_OFF + 0x112] == 0x50);
    assert(rom6_identity_seccode(img, sizeof img, BLK_OFF, code, &cksum_ok));
    assert(!strcmp(code, "12345") && cksum_ok);
    printf("[rom6id] BAKED: donor preset reset to 12345, checksum ok\n");
}

// Coherent-but-locked with populated pair slots: primary and slots remain
// exactly as supplied; the identity service must not rewrite a real lock state.
static void test_preboot_coherent_locked_preserves_slots(void) {
    static const uint8_t bcd[7] = { 0x49,0x01,0x54,0x20,0x33,0x10,0x01 };
    static const uint8_t faid_plain[12] =
        { 0x04,0xE3,0x83,0x38,0xFB,0x1C,0x7C,0xC7,0x00,0x00,0x00,0x00 };
    uint8_t imei_plain[12], lock2_plain[12], enc[12], want_p1[12];
    uint8_t img[0x200], before[0x200];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Sink s;
    char code[6];
    int cksum_ok = 0, i;
    uint32_t sum = 0;
    memcpy(imei_plain, "\x79\x29", 2);
    memcpy(imei_plain + 2, bcd, 7);
    memset(imei_plain + 9, 0, 3);
    memcpy(lock2_plain, ROM6_ID_LOCK2_DEF, 12);
    lock2_plain[8] = 0x09;   // intentionally non-default pair (oracle is 0x08)
    memset(img, 0, sizeof img);
    assert(calcul_encode(imei_plain, 0x83, CALCUL_MODE_IMEI, DFLT_KEY, enc));
    memcpy(img + BLK_OFF + ROM6_ID_OFF_IMEI, enc, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_BCD, bcd, 7);
    img[BLK_OFF + ROM6_ID_OFF_BCD + 7] = 0xFF;
    assert(calcul_encode(faid_plain, 0x83, CALCUL_MODE_FLASH, DFLT_KEY, enc));
    memcpy(img + BLK_OFF + ROM6_ID_OFF_FAID, enc, 12);
    assert(calcul_encode(ROM6_ID_LOCK1_DEF, 0x83, CALCUL_MODE_SIMLOCK,
                         DFLT_KEY, want_p1));
    assert(calcul_encode(lock2_plain, 0x83, CALCUL_MODE_SIMLOCK,
                         DFLT_KEY, enc));
    memcpy(img + BLK_OFF + ROM6_ID_OFF_LOCK1, want_p1, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_LOCK2, enc, 12);
    for (i = 0; i < 9; ++i) {   // slots mirror the locked primary (My invariant)
        memcpy(img + BLK_OFF + 0x38 + i * 24, want_p1, 12);
        memcpy(img + BLK_OFF + 0x38 + i * 24 + 12, enc, 12);
    }
    img[BLK_OFF + 0x110] = 0x12; img[BLK_OFF + 0x111] = 0x34;
    img[BLK_OFF + 0x112] = 0x50;
    for (i = 0; i < 0x11C; ++i) sum += img[BLK_OFF + i];
    sum &= 0xFFFFu;
    img[BLK_OFF + 0x11C] = (uint8_t)(sum >> 24);
    img[BLK_OFF + 0x11D] = (uint8_t)(sum >> 16);
    img[BLK_OFF + 0x11E] = (uint8_t)(sum >> 8);
    img[BLK_OFF + 0x11F] = (uint8_t)sum;
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);   // dsp_key = DFLT_KEY: modeled-key fast path
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_CONSISTENT);
    assert(!memcmp(img + BLK_OFF + ROM6_ID_OFF_LOCK1, want_p1, 12));
    assert(!memcmp(img + BLK_OFF + ROM6_ID_OFF_LOCK2, enc, 12));
    for (i = 0; i < 9; ++i) {
        assert(!memcmp(img + BLK_OFF + 0x38 + i * 24, want_p1, 12));
        assert(!memcmp(img + BLK_OFF + 0x38 + i * 24 + 12, enc, 12));
    }
    assert(!memcmp(before, img, BLK_OFF + ROM6_ID_OFF_LOCK1));   // IMEI/BCD/FAID
    assert(!memcmp(before + BLK_OFF + 0x110, img + BLK_OFF + 0x110, 0x0C));   // seccode
    assert(!rep.locks_rewritten);
    assert(rom6_identity_seccode(img, sizeof img, BLK_OFF, code, &cksum_ok));
    assert(!strcmp(code, "12345") && cksum_ok);   // slot kept, checksum resealed
    assert(strstr(s.buf, "SIMlock pair is non-default"));
    assert(!memcmp(before, img, sizeof img));
    printf("[rom6id] CONSISTENT locked: primary + 9 slots preserved\n");
}

// Bake with stale donor pair slots: slots are refreshed to the bake-key
// default alongside the primary pair (virgin image + 2 populated slots).
static void test_preboot_baked_refreshes_slots(void) {
    uint8_t img[0x200];
    uint8_t want_p1[12], want_p2[12];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Sink s;
    memset(img, 0xFF, sizeof img);
    memcpy(img + BLK_OFF + 0x38, TGT_LOCK1, 12);
    memcpy(img + BLK_OFF + 0x38 + 12, TGT_LOCK2, 12);
    memcpy(img + BLK_OFF + 0x50, TGT_LOCK1, 12);
    memcpy(img + BLK_OFF + 0x50 + 12, TGT_LOCK2, 12);
    mkcfg(&cfg, &s);
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_BAKED);
    assert(calcul_encode(ROM6_ID_LOCK1_DEF, 0x83, CALCUL_MODE_SIMLOCK,
                         DFLT_KEY, want_p1));
    assert(calcul_encode(ROM6_ID_LOCK2_DEF, 0x83, CALCUL_MODE_SIMLOCK,
                         DFLT_KEY, want_p2));
    assert(!memcmp(img + BLK_OFF + 0x38, want_p1, 12));
    assert(!memcmp(img + BLK_OFF + 0x38 + 12, want_p2, 12));
    assert(!memcmp(img + BLK_OFF + 0x50, want_p1, 12));
    assert(!memcmp(img + BLK_OFF + 0x50 + 12, want_p2, 12));
    assert(strstr(s.buf, "[identity] bake refreshed 2 stale pair slots\n"));
    printf("[rom6id] BAKED: stale pair slots refreshed under bake key\n");
}

// Bake on a virgin store (every pair slot erased — 5210/8855 class): all 9
// slots are provisioned with the bake-key pair, so the firmware's second
// {70,16} upload rides the unlocked copy instead of 24 x 0xFF. The
// security-record checksum still reseals over the filled range.
static void test_preboot_baked_provisions_virgin_slots(void) {
    uint8_t img[0x200];
    uint8_t want_p1[12], want_p2[12];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Sink s;
    char code[6];
    int cksum_ok = 0, i;
    memset(img, 0xFF, sizeof img);   // virgin: erased records, erased slots
    mkcfg(&cfg, &s);
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_BAKED);
    assert(calcul_encode(ROM6_ID_LOCK1_DEF, 0x83, CALCUL_MODE_SIMLOCK,
                         DFLT_KEY, want_p1));
    assert(calcul_encode(ROM6_ID_LOCK2_DEF, 0x83, CALCUL_MODE_SIMLOCK,
                         DFLT_KEY, want_p2));
    for (i = 0; i < 9; ++i) {
        assert(!memcmp(img + BLK_OFF + 0x38 + i * 24, want_p1, 12));
        assert(!memcmp(img + BLK_OFF + 0x38 + i * 24 + 12, want_p2, 12));
    }
    assert(strstr(s.buf, "[identity] bake provisioned 9 virgin pair slots\n"));
    assert(!strstr(s.buf, "stale pair slots"));
    assert(rom6_identity_seccode(img, sizeof img, BLK_OFF, code, &cksum_ok));
    assert(!strcmp(code, "12345") && cksum_ok);
    printf("[rom6id] BAKED: virgin pair slots provisioned under bake key\n");
}

// Bake on a mixed store (populated stale slots beside erased ones): only
// the stale slots are refreshed; erased slots stay erased ("erased left
// alone") and no virgin provisioning fires.
static void test_preboot_baked_mixed_slots_keep_erased(void) {
    static uint8_t ff24[24];
    uint8_t img[0x200];
    uint8_t want_p1[12], want_p2[12];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Sink s;
    int i;
    memset(ff24, 0xFF, sizeof ff24);
    memset(img, 0xFF, sizeof img);
    memcpy(img + BLK_OFF + 0x38, TGT_LOCK1, 12);
    memcpy(img + BLK_OFF + 0x38 + 12, TGT_LOCK2, 12);
    mkcfg(&cfg, &s);
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_BAKED);
    assert(calcul_encode(ROM6_ID_LOCK1_DEF, 0x83, CALCUL_MODE_SIMLOCK,
                         DFLT_KEY, want_p1));
    assert(calcul_encode(ROM6_ID_LOCK2_DEF, 0x83, CALCUL_MODE_SIMLOCK,
                         DFLT_KEY, want_p2));
    assert(!memcmp(img + BLK_OFF + 0x38, want_p1, 12));
    assert(!memcmp(img + BLK_OFF + 0x38 + 12, want_p2, 12));
    for (i = 1; i < 9; ++i)
        assert(!memcmp(img + BLK_OFF + 0x38 + i * 24, ff24, 24));
    assert(strstr(s.buf, "[identity] bake refreshed 1 stale pair slot\n"));
    assert(!strstr(s.buf, "virgin pair slots"));
    printf("[rom6id] BAKED: mixed store keeps erased slots erased\n");
}

// FFS pair-file refresh: a confirmed run (stepping headers) gets stale
// payloads rewritten under the imaged key; headers survive; a headerless
// image and a bad algo are read-only no-ops.
static void test_ffs_refresh(void) {
    uint8_t img[0x400];
    uint8_t want_p1[12], want_p2[12];
    uint8_t before[0x400];
    int n;
    memset(img, 0xFF, sizeof img);
    img[0x200] = 0x60; img[0x201] = 0x27; img[0x202] = 0x00; img[0x203] = 0x20;
    memcpy(img + 0x204, TGT_LOCK1, 12);
    memcpy(img + 0x204 + 12, TGT_LOCK2, 12);
    img[0x21C] = 0x60; img[0x21D] = 0x3F; img[0x21E] = 0x00; img[0x21F] = 0x38;
    memcpy(img + 0x220, TGT_LOCK1, 12);
    memcpy(img + 0x220 + 12, TGT_LOCK2, 12);
    memcpy(before, img, sizeof img);
    assert(calcul_encode(ROM6_ID_LOCK1_DEF, 0x83, CALCUL_MODE_SIMLOCK,
                         DFLT_KEY, want_p1));
    assert(calcul_encode(ROM6_ID_LOCK2_DEF, 0x83, CALCUL_MODE_SIMLOCK,
                         DFLT_KEY, want_p2));
    n = rom6_identity_ffs_refresh(img, sizeof img, 0x83, DFLT_KEY, NULL, NULL);
    assert(n == 2);
    assert(!memcmp(img + 0x204, want_p1, 12));
    assert(!memcmp(img + 0x204 + 12, want_p2, 12));
    assert(!memcmp(img + 0x220, want_p1, 12));
    assert(!memcmp(img + 0x220 + 12, want_p2, 12));
    assert(img[0x200] == 0x60 && img[0x21C] == 0x60);   // headers intact
    // Stride-36 run (FuBu8850 v5.31 grammar: header + 24B pair + 8B trailer):
    // stale pairs refresh, per-entry trailers survive byte-identical.
    memset(img, 0xFF, sizeof img);
    img[0x100] = 0x60; img[0x101] = 0x7B; img[0x102] = 0x00; img[0x103] = 0x20;
    memcpy(img + 0x104, TGT_LOCK1, 12);
    memcpy(img + 0x104 + 12, TGT_LOCK2, 12);
    memcpy(img + 0x104 + 24, "\x10\x62\x01\x1C\x00\x00\x9A\xAB", 8);
    img[0x124] = 0x60; img[0x125] = 0x93; img[0x126] = 0x00; img[0x127] = 0x38;
    memcpy(img + 0x128, TGT_LOCK1, 12);
    memcpy(img + 0x128 + 12, TGT_LOCK2, 12);
    memcpy(img + 0x128 + 24, "\x10\xB5\x01\x1C\x00\x00\x99\xFF", 8);
    n = rom6_identity_ffs_refresh(img, sizeof img, 0x83, DFLT_KEY, NULL, NULL);
    assert(n == 2);
    assert(!memcmp(img + 0x104, want_p1, 12));
    assert(!memcmp(img + 0x104 + 12, want_p2, 12));
    assert(!memcmp(img + 0x128, want_p1, 12));
    assert(!memcmp(img + 0x128 + 12, want_p2, 12));
    assert(!memcmp(img + 0x104 + 24, "\x10\x62\x01\x1C\x00\x00\x9A\xAB", 8));
    assert(!memcmp(img + 0x128 + 24, "\x10\xB5\x01\x1C\x00\x00\x99\xFF", 8));
    assert(img[0x100] == 0x60 && img[0x124] == 0x60);   // headers intact
    printf("[rom6id] FFS pair-file: stride-36 run refreshed, trailers kept\n");
    memcpy(img, before, sizeof img);
    assert(rom6_identity_ffs_refresh(img, sizeof img, 0x80, DFLT_KEY,
                                     NULL, NULL) == 0);
    memset(img, 0xFF, sizeof img);   // no headers at all
    assert(rom6_identity_ffs_refresh(img, sizeof img, 0x83, DFLT_KEY,
                                     NULL, NULL) == 0);
    assert(rom6_identity_ffs_refresh(NULL, sizeof img, 0x83, DFLT_KEY,
                                     NULL, NULL) == 0);
    printf("[rom6id] FFS pair-file: stale run refreshed, headers kept\n");
}

// FAID completeness: synthetic store-A payloads per line rule. The 8210
// vector doubles as the live-firmware oracle (computed 0x030B vs stale 0x0327
// observed at the 0x3002DE check; block = ASCII "490154208210015" + NUL).
#define FAID_IMG 0x1200u

static void test_faid_nsm_sets(void) {
    static uint8_t img[FAID_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    memset(img, 0, sizeof img);
    memcpy(img + 0x570, "\x00\x00\x01\x00\x00\x01\x18\x00", 8);
    memcpy(img + 0x58C, "\x01\x01\x00", 3);
    img[0x56E] = 0x03; img[0x56F] = 0x27;   // stale donor expected
    img[0x58F] = 0x11;                        // addend
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420821001") == 1);
    assert(img[0x56E] == 0x03 && img[0x56F] == 0x0B);   // 0x02FA + 0x11
    assert(strstr(s.buf, "[identity] FAID complete (NSM): "
                "stored 0x0327 -> 0x030B (block sum 0x02FA + addend 0x11)\n"));
    printf("[rom6id] FAID NSM: stale expected set to computed\n");
}

static void test_faid_already_complete(void) {
    static uint8_t img[FAID_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    memset(img, 0, sizeof img);
    memcpy(img + 0x570, "\x00\x00\x01\x00\x00\x01\x18\x00", 8);
    memcpy(img + 0x58C, "\x01\x01\x00", 3);
    img[0x56E] = 0x03; img[0x56F] = 0x0B;   // already == computed
    img[0x58F] = 0x11;
    uint8_t before[FAID_IMG];
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420821001") == 0);
    assert(!memcmp(before, img, sizeof img));
    assert(strstr(s.buf, "[identity] FAID already complete (NSM): "
                "stored == computed 0x030B, untouched\n"));
    printf("[rom6id] FAID already complete: untouched\n");
}

// Repacked NSM (8250 v6.02 J vector, POKE-proven live: stored 0x0319 with
// the repacked body completes to 0x030B and advances Security-code → Time).
// The decoy +0x58F=0x01 must be ignored: the rule uses the 0x11 default.
static void test_faid_nsmr_sets(void) {
    static uint8_t img[FAID_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    memset(img, 0, sizeof img);
    memcpy(img + 0x568, "\xD3\x31\x3B\xD9", 4);   // record ID (nonzero:
    img[0x56C] = 0x00; img[0x56D] = 0x00;         // `00 00` cell context
    img[0x56E] = 0x03; img[0x56F] = 0x19;         // stale expected
    memcpy(img + 0x570, "\x00\x01\x00\x00\x00\x00\x00\x00", 8);
    img[0x58F] = 0x01;                        // decoy, not the addend
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420825001") == 1);
    // block sum 0x02FA ("490154208250011" + NUL) + default 0x11 = 0x030B
    assert(img[0x56E] == 0x03 && img[0x56F] == 0x0B);
    assert(strstr(s.buf, "[identity] FAID complete (NSMR): "
                "stored 0x0319 -> 0x030B (block sum 0x02FA + addend 0x11)\n"));
    printf("[rom6id] FAID NSMR: stale expected set to computed\n");
}

static void test_faid_3310_sets(void) {
    static uint8_t img[FAID_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    memset(img, 0, sizeof img);
    memcpy(img + 0x66C, "\xD1\x35\x38\xDA", 4);   // cipher
    img[0x670] = 0x00; img[0x671] = 0x00;         // cipher gap
    img[0x672] = 0x03; img[0x673] = 0x10;         // stale expected
    img[0x691] = 0x11;                            // addend
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420331001") == 1);
    // block sum 0x02F9 ("490154203310018" + NUL) + 0x11 = 0x030A
    assert(img[0x672] == 0x03 && img[0x673] == 0x0A);
    assert(strstr(s.buf, "[identity] FAID complete (FAID3310): "
                "stored 0x0310 -> 0x030A (block sum 0x02F9 + addend 0x11)\n"));
    printf("[rom6id] FAID 3310: stale expected set to computed\n");
}

static void test_faid_hdr_sets(void) {
    static uint8_t img[FAID_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    memset(img, 0, sizeof img);
    memcpy(img + 0x1000, "\xD8\x3B\x30\xD8\x00\x00", 6);
    img[0x1006] = 0x03; img[0x1007] = 0xB7;   // stale expected
    img[0x1008] = 0x20;                       // length byte
    img[0x699] = 0x11;                        // addend
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420333001") == 1);
    // block sum 0x02F9 ("490154203330016" + NUL) + 0x11 = 0x030A
    assert(img[0x1006] == 0x03 && img[0x1007] == 0x0A);
    assert(strstr(s.buf, "[identity] FAID complete (FAIDHDR): "
                "stored 0x03B7 -> 0x030A (block sum 0x02F9 + addend 0x11)\n"));
    printf("[rom6id] FAID HDR: stale expected set to computed\n");
}

// FAIDHDR with a virgin-erased addend slot (5210 vector: stale 0x03B7 cell,
// erased +0x699): the 0x11 firmware default completes the rule instead of
// skipping — POKE-proven live (Security-code → SEARCH).
static void test_faid_hdr_erased_addend_uses_default(void) {
    static uint8_t img[FAID_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    memset(img, 0, sizeof img);
    memcpy(img + 0x1000, "\xD8\x3B\x30\xD8\x00\x00", 6);
    img[0x1006] = 0x03; img[0x1007] = 0xB7;   // stale expected
    img[0x1008] = 0x20;                       // length byte
    img[0x699] = 0xFF;                        // virgin-erased addend
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420521001") == 1);
    // block sum 0x02FA ("490154205210018" + NUL) + default 0x11 = 0x030B
    assert(img[0x1006] == 0x03 && img[0x1007] == 0x0B);
    assert(strstr(s.buf, "[identity] FAID complete (FAIDHDR+dflt): "
                "stored 0x03B7 -> 0x030B (block sum 0x02FA + addend 0x11)\n"));
    printf("[rom6id] FAID HDR+dflt: erased addend completed via default\n");
}

// FFS cell record (3350 v5.22 vector, POKE-proven live: both 0x03B7 copies
// complete to 0x030A and advance Security-code → standby). Every match is
// completed; a suffix-mismatched lookalike is left alone.
static void test_faid_cell_sets(void) {
    static uint8_t img[FAID_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    memset(img, 0, sizeof img);
    memcpy(img + 0x800, "\x00\x3C\x00\x00\x08\x3A\x06\x7A", 8);
    img[0x808] = 0x03; img[0x809] = 0xB7; img[0x80A] = 0xB0;
    memcpy(img + 0x900, "\x00\x3C\x00\x00\x08\x3A\x06\x7A", 8);
    img[0x908] = 0x03; img[0x909] = 0xB7; img[0x90A] = 0xB0;
    memcpy(img + 0xA00, "\x00\x3C\x00\x00\x08\x3A\x06\x7A", 8);
    img[0xA08] = 0x03; img[0xA09] = 0xB7; img[0xA0A] = 0x00;   // bad suffix
    img[0x699] = 0x11;                        // addend
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420335001") == 2);
    // block sum 0x02F9 ("490154203350018" + NUL) + 0x11 = 0x030A
    assert(img[0x808] == 0x03 && img[0x809] == 0x0A);
    assert(img[0x908] == 0x03 && img[0x909] == 0x0A);
    assert(img[0xA08] == 0x03 && img[0xA09] == 0xB7);   // untouched
    assert(strstr(s.buf, "[identity] FAID complete (FFSCELL): "
                "stored 0x03B7 -> 0x030A (block sum 0x02F9 + addend 0x11)\n"));
    printf("[rom6id] FAID FFSCELL: both copies set to computed\n");
}

// Direct +0x67A cell (5510 v3.50 vector, POKE-proven live: 0x0328 → 0x0307
// advances Security-code → standby). Fires only when no FFS rule matches:
// the synthetic image carries no FFS records.
static void test_faid_cell67a_sets(void) {
    static uint8_t img[FAID_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    memset(img, 0, sizeof img);
    img[0x678] = 0x00; img[0x679] = 0x00;   // `00 00` context
    img[0x67A] = 0x03; img[0x67B] = 0x28;    // stale expected
    img[0x699] = 0x11;                        // addend
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420551001") == 1);
    // block sum 0x02F6 ("490154205510011" + NUL) + 0x11 = 0x0307
    assert(img[0x67A] == 0x03 && img[0x67B] == 0x07);
    assert(strstr(s.buf, "[identity] FAID complete (CELL67A): "
                "stored 0x0328 -> 0x0307 (block sum 0x02F6 + addend 0x11)\n"));
    printf("[rom6id] FAID CELL67A: direct cell set to computed\n");
}

// Shifted NSM (8890 v12.16 A vector, POKE-proven live: 0x0301 → 0x0318
// advances Security-code → Time). The classic-offset decoys must not fire:
// +0x56E reads the record ID tail here, not a cell.
static void test_faid_nsms_sets(void) {
    static uint8_t img[FAID_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    memset(img, 0, sizeof img);
    memcpy(img + 0x56C, "\xD3\x30\x98\xDC", 4);   // record ID
    img[0x570] = 0x00; img[0x571] = 0x00;         // `00 00` context
    img[0x572] = 0x03; img[0x573] = 0x01;         // stale expected
    memcpy(img + 0x574, "\x01\x00\x01\x00\x00\x01\x18\x01", 8);
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420889001") == 1);
    // block sum 0x0307 ("490154208890014" + NUL) + default 0x11 = 0x0318
    assert(img[0x572] == 0x03 && img[0x573] == 0x18);
    assert(strstr(s.buf, "[identity] FAID complete (NSMS): "
                "stored 0x0301 -> 0x0318 (block sum 0x0307 + addend 0x11)\n"));
    printf("[rom6id] FAID NSMS: shifted cell set to computed\n");
}

// Virgin fixed-offset slot (8290 NSB-7 v5.22 A live vector: loader publishes
// table+0x9D4 to the 0x130A8C mirror, WATCH reads the firmware computing
// 0x0315, POKE of RAM 0x0315 and image +0x9DA = 0x0315 both advance
// Security-code → standby). The erased 8B body is the virgin precondition:
// only it writes, never an overwrite of populated bytes.
static void test_faid_nsm9da_sets(void) {
    static uint8_t img[FAID_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    memset(img, 0, sizeof img);
    memcpy(img + 0x500, "\x01\x00\x01\x00\x00\x01\x18\x01", 8);   // anchor
    memcpy(img + 0x51D, "\x01\x01\x00\x11", 4);                  // tail+addend
    memset(img + 0x9D4, 0xFF, 8);                                // virgin body
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420829001") == 1);
    // block sum 0x0304 ("490154208290017" + NUL) + default 0x11 = 0x0315
    assert(img[0x9DA] == 0x03 && img[0x9DB] == 0x15);
    assert(strstr(s.buf, "[identity] FAID complete (NSM9DA): "
                "stored 0xFFFF -> 0x0315 (block sum 0x0304 + addend 0x11)\n"));
    printf("[rom6id] FAID NSM9DA: virgin slot set to computed\n");
}

// NSM9DA skips: anchor mismatch, populated body (never overwritten), and
// the 2100 NAM-2 shape (FAID3310 positional overlap must fail safe on its
// erased addend, never claim the slot).
static void test_faid_nsm9da_skips(void) {
    static uint8_t img[FAID_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    uint8_t before[FAID_IMG];
    // Anchor mismatch: virgin body alone never fires.
    memset(img, 0, sizeof img);
    memset(img + 0x9D4, 0xFF, 8);
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420829001") == 0);
    assert(!memcmp(before, img, sizeof img));
    assert(strstr(s.buf, "[identity] FAID: no validated source rule fires"));
    // Populated body: same anchor, donor-like bytes — left as is.
    memcpy(img + 0x500, "\x01\x00\x01\x00\x00\x01\x18\x01", 8);
    memcpy(img + 0x51D, "\x01\x01\x00\x11", 4);
    img[0x9D4] = 0x00; img[0x9D5] = 0x00; img[0x9DA] = 0x03; img[0x9DB] = 0x07;
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420829001") == 0);
    assert(!memcmp(before, img, sizeof img));
    assert(strstr(s.buf, "[identity] FAID: no validated source rule fires"));
    // 2100 NAM-2 v5.84 shape: restructured check, no rule — the FAID3310
    // overlap must fail safe, and NSM9DA must not claim it either.
    memset(img, 0, sizeof img);
    img[0x66A] = 0x03; img[0x66B] = 0x06;   // donor stored (real cell)
    img[0x66F] = 0x01;                        // FAID3310 shape bit
    img[0x691] = 0xFF;                        // ...with erased addend
    img[0x699] = 0xFF;
    img[0x6AA] = 0x00; img[0x6AB] = 0x11;     // halfword addend (real cell)
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420210001") == 0);
    assert(!memcmp(before, img, sizeof img));
    assert(strstr(s.buf, "[identity] FAID: addend slot erased (FAID3310)"));
    printf("[rom6id] FAID NSM9DA skips: anchor, body, 2100 shape\n");
}

static void test_faid_skips(void) {
    static uint8_t img[FAID_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    uint8_t before[FAID_IMG];
    // No rule fires on zeros.
    memset(img, 0, sizeof img);
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420821001") == 0);
    assert(!memcmp(before, img, sizeof img));
    assert(strstr(s.buf, "[identity] FAID: no validated source rule fires"));
    // Erased addend fails safe even with a valid skeleton.
    memcpy(img + 0x570, "\x00\x00\x01\x00\x00\x01\x18\x00", 8);
    memcpy(img + 0x58C, "\x01\x01\x00", 3);
    img[0x56E] = 0x03; img[0x56F] = 0x27;
    img[0x58F] = 0xFF;
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "49015420821001") == 0);
    assert(!memcmp(before, img, sizeof img));
    assert(strstr(s.buf, "[identity] FAID: addend slot erased (NSM)"));
    // Non-digit input fails safe.
    memcpy(before, img, sizeof img);
    assert(rom6_identity_faid_complete(&cfg, img, sizeof img,
                                       "4901542082100X") == 0);
    assert(!memcmp(before, img, sizeof img));
    printf("[rom6id] FAID skips: no rule, erased addend, bad digits\n");
}

// Record-0x10B checksum directory (5210 v5.40 A live vector, WATCH-measured:
// virgin payload with the baked identity [0..18]+[20..55] and seccode
// 12 34 50 at +0x110 sums to 0xFBAE while the directory holds 0x187D).
static const uint8_t CKDIR_ID0[19] = {
    0x8B, 0xA1, 0x73, 0x8A, 0xBB, 0x1C, 0xFD, 0x73, 0xC3, 0xA4, 0xDD, 0x23,
    0x49, 0x01, 0x54, 0x20, 0x52, 0x10, 0x01 };
static const uint8_t CKDIR_ID1[36] = {
    0x7E, 0x4B, 0xC9, 0x66, 0x68, 0x17, 0x6A, 0x09, 0x0A, 0x99, 0x7D, 0x73,
    0xC5, 0x8E, 0x14, 0xB3, 0x3B, 0xA6, 0xB6, 0x2C, 0x2C, 0xE0, 0xFA, 0xE5,
    0xBF, 0x50, 0xC3, 0x4C, 0xBB, 0xA8, 0x4D, 0xC3, 0xA7, 0x7D, 0xC1, 0x47 };
#define CKDIR_IMG 0x9000
#define CKDIR_ENTRY 0x2000

static void ckdir_mkimg(uint8_t* img) {
    memset(img, 0xFF, CKDIR_IMG);
    memcpy(img, CKDIR_ID0, sizeof CKDIR_ID0);
    memcpy(img + 20, CKDIR_ID1, sizeof CKDIR_ID1);
    img[0x110] = 0x12; img[0x111] = 0x34; img[0x112] = 0x50;
    memcpy(img + CKDIR_ENTRY, "\x10\xB0\x01\x1C", 4);
}

static void test_ckdir_sets(void) {
    static uint8_t img[CKDIR_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    ckdir_mkimg(img);
    img[CKDIR_ENTRY + 4] = 0x00; img[CKDIR_ENTRY + 5] = 0x00;
    img[CKDIR_ENTRY + 6] = 0x18; img[CKDIR_ENTRY + 7] = 0x7D;
    mkcfg(&cfg, &s);
    assert(rom6_identity_ckdir_refresh(&cfg, img, sizeof img) == 1);
    assert(img[CKDIR_ENTRY + 4] == 0x00 && img[CKDIR_ENTRY + 5] == 0x00);
    assert(img[CKDIR_ENTRY + 6] == 0xFB && img[CKDIR_ENTRY + 7] == 0xAE);
    assert(strstr(s.buf, "[identity] CKDIR complete: "
                "stored 0x187D -> 0xFBAE "
                "(payload [0..283] sum 0xFBAE)\n"));
    printf("[rom6id] CKDIR: stale directory set to computed\n");
}

static void test_ckdir_skips(void) {
    static uint8_t img[CKDIR_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    uint8_t before[CKDIR_IMG];
    // No entry: untouched.
    memset(img, 0xFF, sizeof img);
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);
    assert(rom6_identity_ckdir_refresh(&cfg, img, sizeof img) == 0);
    assert(!memcmp(before, img, sizeof img));
    assert(strstr(s.buf, "[identity] CKDIR: no record-0x10B directory entry"));
    // Non-BE32-shaped value: untouched.
    ckdir_mkimg(img);
    img[CKDIR_ENTRY + 4] = 0x12; img[CKDIR_ENTRY + 5] = 0x34;
    img[CKDIR_ENTRY + 6] = 0x56; img[CKDIR_ENTRY + 7] = 0x78;
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);
    assert(rom6_identity_ckdir_refresh(&cfg, img, sizeof img) == 0);
    assert(!memcmp(before, img, sizeof img));
    assert(strstr(s.buf, "[identity] CKDIR: directory value not BE32-shaped"));
    // Already complete: untouched.
    ckdir_mkimg(img);
    img[CKDIR_ENTRY + 4] = 0x00; img[CKDIR_ENTRY + 5] = 0x00;
    img[CKDIR_ENTRY + 6] = 0xFB; img[CKDIR_ENTRY + 7] = 0xAE;
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);
    assert(rom6_identity_ckdir_refresh(&cfg, img, sizeof img) == 0);
    assert(!memcmp(before, img, sizeof img));
    assert(strstr(s.buf, "[identity] CKDIR already complete: "
                "stored == computed 0xFBAE, untouched\n"));
    printf("[rom6id] CKDIR skips: no entry, bad shape, already complete\n");
}

// Record-0x1037 directory + defaults-table BCD, combined vector
// (FuBu8850 v5.31 live pins: record gate computed 0xA1D3 vs stored 0x9D7D;
// FAID block live "12345693603332" vs baked digits "44890110182840").
// Old pair af99/bef8 (sum 0x0D07), new pair under (0x83, 00160010)
// c58e14b3../4054d5c7.. (sum 0x0D54): entries 0x9D7D + 10 * 77 - 150.
static const uint8_t CKDIR2_OLD[24] = {
    0xAF, 0x99, 0x1C, 0x8F, 0xB0, 0x22, 0x9F, 0x90, 0xC3, 0x75, 0xAE, 0xD9,
    0xBE, 0xF8, 0xFE, 0x93, 0x21, 0xD5, 0x8D, 0x6E, 0x2A, 0x70, 0x07, 0x7B };
static const uint8_t CKDIR2_NEW[24] = {
    0xC5, 0x8E, 0x14, 0xB3, 0x3B, 0xA6, 0xB6, 0x2C, 0x2C, 0xE0, 0xFA, 0xE5,
    0x40, 0x54, 0xD5, 0xC7, 0x45, 0xA1, 0xB3, 0x20, 0x79, 0xC3, 0x95, 0xD2 };
static const uint8_t CKDIR2_BCD[7] =
    { 0x44,0x89,0x01,0x10,0x18,0x28,0x40 };
#define CKDIR2_RUN 0x1000
#define CKDIR2_E1 0x2000
#define CKDIR2_E2 0x2010

static void ckdir2_mkimg(uint8_t* img) {
    memset(img, 0xFF, CKDIR_IMG);
    // Confirmed stride-28 run: headers [60 10 00 20] / [60 28 00 38].
    memcpy(img + CKDIR2_RUN, "\x60\x10\x00\x20", 4);
    memcpy(img + CKDIR2_RUN + 4, CKDIR2_OLD, sizeof CKDIR2_OLD);
    memcpy(img + CKDIR2_RUN + 28, "\x60\x28\x00\x38", 4);
    // Valid BCD table ("12345693603332" + FF) before E1, like the FuBu
    // [32ff] markers; E2 ([077b]) has none.
    memcpy(img + CKDIR2_E1 - 6, "\x12\x34\x56\x93\x60\x33\x32\xFF", 8);
    // Two directory entries, both holding 0x9D7D.
    memcpy(img + CKDIR2_E1, "\x32\xFF\x10\x37\x01\x1C", 6);
    memcpy(img + CKDIR2_E2, "\x07\x7B\x10\x37\x01\x1C", 6);
}

static void ckdir2_setval(uint8_t* img, size_t e, uint16_t v) {
    img[e + 6] = 0x00; img[e + 7] = 0x00;
    img[e + 8] = (uint8_t)(v >> 8); img[e + 9] = (uint8_t)v;
}

static void test_ckdir2_sets(void) {
    static uint8_t img[CKDIR_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    ckdir2_mkimg(img);
    ckdir2_setval(img, CKDIR2_E1, 0x9D7D);
    ckdir2_setval(img, CKDIR2_E2, 0x9D7D);
    mkcfg(&cfg, &s);
    assert(rom6_identity_ckdir2_refresh(&cfg, img, sizeof img,
                                        0x83, DFLT_KEY,
                                        "44890110182840") == 2);
    assert(!memcmp(img + CKDIR2_E1 - 6, CKDIR2_BCD, sizeof CKDIR2_BCD));
    assert(img[CKDIR2_E1 + 8] == 0x9F && img[CKDIR2_E1 + 9] == 0xE9);
    assert(img[CKDIR2_E2 + 8] == 0x9F && img[CKDIR2_E2 + 9] == 0xE9);
    assert(strstr(s.buf, "[identity] CKDIR2 table: defaults-table BCD "
                "synced to baked digits\n"));
    assert(strstr(s.buf, "[identity] CKDIR2 complete: "
                "stored 0x9D7D -> 0x9FE9 "
                "(pair delta 10 x 77, bcd delta -150)\n"));
    printf("[rom6id] CKDIR2: stale table + directories set to computed\n");
}

static void test_ckdir2_skips(void) {
    static uint8_t img[CKDIR_IMG];
    Rom6IdentityConfig cfg;
    Sink s;
    uint8_t before[CKDIR_IMG];
    // No entry and no table (run present): untouched.
    memset(img, 0xFF, sizeof img);
    memcpy(img + CKDIR2_RUN, "\x60\x10\x00\x20", 4);
    memcpy(img + CKDIR2_RUN + 28, "\x60\x28\x00\x38", 4);
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);
    assert(rom6_identity_ckdir2_refresh(&cfg, img, sizeof img,
                                        0x83, DFLT_KEY,
                                        "44890110182840") == 0);
    assert(!memcmp(before, img, sizeof img));
    assert(strstr(s.buf, "[identity] CKDIR2: no record-0x1037 directory entry"));
    // No run (entries present): untouched.
    ckdir2_mkimg(img);
    memset(img + CKDIR2_RUN, 0xFF, 56);
    ckdir2_setval(img, CKDIR2_E1, 0x9D7D);
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);
    assert(rom6_identity_ckdir2_refresh(&cfg, img, sizeof img,
                                        0x83, DFLT_KEY,
                                        "44890110182840") == 0);
    assert(!memcmp(before, img, sizeof img));
    assert(strstr(s.buf, "[identity] CKDIR2: no confirmed pair run"));
    // Non-BE32-shaped value: that entry left, the valid one still served.
    ckdir2_mkimg(img);
    memcpy(img + CKDIR2_E1 + 6, "\x12\x34\x56\x78", 4);
    ckdir2_setval(img, CKDIR2_E2, 0x9D7D);
    mkcfg(&cfg, &s);
    assert(rom6_identity_ckdir2_refresh(&cfg, img, sizeof img,
                                        0x83, DFLT_KEY,
                                        "44890110182840") == 1);
    assert(img[CKDIR2_E1 + 6] == 0x12 && img[CKDIR2_E1 + 9] == 0x78);
    assert(img[CKDIR2_E2 + 8] == 0x9F && img[CKDIR2_E2 + 9] == 0xE9);
    assert(strstr(s.buf, "[identity] CKDIR2: directory value not BE32-shaped"));
    // Bad digits: tables left, entries still get the pair delta (0xA07F).
    ckdir2_mkimg(img);
    ckdir2_setval(img, CKDIR2_E1, 0x9D7D);
    ckdir2_setval(img, CKDIR2_E2, 0x9D7D);
    memcpy(before, img, sizeof img);
    before[CKDIR2_E1 + 8] = 0xA0; before[CKDIR2_E1 + 9] = 0x7F;
    before[CKDIR2_E2 + 8] = 0xA0; before[CKDIR2_E2 + 9] = 0x7F;
    mkcfg(&cfg, &s);
    assert(rom6_identity_ckdir2_refresh(&cfg, img, sizeof img,
                                        0x83, DFLT_KEY,
                                        "4489011018284X") == 2);
    assert(!memcmp(before, img, sizeof img));
    assert(strstr(s.buf, "[identity] CKDIR2: no usable digits"));
    // Already complete (second-bake state: run payload and table already
    // new, entries already at the delta): untouched.
    ckdir2_mkimg(img);
    memcpy(img + CKDIR2_RUN + 4, CKDIR2_NEW, sizeof CKDIR2_NEW);
    memcpy(img + CKDIR2_E1 - 6, CKDIR2_BCD, sizeof CKDIR2_BCD);
    ckdir2_setval(img, CKDIR2_E1, 0x9FE9);
    ckdir2_setval(img, CKDIR2_E2, 0x9FE9);
    memcpy(before, img, sizeof img);
    mkcfg(&cfg, &s);
    assert(rom6_identity_ckdir2_refresh(&cfg, img, sizeof img,
                                        0x83, DFLT_KEY,
                                        "44890110182840") == 0);
    assert(!memcmp(before, img, sizeof img));
    assert(strstr(s.buf, "[identity] CKDIR2 already complete: "
                "stored == computed 0x9FE9, untouched\n"));
    printf("[rom6id] CKDIR2 skips: no entry, no run, bad shape, bad digits, complete\n");
}

int main(void) {
    test_reference_vector();
    test_decode_round_trip();
    test_verify_target();
    test_target_round_trip();
    test_verify_defaults_fail();
    test_bounded_search();
    test_mint_msid();
    test_cobba_regs();
    test_profile_identity_override_parity();
    test_preboot_backend_neutral();
    test_preboot_consistent();
    test_frontend_prepare_preserves_coherent_image();
    test_frontend_prepare_bakes_located_virgin_block();
    test_3330_trailer_seed_faid();
    test_frontend_bake_stays_inside_eeprom_partition();
    test_preboot_coherent_untouched();
    test_preboot_consistent_fastpath();
    test_preboot_baked();
    test_preboot_badrange();
    test_preboot_optout();
    test_locate_active();
    test_locate_offset();
    test_locate_blank();
    test_locate_truncated();
    test_seccode_ok();
    test_seccode_mismatch();
    test_seccode_unreadable();
    test_preboot_baked_reseals();
    test_seccode_enc();
    test_preboot_baked_badcode_resets();
    test_preboot_baked_preset_reset();
    test_preboot_coherent_locked_preserves_slots();
    test_preboot_baked_refreshes_slots();
    test_preboot_baked_provisions_virgin_slots();
    test_preboot_baked_mixed_slots_keep_erased();
    test_ffs_refresh();
    test_faid_nsm_sets();
    test_faid_nsmr_sets();
    test_faid_already_complete();
    test_faid_3310_sets();
    test_faid_hdr_sets();
    test_faid_hdr_erased_addend_uses_default();
    test_faid_cell_sets();
    test_faid_cell67a_sets();
    test_faid_nsms_sets();
    test_faid_nsm9da_sets();
    test_faid_nsm9da_skips();
    test_faid_skips();
    test_ckdir_sets();
    test_ckdir_skips();
    test_ckdir2_sets();
    test_ckdir2_skips();
    printf("[rom6id] all cases pass\n");
    return 0;
}
