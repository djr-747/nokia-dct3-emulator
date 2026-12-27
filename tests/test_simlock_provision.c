// ROM-4 low-record provisioning contract (generic offline family).
//
// The DSP-validated goldens below come from the passing same-commit counterfactual
// (6110 registration at 43,434,032 with both lifecycle probes): seed D7BCFC5C,
// plain identity 49051810320711, modeled key 00160010. The provisioner must generate
// byte-identical records from the firmware footer + EEPROM identity alone — no
// message replacement, no synthetic MSID CRC, no profile/model-name guessing.
//
// Covered: actual seed/key/identity coherence (+DSP goldens), masked vs verbatim
// transit framing, erased-slot fallback init, missing-input no-partial-sets,
// NSB-checksum ordering over the final state, file-source persistence (no stored
// resets), idempotence, the preserved 5110 legacy path, and the Nokia-wide
// FAID key constant contract (independent re-derivation into rec706/704).

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hw/mad2/mad2.h"
#include "hw/eeprom/eeprom.h"
#include "models/model.h"
#include "services/eeprom_provision.h"
#include "services/dct3_calcul.h"
#include "services/cobba_serial.h"

// DSP-validated 6110 vectors (passing counterfactual; key 00160010):
// FLASH record for seed D7BCFC5C, IMEI record for plain 49051810320711.
static const uint8_t GOLD_6110_FLID[12] =
    { 0x36,0x9A,0x35,0xD6,0x9D,0x66,0x21,0x88,0xDA,0xF3,0xF6,0x4B };
static const uint8_t GOLD_6110_IREC[12] =
    { 0x0C,0x80,0x20,0x55,0x4D,0xD8,0xD3,0xC4,0xFB,0x7D,0xED,0xFB };

// The accepted open profile (plaintexts, not records).
static const uint8_t OPEN_P1[12] = {
    0xFF,0xFF,0xFF,0xFF,0xFF,0x0F,0x00,0x00,0x00,0x78,0x54,0xC2 };
static const uint8_t OPEN_P2[12] = {
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x08,0x7C,0x54,0xC2 };

// 6110 NSE-3 v5.48 pinned MSID (test vector, copied from the profile).
static const uint8_t MSID_6110[13] =
    { 0x82,0xC3,0x68,0xB2,0x50,0x86,0xB3,0xEB,0x49,0x07,0x50,0x69,0xD6 };
// 5110 NSE-1 v5.30 pinned MSID (measured; decodes to the modeled COBBA).
static const uint8_t MSID_5110[13] =
    { 0x82,0x64,0xB0,0x00,0xEB,0x8F,0x45,0x7E,0x16,0x8B,0xD2,0xD3,0x2A };

// Independent re-derivation of the documented transit pad (firmware 5110 v5.30
// 0x25792C..0x2579A2: pair-products, bitrev-not-reversed key, XOR over 24 bytes).
static void test_pad(const uint8_t imei_rec[12], uint8_t pad[12]) {
    uint8_t x[24];
    for (int i = 0; i < 12; ++i) { x[i] = imei_rec[i]; x[12 + i] = imei_rec[i]; }
    for (int i = 0; i < 12; ++i) {
        unsigned p = (unsigned)x[2 * i] * (unsigned)x[2 * i + 1];
        x[2 * i] = (uint8_t)(p & 0xFF); x[2 * i + 1] = (uint8_t)((p >> 8) & 0xFF);
    }
    for (int j = 0; j < 12; ++j) {
        uint8_t s = (uint8_t)~x[23 - j], r = 0;
        for (int b = 0; b < 8; ++b)
            if (s & (1u << b)) r |= (uint8_t)(1u << (7 - b));
        pad[j] = r;
    }
}

static uint8_t* test_flash(uint32_t size, const uint8_t seed[4]) {
    uint8_t* mem = calloc(1, size);
    assert(mem);
    memcpy(mem + size - 4, seed, 4);
    return mem;
}

static void test_bcd(uint8_t* dst, const char* digits14) {
    for (int i = 0; i < 7; ++i)
        dst[i] = (uint8_t)(((digits14[2 * i] - '0') << 4) | (digits14[2 * i + 1] - '0'));
}

static void test_cobba_defaults(void) {
    unsetenv("DSP54_COBBA_REG5");
    unsetenv("DSP54_COBBA_REG6");
    uint8_t key[4];
    cobba_serial_bytes(key);
    // Modeled default serial: resident 4AC7 packs reg5=0x0160/reg6=0x0010 as
    // w0=(reg5&0xFFF)>>4=0x16, w1=reg6&0xFFF=0x10.
    assert(key[0] == 0x00 && key[1] == 0x16 && key[2] == 0x00 && key[3] == 0x10);
    assert(cobba_reg_value(5) == 0x0160 && cobba_reg_value(6) == 0x0010);
    // Overrides follow the same resident packing.
    setenv("DSP54_COBBA_REG5", "0x1234", 1);
    setenv("DSP54_COBBA_REG6", "0x00AB", 1);
    cobba_serial_bytes(key);
    assert(key[0] == 0x00 && key[1] == 0x23 && key[2] == 0x40 && key[3] == 0xAB);
    unsetenv("DSP54_COBBA_REG5");
    unsetenv("DSP54_COBBA_REG6");
    printf("[siml] cobba-serial helper ok\n");
}

static void test_5110_msid_coincidence(void) {
    // The 5110's measured MSID decodes to the modeled COBBA, so legacy nominal
    // and modeled keys coincide there (asserted, not assumed).
    uint8_t crc[4], cobba[4], hash[4];
    assert(calcul_decode_msid(MSID_5110, crc, cobba, hash));
    assert(!memcmp(cobba, (uint8_t[]){ 0x00,0x16,0x00,0x10 }, 4));
    printf("[siml] 5110 msid/key coincidence ok\n");
}

static const EepromLowRec LOWREC_MASKED = { 0 };
static const EepromLowRec LOWREC_VERBATIM = { 1 };
static const EepromLowRec LOWREC_3210 = {
    .verbatim_simlock = 1, .simlock_pairs = 10, .checksum_in_faid = 1
};

// 6110 end to end: footer seed + preserved plain identity -> DSP goldens,
// masked SIMlock that unmasks to the open profile, valid record checksum,
// idempotent second run.
static void test_6110_golden(void) {
    static Mad2 m;
    static ModelProfile prof;
    static EepromFaid faid;
    memset(&m, 0, sizeof m);
    memset(&prof, 0, sizeof prof);
    memset(&faid, 0, sizeof faid);
    static const uint8_t seed[4] = { 0xD7,0xBC,0xFC,0x5C };
    uint8_t* mem = test_flash(0x100000u, seed);

    prof.name = "6110-test";
    memcpy(prof.identity.msid, MSID_6110, 13);
    prof.identity.imei14 = "49015420611001";   // synthetic; plain identity wins
    prof.mem.flash_base = 0;
    prof.mem.flash_size = 0x100000u;
    prof.i2c_eeprom_size = 8192;
    prof.eeprom_lowrec = &LOWREC_MASKED;
    faid.identity_off = 0x000C;
    faid.secstate_off = 0x0380;
    faid.seclevel_off = 0x03A7;
    prof.eeprom_faid = &faid;
    m.model = &prof;
    m.mem = mem;
    m.mem_mask = 0x00FFFFFFu;
    for (unsigned i = 0; i < 0x8000; ++i)
        m.i2c_eeprom[i] = (uint8_t)((i * 0x25u + 0x41u) & 0xFF);   // synthetic donor
    test_bcd(&m.i2c_eeprom[0x0C], "49051810320711");   // the blob's real identity
    m.i2c_eeprom[0x13] = 0xFF;

    eeprom_provision(&m, 0);

    // DSP-validated goldens: no synthetic CRC, no profile/model-name inputs.
    assert(!memcmp(&m.i2c_eeprom[0x14], GOLD_6110_FLID, 12));
    assert(!memcmp(&m.i2c_eeprom[0x00], GOLD_6110_IREC, 12));
    // Plain identity preserved byte-for-byte (the bit1 agreement input).
    assert(!memcmp(&m.i2c_eeprom[0x0C], "\x49\x05\x18\x10\x32\x07\x11\xFF", 8));

    // Masked SIMlock unmasks (firmware-side) to the open profile.
    uint8_t key[4], p1[12], p2[12], pad[12];
    cobba_serial_bytes(key);
    assert(calcul_encode(OPEN_P1, 0x82, CALCUL_MODE_SIMLOCK, key, p1));
    assert(calcul_encode(OPEN_P2, 0x82, CALCUL_MODE_SIMLOCK, key, p2));
    test_pad(&m.i2c_eeprom[0x00], pad);
    for (int i = 0; i < 12; ++i) {
        assert(m.i2c_eeprom[0x20 + i] == (uint8_t)(p1[i] ^ pad[i]));
        assert(m.i2c_eeprom[0x2C + i] == (uint8_t)(p2[i] ^ pad[i]));
    }

    // Record-area checksum covers the rewritten set.
    unsigned s = 0;
    for (unsigned i = 0; i < 0x3E; ++i) s += m.i2c_eeprom[i];
    assert((((s >> 8) & 0xFF) == m.i2c_eeprom[0x3E]) &&
           ((s & 0xFF) == m.i2c_eeprom[0x3F]));

    // Idempotent: a second run over provisioned state changes nothing.
    uint8_t snap[0x41];
    memcpy(snap, m.i2c_eeprom, sizeof snap);
    eeprom_provision(&m, 0);
    assert(!memcmp(snap, m.i2c_eeprom, sizeof snap));

    free(mem);
    printf("[siml] 6110 golden ok\n");
}

// Verbatim build (8810-shape): stored SIMlock == encoded open profile, no pad.
static void test_verbatim_framing(void) {
    static Mad2 m;
    static ModelProfile prof;
    memset(&m, 0, sizeof m);
    memset(&prof, 0, sizeof prof);
    static const uint8_t seed[4] = { 0x85,0x47,0xDF,0x11 };
    uint8_t* mem = test_flash(0x200000u, seed);

    prof.name = "8810-test";
    static const uint8_t msid[13] =
        { 0x82,0xE8,0xB0,0x62,0x34,0xE4,0xC2,0x0C,0xB5,0xF4,0x9F,0xBA,0x19 };
    memcpy(prof.identity.msid, msid, 13);
    prof.identity.imei14 = "49015420881001";
    prof.mem.flash_base = 0;
    prof.mem.flash_size = 0x200000u;
    prof.i2c_eeprom_size = 16384;
    prof.eeprom_lowrec = &LOWREC_VERBATIM;
    prof.eeprom_faid = NULL;
    m.model = &prof;
    m.mem = mem;
    m.mem_mask = 0x00FFFFFFu;
    memset(m.i2c_eeprom, 0xA5, sizeof m.i2c_eeprom);
    test_bcd(&m.i2c_eeprom[0x0C], "49052570053590");
    m.i2c_eeprom[0x13] = 0xFF;

    eeprom_provision(&m, 0);

    uint8_t key[4], p1[12], p2[12];
    cobba_serial_bytes(key);
    assert(calcul_encode(OPEN_P1, 0x82, CALCUL_MODE_SIMLOCK, key, p1));
    assert(calcul_encode(OPEN_P2, 0x82, CALCUL_MODE_SIMLOCK, key, p2));
    assert(!memcmp(&m.i2c_eeprom[0x20], p1, 12));
    assert(!memcmp(&m.i2c_eeprom[0x2C], p2, 12));
    // FLASH seed honored (2 MB footer), IMEI from preserved identity.
    uint8_t plain[12], flid[12], irec[12], bcd[7];
    memcpy(plain, seed, 4);
    calcul_ppm_crc(plain);
    assert(calcul_encode(plain, 0x82, CALCUL_MODE_FLASH, key, flid));
    assert(!memcmp(&m.i2c_eeprom[0x14], flid, 12));
    assert(calcul_imei_record("49052570053590", 0x82, key, irec, bcd));
    assert(!memcmp(&m.i2c_eeprom[0x00], irec, 12));
    free(mem);
    printf("[siml] verbatim framing ok\n");
}

// 3210-shape template: erased identity initializes from imei_prefix, security
// state programs, both identity checksums finalize, seclevel erased.
static void test_erased_fallback_init(void) {
    static Mad2 m;
    static ModelProfile prof;
    static EepromFaid faid;
    memset(&m, 0, sizeof m);
    memset(&prof, 0, sizeof prof);
    memset(&faid, 0, sizeof faid);
    static const uint8_t seed[4] = { 0x23,0x86,0xFE,0xF6 };
    uint8_t* mem = test_flash(0x200000u, seed);

    prof.name = "3210-test";
    static const uint8_t msid[13] =
        { 0x82,0x88,0x8E,0x08,0x77,0x5E,0x30,0x34,0x0B,0x5B,0x24,0x9D,0xA7 };
    memcpy(prof.identity.msid, msid, 13);
    prof.identity.imei14 = "49015420321001";   // differs from imei_prefix: fallback wins
    prof.mem.flash_base = 0;
    prof.mem.flash_size = 0x200000u;
    prof.i2c_eeprom_size = 16384;
    prof.eeprom_lowrec = &LOWREC_3210;
    faid.identity_off = 0x000C;
    faid.seccode_off = 0x0110;
    faid.secstate_off = 0x06C8;
    faid.tunesec_cksum_off = 0x011C;
    faid.tunesec_sum_end = 0x011E;
    faid.config_start = 0x0120;
    faid.config_cksum_off = 0x0244;
    faid.config_corr0 = 0x0154;
    faid.config_corr1 = 0x0155;
    faid.imei_prefix = "49015420323751";
    faid.security_code = "12345";
    faid.seclevel_off = 0x06EE;
    prof.eeprom_faid = &faid;
    m.model = &prof;
    m.mem = mem;
    m.mem_mask = 0x00FFFFFFu;
    memset(m.i2c_eeprom, 0xFF, sizeof m.i2c_eeprom);   // virgin blob

    eeprom_provision(&m, 0);

    // Identity initialized from the configured fallback (not identity.imei14).
    assert(!memcmp(&m.i2c_eeprom[0x0C], "\x49\x01\x54\x20\x32\x37\x51", 7));
    // IMEI record agrees with the initialized identity.
    uint8_t key[4], irec[12], bcd[7];
    cobba_serial_bytes(key);
    assert(calcul_imei_record("49015420323751", 0x82, key, irec, bcd));
    assert(!memcmp(&m.i2c_eeprom[0x00], irec, 12));
    // 3210 carries ten 24-byte SIMlock pairs at 0x20..0x10F. The second
    // pair overlaps the generic 0x3E record checksum slot, so this descriptor
    // delegates integrity finalization to EepromFaid instead.
    uint8_t p1[12], p2[12];
    assert(calcul_encode(OPEN_P1, 0x82, CALCUL_MODE_SIMLOCK, key, p1));
    assert(calcul_encode(OPEN_P2, 0x82, CALCUL_MODE_SIMLOCK, key, p2));
    for (unsigned pair = 0; pair < 10; ++pair) {
        assert(!memcmp(&m.i2c_eeprom[0x20 + pair * 24], p1, 12));
        assert(!memcmp(&m.i2c_eeprom[0x2C + pair * 24], p2, 12));
    }
    // Security state programmed, seclevel erased to factory default.
    assert(m.i2c_eeprom[0x06EE] == 0xFF);
    assert(m.i2c_eeprom[0x06C8] != 0xFF || m.i2c_eeprom[0x06C9] != 0xFF);
    // Tune/security checksum covers the identity region state.
    unsigned s = 0;
    for (unsigned i = 0; i < faid.tunesec_sum_end; ++i) s += m.i2c_eeprom[i];
    s &= 0xFFFFu;
    assert(m.i2c_eeprom[0x011E] == (uint8_t)(s >> 8) &&
           m.i2c_eeprom[0x011F] == (uint8_t)(s & 0xFF));

    // Idempotent on template reload too.
    uint8_t snap[0x110];
    memcpy(snap, m.i2c_eeprom, sizeof snap);
    eeprom_provision(&m, 0);
    assert(!memcmp(snap, m.i2c_eeprom, sizeof snap));

    free(mem);
    printf("[siml] erased fallback init ok\n");
}

// Missing inputs: no partial sets. Each case starts from a known fill and
// asserts 0x00..0x40 is untouched.
static void test_missing_inputs(void) {
    static Mad2 m;
    static ModelProfile prof;
    memset(&m, 0, sizeof m);
    memset(&prof, 0, sizeof prof);
    static const uint8_t seed[4] = { 0xD7,0xBC,0xFC,0x5C };
    uint8_t* mem = test_flash(0x100000u, seed);

    prof.name = "neg-test";
    prof.mem.flash_base = 0;
    prof.mem.flash_size = 0x100000u;
    prof.i2c_eeprom_size = 8192;
    prof.eeprom_lowrec = &LOWREC_MASKED;
    prof.eeprom_faid = NULL;
    m.model = &prof;
    m.mem_mask = 0x00FFFFFFu;

    uint8_t fill[0x41], snap[0x41];
    for (unsigned i = 0; i < sizeof fill; ++i) fill[i] = (uint8_t)(0x5A + i);

    // (a) no mapped flash: family must not write.
    memcpy(prof.identity.msid, MSID_6110, 13);
    m.mem = NULL;
    memcpy(m.i2c_eeprom, fill, sizeof fill);
    test_bcd(&m.i2c_eeprom[0x0C], "49051810320711");
    memcpy(snap, m.i2c_eeprom, sizeof snap);
    eeprom_provision(&m, 0);
    assert(!memcmp(snap, m.i2c_eeprom, sizeof snap));

    // (b) unpinned MSID: nothing coherent to write.
    m.mem = mem;
    memset(prof.identity.msid, 0, 13);
    memcpy(m.i2c_eeprom, fill, sizeof fill);
    test_bcd(&m.i2c_eeprom[0x0C], "49051810320711");
    memcpy(snap, m.i2c_eeprom, sizeof snap);
    eeprom_provision(&m, 0);
    assert(!memcmp(snap, m.i2c_eeprom, sizeof snap));

    // (c) bad selector: rejected before any encode.
    memcpy(prof.identity.msid, MSID_6110, 13);
    prof.identity.msid[0] = 0x80;
    memcpy(m.i2c_eeprom, fill, sizeof fill);
    test_bcd(&m.i2c_eeprom[0x0C], "49051810320711");
    memcpy(snap, m.i2c_eeprom, sizeof snap);
    eeprom_provision(&m, 0);
    assert(!memcmp(snap, m.i2c_eeprom, sizeof snap));

    // (d) erased identity on a user file: genuine state, no invention.
    memcpy(prof.identity.msid, MSID_6110, 13);
    memcpy(m.i2c_eeprom, fill, sizeof fill);
    memset(&m.i2c_eeprom[0x0C], 0xFF, 8);
    memcpy(snap, m.i2c_eeprom, sizeof snap);
    eeprom_provision(&m, 1);
    assert(!memcmp(snap, m.i2c_eeprom, sizeof snap));

    free(mem);
    printf("[siml] missing inputs ok\n");
}

// NSB ordering (5190-shape): cksum2 covers the shipped set, so it must be
// finalized AFTER the family writes — assert it matches the final state.
static void test_nsb_ordering(void) {
    static Mad2 m;
    static ModelProfile prof;
    static EepromFaid faid;
    memset(&m, 0, sizeof m);
    memset(&prof, 0, sizeof prof);
    memset(&faid, 0, sizeof faid);
    static const uint8_t seed[4] = { 0x5D,0xFF,0x8F,0xDE };
    uint8_t* mem = test_flash(0x100000u, seed);

    prof.name = "5190-test";
    static const uint8_t msid[13] =
        { 0x82,0x22,0x30,0xD8,0x34,0x17,0xFB,0x39,0xA5,0x36,0xD4,0x13,0xDB };
    memcpy(prof.identity.msid, msid, 13);
    prof.identity.imei14 = "49015420519001";
    prof.mem.flash_base = 0;
    prof.mem.flash_size = 0x100000u;
    prof.i2c_eeprom_size = 4096;
    prof.eeprom_lowrec = &(const EepromLowRec){ .verbatim_simlock = 1, .simlock_pairs = 10 };
    faid.identity_off = 0x000C;
    faid.secstate_off = 0x04A8;
    faid.seclevel_off = 0x04CF;
    prof.eeprom_faid = &faid;
    prof.nsb_cksum_off = 0x1FE;
    prof.nsb_cksum_beg = 0x120;
    prof.nsb_cksum_len = 0xDE;
    prof.nsb_cksum_adj = 0x154;
    prof.nsb_cksum2_off = 0x11C;
    m.model = &prof;
    m.mem = mem;
    m.mem_mask = 0x00FFFFFFu;
    for (unsigned i = 0; i < 0x8000; ++i)
        m.i2c_eeprom[i] = (uint8_t)((i * 0x1Bu + 0x33u) & 0xFF);
    test_bcd(&m.i2c_eeprom[0x0C], "49054410901987");   // NSE-1 donor identity
    m.i2c_eeprom[0x13] = 0xFF;

    eeprom_provision(&m, 0);

    // cksum2 covers [0..0x11C) INCLUDING the rewritten low records: it must
    // match the final state (stale pre-family sums fail this).
    unsigned s = 0;
    for (unsigned i = 0; i < 0x11C; ++i) s += m.i2c_eeprom[i];
    s &= 0xFFFFu;
    assert(m.i2c_eeprom[0x11C] == 0 && m.i2c_eeprom[0x11D] == 0);
    assert(m.i2c_eeprom[0x11E] == (uint8_t)(s >> 8) &&
           m.i2c_eeprom[0x11F] == (uint8_t)(s & 0xFF));
    // And the low records were actually rewritten (donor seed differs).
    assert(memcmp(&m.i2c_eeprom[0x14], "\x51\x22\x7F\x22\x8C\x00\x91\x62\x5B\x1F\xAD\x2F", 12));

    free(mem);
    printf("[siml] NSB ordering ok\n");
}

// Persistence: a user file (from_file=1) with coherent state is a fixed point —
// valid identity preserved, security-level byte untouched, security state kept.
static void test_persistence(void) {
    static Mad2 m;
    static ModelProfile prof;
    static EepromFaid faid;
    memset(&m, 0, sizeof m);
    memset(&prof, 0, sizeof prof);
    memset(&faid, 0, sizeof faid);
    static const uint8_t seed[4] = { 0x23,0x86,0xFE,0xF6 };
    uint8_t* mem = test_flash(0x200000u, seed);

    prof.name = "3210-test";
    static const uint8_t msid[13] =
        { 0x82,0x88,0x8E,0x08,0x77,0x5E,0x30,0x34,0x0B,0x5B,0x24,0x9D,0xA7 };
    memcpy(prof.identity.msid, msid, 13);
    prof.identity.imei14 = "49015420321001";
    prof.mem.flash_base = 0;
    prof.mem.flash_size = 0x200000u;
    prof.i2c_eeprom_size = 16384;
    prof.eeprom_lowrec = &LOWREC_VERBATIM;
    faid.identity_off = 0x000C;
    faid.seccode_off = 0x0110;
    faid.secstate_off = 0x06C8;
    faid.tunesec_cksum_off = 0x011C;
    faid.tunesec_sum_end = 0x011E;
    faid.config_start = 0x0120;
    faid.config_cksum_off = 0x0244;
    faid.config_corr0 = 0x0154;
    faid.config_corr1 = 0x0155;
    faid.imei_prefix = "49015420323751";
    faid.security_code = "12345";
    faid.seclevel_off = 0x06EE;
    prof.eeprom_faid = &faid;
    m.model = &prof;
    m.mem = mem;
    m.mem_mask = 0x00FFFFFFu;
    memset(m.i2c_eeprom, 0xFF, sizeof m.i2c_eeprom);

    // First boot from template, then the user enables the security-code prompt.
    eeprom_provision(&m, 0);
    m.i2c_eeprom[0x06EE] = 0x00;

    // Reload from the saved file: everything below must be a fixed point.
    uint8_t snap[0x8000];
    memcpy(snap, m.i2c_eeprom, sizeof snap);
    eeprom_provision(&m, 1);
    assert(!memcmp(snap, m.i2c_eeprom, sizeof snap));
    // In particular the security-level byte is NOT reset behind the user.
    assert(m.i2c_eeprom[0x06EE] == 0x00);
    // And the initialized identity survives the reload.
    assert(!memcmp(&m.i2c_eeprom[0x0C], "\x49\x01\x54\x20\x32\x37\x51", 7));

    free(mem);
    printf("[siml] persistence ok\n");
}

// Deferral (init order): flash unmapped at load -> family pending, shipped
// records untouched; binding flash + preload completes the family (goldens).
static void test_deferred_family(void) {
    static Mad2 m;
    static ModelProfile prof;
    memset(&m, 0, sizeof m);
    memset(&prof, 0, sizeof prof);
    static const uint8_t seed[4] = { 0xD7,0xBC,0xFC,0x5C };
    uint8_t* mem = test_flash(0x100000u, seed);

    prof.name = "6110-test";
    memcpy(prof.identity.msid, MSID_6110, 13);
    prof.identity.imei14 = "49015420611001";
    prof.mem.flash_base = 0;
    prof.mem.flash_size = 0x100000u;
    prof.i2c_eeprom_size = 8192;
    prof.eeprom_lowrec = &LOWREC_MASKED;
    prof.eeprom_faid = NULL;
    m.model = &prof;
    m.mem = NULL;                    // init order: RAM binds after machine_init
    m.mem_mask = 0x00FFFFFFu;
    for (unsigned i = 0; i < 0x8000; ++i)
        m.i2c_eeprom[i] = (uint8_t)((i * 0x25u + 0x41u) & 0xFF);
    test_bcd(&m.i2c_eeprom[0x0C], "49051810320711");
    m.i2c_eeprom[0x13] = 0xFF;
    m.i2c_loaded = 1;                // as after i2c_load (blob in place)

    eeprom_provision(&m, 0);
    assert(m.i2c_family_pending == 1);
    assert(memcmp(&m.i2c_eeprom[0x14], GOLD_6110_FLID, 12));   // untouched

    m.mem = mem;                     // RAM binds; first bus access completes it
    ext_eeprom_preload(&m);
    assert(m.i2c_family_pending == 0);
    assert(!memcmp(&m.i2c_eeprom[0x14], GOLD_6110_FLID, 12));
    assert(!memcmp(&m.i2c_eeprom[0x00], GOLD_6110_IREC, 12));

    free(mem);
    printf("[siml] deferred family ok\n");
}

// Preserved 5110 legacy path: FAID-derive markers, record checksum,
// idempotence — without mapped flash (fallback key, as before).
static void test_legacy_5110(void) {
    static Mad2 m;
    static ModelProfile prof;
    static EepromFaid faid;
    memset(&m, 0, sizeof m);
    memset(&prof, 0, sizeof prof);
    memset(&faid, 0, sizeof faid);

    prof.name = "5110";
    memcpy(prof.identity.msid, MSID_5110, 13);
    prof.identity.imei14 = "49054410901987";
    prof.i2c_eeprom_size = 2048;
    prof.eeprom_lowrec = NULL;   // legacy record-derive path
    faid.seclevel_off = 0x02C7;
    prof.eeprom_faid = &faid;
    m.model = &prof;
    m.mem = NULL;                // 5110 flash-key read falls back to RE'd constant
    for (unsigned i = 0; i < 0x800; ++i)
        m.i2c_eeprom[i] = (uint8_t)((i * 0x25u + 0x41u) & 0xFF);   // synthetic donor

    eeprom_provision(&m, 0);

    // Derive markers + record checksum intact.
    assert(m.i2c_eeprom[0x334] == 0x01 && m.i2c_eeprom[0x335] == 0x01);
    unsigned s = 0;
    for (unsigned i = 0; i < 0x3E; ++i) s += m.i2c_eeprom[i];
    assert((((s >> 8) & 0xFF) == m.i2c_eeprom[0x3E]) &&
           ((s & 0xFF) == m.i2c_eeprom[0x3F]));

    uint8_t snap[0x800];
    memcpy(snap, m.i2c_eeprom, sizeof snap);
    eeprom_provision(&m, 0);
    assert(!memcmp(snap, m.i2c_eeprom, sizeof snap));

    printf("[siml] legacy 5110 ok\n");
}

static void test_5110_faid_key_constant_one(const char* name, unsigned off706,
                                           unsigned off704, unsigned off705,
                                           unsigned off707) {
    // The FAID key is a Nokia-wide constant (same 8 bytes, single occurrence,
    // in every image measured) — no flash search. Pin the contract
    // independently: derived[i] = identity[i] ^ serial[i] ^ KEY[i] must land
    // in rec706/rec704 (+ presence markers), with no mapped flash at all
    // (mem=NULL proves the constant path needs nothing from firmware).
    // Offsets are per-build: NSE-1 (5110) vs NSE-2 (5110i) record directories.
    static Mad2 m;
    static ModelProfile prof;
    static EepromFaid faid;
    static const uint8_t KEY[8] = { 0x5d,0x09,0x16,0x58,0x05,0x0c,0x1d,0x18 };
    static const uint8_t SERIAL[8] = { '9','0','1','9','8','7','1','\0' };
    memset(&m, 0, sizeof m);
    memset(&prof, 0, sizeof prof);
    memset(&faid, 0, sizeof faid);
    prof.name = name;
    memcpy(prof.identity.msid, MSID_5110, 13);
    prof.identity.imei14 = "49054410901987";
    prof.i2c_eeprom_size = 2048;
    prof.eeprom_lowrec = NULL;
    faid.seclevel_off = 0x02C7;
    prof.eeprom_faid = &faid;
    m.model = &prof;
    m.mem = NULL;
    for (unsigned i = 0; i < 0x800; ++i)
        m.i2c_eeprom[i] = (uint8_t)((i * 0x25u + 0x41u) & 0xFF);
    uint8_t ident[8];
    memcpy(ident, &m.i2c_eeprom[0x0C], sizeof ident);  // donor slot pre-provision
    eeprom_provision(&m, 0);
    for (unsigned i = 0; i < 8; ++i) {
        uint8_t want = (uint8_t)(ident[i] ^ SERIAL[i] ^ KEY[i]);
        assert(m.i2c_eeprom[off706 + i] == want);
        assert(m.i2c_eeprom[off704 + i] == want);
    }
    assert(m.i2c_eeprom[off705] == 0x01 && m.i2c_eeprom[off707] == 0x01);

    printf("[siml] 5110 FAID key constant ok (%s)\n", name);
}

static void test_5110_faid_key_constant(void) {
    test_5110_faid_key_constant_one("5110", 0x32C, 0x304, 0x334, 0x335);
    test_5110_faid_key_constant_one("5110i", 0x528, 0x500, 0x530, 0x531);
}

// NSE-2 low-record layout: FLID @0x18 (not 0x14), SIMlock p1/p2 @0x44/0x50
// verbatim (not masked @0x20/0x2C); pair-2 [0x28..0x3F]/@0x40 and the @0x3E
// area sum stay donor-pure (NSE-2 has no @0x3E check). The synthetic donor is
// the (i*0x25+0x41) formula, so "untouched" is exactly checkable.
static void test_5110i_lowrec_layout(void) {
    static Mad2 m;
    static ModelProfile prof;
    static EepromFaid faid;
    memset(&m, 0, sizeof m);
    memset(&prof, 0, sizeof prof);
    memset(&faid, 0, sizeof faid);
    prof.name = "5110i";
    memcpy(prof.identity.msid, MSID_5110, 13);
    prof.identity.imei14 = "49054410901987";
    prof.i2c_eeprom_size = 2048;
    prof.eeprom_lowrec = NULL;
    faid.identity_off = 0x000C;
    faid.secstate_off = 0x04A0;
    faid.seclevel_off = 0x04C7;
    prof.eeprom_faid = &faid;
    m.model = &prof;
    m.mem = NULL;
    for (unsigned i = 0; i < 0x800; ++i)
        m.i2c_eeprom[i] = (uint8_t)((i * 0x25u + 0x41u) & 0xFF);
    eeprom_provision(&m, 0);
    uint8_t donor[0x60];
    for (unsigned i = 0; i < sizeof donor; ++i)
        donor[i] = (uint8_t)((i * 0x25u + 0x41u) & 0xFF);
    // NSE-2 homes written: FLID @0x18 (tail overlaps 0x20..0x23), SIMlock @0x44/0x50,
    // plus the slot-1 wildcard mirror @0x5C (second {70 16} refetch source).
    assert(memcmp(&m.i2c_eeprom[0x18], &donor[0x18], 12));
    assert(!memcmp(&m.i2c_eeprom[0x20], &m.i2c_eeprom[0x18 + 8], 4));
    assert(memcmp(&m.i2c_eeprom[0x44], &donor[0x44], 24));
    assert(!memcmp(&m.i2c_eeprom[0x5C], &m.i2c_eeprom[0x44], 24));
    // Reseal coherence (exact recompute, no flakes): @0x3E over [0..0x3D],
    // pair-1 @0x24 over [0x18..0x23], pair-2 @0x40 over [0x28..0x3F].
    {
        unsigned s = 0;
        for (unsigned i = 0; i < 0x3E; ++i) s += m.i2c_eeprom[i];
        assert(m.i2c_eeprom[0x3E] == (uint8_t)(s >> 8) && m.i2c_eeprom[0x3F] == (uint8_t)(s & 0xFF));
        unsigned t;
        t = 0;
        for (unsigned i = 0x18; i < 0x24; ++i) t += m.i2c_eeprom[i];
        t = (~t) & 0xFFFFFFFFu;
        assert(m.i2c_eeprom[0x24] == (uint8_t)(t >> 24) && m.i2c_eeprom[0x25] == (uint8_t)((t >> 16) & 0xFF) &&
               m.i2c_eeprom[0x26] == (uint8_t)((t >> 8) & 0xFF) && m.i2c_eeprom[0x27] == (uint8_t)(t & 0xFF));
        t = 0;
        for (unsigned i = 0x28; i < 0x40; ++i) t += m.i2c_eeprom[i];
        t = (~t) & 0xFFFFFFFFu;
        assert(m.i2c_eeprom[0x40] == (uint8_t)(t >> 24) && m.i2c_eeprom[0x41] == (uint8_t)((t >> 16) & 0xFF) &&
               m.i2c_eeprom[0x42] == (uint8_t)((t >> 8) & 0xFF) && m.i2c_eeprom[0x43] == (uint8_t)(t & 0xFF));
    }
    // 070A reseal + seclevel erase from the shared descriptor path.
    assert(m.i2c_eeprom[0x4C7] == 0xFF);

    printf("[siml] 5110i lowrec layout ok\n");
}

static void test_msid_mint_silicon(void) {
    // The live {74 34} reply is minted per session from the downloaded seed:
    // 6110 cosim (seed D7BCFC5C) and 5110 cosim (seed 054B7D89) both decode to
    // COBBA 00160010 / hash A8A9AA60. The C mint must reproduce both silicon
    // bodies byte-for-byte.
    static const uint8_t COBBA[4] = { 0x00,0x16,0x00,0x10 };
    static const uint8_t HASH[4] = { 0xA8,0xA9,0xAA,0x60 };
    static const uint8_t SEED6110[4] = { 0xD7,0xBC,0xFC,0x5C };
    static const uint8_t WANT6110[13] =
        { 0x82,0x23,0xDC,0x44,0xDC,0x99,0x5F,0x1D,0xD0,0x71,0xA0,0xD6,0x0E };
    static const uint8_t SEED5110[4] = { 0x05,0x4B,0x7D,0x89 };
    static const uint8_t WANT5110[13] =
        { 0x82,0x64,0xB0,0x00,0xEB,0x8F,0x45,0x7E,0x16,0x8B,0xD2,0xD3,0x2A };
    uint8_t out[13];
    assert(calcul_mint_msid(0x82, SEED6110, COBBA, HASH, out));
    assert(!memcmp(out, WANT6110, sizeof out));
    assert(calcul_mint_msid(0x82, SEED5110, COBBA, HASH, out));
    assert(!memcmp(out, WANT5110, sizeof out));
    assert(!calcul_mint_msid(0x82, SEED6110, COBBA, HASH, NULL));
    assert(!calcul_mint_msid(0x80, SEED6110, COBBA, HASH, out));

    printf("[siml] MSID mint matches silicon\n");
}

int main(void) {
    unsetenv("EE5110_RAW");     // hermetic: provisioning must actually run
    unsetenv("DSP54_COBBA_REG5");
    unsetenv("DSP54_COBBA_REG6");
    test_cobba_defaults();
    test_5110_msid_coincidence();
    test_6110_golden();
    test_verbatim_framing();
    test_erased_fallback_init();
    test_missing_inputs();
    test_nsb_ordering();
    test_persistence();
    test_deferred_family();
    test_legacy_5110();
    test_5110_faid_key_constant();
    test_5110i_lowrec_layout();
    test_msid_mint_silicon();
    printf("[siml] all cases pass\n");
    return 0;
}
