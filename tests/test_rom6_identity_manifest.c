// ROM6 identity manifest cache contract (edge + service closure: the manifest
// file layer plus the pure service's cached-key first-try — no machine/DSP).
//
// Covered: hash determinism/sensitivity over the block bytes as found, MISS ->
// store -> HIT roundtrip through real files, HIT skips the search (tested==1,
// no scan), corrupt-entry falls back to the full search, stale-entry falls
// through to the search, and out-of-range cached keys are skipped silently.
//
// KAT vectors are copied from tests/test_rom6_identity.c: the Factory Reset
// 3310 NR1 v5.79 record block (file 0x1D0026), TRUE COBBA 00e544e7.
//
// The manifest dir lives under repo tmp/ (gitignored, roomy — never /tmp:
// host EIO). Entry files are removed at the end; reruns are idempotent.

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "rom6_identity_manifest.h"
#include "services/rom6_identity.h"
#include "services/dct3_calcul.h"

#define MDIR "tmp/rom6id-manifest-test"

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
static const uint8_t MSID_3310[13] =
    { 0x83,0xFE,0x93,0xA2,0x8E,0x7F,0x04,0x0B,0xE2,0x4A,0x9B,0xD4,0xA5 };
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
    memset(s, 0, sizeof *s);
    c->emit = sink_emit;
    c->emit_ctx = s;
}

// Scratch image big enough for a block at 0x26 plus bounds checks.
#define IMG_LEN 0x100u
#define BLK_OFF 0x26u

static void fill_target_image(uint8_t img[IMG_LEN]) {
    memset(img, 0xFF, sizeof(uint8_t) * IMG_LEN);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_IMEI, TGT_IMEI, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_BCD, TGT_BCD, 7);
    img[BLK_OFF + ROM6_ID_OFF_BCD + 7] = 0xFF;
    memcpy(img + BLK_OFF + ROM6_ID_OFF_FAID, TGT_FAID, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_LOCK1, TGT_LOCK1, 12);
    memcpy(img + BLK_OFF + ROM6_ID_OFF_LOCK2, TGT_LOCK2, 12);
}

static void test_hash(void) {
    uint8_t img[IMG_LEN], img2[IMG_LEN];
    uint64_t h1, h2, h3;
    fill_target_image(img);
    memcpy(img2, img, sizeof img);
    h1 = rom6_manifest_hash(img + BLK_OFF, ROM6_ID_BLOCK_LEN);
    h2 = rom6_manifest_hash(img + BLK_OFF, ROM6_ID_BLOCK_LEN);
    assert(h1 == h2);   // deterministic
    img2[BLK_OFF + ROM6_ID_OFF_FAID] ^= 0x01;   // one flipped byte ...
    h3 = rom6_manifest_hash(img2 + BLK_OFF, ROM6_ID_BLOCK_LEN);
    assert(h3 != h1);   // ... is a different cache key
    printf("[rom6mani] hash deterministic over block bytes, 1-bit sensitive\n");
}

static void test_miss_store_hit(void) {
    uint8_t img[IMG_LEN];
    uint64_t key;
    uint8_t algo = 0, cobba[4] = { 0, 0, 0, 0 };
    char path[256];
    fill_target_image(img);
    key = rom6_manifest_hash(img + BLK_OFF, ROM6_ID_BLOCK_LEN);
    snprintf(path, sizeof path, "%s/%016llx", MDIR, (unsigned long long)key);
    unlink(path);   // deterministic start: force the MISS
    assert(!rom6_manifest_lookup(MDIR, key, &algo, cobba));
    rom6_manifest_store(MDIR, key, 0x83, TGT_COBBA);
    assert(rom6_manifest_lookup(MDIR, key, &algo, cobba));
    assert(algo == 0x83 && !memcmp(cobba, TGT_COBBA, 4));
    // A lookup under another hash still misses (entries don't alias).
    assert(!rom6_manifest_lookup(MDIR, key ^ 0x1u, &algo, cobba));
    unlink(path);
    printf("[rom6mani] MISS -> store -> HIT roundtrips (algo+cobba exact)\n");
}

static void test_hit_skips_search(void) {
    uint8_t img[IMG_LEN];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Sink s;
    uint64_t key;
    uint8_t algo = 0, cobba[4];
    char path[256];
    fill_target_image(img);
    key = rom6_manifest_hash(img + BLK_OFF, ROM6_ID_BLOCK_LEN);
    // Full edge sequence through real files: store, then look up.
    rom6_manifest_store(MDIR, key, 0x83, TGT_COBBA);
    assert(rom6_manifest_lookup(MDIR, key, &algo, cobba));
    mkcfg(&cfg, &s);
    cfg.key_lo = 0x00E54400u;   // bound the search for test speed
    cfg.key_hi = 0x00E544FFu;
    cfg.have_cached_key = 1;    // ... as the edge would on a HIT
    cfg.cached_algo = algo;
    memcpy(cfg.cached_cobba, cobba, 4);
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_CONSISTENT);
    assert(rep.code == ROM6_ID_CONSISTENT && rep.provision);
    assert(!memcmp(rep.cobba, TGT_COBBA, 4));
    assert(rep.tested == 1);   // one verify, no scan
    assert(strstr(s.buf, "[identity] CONSISTENT (manifest): COBBA 00E544E7"));
    assert(!strstr(s.buf, "decoding COBBA from records"));   // no search ran
    snprintf(path, sizeof path, "%s/%016llx", MDIR, (unsigned long long)key);
    unlink(path);
    printf("[rom6mani] HIT skips search (tested==1, manifest verdict)\n");
}

static void test_corrupt_falls_back(void) {
    uint8_t img[IMG_LEN];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Sink s;
    uint64_t key;
    uint8_t algo = 0, cobba[4];
    char path[256];
    FILE* f;
    fill_target_image(img);
    key = rom6_manifest_hash(img + BLK_OFF, ROM6_ID_BLOCK_LEN);
    snprintf(path, sizeof path, "%s/%016llx", MDIR, (unsigned long long)key);
    rom6_manifest_store(MDIR, key, 0x83, TGT_COBBA);
    f = fopen(path, "wb");   // clobber the entry with non-manifest bytes
    assert(f != NULL);
    fputs("not-a-manifest-entry\n", f);
    fclose(f);
    assert(!rom6_manifest_lookup(MDIR, key, &algo, cobba));   // corrupt: MISS
    mkcfg(&cfg, &s);   // ... so the edge supplies no candidate ...
    cfg.key_lo = 0x00E54400u;
    cfg.key_hi = 0x00E544FFu;
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_CONSISTENT);
    assert(rep.tested == 0xE8u);   // ... and the full bounded search ran
    assert(!memcmp(rep.cobba, TGT_COBBA, 4));
    unlink(path);
    printf("[rom6mani] corrupt entry falls back to full search\n");
}

static void test_stale_falls_through(void) {
    uint8_t img[IMG_LEN];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Sink s;
    static const uint8_t wrong[4] = { 0x00,0xE5,0x44,0x00 };   // in range, wrong
    fill_target_image(img);
    mkcfg(&cfg, &s);
    cfg.key_lo = 0x00E54400u;
    cfg.key_hi = 0x00E544FFu;
    cfg.have_cached_key = 1;
    cfg.cached_algo = 0x83;
    memcpy(cfg.cached_cobba, wrong, 4);
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_CONSISTENT);
    assert(!memcmp(rep.cobba, TGT_COBBA, 4));   // search recovered the truth
    assert(rep.tested == 0xE8u);
    assert(strstr(s.buf, "[identity] manifest entry stale, running full search\n"));
    printf("[rom6mani] stale entry falls through to full search\n");
}

static void test_out_of_range_skipped(void) {
    uint8_t img[IMG_LEN];
    Rom6IdentityConfig cfg;
    Rom6IdentityReport rep;
    Sink s;
    fill_target_image(img);
    mkcfg(&cfg, &s);
    cfg.key_lo = 0x00E54400u;   // narrowed A/B range: DFLT is outside it
    cfg.key_hi = 0x00E544FFu;
    cfg.have_cached_key = 1;
    cfg.cached_algo = 0x83;
    memcpy(cfg.cached_cobba, DFLT_KEY, 4);
    assert(rom6_identity_preboot(img, sizeof img, BLK_OFF, MSID_3310,
                                 "49015420331001", &cfg, &rep) == ROM6_ID_CONSISTENT);
    assert(rep.tested == 0xE8u);   // plain bounded search, as without a cache
    assert(!strstr(s.buf, "manifest"));   // skipped silently
    printf("[rom6mani] out-of-range cached key skipped silently\n");
}

int main(void) {
    test_hash();
    test_miss_store_hit();
    test_hit_skips_search();
    test_corrupt_falls_back();
    test_stale_falls_through();
    test_out_of_range_skipped();
    printf("[rom6mani] all cases pass\n");
    return 0;
}
