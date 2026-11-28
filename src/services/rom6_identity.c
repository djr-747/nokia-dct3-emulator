// rom6_identity — see rom6_identity.h. Check shapes (IMEI template, FAID structure,
// unlocked pair) mirror the offline decoder's stop criteria; every decode/encode goes
// through services/dct3_calcul.*. Pure compute: knobs in, verdict out, status lines
// to the caller sink — no policy calls of its own.

#include "services/rom6_identity.h"
#include "services/cobba_serial.h"
#include "services/dct3_calcul.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#else
#include <time.h>
#endif

// Wall-clock diagnostics use the browser monotonic clock in wasm and the native
// monotonic clock elsewhere. This value is only used for progress/rate reporting.
static double monotonic_seconds(void) {
#ifdef __EMSCRIPTEN__
    return emscripten_get_now() / 1000.0;
#else
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return (double)now.tv_sec + (double)now.tv_nsec / 1e9;
#endif
}

const uint8_t ROM6_ID_LOCK1_DEF[12] =
    { 0x00,0x10,0x10,0x00,0x00,0x00,0x00,0x10,0x00,0x79,0x54,0xC2 };
const uint8_t ROM6_ID_LOCK2_DEF[12] =
    { 0x00,0x00,0x00,0x00,0x29,0x00,0x00,0x00,0x08,0x00,0x54,0xC2 };

// The "Cobba signature": RE'd out of Rolis Flasher 4.79 (validator VA 0x0047DBB4;
// failure prints "Bad Cobba signature"). A fixed 3-byte constant selected by the
// algorithm byte, compared literally — NOT a hash. See tools/dct3_identity.py.
static const uint8_t* cobba_sig(uint8_t algo) {
    static const uint8_t s81[3] = { 0xA5, 0xA6, 0xA7 };
    static const uint8_t s82[3] = { 0xA8, 0xA9, 0xAA };
    static const uint8_t s83[3] = { 0xAC, 0xAD, 0xAB };
    return algo == 0x81 ? s81 : algo == 0x82 ? s82 : algo == 0x83 ? s83 : NULL;
}
static int valid_algo(uint8_t algo) {
    return algo == 0x81 || algo == 0x82 || algo == 0x83;
}

// One formatted status line to the edge sink (a no-op when silent). The longest
// line is ~150 bytes; 256 leaves headroom.
static void say(const Rom6IdentityConfig* cfg, const char* fmt, ...) {
    if (!cfg || !cfg->emit) return;
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    cfg->emit(cfg->emit_ctx, buf);
}

// Loose screen (cheap, runs per key): the 79 29 header + zero tail. Strict adds the
// block's own BCD + the byte-9 terminator (00 on real handsets, FF on fresh bakes).
static int imei_loose(const uint8_t di[12]) {
    return di[0] == 0x79 && di[1] == 0x29 && di[10] == 0 && di[11] == 0;
}

static int imei_strict(const uint8_t di[12], const uint8_t bcd[7]) {
    return imei_loose(di) && !memcmp(di + 2, bcd, 7) && (di[9] == 0x00 || di[9] == 0xFF);
}

// ppm_crc structure: zero tail + complemented CRC copy. CRC-value-independent, so it
// holds for any image.
static int faid_structured(const uint8_t df[12]) {
    if (df[8] || df[9] || df[10] || df[11]) return 0;
    for (int i = 0; i < 4; ++i)
        if (df[4 + i] != (uint8_t)(df[i] ^ 0xFF)) return 0;
    return 1;
}

// Active-block frame: f0 f0 ff f8 00 01 "EEPROM" (+6), payload at frame+0x26.
// Blank/inactive frames read f0 f0 ff fe + FF (no magic) and never match.
#define ROM6_ID_FRAME_LEN 0x26u
static const uint8_t rom6_frame_prefix[6] = { 0xF0, 0xF0, 0xFF, 0xF8, 0x00, 0x01 };
static const uint8_t rom6_frame_magic[6] = { 'E', 'E', 'P', 'R', 'O', 'M' };

// The Sharp 2100 profile is the only ROM6 in this tree with a 64 KiB
// in-flash EEPROM window at image offset 0x1F0000 (runtime 0x3F0000).
// Its persistent search seed is store-A field 0x0503, logical 0x04A2.
// Keep this profile-specific repair here, at the loaded-image edge, rather
// than modifying a physical EEPROM offset or changing other ROM6 models.
#define ROM6_ID_2100_EEPROM_OFF  0x1F0000u
#define ROM6_ID_2100_EEPROM_LEN  0x010000u
#define ROM6_ID_2100_ARFCN_OFF   0x04A2u
#define ROM6_ID_2100_STOREA_MAX  0x10000u
static uint16_t identity_rd_be16(const uint8_t* p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static void identity_wr_be16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

static uint8_t identity_journal_check8(uint16_t logical,
                                       const uint8_t* data, size_t len) {
    uint32_t sum = (logical >> 8) + (logical & 0xFFu);
    for (size_t i = 0; i < len; ++i) sum += data[i];
    return (uint8_t)sum;
}

// Invalidate only the stale 2100 last-ARFCN seed, via store-A's append-only
// short journal format. No flat-image or physical-offset poke: the firmware
// resolves logical data as flat bytes plus ordered journal entries.
static int rom6_identity_2100_invalidate_arfcn(uint8_t* image, size_t image_len,
                                               size_t eeprom_off,
                                               size_t eeprom_len,
                                               uint32_t payload_off) {
    const uint8_t virgin[2] = { 0xFF, 0xFF };
    size_t eeprom_end, frame_off, frame_end, flat_off, flat_len, journal_off;
    size_t p;
    uint16_t current;
    if (!image || eeprom_off != ROM6_ID_2100_EEPROM_OFF ||
        eeprom_len != ROM6_ID_2100_EEPROM_LEN ||
        eeprom_off > image_len || eeprom_len > image_len - eeprom_off ||
        payload_off < ROM6_ID_FRAME_LEN || payload_off > image_len)
        return 0;
    eeprom_end = eeprom_off + eeprom_len;
    frame_off = payload_off - ROM6_ID_FRAME_LEN;
    if (frame_off < eeprom_off || frame_off + ROM6_ID_FRAME_LEN > eeprom_end ||
        memcmp(image + frame_off, rom6_frame_prefix, sizeof rom6_frame_prefix) ||
        memcmp(image + frame_off + 6, rom6_frame_magic, sizeof rom6_frame_magic) ||
        identity_rd_be16(image + frame_off + 4) != 1)
        return 0;
    flat_len = identity_rd_be16(image + frame_off + 0x22);
    flat_off = frame_off + ROM6_ID_FRAME_LEN;
    frame_end = frame_off + ROM6_ID_2100_STOREA_MAX;
    if (frame_end > eeprom_end) frame_end = eeprom_end;
    if (!flat_len || flat_len > ROM6_ID_2100_STOREA_MAX - ROM6_ID_FRAME_LEN ||
        flat_off + flat_len > frame_end ||
        ROM6_ID_2100_ARFCN_OFF + sizeof virgin > flat_len)
        return 0;

    // Replay just the addressed field while validating every frame boundary.
    // Existing check8 errors elsewhere do not affect the firmware's replay;
    // malformed/truncated framing fails closed rather than appending over it.
    current = identity_rd_be16(image + flat_off + ROM6_ID_2100_ARFCN_OFF);
    journal_off = flat_off + flat_len;
    p = journal_off;
    while (p < frame_end && image[p] != 0xFF) {
        size_t hdr, len;
        uint16_t logical;
        uint8_t check8;
        if (image[p] == 0) {
            if (p + 6 > frame_end) return 0;
            hdr = 6;
            len = identity_rd_be16(image + p + 2);
            logical = identity_rd_be16(image + p + 4);
        } else {
            hdr = 4;
            len = image[p] >> 2;
            if (p + hdr > frame_end) return 0;
            logical = identity_rd_be16(image + p + 2);
        }
        if (!len || p + hdr + len > frame_end) return 0;
        check8 = identity_journal_check8(logical, image + p + hdr, len);
        // Firmware rejects a journal record whose checksum does not match its
        // logical address and payload. Ignore its contents, but keep walking
        // by its validated length so a corrupt FFFF cannot mask the flat seed.
        if (image[p + 1] == check8 &&
            logical == ROM6_ID_2100_ARFCN_OFF && len == sizeof virgin)
            current = identity_rd_be16(image + p + hdr);
        p += hdr + len;
        if (p & 1u) ++p;
    }
    if (current == 0xFFFFu) return 2; // already logically virgin
    if (p + 6 > frame_end) return 0;
    for (size_t i = 0; i < 6; ++i)
        if (image[p + i] != 0xFF) return 0; // journal must be erased NOR
    image[p + 0] = (uint8_t)(sizeof virgin << 2);
    image[p + 1] = identity_journal_check8(ROM6_ID_2100_ARFCN_OFF,
                                           virgin, sizeof virgin);
    identity_wr_be16(image + p + 2, ROM6_ID_2100_ARFCN_OFF);
    memcpy(image + p + 4, virgin, sizeof virgin);
    // p is 2-byte aligned and the 6-byte frame needs no pad byte.
    return 1;
}

int rom6_identity_locate(const uint8_t* part, size_t part_len,
                         uint32_t* payload_off) {
    size_t i;
    if (!part || !payload_off || part_len < ROM6_ID_FRAME_LEN + ROM6_ID_BLOCK_LEN)
        return 0;
    for (i = 0; i + ROM6_ID_FRAME_LEN + ROM6_ID_BLOCK_LEN <= part_len; ++i) {
        if (!memcmp(part + i, rom6_frame_prefix, sizeof rom6_frame_prefix) &&
            !memcmp(part + i + 6, rom6_frame_magic, sizeof rom6_frame_magic)) {
            *payload_off = (uint32_t)(i + ROM6_ID_FRAME_LEN);
            return 1;
        }
    }
    return 0;
}

// Security-code slot: store-A logical 0x110 (3 BCD bytes), checksum BE32 at
// 0x11C over [0..0x11B]. Verified across 14 populated ROM6 images (all read
// "12345" with a matching checksum; virgin payloads read FF and fail here).
#define ROM6_ID_SECCODE_OFF 0x110u
#define ROM6_ID_SECCKSUM_OFF 0x11Cu
#define ROM6_ID_SECCOVER_LEN 0x11Cu

int rom6_identity_seccode(const uint8_t* image, size_t image_len,
                          uint32_t payload_off, char code5[6], int* cksum_ok) {
    const uint8_t* p;
    uint8_t nib[5];
    uint32_t sum = 0, stored;
    int i;
    if (!image || !code5 ||
        (uint64_t)payload_off + ROM6_ID_SECCKSUM_OFF + 4 > image_len)
        return 0;
    p = image + payload_off + ROM6_ID_SECCODE_OFF;
    nib[0] = p[0] >> 4; nib[1] = p[0] & 0x0F;
    nib[2] = p[1] >> 4; nib[3] = p[1] & 0x0F;
    nib[4] = p[2] >> 4;
    for (i = 0; i < 5; ++i) {
        if (nib[i] > 9) return 0;
        code5[i] = (char)('0' + nib[i]);
    }
    code5[5] = '\0';
    p = image + payload_off;
    for (i = 0; i < (int)ROM6_ID_SECCOVER_LEN; ++i) sum += p[i];
    stored = ((uint32_t)p[ROM6_ID_SECCKSUM_OFF] << 24) |
             ((uint32_t)p[ROM6_ID_SECCKSUM_OFF + 1] << 16) |
             ((uint32_t)p[ROM6_ID_SECCKSUM_OFF + 2] << 8) |
             (uint32_t)p[ROM6_ID_SECCKSUM_OFF + 3];
    if (cksum_ok) *cksum_ok = ((sum & 0xFFFFu) == stored);
    return 1;
}

#define ROM6_ID_SECENC_OFF 0x66Cu

int rom6_identity_seccode_enc(const uint8_t* image, size_t image_len,
                              uint32_t payload_off, uint8_t enc8[8]) {
    if (!image || !enc8 ||
        (uint64_t)payload_off + ROM6_ID_SECENC_OFF + 8 > image_len)
        return 0;
    memcpy(enc8, image + payload_off + ROM6_ID_SECENC_OFF, 8);
    return 1;
}

int rom6_identity_verify(const Rom6IdentityBlock* blk, uint8_t algo,
                         const uint8_t cobba[4], Rom6VerifyOut* out) {
    Rom6VerifyOut v;
    if (!blk || !cobba || !out || !valid_algo(algo)) return 0;
    if (!calcul_decode(blk->imei, algo, CALCUL_MODE_IMEI, cobba, v.imei_plain)) return 0;
    if (!calcul_decode(blk->faid, algo, CALCUL_MODE_FLASH, cobba, v.faid_plain)) return 0;
    if (!calcul_decode(blk->lock1, algo, CALCUL_MODE_SIMLOCK, cobba, v.lock1_plain)) return 0;
    if (!calcul_decode(blk->lock2, algo, CALCUL_MODE_SIMLOCK, cobba, v.lock2_plain)) return 0;
    v.strict = imei_strict(v.imei_plain, blk->bcd);
    v.faid_ok = faid_structured(v.faid_plain);
    v.lock_ok = !memcmp(v.lock1_plain, ROM6_ID_LOCK1_DEF, 12) &&
                !memcmp(v.lock2_plain, ROM6_ID_LOCK2_DEF, 12);
    *out = v;
    return 1;
}

int rom6_identity_search(const Rom6IdentityBlock* blk, uint8_t algo,
                         uint32_t lo, uint32_t hi, uint32_t* found,
                         uint64_t* tested,
                         Rom6IdentityEmit emit, void* emit_ctx) {
    if (!blk || !found || lo > hi || !valid_algo(algo)) return 0;
    uint64_t n = 0;
    double t0 = 0;
    if (emit) t0 = monotonic_seconds();
    for (uint64_t k = lo; k <= hi; ++k) {
        uint8_t cobba[4] = { (uint8_t)(k >> 24), (uint8_t)(k >> 16),
                             (uint8_t)(k >> 8), (uint8_t)k };
        uint8_t di[12];
        calcul_decode(blk->imei, algo, CALCUL_MODE_IMEI, cobba, di);
        ++n;
        if (!imei_loose(di)) {
            // Progress to the sink (provenance stays clean); a full 2^24 miss takes
            // tens of seconds and must not look hung.
            if (emit && (n & 0xFFFFF) == 0) {
                char buf[128];
                double el = monotonic_seconds() - t0;
                if (el > 0) {
                    snprintf(buf, sizeof buf, "\r[identity] %llu/%llu keys  %.0f keys/s",
                            (unsigned long long)n,
                            (unsigned long long)(hi - lo + 1), n / el);
                    emit(emit_ctx, buf);
                }
            }
            continue;
        }
        uint8_t df[12];
        calcul_decode(blk->faid, algo, CALCUL_MODE_FLASH, cobba, df);
        if (imei_strict(di, blk->bcd) && faid_structured(df)) {
            if (emit) emit(emit_ctx, "\n");
            *found = (uint32_t)k;
            if (tested) *tested = n;
            return 1;
        }
    }
    if (emit) emit(emit_ctx, "\n");
    if (tested) *tested = n;
    return 0;
}

int rom6_identity_mint_msid(uint8_t algo, const uint8_t faid_plain[12],
                            const uint8_t cobba[4], uint8_t msid[13],
                            uint8_t crc[4]) {
    const uint8_t* sig;
    uint8_t c[4], tail[4], zero[12] = { 0 }, mask_probe[12];
    if (!faid_plain || !cobba || !msid || !(sig = cobba_sig(algo))) return 0;
    // The 4-byte mask ppm_crc() XORs the flash CRC with — probed FROM the algo
    // (ppm_crc of a zero buffer exposes it) rather than re-typed from source.
    memcpy(mask_probe, zero, 12);
    calcul_ppm_crc(mask_probe);
    for (int i = 0; i < 4; ++i) c[i] = (uint8_t)(faid_plain[i] ^ mask_probe[i]);
    // Byte 11 is genuinely unrecoverable: no record carries the hash field, and
    // Rolis's validator only compares bytes 8..10. Any value provisions the DSP
    // identically; 0x00 is disclosed, not measured.
    memcpy(tail, sig, 3);
    tail[3] = 0x00;
    if (!calcul_mint_msid(algo, c, cobba, tail, msid)) return 0;
    {   // Guard the invariant rather than trusting it.
        uint8_t back[4];
        if (!calcul_decode_msid(msid, NULL, back, NULL) || memcmp(back, cobba, 4))
            return 0;
    }
    if (crc) memcpy(crc, c, 4);
    return 1;
}

void rom6_cobba_regs(const uint8_t cobba[4], uint16_t* reg5, uint16_t* reg6) {
    uint16_t w0 = (uint16_t)(((uint16_t)cobba[0] << 8) | cobba[1]);
    uint16_t w1 = (uint16_t)(((uint16_t)cobba[2] << 8) | cobba[3]);
    // w0 = reg5>>4, w1 = ((reg5&0xF)<<12)|(reg6&0xFFF) — invert both.
    uint16_t r5 = (uint16_t)(((w0 << 4) | (w1 >> 12)) & 0x0FFFu);
    uint16_t r6 = (uint16_t)(w1 & 0x0FFFu);
    if (reg5) *reg5 = r5;
    if (reg6) *reg6 = r6;
}

// A usable BCD slot: 7 digit nibbles + the 0xFF terminator, and not an erased state.
static int valid_bcd(const uint8_t* blk_base, uint8_t bcd[7]) {
    int nonzero = 0, nonff = 0;
    for (int i = 0; i < 7; ++i) {
        uint8_t b = blk_base[ROM6_ID_OFF_BCD + i];
        if (b != 0x00) nonzero = 1;
        if (b != 0xFF) nonff = 1;
        if ((b >> 4) > 9 || (b & 0x0F) > 9) return 0;
        if (bcd) bcd[i] = b;
    }
    if (blk_base[ROM6_ID_OFF_BCD + 7] != 0xFF) return 0;
    return nonzero && nonff;
}

// Erased record area (virgin flash reads FF, a wiped image 00): nothing to decode,
// so the search is skipped and the block goes straight to the bake branch.
static int records_erased(const Rom6IdentityBlock* blk) {
    const uint8_t* recs[4];
    recs[0] = blk->imei; recs[1] = blk->faid; recs[2] = blk->lock1; recs[3] = blk->lock2;
    int all00 = 1, allff = 1;
    for (int r = 0; r < 4; ++r)
        for (int i = 0; i < 12; ++i) {
            if (recs[r][i] != 0x00) all00 = 0;
            if (recs[r][i] != 0xFF) allff = 0;
        }
    return all00 || allff;
}

static int valid_imei14(const char* s) {
    if (!s) return 0;
    for (int i = 0; i < 14; ++i)
        if (s[i] < '0' || s[i] > '9') return 0;
    return s[14] == '\0';
}

// Decide the DSP regs for the winning key. An explicit user pin always wins; a pin
// that resolves to a DIFFERENT serial is the user's verdict override, so it reports
// loudly and keeps the pin. Otherwise the regs go in the report and the edge
// publishes them (the bridge honors them at lazy-init, which also pins the regs
// against the carrier measurement join).
static void provision_regs(const Rom6IdentityConfig* cfg, const uint8_t cobba[4],
                           Rom6IdentityReport* r) {
    if (cfg->have_user_regs) {
        if (memcmp(cfg->dsp_key, cobba, 4))
            say(cfg, "[identity] WARN keeping user DSP54_COBBA_REG pin "
                    "(%02X%02X%02X%02X), image wants %02X%02X%02X%02X — "
                    "the DSP will disagree with the records\n",
                    cfg->dsp_key[0], cfg->dsp_key[1], cfg->dsp_key[2], cfg->dsp_key[3],
                    cobba[0], cobba[1], cobba[2], cobba[3]);
        else
            say(cfg, "[identity] DSP regs already pinned to %02X%02X%02X%02X\n",
                    cobba[0], cobba[1], cobba[2], cobba[3]);
        return;
    }
    rom6_cobba_regs(cobba, &r->reg5, &r->reg6);
    r->provision = 1;
}

static void report_msid(const Rom6IdentityConfig* cfg, const char* why, uint8_t algo,
                        const Rom6VerifyOut* v, const uint8_t cobba[4],
                        Rom6IdentityReport* r) {
    uint8_t msid[13], crc[4];
    memcpy(r->cobba, cobba, 4);
    r->algo = algo;
    if (!rom6_identity_mint_msid(algo, v->faid_plain, cobba, msid, crc)) {
        r->have_msid = 0;
        say(cfg, "[identity] %s: COBBA %02X%02X%02X%02X (MSID mint failed)\n",
                why, cobba[0], cobba[1], cobba[2], cobba[3]);
        return;
    }
    memcpy(r->msid, msid, 13);
    memcpy(r->crc, crc, 4);
    r->have_msid = 1;
    say(cfg, "[identity] %s: COBBA %02X%02X%02X%02X  MSID ", why,
            cobba[0], cobba[1], cobba[2], cobba[3]);
    for (int i = 0; i < 13; ++i) say(cfg, "%02X", msid[i]);
    say(cfg, "  (crc %02X%02X%02X%02X, free byte 00)\n",
            crc[0], crc[1], crc[2], crc[3]);
}

// Bake a coherent record set bound to `key` into the block (the faid_provision_5110 /
// simlock_provision_family shape: IMEI record from the digits, FLASH-ID from the CRC
// through ppm_crc, the unlocked SIMlock pair, all mode-encoded under one key). Every
// encode is validated BEFORE anything is written: a failure leaves the image
// untouched (no partial sets).
static int bake_records(uint8_t* blk_base, uint8_t algo, const uint8_t key[4],
                        const char* digits14, const uint8_t seed_crc[4]) {
    uint8_t irec[12], bcd[7], plain[12], flid[12], p1[12], p2[12];
    if (!calcul_imei_record(digits14, algo, key, irec, bcd)) return 0;
    {   // FLASH-ID plaintext: the CRC put through ppm_crc (un-mask, complement, zero).
        const uint8_t* sig = cobba_sig(algo);
        uint8_t tail[4];
        if (!sig) return 0;
        memcpy(tail, sig, 3);
        tail[3] = 0x00;
        memcpy(plain, seed_crc, 4);
        memcpy(plain + 4, key, 4);
        memcpy(plain + 8, tail, 4);
        calcul_ppm_crc(plain);
    }
    if (!calcul_encode(plain, algo, CALCUL_MODE_FLASH, key, flid)) return 0;
    if (!calcul_encode(ROM6_ID_LOCK1_DEF, algo, CALCUL_MODE_SIMLOCK, key, p1)) return 0;
    if (!calcul_encode(ROM6_ID_LOCK2_DEF, algo, CALCUL_MODE_SIMLOCK, key, p2)) return 0;
    memcpy(blk_base + ROM6_ID_OFF_IMEI, irec, 12);
    memcpy(blk_base + ROM6_ID_OFF_BCD, bcd, 7);
    blk_base[ROM6_ID_OFF_BCD + 7] = 0xFF;
    memcpy(blk_base + ROM6_ID_OFF_FAID, flid, 12);
    memcpy(blk_base + ROM6_ID_OFF_LOCK1, p1, 12);
    memcpy(blk_base + ROM6_ID_OFF_LOCK2, p2, 12);
    return 1;
}

// Re-seal the security record after a bake: the baked identity bytes sit inside
// the checksummed body [0..0x11B], so refresh the BE32 at 0x11C with the
// firmware's own additive sum (0x2D9900 semantics). The code itself is never
// touched — only the checksum covering the bytes we just wrote.
static void reseal_record(const Rom6IdentityConfig* cfg, uint8_t* blk_base,
                          size_t avail) {
    uint32_t sum = 0;
    size_t i;
    if (avail < ROM6_ID_SECCKSUM_OFF + 4) return;
    for (i = 0; i < ROM6_ID_SECCOVER_LEN; ++i) sum += blk_base[i];
    sum &= 0xFFFFu;
    blk_base[ROM6_ID_SECCKSUM_OFF] = (uint8_t)(sum >> 24);
    blk_base[ROM6_ID_SECCKSUM_OFF + 1] = (uint8_t)(sum >> 16);
    blk_base[ROM6_ID_SECCKSUM_OFF + 2] = (uint8_t)(sum >> 8);
    blk_base[ROM6_ID_SECCKSUM_OFF + 3] = (uint8_t)sum;
    say(cfg, "[identity] security-record checksum resealed\n");
}

// Bake always installs the default security code 12345: an incoherent image
// has no trustworthy preset (virgin/erased, garbage, or a donor readable
// only under a key we do not have), so a full-default bake resets the slot
// unconditionally and reseals the checksum around it. Runs before the reseal.
static int ensure_seccode(const Rom6IdentityConfig* cfg, uint8_t* blk_base,
                          size_t avail) {
    static const uint8_t def[3] = { 0x12, 0x34, 0x50 };
    uint8_t* s;
    if (avail < ROM6_ID_SECCODE_OFF + 3) return 0;
    s = blk_base + ROM6_ID_SECCODE_OFF;
    if (!memcmp(s, def, 3)) return 0;
    memcpy(s, def, 3);
    say(cfg, "[identity] security code reset to default 12345\n");
    return 1;
}

// FAID completeness (bake branch only): provision the stored-expected source
// field with the value the firmware's own check computes, so a baked image
// boots past the Security-code prompt the way a factory-provisioned one does.
//
// Gate recap (traced live on 8210/3330/3310-v6.39/8250, POKE-proven on the
// first three): the check sums the 16-byte FFS 0x6405 block (boot-built as
// ASCII(full 15-digit IMEI) + 0x00 — verified byte-identical on all three),
// adds one addend byte, masks to 16 bits and compares against the stored
// halfword; mismatch (r5 = 1 = LOCKED) launches the security dialog. The
// compute-and-refresh init writer never runs in these boots (its dispatch
// branch is not taken), so the cell keeps whatever the early record loader
// installed from the image — a stale donor value on FuBu/virgin images.
// (The seccode-request flag at payload+0x74B POKE-falsified as the gate and
// is not consulted here.)
//
// Three store/FFS layouts observed (offsets are EEPROM-logical from the
// scan-located payload; stored is BE16, addend one byte):
//   NSM      (8210/8850/FuBu8850): stored @+0x56E, addend @+0x58F, gated by
//            the record skeleton `00000100 00011800` @+0x570 and `01 01 00`
//            @+0x58C (patch-boot proven on 8210: standby, no reseal).
//   FAID3310 (3310 v5.79/v6.39): stored = field-0x701 bytes[6:8] @+0x672,
//            addend @+0x691, gated by the `00 00` cipher gap @+0x670
//            (patch-boot proven on v6.39: time-setting, no reseal).
//   FAIDHDR  (3330/5210/8855-class FFS): stored = BE16 at +6 of the
//            `d83b30d8 0000` record header (partition scan, gated by the
//            0x20 length byte at +8); addend @+0x699 (patch-boot proven on
//            3330: standby, no reseal), else the 0x11 firmware default on
//            virgin stores (POKE-proven on 5210: Security-code → SEARCH).
//   NSMR     (repacked NSM, 8250 v6.02 J): stored @+0x56E under the same
//            `00 00` context, gated by the repacked 8B body shape @+0x570
//            (classic skeleton/tail gates fail); addend = firmware default
//            0x11 (POKE-proven: Security-code → Time, no reseal).
//   FFSCELL  (FFS cell record, 3350 v5.22): stored = BE16 after the 8B
//            `00 3c 00 00 08 3a 06 7a` prefix with a `b0` suffix (partition
//            scan, bounded: every match completed, as two identical copies
//            exist and the loader reads one); addend @+0x699 (POKE-proven:
//            Security-code → standby, no reseal).
//   NSMS     (shifted NSM, 8890 v12.16 A): stored @+0x572 under a `00 00`
//            context (+0x570, after the 4B record ID @+0x56C), gated by the
//            shifted 8B body shape @+0x574; addend = firmware default 0x11
//            (POKE-proven: Security-code → Time, no reseal).
//   CELL67A  (direct cell, 5510 v3.50): stored = BE16 @+0x67A under a
//            `00 00` context (+0x678), gated by a populated +0x699 addend
//            slot (the 33X0 scheme) and a non-erased cell. RAM-traced the
//            image's only 0x0328 == the firmware's cell; POKE-proven the
//            0x0307 completion advances Security-code → standby. Ordered
//            last: FFS rules (which own this slot's siblings) win wherever
//            they fire, so this only serves builds with no FFS record.
//   NSM9DA   (virgin fixed-offset slot, 8290 NSB-7 v5.22 A): stored = BE16
//            @+0x9DA, written ONLY when the 8B body @+0x9D4 is fully erased.
//            Loader-proven (table+0x9D4 publishes 8B to the 0x130A8C mirror
//            and the sig-located check 0x302D8E compares mirror+6 = RAM
//            0x130A92); the runtime record template is RAM-built, never
//            in-image, so a populated body has no validated meaning here.
//            Gated by the populated same-grammar record @+0x4FE..+0x520
//            (stored 0x0307, template `01 00 01 00 00 01 18 01` @+0x500,
//            tail `01 01 00` + addend 0x11 @+0x51D — unique to this image
//            across the worktree); addend = firmware default 0x11
//            (virgin-RAM-measured [0x13FC36]; the image slot @+0x9FC is
//            erased). POKE-proven (RAM 0x0315 → NOKIA standby) and
//            patch-boot proven (image +0x9DA = 0x0315 → standby, no reseal).
//   2100 NAM-2 v5.84 A has NO rule (documented negative): its restructured
// Pair-slot refresh/provisioning helpers used by the bake and coherent-lock
// paths remain in this core unit; format-specific FAID/CKDIR refreshers live
// in rom6_identity_refresh.c.
#define ROM6_ID_PAIRSLOTS_OFF 0x38u
#define ROM6_ID_PAIRSLOTS_END 0x110u
#define ROM6_ID_PAIR_LEN 24u

static int slot_erased(const uint8_t* s) {
    int all00 = 1, allff = 1;
    for (int i = 0; i < (int)ROM6_ID_PAIR_LEN; ++i) {
        if (s[i] != 0x00) all00 = 0;
        if (s[i] != 0xFF) allff = 0;
    }
    return all00 || allff;
}

static int refresh_pair_slots(uint8_t* blk_base, size_t avail,
                              const uint8_t p1[12], const uint8_t p2[12],
                              int write) {
    uint32_t off;
    int n = 0;
    if (avail < ROM6_ID_PAIRSLOTS_END) return 0;
    for (off = ROM6_ID_PAIRSLOTS_OFF; off + ROM6_ID_PAIR_LEN <= ROM6_ID_PAIRSLOTS_END;
         off += ROM6_ID_PAIR_LEN) {
        uint8_t* s = blk_base + off;
        if (slot_erased(s)) continue;
        if (!memcmp(s, p1, 12) && !memcmp(s + 12, p2, 12)) continue;
        if (write) {
            memcpy(s, p1, 12);
            memcpy(s + 12, p2, 12);
        }
        ++n;
    }
    return n;
}

// Virgin-store provisioning (bake branch only): when EVERY pair slot in
// [0x38, 0x110) is erased, fill the whole range with the bake's unlocked
// pair (p1/p2 pre-encoded by the caller). Returns the slot count filled, or
// 0 when any slot is populated (mixed stores keep "erased left alone") or
// the range is unavailable. Runs inside the bake's slot step, so the
// security-record reseal and the CKDIR sum that follow already cover the
// provisioned bytes.
static int provision_virgin_pair_slots(uint8_t* blk_base, size_t avail,
                                       const uint8_t p1[12],
                                       const uint8_t p2[12]) {
    uint32_t off;
    int n = 0;
    if (!blk_base || !p1 || !p2 || avail < ROM6_ID_PAIRSLOTS_END) return 0;
    for (off = ROM6_ID_PAIRSLOTS_OFF;
         off + ROM6_ID_PAIR_LEN <= ROM6_ID_PAIRSLOTS_END;
         off += ROM6_ID_PAIR_LEN) {
        if (!slot_erased(blk_base + off)) return 0;
        ++n;
    }
    if (!n) return 0;
    for (off = ROM6_ID_PAIRSLOTS_OFF;
         off + ROM6_ID_PAIR_LEN <= ROM6_ID_PAIRSLOTS_END;
         off += ROM6_ID_PAIR_LEN) {
        memcpy(blk_base + off, p1, 12);
        memcpy(blk_base + off + 12, p2, 12);
    }
    return n;
}

static int rom6_identity_origimei_complete(const Rom6IdentityConfig* cfg,
                                           uint8_t* image, size_t image_len,
                                           uint32_t slot,
                                           uint32_t block_off,
                                           const char* digits14);
// OrigIMEI fill for verified-consistent images: same virgin-only rule,
// keyed on the VERIFIED block BCD (the provisioned identity) so the record
// matches what boots. Runs on every CONSISTENT exit (modeled-key, manifest,
// decoded) — the bake path never runs for these images.
static void rom6_identity_origimei_consistent(const Rom6IdentityConfig* cfg,
                                              uint8_t* image, size_t image_len,
                                              uint32_t block_off,
                                              const uint8_t bcd[7]) {
    char digits[15];
    int i;
    if (!cfg || !cfg->origimei_slot) return;
    for (i = 0; i < 7; ++i) {
        digits[2 * i] = (char)('0' + (bcd[i] >> 4));
        digits[2 * i + 1] = (char)('0' + (bcd[i] & 0x0F));
    }
    digits[14] = '\0';
    rom6_identity_origimei_complete(cfg, image, image_len,
                                    cfg->origimei_slot, block_off, digits);
}
static int rom6_identity_preboot_seeded(uint8_t* image, size_t image_len,
                                        uint32_t block_off,
                                        const uint8_t msid13[13],
                                        const char* fb_imei14,
                                        const uint8_t flash_seed[4],
                                        int require_flash_seed,
                                        const Rom6IdentityConfig* cfg,
                                        Rom6IdentityReport* rep) {
    // The caller gates descriptor selection; this service remains backend-neutral.
    Rom6IdentityReport r;
    memset(&r, 0, sizeof r);
    r.code = ROM6_ID_NOOP;
    if (!cfg) {
        if (rep) *rep = r;
        return ROM6_ID_NOOP;
    }
    if (cfg->opt_out) {
        say(cfg, "[identity] disabled by ROM6_IDENTITY=%s\n",
                cfg->opt_out_value ? cfg->opt_out_value : "0");
        if (rep) *rep = r;
        return ROM6_ID_NOOP;
    }
    if (!image || (uint64_t)block_off + ROM6_ID_BLOCK_LEN > image_len) {
        say(cfg, "[identity] ERROR bad block offset 0x%X (image %zu bytes) — "
                "booting on modeled defaults\n", block_off, image_len);
        r.code = ROM6_ID_ERROR;
        if (rep) *rep = r;
        return ROM6_ID_ERROR;
    }
    int pinned = 0;
    if (msid13) for (int i = 0; i < 13; ++i) pinned |= msid13[i];
    uint8_t algo = (pinned && valid_algo(msid13[0])) ? msid13[0] : 0x83;

    uint8_t* base = image + block_off;
    Rom6IdentityBlock blk;
    memcpy(blk.imei, base + ROM6_ID_OFF_IMEI, 12);
    memcpy(blk.faid, base + ROM6_ID_OFF_FAID, 12);
    memcpy(blk.lock1, base + ROM6_ID_OFF_LOCK1, 12);
    memcpy(blk.lock2, base + ROM6_ID_OFF_LOCK2, 12);
    int have_bcd = valid_bcd(base, blk.bcd);
    int erased = records_erased(&blk);

    // Fast path: the records already cohere under the DSP's modeled key (a baked
    // image, or a donor bound to the default). One verify, no search.
    const uint8_t* dsp_key = cfg->dsp_key;
    Rom6VerifyOut v;
    if (have_bcd && !erased && rom6_identity_verify(&blk, algo, dsp_key, &v) &&
        v.strict && v.faid_ok) {
        report_msid(cfg, "CONSISTENT (modeled key)", algo, &v, dsp_key, &r);
        if (!v.lock_ok)
            say(cfg, "[identity] note: SIMlock pair is non-default "
                    "(handset may be SIM-locked)\n");
        say(cfg, "[identity] flash untouched (pure as provided)\n");
        rom6_identity_origimei_consistent(cfg, image, image_len,
                                          block_off, blk.bcd);
        provision_regs(cfg, dsp_key, &r);
        r.code = ROM6_ID_CONSISTENT;
        if (rep) *rep = r;
        return ROM6_ID_CONSISTENT;
    }

    // Decode path: brute-force the TRUE key from the records. Needs the block's
    // own BCD (the strict criterion) and non-erased records.
    if (have_bcd && !erased) {
        uint32_t lo = cfg->key_lo;
        uint32_t hi = cfg->key_hi;
        if (lo > hi) {
            // User override error: never bake over a coherent block because of it.
            say(cfg, "[identity] ERROR ROM6_KEY_LO > ROM6_KEY_HI — "
                    "booting on modeled defaults\n");
            r.code = ROM6_ID_ERROR;
            if (rep) *rep = r;
            return ROM6_ID_ERROR;
        }
        if (cfg->have_cached_key) {
            uint32_t ck = ((uint32_t)cfg->cached_cobba[0] << 24) |
                          ((uint32_t)cfg->cached_cobba[1] << 16) |
                          ((uint32_t)cfg->cached_cobba[2] << 8) |
                          (uint32_t)cfg->cached_cobba[3];
            if (ck >= lo && ck <= hi) {
                if (rom6_identity_verify(&blk, algo, cfg->cached_cobba, &v) &&
                    v.strict && v.faid_ok) {
                    r.tested = 1;
                    report_msid(cfg, "CONSISTENT (manifest)", algo, &v,
                                cfg->cached_cobba, &r);
                    if (!v.lock_ok)
                        say(cfg, "[identity] note: SIMlock pair is non-default "
                                "(handset may be SIM-locked)\n");
                    say(cfg, "[identity] flash untouched (pure as provided)\n");
                    rom6_identity_origimei_consistent(cfg, image, image_len,
                                                      block_off, blk.bcd);
                    provision_regs(cfg, cfg->cached_cobba, &r);
                    r.code = ROM6_ID_CONSISTENT;
                    if (rep) *rep = r;
                    return ROM6_ID_CONSISTENT;
                }
                say(cfg, "[identity] manifest entry stale, running full search\n");
            }
        }
        {
            double t0, t1;
            uint32_t found = 0;
            uint64_t tested = 0;
            say(cfg, "[identity] decoding COBBA from records "
                    "(%08X..%08X, algo %02X) ...\n", lo, hi, algo);
            t0 = monotonic_seconds();
            int hit = rom6_identity_search(&blk, algo, lo, hi, &found, &tested,
                                           cfg->emit, cfg->emit_ctx);
            t1 = monotonic_seconds();
            double wall = t1 - t0;
            r.tested = tested;
            r.wall_s = wall;
            say(cfg, "[identity] scanned %llu keys in %.1fs (%.0f keys/s)\n",
                    (unsigned long long)tested, wall, wall > 0 ? tested / wall : 0);
            if (hit) {
                uint8_t key[4] = { (uint8_t)(found >> 24), (uint8_t)(found >> 16),
                                   (uint8_t)(found >> 8), (uint8_t)found };
                rom6_identity_verify(&blk, algo, key, &v);
                report_msid(cfg, "CONSISTENT (decoded)", algo, &v, key, &r);
                if (!v.lock_ok)
                    say(cfg, "[identity] note: SIMlock pair is non-default "
                            "(handset may be SIM-locked)\n");
                say(cfg, "[identity] flash untouched (pure as provided)\n");
                rom6_identity_origimei_consistent(cfg, image, image_len,
                                                  block_off, blk.bcd);
                provision_regs(cfg, key, &r);
                r.code = ROM6_ID_CONSISTENT;
                if (rep) *rep = r;
                return ROM6_ID_CONSISTENT;
            }
            say(cfg, "[identity] no key in range: records are incoherent\n");
        }
    } else if (!have_bcd) {
        say(cfg, "[identity] no valid BCD identity slot (virgin/erased)\n");
    } else {
        say(cfg, "[identity] record area erased (virgin)\n");
    }

    // Bake branch: bind a coherent record set to the DSP as it WILL boot (the
    // modeled key: pin or default). Digits follow the image's own slot when
    // valid, else the profile fallback — never invented for a valid slot.
    char digits[15];
    if (have_bcd) {
        for (int i = 0; i < 7; ++i) {
            digits[2 * i] = (char)('0' + (blk.bcd[i] >> 4));
            digits[2 * i + 1] = (char)('0' + (blk.bcd[i] & 0x0F));
        }
        digits[14] = '\0';
    } else if (valid_imei14(fb_imei14)) {
        memcpy(digits, fb_imei14, 15);
    } else {
        say(cfg, "[identity] ERROR no usable IMEI digits (slot erased, no "
                "fallback) — booting on modeled defaults\n");
        r.code = ROM6_ID_ERROR;
        if (rep) *rep = r;
        return ROM6_ID_ERROR;
    }
    // OrigIMEI record fill (profile slot, 0 = not RE'd): writes the
    // SAME digits variable the bake uses below (block BCD when valid,
    // profile fallback otherwise), so OrigIMEI, BCD, FAID and the DSP bind
    // share one source. The fill fn reseals the firmware's record-window
    // checksum field whenever the factory window verifies (see CSUM_*
    // above); without that reseal any A8 change trips record verification
    // (CONTACT SERVICE, 8250 2026-10-30). MUST precede the reseal/ckdir/
    // faid sums below.
    rom6_identity_origimei_complete(cfg, image, image_len,
                                    cfg->origimei_slot,
                                    block_off, digits);
    if (require_flash_seed && !flash_seed) {
        say(cfg, "[identity] ERROR EEPROM trailer seed is unavailable — "
                 "booting on modeled defaults\n");
        r.code = ROM6_ID_ERROR;
        if (rep) *rep = r;
        return ROM6_ID_ERROR;
    }
    // The FLASH-ID payload is seeded from the firmware trailer by the partition-
    // aware frontend. The lower-level API has no trailer context, so its seed is
    // zero rather than an unrelated CRC decoded from the pinned MSID.
    uint8_t seed_crc[4] = { 0, 0, 0, 0 };
    if (flash_seed) memcpy(seed_crc, flash_seed, sizeof seed_crc);
    if (!bake_records(base, algo, dsp_key, digits, seed_crc)) {
        say(cfg, "[identity] ERROR bake encode failed — "
                "booting on modeled defaults\n");
        r.code = ROM6_ID_ERROR;
        if (rep) *rep = r;
        return ROM6_ID_ERROR;
    }
    {   // The bake's unlocked pair must reach the pair slots too: the firmware
        // uploads a slot AFTER the primary (MDI sub=16), so stale donor bytes
        // there would ride the wire after the fresh primary and fail the gate.
        // A virgin store (every slot erased — 5210/8855-class virgin PMM) is
        // worse: the second {70,16} rides 24 x 0xFF, the real DSP decodes the
        // erased copy to garbage, and the EVAL walks that copy even though
        // the primary is a clean baked pair (5210 MDI-proven: primary C58E…
        // passes, FF copy fails). A factory-provisioned store has no erased
        // slots, so an all-erased range is provisioned whole with the bake's
        // own pair; mixed stores keep "erased left alone".
        uint8_t p1[12], p2[12];
        int n = 0, nv = 0;
        if (calcul_encode(ROM6_ID_LOCK1_DEF, algo, CALCUL_MODE_SIMLOCK,
                          dsp_key, p1) &&
            calcul_encode(ROM6_ID_LOCK2_DEF, algo, CALCUL_MODE_SIMLOCK,
                          dsp_key, p2)) {
            n = refresh_pair_slots(base, image_len - block_off, p1, p2, 1);
            nv = provision_virgin_pair_slots(base, image_len - block_off,
                                             p1, p2);
        }
        if (n > 0)
            say(cfg, "[identity] bake refreshed %d stale pair slot%s\n",
                n, n == 1 ? "" : "s");
        if (nv > 0)
            say(cfg, "[identity] bake provisioned %d virgin pair slot%s\n",
                nv, nv == 1 ? "" : "s");
    }
    ensure_seccode(cfg, base, image_len - block_off);
    reseal_record(cfg, base, image_len - block_off);
    rom6_identity_ckdir_refresh(cfg, base, image_len - block_off);
    rom6_identity_ckdir2_refresh(cfg, base, image_len - block_off,
                                 algo, dsp_key, digits);
    rom6_identity_faid_complete(cfg, base, image_len - block_off, digits);
    memcpy(blk.imei, base + ROM6_ID_OFF_IMEI, 12);
    memcpy(blk.faid, base + ROM6_ID_OFF_FAID, 12);
    memcpy(blk.lock1, base + ROM6_ID_OFF_LOCK1, 12);
    memcpy(blk.lock2, base + ROM6_ID_OFF_LOCK2, 12);
    memcpy(blk.bcd, base + ROM6_ID_OFF_BCD, 7);
    rom6_identity_verify(&blk, algo, dsp_key, &v);
    report_msid(cfg, "BAKED (virgin/incoherent)", algo, &v, dsp_key, &r);
    provision_regs(cfg, dsp_key, &r);
    r.locks_rewritten = 1;
    r.code = ROM6_ID_BAKED;
    if (rep) *rep = r;
    return ROM6_ID_BAKED;
}

int rom6_identity_preboot(uint8_t* image, size_t image_len, uint32_t block_off,
                          const uint8_t msid13[13], const char* fb_imei14,
                          const Rom6IdentityConfig* cfg, Rom6IdentityReport* rep) {
    return rom6_identity_preboot_seeded(image, image_len, block_off, msid13,
                                        fb_imei14, NULL, 0, cfg, rep);
}

// 2100 NAM-2 seccode-gate checksum cell (store-A logical 0x066A, len 2, BE).
// The firmware's boot gate (0x2FE8AE) compares this cell against
//   sum16(16-byte 0x6405 block: ASCII full IMEI + NUL) + u16[0x13FB6A].
// The 0x6405 block is built from the baked identity (verified live: a NAM-2
// v5.84 image stages "490154202100014\\0", summing 0x2F1); the addend is the
// firmware-staged constant 0x11 (same value staged on two v5.84 images,
// verified via the RAM writer at 0x3078A6). A stale donor cell (0x030F)
// fails the gate and parks every boot on "Security code". Incompletes the
// latest well-formed 0x066A journal entry in place (verify-then-write) from
// the image's own BCD, profile fallback like the bake — never the flat poke,
// the journal resolution overrides the flat seed. Returns 1 repaired,
// 2 already coherent, 0 skipped/failed-closed.
#define ROM6_ID_2100_SECCODE_CKSUM_OFF 0x066Au
#define ROM6_ID_2100_SECCODE_CKSUM_ADDEND 0x11u
static int rom6_identity_2100_complete_seccksum(uint8_t* image, size_t image_len,
                                                size_t eeprom_off,
                                                size_t eeprom_len,
                                                uint32_t payload_off,
                                                const char* fb_imei14) {
    size_t eeprom_end, frame_off, frame_end, flat_off, flat_len, journal_off;
    size_t p, last = 0;
    int have_last = 0, i;
    uint8_t bcd[7];
    char digits[15];
    uint32_t bsum;
    uint16_t expected;
    if (!image || eeprom_off != ROM6_ID_2100_EEPROM_OFF ||
        eeprom_len != ROM6_ID_2100_EEPROM_LEN ||
        eeprom_off > image_len || eeprom_len > image_len - eeprom_off ||
        payload_off < ROM6_ID_FRAME_LEN || payload_off > image_len)
        return 0;
    eeprom_end = eeprom_off + eeprom_len;
    frame_off = payload_off - ROM6_ID_FRAME_LEN;
    if (frame_off < eeprom_off || frame_off + ROM6_ID_FRAME_LEN > eeprom_end ||
        memcmp(image + frame_off, rom6_frame_prefix, sizeof rom6_frame_prefix) ||
        memcmp(image + frame_off + 6, rom6_frame_magic, sizeof rom6_frame_magic) ||
        identity_rd_be16(image + frame_off + 4) != 1)
        return 0;
    flat_len = identity_rd_be16(image + frame_off + 0x22);
    flat_off = frame_off + ROM6_ID_FRAME_LEN;
    frame_end = frame_off + ROM6_ID_2100_STOREA_MAX;
    if (frame_end > eeprom_end) frame_end = eeprom_end;
    if (!flat_len || flat_len > ROM6_ID_2100_STOREA_MAX - ROM6_ID_FRAME_LEN ||
        flat_off + flat_len > frame_end ||
        ROM6_ID_OFF_BCD + 7 > flat_len)
        return 0;
    // Digits follow the image's own slot when valid, else the profile
    // fallback — the bake's priority, so the cell always matches what boots.
    if (valid_bcd(image + flat_off, bcd)) {
        for (i = 0; i < 7; ++i) {
            digits[2 * i] = (char)('0' + (bcd[i] >> 4));
            digits[2 * i + 1] = (char)('0' + (bcd[i] & 0x0F));
        }
        digits[14] = '\0';
    } else if (valid_imei14(fb_imei14)) {
        memcpy(digits, fb_imei14, 15);
    } else {
        return 0;
    }
    if (!rom6_identity_block_sum(digits, &bsum)) return 0;
    expected = (uint16_t)((bsum + ROM6_ID_2100_SECCODE_CKSUM_ADDEND) & 0xFFFFu);
    // Replay the journal, tracking the latest well-formed seccode cell. A
    // corrupt record is skipped (the firmware ignores it too); a virgin
    // marker (FFFF) is left alone (the gate falls back to the flat seed).
    journal_off = flat_off + flat_len;
    p = journal_off;
    while (p < frame_end && image[p] != 0xFF) {
        size_t hdr, len;
        uint16_t logical;
        if (image[p] == 0) {
            if (p + 6 > frame_end) return 0;
            hdr = 6;
            len = identity_rd_be16(image + p + 2);
            logical = identity_rd_be16(image + p + 4);
        } else {
            hdr = 4;
            len = image[p] >> 2;
            if (p + hdr > frame_end) return 0;
            logical = identity_rd_be16(image + p + 2);
        }
        if (!len || p + hdr + len > frame_end) return 0;
        if (image[p + 1] == identity_journal_check8(logical, image + p + hdr, len) &&
            logical == ROM6_ID_2100_SECCODE_CKSUM_OFF && len == 2) {
            last = p;
            have_last = 1;
        }
        p += hdr + len;
        if (p & 1u) ++p;
    }
    if (!have_last) return 0; // no asserted cell: leave the flat seed alone
    if (identity_rd_be16(image + last + 4) == expected) return 2;
    if (image[last + 4] == 0xFF && image[last + 5] == 0xFF) return 0;
    identity_wr_be16(image + last + 4, expected);
    image[last + 1] = identity_journal_check8(ROM6_ID_2100_SECCODE_CKSUM_OFF,
                                              image + last + 4, 2);
    return 1;
}

// OrigIMEI slot (flash-backed FFS family): the MBUS 0x40 record 0x1CC is
// served from the ACTIVE_EEPROM_BLOCK+0x24 mirror slot (16B + 8B block
// reads; the 0x70/0x15 formatter hex-encodes the stored bytes to the 15
// ASCII digits). The boot fill walks the EEPROM flat 1:1 into the mirror,
// so the slot lives at flat+slot in-image. The 8 stored bytes at slot+8
// are (BCD IMEI) XOR 0x65 each; virgin FF substitutes the 6565... default.
// The slot ID (same namespace as the op70 sub-IDs) is family-stable; the
// flash address is per-image (fill base + slot), so this resolves by slot,
// not by fixed address. The slot comes from the profile (FwAddrs,
// 0 = not RE'd for this model) — never hardcoded here (fwpurity).
// CALLER CONTRACT: invoke BEFORE the bake's reseal/ckdir/faid step — those
// sums cover the record area, and a post-seal write trips the firmware's
// own verification (CONTACT SERVICE, observed on 8250 2026-10-30).
#define ROM6_ID_ORIGIMEI_STORED_OFF 8u
#define ROM6_ID_ORIGIMEI_STORED_LEN 8u
#define ROM6_ID_ORIGIMEI_REC_LEN 24u
#define ROM6_ID_ORIGIMEI_XOR 0x65u
// Firmware record-verification checksum (live-proven on 8250 NSM-3D v6.02,
// 2026-10-30: WATCH PC=0x244A22 shows r0==r1==0x7083 on the passing image,
// and the [0x120,0x254) flash-state byte sum minus the two expected bytes
// reproduces 0x7083 exactly). The FW sums the 308 mirror bytes at
// [CSUM_BASE, CSUM_END), subtracts the expected bytes at CSUM_EXP, and
// requires the result to equal the stored u16 field at CSUM_FIELD (nonzero);
// any change inside the window — including the OrigIMEI A8 at slot+8 —
// without updating the field trips record verification -> CONTACT SERVICE.
// The expected and the field live in flash-writable FFS bytes (big-endian
// word order, matching the FW's BE-word load), so the provisioner maintains
// them: field' = (sum' - hi - lo). Models without the check (5210/3310
// factory windows do not verify) are left alone.
#define ROM6_ID_CSUM_BASE 0x120u
#define ROM6_ID_CSUM_END 0x254u
#define ROM6_ID_CSUM_EXP 0x154u
#define ROM6_ID_CSUM_FIELD 0x254u
static size_t origimei_csum_winbase(size_t frame_off, size_t image_len) {
    size_t w = frame_off + ROM6_ID_FRAME_LEN + ROM6_ID_CSUM_BASE;
    if (w + (ROM6_ID_CSUM_FIELD + 2u - ROM6_ID_CSUM_BASE) < w ||
        w + (ROM6_ID_CSUM_FIELD + 2u - ROM6_ID_CSUM_BASE) > image_len)
        return 0;
    return w;
}
static int origimei_csum_D(const uint8_t* image, size_t frame_off,
                           size_t image_len, uint16_t* out) {
    size_t w = origimei_csum_winbase(frame_off, image_len);
    size_t i;
    uint32_t sum = 0;
    uint16_t hi, lo;
    if (!w) return 0;
    for (i = 0; i < ROM6_ID_CSUM_END - ROM6_ID_CSUM_BASE; ++i)
        sum += image[w + i];
    hi = image[w + (ROM6_ID_CSUM_EXP - ROM6_ID_CSUM_BASE)];
    lo = image[w + (ROM6_ID_CSUM_EXP + 1u - ROM6_ID_CSUM_BASE)];
    if (out) *out = (uint16_t)((sum - hi - lo) & 0xFFFFu);
    return 1;
}
static uint16_t origimei_csum_field(const uint8_t* image, size_t frame_off,
                                    size_t image_len) {
    size_t w = origimei_csum_winbase(frame_off, image_len);
    if (!w) return 0;
    return (uint16_t)(((uint16_t)image[w + (ROM6_ID_CSUM_FIELD -
                                            ROM6_ID_CSUM_BASE)] << 8) |
                      image[w + (ROM6_ID_CSUM_FIELD + 1u -
                                 ROM6_ID_CSUM_BASE)]);
}
// 1 when the pre-write window verifies (subsystem present, factory
// coherent): the caller must maintain the field after any in-window write.
// 0 otherwise: leave the field alone (no check on this image).
static int origimei_csum_verify(const uint8_t* image, size_t image_len,
                                size_t frame_off) {
    uint16_t d = 0;
    if (!origimei_csum_D(image, frame_off, image_len, &d)) return 0;
    return d != 0 && d == origimei_csum_field(image, frame_off, image_len);
}
// Recompute D over the current (post-write) window bytes and store it
// big-endian at the field. Returns nonzero on success (D' != 0); a zero D'
// cannot satisfy the gate and is left unwritten (caller logs).
static int origimei_csum_maintain(uint8_t* image, size_t image_len,
                                  size_t frame_off) {
    size_t w = origimei_csum_winbase(frame_off, image_len);
    uint16_t d = 0;
    if (!w || !origimei_csum_D(image, frame_off, image_len, &d) || d == 0)
        return 0;
    image[w + (ROM6_ID_CSUM_FIELD - ROM6_ID_CSUM_BASE)] =
        (uint8_t)(d >> 8);
    image[w + (ROM6_ID_CSUM_FIELD + 1u - ROM6_ID_CSUM_BASE)] =
        (uint8_t)(d & 0xFFu);
    return 1;
}
static int rom6_identity_origimei_complete(const Rom6IdentityConfig* cfg,
                                           uint8_t* image, size_t image_len,
                                           uint32_t slot,
                                           uint32_t block_off,
                                           const char* digits14) {
    size_t frame_off, flat_off, rec_off;
    uint8_t* rec;
    char digits[15];
    int d15, i, csum;
    if (!cfg || !image || !slot || !digits14 ||
        block_off < ROM6_ID_FRAME_LEN || block_off > image_len)
        return 0;
    frame_off = (size_t)block_off - ROM6_ID_FRAME_LEN;
    if (memcmp(image + frame_off, rom6_frame_prefix, sizeof rom6_frame_prefix) ||
        memcmp(image + frame_off + 6, rom6_frame_magic, sizeof rom6_frame_magic) ||
        identity_rd_be16(image + frame_off + 4) != 1)
        return 0;
    flat_off = frame_off + ROM6_ID_FRAME_LEN;
    if (flat_off + slot + ROM6_ID_ORIGIMEI_REC_LEN < flat_off ||
        flat_off + slot + ROM6_ID_ORIGIMEI_REC_LEN > image_len)
        return 0;
    rec_off = flat_off + slot;
    rec = image + rec_off;
    // Fill whenever the slot does not already hold the provisioned identity.
    // Virgin FF, donor bunk (zeros, partial writes), even a valid-but-foreign
    // IMEI are all repaired to the provisioned identity (the bake's own
    // digits: block BCD when valid, profile fallback otherwise), so that
    // OrigIMEI, BCD, FAID and the DSP bind share one source. Post-write
    // bytes are identical regardless of prior state. A separate firmware
    // checksum covers the record window (see CSUM_* above): snapshot its
    // factory verdict BEFORE the write and reseal the field after, or the
    // repaired record trips verification (CONTACT SERVICE, observed on 8250
    // 2026-10-30). A record that already matches is byte-identical after
    // the write (no-op, field rewrite is identical too).
    csum = origimei_csum_verify(image, image_len, frame_off);
    memcpy(digits, digits14, 15);
    d15 = calcul_luhn(digits);
    if (d15 < 0 || d15 > 9) return 0;
    for (i = 0; i < 7; ++i)
        rec[ROM6_ID_ORIGIMEI_STORED_OFF + i] =
            (uint8_t)((uint8_t)((digits[2 * i] - '0') << 4 |
                                (digits[2 * i + 1] - '0')) ^
                      ROM6_ID_ORIGIMEI_XOR);
    rec[ROM6_ID_ORIGIMEI_STORED_OFF + 7] =
        (uint8_t)((uint8_t)(((uint8_t)d15 << 4) | 0x0Fu) ^
                  ROM6_ID_ORIGIMEI_XOR);
    say(cfg, "[identity] OrigIMEI record provisioned from baked identity (slot 0x%x)\n",
        slot);
    if (csum) {
        if (origimei_csum_maintain(image, image_len, frame_off))
            say(cfg, "[identity] OrigIMEI window checksum resealed (field follows A8)\n");
        else
            say(cfg, "[identity] ERROR OrigIMEI checksum maintains to zero — record will not verify\n");
    }
    return 1;
}

int rom6_identity_prepare(uint8_t* image, size_t image_len,
                          size_t eeprom_off, size_t eeprom_len,
                          const uint8_t msid13[13], const char* fb_imei14,
                          const Rom6IdentityConfig* cfg, Rom6IdentityReport* rep) {
    Rom6IdentityReport r;
    memset(&r, 0, sizeof r);
    r.code = ROM6_ID_NOOP;
    if (!cfg || cfg->opt_out) {
        int code = rom6_identity_preboot(image, image_len, 0, msid13,
                                         fb_imei14, cfg, &r);
        if (rep) *rep = r;
        return code;
    }
    if (!image || !msid13 || eeprom_off > image_len ||
        eeprom_len > image_len - eeprom_off ||
        (msid13[0] != 0x81 && msid13[0] != 0x82 && msid13[0] != 0x83)) {
        say(cfg, "[identity] ERROR invalid image, EEPROM range, or MSID algorithm — "
                 "booting on modeled defaults\n");
        r.code = ROM6_ID_ERROR;
        if (rep) *rep = r;
        return ROM6_ID_ERROR;
    }
    uint8_t flash_seed[4];
    const uint8_t* seed_ptr = NULL;
    if (eeprom_off >= sizeof flash_seed) {
        memcpy(flash_seed, image + eeprom_off - sizeof flash_seed,
               sizeof flash_seed);
        if ((flash_seed[0] | flash_seed[1] | flash_seed[2] | flash_seed[3]) != 0 &&
            (flash_seed[0] & flash_seed[1] & flash_seed[2] & flash_seed[3]) != 0xFF)
            seed_ptr = flash_seed;
    }
    uint32_t payload_off = 0;
    if (!rom6_identity_locate(image + eeprom_off, eeprom_len, &payload_off)) {
        say(cfg, "[identity] no active EEPROM block found — flow off\n");
        if (rep) *rep = r;
        return ROM6_ID_NOOP;
    }
    if (payload_off > image_len - eeprom_off ||
        eeprom_off + payload_off > UINT32_MAX) {
        say(cfg, "[identity] ERROR located EEPROM block is out of range — "
                 "booting on modeled defaults\n");
        r.code = ROM6_ID_ERROR;
        if (rep) *rep = r;
        return ROM6_ID_ERROR;
    }
    size_t block_off = eeprom_off + payload_off;
    // Keep file-relative addressing intact while making every downstream
    // `image_len - block_off` write window end at this EEPROM partition.
    size_t bounded_image_len = eeprom_off + eeprom_len;
    int code = rom6_identity_preboot_seeded(image, bounded_image_len,
                                            (uint32_t)block_off, msid13,
                                            fb_imei14, seed_ptr, 1, cfg, &r);
    if (code == ROM6_ID_BAKED && r.provision) {
        int changed = rom6_identity_ffs_refresh(image + eeprom_off, eeprom_len,
                                                r.algo, r.cobba,
                                                cfg->emit, cfg->emit_ctx);
        if (changed)
            say(cfg, "[identity] bake refreshed %d FFS pair record%s\n",
                changed, changed == 1 ? "" : "s");
        if (rom6_identity_2100_invalidate_arfcn(image, image_len,
                                                eeprom_off, eeprom_len,
                                                (uint32_t)block_off) == 1)
            say(cfg, "[identity] 2100 store-A 0503 invalidated to virgin FFFF\n");
    }
    // The seccode-gate cell must be complete on every path: a coherent image
    // (CONSISTENT) can still carry a stale donor cell. Geometry-gated inside.
    if (rom6_identity_2100_complete_seccksum(image, image_len,
                                             eeprom_off, eeprom_len,
                                             (uint32_t)block_off,
                                             fb_imei14) == 1)
        say(cfg, "[identity] 2100 store-A seccode cell completed from baked identity\n");
    if (rep) *rep = r;
    return code;
}

int rom6_identity_prepare_partition(uint8_t* image, size_t image_len,
                                    uint32_t flash_base, uint32_t eeprom_base,
                                    size_t eeprom_size, const uint8_t msid13[13],
                                    const char* fb_imei14, int opt_out,
                                    const uint8_t cached_serial[4],
                                    Rom6IdentityEmit emit, void* emit_ctx,
                                    Rom6IdentityPublish publish, void* publish_ctx) {
    Rom6IdentityConfig cfg = {0};
    Rom6IdentityReport rep = {0};
    cfg.opt_out = opt_out != 0;
    cfg.opt_out_value = opt_out ? "0" : NULL;
    cfg.key_lo = ROM6_ID_KEY_LO_DEFAULT;
    cfg.key_hi = ROM6_ID_KEY_HI_DEFAULT;
    if (cached_serial) {
        cfg.have_cached_key = 1;
        memcpy(cfg.cached_cobba, cached_serial, sizeof cfg.cached_cobba);
    }
    cfg.emit = emit;
    cfg.emit_ctx = emit_ctx;
    if (msid13) cobba_serial_resolve_msid(msid13, cfg.dsp_key);

    size_t off = 0, len = 0;
    if (eeprom_base >= flash_base && image_len) {
        off = (size_t)(eeprom_base - flash_base);
        if (off < image_len) len = eeprom_size < image_len - off ? eeprom_size : image_len - off;
    }
    if (len || cfg.opt_out)
        rom6_identity_prepare(image, image_len, off, len, msid13, fb_imei14, &cfg, &rep);
    else {
        say(&cfg, "[identity] ERROR profile EEPROM partition is outside the loaded image\n");
        rep.code = ROM6_ID_ERROR;
    }
    if (publish) publish(publish_ctx, &rep);
    return rep.code;
}
