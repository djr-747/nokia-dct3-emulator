// Self-test chunk stored-sum repair contract (load-time provisioner).
//
// The firmware's chunk walker (3610 check2 0x3DA6E6) sums each PPM chunk and
// compares against the descriptor's stored half; a stale stored (donor pack,
// factory rewrite) warm-resets the phone (reason 4). The provisioner
// recomputes the sum over the loaded image when the model pins the
// descriptor address, and skips everything else.
//
// Covered: repair of a stale stored, coherent-is-untouched, zero address,
// out-of-range descriptor, insane length, non-printable tag, and BE word
// order (a LE sum over the same bytes differs — the 2026-10-30 flash-bus
// calibration must not regress).
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "services/selftest_provision.h"

#define FLASH_BASE 0x00200000u
#define DESC_ADDR  0x004C4B34u
#define DESC_OFF   (DESC_ADDR - FLASH_BASE)

// 64-byte scratch image; descriptor at offset 0, 8-byte body after it.
static void mkimg(uint8_t* img, uint32_t stored, uint32_t len,
                  const char tag[4], const uint8_t* body, size_t body_len) {
    memset(img, 0xFF, 64);
    img[0] = (uint8_t)(stored >> 24);
    img[1] = (uint8_t)(stored >> 16);
    img[2] = (uint8_t)(stored >> 8);
    img[3] = (uint8_t)stored;
    img[4] = (uint8_t)(len >> 24);
    img[5] = (uint8_t)(len >> 16);
    img[6] = (uint8_t)(len >> 8);
    img[7] = (uint8_t)len;
    memcpy(img + 8, tag, 4);
    if (body_len) memcpy(img + 12, body, body_len);
}

// BE-word sum over [off+4, off+len), the firmware's own arithmetic.
static uint32_t besum(const uint8_t* img, uint32_t len) {
    uint32_t s = 0, n = (len - 4u) / 4u, i;
    for (i = 0; i < n; ++i)
        s += (uint32_t)((uint32_t)img[4 + 4 * i] << 24 |
                        (uint32_t)img[5 + 4 * i] << 16 |
                        (uint32_t)img[6 + 4 * i] << 8 |
                        (uint32_t)img[7 + 4 * i]);
    return s;
}

static void test_stale_repairs(void) {
    // len 20: words at [4],[8],[12],[16]; body 8 bytes after the tag.
    static const uint8_t body[8] = { 0x01,0x02,0x03,0x04, 0x05,0x06,0x07,0x08 };
    uint8_t img[64];
    uint32_t want;
    mkimg(img, 0xDEADBEEFu, 20, "TEXT", body, sizeof body);
    want = besum(img, 20);
    assert(want != 0xDEADBEEFu);
    assert(selftest_chunk_reseal(img, sizeof img, DESC_ADDR, DESC_ADDR) == 1);
    assert(img[0] == (uint8_t)(want >> 24) && img[3] == (uint8_t)want);
    // Repeat run is coherent (idempotent).
    assert(selftest_chunk_reseal(img, sizeof img, DESC_ADDR, DESC_ADDR) == 2);
    puts("[selftest] stale stored repaired, repeat coherent");
}

static void test_coherent_untouched(void) {
    static const uint8_t body[8] = { 0xAA,0xBB,0xCC,0xDD, 0x11,0x22,0x33,0x44 };
    uint8_t img[64], snap[64];
    mkimg(img, 0, 20, "LPCS", body, sizeof body);
    // Pre-seal with the true sum, then confirm untouched.
    {
        uint32_t s = besum(img, 20);
        img[0] = (uint8_t)(s >> 24);
        img[1] = (uint8_t)(s >> 16);
        img[2] = (uint8_t)(s >> 8);
        img[3] = (uint8_t)s;
    }
    memcpy(snap, img, sizeof img);
    assert(selftest_chunk_reseal(img, sizeof img, DESC_ADDR, DESC_ADDR) == 2);
    assert(!memcmp(img, snap, sizeof img));
    puts("[selftest] coherent stored untouched");
}

static void test_zero_address_skips(void) {
    uint8_t img[64];
    memset(img, 0xFF, sizeof img);
    assert(selftest_chunk_reseal(img, sizeof img, DESC_OFF, 0) == 0);
    puts("[selftest] zero address skips");
}

static void test_out_of_range_skips(void) {
    uint8_t img[64];
    memset(img, 0xFF, sizeof img);
    // Descriptor beyond the image.
    assert(selftest_chunk_reseal(img, sizeof img, DESC_OFF,
                                 DESC_OFF + FLASH_BASE + 0x1000) == 0);
    // Length runs past the image end.
    mkimg(img, 0, 0x1000, "TEXT", NULL, 0);
    assert(selftest_chunk_reseal(img, sizeof img, DESC_ADDR, DESC_ADDR) == 0);
    puts("[selftest] out-of-range descriptor/length skips");
}

static void test_insane_length_skips(void) {
    uint8_t img[64];
    // len < 12 and non-multiple (len-4) both fail closed.
    mkimg(img, 0, 8, "TEXT", NULL, 0);
    assert(selftest_chunk_reseal(img, sizeof img, DESC_ADDR, DESC_ADDR) == 0);
    mkimg(img, 0, 13, "TEXT", NULL, 0);
    assert(selftest_chunk_reseal(img, sizeof img, DESC_ADDR, DESC_ADDR) == 0);
    puts("[selftest] insane length skips");
}

static void test_garbage_tag_skips(void) {
    static const uint8_t body[8] = { 1,2,3,4,5,6,7,8 };
    uint8_t img[64], snap[64];
    mkimg(img, 0x12345678u, 20, "\xFF\x00\x7F\x80", body, sizeof body);
    memcpy(snap, img, sizeof img);
    assert(selftest_chunk_reseal(img, sizeof img, DESC_ADDR, DESC_ADDR) == 0);
    assert(!memcmp(img, snap, sizeof img));
    puts("[selftest] non-printable tag skips");
}

static void test_big_endian_order(void) {
    // 01 02 03 04 as BE word is 0x01020304; as LE it would be 0x04030201.
    // A LE regression computes a different sum and repairs to the wrong
    // value — pin the BE result.
    static const uint8_t body[8] = { 0x01,0x02,0x03,0x04, 0x00,0x00,0x00,0x00 };
    uint8_t img[64];
    // len 20: words [len][tag][body0][body1] as BE.
    uint32_t be = 20u + 0x54455854u + 0x01020304u + 0x00000000u;
    mkimg(img, 0, 20, "TEXT", body, sizeof body);
    assert(selftest_chunk_reseal(img, sizeof img, DESC_ADDR, DESC_ADDR) == 1);
    assert(img[0] == (uint8_t)(be >> 24) && img[1] == (uint8_t)(be >> 16) &&
           img[2] == (uint8_t)(be >> 8) && img[3] == (uint8_t)be);
    puts("[selftest] BE word order pinned");
}

int main(void) {
    test_stale_repairs();
    test_coherent_untouched();
    test_zero_address_skips();
    test_out_of_range_skips();
    test_insane_length_skips();
    test_garbage_tag_skips();
    test_big_endian_order();
    puts("selftest_provision: all tests passed");
    return 0;
}
