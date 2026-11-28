#include "services/selftest_provision.h"

// Big-endian word accessors: flash image bytes read big-endian on the
// firmware bus (calibrated 2026-10-30: file bytes are BE(CPU value);
// code fetch stays LE). Host-independent by construction.
static uint32_t rd_be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static void wr_be32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

// Absolute sanity cap for a chunk length: the largest PPM chunk observed
// (TEXT 0x50248) with headroom. The image-bounds check below is the real
// gate; this only rejects garbage lengths before any arithmetic on them.
#define SELFTEST_CHUNK_LEN_MAX 0x800000u

int selftest_chunk_reseal(uint8_t* image, size_t image_len,
                           uint32_t flash_base, uint32_t desc_addr) {
    size_t off, count, i;
    uint32_t len, stored, sum = 0;
    if (!image || !desc_addr || desc_addr < flash_base) return 0;
    off = (size_t)(desc_addr - flash_base);
    // Descriptor itself (12 bytes) must be in the image.
    if (off > image_len || image_len - off < 12) return 0;
    len = rd_be32(image + off + 4);
    // Length sanity: covers at least the descriptor, word-multiple body,
    // bounded, and the whole [off, off+len) window inside the image.
    if (len < 12 || ((len - 4u) & 3u) != 0 || len > SELFTEST_CHUNK_LEN_MAX)
        return 0;
    if ((size_t)len > image_len - off) return 0;
    // Tag must be printable ASCII (chunk tags are "TEXT", "LPCS", ...).
    // A garbage/non-text descriptor is never a repair candidate.
    for (i = 0; i < 4; ++i) {
        uint8_t c = image[off + 8 + i];
        if (c < 0x20u || c > 0x7Eu) return 0;
    }
    // The firmware's own sum: words from [desc+4], count (len-4)/4,
    // 32-bit wraparound (matches `add r2,r3,r2` per word).
    count = (len - 4u) / 4u;
    for (i = 0; i < count; ++i)
        sum += rd_be32(image + off + 4 + 4 * i);
    stored = rd_be32(image + off);
    if (stored == sum) return 2;
    wr_be32(image + off, sum);
    return 1;
}
