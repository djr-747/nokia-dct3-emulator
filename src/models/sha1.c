#include "models/sha1.h"

#include <string.h>

static uint32_t rol(uint32_t x, unsigned n)
{
    return (x << n) | (x >> (32u - n));
}

static void transform(Dct3Sha1 *ctx, const uint8_t block[64])
{
    uint32_t w[80], a, b, c, d, e;
    unsigned i;

    for (i = 0; i < 16; i++)
        w[i] = ((uint32_t)block[4u*i] << 24) |
               ((uint32_t)block[4u*i+1u] << 16) |
               ((uint32_t)block[4u*i+2u] << 8) | block[4u*i+3u];
    for (; i < 80; i++)
        w[i] = rol(w[i-3] ^ w[i-8] ^ w[i-14] ^ w[i-16], 1u);

    a = ctx->state[0]; b = ctx->state[1]; c = ctx->state[2];
    d = ctx->state[3]; e = ctx->state[4];
    for (i = 0; i < 80; i++) {
        uint32_t f, k, t;
        if (i < 20) { f = (b & c) | (~b & d); k = UINT32_C(0x5A827999); }
        else if (i < 40) { f = b ^ c ^ d; k = UINT32_C(0x6ED9EBA1); }
        else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = UINT32_C(0x8F1BBCDC); }
        else { f = b ^ c ^ d; k = UINT32_C(0xCA62C1D6); }
        t = rol(a, 5u) + f + e + k + w[i];
        e = d; d = c; c = rol(b, 30u); b = a; a = t;
    }
    ctx->state[0] += a; ctx->state[1] += b; ctx->state[2] += c;
    ctx->state[3] += d; ctx->state[4] += e;
}

void dct3_sha1_init(Dct3Sha1 *ctx)
{
    *ctx = (Dct3Sha1){ .state = { UINT32_C(0x67452301), UINT32_C(0xEFCDAB89),
        UINT32_C(0x98BADCFE), UINT32_C(0x10325476), UINT32_C(0xC3D2E1F0) } };
}

void dct3_sha1_update(Dct3Sha1 *ctx, const void *data, size_t size)
{
    const uint8_t *p = data;
    ctx->bytes += size;
    while (size) {
        size_t n = sizeof ctx->block - ctx->used;
        if (n > size) n = size;
        memcpy(ctx->block + ctx->used, p, n);
        ctx->used += n; p += n; size -= n;
        if (ctx->used == sizeof ctx->block) {
            transform(ctx, ctx->block);
            ctx->used = 0;
        }
    }
}

void dct3_sha1_final(Dct3Sha1 *ctx, uint8_t digest[20])
{
    uint64_t bits = ctx->bytes * 8u;
    unsigned i;
    ctx->block[ctx->used++] = 0x80u;
    if (ctx->used > 56u) {
        memset(ctx->block + ctx->used, 0, 64u - ctx->used);
        transform(ctx, ctx->block);
        ctx->used = 0;
    }
    memset(ctx->block + ctx->used, 0, 56u - ctx->used);
    for (i = 0; i < 8; i++)
        ctx->block[63u-i] = (uint8_t)(bits >> (8u*i));
    transform(ctx, ctx->block);
    for (i = 0; i < 5; i++) {
        digest[4u*i] = (uint8_t)(ctx->state[i] >> 24);
        digest[4u*i+1u] = (uint8_t)(ctx->state[i] >> 16);
        digest[4u*i+2u] = (uint8_t)(ctx->state[i] >> 8);
        digest[4u*i+3u] = (uint8_t)ctx->state[i];
    }
}

void dct3_sha1_hex(const void *data, size_t size, char hex_digest[41])
{
    static const char hex[] = "0123456789abcdef";
    uint8_t digest[20];
    Dct3Sha1 ctx;
    unsigned i;
    if (!hex_digest) return;
    dct3_sha1_init(&ctx);
    dct3_sha1_update(&ctx, data, size);
    dct3_sha1_final(&ctx, digest);
    for (i = 0; i < sizeof digest; i++) {
        hex_digest[2u*i] = hex[digest[i] >> 4];
        hex_digest[2u*i+1u] = hex[digest[i] & 15u];
    }
    hex_digest[40] = '\0';
}
