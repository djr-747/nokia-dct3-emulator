/* AUTH proof HMAC-SHA256 via the vendored OpenSSL backend. */
#include "net/gsm_link_crypto.h"

#include <openssl/hmac.h>

void gsm_link_crypto_b64_44(const uint8_t in32[32], char out45[45])
{
    static const char alpha[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    unsigned i, o = 0u;

    if (!in32 || !out45)
        return;
    for (i = 0u; i < 32u; i += 3u) {
        uint32_t v = (uint32_t)in32[i] << 16;
        unsigned chunk = (32u - i >= 3u) ? 3u : 32u - i;
        if (chunk > 1u)
            v |= (uint32_t)in32[i + 1u] << 8;
        if (chunk > 2u)
            v |= in32[i + 2u];
        out45[o++] = alpha[(v >> 18) & 63u];
        out45[o++] = alpha[(v >> 12) & 63u];
        out45[o++] = (chunk > 1u) ? alpha[(v >> 6) & 63u] : '=';
        out45[o++] = (chunk > 2u) ? alpha[v & 63u] : '=';
    }
    out45[44] = 0;
}

int gsm_link_crypto_hmac_sha256(const uint8_t *key, unsigned key_len,
                                const uint8_t *msg, unsigned msg_len,
                                uint8_t out32[GSM_LINK_CRYPTO_HMAC_SHA256_LEN])
{
    unsigned int n = 0u;

    if (!key || !key_len || !out32)
        return 0;
    if (!msg && msg_len)
        return 0;
    if (!HMAC(EVP_sha256(), key, (int)key_len, msg, msg_len, out32, &n))
        return 0;
    return n == GSM_LINK_CRYPTO_HMAC_SHA256_LEN;
}

void gsm_link_crypto_hex32(const uint8_t bytes16[16], char out_hex[33])
{
    static const char digits[] = "0123456789abcdef";
    unsigned i;

    if (!bytes16 || !out_hex)
        return;
    for (i = 0u; i < 16u; i++) {
        out_hex[2u * i] = digits[(bytes16[i] >> 4) & 0xFu];
        out_hex[2u * i + 1u] = digits[bytes16[i] & 0xFu];
    }
    out_hex[32] = 0;
}

static int hex_val(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    return -1;
}

int gsm_link_crypto_unhex32(const char hex32[32], uint8_t out16[16])
{
    unsigned i;

    if (!hex32 || !out16)
        return 0;
    for (i = 0u; i < 16u; i++) {
        int hi = hex_val(hex32[2u * i]);
        int lo = hex_val(hex32[2u * i + 1u]);
        if (hi < 0 || lo < 0)
            return 0;
        out16[i] = (uint8_t)((hi << 4) | lo);
    }
    return 1;
}
