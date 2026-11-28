#ifndef DCT3_MODELS_SHA1_H
#define DCT3_MODELS_SHA1_H

#include <stddef.h>
#include <stdint.h>

typedef struct Dct3Sha1 {
    uint32_t state[5];
    uint64_t bytes;
    uint8_t block[64];
    size_t used;
} Dct3Sha1;

void dct3_sha1_init(Dct3Sha1 *ctx);
void dct3_sha1_update(Dct3Sha1 *ctx, const void *data, size_t size);
void dct3_sha1_final(Dct3Sha1 *ctx, uint8_t digest[20]);
void dct3_sha1_hex(const void *data, size_t size, char hex_digest[41]);

#endif
