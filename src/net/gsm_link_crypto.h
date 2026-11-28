/* Internet handset-link AUTH proof and credential helpers.
 *
 * Pure crypto helpers for the network agent: HMAC-SHA256 over the AUTH
 * proof transcript (wire schema §4) using the vendored OpenSSL backend.
 * Entropy is NOT taken here: all randomness enters the agent through the
 * transport's random_bytes (seeded PRNG in the loopback fixture, OS
 * CSPRNG in production), keeping this module deterministic and testable.
 */
#ifndef GSM_LINK_CRYPTO_H
#define GSM_LINK_CRYPTO_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GSM_LINK_CRYPTO_HMAC_SHA256_LEN 32u
/* "dct3-auth-v1" || 0x00 domain separator for the AUTH proof. */
#define GSM_LINK_CRYPTO_AUTH_DOMAIN "dct3-auth-v1"

/* HMAC-SHA256(key, msg).  Returns 1 with out32 filled, 0 on any failure
 * (null args, zero key length, backend error). */
int gsm_link_crypto_hmac_sha256(const uint8_t *key, unsigned key_len,
                                const uint8_t *msg, unsigned msg_len,
                                uint8_t out32[GSM_LINK_CRYPTO_HMAC_SHA256_LEN]);

/* Standard base64 encoder for a 32-byte AUTH proof (44 chars + NUL). */
void gsm_link_crypto_b64_44(const uint8_t in32[32], char out45[45]);

/* Render 16 random bytes as 32 lowercase hex chars plus NUL (op_id and
 * call_id text form). */
void gsm_link_crypto_hex32(const uint8_t bytes16[16], char out_hex[33]);

/* Parse 32 lowercase hex chars into 16 bytes.  Returns 1 on success,
 * 0 on any non-hex character (uppercase rejected: canonical form only). */
int gsm_link_crypto_unhex32(const char hex32[32], uint8_t out16[16]);

#ifdef __cplusplus
}
#endif

#endif /* GSM_LINK_CRYPTO_H */
