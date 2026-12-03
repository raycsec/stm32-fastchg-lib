/**
 * @file crypto.h
 * @brief Constant-time FIPS 180-4 SHA-256, RFC 2104 HMAC-SHA256, FIPS 197
 *        AES-128, and RFC 4493 AES-128-CMAC with STM32 HASH/AES HW acceleration
 *        dispatch and automatic software fallback.
 */
#ifndef FASTCHG_CRYPTO_H
#define FASTCHG_CRYPTO_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t state[8];
    uint64_t total_bytes;
    uint8_t  buf[64];
    uint8_t  buflen;
} fastchg_sha256_ctx_t;

void fastchg_memzero_volatile(void *ptr, size_t len);
bool fastchg_ct_memeq(const void *a, const void *b, size_t len);

void fastchg_sha256_init(fastchg_sha256_ctx_t *ctx);
void fastchg_sha256_update(fastchg_sha256_ctx_t *ctx, const uint8_t *data, size_t len);
void fastchg_sha256_final(fastchg_sha256_ctx_t *ctx, uint8_t digest[32]);

void fastchg_sha256(const fastchg_hal_t *hal,
                    const uint8_t *data, size_t len,
                    uint8_t out32[32]);

void fastchg_hmac_sha256(const fastchg_hal_t *hal,
                         const uint8_t *key, size_t key_len,
                         const uint8_t *data, size_t data_len,
                         uint8_t out32[32]);

void fastchg_aes128_ecb_encrypt_sw(const uint8_t key[16],
                                   const uint8_t in[16],
                                   uint8_t out[16]);

void fastchg_aes128_ecb_encrypt(const fastchg_hal_t *hal,
                                const uint8_t key[16],
                                const uint8_t in[16],
                                uint8_t out[16]);

void fastchg_aes128_cmac(const fastchg_hal_t *hal,
                         const uint8_t key[16],
                         const uint8_t *msg, size_t msg_len,
                         uint8_t mac16[16]);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_CRYPTO_H */
